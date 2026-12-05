/**
 * @file    : stm32_link.c
 * @brief   : UART task: protocol master towards the STM32 (report, "Giao thức
 * STM32 -- ESP32") and the robot's own swarm potential field (report,
 * "Trường thế").
 *
 * Every CONFIG_SWARM_LINK_PERIOD_MS one transaction sends the current command
 * and reads back the posture (the STM32 only talks when asked). Each new
 * transaction has a new 16 bit ID; a resend (timeout, BAD_CRC, BROKEN_FIRM)
 * keeps it, UNKNOWN_CMD is not resent (protocol_master.c).
 *
 * Target ROBOT_CMD_GOAL (the final goal from the server): every link period
 * one step of the potential field from the measured position p,
 *   p_cmd = p + T_h v(p),  T_h = APF_LOOKAHEAD_S (~10 cm at vmax),
 * not past the goal, is sent with GO_TO_POINT_FAST; the STM32 interpolates
 * to it from its current reference (backwards when it is behind). Within APF_STAB_R of the goal
 * STABILIZE_AT_POINT is sent (goal heading), until the robot is more than
 * APF_STAB_LEAVE away or the goal changes.
 */

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "apf.h"
#include "protocol_master.h"
#include "stm32_link.h"

#define LINK_UART	UART_NUM_1
#define LINK_TX_PIN	4
#define LINK_RX_PIN	5
#define LINK_RX_BUF	512
/* APF point further than this from the robot: restart from the robot */
#define APF_LOOKAHEAD_S	0.5f	/* s, look-ahead of the commanded point */
#define APF_STAB_R	0.03f	/* m, switch to STABILIZE_AT_POINT */
#define APF_STAB_LEAVE	0.08f	/* m, back to the field (hysteresis) */

static const char *TAG = "stm32_link";

static SemaphoreHandle_t s_mutex;
static robot_target_msg_t s_target;
static int64_t s_target_time_us;	/* 0: no target yet */
static robot_state_msg_t s_state;

void stm32_link_set_target(const robot_target_msg_t *target)
{
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	s_target = *target;
	s_target_time_us = esp_timer_get_time();
	xSemaphoreGive(s_mutex);
}

void stm32_link_get_state(robot_state_msg_t *state)
{
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	*state = s_state;
	xSemaphoreGive(s_mutex);
}

static robot_target_msg_t current_target(void)
{
	robot_target_msg_t target = { .cmd = ROBOT_CMD_IDLE };

	xSemaphoreTake(s_mutex, portMAX_DELAY);
	if (s_target_time_us != 0 && esp_timer_get_time() - s_target_time_us
			< CONFIG_SWARM_TARGET_TIMEOUT_MS * 1000LL)
		target = s_target;
	xSemaphoreGive(s_mutex);
	return target;
}

/* ---- UART access for protocol_master.c ---- */
static void io_write(void *ctx, const uint8_t *buf, size_t len)
{
	uart_flush_input(LINK_UART);
	uart_write_bytes(LINK_UART, buf, len);
}

static int io_read_byte(void *ctx, uint8_t *byte, uint32_t timeout_ms)
{
	TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
	return uart_read_bytes(LINK_UART, byte, 1, ticks ? ticks : 1) == 1;
}

static uint32_t io_now_ms(void *ctx)
{
	return (uint32_t)(esp_timer_get_time() / 1000);
}

static const proto_master_io_t s_io = { io_write, io_read_byte, io_now_ms, NULL };

/* ---- goal: potential field, then pose stabilization ---- */
typedef struct {
	bool stab;		/* STABILIZE_AT_POINT sent for goal (gx, gy, gth) */
	float gx, gy, gth;
} formation_t;

/* Command for the STM32 from the goal and the measured state */
static uint8_t goal_command(formation_t *f, const robot_target_msg_t *t,
		const robot_state_msg_t *st, float body[PROTO_BODY_WORDS])
{
	const apf_param_t prm = APF_PARAM_DEFAULT;
	apf_vec_t goal = { t->x, t->y };
	apf_vec_t me = { st->x, st->y };
	apf_vec_t nb[ROBOT_MAX_NEIGHBOURS];
	float d = hypotf(me.x - goal.x, me.y - goal.y);

	if (f->stab && (t->x != f->gx || t->y != f->gy || t->theta != f->gth
			|| d > APF_STAB_LEAVE))
		f->stab = false;
	if (f->stab || d <= APF_STAB_R) {
		f->stab = true;
		f->gx = t->x;
		f->gy = t->y;
		f->gth = t->theta;
		body[0] = goal.x;
		body[1] = goal.y;
		body[2] = t->theta;
		return STABILIZE_AT_POINT;
	}
	for (int i = 0; i < t->n_neighbours; i++)
		nb[i] = (apf_vec_t){ t->neighbours[i][0], t->neighbours[i][1] };
	apf_vec_t v = apf_velocity(&prm, me, goal, nb, t->n_neighbours);
	float step = hypotf(v.x, v.y) * APF_LOOKAHEAD_S;
	float k = (step > d && step > 0.0f) ? d / step : 1.0f;	/* not past the goal */
	body[0] = me.x + k * APF_LOOKAHEAD_S * v.x;
	body[1] = me.y + k * APF_LOOKAHEAD_S * v.y;
	body[2] = atan2f(v.y, v.x);
	return GO_TO_POINT_FAST;
}

static void link_task(void *arg)
{
	proto_msg_t reply;
	uint16_t id = 0;
	bool was_ok = true;
	uint8_t logged_cmd = 0xFF;
	formation_t formation = { 0 };
	robot_state_msg_t state = { 0 };
	TickType_t tick = xTaskGetTickCount();

	for (;;) {
		robot_target_msg_t target = current_target();
		float body[PROTO_BODY_WORDS] = { 0 };
		uint8_t cmd;

		if (target.cmd == ROBOT_CMD_GOAL && state.link_ok) {
			cmd = goal_command(&formation, &target, &state, body);
		} else {
			formation.stab = false;
			cmd = CMD_STOP;
		}
		if (cmd != logged_cmd) {
			ESP_LOGI(TAG, "command %u: %.3f %.3f %.3f %.3f", cmd,
					body[0], body[1], body[2], body[3]);
			logged_cmd = cmd;
		}

		int sends = 0;
		pm_result_t r = proto_master_transaction(&s_io, ++id, cmd, body, &reply, &sends);
		bool ok = (r == PM_OK);
		if (sends > 1 || r != PM_OK)
			ESP_LOGW(TAG, "id %u: result %d after %d sends, ack %u err %lu", id, r,
					sends, reply.ack, (unsigned long)proto_get_error(&reply));

		state.link_ok = ok;
		if (ok) {
			state.x = reply.body[0];
			state.y = reply.body[1];
			state.theta = reply.body[2];
			state.v = reply.body[3];
		}
		xSemaphoreTake(s_mutex, portMAX_DELAY);
		s_state = state;
		xSemaphoreGive(s_mutex);

		if (ok != was_ok)
			ESP_LOGW(TAG, "STM32 link %s", ok ? "up" : "lost");
		was_ok = ok;

		/* do not try to catch up after a slow (retried) transaction */
		if (xTaskDelayUntil(&tick, pdMS_TO_TICKS(CONFIG_SWARM_LINK_PERIOD_MS)) == pdFALSE)
			tick = xTaskGetTickCount();
	}
}

void stm32_link_start(unsigned priority)
{
	const uart_config_t config = {
		.baud_rate = SWARM_UART_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	ESP_ERROR_CHECK(uart_driver_install(LINK_UART, LINK_RX_BUF, 0, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(LINK_UART, &config));
	ESP_ERROR_CHECK(uart_set_pin(LINK_UART, LINK_TX_PIN, LINK_RX_PIN,
			UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

	s_mutex = xSemaphoreCreateMutex();
	configASSERT(s_mutex);
	configASSERT(xTaskCreate(link_task, "stm32_link", 4096, NULL, priority, NULL) == pdPASS);
}
