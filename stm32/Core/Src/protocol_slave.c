/**
 * @file    : protocol_slave.c
 * @brief   : Comm block, slave side of the STM32 <-> ESP32 protocol (report,
 * "Giao thức STM32 -- ESP32", hardware_protocol.h).
 *
 * The STM32 never talks first: every package from the master is answered
 * with the same ID and CMD.
 *   - CRC wrong                       -> NACK BAD_CRC, goal unchanged
 *   - ACK field is not a request      -> ignored, no answer
 *   - CMD unknown or non-finite BODY  -> NACK UNKNOWN_CMD
 *   - shared resource mutex not taken within PROTO_LOCK_MS
 *                                     -> NACK BROKEN_FIRM
 *   - otherwise                       -> goal updated, ACK, BODY = x, y, theta, v
 * A resend (same ID and CMD as the last accepted package) is answered with
 * ACK again but not applied twice.
 * If no package is accepted for LINK_TIMEOUT_MS the goal falls back to
 * CMD_IDLE (robot stops).
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include <string.h>
#include "app_tasks.h"
#include "usart.h"
#include "queue.h"
#include "hardware_protocol.h"
#include "robot_config.h"
#include "robot_state.h"

#define LOCK_TICKS	pdMS_TO_TICKS(PROTO_LOCK_MS)

static void protocol_task(void *arg);
/* Queue linking uart interrupt and protocol task */
QueueHandle_t g_protocol_queue;

/* for debugging (read with gdb) */
volatile uint32_t protocol_good, protocol_dup, protocol_bad_crc, protocol_nack;
/* fault injection (report, protocol test plan; write with gdb): the next
 * package is handled while this task already holds ref_pos_mutex, so
 * set_goal() times out after PROTO_LOCK_MS and answers BROKEN_FIRM */
volatile uint8_t protocol_test_hold;

void protocol_task_start(UART_HandleTypeDef* huart, unsigned portBASE_TYPE prior)
{
	g_protocol_queue = xQueueCreate(2, sizeof(protocol_rx_t));
	if (g_protocol_queue == NULL ||
	    xTaskCreate(protocol_task, "protocol", 224, huart, prior, NULL) != pdPASS)
		Error_Handler();
}

static int set_goal(const traj_goal_t *goal)
{
	if (xSemaphoreTake(ref_pos_mutex, LOCK_TICKS) != pdTRUE)
		return 0;
	g_goal = *goal;
	xSemaphoreGive(ref_pos_mutex);
	return 1;
}

static int read_state(float body[PROTO_BODY_WORDS])
{
	memset(body, 0, PROTO_BODY_WORDS * sizeof(float));
	if (xSemaphoreTake(posture_mutex, LOCK_TICKS) != pdTRUE)
		return 0;
	body[0] = xc;
	body[1] = yc;
	body[2] = thetac;
	xSemaphoreGive(posture_mutex);
	if (xSemaphoreTake(velocity_mutex, LOCK_TICKS) != pdTRUE)
		return 0;
	body[3] = vc;
	xSemaphoreGive(velocity_mutex);
	return 1;
}

static int body_valid(const proto_msg_t *m)
{
	for (int i = 0; i < 4; i++)
		if (!isfinite(m->body[i]))
			return 0;
	return 1;
}

static void send(UART_HandleTypeDef *huart, const proto_msg_t *reply)
{
	static uint8_t frame[PROTO_FRAME_LEN];

	/* the previous answer (3.5 ms) should be gone long ago */
	for (int i = 0; i < 5 && huart->gState != HAL_UART_STATE_READY; i++)
		vTaskDelay(pdMS_TO_TICKS(1));
	if (huart->gState != HAL_UART_STATE_READY)
		return;
	proto_encode(reply, frame);
	HAL_UART_Transmit_IT(huart, frame, sizeof(frame));
}

static void nack(proto_msg_t *reply, uint32_t code)
{
	reply->ack = PROTO_ACK_NACK;
	proto_set_error(reply, code);
	protocol_nack++;
}

static void protocol_task(void *arg)
{
	UART_HandleTypeDef *huart = arg;
	const traj_goal_t idle = { .cmd = CMD_IDLE };
	protocol_rx_t rx;
	uint16_t last_id = 0;
	uint8_t last_cmd = 0, have_last = 0;
	TickType_t last_good = xTaskGetTickCount();

	/* start receiving only now, with the scheduler running */
	protocol_receive_init(huart);
	for (;;) {
		if (xQueueReceive(g_protocol_queue, &rx, pdMS_TO_TICKS(LINK_TIMEOUT_MS)) == pdTRUE) {
			proto_msg_t reply = { .id = rx.msg.id, .cmd = rx.msg.cmd };

			int held = protocol_test_hold &&
				xSemaphoreTake(ref_pos_mutex, portMAX_DELAY) == pdTRUE;

			if (rx.result == PROTO_FRAME_BAD_CRC) {
				protocol_bad_crc++;
				nack(&reply, PROTO_ERR_BAD_CRC);
			} else if (rx.msg.ack != PROTO_ACK_REQUEST) {
				if (held) {
					xSemaphoreGive(ref_pos_mutex);
					protocol_test_hold = 0;
				}
				continue;	/* not a request: no answer */
			} else if (rx.msg.cmd > PROTO_CMD_LAST || !body_valid(&rx.msg)) {
				nack(&reply, PROTO_ERR_UNKNOWN_CMD);
			} else {
				int dup = have_last && rx.msg.id == last_id && rx.msg.cmd == last_cmd;
				const traj_goal_t goal = {
					.cmd = rx.msg.cmd, .x = rx.msg.body[0], .y = rx.msg.body[1],
					.theta = rx.msg.body[2], .v = rx.msg.body[3],
				};

				if (!dup && !set_goal(&goal)) {
					nack(&reply, PROTO_ERR_BROKEN_FIRM);
				} else {
					last_id = rx.msg.id;
					last_cmd = rx.msg.cmd;
					have_last = 1;
					last_good = xTaskGetTickCount();
					if (dup)
						protocol_dup++;
					else
						protocol_good++;
					if (read_state(reply.body))
						reply.ack = PROTO_ACK_OK;
					else	/* applied; the resend is a duplicate */
						nack(&reply, PROTO_ERR_BROKEN_FIRM);
				}
			}
			if (held) {
				xSemaphoreGive(ref_pos_mutex);
				protocol_test_hold = 0;
			}
			send(huart, &reply);
		}
		if (xTaskGetTickCount() - last_good >= pdMS_TO_TICKS(LINK_TIMEOUT_MS))
			set_goal(&idle);
	}
}
