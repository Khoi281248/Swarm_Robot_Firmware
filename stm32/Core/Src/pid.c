/**
 * @file    : pid.c
 * @brief   : Motor speed control block: one digital PID per wheel (report,
 * section "Điều khiển vận tốc động cơ: PID số"), T = PID_PERIOD_MS = 1 ms.
 *
 *   wheel setpoint  w_sp = (v_cmd -/+ R_chassis omega_cmd) / r_wheel   [rad/s]
 *   PID             u(k) = u(k-1) + b0 e(k) + b1 e(k-1) + b2 e(k-2)    [duty]
 *   delay           u(k) is applied at the start of the next period (z^-1)
 *
 * The wheel speed is the encoder count over the last PID_SPEED_WIN_MS,
 * updated every period, as on the pid_tune bench used for the report test.
 * This task is the only reader of the encoder counters: it also accumulates
 * the counts for the odometry of the encoder task (pid_take_counts()).
 *
 * The output is clamped to [-1, 1]; with the incremental form this also stops
 * integral wind-up. The command goes through the wheel speed limiter of the
 * report, s = max(1, (|v| + R_c |w|) / V_RATED), v /= s, w /= s, so the
 * fastest wheel is at most WHEEL_W_MAX and the path curvature is kept.
 *
 * Test hook (gdb only): write pid_test_sp[] [rad/s] then pid_test_ms > 0. The
 * setpoints are used instead of the tracking command for that many ms, then
 * the motors stop (pid_test_ms = 0xFFFFFFFF never expires: do not use).
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "app_tasks.h"
#include "motor.h"
#include "robot_config.h"
#include "robot_state.h"

#define WIN_LEN		(PID_SPEED_WIN_MS / PID_PERIOD_MS)
#define TO_RAD_S	(ENC_RAD_PER_COUNT / (PID_SPEED_WIN_MS / 1000.0f))

typedef struct {
	float u;	/* u(k-1), next output */
	float e1;	/* e(k-1) */
	float e2;	/* e(k-2) */
} pid_state_t;

static pid_state_t s_pid[2];
static int16_t s_win[2][WIN_LEN];	/* counts of the last periods */
static int32_t s_win_sum[2];
static uint32_t s_win_i;
static int32_t s_odo_counts[2];		/* counts not yet taken by odometry */

/* for debugging and the test hook (read / write with gdb) */
volatile float pid_w_sp[2];
volatile float pid_w_meas[2];
volatile float pid_duty[2];
volatile float pid_test_sp[2];
volatile uint32_t pid_test_ms;

#ifdef PID_LOG
/* every PID_LOG_DIV ms while the test hook runs, per wheel:
 * w_meas [0.01 rad/s], duty [0.001] (the setpoint is pid_test_sp) */
#define PID_LOG_DIV	10
#define PID_LOG_LEN	200
volatile int16_t pid_log[PID_LOG_LEN][4];
volatile uint32_t pid_log_n;
static uint32_t s_log_div;
#endif

static void pid_task(void *arg);

void pid_loop_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(pid_task, "pid", 160, NULL, prior, NULL) != pdPASS)
		Error_Handler();
}

void pid_take_counts(int32_t counts[2])
{
	taskENTER_CRITICAL();
	counts[0] = s_odo_counts[0];
	counts[1] = s_odo_counts[1];
	s_odo_counts[0] = s_odo_counts[1] = 0;
	taskEXIT_CRITICAL();
}

static float pid_step(pid_state_t *p, float sp, float meas)
{
	if (fabsf(sp) < WHEEL_W_STOP) {
		/* stop: no output, forget the history so a restart is clean */
		p->u = p->e1 = p->e2 = 0.0f;
		return 0.0f;
	}
	float e = sp - meas;
	float u = p->u + PID_B0 * e + PID_B1 * p->e1 + PID_B2 * p->e2;

	u = (u > 1.0f) ? 1.0f : (u < -1.0f) ? -1.0f : u;
	/* guard: duty ramp limit (stored as the output, so no wind-up) */
	if (u > p->u + PID_DU_MAX)
		u = p->u + PID_DU_MAX;
	else if (u < p->u - PID_DU_MAX)
		u = p->u - PID_DU_MAX;
	p->e2 = p->e1;
	p->e1 = e;
	p->u = u;
	return u;
}

static void wheel_setpoints(float v, float w, float sp[2])
{
	/* wheel speed limiter: same factor on v and w */
	float s = (fabsf(v) + R_CHASSIS * fabsf(w)) / V_RATED;
	if (s > 1.0f) {
		v /= s;
		w /= s;
	}
	sp[WHEEL_LEFT] = (v - R_CHASSIS * w) / WHEEL_RADIUS;
	sp[WHEEL_RIGHT] = (v + R_CHASSIS * w) / WHEEL_RADIUS;
}

/* encoder counts of this period: speed window and odometry */
static void measure(float meas[2])
{
	uint32_t k = s_win_i;
	int32_t d[2];

	for (int i = 0; i < 2; i++) {
		d[i] = motor_encoder_delta(i);
		s_win_sum[i] += d[i] - s_win[i][k];
		s_win[i][k] = (int16_t)d[i];
		meas[i] = (float)s_win_sum[i] * TO_RAD_S;
	}
	s_win_i = (k + 1) % WIN_LEN;
	taskENTER_CRITICAL();
	s_odo_counts[0] += d[0];
	s_odo_counts[1] += d[1];
	taskEXIT_CRITICAL();
}

static void pid_task(void *arg)
{
	(void)arg;
	float v = 0.0f, w = 0.0f, meas[2], sp[2];
	TickType_t tick = xTaskGetTickCount();

	for (;;) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(PID_PERIOD_MS));

		/* z^-1: output computed in the previous period */
		for (int i = 0; i < 2; i++) {
			motor_set_duty(i, s_pid[i].u);
			pid_duty[i] = s_pid[i].u;
		}
		measure(meas);

		if (xSemaphoreTake(cmd_mutex, portMAX_DELAY) == pdTRUE) {
			v = v_cmd;
			w = omega_cmd;
			xSemaphoreGive(cmd_mutex);
		}
		wheel_setpoints(v, w, sp);

		uint32_t test = pid_test_ms;
		if (test > 0) {
			sp[0] = fmaxf(-WHEEL_W_MAX, fminf(WHEEL_W_MAX, pid_test_sp[0]));
			sp[1] = fmaxf(-WHEEL_W_MAX, fminf(WHEEL_W_MAX, pid_test_sp[1]));
			pid_test_ms = test - 1;
#ifdef PID_LOG
			if (++s_log_div >= PID_LOG_DIV && pid_log_n < PID_LOG_LEN) {
				volatile int16_t *row = pid_log[pid_log_n++];
				s_log_div = 0;
				row[0] = (int16_t)(meas[0] * 100.0f);
				row[1] = (int16_t)(meas[1] * 100.0f);
				row[2] = (int16_t)(s_pid[0].u * 1000.0f);
				row[3] = (int16_t)(s_pid[1].u * 1000.0f);
			}
#endif
		}
		for (int i = 0; i < 2; i++) {
			pid_w_sp[i] = sp[i];
			pid_w_meas[i] = meas[i];
			pid_step(&s_pid[i], sp[i], meas[i]);
		}
	}
}
