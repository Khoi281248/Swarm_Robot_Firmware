/**
 * @file    : pid.c
 * @brief   : Motor speed control block: one digital PID per wheel (report,
 * section "Điều khiển vận tốc động cơ").
 *
 *   wheel setpoint  w_sp = (v_cmd -/+ R_chassis omega_cmd) / r_wheel   [rad/s]
 *   PID             u(k) = u(k-1) + b0 e(k) + b1 e(k-1) + b2 e(k-2)    [duty]
 *   delay           u(k) is applied at the start of the next period (z^-1)
 *
 * The output is clamped to [-1, 1]; with the incremental form this also stops
 * integral wind-up. If one wheel setpoint is above WHEEL_W_MAX both are scaled
 * down by the same factor, so the path curvature is kept.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "app_tasks.h"
#include "motor.h"
#include "robot_config.h"
#include "robot_state.h"

typedef struct {
	float u;	/* u(k-1), next output */
	float e1;	/* e(k-1) */
	float e2;	/* e(k-2) */
} pid_state_t;

static pid_state_t s_pid[2];

/* for debugging (read with gdb) */
volatile float pid_w_sp[2];
volatile float pid_duty[2];

static void pid_task(void *arg);

void pid_loop_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(pid_task, "pid", 192, NULL, prior, NULL) != pdPASS)
		Error_Handler();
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
	p->e2 = p->e1;
	p->e1 = e;
	p->u = u;
	return u;
}

static void wheel_setpoints(float v, float w, float sp[2])
{
	sp[WHEEL_LEFT] = (v - R_CHASSIS * w) / WHEEL_RADIUS;
	sp[WHEEL_RIGHT] = (v + R_CHASSIS * w) / WHEEL_RADIUS;

	float m = fmaxf(fabsf(sp[0]), fabsf(sp[1]));
	if (m > WHEEL_W_MAX) {
		sp[0] *= WHEEL_W_MAX / m;
		sp[1] *= WHEEL_W_MAX / m;
	}
}

static void pid_task(void *arg)
{
	(void)arg;
	float v = 0.0f, w = 0.0f, meas[2] = {0}, sp[2];
	TickType_t tick = xTaskGetTickCount();

	for (;;) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

		/* z^-1: output computed in the previous period */
		for (int i = 0; i < 2; i++) {
			motor_set_duty(i, s_pid[i].u);
			pid_duty[i] = s_pid[i].u;
		}

		if (xSemaphoreTake(cmd_mutex, portMAX_DELAY) == pdTRUE) {
			v = v_cmd;
			w = omega_cmd;
			xSemaphoreGive(cmd_mutex);
		}
		if (xSemaphoreTake(velocity_mutex, portMAX_DELAY) == pdTRUE) {
			meas[0] = wheel_w_meas[0];
			meas[1] = wheel_w_meas[1];
			xSemaphoreGive(velocity_mutex);
		}

		wheel_setpoints(v, w, sp);
		for (int i = 0; i < 2; i++) {
			pid_w_sp[i] = sp[i];
			pid_step(&s_pid[i], sp[i], meas[i]);
		}
	}
}
