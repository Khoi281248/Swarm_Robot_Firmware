/**
 * @file    : encoder.c
 * @brief   : Encoder task (sensor block): every CONTROL_PERIOD_MS read both
 * encoders, publish the wheel speeds and robot velocity, and integrate the
 * odometry x, y with the heading from the IMU task.
 *
 * It has the highest priority of the control tasks, so in each tick it runs
 * before the PID task, which then uses the speeds of the same period.
 *
 * If the IMU is not available, the heading is integrated from the wheels:
 * dtheta = (ds_right - ds_left) / (2 R_chassis).
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "app_tasks.h"
#include "motor.h"
#include "robot_config.h"
#include "robot_state.h"

static void encoder_task(void *arg);

void encoder_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(encoder_task, "encoder", 192, NULL, prior, NULL) != pdPASS)
		Error_Handler();
}

static void encoder_task(void *arg)
{
	(void)arg;
	TickType_t tick = xTaskGetTickCount();

	for (;;) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

		int32_t cl = motor_encoder_delta(WHEEL_LEFT);
		int32_t cr = motor_encoder_delta(WHEEL_RIGHT);
		float wl = cl * ENC_RAD_PER_COUNT / CONTROL_PERIOD_S;
		float wr = cr * ENC_RAD_PER_COUNT / CONTROL_PERIOD_S;
		float dsl = cl * ENC_RAD_PER_COUNT * WHEEL_RADIUS;
		float dsr = cr * ENC_RAD_PER_COUNT * WHEEL_RADIUS;
		float ds = 0.5f * (dsl + dsr);
		float dth = (dsr - dsl) / (2.0f * R_CHASSIS);

		if (xSemaphoreTake(velocity_mutex, portMAX_DELAY) == pdTRUE) {
			wheel_w_meas[WHEEL_LEFT] = wl;
			wheel_w_meas[WHEEL_RIGHT] = wr;
			vc = ds / CONTROL_PERIOD_S;
			omegac = dth / CONTROL_PERIOD_S;
			xSemaphoreGive(velocity_mutex);
		}

		if (xSemaphoreTake(posture_mutex, portMAX_DELAY) == pdTRUE) {
			float th;
			if (imu_ok) {
				th = thetac;		/* written by the IMU task */
			} else {
				th = thetac + 0.5f * dth;	/* midpoint heading */
				thetac += dth;
			}
			xc += ds * cosf(th);
			yc += ds * sinf(th);
			xSemaphoreGive(posture_mutex);
		}
	}
}
