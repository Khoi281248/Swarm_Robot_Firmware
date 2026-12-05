/**
 * @file    : interpolation.c
 * @brief   : Interpolation task: every CONTROL_PERIOD_MS turn the goal of the
 * protocol task into the reference of the tracking task (trajectory.c).
 *
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include "app_tasks.h"
#include "robot_config.h"
#include "robot_state.h"
#include "trajectory.h"

/* for debugging (read with gdb) */
traj_t g_traj;

static void interpolation_task(void *arg);

void interpolation_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(interpolation_task, "interp", 256, NULL, prior, NULL) != pdPASS)
		Error_Handler();
}

static void interpolation_task(void *arg)
{
	(void)arg;
	traj_goal_t goal = { .cmd = CMD_IDLE };
	float x = 0.0f, y = 0.0f, theta = 0.0f;
	TickType_t tick = xTaskGetTickCount();

	traj_init(&g_traj);
	for (;;) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

		if (xSemaphoreTake(posture_mutex, portMAX_DELAY) == pdTRUE) {
			x = xc;
			y = yc;
			theta = thetac;
			xSemaphoreGive(posture_mutex);
		}
		if (xSemaphoreTake(ref_pos_mutex, portMAX_DELAY) == pdTRUE) {
			goal = g_goal;
			xSemaphoreGive(ref_pos_mutex);
		}
		/* no motion while the IMU may still be calibrating */
		if (!imu_ok && xTaskGetTickCount() < pdMS_TO_TICKS(IMU_WAIT_MS))
			goal.cmd = CMD_IDLE;

		traj_update(&g_traj, &goal, x, y, theta, CONTROL_PERIOD_S);

		if (xSemaphoreTake(ref_pos_mutex, portMAX_DELAY) == pdTRUE) {
			xr = g_traj.ref.x;
			yr = g_traj.ref.y;
			thetar = g_traj.ref.theta;
			vr = g_traj.ref.v;
			omegar = g_traj.ref.omega;
			command = g_traj.ref.cmd;
			ref_reverse = g_traj.ref.reverse;
			xSemaphoreGive(ref_pos_mutex);
		}
	}
}
