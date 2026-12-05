/**
 * @file    : tracking.c
 * @brief   : implementation of Kanayama et al. stable tracking controller.
 * And Pose stabilization controller.
 * Gains was tunned and shown in the report.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "app_tasks.h"
#include "control_law.h"
#include "hardware_protocol.h"
#include "robot_config.h"
#include "robot_state.h"

/* error posture, kept global for debugging (read with gdb) */
volatile float xe, ye, thetae;
volatile uint8_t pose_done;	/* STABILIZE_AT_POINT reached within tolerance */

static void tracking_task(void *arg);

void tracking_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(tracking_task, "tracking", 256, NULL, prior, NULL) != pdPASS)
		Error_Handler();
}

/* Velocity command for one reference. With reverse = 1 the reference is of
 * the virtual robot (heading + pi): the law runs on the virtual robot and its
 * command is mapped back, v_c = -v~_c, w_c = w~_c. */
static ctrl_vel_t control(uint8_t cmd, uint8_t reverse, const ctrl_pose_t *ref,
		float v_r, float omega_r, const ctrl_pose_t *cur)
{
	ctrl_vel_t out = { 0.0f, 0.0f };	/* CMD_IDLE or unknown: stand still */
	ctrl_pose_t c = reverse ? ctrl_reverse_pose(cur) : *cur;
	ctrl_err_t err = { 0 };

	switch (cmd) {
	case GO_TO_POINT_EXACT:
	case GO_TO_POINT_FAST:
		out = ctrl_tracking(ref, v_r, omega_r, &c, TRACK_KX, TRACK_KY,
				TRACK_KTH, &err);
		break;
	case STABILIZE_AT_POINT:
		reverse = 0;
		pose_done = (uint8_t)ctrl_pose(ref, cur, POSE_KR, POSE_KA,
				POSE_EPS_R, POSE_EPS_THETA, POSE_W_MAX, &out, &err);
		break;
	case CMD_TURN:
		err.thetae = ctrl_wrap_pi(ref->theta - c.theta);
		out.omega = omega_r + TURN_GAIN * err.thetae;
		break;
	default:
		reverse = 0;
		break;
	}
	xe = err.xe;
	ye = err.ye;
	thetae = err.thetae;
	out.omega = ctrl_clamp(out.omega, CMD_W_MAX);	/* guard */
	return reverse ? ctrl_reverse_vel(out) : out;
}

static void tracking_task(void *arg)
{
	(void)arg;
	ctrl_pose_t cur = { 0 }, ref = { 0 };
	float v_r = 0.0f, omega_r = 0.0f;
	uint8_t cmd = 0, reverse = 0;
	TickType_t tick = xTaskGetTickCount();

	for (;;) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

		/* copy shared resources */
		if (xSemaphoreTake(posture_mutex, portMAX_DELAY) == pdTRUE) {
			cur = (ctrl_pose_t){ xc, yc, thetac };
			xSemaphoreGive(posture_mutex);
		}
		if (xSemaphoreTake(ref_pos_mutex, portMAX_DELAY) == pdTRUE) {
			ref = (ctrl_pose_t){ xr, yr, thetar };
			v_r = vr;
			omega_r = omegar;
			cmd = command;
			reverse = ref_reverse;
			xSemaphoreGive(ref_pos_mutex);
		}

		ctrl_vel_t out = control(cmd, reverse, &ref, v_r, omega_r, &cur);

		/* velocity command for the motor speed control block */
		if (xSemaphoreTake(cmd_mutex, portMAX_DELAY) == pdTRUE) {
			v_cmd = out.v;
			omega_cmd = out.omega;
			xSemaphoreGive(cmd_mutex);
		}
	}
}
