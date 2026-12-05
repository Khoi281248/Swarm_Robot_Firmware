/**
 * @file    : trajectory.h
 * @brief   : Reference generator (report, interpolation block). Turns the goals
 * from the ESP32 into a continuous reference for the tracking block.
 * Pure C, no HAL or RTOS, so it can be simulated on the host.
 */

#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include <stdint.h>

typedef struct {
	uint8_t cmd;		/* CMD_IDLE or a command of hardware_protocol.h */
	float x, y, theta, v;
} traj_goal_t;

/* Reference for the tracking block. With reverse = 1 it is the reference of
 * the virtual robot (heading + pi, v~ = -v > 0, report "Bám quỹ đạo khi robot
 * lùi"): the tracking block then runs on the virtual robot and sends
 * v_c = -v~_c, w_c = w~_c to the motors. */
typedef struct {
	uint8_t cmd;		/* control law for the tracking block */
	uint8_t reverse;	/* 1: x, y, theta, v, omega are of the virtual robot */
	float x, y, theta, v, omega;
} traj_ref_t;

typedef enum {
	TRAJ_IDLE = 0,		/* stand still */
	TRAJ_TURN,		/* rotate on the spot towards the goal */
	TRAJ_TRACK,		/* follow the Hermite spline */
	TRAJ_HOLD,		/* polar pose law towards the final position */
	TRAJ_ALIGN,		/* r_e reached: turn on the spot to the final heading */
	TRAJ_DONE,		/* final pose reached: motors off until a new goal */
	TRAJ_FAULT,		/* tracking error too large: stand until a new goal */
} traj_phase_t;

typedef struct {
	traj_phase_t phase;
	traj_goal_t goal;
	traj_ref_t ref;
	/* Hermite segment: end points p0, p1, tangents m0, m1, duration */
	float p0[2], m0[2], p1[2], m1[2], dt, t;
	float theta_end;	/* real heading at the goal (for HOLD) */
	uint8_t reverse;	/* current segment / turn is driven backwards */
	float turn_end;		/* TURN / ALIGN: final (virtual) heading */
	float turn_t;		/* TURN / ALIGN: time spent */
	float hold_x, hold_y;	/* HOLD / ALIGN: final position */
	float hold_theta;	/* HOLD / ALIGN: final real heading */
	float near_t;		/* HOLD: time spent within POSE_NEAR_R */
} traj_t;

void traj_init(traj_t *tr);

/* Advance by step seconds. (xc, yc, thetac) is the current posture.
 * The new reference is in tr->ref */
void traj_update(traj_t *tr, const traj_goal_t *goal,
		float xc, float yc, float thetac, float step);

#endif /* TRAJECTORY_H */
