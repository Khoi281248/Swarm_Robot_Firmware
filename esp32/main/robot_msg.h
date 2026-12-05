/**
 * @file    : robot_msg.h
 * @brief   : Data exchanged between the STM32 link and the server task.
 * Also sent as is between mesh nodes (all robots run the same firmware).
 */

#ifndef ROBOT_MSG_H
#define ROBOT_MSG_H

#include <stdint.h>

/* Targets from the server. The server only knows the robot's final goal; the
 * motion commands (GO_TO_POINT_FAST, STABILIZE_AT_POINT of
 * hardware_protocol.h) are chosen by the ESP32 and exist only between the
 * ESP32 and the STM32. */
#define ROBOT_CMD_IDLE		0x00	/* stand still (CMD_STOP to the STM32) */
/* x, y, theta is this robot's final goal; the ESP32 runs the potential field
 * (report, "Trường thế") with the neighbours' / obstacles' positions and sends
 * its next point with GO_TO_POINT_FAST, near the goal STABILIZE_AT_POINT */
#define ROBOT_CMD_GOAL		0x01
#define ROBOT_MAX_NEIGHBOURS	12

typedef struct {
	float x, y, theta, v;	/* m, m, rad, m/s */
	uint8_t link_ok;	/* 0: STM32 did not answer recently */
} robot_state_msg_t;

typedef struct {
	uint8_t cmd;		/* ROBOT_CMD_IDLE or ROBOT_CMD_GOAL */
	float x, y, theta;
	uint8_t n_neighbours;	/* positions of the other robots and obstacles */
	float neighbours[ROBOT_MAX_NEIGHBOURS][2];
} robot_target_msg_t;

#endif /* ROBOT_MSG_H */
