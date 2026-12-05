/**
 * @file    : robot_msg.h
 * @brief   : Data exchanged between the STM32 link and the server task.
 * Also sent as is between mesh nodes (all robots run the same firmware).
 */

#ifndef ROBOT_MSG_H
#define ROBOT_MSG_H

#include <stdint.h>

/* STM32 does not move on this command (CMD_STOP of hardware_protocol.h) */
#define ROBOT_CMD_IDLE		0x00
/* Swarm formation (report, "Trường thế"): x, y, theta is this robot's goal in
 * the formation; the ESP32 runs the potential field with the neighbours'
 * positions and sends GO_TO_POINT_FAST / STABILIZE_AT_POINT to the STM32.
 * Only between server and ESP32, never sent to the STM32. */
#define ROBOT_CMD_FORMATION	0x04
#define ROBOT_MAX_NEIGHBOURS	12

typedef struct {
	float x, y, theta, v;	/* m, m, rad, m/s */
	uint8_t link_ok;	/* 0: STM32 did not answer recently */
} robot_state_msg_t;

typedef struct {
	uint8_t cmd;		/* GO_TO_POINT_*, STABILIZE_AT_POINT, FORMATION or idle */
	float x, y, theta, v;
	uint8_t n_neighbours;	/* FORMATION: positions of the other robots */
	float neighbours[ROBOT_MAX_NEIGHBOURS][2];
} robot_target_msg_t;

#endif /* ROBOT_MSG_H */
