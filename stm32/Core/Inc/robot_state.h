/**
 * @file    : robot_state.h
 * @brief   : Shared resources between the application tasks (defined in main.c).
 *
 *  ref_pos_mutex  : xr, yr, thetar, vr, omegar, command
 *                   written by the protocol / circle demo, read by tracking.
 *  posture_mutex  : xc, yc, thetac (current pose, odometry + IMU yaw)
 *                   written by encoder (x, y) and IMU (theta) tasks.
 *  velocity_mutex : vc, omegac (measured robot velocity),
 *                   wheel_w_meas[] (measured wheel speed, rad/s)
 *                   written by the encoder task, read by PID and protocol.
 *  cmd_mutex      : v_cmd, omega_cmd (robot velocity command)
 *                   written by tracking, read by the PID task.
 *
 * Angles are not wrapped: thetac and thetar grow continuously, so a circle
 * reference keeps a small theta error over many laps.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

enum { WHEEL_LEFT = 0, WHEEL_RIGHT = 1 };

/* idle: no command received, the robot stays still */
#define CMD_IDLE		0x00

extern xSemaphoreHandle ref_pos_mutex, posture_mutex, velocity_mutex, cmd_mutex;

extern volatile float xr, yr, thetar, vr, omegar;
extern volatile uint8_t command;

extern volatile float xc, yc, thetac;
extern volatile float vc, omegac;
extern volatile float wheel_w_meas[2];

extern volatile float v_cmd, omega_cmd;

/* set by imu_task once the IMU is configured and calibrated */
extern volatile uint8_t imu_ok;

#endif /* ROBOT_STATE_H */
