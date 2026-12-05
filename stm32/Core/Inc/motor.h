/**
 * @file    : motor.h
 * @brief   : Wheel level motor output and encoder access.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* Start PWM and encoder timers, motors off. Returns 0 on success. */
int motor_init(void);

/* duty in [-1, 1], positive drives the wheel (and the robot) forward */
void motor_set_duty(int wheel, float duty);
void motor_stop_all(void);

/* Encoder counts since the last call, positive = wheel forward.
 * Only the PID task calls this (every PID_PERIOD_MS). */
int32_t motor_encoder_delta(int wheel);

#endif /* MOTOR_H */
