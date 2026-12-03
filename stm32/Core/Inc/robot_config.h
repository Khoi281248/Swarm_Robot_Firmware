/**
 * @file    : robot_config.h
 * @brief   : Robot constants: geometry, encoder, motor wiring, control periods
 * and the motor speed PID gains. All values in SI units (m, s, rad).
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ---------------- Geometry (report, mechanics chapter) ---------------- */
#define WHEEL_RADIUS		0.017f		/* r_wheel [m] */
#define R_CHASSIS		0.0385f		/* half the wheel track, b / 2 = 77 / 2 mm */

/* ---------------- Encoder ---------------- */
/* 7 PPR Hall encoder, x4 decoding (TI1 and TI2), 1:50 gearbox */
#define ENC_COUNTS_PER_REV	1400.0f
#define ENC_RAD_PER_COUNT	(6.2831853f / ENC_COUNTS_PER_REV)

/* ---------------- Motor wiring ----------------
 * Motor A: PWM TIM3 CH1 (AIN1) / CH2 (AIN2), encoder TIM2.
 * Motor B: PWM TIM3 CH4 (BIN1) / CH3 (BIN2), encoder TIM4 (swapped on the PCB).
 * Electrical forward (xIN1 = PWM, xIN2 = 0) gives positive encoder counts on
 * both motors (pid_tune step tests), but the two motors are mounted facing each
 * other: the same duty on both turns the robot on the spot. So one motor is
 * driven reversed (MOTOR_B_DIR = -1); motor_set_duty() and
 * motor_encoder_delta() apply the sign, so the rest of the code sees
 * "positive = robot forward" on both wheels.
 *
 * !!! CHECK BEFORE THE FIRST RUN ON THE GROUND (see README):
 *     - v_cmd > 0, omega_cmd = 0 must drive the robot forward. If it drives
 *       backward, flip both MOTOR_A_DIR and MOTOR_B_DIR.
 *     - omega_cmd > 0 must turn it counter-clockwise (seen from above). If it
 *       turns clockwise, flip MOTOR_LEFT_IS_A.
 */
#define MOTOR_LEFT_IS_A		1	/* 1: motor A = left wheel, 0: motor A = right */
#define MOTOR_A_DIR		1	/* +1 or -1: robot forward = this sign on motor A */
#define MOTOR_B_DIR		(-1)	/* +1 or -1: same for motor B (mounted reversed) */

/* ---------------- IMU (ICM-42670-P on I2C2) ----------------
 * Yaw rate = GYRO_Z_SIGN * gyro z. +1 if the chip z axis points up, so that a
 * counter-clockwise turn (seen from above) is positive.
 * !!! CHECK BEFORE THE FIRST RUN: turn the robot CCW by hand, thetac must grow.
 */
#define GYRO_Z_SIGN		1.0f

/* ---------------- Task periods ---------------- */
#define CONTROL_PERIOD_MS	10		/* encoder, PID, tracking */
#define CONTROL_PERIOD_S	(CONTROL_PERIOD_MS / 1000.0f)
#define IMU_PERIOD_MS		5

/* ---------------- Motor speed PID ----------------
 * Digital PID of the report, u(k) = u(k-1) + b0 e(k) + b1 e(k-1) + b2 e(k-2),
 * e in wheel rad/s, u in duty [-1, 1], output applied one period later (z^-1).
 * Fixed gains: pole placement on the 50 -> 65 % duty plant (K1 = 4.34 rad/s/V,
 * tau1 = 214 ms), double pole for tc = 50 ms (pid_tune/tune_pid.py).
 * Tested on the robot up to 13 rad/s. Above ~20 rad/s these gains oscillate
 * (pid_tune/README.md), so the wheel setpoint is limited to WHEEL_W_MAX.
 */
#define PID_B0			0.21867f
#define PID_B1			(-0.21325f)
#define PID_B2			0.01415f
#define WHEEL_W_MAX		14.0f		/* rad/s, = 0.238 m/s at the wheel */
#define WHEEL_W_STOP		0.3f		/* |setpoint| below this: motor off */

#endif /* ROBOT_CONFIG_H */
