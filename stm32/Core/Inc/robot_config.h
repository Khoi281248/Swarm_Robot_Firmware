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
#define CONTROL_PERIOD_MS	10		/* odometry, interpolation, tracking */
#define CONTROL_PERIOD_S	(CONTROL_PERIOD_MS / 1000.0f)
#define IMU_PERIOD_MS		5

/* ---------------- Motor speed PID (report, "PID số") ----------------
 * u(k) = u(k-1) + b0 e(k) + b1 e(k-1) + b2 e(k-2), e in wheel rad/s, u = duty,
 * output applied one period later (z^-1). Gains by pole placement on the
 * design model G(s) = 7 / (0.05 s + 1), K = K_h K_1 = 6 V * 7, dominant double
 * pole from damping 1, w_n = 100 rad/s, a4* = 0 (simulation/design_eq.py):
 *   Kp = 0.1724, Ki = 9.032, Kd = 0, T = 1 ms
 * Tested on the motors with the pid_tune bench (CLOSED_LOOP = 3), 9..28 rad/s.
 * The wheel speed is the encoder count over the last PID_SPEED_WIN_MS, updated
 * every period (at 1 ms a single period holds only ~1 count).
 * The report tested duty in [0, 1] (forward only); the robot also drives
 * backwards, so here the duty is clamped to [-1, 1]. */
#define PID_PERIOD_MS		1
#define PID_T			(PID_PERIOD_MS / 1000.0f)
#define PID_SPEED_WIN_MS	5
#define PID_KP			0.1724f
#define PID_KI			9.032f
#define PID_KD			0.0f
#define PID_B0			(PID_KP + PID_KI * PID_T / 2.0f + PID_KD / PID_T)
#define PID_B1			(-PID_KP + PID_KI * PID_T / 2.0f - 2.0f * PID_KD / PID_T)
#define PID_B2			(PID_KD / PID_T)

/* Wheel limit, report eq. (wheel_limit): v_r + R_c |w_r| <= v_rated, with
 * v_rated = 0.445 m/s (250 rpm at 6 V). If one wheel setpoint is above, both
 * are scaled by the same factor, so the path curvature is kept. */
#define V_RATED			0.445f		/* m/s */
#define WHEEL_W_MAX		(V_RATED / WHEEL_RADIUS)	/* 26.2 rad/s */
#define WHEEL_W_STOP		0.3f		/* |setpoint| below this: motor off */
/* Guard: largest duty change per PID period, 0 -> 1 in 20 ms (< tau_1 =
 * 36 ms), to soften the current step of a sudden full duty command */
#define PID_DU_MAX		0.05f

/* ---------------- Tracking (Kanayama) ----------------
 * Characteristic polynomial matched to (s + 2)^3 at v_r = 0.2 m/s:
 * kx = 2, ky = 4 / v_r^2 = 100, kth = 4 / v_r = 20 */
#define TRACK_KX		2.0f
#define TRACK_KY		100.0f
#define TRACK_KTH		20.0f

/* ---------------- Pose stabilization (polar) ----------------
 * (s + kr)(s^2 + ka s + kr^2) = (s + 2)^3: kr = 2, ka = 4.
 * The law is switched off within POSE_EPS_R (singular at r_e = 0); the
 * heading is then corrected until it is within POSE_EPS_THETA. */
#define POSE_KR			2.0f
#define POSE_KA			4.0f
/* HOLD -> ALIGN (latched, r_e is then ignored): r_e <= POSE_EPS_R, or
 * r_e <= POSE_NEAR_R for POSE_NEAR_S. The fallback is needed: near the goal
 * v_c = kr r_e gives a wheel speed of kr r_e / r_wheel, 0.24 rad/s at 2 mm,
 * below WHEEL_W_STOP, so the motors stop before r_e reaches 2 mm. */
#define POSE_EPS_R		0.002f		/* m */
#define POSE_NEAR_R		0.005f		/* m, = eps_p of the formation */
#define POSE_NEAR_S		1.0f		/* s */
#define POSE_EPS_THETA		0.06f		/* rad, ALIGN -> DONE (motors off) */
/* Guard: |w_c| of the pose law. Near r_e = 0 the polar law asks up to
 * ~12 rad/s; from rest that is full opposite duty on both motors, which
 * browned out the robot (floor test 2026-12-05). */
#define POSE_W_MAX		1.5f		/* rad/s, = TRAJ_TURN_W */

/* ---------------- Commands inside the STM32 ----------------
 * Besides the commands of hardware_protocol.h */
#define CMD_IDLE		0x00		/* stand still */
#define CMD_TURN		0x10		/* rotate on the spot, from trajectory.c */

/* ---------------- Reference generator ---------------- */
#define TRAJ_V_NOM		0.2f		/* m/s, = v_r of the tracking gains */
#define TRAJ_V_END		0.02f		/* m/s, smallest end point speed */
#define TRAJ_T_MIN		0.5f		/* s, shortest segment */
#define TRAJ_NEAR_M		0.03f		/* closer goals: stabilize directly */
#define TRAJ_WHEEL_W_MAX	(0.8f * WHEEL_W_MAX)	/* margin for the feedback */
#define TRAJ_OMEGA_MAX		3.0f		/* rad/s */
#define TRAJ_TURN_ABOVE		0.8f		/* rad, turn on the spot first */
#define TRAJ_TURN_W		1.5f		/* rad/s */
#define TRAJ_TURN_TIMEOUT	8.0f		/* s */
#define TRAJ_ABORT_M		0.25f		/* position error that stops the robot */
#define TURN_GAIN		4.0f		/* 1/s, heading feedback while turning */
/* Guard: |omega| of every command of the tracking block (tracking, turn) */
#define CMD_W_MAX		TRAJ_OMEGA_MAX

/* ---------------- Safety ---------------- */
#define LINK_TIMEOUT_MS		500		/* no valid package: stop */
#define IMU_WAIT_MS		2000		/* after reset: calibration */

#endif /* ROBOT_CONFIG_H */
