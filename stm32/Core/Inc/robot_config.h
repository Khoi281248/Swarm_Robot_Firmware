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
/* Measured 2026-12-05: 19498 counts for 5 hand turns of the wheel (x4
 * decoding, TI1 and TI2) = 3900 counts/rev, not 7 PPR x 4 x 1:50 = 1400 as
 * assumed in the report. A floor run of 1.000 m odometry with 1400 was
 * ~0.36 m on a ruler (1400 / 3900 = 0.359). */
#define ENC_COUNTS_PER_REV	3900.0f
/* Ratio to the 1400 counts/rev the report's motor measurements and PID design
 * used: their rad/s values are ENC_SCALE times the real ones */
#define ENC_SCALE		(ENC_COUNTS_PER_REV / 1400.0f)	/* 2.786 */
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
 * Those are with 1400 counts/rev: the design model gain K was in the same too
 * high rad/s, so with the real scale Kp and Ki are multiplied by ENC_SCALE.
 * That is the same loop in encoder counts as the one tested (same poles);
 * the tested range is 3.2..10 rad/s in real units.
 * The wheel speed is the encoder count over the last PID_SPEED_WIN_MS, updated
 * every period (at 1 ms a single period holds only ~1 count).
 * The report tested duty in [0, 1] (forward only); the robot also drives
 * backwards, so here the duty is clamped to [-1, 1]. */
#define PID_PERIOD_MS		1
#define PID_T			(PID_PERIOD_MS / 1000.0f)
#define PID_SPEED_WIN_MS	5
#define PID_KP			(0.1724f * ENC_SCALE)	/* 0.480 */
#define PID_KI			(9.032f * ENC_SCALE)	/* 25.16 */
#define PID_KD			0.0f
#define PID_B0			(PID_KP + PID_KI * PID_T / 2.0f + PID_KD / PID_T)
#define PID_B1			(-PID_KP + PID_KI * PID_T / 2.0f - 2.0f * PID_KD / PID_T)
#define PID_B2			(PID_KD / PID_T)

/* Motor: GA12-N20 6 V, 100 rpm (rated, report mechanics chapter); the gear
 * ratio is ~1:139 from the measured 3900 counts/rev. No load, wheel in the
 * air, the step test at 100 % duty gave 11.7 rad/s (re-run 2026-12-08); the
 * rated 100 rpm is used as the limit.
 * Wheel speed limiter, report eq. (wheel_limiter):
 *   s = max(1, (|v| + R_c |w|) / V_RATED),  v <- v / s,  w <- w / s
 * so both wheels are scaled by the same factor and the curvature is kept. */
#define WHEEL_W_MAX		(100.0f * 6.2831853f / 60.0f)	/* 10.47 rad/s */
#define V_RATED			(WHEEL_W_MAX * WHEEL_RADIUS)	/* 0.178 m/s */
/* |setpoint| below this: motor off. Same physical speed as the 0.3 rad/s
 * tested with 1400 counts/rev */
#define WHEEL_W_STOP		(0.3f / ENC_SCALE)	/* 0.108 rad/s */
/* Guard: largest duty change per PID period, 0 -> 1 in 20 ms (< tau_1 =
 * 36 ms), to soften the current step of a sudden full duty command */
#define PID_DU_MAX		0.05f

/* ---------------- Tracking (Kanayama) ----------------
 * Characteristic polynomial matched to (s + 2)^3 at v_r = TRAJ_V_NOM =
 * 0.8 V_RATED ~ 0.14 m/s: kx = 2, ky = 4 / v_r^2 = 204, kth = 4 / v_r = 28.6 */
#define TRACK_V_R		0.14f
#define TRACK_KX		2.0f
#define TRACK_KY		(4.0f / (TRACK_V_R * TRACK_V_R))	/* 204 */
#define TRACK_KTH		(4.0f / TRACK_V_R)			/* 28.6 */

/* ---------------- Pose stabilization (polar) ----------------
 * (s + kr)(s^2 + ka s + kr^2) = (s + 2)^3: kr = 2, ka = 4.
 * The law is switched off within POSE_EPS_R (singular at r_e = 0); the
 * heading is then corrected until it is within POSE_EPS_THETA. */
#define POSE_KR			2.0f
#define POSE_KA			4.0f
/* HOLD -> ALIGN (latched, r_e is then ignored): r_e <= POSE_EPS_R, or
 * r_e <= POSE_NEAR_R for POSE_NEAR_S. Near the goal v_c = kr r_e gives a
 * wheel speed of kr r_e / r_wheel, 0.24 rad/s at 2 mm, close to WHEEL_W_STOP
 * and to the static friction of the gearbox: the motors may stop before
 * r_e reaches 2 mm, hence the fallback. */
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
/* m/s, = v_r of the tracking gains, 80 % of V_RATED. Segments are stretched
 * until the peak wheel speed is <= TRAJ_WHEEL_W_MAX; feedback beyond the 20 %
 * margin is handled by the wheel speed limiter (pid.c) */
#define TRAJ_V_NOM		TRACK_V_R
#define TRAJ_V_END		0.02f		/* m/s, smallest end point speed */
#define TRAJ_T_MIN		0.5f		/* s, shortest segment */
#define TRAJ_NEAR_M		0.03f		/* closer EXACT goals: stabilize directly */
/* Closer FAST goals: stabilize directly. Small, since the ESP32 sends the next
 * point of the potential field every link period, only a few cm ahead */
#define TRAJ_NEAR_FAST_M	0.005f
#define TRAJ_WHEEL_W_MAX	(0.8f * WHEEL_W_MAX)	/* margin for the feedback */
#define TRAJ_OMEGA_MAX		3.0f		/* rad/s */
#define TRAJ_TURN_W		1.5f		/* rad/s, ALIGN */
#define TRAJ_TURN_TIMEOUT	8.0f		/* s */
#define TRAJ_ABORT_M		0.25f		/* position error that stops the robot */
#define TURN_GAIN		4.0f		/* 1/s, heading feedback while turning */
/* Guard: |omega| of every command of the tracking block (tracking, turn) */
#define CMD_W_MAX		TRAJ_OMEGA_MAX

/* ---------------- Safety ---------------- */
#define LINK_TIMEOUT_MS		500		/* no valid package: stop */
#define IMU_WAIT_MS		2000		/* after reset: calibration */

#endif /* ROBOT_CONFIG_H */
