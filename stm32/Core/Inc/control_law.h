/**
 * @file    : control_law.h
 * @brief   : Pure math of the robot control laws (report, chapter "Điều khiển
 * robot"). No HAL or RTOS, so the same code is unit tested on the host
 * (test/test_control.c).
 *
 *   ctrl_tracking()   Kanayama stable tracking, eq. (track_ctrl)
 *   ctrl_reverse_*    virtual robot for driving backwards (sec. reverse)
 *   ctrl_pose()       polar pose stabilization (Lages & Hemerly, kr, kalpha)
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#ifndef CONTROL_LAW_H
#define CONTROL_LAW_H

#define CTRL_PI		3.14159265f

typedef struct {
	float x, y, theta;
} ctrl_pose_t;

typedef struct {
	float v, omega;
} ctrl_vel_t;

/* error configuration, kept for debugging and tests */
typedef struct {
	float xe, ye, thetae;	/* tracking: robot frame; pose: target frame */
	float re, phie, alphae;	/* pose stabilization only */
} ctrl_err_t;

/* Wrap an angle to (-pi, pi] */
float ctrl_wrap_pi(float a);

/* Kanayama controller:
 *   p_e = R(theta_c) (p_r - p_c), theta_e wrapped to (-pi, pi]
 *   v_c = kx x_e + v_r cos(theta_e)
 *   w_c = w_r + v_r (ky y_e + kth sin(theta_e)) */
ctrl_vel_t ctrl_tracking(const ctrl_pose_t *ref, float v_r, float omega_r,
		const ctrl_pose_t *cur, float kx, float ky, float kth, ctrl_err_t *err);

/* Reverse driving: the virtual robot has the same position, heading + pi,
 * v~ = -v, w~ = w. The same map converts the virtual command back. */
ctrl_pose_t ctrl_reverse_pose(const ctrl_pose_t *p);
ctrl_vel_t ctrl_reverse_vel(ctrl_vel_t v);

/* (x_{k+1} - x_k) cos(theta_k) + (y_{k+1} - y_k) sin(theta_k) < 0: the
 * target is behind the robot and is reached backwards */
int ctrl_need_reverse(const ctrl_pose_t *from, float x1, float y1);

/* Polar pose stabilization towards ref:
 *   p_e = R(theta_r) (p_c - p_r), r_e, phi_e = atan2(y_e, x_e),
 *   alpha_e = wrap(theta_e - phi_e)
 *   v_c = -kr r_e cos(alpha_e)
 *   w_c = -ka alpha_e - kr cos(alpha_e) sin(alpha_e)/alpha_e (alpha_e - phi_e)
 * Lages & Hemerly (2001), class (2,0), from V = 1/2 (r_e^2 + phi_e^2 + alpha_e^2)
 * (lambda = h = 1); sin(alpha_e)/alpha_e = 1 at alpha_e = 0.
 * The law is singular at r_e = 0: for r_e <= eps_r it is switched off
 * (v_c = 0) and only the heading is corrected, w_c = -ka theta_e, until
 * |theta_e| < eps_theta. Returns 1 when both are within tolerance.
 * w_max > 0 limits |w_c| (guard: near r_e = 0 the law asks up to
 * ka pi + 2 pi kr ~ 25 rad/s whatever r_e is; a full opposite duty spin
 * from rest browns out the robot). v_c and w_c are scaled by the same
 * s = w_max / |w_c| <= 1: same path curvature, dV/dt scaled by s, so the
 * Lyapunov argument holds; w_max <= 0: no limit. */
int ctrl_pose(const ctrl_pose_t *ref, const ctrl_pose_t *cur, float kr, float ka,
		float eps_r, float eps_theta, float w_max, ctrl_vel_t *out, ctrl_err_t *err);

/* Clamp a to [-m, m] */
float ctrl_clamp(float a, float m);

#endif /* CONTROL_LAW_H */
