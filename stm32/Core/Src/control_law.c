/**
 * @file    : control_law.c
 * @brief   : Pure math of the robot control laws, see control_law.h.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "control_law.h"

float ctrl_wrap_pi(float a)
{
	a = atan2f(sinf(a), cosf(a));
	/* atan2f gives [-pi, pi]: map -pi to pi so the range is (-pi, pi] */
	return (a <= -CTRL_PI) ? CTRL_PI : a;
}

ctrl_vel_t ctrl_tracking(const ctrl_pose_t *ref, float v_r, float omega_r,
		const ctrl_pose_t *cur, float kx, float ky, float kth, ctrl_err_t *err)
{
	float dx = ref->x - cur->x, dy = ref->y - cur->y;
	float ct = cosf(cur->theta), st = sinf(cur->theta);
	ctrl_err_t e = {
		.xe = ct * dx + st * dy,
		.ye = -st * dx + ct * dy,
		.thetae = ctrl_wrap_pi(ref->theta - cur->theta),
	};
	ctrl_vel_t out = {
		.v = kx * e.xe + v_r * cosf(e.thetae),
		.omega = omega_r + v_r * (ky * e.ye + kth * sinf(e.thetae)),
	};

	if (err)
		*err = e;
	return out;
}

ctrl_pose_t ctrl_reverse_pose(const ctrl_pose_t *p)
{
	return (ctrl_pose_t){ p->x, p->y, p->theta + CTRL_PI };
}

ctrl_vel_t ctrl_reverse_vel(ctrl_vel_t v)
{
	return (ctrl_vel_t){ -v.v, v.omega };
}

int ctrl_need_reverse(const ctrl_pose_t *from, float x1, float y1)
{
	float along = (x1 - from->x) * cosf(from->theta) + (y1 - from->y) * sinf(from->theta);

	return along < 0.0f;
}

float ctrl_clamp(float a, float m)
{
	return (a > m) ? m : (a < -m) ? -m : a;
}

int ctrl_pose(const ctrl_pose_t *ref, const ctrl_pose_t *cur, float kr, float ka,
		float eps_r, float eps_theta, float w_max, ctrl_vel_t *out, ctrl_err_t *err)
{
	float dx = cur->x - ref->x, dy = cur->y - ref->y;
	float ct = cosf(ref->theta), st = sinf(ref->theta);
	ctrl_err_t e = {
		.xe = ct * dx + st * dy,
		.ye = -st * dx + ct * dy,
		.thetae = ctrl_wrap_pi(cur->theta - ref->theta),
	};
	int done = 0;

	e.re = sqrtf(e.xe * e.xe + e.ye * e.ye);
	if (e.re <= eps_r) {
		/* phi_e = atan2(y_e, x_e) is undefined here: polar law off */
		out->v = 0.0f;
		if (fabsf(e.thetae) < eps_theta) {
			out->omega = 0.0f;
			done = 1;
		} else {
			/* theta_e, not sin(theta_e): no stuck point at pi */
			out->omega = -ka * e.thetae;
		}
	} else {
		e.phie = atan2f(e.ye, e.xe);
		e.alphae = ctrl_wrap_pi(e.thetae - e.phie);
		float ca = cosf(e.alphae);
		/* sin(alpha_e) / alpha_e, = 1 at alpha_e = 0 */
		float sinc = fabsf(e.alphae) > 1e-6f ? sinf(e.alphae) / e.alphae : 1.0f;

		out->v = -kr * e.re * ca;
		out->omega = -ka * e.alphae - kr * ca * sinc * (e.alphae - e.phie);
	}
	/* guard: scale v and w together, the curvature w / v of the path stays
	 * (clipping w alone made the robot circle the goal) and so does the sign
	 * of dV/dt: the kinematics are linear in (v, w), dV/dt scales by s > 0 */
	if (w_max > 0.0f && fabsf(out->omega) > w_max) {
		float s = w_max / fabsf(out->omega);
		out->v *= s;
		out->omega *= s;
	}
	if (err)
		*err = e;
	return done;
}
