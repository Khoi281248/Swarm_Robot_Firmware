/**
 * @file    : trajectory.c
 * @brief   : Reference generator: Hermite cubic spline between the current
 * reference and the goal (report, section "interpolation").
 *
 *   new goal --> [TURN] --> TRACK (spline) --> HOLD (pose stabilization)
 *            --> ALIGN (turn on the spot) --> DONE (motors off)
 *
 *   HOLD runs the polar law until r_e <= POSE_EPS_R (or <= POSE_NEAR_R for
 *   POSE_NEAR_S); ALIGN then ignores the position and only turns, with a
 *   heading reference ramped at TRAJ_TURN_W, until |theta_e| < POSE_EPS_THETA;
 *   DONE switches the controller off. Every step is latched: no return to an
 *   earlier one without a new goal.
 *   STABILIZE_AT_POINT goes straight to HOLD.
 *   HOLD and the virtual robot: the polar law drives phi_e -> 0, i.e. it
 *   approaches the goal from in front of it, backwards. A robot behind the
 *   goal (x_e < 0 in the goal frame, where every tracking segment ends) sits
 *   at phi_e = +-pi, where phi_e jumps and w_c = -+2 pi kr (~6 rad/s). There
 *   the law runs on the virtual robot (heading + pi, goal heading + pi): it
 *   sees phi~_e ~ 0 and drives forward. The side is chosen once, on entry.
 *   Reverse driving (report, "Bám quỹ đạo khi robot lùi"): a GO_TO_POINT_EXACT
 *   goal behind the robot with v < 0 is planned for the virtual robot,
 *   heading + pi and speed -v > 0. The spline tangents m = v (cos, sin) are
 *   the same for the real and the virtual robot, so the interpolation is
 *   unchanged; the reference carries reverse = 1 and the tracking block
 *   converts the command back.
 *   TURN is used from standstill when the goal is far off the current heading:
 *   the stable tracking law needs v_r > 0 and cannot follow a spline that
 *   starts backwards (cusp).
 *   The segment starts at the current reference, not the measured posture, when
 *   the robot is already tracking, so the tracking error is kept.
 *
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "hardware_protocol.h"
#include "control_law.h"
#include "robot_config.h"
#include "trajectory.h"

#define PI_F		3.14159265f

#define wrap_pi ctrl_wrap_pi

/* heading of the robot (real = 0) or of the virtual robot (reverse = 1) */
static float heading(float theta_real, int reverse)
{
	return reverse ? theta_real + PI_F : theta_real;
}

void traj_init(traj_t *tr)
{
	*tr = (traj_t){ .phase = TRAJ_IDLE };
}

/* Spline value, first and second derivative with respect to time */
static void spline_eval(const traj_t *tr, float t, float p[2], float v[2], float a[2])
{
	float T = tr->dt;
	float s = t / T, s2 = s * s, s3 = s2 * s;

	for (int i = 0; i < 2; i++) {
		float p0 = tr->p0[i], p1 = tr->p1[i];
		float m0 = tr->m0[i], m1 = tr->m1[i];

		p[i] = (2 * s3 - 3 * s2 + 1) * p0 + (s3 - 2 * s2 + s) * T * m0
		     + (-2 * s3 + 3 * s2) * p1 + (s3 - s2) * T * m1;
		v[i] = (6 * s2 - 6 * s) * (p0 - p1) / T
		     + (3 * s2 - 4 * s + 1) * m0 + (3 * s2 - 2 * s) * m1;
		a[i] = (12 * s - 6) * (p0 - p1) / (T * T)
		     + (6 * s - 4) * m0 / T + (6 * s - 2) * m1 / T;
	}
}

static void spline_reference(traj_t *tr, float t)
{
	float p[2], v[2], a[2];

	spline_eval(tr, t, p, v, a);
	float v2 = v[0] * v[0] + v[1] * v[1];

	tr->ref.cmd = GO_TO_POINT_EXACT;
	tr->ref.x = p[0];
	tr->ref.y = p[1];
	tr->ref.v = sqrtf(v2);
	if (v2 > 1e-6f) {
		/* keep theta continuous: add the wrapped change */
		tr->ref.theta += wrap_pi(atan2f(v[1], v[0]) - tr->ref.theta);
		float w = (v[0] * a[1] - v[1] * a[0]) / v2;
		tr->ref.omega = fmaxf(-TRAJ_OMEGA_MAX, fminf(TRAJ_OMEGA_MAX, w));
	} else {
		tr->ref.omega = 0.0f;
	}
}

/* Highest wheel speed the segment asks for, sampled */
static float spline_peak_wheel_speed(const traj_t *tr)
{
	float peak = 0.0f;

	for (int k = 0; k <= 20; k++) {
		float p[2], v[2], a[2];

		spline_eval(tr, tr->dt * k / 20.0f, p, v, a);
		float v2 = v[0] * v[0] + v[1] * v[1];
		float w = v2 > 1e-6f ? (v[0] * a[1] - v[1] * a[0]) / v2 : 0.0f;
		float wheel = (sqrtf(v2) + R_CHASSIS * fabsf(w)) / WHEEL_RADIUS;
		peak = fmaxf(peak, wheel);
	}
	return peak;
}

/* Pose stabilization at (x, y, theta) from the robot position (xc, yc) */
static void hold(traj_t *tr, float x, float y, float theta, float xc, float yc)
{
	/* x_e of the robot in the goal frame; < 0: behind, use the virtual robot */
	int rev = cosf(theta) * (xc - x) + sinf(theta) * (yc - y) < 0.0f;

	tr->phase = TRAJ_HOLD;
	tr->hold_x = x;
	tr->hold_y = y;
	tr->hold_theta = theta;
	tr->near_t = 0.0f;
	tr->reverse = (uint8_t)rev;
	tr->ref = (traj_ref_t){ .cmd = STABILIZE_AT_POINT, .reverse = (uint8_t)rev,
		.x = x, .y = y, .theta = heading(theta, rev) };
}

/* Start turning on the spot from thetac to the final heading (real robot) */
static void align(traj_t *tr, float xc, float yc, float thetac)
{
	tr->phase = TRAJ_ALIGN;
	tr->reverse = 0;
	tr->turn_end = thetac + wrap_pi(tr->hold_theta - thetac);
	tr->turn_t = 0.0f;
	tr->ref = (traj_ref_t){ .cmd = CMD_TURN, .x = xc, .y = yc, .theta = thetac };
}

/* Move the heading reference towards turn_end at TRAJ_TURN_W */
static void turn_ramp(traj_t *tr, float step)
{
	float left = tr->turn_end - tr->ref.theta;
	float d = fmaxf(-TRAJ_TURN_W * step, fminf(TRAJ_TURN_W * step, left));

	tr->ref.theta += d;
	tr->ref.omega = d / step;
	tr->turn_t += step;
}

static void stand(traj_t *tr, traj_phase_t phase)
{
	tr->phase = phase;
	tr->reverse = 0;
	tr->ref.cmd = CMD_IDLE;
	tr->ref.reverse = 0;
	tr->ref.v = tr->ref.omega = 0.0f;
}

/* Plan the spline from (start, heading, speed) to the goal. theta and speed
 * are of the virtual robot when rev = 1 (speed >= 0 in both cases). */
static void plan_segment(traj_t *tr, float x, float y, float theta, float speed, int rev)
{
	const traj_goal_t *g = &tr->goal;
	float dx = g->x - x, dy = g->y - y;
	float dist = sqrtf(dx * dx + dy * dy);
	int exact = (g->cmd == GO_TO_POINT_EXACT);

	if (dist < TRAJ_NEAR_M) {
		hold(tr, g->x, g->y, exact ? g->theta : heading(theta, rev), x, y);
		return;
	}
	float bearing = atan2f(dy, dx);
	/* end point of the virtual robot: theta~ = theta + pi, v~ = -v */
	float theta1 = exact ? heading(g->theta, rev) : bearing;
	float v1 = exact ? (rev ? -g->v : g->v) : TRAJ_V_END;
	v1 = fmaxf(TRAJ_V_END, fminf(v1, TRAJ_V_NOM));
	float v0 = fmaxf(speed, TRAJ_V_END);

	tr->p0[0] = x;
	tr->p0[1] = y;
	tr->p1[0] = g->x;
	tr->p1[1] = g->y;
	tr->m0[0] = v0 * cosf(theta);
	tr->m0[1] = v0 * sinf(theta);
	tr->m1[0] = v1 * cosf(theta1);
	tr->m1[1] = v1 * sinf(theta1);
	tr->theta_end = exact ? g->theta : heading(theta1, rev);
	tr->reverse = (uint8_t)rev;

	/* mean speed 2/3 of nominal, then stretch until the wheels can follow */
	tr->dt = fmaxf(TRAJ_T_MIN, 1.5f * dist / TRAJ_V_NOM);
	for (int i = 0; i < 6 && spline_peak_wheel_speed(tr) > TRAJ_WHEEL_W_MAX; i++)
		tr->dt *= 1.25f;

	tr->t = 0.0f;
	tr->phase = TRAJ_TRACK;
	tr->ref.theta = theta;
	tr->ref.reverse = (uint8_t)rev;
	spline_reference(tr, 0.0f);
}

static void new_goal(traj_t *tr, float xc, float yc, float thetac)
{
	const traj_goal_t *g = &tr->goal;

	if (g->cmd == STABILIZE_AT_POINT) {
		hold(tr, g->x, g->y, g->theta, xc, yc);
		return;
	}
	if (g->cmd != GO_TO_POINT_EXACT && g->cmd != GO_TO_POINT_FAST) {
		stand(tr, TRAJ_IDLE);
		return;
	}
	/* p_k, theta_k: from the interpolation while tracking (keeps the
	 * tracking error), else the measured posture */
	int tracking = (tr->phase == TRAJ_TRACK);
	ctrl_pose_t from = tracking
		? (ctrl_pose_t){ tr->ref.x, tr->ref.y, heading(tr->ref.theta, tr->reverse) }
		: (ctrl_pose_t){ xc, yc, thetac };
	int rev = (g->cmd == GO_TO_POINT_EXACT) && ctrl_need_reverse(&from, g->x, g->y, g->v);

	if (tracking && rev == tr->reverse) {
		float off = wrap_pi(atan2f(g->y - tr->ref.y, g->x - tr->ref.x) - tr->ref.theta);
		if (fabsf(off) < PI_F / 2) {
			plan_segment(tr, tr->ref.x, tr->ref.y, tr->ref.theta, tr->ref.v, rev);
			return;
		}
	}
	float dx = g->x - xc, dy = g->y - yc;
	float th = heading(thetac, rev);
	float off = wrap_pi(atan2f(dy, dx) - th);

	if (dx * dx + dy * dy >= TRAJ_NEAR_M * TRAJ_NEAR_M && fabsf(off) > TRAJ_TURN_ABOVE) {
		/* turn the (virtual) robot towards the goal first */
		tr->phase = TRAJ_TURN;
		tr->reverse = (uint8_t)rev;
		tr->turn_end = th + off;
		tr->turn_t = 0.0f;
		tr->ref = (traj_ref_t){ .cmd = CMD_TURN, .reverse = (uint8_t)rev,
			.x = xc, .y = yc, .theta = th };
		return;
	}
	plan_segment(tr, xc, yc, th, 0.0f, rev);
}

static int goal_changed(const traj_goal_t *a, const traj_goal_t *b)
{
	if (a->cmd != b->cmd)
		return 1;
	if (a->cmd == CMD_IDLE)
		return 0;
	return fabsf(a->x - b->x) > 1e-4f || fabsf(a->y - b->y) > 1e-4f
		|| fabsf(a->theta - b->theta) > 1e-4f || fabsf(a->v - b->v) > 1e-4f;
}

void traj_update(traj_t *tr, const traj_goal_t *goal,
		float xc, float yc, float thetac, float step)
{
	if (goal_changed(goal, &tr->goal)) {
		tr->goal = *goal;
		new_goal(tr, xc, yc, thetac);
		return;
	}
	switch (tr->phase) {
	case TRAJ_TURN: {
		float th = heading(thetac, tr->reverse);

		turn_ramp(tr, step);
		if (fabsf(wrap_pi(tr->turn_end - th)) < 0.15f)
			plan_segment(tr, xc, yc, th, 0.0f, tr->reverse);
		else if (tr->turn_t > TRAJ_TURN_TIMEOUT)
			stand(tr, TRAJ_FAULT);
		break;
	}
	case TRAJ_TRACK: {
		float ex = tr->ref.x - xc, ey = tr->ref.y - yc;

		if (ex * ex + ey * ey > TRAJ_ABORT_M * TRAJ_ABORT_M) {
			stand(tr, TRAJ_FAULT);
			break;
		}
		tr->t += step;
		if (tr->t >= tr->dt)
			hold(tr, tr->p1[0], tr->p1[1], tr->theta_end, xc, yc);
		else
			spline_reference(tr, tr->t);
		break;
	}
	case TRAJ_HOLD: {
		float r = hypotf(xc - tr->hold_x, yc - tr->hold_y);

		tr->near_t = (r <= POSE_NEAR_R) ? tr->near_t + step : 0.0f;
		if (r <= POSE_EPS_R || tr->near_t >= POSE_NEAR_S)
			align(tr, xc, yc, thetac);
		break;
	}
	case TRAJ_ALIGN:
		turn_ramp(tr, step);
		if (fabsf(wrap_pi(tr->hold_theta - thetac)) < POSE_EPS_THETA)
			stand(tr, TRAJ_DONE);
		else if (tr->turn_t > TRAJ_TURN_TIMEOUT)
			stand(tr, TRAJ_FAULT);
		break;
	default:
		break;
	}
}
