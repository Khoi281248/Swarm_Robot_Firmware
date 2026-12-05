/**
 * @file    : test_host.c
 * @brief   : Host tests of the pure C parts of the STM32 firmware: control laws
 * (control_law.c), interpolation (trajectory.c) and the UART package codec
 * (shared/src/hardware_protocol.c). Driven by run_tests.py, which compares the
 * numbers with the Python simulations of the report.
 *
 *   test_host kan    < "xr yr thr vr wr xc yc thc" lines  -> "v w"
 *   test_host pose   < "xr yr thr xc yc thc" lines         -> "v w done"
 *   test_host spline                                       -> segment dumps
 *   test_host sim                                          -> closed loop checks
 *   test_host proto                                        -> codec checks
 *   test_host frame  < "id cmd ack b0..b7" lines           -> hex frame
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "control_law.h"
#include "hardware_protocol.h"
#include "robot_config.h"
#include "software_crc.h"
#include "trajectory.h"

static int failures;

#define CHECK(cond, ...) do { \
	if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
		printf(__VA_ARGS__); printf("\n"); } \
} while (0)

/* ---------------------------------------------------------------- */
static void run_kan(void)
{
	ctrl_pose_t r, c;
	float vr, wr;

	while (scanf("%f %f %f %f %f %f %f %f", &r.x, &r.y, &r.theta, &vr, &wr,
			&c.x, &c.y, &c.theta) == 8) {
		ctrl_vel_t o = ctrl_tracking(&r, vr, wr, &c, TRACK_KX, TRACK_KY, TRACK_KTH, NULL);
		printf("%.7g %.7g\n", o.v, o.omega);
	}
}

static void run_pose(void)
{
	ctrl_pose_t r, c;

	while (scanf("%f %f %f %f %f %f", &r.x, &r.y, &r.theta, &c.x, &c.y, &c.theta) == 6) {
		ctrl_vel_t o;
		/* the law itself, no clamp: compared with pose_sim.py */
		int done = ctrl_pose(&r, &c, POSE_KR, POSE_KA, POSE_EPS_R, POSE_EPS_THETA, 0.0f, &o, NULL);
		printf("%.7g %.7g %d\n", o.v, o.omega, done);
	}
}

/* ---------------------------------------------------------------- */
/* Unicycle with midpoint heading, as in the Python simulations */
static void unicycle(ctrl_pose_t *p, ctrl_vel_t u, float dt)
{
	float th = p->theta + 0.5f * u.omega * dt;
	p->x += u.v * cosf(th) * dt;
	p->y += u.v * sinf(th) * dt;
	p->theta += u.omega * dt;
}

/* same as tracking.c control(): the firmware law incl. reverse mapping */
static ctrl_vel_t firmware_command(const traj_ref_t *ref, const ctrl_pose_t *cur)
{
	ctrl_pose_t r = { ref->x, ref->y, ref->theta };
	ctrl_pose_t c = ref->reverse ? ctrl_reverse_pose(cur) : *cur;
	ctrl_vel_t o = { 0, 0 };

	switch (ref->cmd) {
	case GO_TO_POINT_EXACT:
	case GO_TO_POINT_FAST:
		o = ctrl_tracking(&r, ref->v, ref->omega, &c, TRACK_KX, TRACK_KY, TRACK_KTH, NULL);
		break;
	case STABILIZE_AT_POINT:
		ctrl_pose(&r, &c, POSE_KR, POSE_KA, POSE_EPS_R, POSE_EPS_THETA, POSE_W_MAX, &o, NULL);
		break;
	case CMD_TURN:
		o.omega = ref->omega + TURN_GAIN * ctrl_wrap_pi(r.theta - c.theta);
		break;
	default:
		return o;
	}
	o.omega = ctrl_clamp(o.omega, CMD_W_MAX);
	return ref->reverse ? ctrl_reverse_vel(o) : o;
}

/* Wheel speed control: setpoints below WHEEL_W_STOP switch the motor off */
static ctrl_vel_t with_deadband(ctrl_vel_t u)
{
	float wr = (u.v + R_CHASSIS * u.omega) / WHEEL_RADIUS;
	float wl = (u.v - R_CHASSIS * u.omega) / WHEEL_RADIUS;

	wr = fabsf(wr) < WHEEL_W_STOP ? 0.0f : wr;
	wl = fabsf(wl) < WHEEL_W_STOP ? 0.0f : wl;
	return (ctrl_vel_t){ WHEEL_RADIUS * (wr + wl) / 2, WHEEL_RADIUS * (wr - wl) / (2 * R_CHASSIS) };
}

/* Goal -> interpolation -> tracking / pose -> unicycle, at CONTROL_PERIOD_S.
 * Returns the final pose; *min_v / *max_v are the extreme commanded v */
static ctrl_pose_t closed_loop(ctrl_pose_t p, const traj_goal_t *g, float t_end,
		float *min_v, float *max_v, int *saw_reverse, FILE *log)
{
	traj_t tr;
	float dt = CONTROL_PERIOD_S;

	traj_init(&tr);
	*min_v = 1e9f;
	*max_v = -1e9f;
	*saw_reverse = 0;
	for (float t = 0; t < t_end; t += dt) {
		traj_update(&tr, g, p.x, p.y, p.theta, dt);
		ctrl_vel_t u = firmware_command(&tr.ref, &p);
		if (tr.ref.reverse)
			*saw_reverse = 1;
		if (tr.ref.cmd == GO_TO_POINT_EXACT || tr.ref.cmd == GO_TO_POINT_FAST) {
			*min_v = fminf(*min_v, u.v);
			*max_v = fmaxf(*max_v, u.v);
		}
		if (log)
			fprintf(log, "%.3f %.4f %.4f %.4f %d %d %.4f %.4f\n", t, p.x, p.y,
					p.theta, tr.ref.cmd, tr.ref.reverse, u.v, u.omega);
		unicycle(&p, u, dt);
	}
	return p;
}

static float dist(ctrl_pose_t p, float x, float y)
{
	return hypotf(p.x - x, p.y - y);
}

static void run_sim(void)
{
	float mn, mx;
	int rev;

	/* 1. Kanayama on the report's circle (v_r = 0.2 m/s), start off the path */
	{
		const float R = 0.3f, V = 0.2f, W = V / R, dt = 0.001f;
		ctrl_pose_t p = { 0.05f, -0.05f, 0.3f };
		float err_end = 0;
		for (float t = 0; t < 10.0f; t += dt) {
			float ph = W * t;
			ctrl_pose_t r = { R * sinf(ph), R * (1 - cosf(ph)), ph };
			ctrl_vel_t u = ctrl_tracking(&r, V, W, &p, TRACK_KX, TRACK_KY, TRACK_KTH, NULL);
			unicycle(&p, u, dt);
			err_end = dist(p, r.x, r.y);
		}
		printf("circle: final position error %.5f m\n", err_end);
		CHECK(err_end < 1e-3f, "circle tracking did not converge (%.4f)", err_end);
	}

	/* 2. Pose stabilization from the pose_sim.py start configurations */
	{
		const float C = 0.5f, S = 0.3f;
		const ctrl_pose_t starts[] = {
			{ C - S, C, 0.0f }, { C, C + S, -CTRL_PI / 2 },
			{ C + S, C, CTRL_PI }, { C - S * 0.70710678f, C - S * 0.70710678f, CTRL_PI / 8 - 1 },
		};
		ctrl_pose_t goal = { C, C, 0.0f };
		for (unsigned i = 0; i < sizeof(starts) / sizeof(starts[0]); i++) {
			ctrl_pose_t p = starts[i];
			int done = 0;
			float t;
			for (t = 0; t < 15.0f && !done; t += 0.001f) {
				ctrl_vel_t u;
				done = ctrl_pose(&goal, &p, POSE_KR, POSE_KA, POSE_EPS_R,
						POSE_EPS_THETA, POSE_W_MAX, &u, NULL);
				unicycle(&p, u, 0.001f);
			}
			float e = dist(p, goal.x, goal.y);
			float eth = ctrl_wrap_pi(p.theta - goal.theta);
			printf("pose %u: done=%d t=%.2f s r_e=%.4f m theta_e=%.3f rad\n", i, done, t, e, eth);
			CHECK(done && e <= POSE_EPS_R + 1e-4f && fabsf(eth) < POSE_EPS_THETA,
					"pose %u did not converge", i);
		}
	}

	/* 2b. Guard: near-goal starts as on the floor test (overshoot by a few mm,
	 * heading up to pi off). |w| must stay within POSE_W_MAX at every step. */
	{
		ctrl_pose_t goal = { 0.0f, 0.0f, 0.0f };
		const float rs[] = { 0.006f, 0.01f, 0.02f, 0.05f };
		int n = 0, conv = 0, over = 0;
		float worst_t = 0, w_peak = 0;
		for (unsigned i = 0; i < sizeof(rs) / sizeof(rs[0]); i++)
			for (int a = 0; a < 12; a++)
				for (int h = 0; h < 12; h++) {
					float ang = 2 * CTRL_PI * a / 12, th = -CTRL_PI + 2 * CTRL_PI * h / 12 + 0.01f;
					ctrl_pose_t p = { rs[i] * cosf(ang), rs[i] * sinf(ang), th };
					int done = 0;
					float t;
					for (t = 0; t < 20.0f && !done; t += 0.001f) {
						ctrl_vel_t u;
						done = ctrl_pose(&goal, &p, POSE_KR, POSE_KA, POSE_EPS_R,
								POSE_EPS_THETA, POSE_W_MAX, &u, NULL);
						w_peak = fmaxf(w_peak, fabsf(u.omega));
						over += fabsf(u.omega) > POSE_W_MAX + 1e-6f;
						unicycle(&p, u, 0.001f);
					}
					n++;
					if (done) {
						conv++;
						worst_t = fmaxf(worst_t, t);
					}
				}
		printf("pose guard: %d near-goal starts (r 6..50 mm, any heading): "
				"converged %d, slowest %.2f s, peak |w| %.3f rad/s (cap %.1f)\n",
				n, conv, worst_t, w_peak, POSE_W_MAX);
		CHECK(over == 0, "pose |w| above POSE_W_MAX in %d steps", over);
		CHECK(conv == n, "%d near-goal starts did not converge in 20 s", n - conv);
	}

	/* 3. Full chain, forward EXACT goal */
	{
		traj_goal_t g = { GO_TO_POINT_EXACT, 0.4f, 0.2f, 0.5f, 0.1f };
		ctrl_pose_t p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 8.0f, &mn, &mx, &rev, NULL);
		printf("exact fwd: end (%.4f %.4f %.3f) min v %.3f max v %.3f reverse %d\n",
				p.x, p.y, p.theta, mn, mx, rev);
		CHECK(dist(p, g.x, g.y) < 0.006f && fabsf(ctrl_wrap_pi(p.theta - g.theta)) < 0.07f,
				"forward exact goal not reached");
		CHECK(!rev && mn > -1e-3f, "forward goal drove backwards");
	}

	/* 4. Reverse: goal behind the robot (report sec. reverse) */
	{
		FILE *log = fopen("reverse_log.txt", "w");
		traj_goal_t g = { GO_TO_POINT_EXACT, -0.4f, 0.1f, 0.0f, -0.1f };
		ctrl_pose_t p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 8.0f, &mn, &mx, &rev, log);
		if (log)
			fclose(log);
		printf("exact rev: end (%.4f %.4f %.3f) min v %.3f max v %.3f reverse %d\n",
				p.x, p.y, p.theta, mn, mx, rev);
		CHECK(rev, "reverse mode not used");
		CHECK(mx < 1e-3f, "reverse goal commanded v > 0 while tracking (%.3f)", mx);
		CHECK(dist(p, g.x, g.y) < 0.006f && fabsf(ctrl_wrap_pi(p.theta - g.theta)) < 0.07f,
				"reverse goal not reached");
	}

	/* 5. Goal behind, v >= 0: reverse as well, the direction is from the
	 * geometry only (no turn on the spot) */
	{
		traj_goal_t g = { GO_TO_POINT_EXACT, -0.4f, 0.1f, 0.0f, 0.1f };
		ctrl_pose_t p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 8.0f, &mn, &mx, &rev, NULL);
		printf("behind, v>0: end (%.4f %.4f %.3f) reverse %d max v %.3f\n",
				p.x, p.y, p.theta, rev, mx);
		CHECK(rev && mx < 1e-3f, "goal behind not reached backwards");
		CHECK(dist(p, g.x, g.y) < 0.006f && fabsf(ctrl_wrap_pi(p.theta - g.theta)) < 0.07f,
				"goal not reached");
	}

	/* 6. v < 0 but the goal is in front: forwards */
	{
		traj_goal_t g = { GO_TO_POINT_EXACT, 0.4f, 0.0f, 0.0f, -0.1f };
		ctrl_pose_t p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 8.0f, &mn, &mx, &rev, NULL);
		printf("front, v<0: end (%.4f %.4f %.3f) reverse %d\n", p.x, p.y, p.theta, rev);
		CHECK(!rev, "reverse used although the goal is in front");
		CHECK(dist(p, g.x, g.y) < 0.006f, "goal not reached");
	}

	/* 6b. Goal 80 deg to the side: tracked at once, no turn on the spot, so
	 * the robot moves from the first periods on */
	{
		traj_goal_t g = { GO_TO_POINT_FAST, 0.05f, 0.3f, 0, 0 };
		traj_t tr;
		ctrl_pose_t p = { 0, 0, 0 };
		float moved_at = -1, t;
		traj_init(&tr);
		for (t = 0; t < 8.0f; t += CONTROL_PERIOD_S) {
			traj_update(&tr, &g, p.x, p.y, p.theta, CONTROL_PERIOD_S);
			ctrl_vel_t u = firmware_command(&tr.ref, &p);
			if (moved_at < 0 && fabsf(u.v) > 1e-3f)
				moved_at = t;
			unicycle(&p, u, CONTROL_PERIOD_S);
		}
		printf("side goal: moving after %.3f s, end (%.4f %.4f %.3f)\n",
				moved_at, p.x, p.y, p.theta);
		CHECK(moved_at >= 0 && moved_at < 0.05f, "robot turned on the spot first");
		CHECK(dist(p, g.x, g.y) < 0.006f, "side goal not reached");
	}

	/* 6c. FAST goal behind: backwards, end heading = direction of travel - pi */
	{
		traj_goal_t g = { GO_TO_POINT_FAST, -0.3f, -0.1f, 0, 0 };
		ctrl_pose_t p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 8.0f, &mn, &mx, &rev, NULL);
		float travel = atan2f(g.y, g.x);
		printf("fast behind: end (%.4f %.4f %.3f) reverse %d max v %.3f\n",
				p.x, p.y, p.theta, rev, mx);
		CHECK(rev && mx < 1e-3f, "FAST goal behind not reached backwards");
		CHECK(dist(p, g.x, g.y) < 0.006f, "FAST goal behind not reached");
		CHECK(fabsf(ctrl_wrap_pi(p.theta - (travel - CTRL_PI))) < 0.35f,
				"FAST reverse end heading is not travel - pi (%.3f)", p.theta);
	}

	/* 6d. The whole loop: the ESP32 sends every 50 ms the look-ahead point
	 * p + T_h v(p) of the potential field (attraction only, as
	 * esp32/main/apf.c: |v| = 2 ka d0 capped at vmax) with GO_TO_POINT_FAST,
	 * within 3 cm of the goal STABILIZE_AT_POINT; wheel dead band */
	{
		const struct { const char *name; float x, y, th; int back; } cs[] = {
			{ "ahead 0.5 m", 0.5f, 0.0f, 0.0f, 0 },
			{ "behind 0.4 m", -0.4f, 0.0f, 0.0f, 1 },
			{ "side (0.1, 0.3, 90 deg)", 0.1f, 0.3f, CTRL_PI / 2, 0 },
			{ "D (0.2, 0.2, 90 deg)", 0.2f, 0.2f, CTRL_PI / 2, 0 },
		};
		const float ka = 15.0f, d0 = 0.01f, vmax = 0.2f, th_h = 0.5f;
		for (unsigned c = 0; c < sizeof(cs) / sizeof(cs[0]); c++) {
			traj_t tr;
			traj_goal_t g = { CMD_IDLE, 0, 0, 0, 0 };
			ctrl_pose_t p = { 0, 0, 0 };
			float t, vmin = 0, vpeak = 0, dev_before = 0;
			int stab = 0, k = 0;
			traj_init(&tr);
			for (t = 0; t < 20.0f && tr.phase != TRAJ_DONE; t += CONTROL_PERIOD_S, k++) {
				if (k % 5 == 0) {	/* ESP32 link period 50 ms */
					float dx = p.x - cs[c].x, dy = p.y - cs[c].y, d = hypotf(dx, dy);
					if (stab || d <= 0.03f) {
						stab = 1;
						g = (traj_goal_t){ STABILIZE_AT_POINT, cs[c].x, cs[c].y, cs[c].th, 0 };
					} else {
						float ga = d <= d0 ? 2 * ka : 2 * ka * d0 / d;
						float vx = -ga * dx, vy = -ga * dy, nv = hypotf(vx, vy);
						if (nv > vmax) {
							vx *= vmax / nv;
							vy *= vmax / nv;
						}
						float st = hypotf(vx, vy) * th_h, kk = st > d ? d / st : 1.0f;
						g = (traj_goal_t){ GO_TO_POINT_FAST, p.x + kk * th_h * vx,
							p.y + kk * th_h * vy, atan2f(vy, vx), 0 };
					}
				}
				traj_update(&tr, &g, p.x, p.y, p.theta, CONTROL_PERIOD_S);
				ctrl_vel_t u = with_deadband(firmware_command(&tr.ref, &p));
				vmin = fminf(vmin, u.v);
				vpeak = fmaxf(vpeak, fabsf(u.v));
				if (hypotf(p.x, p.y) < 0.02f)
					dev_before = fmaxf(dev_before, fabsf(p.theta));
				unicycle(&p, u, CONTROL_PERIOD_S);
			}
			float e = dist(p, cs[c].x, cs[c].y), eth = ctrl_wrap_pi(p.theta - cs[c].th);
			printf("loop %s: DONE %d at %.2f s, end error %.1f mm %.3f rad, peak |v| %.3f, "
					"min v %.3f, heading change in the first 2 cm %.2f rad\n", cs[c].name,
					tr.phase == TRAJ_DONE, t, e * 1e3f, eth, vpeak, vmin, dev_before);
			CHECK(tr.phase == TRAJ_DONE && e <= POSE_NEAR_R + 1e-4f
					&& fabsf(eth) < POSE_EPS_THETA, "loop %s: goal not reached", cs[c].name);
			CHECK(!cs[c].back || vpeak <= -vmin + 1e-6f, "loop %s: not backwards", cs[c].name);
			CHECK(vpeak > 0.1f, "loop %s: too slow (%.3f m/s)", cs[c].name, vpeak);
		}
	}

	/* 7. FAST goal and STABILIZE goal */
	{
		traj_goal_t g = { GO_TO_POINT_FAST, 0.3f, -0.3f, 0, 0 };
		ctrl_pose_t p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 8.0f, &mn, &mx, &rev, NULL);
		printf("fast: end (%.4f %.4f %.3f)\n", p.x, p.y, p.theta);
		CHECK(dist(p, g.x, g.y) < 0.006f, "fast goal not reached");
		g = (traj_goal_t){ STABILIZE_AT_POINT, 0.05f, 0.05f, 1.0f, 0 };
		p = closed_loop((ctrl_pose_t){ 0, 0, 0 }, &g, 10.0f, &mn, &mx, &rev, NULL);
		printf("stabilize: end (%.4f %.4f %.3f)\n", p.x, p.y, p.theta);
		CHECK(dist(p, g.x, g.y) < 0.006f && fabsf(ctrl_wrap_pi(p.theta - 1.0f)) < 0.07f,
				"stabilize goal not reached");
	}

	/* 7b. Hold from behind the goal, as at the end of every tracking segment
	 * on the floor (robot lags 3..6 cm, offset sideways, heading off): must
	 * approach forward and never turn around (old: a full turn, 6.2 rad).
	 * A sideways offset >= the lag swings the heading out and back; with the
	 * curvature-preserving w limit it stays within pi / 2 */
	{
		const float lag[] = { 0.03f, 0.06f }, side[] = { -0.04f, -0.01f, 0.0f, 0.01f, 0.04f };
		const float dth[] = { -0.5f, 0.0f, 0.5f };
		float worst_dev = 0, worst_t = 0, worst_r = 0, worst_th = 0;
		int n = 0, conv = 0, by_eps = 0;
		for (unsigned i = 0; i < 2; i++)
			for (unsigned j = 0; j < 5; j++)
				for (unsigned k = 0; k < 3; k++) {
					const float thr = 2.7f, c = cosf(thr), sn = sinf(thr);
					traj_goal_t g = { STABILIZE_AT_POINT, 0.1f, 0.25f, thr, 0 };
					ctrl_pose_t p = { g.x - c * lag[i] - sn * side[j],
						g.y - sn * lag[i] + c * side[j], thr + dth[k] };
					traj_t tr;
					float dev = 0, t;
					traj_init(&tr);
					int eps_hit = 0;
					for (t = 0; t < 10.0f && tr.phase != TRAJ_DONE; t += CONTROL_PERIOD_S) {
						traj_update(&tr, &g, p.x, p.y, p.theta, CONTROL_PERIOD_S);
						if (tr.phase == TRAJ_ALIGN && tr.turn_t == 0.0f)
							eps_hit = dist(p, g.x, g.y) <= POSE_EPS_R;
						ctrl_vel_t u = with_deadband(firmware_command(&tr.ref, &p));
						unicycle(&p, u, CONTROL_PERIOD_S);
						/* unwrapped: a turn around counts as > pi */
						dev = fmaxf(dev, fabsf(p.theta - thr));
					}
					n++;
					by_eps += eps_hit;
					conv += tr.phase == TRAJ_DONE;
					worst_r = fmaxf(worst_r, dist(p, g.x, g.y));
					worst_th = fmaxf(worst_th, fabsf(ctrl_wrap_pi(p.theta - thr)));
					worst_dev = fmaxf(worst_dev, dev);
					worst_t = fmaxf(worst_t, t);
				}
		printf("hold behind goal (wheel dead band %.1f rad/s): %d starts, DONE %d "
				"(r_e <= %.0f mm: %d, %.1f s fallback: %d), slowest %.2f s, "
				"largest heading deviation %.2f rad, end error <= %.1f mm / %.3f rad\n",
				WHEEL_W_STOP, n, conv, POSE_EPS_R * 1e3f, by_eps, POSE_NEAR_S,
				conv - by_eps, worst_t, worst_dev, worst_r * 1e3f, worst_th);
		CHECK(conv == n, "%d hold starts did not reach DONE", n - conv);
		CHECK(worst_r <= POSE_NEAR_R + 1e-4f && worst_th < POSE_EPS_THETA,
				"hold end pose out of tolerance");
		CHECK(worst_dev < CTRL_PI / 2, "hold turns around (%.2f rad off the goal heading)", worst_dev);
	}

	/* 8. Reverse mapping identities */
	{
		ctrl_pose_t p = { 0.1f, 0.2f, 0.3f };
		ctrl_pose_t q = ctrl_reverse_pose(&p);
		ctrl_vel_t v = ctrl_reverse_vel((ctrl_vel_t){ 0.15f, 0.7f });
		/* same kinematics: v cos(theta) = v~ cos(theta~) */
		CHECK(fabsf(0.15f * cosf(p.theta) - v.v * cosf(q.theta)) < 1e-6f
				&& fabsf(0.15f * sinf(p.theta) - v.v * sinf(q.theta)) < 1e-6f
				&& v.omega == 0.7f, "reverse map changes the kinematics");
		CHECK(ctrl_wrap_pi(-CTRL_PI) > 3.14159f, "wrap(-pi) must be +pi");
		CHECK(fabsf(ctrl_wrap_pi(3 * CTRL_PI / 2) + CTRL_PI / 2) < 1e-6f, "wrap");
	}
}

/* ---------------------------------------------------------------- */
static void dump_segment(const char *name, ctrl_pose_t p, traj_goal_t g, float v0_hint)
{
	traj_t tr;

	(void)v0_hint;
	traj_init(&tr);
	traj_update(&tr, &g, p.x, p.y, p.theta, CONTROL_PERIOD_S);
	printf("seg %s %d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n", name, tr.reverse,
			tr.p0[0], tr.p0[1], tr.m0[0], tr.m0[1], tr.p1[0], tr.p1[1],
			tr.m1[0], tr.m1[1], tr.dt);
	while (tr.phase == TRAJ_TRACK) {
		printf("ref %.9g %.9g %.9g %.9g %.9g %.9g %d\n", tr.t, tr.ref.x, tr.ref.y,
				tr.ref.theta, tr.ref.v, tr.ref.omega, tr.ref.reverse);
		/* follow the reference exactly: no abort, no replanning */
		traj_update(&tr, &g, tr.ref.x, tr.ref.y, tr.ref.theta, CONTROL_PERIOD_S);
	}
}

static void run_spline(void)
{
	dump_segment("fwd", (ctrl_pose_t){ 0, 0, 0.2f },
			(traj_goal_t){ GO_TO_POINT_EXACT, 0.5f, 0.3f, 1.2f, 0.1f }, 0);
	dump_segment("fast", (ctrl_pose_t){ 0.1f, 0.1f, 0.0f },
			(traj_goal_t){ GO_TO_POINT_FAST, 0.4f, 0.35f, 0, 0 }, 0);
	dump_segment("rev", (ctrl_pose_t){ 0, 0, 0 },
			(traj_goal_t){ GO_TO_POINT_EXACT, -0.4f, 0.1f, 0.0f, -0.1f }, 0);
}

/* ---------------------------------------------------------------- */
static void run_proto(void)
{
	/* CRC-16/CCITT-FALSE check value */
	CHECK(compute_crc((const uint8_t *)"123456789", 9) == 0x29B1, "CRC check value");

	proto_msg_t m = { .id = 0x1234, .cmd = GO_TO_POINT_EXACT, .ack = PROTO_ACK_REQUEST,
		.body = { 0.5f, -0.25f, 1.5f, -0.1f } };
	uint8_t f[PROTO_FRAME_LEN];
	proto_encode(&m, f);
	CHECK(f[0] == 0xAA && f[1] == 0x55 && f[2] == 0x34 && f[3] == 0x12 && f[4] == 1
			&& f[37] == 2, "header layout");

	proto_parser_t ps;
	proto_msg_t out;
	proto_result_t r = PROTO_NONE;
	proto_parser_reset(&ps);
	/* garbage, a lone SOP byte and a double 0xAA before the package */
	const uint8_t junk[] = { 0x00, 0x55, 0xAA, 0x00, 0x13, 0xAA, 0xAA };
	for (unsigned i = 0; i < sizeof(junk); i++)
		CHECK(proto_parser_push(&ps, junk[i], &out) == PROTO_NONE, "junk");
	for (int i = 1; i < PROTO_FRAME_LEN; i++)	/* f[0] = 0xAA already sent */
		r = proto_parser_push(&ps, f[i], &out);
	CHECK(r == PROTO_FRAME_OK && out.id == m.id && out.cmd == m.cmd && out.ack == m.ack
			&& memcmp(out.body, m.body, sizeof(m.body)) == 0, "round trip after junk");

	/* every single bit flip in ID .. CRC is detected */
	int missed = 0;
	for (int bit = 16; bit < PROTO_FRAME_LEN * 8; bit++) {
		uint8_t g[PROTO_FRAME_LEN];
		memcpy(g, f, sizeof(g));
		g[bit / 8] ^= (uint8_t)(1u << (bit % 8));
		proto_parser_reset(&ps);
		r = PROTO_NONE;
		for (int i = 0; i < PROTO_FRAME_LEN; i++)
			r = proto_parser_push(&ps, g[i], &out);
		if (r != PROTO_FRAME_BAD_CRC)
			missed++;
	}
	CHECK(missed == 0, "%d bit flips not detected", missed);

	/* back to back packages */
	proto_parser_reset(&ps);
	int n_ok = 0;
	for (int k = 0; k < 3; k++)
		for (int i = 0; i < PROTO_FRAME_LEN; i++)
			n_ok += proto_parser_push(&ps, f[i], &out) == PROTO_FRAME_OK;
	CHECK(n_ok == 3, "back to back: %d of 3", n_ok);

	/* NACK error code */
	proto_msg_t nk = m;
	nk.ack = PROTO_ACK_NACK;
	proto_set_error(&nk, PROTO_ERR_UNKNOWN_CMD);
	proto_encode(&nk, f);
	proto_parser_reset(&ps);
	for (int i = 0; i < PROTO_FRAME_LEN; i++)
		r = proto_parser_push(&ps, f[i], &out);
	CHECK(r == PROTO_FRAME_OK && proto_get_error(&out) == PROTO_ERR_UNKNOWN_CMD
			&& f[5] == 3 && f[6] == 0 && f[7] == 0 && f[8] == 0, "error code word");
	printf("proto: done\n");
}

static void run_frame(void)
{
	unsigned id, cmd, ack;
	proto_msg_t m;

	while (scanf("%u %u %u %f %f %f %f %f %f %f %f", &id, &cmd, &ack, &m.body[0],
			&m.body[1], &m.body[2], &m.body[3], &m.body[4], &m.body[5],
			&m.body[6], &m.body[7]) == 11) {
		uint8_t f[PROTO_FRAME_LEN];
		m.id = (uint16_t)id;
		m.cmd = (uint8_t)cmd;
		m.ack = (uint8_t)ack;
		proto_encode(&m, f);
		for (int i = 0; i < PROTO_FRAME_LEN; i++)
			printf("%02x", f[i]);
		printf("\n");
	}
}

int main(int argc, char **argv)
{
	const char *mode = argc > 1 ? argv[1] : "sim";

	if (!strcmp(mode, "kan"))
		run_kan();
	else if (!strcmp(mode, "pose"))
		run_pose();
	else if (!strcmp(mode, "spline"))
		run_spline();
	else if (!strcmp(mode, "proto"))
		run_proto();
	else if (!strcmp(mode, "frame"))
		run_frame();
	else
		run_sim();
	if (failures)
		printf("%d FAILURES\n", failures);
	return failures ? 1 : 0;
}
