/**
 * @file    : apf.c
 * @brief   : Artificial potential field of the swarm, see apf.h.
 */

#include <math.h>
#include "apf.h"

apf_vec_t apf_velocity(const apf_param_t *prm, apf_vec_t p, apf_vec_t goal,
		const apf_vec_t *others, int n_others)
{
	apf_vec_t d = { p.x - goal.x, p.y - goal.y };
	float nd = sqrtf(d.x * d.x + d.y * d.y);
	float ga = (nd <= prm->d0) ? -2.0f * prm->ka : -2.0f * prm->ka * prm->d0 / nd;
	apf_vec_t v = { ga * d.x, ga * d.y };

	for (int j = 0; j < n_others; j++) {
		float dx = p.x - others[j].x, dy = p.y - others[j].y;
		float rho = sqrtf(dx * dx + dy * dy);

		if (rho > prm->rho0 || rho <= 0.0f)
			continue;
		float g = prm->kr * (1.0f / rho - 1.0f / prm->rho0) / (rho * rho * rho);
		v.x += g * dx;
		v.y += g * dy;
	}

	float nv = sqrtf(v.x * v.x + v.y * v.y);
	if (nv > prm->vmax) {
		v.x *= prm->vmax / nv;
		v.y *= prm->vmax / nv;
	}
	return v;
}

void apf_step(const apf_param_t *prm, apf_vec_t *p, float *theta, apf_vec_t goal,
		float theta_goal, const apf_vec_t *others, int n_others)
{
	apf_vec_t v = apf_velocity(prm, *p, goal, others, n_others);

	p->x += prm->dt * v.x;
	p->y += prm->dt * v.y;
	*theta = (sqrtf(v.x * v.x + v.y * v.y) >= prm->eps_v) ? atan2f(v.y, v.x) : theta_goal;
}

apf_vec_t apf_circle_goal(int k, int n, apf_vec_t c, float r)
{
	float a = 6.2831853f * (float)k / (float)n;

	return (apf_vec_t){ c.x + r * cosf(a), c.y + r * sinf(a) };
}
