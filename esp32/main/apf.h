/**
 * @file    : apf.h
 * @brief   : Artificial potential field of the swarm (report, "Trường thế"),
 * computed by each robot's ESP32 for itself. Plain C, tested on the host
 * against code/swarm_simulation/potential_field.py (test/test_apf.c).
 *
 *   attraction  v_att = -2 ka d                 , |d| <= d0   (d = p - p_goal)
 *               v_att = -2 ka (d0 / |d|) d      , |d| >  d0
 *   repulsion   v_rep = sum_j kr (1/rho - 1/rho0) (p - p_j) / rho^3, rho <= rho0
 *   limit       v = min(1, vmax / |v|) v
 *   update      p[k+1] = p[k] + dt v,  theta = atan2(v) (|v| >= eps) else theta_goal
 */

#ifndef APF_H
#define APF_H

typedef struct {
	float x, y;
} apf_vec_t;

typedef struct {
	float ka;	/* attraction gain [1/s] */
	float d0;	/* end of the quadratic zone [m] */
	float kr;	/* repulsion gain */
	float rho0;	/* repulsion range [m] */
	float vmax;	/* speed limit [m/s] */
	float dt;	/* update period [s], stable for dt < 1 / ka */
	float eps_v;	/* below this speed theta = theta_goal [m/s] */
} apf_param_t;

/* Report table "Thông số thuật toán trường thế" */
#define APF_PARAM_DEFAULT { .ka = 15.0f, .d0 = 0.01f, .kr = 3e-3f, .rho0 = 0.13f, \
	.vmax = 0.2f, .dt = 0.01f, .eps_v = 1e-9f }

/* Formation requirements: eps_p, d_safe */
#define APF_EPS_P	0.005f
#define APF_D_SAFE	0.10f

apf_vec_t apf_velocity(const apf_param_t *prm, apf_vec_t p, apf_vec_t goal,
		const apf_vec_t *others, int n_others);

/* One update of p and theta */
void apf_step(const apf_param_t *prm, apf_vec_t *p, float *theta, apf_vec_t goal,
		float theta_goal, const apf_vec_t *others, int n_others);

/* Circle formation: goal k of n, centre c, radius r */
apf_vec_t apf_circle_goal(int k, int n, apf_vec_t c, float r);

#endif /* APF_H */
