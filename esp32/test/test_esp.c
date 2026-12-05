/**
 * @file    : test_esp.c
 * @brief   : Host tests of the plain C parts of the ESP32 firmware: the swarm
 * potential field (apf.c) and the protocol master transaction
 * (protocol_master.c) against a simulated STM32 slave. Driven by run_tests.py.
 *
 *   test_esp vel  < "px py gx gy n ox1 oy1 ..." lines -> "vx vy"
 *   test_esp formation                               -> report scenario metrics
 *   test_esp master                                  -> transport checks
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "apf.h"
#include "protocol_master.h"

static int failures;

#define CHECK(cond, ...) do { \
	if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
		printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static void run_vel(void)
{
	const apf_param_t prm = APF_PARAM_DEFAULT;
	apf_vec_t p, g, o[16];
	int n;

	while (scanf("%f %f %f %f %d", &p.x, &p.y, &g.x, &g.y, &n) == 5) {
		for (int j = 0; j < n; j++)
			if (scanf("%f %f", &o[j].x, &o[j].y) != 2)
				return;
		apf_vec_t v = apf_velocity(&prm, p, g, o, n);
		printf("%.8g %.8g\n", v.x, v.y);
	}
}

/* Report scenario: 10 robots in two rows (y = 0.10, 0.25 m) to a circle of
 * R = 0.35 m around (0.5, 0.5), synchronous update every dt */
static void run_formation(void)
{
	enum { N = 10 };
	const apf_param_t prm = APF_PARAM_DEFAULT;
	apf_vec_t p[N], g[N], next[N];
	float th[N], dmin = 1e9f, t_conv = -1.0f;

	for (int i = 0; i < N; i++) {
		p[i] = (apf_vec_t){ 0.14f + 0.18f * (float)(i % 5), (i / 5) ? 0.25f : 0.10f };
		g[i] = apf_circle_goal(i, N, (apf_vec_t){ 0.5f, 0.5f }, 0.35f);
		th[i] = 1.5707963f;
	}
	for (int k = 1; k <= 800; k++) {
		float err = 0.0f;
		for (int i = 0; i < N; i++) {
			apf_vec_t o[N - 1];
			int n = 0;
			for (int j = 0; j < N; j++)
				if (j != i)
					o[n++] = p[j];
			next[i] = p[i];
			apf_step(&prm, &next[i], &th[i], g[i], 0.0f, o, n);
		}
		memcpy(p, next, sizeof(p));
		for (int i = 0; i < N; i++) {
			err = fmaxf(err, hypotf(p[i].x - g[i].x, p[i].y - g[i].y));
			for (int j = i + 1; j < N; j++)
				dmin = fminf(dmin, hypotf(p[i].x - p[j].x, p[i].y - p[j].y));
		}
		if (err > APF_EPS_P)
			t_conv = -1.0f;
		else if (t_conv < 0)
			t_conv = k * prm.dt;
	}
	printf("formation: converged at %.2f s, d_min %.4f m (report: 5.80 s, 0.107 m)\n",
			t_conv, dmin);
	CHECK(t_conv > 0 && fabsf(t_conv - 5.80f) < 0.05f, "convergence time");
	CHECK(fabsf(dmin - 0.107f) < 0.0015f && dmin >= APF_D_SAFE, "d_min");
}

/* ---- simulated slave for the transaction tests ---- */
typedef struct {
	uint32_t t;			/* ms */
	uint8_t rx[64];
	int rx_len, rx_pos;
	int drop_requests;		/* requests lost on the line */
	int drop_replies;		/* replies lost */
	int corrupt_requests;		/* requests with a flipped bit */
	int busy;			/* answer BROKEN_FIRM this many times */
	int applied;			/* commands applied by the slave */
	int last_id;
} slave_t;

static void slave_write(void *ctx, const uint8_t *buf, size_t len)
{
	slave_t *s = ctx;
	uint8_t f[PROTO_FRAME_LEN];
	proto_parser_t ps;
	proto_msg_t m = { 0 }, r;
	proto_result_t res = PROTO_NONE;

	s->rx_len = s->rx_pos = 0;
	s->t += 4;				/* 40 bytes at 115200 */
	if (s->drop_requests > 0) {
		s->drop_requests--;
		return;
	}
	memcpy(f, buf, len);
	if (s->corrupt_requests > 0) {
		s->corrupt_requests--;
		f[10] ^= 0x04;
	}
	proto_parser_reset(&ps);
	for (size_t i = 0; i < len; i++)
		res = proto_parser_push(&ps, f[i], &m);
	r = (proto_msg_t){ .id = m.id, .cmd = m.cmd };
	if (res == PROTO_FRAME_BAD_CRC) {
		r.ack = PROTO_ACK_NACK;
		proto_set_error(&r, PROTO_ERR_BAD_CRC);
	} else if (m.cmd > PROTO_CMD_LAST) {
		r.ack = PROTO_ACK_NACK;
		proto_set_error(&r, PROTO_ERR_UNKNOWN_CMD);
	} else if (s->busy > 0) {
		s->busy--;
		r.ack = PROTO_ACK_NACK;
		proto_set_error(&r, PROTO_ERR_BROKEN_FIRM);
	} else {
		if (m.id != s->last_id)		/* resend: not applied twice */
			s->applied++;
		s->last_id = m.id;
		r.ack = PROTO_ACK_OK;
		r.body[0] = 1.0f;
	}
	if (s->drop_replies > 0) {
		s->drop_replies--;
		return;
	}
	/* some noise, then the answer */
	s->rx[0] = 0x55;
	s->rx[1] = 0xAA;
	proto_encode(&r, s->rx + 2);
	s->rx_len = 2 + PROTO_FRAME_LEN;
}

static int slave_read(void *ctx, uint8_t *b, uint32_t timeout_ms)
{
	slave_t *s = ctx;

	if (s->rx_pos < s->rx_len) {
		*b = s->rx[s->rx_pos++];
		return 1;
	}
	s->t += timeout_ms;			/* nothing comes */
	return 0;
}

static uint32_t slave_now(void *ctx)
{
	return ((slave_t *)ctx)->t;
}

static void run_master(void)
{
	const float body[PROTO_BODY_WORDS] = { 0.1f, 0.2f };
	proto_msg_t reply;
	int sends;
	slave_t s = { .last_id = -1 };
	proto_master_io_t io = { slave_write, slave_read, slave_now, &s };
	pm_result_t r;

	r = proto_master_transaction(&io, 1, GO_TO_POINT_FAST, body, &reply, &sends);
	CHECK(r == PM_OK && sends == 1 && reply.body[0] == 1.0f, "clean transaction");

	s.corrupt_requests = 1;
	r = proto_master_transaction(&io, 2, GO_TO_POINT_FAST, body, &reply, &sends);
	CHECK(r == PM_OK && sends == 2, "BAD_CRC -> resend (%d, %d)", r, sends);

	s.drop_requests = 2;
	r = proto_master_transaction(&io, 3, GO_TO_POINT_FAST, body, &reply, &sends);
	CHECK(r == PM_OK && sends == 3, "lost requests -> resend (%d, %d)", r, sends);

	int before = s.applied;
	s.drop_replies = 1;
	r = proto_master_transaction(&io, 4, GO_TO_POINT_FAST, body, &reply, &sends);
	CHECK(r == PM_OK && sends == 2 && s.applied == before + 1,
			"lost reply -> resend, applied once (%d, %d, %d)", r, sends, s.applied - before);

	s.busy = 1;
	r = proto_master_transaction(&io, 5, GO_TO_POINT_FAST, body, &reply, &sends);
	CHECK(r == PM_OK && sends == 2, "BROKEN_FIRM -> resend");

	r = proto_master_transaction(&io, 6, 0x7F, body, &reply, &sends);
	CHECK(r == PM_REJECTED && sends == 1 && proto_get_error(&reply) == PROTO_ERR_UNKNOWN_CMD,
			"UNKNOWN_CMD -> no resend");

	s.drop_requests = 10;
	r = proto_master_transaction(&io, 7, GO_TO_POINT_FAST, body, &reply, &sends);
	CHECK(r == PM_TIMEOUT && sends == MAX_RETRIES, "gives up after MAX_RETRIES");
	printf("master: done\n");
}

int main(int argc, char **argv)
{
	const char *mode = argc > 1 ? argv[1] : "formation";

	if (!strcmp(mode, "vel"))
		run_vel();
	else if (!strcmp(mode, "master"))
		run_master();
	else
		run_formation();
	if (failures)
		printf("%d FAILURES\n", failures);
	return failures ? 1 : 0;
}
