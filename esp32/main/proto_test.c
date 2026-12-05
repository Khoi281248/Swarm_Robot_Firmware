/**
 * @file    : proto_test.c
 * @brief   : Hardware test of the STM32 <-> ESP32 protocol, following the
 * report test plan ("Kiểm thử giao thức", table tab:proto_test). Built only
 * with CONFIG_SWARM_PROTO_TEST (it replaces the robot firmware).
 *
 * The real master transport (protocol_master.c) is used; faults are injected
 * in its UART callbacks:
 *   - drop_sends    the first N sends of a transaction never reach the wire
 *   - lose_replies  the answers to the first N sends are read and thrown away
 * Raw frames (bit / byte flips) are written directly for the CRC test.
 *
 * Between the phases the test stops at "@@PAUSE <tag>" and waits for 'g' on
 * the USB console. The PC harness (test/proto_hw_test.py) then reads the
 * STM32 counters over SWD (protocol_good, protocol_dup, protocol_bad_crc,
 * protocol_nack, g_goal) or sets protocol_test_hold. Pauses ending in
 * "_keep" resend the last accepted package (a duplicate: not applied, but it
 * keeps the STM32 link alive, so g_goal does not fall back to idle).
 *
 * Every command is CMD_STOP or STABILIZE_AT_POINT at the pose the robot
 * reports: the robot does not move.
 */

#include "sdkconfig.h"
#if CONFIG_SWARM_PROTO_TEST

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "protocol_master.h"
#include "proto_test.h"

#define LINK_UART	UART_NUM_1
#define LINK_TX_PIN	4
#define LINK_RX_PIN	5

#define N_GOOD		1000
#define N_CRC_BIT	20
#define N_CRC_BYTE	10
#define N_DROP		200
#define N_DROP_ALL	5
#define N_LOST		100
#define N_HOLD		4
#define N_UNKNOWN	12

/* ---------------- fault injection in the UART callbacks ---------------- */
static struct {
	int drop_sends;
	int lose_replies;
	int sends;
	int swallow;
} F;

static void fault_set(int drop, int lose)
{
	F.drop_sends = drop;
	F.lose_replies = lose;
	F.sends = 0;
	F.swallow = 0;
}

static void io_write(void *ctx, const uint8_t *buf, size_t len)
{
	uart_flush_input(LINK_UART);
	F.sends++;
	F.swallow = F.sends <= F.lose_replies;
	if (F.sends <= F.drop_sends)
		return;		/* lost on the way to the STM32 */
	uart_write_bytes(LINK_UART, buf, len);
}

static int io_read_byte(void *ctx, uint8_t *byte, uint32_t timeout_ms)
{
	TickType_t t = pdMS_TO_TICKS(timeout_ms);

	if (t == 0)
		t = 1;
	if (F.swallow) {	/* the answer is lost on the way back */
		uint8_t junk[64];
		uart_read_bytes(LINK_UART, junk, sizeof(junk), t);
		return 0;
	}
	return uart_read_bytes(LINK_UART, byte, 1, t) == 1;
}

static uint32_t io_now_ms(void *ctx)
{
	return (uint32_t)(esp_timer_get_time() / 1000);
}

static const proto_master_io_t s_io = { io_write, io_read_byte, io_now_ms, NULL };

/* ---------------- helpers ---------------- */
static uint16_t s_id;
static struct {
	uint16_t id;
	uint8_t cmd;
	float body[PROTO_BODY_WORDS];
} s_last;			/* last accepted package (for the keep alive) */
static float s_pose[3];		/* x, y, theta reported by the STM32 */

static float frand(float lo, float hi)
{
	return lo + (hi - lo) * (float)(esp_random() & 0xFFFFFF) / (float)0xFFFFFF;
}

static void encode(uint16_t id, uint8_t cmd, const float body[PROTO_BODY_WORDS],
		uint8_t frame[PROTO_FRAME_LEN])
{
	proto_msg_t m = { .id = id, .cmd = cmd, .ack = PROTO_ACK_REQUEST };

	memcpy(m.body, body, sizeof(m.body));
	proto_encode(&m, frame);
}

static pm_result_t transact(uint16_t id, uint8_t cmd, const float body[PROTO_BODY_WORDS],
		int drop, int lose, proto_msg_t *reply, int *sends, uint32_t *us)
{
	int64_t t0 = esp_timer_get_time();

	fault_set(drop, lose);
	pm_result_t r = proto_master_transaction(&s_io, id, cmd, body, reply, sends);
	if (us)
		*us = (uint32_t)(esp_timer_get_time() - t0);
	fault_set(0, 0);
	if (r == PM_OK) {
		s_last.id = id;
		s_last.cmd = cmd;
		memcpy(s_last.body, body, sizeof(s_last.body));
		s_pose[0] = reply->body[0];
		s_pose[1] = reply->body[1];
		s_pose[2] = reply->body[2];
	}
	return r;
}

/* Write a raw frame and wait for any answer. Returns 1 with *reply filled */
static int raw_exchange(const uint8_t *frame, size_t len, proto_msg_t *reply,
		uint32_t timeout_ms, uint32_t *us)
{
	proto_parser_t p;
	int64_t t0 = esp_timer_get_time();

	uart_flush_input(LINK_UART);
	uart_write_bytes(LINK_UART, frame, len);
	proto_parser_reset(&p);
	while (esp_timer_get_time() - t0 < (int64_t)timeout_ms * 1000) {
		uint8_t b;
		if (uart_read_bytes(LINK_UART, &b, 1, 1) != 1)
			continue;
		if (proto_parser_push(&p, b, reply) == PROTO_FRAME_OK) {
			if (us)
				*us = (uint32_t)(esp_timer_get_time() - t0);
			return 1;
		}
	}
	return 0;
}

/* A plain poll so that the link and the STM32 parser are in a known state */
static void resync(void)
{
	float body[PROTO_BODY_WORDS] = { 0 };
	proto_msg_t reply;
	int sends;

	vTaskDelay(pdMS_TO_TICKS(30));
	uart_flush_input(LINK_UART);
	transact(++s_id, CMD_STOP, body, 0, 0, &reply, &sends, NULL);
	vTaskDelay(pdMS_TO_TICKS(30));
}

/* Stop until the harness sends 'g'. keep: resend the last accepted package */
static void pause_for(const char *tag, int keep)
{
	uint8_t frame[PROTO_FRAME_LEN];

	if (keep)
		encode(s_last.id, s_last.cmd, s_last.body, frame);
	printf("@@PAUSE %s%s\n", tag, keep ? "_keep" : "");
	fflush(stdout);
	for (;;) {
		uint8_t c;
		if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(50)) == 1 && c == 'g')
			break;
		if (keep) {
			uart_flush_input(LINK_UART);
			uart_write_bytes(LINK_UART, frame, sizeof(frame));
		}
	}
	vTaskDelay(pdMS_TO_TICKS(30));
	uart_flush_input(LINK_UART);
	printf("@@GO %s\n", tag);
}

static void begin(const char *t)
{
	char tag[24];

	resync();
	snprintf(tag, sizeof(tag), "%s_begin", t);
	pause_for(tag, 0);
}

static const char *field_of(int pos)
{
	if (pos < 4)
		return "ID";
	if (pos == 4)
		return "CMD";
	if (pos < 37)
		return "BODY";
	if (pos == 37)
		return "ACK";
	return "CRC";
}

/* ---------------- test cases (report table tab:proto_test) ---------------- */

/* T1 Truyền đúng: 1000 valid commands, 100 % ACK, no resend */
static void t1_good(void)
{
	int ok = 0, resend = 0, fail = 0;
	uint32_t us, mn = UINT32_MAX, mx = 0;
	uint64_t sum = 0;

	begin("T1");
	for (int i = 0; i < N_GOOD; i++) {
		float body[PROTO_BODY_WORDS] = { 0 };
		uint8_t cmd;
		proto_msg_t reply;
		int sends;

		if (i % 2) {	/* hold the pose the robot is at */
			cmd = STABILIZE_AT_POINT;
			body[0] = s_pose[0];
			body[1] = s_pose[1];
			body[2] = s_pose[2];
		} else {	/* random finite payload, ignored by STOP */
			cmd = CMD_STOP;
			for (int k = 0; k < PROTO_BODY_WORDS; k++)
				body[k] = frand(-10.0f, 10.0f);
		}
		pm_result_t r = transact(++s_id, cmd, body, 0, 0, &reply, &sends, &us);
		if (r != PM_OK)
			fail++;
		else if (sends > 1)
			resend++;
		else
			ok++;
		if (r == PM_OK) {
			mn = us < mn ? us : mn;
			mx = us > mx ? us : mx;
			sum += us;
		}
		vTaskDelay(1);
	}
	printf("@@RESULT T1 %s ack_first_try=%d resent=%d failed=%d of=%d "
			"rtt_us_min=%lu avg=%lu max=%lu\n",
			(ok == N_GOOD) ? "PASS" : "FAIL", ok, resend, fail, N_GOOD,
			(unsigned long)mn, (unsigned long)(sum / (ok + resend ? ok + resend : 1)),
			(unsigned long)mx);
	printf("@@EXPECT T1 good=%d dup=0 bad_crc=0 nack=0\n", N_GOOD);
	pause_for("T1_end", 0);
}

/* T2 Phát hiện lỗi CRC: one bit / one byte flipped, NACK BAD_CRC, goal kept */
static void t2_crc(void)
{
	float body[PROTO_BODY_WORDS] = { 1.0f };	/* goal marker x = 1.0 */
	proto_msg_t reply;
	int sends, pass = 0, n = N_CRC_BIT + N_CRC_BYTE, id_kept = 0;

	begin("T2");
	if (transact(++s_id, CMD_STOP, body, 0, 0, &reply, &sends, NULL) != PM_OK)
		printf("@@NOTE T2 marker package not accepted\n");
	for (int i = 0; i < n; i++) {
		float b[PROTO_BODY_WORDS] = { 2.0f + i };	/* must not reach g_goal */
		uint8_t frame[PROTO_FRAME_LEN];
		uint16_t id = ++s_id;
		int pos = 2 + (int)(esp_random() % 38);	/* ID .. CRC */
		uint8_t mask;

		encode(id, CMD_STOP, b, frame);
		if (i < N_CRC_BIT)
			mask = (uint8_t)(1u << (esp_random() % 8));
		else
			mask = (uint8_t)(1 + esp_random() % 255);
		frame[pos] ^= mask;

		uint32_t us = 0;
		int got = raw_exchange(frame, sizeof(frame), &reply, PROTOCOL_TIME_OUT, &us);
		int good = got && reply.ack == PROTO_ACK_NACK
			&& proto_get_error(&reply) == PROTO_ERR_BAD_CRC;
		pass += good;
		id_kept += got && reply.id == id;
		printf("@@CASE T2 %s pos=%d field=%s mask=0x%02x reply=%s err=%lu id=%s\n",
				good ? "ok" : "BAD", pos, field_of(pos), mask,
				!got ? "none" : reply.ack == PROTO_ACK_NACK ? "NACK" : "ACK",
				got ? (unsigned long)proto_get_error(&reply) : 0UL,
				got && reply.id == id ? "same" : "changed");
		vTaskDelay(1);
	}
	printf("@@RESULT T2 %s nack_bad_crc=%d of=%d (bit=%d byte=%d) reply_id_same=%d\n",
			pass == n ? "PASS" : "FAIL", pass, n, N_CRC_BIT, N_CRC_BYTE, id_kept);
	/* no dup check: the "_keep" pause resends the marker (a duplicate) */
	printf("@@EXPECT T2 good=1 bad_crc=%d nack=%d goal_x=1.0\n", n, n);
	pause_for("T2_end", 1);
}

/* T3 Mất package lệnh: some sends dropped, resend after T_out, <= N_retry */
static void t3_drop(void)
{
	int pass = 0, by_k[3] = { 0 }, pass_all = 0;
	uint64_t t_k[3] = { 0 };

	begin("T3");
	for (int i = 0; i < N_DROP; i++) {
		float body[PROTO_BODY_WORDS] = { frand(-1, 1), frand(-1, 1) };
		proto_msg_t reply;
		int sends, k = (int)(esp_random() % MAX_RETRIES);	/* 0 .. 2 dropped */
		uint32_t us;

		pm_result_t r = transact(++s_id, CMD_STOP, body, k, 0, &reply, &sends, &us);
		if (r == PM_OK && sends == k + 1) {
			pass++;
			by_k[k]++;
			t_k[k] += us;
		}
		vTaskDelay(1);
	}
	/* all MAX_RETRIES sends dropped: the master must give up, not hang */
	for (int i = 0; i < N_DROP_ALL; i++) {
		float body[PROTO_BODY_WORDS] = { 0 };
		proto_msg_t reply;
		int sends;

		pm_result_t r = transact(++s_id, CMD_STOP, body, MAX_RETRIES, 0, &reply, &sends, NULL);
		pass_all += (r == PM_TIMEOUT && sends == MAX_RETRIES);
	}
	printf("@@RESULT T3 %s ok_with_expected_sends=%d of=%d "
			"dropped0=%d(avg %lu us) dropped1=%d(avg %lu us) dropped2=%d(avg %lu us) "
			"all_dropped_gives_timeout=%d of=%d T_out=%d ms N_retry=%d\n",
			(pass == N_DROP && pass_all == N_DROP_ALL) ? "PASS" : "FAIL",
			pass, N_DROP,
			by_k[0], (unsigned long)(by_k[0] ? t_k[0] / by_k[0] : 0),
			by_k[1], (unsigned long)(by_k[1] ? t_k[1] / by_k[1] : 0),
			by_k[2], (unsigned long)(by_k[2] ? t_k[2] / by_k[2] : 0),
			pass_all, N_DROP_ALL, PROTOCOL_TIME_OUT, MAX_RETRIES);
	printf("@@EXPECT T3 good=%d dup=0 bad_crc=0 nack=0\n", N_DROP);
	pause_for("T3_end", 0);
}

/* T4 Mất phản hồi: ACK lost, resend with the same ID, not applied twice */
static void t4_lost_reply(void)
{
	int pass = 0, dups = 0;

	begin("T4");
	for (int i = 0; i < N_LOST; i++) {
		float body[PROTO_BODY_WORDS] = { frand(-1, 1), frand(-1, 1) };
		proto_msg_t reply;
		int sends, lose = (i < N_LOST / 2) ? 1 : 2;

		pm_result_t r = transact(++s_id, CMD_STOP, body, 0, lose, &reply, &sends, NULL);
		pass += (r == PM_OK && sends == lose + 1);
		dups += lose;
		vTaskDelay(1);
	}
	printf("@@RESULT T4 %s ack_on_resend=%d of=%d (1 reply lost: %d, 2 lost: %d)\n",
			pass == N_LOST ? "PASS" : "FAIL", pass, N_LOST, N_LOST / 2, N_LOST / 2);
	printf("@@EXPECT T4 good=%d dup=%d bad_crc=0 nack=0\n", N_LOST, dups);
	pause_for("T4_end", 0);
}

/* T5 Lỗi firmware: STM32 mutex held (protocol_test_hold), NACK BROKEN_FIRM */
static void t5_broken(void)
{
	int pass = 0;

	begin("T5");
	for (int i = 0; i < N_HOLD; i++) {
		float body[PROTO_BODY_WORDS] = { 0 };
		proto_msg_t reply;
		int sends, good;
		char tag[24];
		uint16_t id = ++s_id;

		snprintf(tag, sizeof(tag), "T5_hold%d", i);
		pause_for(tag, 0);	/* harness sets protocol_test_hold = 1 */
		if (i < N_HOLD / 2) {
			/* raw: see the NACK itself, then the resend is accepted */
			uint8_t frame[PROTO_FRAME_LEN];
			uint32_t us = 0;

			encode(id, CMD_STOP, body, frame);
			int got = raw_exchange(frame, sizeof(frame), &reply, PROTOCOL_TIME_OUT, &us);
			good = got && reply.ack == PROTO_ACK_NACK
				&& proto_get_error(&reply) == PROTO_ERR_BROKEN_FIRM;
			const proto_msg_t first = reply;	/* the resend overwrites reply */
			vTaskDelay(pdMS_TO_TICKS(20));
			pm_result_t r = transact(id, CMD_STOP, body, 0, 0, &reply, &sends, NULL);
			good = good && r == PM_OK && sends == 1;
			printf("@@CASE T5 %s raw reply=%s err=%lu after %lu us, resend %s\n",
					good ? "ok" : "BAD",
					!got ? "none" : first.ack == PROTO_ACK_NACK ? "NACK" : "ACK",
					got ? (unsigned long)proto_get_error(&first) : 0UL,
					(unsigned long)us, r == PM_OK ? "ACK" : "failed");
		} else {
			/* through the master: NACK BROKEN_FIRM, resend, ACK */
			pm_result_t r = transact(id, CMD_STOP, body, 0, 0, &reply, &sends, NULL);
			good = r == PM_OK && sends == 2;
			printf("@@CASE T5 %s master result=%d sends=%d\n", good ? "ok" : "BAD",
					r, sends);
		}
		pass += good;
	}
	printf("@@RESULT T5 %s nack_broken_firm_then_ack=%d of=%d\n",
			pass == N_HOLD ? "PASS" : "FAIL", pass, N_HOLD);
	printf("@@EXPECT T5 good=%d dup=0 bad_crc=0 nack=%d\n", N_HOLD, N_HOLD);
	pause_for("T5_end", 0);
}

/* T6 (extra, commented row): unknown command or non-finite BODY, no resend */
static void t6_unknown(void)
{
	int pass = 0;

	begin("T6");
	for (int i = 0; i < N_UNKNOWN; i++) {
		float body[PROTO_BODY_WORDS] = { 0 };
		uint8_t cmd = CMD_STOP;
		proto_msg_t reply;
		int sends;

		if (i < 4)
			cmd = 0x04;		/* FORMATION: server <-> ESP32 only */
		else if (i < 8)
			cmd = 0x7F;
		else
			body[i % 4] = (i % 2) ? NAN : INFINITY;
		pm_result_t r = transact(++s_id, cmd, body, 0, 0, &reply, &sends, NULL);
		pass += (r == PM_REJECTED && sends == 1
				&& proto_get_error(&reply) == PROTO_ERR_UNKNOWN_CMD);
		vTaskDelay(1);
	}
	printf("@@RESULT T6 %s nack_unknown_cmd_no_resend=%d of=%d\n",
			pass == N_UNKNOWN ? "PASS" : "FAIL", pass, N_UNKNOWN);
	printf("@@EXPECT T6 good=0 dup=0 bad_crc=0 nack=%d\n", N_UNKNOWN);
	pause_for("T6_end", 0);
}

static void test_task(void *arg)
{
	vTaskDelay(pdMS_TO_TICKS(500));
	printf("@@START protocol test, T_out=%d ms, N_retry=%d\n",
			PROTOCOL_TIME_OUT, MAX_RETRIES);
	pause_for("ready", 0);
	t1_good();
	t2_crc();
	t3_drop();
	t4_lost_reply();
	t5_broken();
	t6_unknown();
	printf("@@DONE\n");
	fflush(stdout);
	for (;;) {	/* keep the robot idle: poll with CMD_STOP */
		resync();
		vTaskDelay(pdMS_TO_TICKS(100));
	}
}

void proto_test_start(void)
{
	const uart_config_t config = {
		.baud_rate = SWARM_UART_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};
	usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();

	ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
	usb_serial_jtag_vfs_use_driver();
	ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 512, 0, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(LINK_UART, &config));
	ESP_ERROR_CHECK(uart_set_pin(LINK_UART, LINK_TX_PIN, LINK_RX_PIN,
			UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	configASSERT(xTaskCreate(test_task, "proto_test", 6144, NULL, 5, NULL) == pdPASS);
}

#endif /* CONFIG_SWARM_PROTO_TEST */
