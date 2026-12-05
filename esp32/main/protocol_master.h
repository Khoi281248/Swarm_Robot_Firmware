/**
 * @file    : protocol_master.h
 * @brief   : Master side transport of the STM32 <-> ESP32 UART protocol
 * (report, "Giao thức STM32 -- ESP32"): stop-and-wait transaction with resend.
 * Plain C, the UART is reached through callbacks, so it is tested on the host
 * (test/test_master.c) against a simulated slave.
 */

#ifndef PROTOCOL_MASTER_H
#define PROTOCOL_MASTER_H

#include <stddef.h>
#include <stdint.h>
#include "hardware_protocol.h"

typedef struct {
	/* send bytes, drop pending input first */
	void (*write)(void *ctx, const uint8_t *buf, size_t len);
	/* one byte within timeout_ms; returns 1 if a byte was read */
	int (*read_byte)(void *ctx, uint8_t *byte, uint32_t timeout_ms);
	uint32_t (*now_ms)(void *ctx);
	void *ctx;
} proto_master_io_t;

typedef enum {
	PM_OK = 0,		/* ACK, reply->body = x, y, theta, v of the robot */
	PM_TIMEOUT,		/* no valid answer after MAX_RETRIES sends */
	PM_REJECTED,		/* NACK UNKNOWN_CMD (not resent) or retries used up
				 * on BAD_CRC / BROKEN_FIRM; see reply */
} pm_result_t;

/* One transaction: send the request with this id, wait PROTOCOL_TIME_OUT for
 * an answer with the same id and ACK 0x00 / 0x01. Resend with the same id on
 * timeout, BAD_CRC and BROKEN_FIRM, up to MAX_RETRIES sends; no resend on
 * UNKNOWN_CMD. *sends = number of sends used. */
pm_result_t proto_master_transaction(const proto_master_io_t *io, uint16_t id,
		uint8_t cmd, const float body[PROTO_BODY_WORDS], proto_msg_t *reply,
		int *sends);

#endif /* PROTOCOL_MASTER_H */
