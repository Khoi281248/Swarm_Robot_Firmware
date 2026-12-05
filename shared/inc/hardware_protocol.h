/**
 * @file    : hardware_protocol.h
 * @brief   : UART protocol between the STM32 (slave) and the ESP32-C3 (master),
 * report section "Giao thức STM32 -- ESP32". Shared by both firmwares.
 *
 * Fixed 40 byte package, all multi-byte fields little-endian:
 *
 *   | SOP 0xAA 0x55 | ID u16 | CMD u8 | BODY 8 x float32 | ACK u8 | CRC u16 |
 *        2              2       1          32               1        2
 *
 * CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over ID .. ACK (36 bytes).
 * ACK: 0x02 request (master), 0x01 accepted (BODY = current x, y, theta, v),
 *      0x00 rejected (BODY word 0 = error code, as uint32).
 * Errors: BAD_CRC, BROKEN_FIRM (master resends), UNKNOWN_CMD (no resend).
 * A resend keeps the same ID; the slave does not apply a command twice.
 *
 * The codec is plain C (no HAL / RTOS) and is unit tested on the host.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#ifndef HARDWARE_PROTOCOL_H
#define HARDWARE_PROTOCOL_H

#include <stdint.h>

#define PROTO_SOP0		0xAA
#define PROTO_SOP1		0x55
#define PROTO_FRAME_LEN		40
#define PROTO_BODY_WORDS	8
#define PROTO_CRC_FIRST		2	/* ID */
#define PROTO_CRC_SPAN		36	/* ID .. ACK */

/* ACK field */
#define PROTO_ACK_NACK		0x00
#define PROTO_ACK_OK		0x01
#define PROTO_ACK_REQUEST	0x02

/* error codes, BODY word 0 of a NACK */
#define PROTO_ERR_BAD_CRC	0x01	/* resend */
#define PROTO_ERR_BROKEN_FIRM	0x02	/* resend; if repeated check the firmware */
#define PROTO_ERR_UNKNOWN_CMD	0x03	/* do not resend */

/* Commands. 0x00 STOP is an addition to the report's command set (reserved
 * codes): stand still, used by the master to poll the state while idle. */
#define CMD_STOP		0x00
#define GO_TO_POINT_EXACT	0x01	/* x, y, theta, v */
#define GO_TO_POINT_FAST	0x02	/* x, y */
#define STABILIZE_AT_POINT	0x03	/* x, y, theta */
#define PROTO_CMD_LAST		STABILIZE_AT_POINT

/* Transport (master side) */
#define MAX_RETRIES		3
#define PROTOCOL_TIME_OUT	20	/* ms, reply wait (a frame is 3.5 ms) */
/* longest wait of the slave for a shared resource mutex, then BROKEN_FIRM */
#define PROTO_LOCK_MS		5

#define SWARM_UART_BAUD		115200U

/* Decoded package */
typedef struct {
	uint16_t id;
	uint8_t cmd;
	uint8_t ack;
	float body[PROTO_BODY_WORDS];
} proto_msg_t;

typedef enum {
	PROTO_NONE = 0,		/* need more bytes */
	PROTO_FRAME_OK,		/* complete package, CRC good */
	PROTO_FRAME_BAD_CRC,	/* complete package, CRC wrong (fields as received) */
} proto_result_t;

/* Byte wise receiver: find SOP, take the next 38 bytes, check the CRC */
typedef struct {
	uint8_t buf[PROTO_FRAME_LEN];
	uint8_t len;
} proto_parser_t;

void proto_encode(const proto_msg_t *msg, uint8_t out[PROTO_FRAME_LEN]);

void proto_parser_reset(proto_parser_t *p);
proto_result_t proto_parser_push(proto_parser_t *p, uint8_t byte, proto_msg_t *out);

/* NACK helpers: error code stored as uint32 in BODY word 0 */
void proto_set_error(proto_msg_t *msg, uint32_t code);
uint32_t proto_get_error(const proto_msg_t *msg);

#endif /* HARDWARE_PROTOCOL_H */
