/**
 * @file    : hardware_protocol.c
 * @brief   : Encoder / byte wise decoder of the 40 byte STM32 <-> ESP32 package,
 * see hardware_protocol.h. Fields are packed byte by byte (little-endian), so
 * the result does not depend on the compiler's struct layout.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <string.h>
#include "hardware_protocol.h"
#include "software_crc.h"

#define OFF_ID		2
#define OFF_CMD		4
#define OFF_BODY	5
#define OFF_ACK		37
#define OFF_CRC		38

static void put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

static void put_u32(uint8_t *p, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		p[i] = (uint8_t)(v >> (8 * i));
}

static uint32_t get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16)
		| ((uint32_t)p[3] << 24);
}

static uint32_t float_bits(float f)
{
	uint32_t u;
	memcpy(&u, &f, sizeof(u));
	return u;
}

static float bits_float(uint32_t u)
{
	float f;
	memcpy(&f, &u, sizeof(f));
	return f;
}

void proto_encode(const proto_msg_t *msg, uint8_t out[PROTO_FRAME_LEN])
{
	out[0] = PROTO_SOP0;
	out[1] = PROTO_SOP1;
	put_u16(out + OFF_ID, msg->id);
	out[OFF_CMD] = msg->cmd;
	for (int i = 0; i < PROTO_BODY_WORDS; i++)
		put_u32(out + OFF_BODY + 4 * i, float_bits(msg->body[i]));
	out[OFF_ACK] = msg->ack;
	put_u16(out + OFF_CRC, compute_crc(out + PROTO_CRC_FIRST, PROTO_CRC_SPAN));
}

void proto_parser_reset(proto_parser_t *p)
{
	p->len = 0;
}

static void decode(const uint8_t *b, proto_msg_t *out)
{
	out->id = get_u16(b + OFF_ID);
	out->cmd = b[OFF_CMD];
	for (int i = 0; i < PROTO_BODY_WORDS; i++)
		out->body[i] = bits_float(get_u32(b + OFF_BODY + 4 * i));
	out->ack = b[OFF_ACK];
}

proto_result_t proto_parser_push(proto_parser_t *p, uint8_t byte, proto_msg_t *out)
{
	switch (p->len) {
	case 0:		/* 1. find SOP */
		if (byte == PROTO_SOP0)
			p->buf[p->len++] = byte;
		return PROTO_NONE;
	case 1:
		if (byte == PROTO_SOP1)
			p->buf[p->len++] = byte;
		else if (byte != PROTO_SOP0)
			p->len = 0;	/* 0xAA 0xAA: the second may start the SOP */
		return PROTO_NONE;
	default:	/* 2. take the remaining 38 bytes */
		p->buf[p->len++] = byte;
		if (p->len < PROTO_FRAME_LEN)
			return PROTO_NONE;
	}
	/* 3. check, then back to 1 in any case */
	p->len = 0;
	decode(p->buf, out);
	if (compute_crc(p->buf + PROTO_CRC_FIRST, PROTO_CRC_SPAN) != get_u16(p->buf + OFF_CRC))
		return PROTO_FRAME_BAD_CRC;
	return PROTO_FRAME_OK;
}

void proto_set_error(proto_msg_t *msg, uint32_t code)
{
	memset(msg->body, 0, sizeof(msg->body));
	msg->body[0] = bits_float(code);
}

uint32_t proto_get_error(const proto_msg_t *msg)
{
	return float_bits(msg->body[0]);
}
