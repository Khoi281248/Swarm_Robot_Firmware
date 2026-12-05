/**
 * @file    : protocol_master.c
 * @brief   : Master side transport of the STM32 <-> ESP32 UART protocol,
 * see protocol_master.h.
 */

#include "protocol_master.h"

/* Wait for the answer to id. Returns 1 with *reply filled, 0 on timeout */
static int wait_reply(const proto_master_io_t *io, uint16_t id, proto_msg_t *reply)
{
	proto_parser_t parser;
	uint32_t start = io->now_ms(io->ctx);

	proto_parser_reset(&parser);
	for (;;) {
		uint32_t used = io->now_ms(io->ctx) - start;
		uint8_t byte;

		if (used >= PROTOCOL_TIME_OUT)
			return 0;
		if (!io->read_byte(io->ctx, &byte, PROTOCOL_TIME_OUT - used))
			continue;
		/* a frame with a bad CRC from the slave is dropped: timeout, resend */
		if (proto_parser_push(&parser, byte, reply) == PROTO_FRAME_OK
				&& reply->id == id
				&& (reply->ack == PROTO_ACK_OK || reply->ack == PROTO_ACK_NACK))
			return 1;
	}
}

pm_result_t proto_master_transaction(const proto_master_io_t *io, uint16_t id,
		uint8_t cmd, const float body[PROTO_BODY_WORDS], proto_msg_t *reply,
		int *sends)
{
	proto_msg_t req = { .id = id, .cmd = cmd, .ack = PROTO_ACK_REQUEST };
	uint8_t frame[PROTO_FRAME_LEN];
	pm_result_t result = PM_TIMEOUT;

	for (int i = 0; i < PROTO_BODY_WORDS; i++)
		req.body[i] = body[i];
	proto_encode(&req, frame);

	for (int n = 1; n <= MAX_RETRIES; n++) {
		*sends = n;
		io->write(io->ctx, frame, sizeof(frame));	/* resend: same id */
		if (!wait_reply(io, id, reply)) {
			result = PM_TIMEOUT;
			continue;
		}
		if (reply->ack == PROTO_ACK_OK)
			return PM_OK;
		result = PM_REJECTED;
		if (proto_get_error(reply) == PROTO_ERR_UNKNOWN_CMD)
			return PM_REJECTED;	/* resending cannot help */
		/* BAD_CRC, BROKEN_FIRM: resend */
	}
	return result;
}
