#include "maixcam_protocol.h"

static void parser_reset(maixcam_protocol_parser_t *parser)
{
    parser->state = MAIXCAM_PROTOCOL_WAIT_HEADER;
    parser->length = 0U;
    parser->payload_index = 0U;
    parser->checksum = 0U;
}

static void parser_restart_on_header(maixcam_protocol_parser_t *parser,
                                     uint8_t byte)
{
    parser_reset(parser);
    if (byte == MAIXCAM_PROTOCOL_HEADER) {
        parser->state = MAIXCAM_PROTOCOL_LENGTH_LOW;
    }
}

static int32_t decode_i32_le(const uint8_t *data)
{
    uint32_t value = ((uint32_t)data[0]) |
                     ((uint32_t)data[1] << 8) |
                     ((uint32_t)data[2] << 16) |
                     ((uint32_t)data[3] << 24);
    return (int32_t)value;
}

static void encode_i32_le(uint8_t *data, int32_t value)
{
    uint32_t encoded = (uint32_t)value;

    data[0] = (uint8_t)(encoded & 0xFFU);
    data[1] = (uint8_t)((encoded >> 8) & 0xFFU);
    data[2] = (uint8_t)((encoded >> 16) & 0xFFU);
    data[3] = (uint8_t)((encoded >> 24) & 0xFFU);
}

void maixcam_protocol_init(maixcam_protocol_parser_t *parser)
{
    if (parser != 0) {
        parser_reset(parser);
    }
}

maixcam_protocol_result_t maixcam_protocol_feed(
    maixcam_protocol_parser_t *parser,
    uint8_t byte,
    maixcam_protocol_ocr_result_t *out)
{
    if ((parser == 0) || (out == 0)) {
        return MAIXCAM_PROTOCOL_NONE;
    }

    switch (parser->state) {
        case MAIXCAM_PROTOCOL_WAIT_HEADER:
            if (byte == MAIXCAM_PROTOCOL_HEADER) {
                parser->state = MAIXCAM_PROTOCOL_LENGTH_LOW;
            }
            break;

        case MAIXCAM_PROTOCOL_LENGTH_LOW:
            parser->length = byte;
            parser->checksum = byte;
            parser->state = MAIXCAM_PROTOCOL_LENGTH_HIGH;
            break;

        case MAIXCAM_PROTOCOL_LENGTH_HIGH:
            parser->length |= (uint16_t)byte << 8;
            parser->checksum = (uint8_t)(parser->checksum + byte);
            if (parser->length != MAIXCAM_OCR_PAYLOAD_LENGTH) {
                parser_restart_on_header(parser, byte);
                return MAIXCAM_PROTOCOL_BAD_LENGTH;
            }
            parser->payload_index = 0U;
            parser->state = MAIXCAM_PROTOCOL_PAYLOAD;
            break;

        case MAIXCAM_PROTOCOL_PAYLOAD:
            parser->payload[parser->payload_index++] = byte;
            parser->checksum = (uint8_t)(parser->checksum + byte);
            if (parser->payload_index >= MAIXCAM_OCR_PAYLOAD_LENGTH) {
                parser->state = MAIXCAM_PROTOCOL_CHECKSUM;
            }
            break;

        case MAIXCAM_PROTOCOL_CHECKSUM:
            if (byte != parser->checksum) {
                parser_restart_on_header(parser, byte);
                return MAIXCAM_PROTOCOL_BAD_CHECKSUM;
            }
            parser->state = MAIXCAM_PROTOCOL_TAIL;
            break;

        case MAIXCAM_PROTOCOL_TAIL:
            if (byte != MAIXCAM_PROTOCOL_TAIL_BYTE) {
                parser_restart_on_header(parser, byte);
                return MAIXCAM_PROTOCOL_BAD_CHECKSUM;
            }

            out->digit = decode_i32_le(&parser->payload[0]);
            out->score_milli = decode_i32_le(&parser->payload[4]);
            out->center_x = decode_i32_le(&parser->payload[8]);
            out->center_y = decode_i32_le(&parser->payload[12]);
            parser_reset(parser);
            return MAIXCAM_PROTOCOL_FRAME_VALID;

        default:
            parser_reset(parser);
            break;
    }

    return MAIXCAM_PROTOCOL_NONE;
}

uint16_t maixcam_protocol_encode_command(
    const maixcam_protocol_command_t *command,
    uint8_t *frame,
    uint16_t frame_capacity)
{
    uint16_t index;
    uint8_t checksum;

    if ((command == 0) || (frame == 0) ||
        (frame_capacity < MAIXCAM_PROTOCOL_FRAME_LENGTH)) {
        return 0U;
    }

    frame[0] = MAIXCAM_PROTOCOL_HEADER;
    frame[1] = (uint8_t)(MAIXCAM_OCR_PAYLOAD_LENGTH & 0xFFU);
    frame[2] = (uint8_t)((MAIXCAM_OCR_PAYLOAD_LENGTH >> 8) & 0xFFU);
    encode_i32_le(&frame[3], command->command_id);
    encode_i32_le(&frame[7], command->arg0);
    encode_i32_le(&frame[11], command->reserved);
    encode_i32_le(&frame[15], command->sequence);

    checksum = 0U;
    for (index = 1U; index < 19U; index++) {
        checksum = (uint8_t)(checksum + frame[index]);
    }
    frame[19] = checksum;
    frame[20] = MAIXCAM_PROTOCOL_TAIL_BYTE;
    return MAIXCAM_PROTOCOL_FRAME_LENGTH;
}
