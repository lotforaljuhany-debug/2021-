#ifndef MAIXCAM_PROTOCOL_H
#define MAIXCAM_PROTOCOL_H

#include <stdint.h>

/* Maixcam frame: 0xAA, uint16 little-endian length, payload, checksum, 0x55. */
#define MAIXCAM_PROTOCOL_HEADER        ((uint8_t)0xAA)
#define MAIXCAM_PROTOCOL_TAIL_BYTE     ((uint8_t)0x55)
#define MAIXCAM_OCR_PAYLOAD_LENGTH     (16U)
#define MAIXCAM_PROTOCOL_FRAME_LENGTH  (MAIXCAM_OCR_PAYLOAD_LENGTH + 5U)

typedef struct {
    int32_t digit;
    int32_t score_milli;
    int32_t center_x;
    int32_t center_y;
} maixcam_protocol_ocr_result_t;

typedef struct {
    int32_t command_id;
    int32_t arg0;
    int32_t reserved;
    int32_t sequence;
} maixcam_protocol_command_t;

typedef enum {
    MAIXCAM_PROTOCOL_NONE = 0,
    MAIXCAM_PROTOCOL_FRAME_VALID,
    MAIXCAM_PROTOCOL_BAD_LENGTH,
    MAIXCAM_PROTOCOL_BAD_CHECKSUM
} maixcam_protocol_result_t;

typedef enum {
    MAIXCAM_PROTOCOL_WAIT_HEADER = 0,
    MAIXCAM_PROTOCOL_LENGTH_LOW,
    MAIXCAM_PROTOCOL_LENGTH_HIGH,
    MAIXCAM_PROTOCOL_PAYLOAD,
    MAIXCAM_PROTOCOL_CHECKSUM,
    MAIXCAM_PROTOCOL_TAIL
} maixcam_protocol_state_t;

typedef struct {
    maixcam_protocol_state_t state;
    uint16_t length;
    uint16_t payload_index;
    uint8_t checksum;
    uint8_t payload[MAIXCAM_OCR_PAYLOAD_LENGTH];
} maixcam_protocol_parser_t;

void maixcam_protocol_init(maixcam_protocol_parser_t *parser);

maixcam_protocol_result_t maixcam_protocol_feed(
    maixcam_protocol_parser_t *parser,
    uint8_t byte,
    maixcam_protocol_ocr_result_t *out);

uint16_t maixcam_protocol_encode_command(
    const maixcam_protocol_command_t *command,
    uint8_t *frame,
    uint16_t frame_capacity);

#endif /* MAIXCAM_PROTOCOL_H */
