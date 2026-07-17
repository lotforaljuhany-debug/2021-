#include "maixcam_comm.h"
#include "maixcam_protocol.h"
#include "clock.h"
#include "ti_msp_dl_config.h"

#define MAIXCAM_RX_RING_SIZE  (256U)
#define MAIXCAM_RX_RING_MASK  (MAIXCAM_RX_RING_SIZE - 1U)

static uint8_t rx_ring[MAIXCAM_RX_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static maixcam_protocol_parser_t parser;
static maixcam_ocr_result_t latest_result;
static volatile bool latest_valid;
static uint32_t next_sequence;
static uint32_t next_command_sequence;
static volatile maixcam_comm_stats_t stats;

void maixcam_comm_init(void)
{
    rx_head = 0U;
    rx_tail = 0U;
    latest_valid = false;
    next_sequence = 0U;
    next_command_sequence = 0U;
    latest_result.digit = 0;
    latest_result.score_milli = 0;
    latest_result.center_x = -1;
    latest_result.center_y = -1;
    latest_result.sequence = 0U;
    latest_result.received_at_ms = 0U;
    stats.valid_frames = 0U;
    stats.bad_length_frames = 0U;
    stats.bad_checksum_frames = 0U;
    stats.rx_overflow_bytes = 0U;
    stats.tx_commands = 0U;
    maixcam_protocol_init(&parser);
}

void maixcam_comm_rx_push_byte(uint8_t byte)
{
    uint16_t head = rx_head;
    if ((uint16_t)(head - rx_tail) >= MAIXCAM_RX_RING_SIZE) {
        stats.rx_overflow_bytes++;
        return;
    }

    rx_ring[head & MAIXCAM_RX_RING_MASK] = byte;
    rx_head = (uint16_t)(head + 1U);
}

void maixcam_comm_process(void)
{
    maixcam_protocol_ocr_result_t decoded;

    while (rx_tail != rx_head) {
        uint8_t byte = rx_ring[rx_tail & MAIXCAM_RX_RING_MASK];
        maixcam_protocol_result_t result;

        rx_tail = (uint16_t)(rx_tail + 1U);
        result = maixcam_protocol_feed(&parser, byte, &decoded);

        if (result == MAIXCAM_PROTOCOL_FRAME_VALID) {
            next_sequence++;
            latest_result.digit = decoded.digit;
            latest_result.score_milli = decoded.score_milli;
            latest_result.center_x = decoded.center_x;
            latest_result.center_y = decoded.center_y;
            latest_result.sequence = next_sequence;
            latest_result.received_at_ms = (uint32_t)tick_ms;
            latest_valid = true;
            stats.valid_frames++;
        } else if (result == MAIXCAM_PROTOCOL_BAD_LENGTH) {
            stats.bad_length_frames++;
        } else if (result == MAIXCAM_PROTOCOL_BAD_CHECKSUM) {
            stats.bad_checksum_frames++;
        }
    }
}

bool maixcam_comm_get_latest(maixcam_ocr_result_t *out)
{
    if ((out == 0) || !latest_valid) {
        return false;
    }

    *out = latest_result;
    return true;
}

void maixcam_comm_get_stats(maixcam_comm_stats_t *out)
{
    if (out == 0) {
        return;
    }

    out->valid_frames = stats.valid_frames;
    out->bad_length_frames = stats.bad_length_frames;
    out->bad_checksum_frames = stats.bad_checksum_frames;
    out->rx_overflow_bytes = stats.rx_overflow_bytes;
    out->tx_commands = stats.tx_commands;
}

bool maixcam_comm_send_command(maixcam_command_id_t command, int32_t arg0)
{
    maixcam_protocol_command_t packet;
    uint8_t frame[MAIXCAM_PROTOCOL_FRAME_LENGTH];
    uint16_t frame_length;
    uint16_t index;

    if ((command < MAIXCAM_COMMAND_ENABLE) ||
        (command > MAIXCAM_COMMAND_SET_TARGET)) {
        return false;
    }
    if ((command == MAIXCAM_COMMAND_SET_TARGET) &&
        ((arg0 < 1) || (arg0 > 8))) {
        return false;
    }
    if (command != MAIXCAM_COMMAND_SET_TARGET) {
        arg0 = 0;
    }

    next_command_sequence++;
    packet.command_id = (int32_t)command;
    packet.arg0 = arg0;
    packet.reserved = 0;
    packet.sequence = (int32_t)next_command_sequence;
    frame_length = maixcam_protocol_encode_command(
        &packet, frame, (uint16_t)sizeof(frame));
    if (frame_length == 0U) {
        return false;
    }

    for (index = 0U; index < frame_length; index++) {
        DL_UART_Main_transmitDataBlocking(UART_MAIXCAM_INST, frame[index]);
    }
    while (DL_UART_Main_isBusy(UART_MAIXCAM_INST)) {
    }
    stats.tx_commands++;
    return true;
}

bool maixcam_comm_enable(void)
{
    return maixcam_comm_send_command(MAIXCAM_COMMAND_ENABLE, 0);
}

bool maixcam_comm_disable(void)
{
    return maixcam_comm_send_command(MAIXCAM_COMMAND_DISABLE, 0);
}

bool maixcam_comm_reset(void)
{
    return maixcam_comm_send_command(MAIXCAM_COMMAND_RESET, 0);
}

bool maixcam_comm_set_target(uint8_t digit)
{
    return maixcam_comm_send_command(
        MAIXCAM_COMMAND_SET_TARGET, (int32_t)digit);
}
