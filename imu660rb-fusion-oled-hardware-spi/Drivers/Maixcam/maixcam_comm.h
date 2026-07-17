#ifndef MAIXCAM_COMM_H
#define MAIXCAM_COMM_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t  digit;
    int32_t  score_milli;
    int32_t  center_x;
    int32_t  center_y;
    uint32_t sequence;
    uint32_t received_at_ms;
} maixcam_ocr_result_t;

typedef enum {
    MAIXCAM_COMMAND_ENABLE = 1,
    MAIXCAM_COMMAND_DISABLE = 2,
    MAIXCAM_COMMAND_RESET = 3,
    MAIXCAM_COMMAND_SET_TARGET = 4
} maixcam_command_id_t;

typedef struct {
    uint32_t valid_frames;
    uint32_t bad_length_frames;
    uint32_t bad_checksum_frames;
    uint32_t rx_overflow_bytes;
    uint32_t tx_commands;
} maixcam_comm_stats_t;

void maixcam_comm_init(void);
void maixcam_comm_process(void);
bool maixcam_comm_get_latest(maixcam_ocr_result_t *out);
void maixcam_comm_get_stats(maixcam_comm_stats_t *out);

bool maixcam_comm_send_command(maixcam_command_id_t command, int32_t arg0);
bool maixcam_comm_enable(void);
bool maixcam_comm_disable(void);
bool maixcam_comm_reset(void);
bool maixcam_comm_set_target(uint8_t digit);

/* Called only by UART_MAIXCAM_INST_IRQHandler; kept separate from parsing. */
void maixcam_comm_rx_push_byte(uint8_t byte);

#endif /* MAIXCAM_COMM_H */
