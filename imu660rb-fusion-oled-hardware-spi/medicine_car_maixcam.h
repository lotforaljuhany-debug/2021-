#ifndef MEDICINE_CAR_MAIXCAM_H
#define MEDICINE_CAR_MAIXCAM_H

#include "medicine_car.h"

#include <stdbool.h>
#include <stdint.h>

#define MEDICINE_CAR_MAIXCAM_TIMEOUT_MS (500U)

typedef struct {
    uint32_t last_consumed_sequence;
    medicine_ocr_request_t applied_request;
    uint8_t applied_target_room;
    bool request_initialized;
} medicine_car_maixcam_t;

void medicine_car_maixcam_init(medicine_car_maixcam_t *adapter);

/*
 * Copies at most one new, non-stale UART result into the state-machine input.
 * The caller should clear ocr_result_valid before each call.
 */
void medicine_car_maixcam_read(
    medicine_car_maixcam_t *adapter,
    uint32_t now_ms,
    medicine_car_inputs_t *inputs);

/* Applies only changed OCR requests, avoiding command traffic every loop. */
bool medicine_car_maixcam_apply(
    medicine_car_maixcam_t *adapter,
    const medicine_car_outputs_t *outputs);

#endif /* MEDICINE_CAR_MAIXCAM_H */
