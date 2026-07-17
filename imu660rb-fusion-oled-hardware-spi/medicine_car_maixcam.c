#include "medicine_car_maixcam.h"

#include "Drivers/Maixcam/maixcam_comm.h"

#include <stddef.h>

void medicine_car_maixcam_init(medicine_car_maixcam_t *adapter)
{
    if (adapter == NULL) {
        return;
    }

    adapter->last_consumed_sequence = 0U;
    adapter->applied_request = MEDICINE_OCR_DISABLED;
    adapter->applied_target_room = 0U;
    adapter->request_initialized = false;
}

void medicine_car_maixcam_read(
    medicine_car_maixcam_t *adapter,
    uint32_t now_ms,
    medicine_car_inputs_t *inputs)
{
    maixcam_ocr_result_t result;

    if (adapter == NULL || inputs == NULL) {
        return;
    }

    inputs->ocr_result_valid = false;
    inputs->ocr_digit = 0;
    inputs->ocr_score_milli = 0;
    inputs->ocr_center_x = -1;
    inputs->ocr_center_y = -1;

    if (!maixcam_comm_get_latest(&result) ||
        result.sequence == adapter->last_consumed_sequence ||
        (uint32_t)(now_ms - result.received_at_ms) >
            MEDICINE_CAR_MAIXCAM_TIMEOUT_MS) {
        return;
    }

    adapter->last_consumed_sequence = result.sequence;
    inputs->ocr_result_valid = true;
    inputs->ocr_digit = result.digit;
    inputs->ocr_score_milli = result.score_milli;
    inputs->ocr_center_x = result.center_x;
    inputs->ocr_center_y = result.center_y;
}

bool medicine_car_maixcam_apply(
    medicine_car_maixcam_t *adapter,
    const medicine_car_outputs_t *outputs)
{
    bool request_changed;
    bool command_ok;

    if (adapter == NULL || outputs == NULL) {
        return false;
    }

    request_changed = !adapter->request_initialized ||
        adapter->applied_request != outputs->ocr ||
        adapter->applied_target_room != outputs->target_room;
    if (!request_changed) {
        return true;
    }

    switch (outputs->ocr) {
        case MEDICINE_OCR_ANY_DIGIT:
            command_ok = maixcam_comm_reset();
            command_ok = maixcam_comm_enable() && command_ok;
            break;

        case MEDICINE_OCR_TARGET_ONLY:
            if (outputs->target_room < 1U || outputs->target_room > 8U) {
                return false;
            }
            command_ok = maixcam_comm_set_target(outputs->target_room);
            command_ok = maixcam_comm_enable() && command_ok;
            break;

        case MEDICINE_OCR_DISABLED:
            command_ok = maixcam_comm_disable();
            break;

        default:
            return false;
    }

    if (command_ok) {
        adapter->applied_request = outputs->ocr;
        adapter->applied_target_room = outputs->target_room;
        adapter->request_initialized = true;
    }
    return command_ok;
}
