#include "medicine_car_vision_action.h"

#include <limits.h>
#include <stddef.h>

static void reset_candidate(
    medicine_vision_action_controller_t *controller)
{
    controller->candidate = MEDICINE_VISION_ACTION_NONE;
    controller->candidate_count = 0U;
}

static void reset_observations(
    medicine_vision_action_controller_t *controller)
{
    reset_candidate(controller);
    controller->last_valid_sample_ms = 0U;
    controller->have_valid_sample = false;
}

void medicine_vision_action_init(
    medicine_vision_action_controller_t *controller,
    int32_t split_x,
    int32_t deadband_px)
{
    if (controller == NULL) {
        return;
    }

    controller->split_x = split_x;
    controller->deadband_px = deadband_px >= 0 ? deadband_px : 0;
    controller->target_room = 0U;
    controller->decision_count = 0U;
    controller->armed = false;
    reset_observations(controller);
}

bool medicine_vision_action_arm(
    medicine_vision_action_controller_t *controller,
    uint8_t target_room)
{
    if (controller == NULL || target_room < 1U || target_room > 8U) {
        if (controller != NULL) {
            medicine_vision_action_cancel(controller);
        }
        return false;
    }

    controller->target_room = target_room;
    controller->armed = true;
    reset_observations(controller);
    return true;
}

void medicine_vision_action_cancel(
    medicine_vision_action_controller_t *controller)
{
    if (controller == NULL) {
        return;
    }

    controller->target_room = 0U;
    controller->armed = false;
    reset_observations(controller);
}

medicine_vision_action_t medicine_vision_action_update(
    medicine_vision_action_controller_t *controller,
    const medicine_car_inputs_t *inputs)
{
    medicine_vision_action_t observed_action;

    if (controller == NULL || inputs == NULL || !controller->armed) {
        return MEDICINE_VISION_ACTION_NONE;
    }

    /* The main loop normally runs faster than the 10 Hz camera heartbeat. */
    if (!inputs->ocr_result_valid) {
        if (controller->have_valid_sample &&
            (uint32_t)(inputs->now_ms -
                       controller->last_valid_sample_ms) >
                MEDICINE_VISION_SAMPLE_TIMEOUT_MS) {
            reset_observations(controller);
        }
        return MEDICINE_VISION_ACTION_NONE;
    }

    if (inputs->ocr_digit != (int32_t)controller->target_room ||
        inputs->ocr_score_milli < MEDICINE_VISION_MIN_SCORE_MILLI ||
        inputs->ocr_center_x < 0) {
        reset_observations(controller);
        return MEDICINE_VISION_ACTION_NONE;
    }

    controller->last_valid_sample_ms = inputs->now_ms;
    controller->have_valid_sample = true;

    if (inputs->ocr_center_x <
        controller->split_x - controller->deadband_px) {
        observed_action = MEDICINE_VISION_ACTION_TURN_LEFT;
    } else if (inputs->ocr_center_x >
               controller->split_x + controller->deadband_px) {
        observed_action = MEDICINE_VISION_ACTION_TURN_RIGHT;
    } else {
        /* A target in the centre band is ambiguous; keep the car stopped. */
        reset_candidate(controller);
        return MEDICINE_VISION_ACTION_NONE;
    }

    if (controller->candidate == observed_action) {
        if (controller->candidate_count < UINT8_MAX) {
            controller->candidate_count++;
        }
    } else {
        controller->candidate = observed_action;
        controller->candidate_count = 1U;
    }

    if (controller->candidate_count < MEDICINE_VISION_CONFIRM_PACKETS) {
        return MEDICINE_VISION_ACTION_NONE;
    }

    controller->armed = false;
    controller->decision_count++;
    reset_observations(controller);
    return observed_action;
}

bool medicine_vision_action_is_armed(
    const medicine_vision_action_controller_t *controller)
{
    return controller != NULL && controller->armed;
}
