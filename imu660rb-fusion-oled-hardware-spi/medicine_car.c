#include "medicine_car.h"

#include <stddef.h>

static bool room_number_is_valid(int32_t digit)
{
    return digit >= 1 && digit <= 8;
}

static void reset_target_candidate(medicine_car_t *car)
{
    car->target_candidate = 0U;
    car->target_candidate_count = 0U;
}

static void reset_medicine_debounce(medicine_car_t *car)
{
    car->medicine_debounce_active = false;
    car->medicine_debounce_value = false;
    car->medicine_debounce_since_ms = 0U;
}

static void enter_state(
    medicine_car_t *car,
    medicine_car_state_t state,
    uint32_t now_ms)
{
    if (car->state == state) {
        return;
    }

    car->state = state;
    car->state_entered_ms = now_ms;
    car->transition_count++;
    reset_medicine_debounce(car);
}

static bool medicine_value_is_stable(
    medicine_car_t *car,
    const medicine_car_inputs_t *inputs,
    bool desired_value,
    uint32_t debounce_ms)
{
    if (!inputs->medicine_sensor_valid ||
        inputs->medicine_present != desired_value) {
        reset_medicine_debounce(car);
        return false;
    }

    if (!car->medicine_debounce_active ||
        car->medicine_debounce_value != desired_value) {
        car->medicine_debounce_active = true;
        car->medicine_debounce_value = desired_value;
        car->medicine_debounce_since_ms = inputs->now_ms;
        return debounce_ms == 0U;
    }

    return (uint32_t)(inputs->now_ms -
                      car->medicine_debounce_since_ms) >= debounce_ms;
}

static bool update_target_candidate(
    medicine_car_t *car,
    const medicine_car_inputs_t *inputs)
{
    if (!inputs->ocr_result_valid ||
        !room_number_is_valid(inputs->ocr_digit) ||
        inputs->ocr_score_milli < MEDICINE_CAR_MIN_OCR_SCORE_MILLI) {
        reset_target_candidate(car);
        return false;
    }

    if (car->target_candidate == (uint8_t)inputs->ocr_digit) {
        if (car->target_candidate_count < UINT8_MAX) {
            car->target_candidate_count++;
        }
    } else {
        car->target_candidate = (uint8_t)inputs->ocr_digit;
        car->target_candidate_count = 1U;
    }

    if (car->target_candidate_count <
        MEDICINE_CAR_TARGET_CONFIRM_PACKETS) {
        return false;
    }

    car->target_room = car->target_candidate;
    reset_target_candidate(car);
    return true;
}

void medicine_car_init(medicine_car_t *car, uint32_t now_ms)
{
    if (car == NULL) {
        return;
    }

    car->state = MEDICINE_CAR_WAIT_TARGET;
    car->target_room = 0U;
    car->state_entered_ms = now_ms;
    car->transition_count = 0U;
    reset_target_candidate(car);
    reset_medicine_debounce(car);
}

void medicine_car_update(
    medicine_car_t *car,
    const medicine_car_inputs_t *inputs)
{
    if (car == NULL || inputs == NULL) {
        return;
    }

    if (inputs->reset_requested) {
        medicine_car_init(car, inputs->now_ms);
        return;
    }

    if (inputs->fault_active) {
        enter_state(car, MEDICINE_CAR_FAULT, inputs->now_ms);
        return;
    }

    switch (car->state) {
        case MEDICINE_CAR_WAIT_TARGET:
            if (update_target_candidate(car, inputs)) {
                enter_state(car, MEDICINE_CAR_WAIT_LOAD, inputs->now_ms);
            }
            break;

        case MEDICINE_CAR_WAIT_LOAD:
            if (medicine_value_is_stable(
                    car,
                    inputs,
                    true,
                    MEDICINE_CAR_LOAD_DEBOUNCE_MS)) {
                enter_state(car, MEDICINE_CAR_OUTBOUND, inputs->now_ms);
            }
            break;

        case MEDICINE_CAR_OUTBOUND:
            if (inputs->target_room_reached) {
                enter_state(car, MEDICINE_CAR_WAIT_UNLOAD,
                            inputs->now_ms);
            }
            break;

        case MEDICINE_CAR_WAIT_UNLOAD:
            if (medicine_value_is_stable(
                    car,
                    inputs,
                    false,
                    MEDICINE_CAR_UNLOAD_DEBOUNCE_MS)) {
                enter_state(car, MEDICINE_CAR_RETURNING, inputs->now_ms);
            }
            break;

        case MEDICINE_CAR_RETURNING:
            if (inputs->pharmacy_reached) {
                enter_state(car, MEDICINE_CAR_COMPLETE, inputs->now_ms);
            }
            break;

        case MEDICINE_CAR_COMPLETE:
        case MEDICINE_CAR_FAULT:
        default:
            break;
    }
}

void medicine_car_get_outputs(
    const medicine_car_t *car,
    medicine_car_outputs_t *outputs)
{
    if (car == NULL || outputs == NULL) {
        return;
    }

    outputs->state = car->state;
    outputs->target_room = car->target_room;
    outputs->motion = MEDICINE_MOTION_STOP;
    outputs->lamp = MEDICINE_LAMP_OFF;
    outputs->ocr = MEDICINE_OCR_DISABLED;

    switch (car->state) {
        case MEDICINE_CAR_WAIT_TARGET:
            outputs->ocr = MEDICINE_OCR_ANY_DIGIT;
            break;

        case MEDICINE_CAR_WAIT_LOAD:
            outputs->ocr = MEDICINE_OCR_TARGET_ONLY;
            break;

        case MEDICINE_CAR_OUTBOUND:
            outputs->motion = MEDICINE_MOTION_TO_TARGET;
            outputs->ocr = MEDICINE_OCR_TARGET_ONLY;
            break;

        case MEDICINE_CAR_WAIT_UNLOAD:
            outputs->lamp = MEDICINE_LAMP_RED;
            break;

        case MEDICINE_CAR_RETURNING:
            outputs->motion = MEDICINE_MOTION_TO_PHARMACY;
            break;

        case MEDICINE_CAR_COMPLETE:
            outputs->lamp = MEDICINE_LAMP_GREEN;
            break;

        case MEDICINE_CAR_FAULT:
        default:
            outputs->lamp = MEDICINE_LAMP_FAULT;
            break;
    }
}

const char *medicine_car_state_name(medicine_car_state_t state)
{
    switch (state) {
        case MEDICINE_CAR_WAIT_TARGET: return "WAIT_TARGET";
        case MEDICINE_CAR_WAIT_LOAD: return "WAIT_LOAD";
        case MEDICINE_CAR_OUTBOUND: return "OUTBOUND";
        case MEDICINE_CAR_WAIT_UNLOAD: return "WAIT_UNLOAD";
        case MEDICINE_CAR_RETURNING: return "RETURNING";
        case MEDICINE_CAR_COMPLETE: return "COMPLETE";
        case MEDICINE_CAR_FAULT: return "FAULT";
        default: return "UNKNOWN";
    }
}
