#ifndef MEDICINE_CAR_H
#define MEDICINE_CAR_H

#include <stdbool.h>
#include <stdint.h>

/*
 * High-level controller for the 2021 NUEDC F smart medicine car.
 *
 * This module deliberately contains no GPIO or motor code.  It converts
 * debounced sensor/navigation events into a state, desired motion, lamp
 * request and MaixCAM OCR mode.  Keeping it hardware-independent makes the
 * competition sequence testable on a PC before the car is allowed to move.
 */

#define MEDICINE_CAR_MIN_OCR_SCORE_MILLI       (600)
#define MEDICINE_CAR_TARGET_CONFIRM_PACKETS    (3U)
#define MEDICINE_CAR_LOAD_DEBOUNCE_MS          (300U)
#define MEDICINE_CAR_UNLOAD_DEBOUNCE_MS        (300U)

typedef enum {
    MEDICINE_CAR_WAIT_TARGET = 0,
    MEDICINE_CAR_WAIT_LOAD,
    MEDICINE_CAR_OUTBOUND,
    MEDICINE_CAR_WAIT_UNLOAD,
    MEDICINE_CAR_RETURNING,
    MEDICINE_CAR_COMPLETE,
    MEDICINE_CAR_FAULT
} medicine_car_state_t;

typedef enum {
    MEDICINE_MOTION_STOP = 0,
    MEDICINE_MOTION_TO_TARGET,
    MEDICINE_MOTION_TO_PHARMACY
} medicine_motion_request_t;

typedef enum {
    MEDICINE_LAMP_OFF = 0,
    MEDICINE_LAMP_RED,
    MEDICINE_LAMP_GREEN,
    MEDICINE_LAMP_FAULT
} medicine_lamp_request_t;

typedef enum {
    MEDICINE_OCR_DISABLED = 0,
    MEDICINE_OCR_ANY_DIGIT,
    MEDICINE_OCR_TARGET_ONLY
} medicine_ocr_request_t;

typedef struct {
    uint32_t now_ms;
    bool reset_requested;
    bool fault_active;

    /* Set valid only for a recent MaixCAM packet. */
    bool ocr_result_valid;
    int32_t ocr_digit;
    int32_t ocr_score_milli;
    /* Pixel centre of the recognised digit in the MaixCAM image. */
    int32_t ocr_center_x;
    int32_t ocr_center_y;

    /* Must come from the future tray/load sensor, not the start button. */
    bool medicine_sensor_valid;
    bool medicine_present;

    /* One-cycle navigation events produced by the route controller. */
    bool target_room_reached;
    bool pharmacy_reached;
} medicine_car_inputs_t;

typedef struct {
    medicine_car_state_t state;
    uint8_t target_room;
    uint8_t target_candidate;
    uint8_t target_candidate_count;
    bool medicine_debounce_active;
    bool medicine_debounce_value;
    uint32_t medicine_debounce_since_ms;
    uint32_t state_entered_ms;
    uint32_t transition_count;
} medicine_car_t;

typedef struct {
    medicine_car_state_t state;
    uint8_t target_room;
    medicine_motion_request_t motion;
    medicine_lamp_request_t lamp;
    medicine_ocr_request_t ocr;
} medicine_car_outputs_t;

void medicine_car_init(medicine_car_t *car, uint32_t now_ms);

void medicine_car_update(
    medicine_car_t *car,
    const medicine_car_inputs_t *inputs);

void medicine_car_get_outputs(
    const medicine_car_t *car,
    medicine_car_outputs_t *outputs);

const char *medicine_car_state_name(medicine_car_state_t state);

#endif /* MEDICINE_CAR_H */
