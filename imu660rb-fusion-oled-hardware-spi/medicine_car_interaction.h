#ifndef MEDICINE_CAR_INTERACTION_H
#define MEDICINE_CAR_INTERACTION_H

#include "medicine_car.h"
#include "medicine_car_maixcam.h"
#include "medicine_car_vision_action.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * Top-level bridge used by main.c:
 * MaixCAM UART -> delivery workflow -> one-shot junction action.
 */

typedef struct {
    uint32_t now_ms;
    bool reset_requested;
    bool fault_active;
    bool medicine_sensor_valid;
    bool medicine_present;
    bool target_room_reached;
    bool pharmacy_reached;

    /*
     * Raise this while stopped before a random-number junction.  A rising
     * edge arms one left/right decision; keeping it high cannot re-trigger.
     */
    bool junction_decision_requested;
} medicine_car_interaction_inputs_t;

typedef struct {
    medicine_car_outputs_t workflow;
    medicine_vision_action_t junction_action;
    bool target_locked_event;
    bool camera_command_ok;

    /* Latest fresh packet, useful for OLED diagnostics. */
    bool vision_valid;
    int32_t vision_digit;
    int32_t vision_score_milli;
    int32_t vision_center_x;
    int32_t vision_center_y;
} medicine_car_interaction_outputs_t;

typedef struct {
    medicine_car_t workflow;
    medicine_car_maixcam_t camera;
    medicine_vision_action_controller_t junction;
    medicine_car_outputs_t workflow_outputs;
    medicine_car_state_t previous_state;
    bool junction_request_active;
} medicine_car_interaction_t;

void medicine_car_interaction_init(
    medicine_car_interaction_t *controller,
    uint32_t now_ms,
    int32_t camera_split_x,
    int32_t camera_deadband_px);

void medicine_car_interaction_update(
    medicine_car_interaction_t *controller,
    const medicine_car_interaction_inputs_t *inputs,
    medicine_car_interaction_outputs_t *outputs);

#endif /* MEDICINE_CAR_INTERACTION_H */
