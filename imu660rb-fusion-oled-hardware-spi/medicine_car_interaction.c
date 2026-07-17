#include "medicine_car_interaction.h"

#include <stddef.h>
#include <string.h>

void medicine_car_interaction_init(
    medicine_car_interaction_t *controller,
    uint32_t now_ms,
    int32_t camera_split_x,
    int32_t camera_deadband_px)
{
    if (controller == NULL) {
        return;
    }

    medicine_car_init(&controller->workflow, now_ms);
    medicine_car_maixcam_init(&controller->camera);
    medicine_vision_action_init(
        &controller->junction,
        camera_split_x,
        camera_deadband_px);
    medicine_car_get_outputs(
        &controller->workflow,
        &controller->workflow_outputs);
    controller->previous_state = controller->workflow.state;
    controller->junction_request_active = false;
}

void medicine_car_interaction_update(
    medicine_car_interaction_t *controller,
    const medicine_car_interaction_inputs_t *inputs,
    medicine_car_interaction_outputs_t *outputs)
{
    medicine_car_inputs_t workflow_inputs;
    medicine_car_state_t state_before_update;

    if (controller == NULL || inputs == NULL || outputs == NULL) {
        return;
    }

    memset(&workflow_inputs, 0, sizeof(workflow_inputs));
    memset(outputs, 0, sizeof(*outputs));

    workflow_inputs.now_ms = inputs->now_ms;
    workflow_inputs.reset_requested = inputs->reset_requested;
    workflow_inputs.fault_active = inputs->fault_active;
    workflow_inputs.medicine_sensor_valid = inputs->medicine_sensor_valid;
    workflow_inputs.medicine_present = inputs->medicine_present;
    workflow_inputs.target_room_reached = inputs->target_room_reached;
    workflow_inputs.pharmacy_reached = inputs->pharmacy_reached;

    medicine_car_maixcam_read(
        &controller->camera,
        inputs->now_ms,
        &workflow_inputs);

    outputs->vision_valid = workflow_inputs.ocr_result_valid;
    outputs->vision_digit = workflow_inputs.ocr_digit;
    outputs->vision_score_milli = workflow_inputs.ocr_score_milli;
    outputs->vision_center_x = workflow_inputs.ocr_center_x;
    outputs->vision_center_y = workflow_inputs.ocr_center_y;

    state_before_update = controller->workflow.state;
    medicine_car_update(&controller->workflow, &workflow_inputs);
    medicine_car_get_outputs(
        &controller->workflow,
        &controller->workflow_outputs);

    outputs->target_locked_event =
        state_before_update == MEDICINE_CAR_WAIT_TARGET &&
        controller->workflow.state == MEDICINE_CAR_WAIT_LOAD;

    outputs->camera_command_ok = medicine_car_maixcam_apply(
        &controller->camera,
        &controller->workflow_outputs);

    if (inputs->reset_requested ||
        controller->workflow.state != MEDICINE_CAR_OUTBOUND) {
        medicine_vision_action_cancel(&controller->junction);
        controller->junction_request_active = false;
    } else {
        if (inputs->junction_decision_requested &&
            !controller->junction_request_active) {
            (void)medicine_vision_action_arm(
                &controller->junction,
                controller->workflow.target_room);
        } else if (!inputs->junction_decision_requested &&
                   controller->junction_request_active) {
            medicine_vision_action_cancel(&controller->junction);
        }

        controller->junction_request_active =
            inputs->junction_decision_requested;
        outputs->junction_action = medicine_vision_action_update(
            &controller->junction,
            &workflow_inputs);
    }

    outputs->workflow = controller->workflow_outputs;
    controller->previous_state = controller->workflow.state;
}
