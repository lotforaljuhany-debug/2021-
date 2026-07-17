#include "medicine_car_interaction.h"
#include "Drivers/Maixcam/maixcam_comm.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static maixcam_ocr_result_t mock_latest;
static bool mock_latest_valid;
static unsigned int mock_enable_count;
static unsigned int mock_disable_count;
static unsigned int mock_reset_count;
static unsigned int mock_set_target_count;

bool maixcam_comm_get_latest(maixcam_ocr_result_t *out)
{
    if (!mock_latest_valid || out == NULL) {
        return false;
    }
    *out = mock_latest;
    return true;
}

bool maixcam_comm_enable(void)
{
    mock_enable_count++;
    return true;
}

bool maixcam_comm_disable(void)
{
    mock_disable_count++;
    return true;
}

bool maixcam_comm_reset(void)
{
    mock_reset_count++;
    return true;
}

bool maixcam_comm_set_target(uint8_t digit)
{
    mock_set_target_count++;
    return digit >= 1U && digit <= 8U;
}

static void set_camera(
    uint32_t sequence,
    uint32_t now_ms,
    int32_t digit,
    int32_t center_x)
{
    mock_latest_valid = true;
    mock_latest.digit = digit;
    mock_latest.score_milli = 900;
    mock_latest.center_x = center_x;
    mock_latest.center_y = 100;
    mock_latest.sequence = sequence;
    mock_latest.received_at_ms = now_ms;
}

static void update(
    medicine_car_interaction_t *controller,
    medicine_car_interaction_inputs_t *inputs,
    medicine_car_interaction_outputs_t *outputs,
    uint32_t now_ms)
{
    inputs->now_ms = now_ms;
    medicine_car_interaction_update(controller, inputs, outputs);
}

int main(void)
{
    medicine_car_interaction_t controller;
    medicine_car_interaction_inputs_t inputs;
    medicine_car_interaction_outputs_t outputs;

    memset(&inputs, 0, sizeof(inputs));
    memset(&mock_latest, 0, sizeof(mock_latest));
    mock_latest_valid = false;
    mock_enable_count = 0U;
    mock_disable_count = 0U;
    mock_reset_count = 0U;
    mock_set_target_count = 0U;

    medicine_car_interaction_init(&controller, 0U, 160, 20);

    set_camera(1U, 0U, 4, 100);
    update(&controller, &inputs, &outputs, 0U);
    set_camera(2U, 100U, 4, 100);
    update(&controller, &inputs, &outputs, 100U);
    set_camera(3U, 200U, 4, 100);
    update(&controller, &inputs, &outputs, 200U);
    assert(outputs.target_locked_event);
    assert(outputs.workflow.target_room == 4U);
    assert(outputs.workflow.state == MEDICINE_CAR_WAIT_LOAD);
    assert(mock_set_target_count == 1U);

    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = true;
    mock_latest_valid = false;
    update(&controller, &inputs, &outputs, 1000U);
    update(&controller, &inputs, &outputs, 1300U);
    assert(outputs.workflow.state == MEDICINE_CAR_OUTBOUND);

    inputs.junction_decision_requested = true;
    set_camera(4U, 1400U, 4, 100);
    update(&controller, &inputs, &outputs, 1400U);
    assert(outputs.junction_action == MEDICINE_VISION_ACTION_NONE);
    set_camera(5U, 1500U, 4, 105);
    update(&controller, &inputs, &outputs, 1500U);
    assert(outputs.junction_action == MEDICINE_VISION_ACTION_NONE);
    set_camera(6U, 1600U, 4, 110);
    update(&controller, &inputs, &outputs, 1600U);
    assert(outputs.junction_action == MEDICINE_VISION_ACTION_TURN_LEFT);

    /* Holding the request high must not emit another turn. */
    set_camera(7U, 1700U, 4, 100);
    update(&controller, &inputs, &outputs, 1700U);
    set_camera(8U, 1800U, 4, 100);
    update(&controller, &inputs, &outputs, 1800U);
    set_camera(9U, 1900U, 4, 100);
    update(&controller, &inputs, &outputs, 1900U);
    assert(outputs.junction_action == MEDICINE_VISION_ACTION_NONE);
    assert(controller.junction.decision_count == 1U);

    puts("medicine_car_interaction tests: OK");
    return 0;
}
