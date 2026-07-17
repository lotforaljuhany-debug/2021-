#include "medicine_car_vision_action.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static medicine_car_inputs_t observation(
    uint32_t now_ms,
    bool valid,
    int32_t digit,
    int32_t score,
    int32_t center_x)
{
    medicine_car_inputs_t inputs;

    memset(&inputs, 0, sizeof(inputs));
    inputs.now_ms = now_ms;
    inputs.ocr_result_valid = valid;
    inputs.ocr_digit = digit;
    inputs.ocr_score_milli = score;
    inputs.ocr_center_x = center_x;
    inputs.ocr_center_y = 100;
    return inputs;
}

static void test_emits_one_confirmed_left_action(void)
{
    medicine_vision_action_controller_t controller;
    medicine_car_inputs_t inputs;

    medicine_vision_action_init(&controller, 160, 20);
    assert(medicine_vision_action_arm(&controller, 4U));

    inputs = observation(100U, true, 4, 900, 100);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);

    /* Empty control cycles between 10 Hz camera packets must not reset voting. */
    inputs = observation(150U, false, 0, 0, -1);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);

    inputs = observation(200U, true, 4, 910, 105);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);
    inputs = observation(300U, true, 4, 920, 110);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_TURN_LEFT);

    assert(!medicine_vision_action_is_armed(&controller));
    assert(controller.decision_count == 1U);

    inputs = observation(400U, true, 4, 930, 100);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);
}

static void test_rejects_wrong_digit_and_centre_band(void)
{
    medicine_vision_action_controller_t controller;
    medicine_car_inputs_t inputs;

    medicine_vision_action_init(&controller, 160, 20);
    assert(medicine_vision_action_arm(&controller, 7U));

    inputs = observation(0U, true, 6, 950, 220);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);

    inputs = observation(100U, true, 7, 950, 170);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);

    inputs = observation(200U, true, 7, 950, 220);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);
    inputs = observation(300U, true, 7, 950, 225);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);
    inputs = observation(400U, true, 7, 950, 230);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_TURN_RIGHT);
}

static void test_stale_vote_is_reset(void)
{
    medicine_vision_action_controller_t controller;
    medicine_car_inputs_t inputs;

    medicine_vision_action_init(&controller, 160, 20);
    assert(medicine_vision_action_arm(&controller, 3U));

    inputs = observation(0U, true, 3, 900, 100);
    (void)medicine_vision_action_update(&controller, &inputs);
    inputs = observation(600U, false, 0, 0, -1);
    (void)medicine_vision_action_update(&controller, &inputs);

    inputs = observation(700U, true, 3, 900, 100);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);
    inputs = observation(800U, true, 3, 900, 100);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_NONE);
    inputs = observation(900U, true, 3, 900, 100);
    assert(medicine_vision_action_update(&controller, &inputs) ==
           MEDICINE_VISION_ACTION_TURN_LEFT);
}

int main(void)
{
    test_emits_one_confirmed_left_action();
    test_rejects_wrong_digit_and_centre_band();
    test_stale_vote_is_reset();
    puts("medicine_car_vision_action tests: OK");
    return 0;
}
