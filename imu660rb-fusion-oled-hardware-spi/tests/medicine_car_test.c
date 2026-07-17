#include "medicine_car.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void clear_inputs(medicine_car_inputs_t *inputs, uint32_t now_ms)
{
    memset(inputs, 0, sizeof(*inputs));
    inputs->now_ms = now_ms;
}

static void confirm_target(
    medicine_car_t *car,
    medicine_car_inputs_t *inputs,
    uint8_t room)
{
    uint8_t index;

    for (index = 0U;
         index < MEDICINE_CAR_TARGET_CONFIRM_PACKETS;
         index++) {
        clear_inputs(inputs, (uint32_t)index * 100U);
        inputs->ocr_result_valid = true;
        inputs->ocr_digit = room;
        inputs->ocr_score_milli = 900;
        medicine_car_update(car, inputs);
    }
}

static void test_complete_delivery_cycle(void)
{
    medicine_car_t car;
    medicine_car_inputs_t inputs;
    medicine_car_outputs_t outputs;

    medicine_car_init(&car, 0U);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_WAIT_TARGET);
    assert(outputs.motion == MEDICINE_MOTION_STOP);
    assert(outputs.ocr == MEDICINE_OCR_ANY_DIGIT);

    confirm_target(&car, &inputs, 6U);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_WAIT_LOAD);
    assert(outputs.target_room == 6U);
    assert(outputs.ocr == MEDICINE_OCR_TARGET_ONLY);

    clear_inputs(&inputs, 1000U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = true;
    medicine_car_update(&car, &inputs);
    clear_inputs(&inputs, 1299U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = true;
    medicine_car_update(&car, &inputs);
    assert(car.state == MEDICINE_CAR_WAIT_LOAD);
    clear_inputs(&inputs, 1300U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = true;
    medicine_car_update(&car, &inputs);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_OUTBOUND);
    assert(outputs.motion == MEDICINE_MOTION_TO_TARGET);

    clear_inputs(&inputs, 4000U);
    inputs.target_room_reached = true;
    medicine_car_update(&car, &inputs);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_WAIT_UNLOAD);
    assert(outputs.motion == MEDICINE_MOTION_STOP);
    assert(outputs.lamp == MEDICINE_LAMP_RED);

    clear_inputs(&inputs, 5000U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = false;
    medicine_car_update(&car, &inputs);
    clear_inputs(&inputs, 5300U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = false;
    medicine_car_update(&car, &inputs);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_RETURNING);
    assert(outputs.motion == MEDICINE_MOTION_TO_PHARMACY);
    assert(outputs.lamp == MEDICINE_LAMP_OFF);

    clear_inputs(&inputs, 8000U);
    inputs.pharmacy_reached = true;
    medicine_car_update(&car, &inputs);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_COMPLETE);
    assert(outputs.motion == MEDICINE_MOTION_STOP);
    assert(outputs.lamp == MEDICINE_LAMP_GREEN);
}

static void test_rejects_noisy_target_and_load(void)
{
    medicine_car_t car;
    medicine_car_inputs_t inputs;

    medicine_car_init(&car, 0U);

    clear_inputs(&inputs, 0U);
    inputs.ocr_result_valid = true;
    inputs.ocr_digit = 4;
    inputs.ocr_score_milli = MEDICINE_CAR_MIN_OCR_SCORE_MILLI - 1;
    medicine_car_update(&car, &inputs);
    assert(car.state == MEDICINE_CAR_WAIT_TARGET);

    clear_inputs(&inputs, 100U);
    inputs.ocr_result_valid = true;
    inputs.ocr_digit = 4;
    inputs.ocr_score_milli = 900;
    medicine_car_update(&car, &inputs);
    clear_inputs(&inputs, 200U);
    inputs.ocr_result_valid = true;
    inputs.ocr_digit = 5;
    inputs.ocr_score_milli = 900;
    medicine_car_update(&car, &inputs);
    assert(car.state == MEDICINE_CAR_WAIT_TARGET);

    confirm_target(&car, &inputs, 4U);
    assert(car.state == MEDICINE_CAR_WAIT_LOAD);

    clear_inputs(&inputs, 1000U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = true;
    medicine_car_update(&car, &inputs);
    clear_inputs(&inputs, 1200U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = false;
    medicine_car_update(&car, &inputs);
    clear_inputs(&inputs, 1400U);
    inputs.medicine_sensor_valid = true;
    inputs.medicine_present = true;
    medicine_car_update(&car, &inputs);
    assert(car.state == MEDICINE_CAR_WAIT_LOAD);
}

static void test_fault_latches_until_reset(void)
{
    medicine_car_t car;
    medicine_car_inputs_t inputs;
    medicine_car_outputs_t outputs;

    medicine_car_init(&car, 0U);
    clear_inputs(&inputs, 10U);
    inputs.fault_active = true;
    medicine_car_update(&car, &inputs);
    medicine_car_get_outputs(&car, &outputs);
    assert(outputs.state == MEDICINE_CAR_FAULT);
    assert(outputs.motion == MEDICINE_MOTION_STOP);
    assert(outputs.lamp == MEDICINE_LAMP_FAULT);

    clear_inputs(&inputs, 20U);
    medicine_car_update(&car, &inputs);
    assert(car.state == MEDICINE_CAR_FAULT);

    clear_inputs(&inputs, 30U);
    inputs.reset_requested = true;
    medicine_car_update(&car, &inputs);
    assert(car.state == MEDICINE_CAR_WAIT_TARGET);
    assert(car.target_room == 0U);
}

int main(void)
{
    test_complete_delivery_cycle();
    test_rejects_noisy_target_and_load();
    test_fault_latches_until_reset();
    puts("medicine_car tests: OK");
    return 0;
}
