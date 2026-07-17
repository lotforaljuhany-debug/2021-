#include "medicine_car_maixcam.h"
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
static uint8_t mock_last_target;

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
    mock_last_target = digit;
    return digit >= 1U && digit <= 8U;
}

static void reset_mocks(void)
{
    memset(&mock_latest, 0, sizeof(mock_latest));
    mock_latest_valid = false;
    mock_enable_count = 0U;
    mock_disable_count = 0U;
    mock_reset_count = 0U;
    mock_set_target_count = 0U;
    mock_last_target = 0U;
}

static void test_consumes_each_fresh_packet_once(void)
{
    medicine_car_maixcam_t adapter;
    medicine_car_inputs_t inputs;

    reset_mocks();
    medicine_car_maixcam_init(&adapter);
    memset(&inputs, 0, sizeof(inputs));

    mock_latest_valid = true;
    mock_latest.digit = 7;
    mock_latest.score_milli = 932;
    mock_latest.center_x = 123;
    mock_latest.center_y = 87;
    mock_latest.sequence = 1U;
    mock_latest.received_at_ms = 1000U;

    medicine_car_maixcam_read(&adapter, 1100U, &inputs);
    assert(inputs.ocr_result_valid);
    assert(inputs.ocr_digit == 7);
    assert(inputs.ocr_score_milli == 932);
    assert(inputs.ocr_center_x == 123);
    assert(inputs.ocr_center_y == 87);

    medicine_car_maixcam_read(&adapter, 1101U, &inputs);
    assert(!inputs.ocr_result_valid);
    assert(inputs.ocr_center_x == -1);
    assert(inputs.ocr_center_y == -1);

    mock_latest.sequence = 2U;
    mock_latest.received_at_ms = 1000U;
    medicine_car_maixcam_read(&adapter, 1601U, &inputs);
    assert(!inputs.ocr_result_valid);
}

static void test_applies_only_changed_requests(void)
{
    medicine_car_maixcam_t adapter;
    medicine_car_outputs_t outputs;

    reset_mocks();
    medicine_car_maixcam_init(&adapter);
    memset(&outputs, 0, sizeof(outputs));

    outputs.ocr = MEDICINE_OCR_ANY_DIGIT;
    assert(medicine_car_maixcam_apply(&adapter, &outputs));
    assert(mock_reset_count == 1U);
    assert(mock_enable_count == 1U);
    assert(medicine_car_maixcam_apply(&adapter, &outputs));
    assert(mock_reset_count == 1U);
    assert(mock_enable_count == 1U);

    outputs.ocr = MEDICINE_OCR_TARGET_ONLY;
    outputs.target_room = 5U;
    assert(medicine_car_maixcam_apply(&adapter, &outputs));
    assert(mock_set_target_count == 1U);
    assert(mock_last_target == 5U);
    assert(mock_enable_count == 2U);

    outputs.ocr = MEDICINE_OCR_DISABLED;
    assert(medicine_car_maixcam_apply(&adapter, &outputs));
    assert(mock_disable_count == 1U);
}

int main(void)
{
    test_consumes_each_fresh_packet_once();
    test_applies_only_changed_requests();
    puts("medicine_car_maixcam tests: OK");
    return 0;
}
