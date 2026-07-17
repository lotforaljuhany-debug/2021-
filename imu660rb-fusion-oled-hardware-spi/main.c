/*
 * Gray-line + gyroscope cascade PID controller.
 *
 * Press the active-low PB21 button.  After a 2 second delay the car starts:
 *   ultrasonic distance PI -> requested forward speed
 *   gray line PID -> desired yaw rate
 *   gyro rate PID -> left/right speed correction
 *   wheel speed PI -> motor PWM duty
 */

#include "ti_msp_dl_config.h"
#include "main.h"
#include "Drivers/Maixcam/maixcam_comm.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* Set either test to 1 for hardware checks; keep both 0 for normal running. */
#define MOTOR_ENCODER_TEST                 0
#define GRAY_SENSOR_TEST                   0
/* 1: PB21 latches the digit learned from the camera and starts the vision
 * delivery run (2022 F). 0: original task 1-4 press cycle. */
#define VISION_DELIVERY_MODE               1
/* ---------------- Parameters to tune on the real car ---------------- */

#define CONTROL_PERIOD_MS                  20U
#define DISPLAY_PERIOD_MS                  100U
#define DISTANCE_PERIOD_MS                 50U
#define START_BUTTON_DEBOUNCE_MS           30U
#define START_DELAY_MS                     2000U
#define MAIXCAM_ENABLE_RETRY_MS             500U
#define MAIXCAM_LINK_TIMEOUT_MS             500U
/* Silence longer than this while enabled means the camera likely rebooted
 * (it boots with OCR off), so the ENABLE handshake must restart. */
#define MAIXCAM_LINK_LOST_MS               1000U

/* ------------- Vision delivery mode (2022 F medicine car) ------------- */
#define VISION_SCORE_MIN_MILLI             600
#define VISION_RESULT_FRESH_MS             300U
/* Camera frame width in pixels; confirm with the OLED X readout on the
 * real camera before trusting turn directions. */
#define VISION_IMG_WIDTH_PX                320
#define VISION_IMG_CENTER_X                (VISION_IMG_WIDTH_PX / 2)
#define VISION_CENTER_DEADBAND_PX          20
/* Side to turn when the digit sits inside the centre deadband: 1 = right. */
#define VISION_DEFAULT_TURN_RIGHT          1
#define VISION_CRUISE_SPEED_CM_S           30.0f
#define VISION_TURN_FORWARD_SPEED_CM_S     12.0f
#define VISION_YAW_HOLD_KP                 4.0f
#define VISION_MAX_HOLD_RATE_DPS           60.0f
#define VISION_TURN_RATE_LIMIT_DPS         120.0f
#define VISION_TURN_STEERING_MAX_CM_S      26.0f
#define VISION_TURN_ANGLE_DEG              90.0f
#define VISION_TURN_TOLERANCE_DEG          3.0f
#define VISION_TURN_SETTLE_COUNT           10U
#define VISION_TURN_TIMEOUT_MS             4000U
/* Must exceed VISION_RESULT_FRESH_MS so hits latched during a turn go
 * stale before detection re-arms. */
#define VISION_DETECT_COOLDOWN_MS          1500U
/* heading_right = VISION_YAW_DIRECTION * euler yaw must increase during a
 * right turn; flip the sign if it moves the other way. */
#define VISION_YAW_DIRECTION               (-1.0f)

/* Task 2 leader speed is 0.5 m/s; follower may use up to 1.0 m/s. */
#define LINE_MAX_SPEED_CM_S                100.0f
#define START_ACCELERATION_CM_S2           100.0f
#define SPEED_DECELERATION_CM_S2           160.0f

#define TASK1_CRUISE_SPEED_CM_S            40.0f
#define TASK1_CURVE_MAX_SPEED_CM_S         34.0f
#define TASK1_CURVE_DECELERATION_CM_S2     220.0f
#define TASK2_CRUISE_SPEED_CM_S            50.0f
#define TASK2_SEARCH_SPEED_CM_S            80.0f
#define TASK2_CURVE_MAX_SPEED_CM_S         42.0f
#define TASK2_CURVE_DECELERATION_CM_S2     220.0f
#define TASK3_CRUISE_SPEED_CM_S            30.0f
#define TASK3_SEARCH_SPEED_CM_S            30.0f
#define TASK3_CATCHUP_MAX_SPEED_CM_S       40.0f
#define TASK4_CRUISE_SPEED_CM_S            100.0f
#define TASK4_SEARCH_SPEED_CM_S            100.0f
#define TASK4_CURVE_MAX_SPEED_CM_S         65.0f

/* Rounded rectangle: 180 x 120 cm, corner radius 30 cm. */
#define OUTER_PATH_LENGTH_CM               548.50f
#define STOP_BEFORE_POINT_A_CM             20.0f
/* Start braking this much early; tune after measuring the real stop point. */
#define STOP_BRAKE_COMPENSATION_CM         3.0f
#define TASK1_EXTRA_RUN_TIME_S              0.5f
#define ONE_LAP_TRAVEL_TARGET_CM           \
    (OUTER_PATH_LENGTH_CM - STOP_BEFORE_POINT_A_CM - \
     STOP_BRAKE_COMPENSATION_CM + \
     TASK1_CRUISE_SPEED_CM_S * TASK1_EXTRA_RUN_TIME_S)

#define TASK3_B_BLACK_COUNT                4U
#define TASK3_A_BLACK_MIN_COUNT            7U
#define TASK3_INNER_ENTRY_HOLD_MS          700U
#define TASK3_OUTER_ENTRY_HOLD_MS          300U
#define TASK3_INNER_ROUTE_ERROR            (-3.0f)
#define TASK3_OUTER_ROUTE_ERROR            1.5f
#define TASK3_RECENTER_ERROR_MAX           0.65f
#define TASK3_RECENTER_CONFIRM_COUNT       4U
#define TASK3_RECENTER_YAW_GAIN            20.0f

#define FOLLOW_DISTANCE_CM                 20.0f
#define FOLLOW_STOP_DISTANCE_CM            18.0f
#define FOLLOW_RESUME_DISTANCE_CM          22.0f
#define FOLLOW_EMERGENCY_DISTANCE_CM       12.0f
#define FOLLOW_CATCHUP_MAX_SPEED_CM_S      80.0f
#define FOLLOW_CURVE_MAX_SPEED_CM_S        55.0f
#define FOLLOW_LOST_SEARCH_SPEED_CM_S      30.0f
#define LEADER_ACQUIRE_MAX_CM              100.0f
#define LEADER_ACQUIRE_CONFIRM_COUNT       3U
#define ULTRASONIC_MIN_CM                  2.0f
#define ULTRASONIC_MAX_CM                  150.0f
#define ULTRASONIC_FILTER_ALPHA            0.35f
/* Hold the last command for up to 2 s when a round corner hides the leader. */
#define ULTRASONIC_LOST_STOP_COUNT         40U

#define GRAY_SENSOR_COUNT                  8U
#define GRAY_BLACK_THRESHOLD               1200U
#define GRAY_LINE_MIN_STRENGTH             40U
#define LINE_LOST_STOP_COUNT               40U
#define LINE_ERROR_FILTER_ALPHA_STRAIGHT   0.20f
#define LINE_ERROR_FILTER_ALPHA_CURVE      0.70f
#define LINE_CENTER_DEADBAND               0.65f
#define LINE_CURVE_ENTRY_THRESHOLD         1.0f
#define LINE_CURVE_ENTRY_RATE_DPS          25.0f
#define TASK2_CURVE_ENTRY_THRESHOLD        0.75f
#define TASK2_CURVE_ENTRY_RATE_DPS         42.0f
#define TASK1_CURVE_ENTRY_THRESHOLD        0.75f
#define TASK1_CURVE_ENTRY_RATE_DPS         45.0f
#define LINE_CURVE_BOOST                   10.0f
#define LINE_RECOVERY_RATE_DPS             95.0f
#define LINE_RECOVERY_SPEED_CM_S           20.0f
/* Change to -1.0f if gray error moves in the wrong direction. */
#define LINE_SENSOR_DIRECTION              1.0f

/* Positive controller yaw rate means a right turn. Change sign if needed. */
#define GYRO_Z_DIRECTION                   (-1.0f)
#define GYRO_RATE_FILTER_ALPHA_STRAIGHT    0.30f
#define GYRO_RATE_FILTER_ALPHA_CURVE       0.70f
#define LINE_MAX_DESIRED_RATE_DPS          140.0f
#define STEERING_MAX_CORRECTION_CM_S       18.0f
#define TASK1_CURVE_STEERING_MAX_CM_S      23.0f
#define TASK2_CURVE_STEERING_MAX_CM_S      26.0f
#define TASK3_ROUTE_STEERING_MAX_CM_S       30.0f

#define ENCODER_CM_PER_PULSE               0.05691f
#define MOTOR_SPEED_FEEDFORWARD            0.65f
#define MOTOR_MIN_MOVING_DUTY              12.0f
#define SPEED_INTEGRAL_BALANCE_ALPHA       0.05f

/* Gray position PID: sensor-spacing error -> desired yaw rate (deg/s). */
#define LINE_KP                            16.0f
#define LINE_KI                            0.0f
#define LINE_KD                            0.08f

/* Gyro rate PID: yaw-rate error -> wheel speed difference (cm/s). */
#define GYRO_RATE_KP_STRAIGHT              0.30f
#define GYRO_RATE_KP_CURVE                 0.26f
#define GYRO_RATE_KI                       0.0f
#define GYRO_RATE_KD                       0.0f

/* Wheel speed PI: speed error (cm/s) -> PWM correction. */
#define SPEED_KP                           0.60f
#define SPEED_KI                           1.00f
#define SPEED_KD                           0.0f

/* Distance PI: measured distance - 20 cm -> requested speed correction. */
#define DISTANCE_KP                        2.0f
#define DISTANCE_KI                        0.10f
#define DISTANCE_KD                        0.0f

typedef enum {
    RUN_STATE_WAIT_BUTTON = 0,
    RUN_STATE_START_DELAY,
    RUN_STATE_RUNNING
} RunState;

typedef enum {
    TASK_NONE = 0,
    TASK_1 = 1,
    TASK_2 = 2,
    TASK_3 = 3,
    TASK_4 = 4,
    TASK_VISION = 5
} TaskId;

uint8_t oled_buffer[32];

static uint16_t gray_values[GRAY_SENSOR_COUNT];
static uint8_t gray_black_bits;
/* Eight physical sensor states from sensor 0 to sensor 7, plus '\0'. */
static char gray_bit_string[GRAY_SENSOR_COUNT + 1U];

static PID_Controller line_pid;
static PID_Controller gyro_rate_pid;
static PID_Controller left_speed_pid;
static PID_Controller right_speed_pid;
static PID_Controller distance_pid;

static RunState run_state = RUN_STATE_WAIT_BUTTON;
static TaskId selected_task = TASK_NONE;
static unsigned long start_delay_begin_ms;
static float line_error;
static float last_line_error;
static float desired_yaw_rate_dps;
static float measured_yaw_rate_dps;
static float commanded_speed_cm_s;
static float measured_left_speed_cm_s;
static float measured_right_speed_cm_s;
static float lap_travel_cm;
static float filtered_distance_cm;
static float distance_target_speed_cm_s;
static bool line_found;
static bool distance_valid;
static bool leader_acquired;
static bool follow_stopped;
static bool lap_finished;
static bool task3_inner_route;
static bool task3_a_latched;
static bool task3_waiting_for_b;
static bool task3_b_armed;
static bool task3_recentering;
static bool line_filter_initialized;
static bool gyro_filter_initialized;
static uint8_t line_lost_count;
static uint8_t distance_lost_count;
static uint8_t leader_acquire_count;
static uint8_t task3_lap_number;
static uint8_t task3_center_confirm_count;
static unsigned long task3_last_route_ms;
static uint16_t distance_mm;
static int32_t lap_start_left_count;
static int32_t lap_start_right_count;
static int8_t left_motor_duty;
static int8_t right_motor_duty;

typedef enum {
    VISION_LEARNING = 0,
    VISION_STRAIGHT,
    VISION_TURNING,
    VISION_COOLDOWN
} VisionState;

static VisionState vision_state = VISION_LEARNING;
static uint8_t vision_candidate_digit;
static uint8_t vision_target_digit;
/* Right-positive headings (VISION_YAW_DIRECTION * euler yaw), degrees. */
static float vision_hold_yaw_right_deg;
static float vision_turn_target_yaw_deg;
static uint8_t vision_turn_settle_count;
static uint8_t vision_turn_count;
static int32_t vision_last_detect_x = -1;
static unsigned long vision_phase_begin_ms;

static float ClampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float AbsFloat(float value)
{
    return value >= 0.0f ? value : -value;
}

static int16_t AbsInt16(int16_t value)
{
    if (value >= 0) return value;
    if (value == INT16_MIN) return INT16_MAX;
    return (int16_t)-value;
}

static int32_t AbsInt32(int32_t value)
{
    if (value >= 0) return value;
    if (value == INT32_MIN) return INT32_MAX;
    return -value;
}

static bool Task_UsesLeader(void)
{
    return selected_task != TASK_1 && selected_task != TASK_NONE;
}

static float Task_CruiseSpeed(void)
{
    switch (selected_task) {
        case TASK_1: return TASK1_CRUISE_SPEED_CM_S;
        case TASK_3: return TASK3_CRUISE_SPEED_CM_S;
        case TASK_4: return TASK4_CRUISE_SPEED_CM_S;
        case TASK_2:
        default: return TASK2_CRUISE_SPEED_CM_S;
    }
}

static float Task_SearchSpeed(void)
{
    switch (selected_task) {
        case TASK_3: return TASK3_SEARCH_SPEED_CM_S;
        case TASK_4: return TASK4_SEARCH_SPEED_CM_S;
        case TASK_2: return TASK2_SEARCH_SPEED_CM_S;
        case TASK_1:
        default: return TASK1_CRUISE_SPEED_CM_S;
    }
}

static float Task_MaxFollowSpeed(void)
{
    switch (selected_task) {
        case TASK_3: return TASK3_CATCHUP_MAX_SPEED_CM_S;
        case TASK_4: return TASK4_SEARCH_SPEED_CM_S;
        case TASK_2: return FOLLOW_CATCHUP_MAX_SPEED_CM_S;
        case TASK_1:
        default: return TASK1_CRUISE_SPEED_CM_S;
    }
}

static float Task_CurveMaxSpeed(void)
{
    if (selected_task == TASK_1) return TASK1_CURVE_MAX_SPEED_CM_S;
    if (selected_task == TASK_2) return TASK2_CURVE_MAX_SPEED_CM_S;
    if (selected_task == TASK_3) return TASK3_CRUISE_SPEED_CM_S;
    return selected_task == TASK_4 ? TASK4_CURVE_MAX_SPEED_CM_S :
                                     FOLLOW_CURVE_MAX_SPEED_CM_S;
}

static float Task_LostTargetSpeed(void)
{
    /* Task 3 must keep running while the two cars use different loops. */
    return selected_task == TASK_3 ? TASK3_CRUISE_SPEED_CM_S :
                                     FOLLOW_LOST_SEARCH_SPEED_CM_S;
}

static uint8_t CountBlackSensors(uint8_t bits)
{
    uint8_t count = 0U;

    while (bits != 0U) {
        count += bits & 0x01U;
        bits >>= 1U;
    }
    return count;
}

/* Returns -1 for inner/left, +1 for outer/right, and 0 for no override. */
static int8_t Task3_UpdateTrackMarkers(void)
{
    uint8_t black_count;
    unsigned long elapsed_ms;

    if (selected_task != TASK_3) return 0;

    black_count = CountBlackSensors(gray_black_bits);
    elapsed_ms = tick_ms - task3_last_route_ms;

    /* A is the only lap counter. The follower starts behind A at lap zero. */
    if (black_count >= TASK3_A_BLACK_MIN_COUNT) {
        if (!task3_a_latched) {
            task3_a_latched = true;
            if (task3_lap_number < 3U) {
                task3_lap_number++;
                if (task3_lap_number == 3U) {
                    /* Measure the final outer lap from A itself. */
                    lap_start_left_count = encoder_get_left();
                    lap_start_right_count = encoder_get_right();
                    lap_travel_cm = 0.0f;
                    lap_finished = false;
                }
            }
            task3_waiting_for_b = task3_lap_number >= 2U;
            task3_b_armed = false;
        }
    } else {
        task3_a_latched = false;
    }

    /*
     * Both B and D can show exactly four black sensors. A disambiguates them:
     * after A arms this check, the first four-black point is B. Trigger once
     * in the same control cycle, then disarm so the opposite D is ignored.
     */
    /* Do not mistake the falling edge of A (8 -> 4 sensors) for B. */
    if (task3_waiting_for_b && !task3_b_armed && black_count <= 2U) {
        task3_b_armed = true;
    }

    if (task3_waiting_for_b && task3_b_armed &&
        black_count == TASK3_B_BLACK_COUNT) {
        task3_waiting_for_b = false;
        task3_b_armed = false;
        task3_inner_route = task3_lap_number == 2U;
        task3_recentering = true;
        task3_center_confirm_count = 0U;
        task3_last_route_ms = tick_ms;
        return task3_inner_route ? -1 : 1;
    }

    if (task3_inner_route &&
        elapsed_ms < TASK3_INNER_ENTRY_HOLD_MS) return -1;
    if (!task3_inner_route &&
        task3_lap_number >= 3U &&
        elapsed_ms < TASK3_OUTER_ENTRY_HOLD_MS) return 1;
    return 0;
}

static bool StartButton_IsPressed(void)
{
    return DL_GPIO_readPins(GPIO_START_PORT,
                            GPIO_START_PIN_START_PIN) == 0U;
}

static bool StartButton_GetPressEvent(unsigned long now_ms)
{
    static bool debounce_active;
    static bool press_reported;
    static unsigned long button_low_begin_ms;

    if (!StartButton_IsPressed()) {
        debounce_active = false;
        press_reported = false;
        return false;
    }

    if (!debounce_active) {
        debounce_active = true;
        button_low_begin_ms = now_ms;
        return false;
    }

    if (!press_reported &&
        (unsigned long)(now_ms - button_low_begin_ms) >=
        START_BUTTON_DEBOUNCE_MS) {
        press_reported = true;
        return true;
    }

    return false;
}

static void GraySensor_Enable(void)
{
    DL_GPIO_clearPins(GPIO_GRAY_EN_PORT, GPIO_GRAY_EN_PIN_GRAY_EN_PIN);
}

static void GraySensor_Select(uint8_t index)
{
    if (index & 0x01U) DL_GPIO_clearPins(Gray_Address_PORT, Gray_Address_PIN_0_PIN);
    else DL_GPIO_setPins(Gray_Address_PORT, Gray_Address_PIN_0_PIN);

    if (index & 0x02U) DL_GPIO_clearPins(Gray_Address_PORT, Gray_Address_PIN_1_PIN);
    else DL_GPIO_setPins(Gray_Address_PORT, Gray_Address_PIN_1_PIN);

    if (index & 0x04U) DL_GPIO_clearPins(Gray_Address_PORT, Gray_Address_PIN_2_PIN);
    else DL_GPIO_setPins(Gray_Address_PORT, Gray_Address_PIN_2_PIN);
}

static uint16_t GraySensor_ReadAdc(void)
{
    uint32_t sum = 0U;

    for (uint8_t i = 0; i < 16U; i++) {
        DL_Common_delayCycles(CPUCLK_FREQ / 100000U);
        sum += DL_ADC12_getMemResult(ADC_GRAY_INST,
                                    ADC_GRAY_ADCMEM_ADC_GRAY_OUT);
    }

    return (uint16_t)(sum / 16U);
}

static void GraySensor_ReadAll(void)
{
    gray_black_bits = 0U;

    for (uint8_t i = 0; i < GRAY_SENSOR_COUNT; i++) {
        GraySensor_Select(i);
        DL_Common_delayCycles(CPUCLK_FREQ / 100000U);
        /* The mux order is opposite to the physical sensor order. */
        gray_values[7U - i] = GraySensor_ReadAdc();
    }

    for (uint8_t i = 0; i < GRAY_SENSOR_COUNT; i++) {
        if (gray_values[i] < GRAY_BLACK_THRESHOLD) {
            gray_black_bits |= (uint8_t)(1U << i);
        }
        gray_bit_string[i] =
            (gray_black_bits & (uint8_t)(1U << i)) ? '1' : '0';
    }
    gray_bit_string[GRAY_SENSOR_COUNT] = '\0';
}

/* Returns line position from -3.5 (left) to +3.5 (right). */
static float GraySensor_GetLineError(bool *found)
{
    static const int16_t position[GRAY_SENSOR_COUNT] = {
        -3500, -2500, -1500, -500, 500, 1500, 2500, 3500
    };
    int32_t weighted_sum = 0;
    uint32_t strength_sum = 0U;

    for (uint8_t i = 0; i < GRAY_SENSOR_COUNT; i++) {
        uint16_t strength = 0U;

        if (gray_values[i] < GRAY_BLACK_THRESHOLD) {
            strength = (uint16_t)(GRAY_BLACK_THRESHOLD - gray_values[i]);
        }
        if (strength >= GRAY_LINE_MIN_STRENGTH) {
            weighted_sum += (int32_t)position[i] * strength;
            strength_sum += strength;
        }
    }

    if (strength_sum == 0U) {
        *found = false;
        return last_line_error;
    }

    *found = true;
    return LINE_SENSOR_DIRECTION *
           ((float)weighted_sum / (float)strength_sum / 1000.0f);
}

static void GraySensor_Show(void)
{
    for (uint8_t i = 0; i < 4U; i++) {
        sprintf((char *)oled_buffer, "%u:%4u %u:%4u", i * 2U,
                gray_values[i * 2U], i * 2U + 1U,
                gray_values[i * 2U + 1U]);
        OLED_ShowString(0, i, oled_buffer, 8);
    }
    sprintf((char *)oled_buffer, "B:%s E:%4.1f", gray_bit_string,
            line_error);
    OLED_ShowString(0, 6, oled_buffer, 8);
}

static void GraySensor_Test(void)
{
    OLED_Clear();
    GraySensor_Enable();
    DL_ADC12_startConversion(ADC_GRAY_INST);
    mspm0_delay_ms(100);

    while (1) {
        GraySensor_ReadAll();
        line_error = GraySensor_GetLineError(&line_found);
        if (line_found) last_line_error = line_error;
        GraySensor_Show();
        mspm0_delay_ms(100);
    }
}

static void MotorEncoder_Show(const char *mode)
{
    sprintf((char *)oled_buffer, "%-12s", mode);
    OLED_ShowString(0, 0, oled_buffer, 8);
    sprintf((char *)oled_buffer, "L%5ld d%4d", (long)encoder_get_left(),
            encoder_get_left_delta());
    OLED_ShowString(0, 2, oled_buffer, 8);
    sprintf((char *)oled_buffer, "R%5ld d%4d", (long)encoder_get_right(),
            encoder_get_right_delta());
    OLED_ShowString(0, 4, oled_buffer, 8);
}

static void MotorEncoder_Test(void)
{
    OLED_Clear();
    encoder_init();
    Motor_On();
    Motor_SetSpeed(MOTOR_LEFT, 40);
    Motor_SetSpeed(MOTOR_RIGHT, 40);

    while (1) {
        MotorEncoder_Show("BOTH 40%");
        mspm0_delay_ms(100);
    }
}

static void Controller_Init(void)
{
    PID_Init(&line_pid, LINE_KP, LINE_KI, LINE_KD,
             -LINE_MAX_DESIRED_RATE_DPS, LINE_MAX_DESIRED_RATE_DPS,
             0.0f, 0.0f);
    PID_Init(&gyro_rate_pid, GYRO_RATE_KP_CURVE, GYRO_RATE_KI, GYRO_RATE_KD,
             -STEERING_MAX_CORRECTION_CM_S,
             STEERING_MAX_CORRECTION_CM_S,
             -40.0f, 40.0f);
    PID_Init(&left_speed_pid, SPEED_KP, SPEED_KI, SPEED_KD,
             -35.0f, 35.0f, -12.0f, 12.0f);
    PID_Init(&right_speed_pid, SPEED_KP, SPEED_KI, SPEED_KD,
             -35.0f, 35.0f, -12.0f, 12.0f);
    PID_Init(&distance_pid, DISTANCE_KP, DISTANCE_KI, DISTANCE_KD,
             -LINE_MAX_SPEED_CM_S, LINE_MAX_SPEED_CM_S,
             -50.0f, 50.0f);
}

static void Controller_Reset(void)
{
    PID_Reset(&line_pid);
    PID_Reset(&gyro_rate_pid);
    PID_Reset(&left_speed_pid);
    PID_Reset(&right_speed_pid);
    PID_Reset(&distance_pid);
    (void)encoder_get_left_delta();
    (void)encoder_get_right_delta();
    desired_yaw_rate_dps = 0.0f;
    line_filter_initialized = false;
    gyro_filter_initialized = false;
    commanded_speed_cm_s = 0.0f;
    distance_target_speed_cm_s = Task_UsesLeader() ?
                                 Task_SearchSpeed() :
                                 TASK1_CRUISE_SPEED_CM_S;
    filtered_distance_cm = 0.0f;
    distance_valid = !Task_UsesLeader();
    leader_acquired = false;
    follow_stopped = false;
    distance_lost_count = 0U;
    leader_acquire_count = 0U;
    lap_start_left_count = encoder_get_left();
    lap_start_right_count = encoder_get_right();
    lap_travel_cm = 0.0f;
    lap_finished = false;
    task3_lap_number = 0U;
    task3_inner_route = false;
    task3_a_latched = false;
    task3_waiting_for_b = false;
    task3_b_armed = false;
    task3_recentering = false;
    task3_center_confirm_count = 0U;
    task3_last_route_ms = 0U;
    left_motor_duty = 0;
    right_motor_duty = 0;
}

static int8_t WheelSpeedControl_Update(PID_Controller *pid,
                                       float target_speed_cm_s,
                                       float measured_speed_cm_s,
                                       float dt_s)
{
    float correction;
    float duty;

    if (target_speed_cm_s < 0.5f) {
        PID_Reset(pid);
        return 0;
    }

    correction = PID_Update(pid, target_speed_cm_s - measured_speed_cm_s,
                            dt_s);
    duty = MOTOR_SPEED_FEEDFORWARD * target_speed_cm_s + correction;
    duty = ClampFloat(duty, MOTOR_MIN_MOVING_DUTY, 100.0f);
    return (int8_t)(duty + 0.5f);
}

static void StopMotion(void)
{
    Motor_Stop();
    commanded_speed_cm_s = 0.0f;
    desired_yaw_rate_dps = 0.0f;
    left_motor_duty = 0;
    right_motor_duty = 0;
    PID_Reset(&line_pid);
    PID_Reset(&gyro_rate_pid);
    PID_Reset(&left_speed_pid);
    PID_Reset(&right_speed_pid);
}

static void DistanceControl_Update(void)
{
    float measured_distance_cm;
    float speed_correction;

    distance_mm = Read_Ultrasonic();
    measured_distance_cm = (float)distance_mm / 10.0f;

    if (measured_distance_cm < ULTRASONIC_MIN_CM ||
        measured_distance_cm > ULTRASONIC_MAX_CM) {
        if (distance_lost_count < UINT8_MAX) distance_lost_count++;
        leader_acquire_count = 0U;

        if (!leader_acquired) {
            distance_valid = false;
            distance_target_speed_cm_s = Task_SearchSpeed();
        } else if (distance_lost_count >= ULTRASONIC_LOST_STOP_COUNT) {
            distance_valid = false;
            distance_target_speed_cm_s = Task_LostTargetSpeed();
            PID_Reset(&distance_pid);
        }
        return;
    }

    if (!leader_acquired) {
        if (measured_distance_cm > LEADER_ACQUIRE_MAX_CM) {
            leader_acquire_count = 0U;
            distance_target_speed_cm_s = Task_SearchSpeed();
            return;
        }

        /* React to the first echo immediately; confirmation only changes state. */
        if (measured_distance_cm <= FOLLOW_STOP_DISTANCE_CM) {
            follow_stopped = true;
            distance_target_speed_cm_s = 0.0f;
        } else {
            distance_target_speed_cm_s =
                ClampFloat(Task_CruiseSpeed() +
                           DISTANCE_KP *
                           (measured_distance_cm - FOLLOW_DISTANCE_CM),
                           0.0f, Task_MaxFollowSpeed());
        }

        if (leader_acquire_count < UINT8_MAX) leader_acquire_count++;
        if (leader_acquire_count < LEADER_ACQUIRE_CONFIRM_COUNT) {
            return;
        }

        leader_acquired = true;
        distance_valid = true;
        filtered_distance_cm = measured_distance_cm;
        PID_Reset(&distance_pid);
    }

    distance_lost_count = 0U;
    if (!distance_valid) {
        filtered_distance_cm = measured_distance_cm;
        distance_valid = true;
    } else {
        filtered_distance_cm += ULTRASONIC_FILTER_ALPHA *
                                (measured_distance_cm -
                                 filtered_distance_cm);
    }

    if (measured_distance_cm <= FOLLOW_EMERGENCY_DISTANCE_CM ||
        (!follow_stopped &&
         measured_distance_cm <= FOLLOW_STOP_DISTANCE_CM)) {
        follow_stopped = true;
        distance_target_speed_cm_s = 0.0f;
        PID_Reset(&distance_pid);
        return;
    }

    if (follow_stopped) {
        if (filtered_distance_cm < FOLLOW_RESUME_DISTANCE_CM) {
            distance_target_speed_cm_s = 0.0f;
            return;
        }
        follow_stopped = false;
        PID_Reset(&distance_pid);
    }

    speed_correction = PID_Update(&distance_pid,
                                  filtered_distance_cm -
                                  FOLLOW_DISTANCE_CM,
                                  (float)DISTANCE_PERIOD_MS / 1000.0f);
    distance_target_speed_cm_s =
        ClampFloat(Task_CruiseSpeed() + speed_correction,
                   0.0f, Task_MaxFollowSpeed());
}

static void LapDistance_Update(void)
{
    int32_t left_pulses =
        AbsInt32(encoder_get_left() - lap_start_left_count);
    int32_t right_pulses =
        AbsInt32(encoder_get_right() - lap_start_right_count);

    /* Average wheel distance approximates the vehicle centre-line distance. */
    lap_travel_cm = ((float)left_pulses + (float)right_pulses) *
                    0.5f * ENCODER_CM_PER_PULSE;
    if (lap_travel_cm >= ONE_LAP_TRAVEL_TARGET_CM) {
        lap_finished = true;
    }
}

static void GyroLineControl_Update(float dt_s)
{
    static uint32_t distance_elapsed_ms = DISTANCE_PERIOD_MS;
    float raw_line_error;
    float raw_yaw_rate_dps;
    float steering_line_error;
    float control_line_error;
    float target_forward_speed;
    float gyro_filter_alpha;
    float steering_correction;
    float left_target_speed;
    float right_target_speed;
    float curve_entry_threshold;
    float curve_entry_rate_dps;
    int8_t task3_route_override;
    int16_t left_pulses = encoder_get_left_delta();
    int16_t right_pulses = encoder_get_right_delta();

    measured_left_speed_cm_s =
        (float)AbsInt16(left_pulses) * ENCODER_CM_PER_PULSE / dt_s;
    measured_right_speed_cm_s =
        (float)AbsInt16(right_pulses) * ENCODER_CM_PER_PULSE / dt_s;
    raw_yaw_rate_dps = GYRO_Z_DIRECTION * corrected_angular_rate_dps[2];

    if (selected_task == TASK_1 ||
        (selected_task == TASK_3 && task3_lap_number >= 3U)) {
        LapDistance_Update();
    }

    GraySensor_ReadAll();
    raw_line_error = GraySensor_GetLineError(&line_found);
    if (selected_task == TASK_1) {
        curve_entry_threshold = TASK1_CURVE_ENTRY_THRESHOLD;
        curve_entry_rate_dps = TASK1_CURVE_ENTRY_RATE_DPS;
    } else if (selected_task == TASK_2) {
        curve_entry_threshold = TASK2_CURVE_ENTRY_THRESHOLD;
        curve_entry_rate_dps = TASK2_CURVE_ENTRY_RATE_DPS;
    } else {
        curve_entry_threshold = LINE_CURVE_ENTRY_THRESHOLD;
        curve_entry_rate_dps = LINE_CURVE_ENTRY_RATE_DPS;
    }
    task3_route_override = Task3_UpdateTrackMarkers();
    if (task3_route_override < 0) {
        /* At the B fork, choose the left/up branch for the inner second lap. */
        raw_line_error = TASK3_INNER_ROUTE_ERROR;
        line_found = true;
    } else if (task3_route_override > 0) {
        /* First and third laps explicitly hold the right/outer branch. */
        raw_line_error = TASK3_OUTER_ROUTE_ERROR;
        line_found = true;
    }

    if (selected_task == TASK_3 && task3_recentering) {
        if (task3_route_override != 0) {
            task3_center_confirm_count = 0U;
        } else if (line_found &&
                   AbsFloat(raw_line_error) <=
                   TASK3_RECENTER_ERROR_MAX) {
            if (task3_center_confirm_count < UINT8_MAX) {
                task3_center_confirm_count++;
            }
            if (task3_center_confirm_count >=
                TASK3_RECENTER_CONFIRM_COUNT) {
                task3_recentering = false;
                task3_center_confirm_count = 0U;
            }
        } else {
            task3_center_confirm_count = 0U;
        }
    }
    if (line_found) {
        float filter_alpha;

        if (line_lost_count > 0U) PID_Reset(&line_pid);
        last_line_error = raw_line_error;
        filter_alpha = AbsFloat(raw_line_error) > 1.0f ?
                       LINE_ERROR_FILTER_ALPHA_CURVE :
                       LINE_ERROR_FILTER_ALPHA_STRAIGHT;
        if (!line_filter_initialized) {
            line_error = raw_line_error;
            line_filter_initialized = true;
        } else {
            line_error += filter_alpha *
                          (raw_line_error - line_error);
        }
        line_lost_count = 0U;
    } else if (line_lost_count < UINT8_MAX) {
        line_lost_count++;
    }

    distance_elapsed_ms += CONTROL_PERIOD_MS;
    if (distance_elapsed_ms >= DISTANCE_PERIOD_MS) {
        distance_elapsed_ms -= DISTANCE_PERIOD_MS;
        if (Task_UsesLeader()) {
            DistanceControl_Update();
        } else {
            /* Task 1 only measures distance; it keeps its fixed cruise speed. */
            distance_mm = Read_Ultrasonic();
        }
    }

    gyro_filter_alpha =
        (!line_found ||
         AbsFloat(raw_line_error) > curve_entry_threshold) ?
        GYRO_RATE_FILTER_ALPHA_CURVE :
        GYRO_RATE_FILTER_ALPHA_STRAIGHT;
    if (!gyro_filter_initialized) {
        measured_yaw_rate_dps = raw_yaw_rate_dps;
        gyro_filter_initialized = true;
    } else {
        measured_yaw_rate_dps += gyro_filter_alpha *
                                 (raw_yaw_rate_dps -
                                  measured_yaw_rate_dps);
    }

    if (line_lost_count >= LINE_LOST_STOP_COUNT) {
        StopMotion();
        return;
    }

    if ((selected_task == TASK_1 || selected_task == TASK_3) &&
        lap_finished) {
        StopMotion();
        return;
    }
    if (Task_UsesLeader() && follow_stopped) {
        StopMotion();
        return;
    }

    target_forward_speed = Task_UsesLeader() ?
                           distance_target_speed_cm_s :
                           TASK1_CRUISE_SPEED_CM_S;
    if (line_found &&
        AbsFloat(raw_line_error) > curve_entry_threshold &&
        target_forward_speed > Task_CurveMaxSpeed()) {
        target_forward_speed = Task_CurveMaxSpeed();
    }
    if (!line_found && target_forward_speed > LINE_RECOVERY_SPEED_CM_S) {
        target_forward_speed = LINE_RECOVERY_SPEED_CM_S;
    }
    if (commanded_speed_cm_s < target_forward_speed) {
        commanded_speed_cm_s += START_ACCELERATION_CM_S2 * dt_s;
        if (commanded_speed_cm_s > target_forward_speed) {
            commanded_speed_cm_s = target_forward_speed;
        }
    } else if (commanded_speed_cm_s > target_forward_speed) {
        float deceleration_cm_s2 = SPEED_DECELERATION_CM_S2;

        if (line_found &&
            AbsFloat(raw_line_error) > curve_entry_threshold) {
            if (selected_task == TASK_1) {
                deceleration_cm_s2 = TASK1_CURVE_DECELERATION_CM_S2;
            } else if (selected_task == TASK_2) {
                deceleration_cm_s2 = TASK2_CURVE_DECELERATION_CM_S2;
            }
        }
        commanded_speed_cm_s -= deceleration_cm_s2 * dt_s;
        if (commanded_speed_cm_s < target_forward_speed) {
            commanded_speed_cm_s = target_forward_speed;
        }
    }

    if (!line_found) {
        desired_yaw_rate_dps = last_line_error >= 0.0f ?
                               LINE_RECOVERY_RATE_DPS :
                               -LINE_RECOVERY_RATE_DPS;
    } else {
        float error_magnitude;

        /* Use raw edge movement for immediate curve entry, filtered error on straights. */
        steering_line_error =
            AbsFloat(raw_line_error) > curve_entry_threshold ?
            raw_line_error : line_error;
        error_magnitude = AbsFloat(steering_line_error);

        if (error_magnitude <= LINE_CENTER_DEADBAND) {
            control_line_error = 0.0f;
        } else {
            control_line_error = steering_line_error > 0.0f ?
                                 error_magnitude - LINE_CENTER_DEADBAND :
                                 -(error_magnitude - LINE_CENTER_DEADBAND);
        }

        desired_yaw_rate_dps = PID_Update(&line_pid, control_line_error,
                                          dt_s);
        desired_yaw_rate_dps += LINE_CURVE_BOOST * control_line_error *
                                AbsFloat(control_line_error);
        if (AbsFloat(raw_line_error) > curve_entry_threshold) {
            desired_yaw_rate_dps += raw_line_error > 0.0f ?
                                    curve_entry_rate_dps :
                                    -curve_entry_rate_dps;
        }
        desired_yaw_rate_dps =
            ClampFloat(desired_yaw_rate_dps,
                       -LINE_MAX_DESIRED_RATE_DPS,
                       LINE_MAX_DESIRED_RATE_DPS);

        if (selected_task == TASK_3 && task3_recentering &&
            task3_route_override == 0 &&
            AbsFloat(raw_line_error) > TASK3_RECENTER_ERROR_MAX) {
            desired_yaw_rate_dps +=
                TASK3_RECENTER_YAW_GAIN * raw_line_error;
            desired_yaw_rate_dps =
                ClampFloat(desired_yaw_rate_dps,
                           -LINE_MAX_DESIRED_RATE_DPS,
                           LINE_MAX_DESIRED_RATE_DPS);
        }
    }
    gyro_rate_pid.kp =
        (line_found &&
         AbsFloat(raw_line_error) <= curve_entry_threshold) ?
        GYRO_RATE_KP_STRAIGHT : GYRO_RATE_KP_CURVE;
    if (selected_task == TASK_3 &&
        (task3_route_override != 0 || task3_recentering)) {
        gyro_rate_pid.output_min = -TASK3_ROUTE_STEERING_MAX_CM_S;
        gyro_rate_pid.output_max = TASK3_ROUTE_STEERING_MAX_CM_S;
    } else if (selected_task == TASK_1 && line_found &&
               AbsFloat(raw_line_error) > curve_entry_threshold) {
        gyro_rate_pid.output_min = -TASK1_CURVE_STEERING_MAX_CM_S;
        gyro_rate_pid.output_max = TASK1_CURVE_STEERING_MAX_CM_S;
    } else if (selected_task == TASK_2 && line_found &&
               AbsFloat(raw_line_error) > curve_entry_threshold) {
        gyro_rate_pid.output_min = -TASK2_CURVE_STEERING_MAX_CM_S;
        gyro_rate_pid.output_max = TASK2_CURVE_STEERING_MAX_CM_S;
    } else {
        gyro_rate_pid.output_min = -STEERING_MAX_CORRECTION_CM_S;
        gyro_rate_pid.output_max = STEERING_MAX_CORRECTION_CM_S;
    }
    steering_correction = PID_Update(&gyro_rate_pid,
                                     desired_yaw_rate_dps -
                                     measured_yaw_rate_dps,
                                     dt_s);

    /*
     * On a straight, retain the common speed integral needed to overcome
     * rolling resistance, but bleed off the left/right integral difference.
     * Without this, curve load differences can accumulate into growing weave.
     */
    if (line_found && AbsFloat(line_error) <= LINE_CENTER_DEADBAND) {
        float average_integral =
            (left_speed_pid.integral + right_speed_pid.integral) * 0.5f;
        left_speed_pid.integral += SPEED_INTEGRAL_BALANCE_ALPHA *
                                   (average_integral -
                                    left_speed_pid.integral);
        right_speed_pid.integral += SPEED_INTEGRAL_BALANCE_ALPHA *
                                    (average_integral -
                                     right_speed_pid.integral);
    }

    left_target_speed = ClampFloat(commanded_speed_cm_s +
                                   steering_correction,
                                   0.0f, LINE_MAX_SPEED_CM_S);
    right_target_speed = ClampFloat(commanded_speed_cm_s -
                                    steering_correction,
                                    0.0f, LINE_MAX_SPEED_CM_S);

    left_motor_duty = WheelSpeedControl_Update(&left_speed_pid,
                                               left_target_speed,
                                               measured_left_speed_cm_s,
                                               dt_s);
    right_motor_duty = WheelSpeedControl_Update(&right_speed_pid,
                                                right_target_speed,
                                                measured_right_speed_cm_s,
                                                dt_s);
    Motor_SetSpeed(MOTOR_LEFT, left_motor_duty);
    Motor_SetSpeed(MOTOR_RIGHT, right_motor_duty);
}

static float WrapDeg180(float angle_deg)
{
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static float Vision_HeadingRightDeg(void)
{
    return VISION_YAW_DIRECTION * euler.angle.yaw;
}

/* Track the digit card shown to the camera while waiting for the button.
 * The candidate persists once the card leaves view; a different card
 * replaces it. */
static void VisionLearning_Update(void)
{
    maixcam_ocr_result_t result;

    if (!maixcam_comm_get_latest(&result)) return;
    if ((uint32_t)((uint32_t)tick_ms - result.received_at_ms) >
        VISION_RESULT_FRESH_MS) {
        return;
    }
    if (result.digit < 1 || result.digit > 8) return;
    if (result.score_milli < VISION_SCORE_MIN_MILLI) return;
    vision_candidate_digit = (uint8_t)result.digit;
}

/* Called on the loop where the start delay finishes and driving begins. */
static void VisionDelivery_Reset(void)
{
    /* Enter through COOLDOWN so the handheld learning card cannot trigger
     * a turn right at launch. */
    vision_state = VISION_COOLDOWN;
    vision_phase_begin_ms = tick_ms;
    vision_hold_yaw_right_deg = Vision_HeadingRightDeg();
    vision_turn_settle_count = 0U;
    vision_turn_count = 0U;
    vision_last_detect_x = -1;
    /* SET_TARGET has no acknowledgement; repeat it once at launch. */
    if (vision_target_digit != 0U) {
        (void)maixcam_comm_set_target(vision_target_digit);
    }
}

static void VisionDelivery_Update(float dt_s)
{
    float raw_yaw_rate_dps;
    float gyro_filter_alpha;
    float heading_error_deg;
    float target_forward_speed;
    float steering_correction;
    float left_target_speed;
    float right_target_speed;
    bool turning;
    int16_t left_pulses = encoder_get_left_delta();
    int16_t right_pulses = encoder_get_right_delta();

    measured_left_speed_cm_s =
        (float)AbsInt16(left_pulses) * ENCODER_CM_PER_PULSE / dt_s;
    measured_right_speed_cm_s =
        (float)AbsInt16(right_pulses) * ENCODER_CM_PER_PULSE / dt_s;
    raw_yaw_rate_dps = GYRO_Z_DIRECTION * corrected_angular_rate_dps[2];

    gyro_filter_alpha = vision_state == VISION_TURNING ?
                        GYRO_RATE_FILTER_ALPHA_CURVE :
                        GYRO_RATE_FILTER_ALPHA_STRAIGHT;
    if (!gyro_filter_initialized) {
        measured_yaw_rate_dps = raw_yaw_rate_dps;
        gyro_filter_initialized = true;
    } else {
        measured_yaw_rate_dps += gyro_filter_alpha *
                                 (raw_yaw_rate_dps -
                                  measured_yaw_rate_dps);
    }

    if (vision_state == VISION_STRAIGHT) {
        maixcam_ocr_result_t result;

        if (maixcam_comm_get_latest(&result) &&
            (uint32_t)((uint32_t)tick_ms - result.received_at_ms) <=
                VISION_RESULT_FRESH_MS &&
            result.digit != 0 &&
            result.digit == (int32_t)vision_target_digit &&
            result.score_milli >= VISION_SCORE_MIN_MILLI &&
            result.center_x >= 0) {
            bool turn_right;

            if (result.center_x >
                VISION_IMG_CENTER_X + VISION_CENTER_DEADBAND_PX) {
                turn_right = true;
            } else if (result.center_x <
                       VISION_IMG_CENTER_X - VISION_CENTER_DEADBAND_PX) {
                turn_right = false;
            } else {
                turn_right = VISION_DEFAULT_TURN_RIGHT != 0;
            }

            vision_last_detect_x = result.center_x;
            vision_turn_target_yaw_deg =
                WrapDeg180(vision_hold_yaw_right_deg +
                           (turn_right ? VISION_TURN_ANGLE_DEG :
                                         -VISION_TURN_ANGLE_DEG));
            vision_turn_settle_count = 0U;
            vision_phase_begin_ms = tick_ms;
            vision_state = VISION_TURNING;
        }
    } else if (vision_state == VISION_TURNING) {
        heading_error_deg = WrapDeg180(vision_turn_target_yaw_deg -
                                       Vision_HeadingRightDeg());
        if (AbsFloat(heading_error_deg) <= VISION_TURN_TOLERANCE_DEG) {
            if (vision_turn_settle_count < UINT8_MAX) {
                vision_turn_settle_count++;
            }
        } else {
            vision_turn_settle_count = 0U;
        }
        if (vision_turn_settle_count >= VISION_TURN_SETTLE_COUNT ||
            (unsigned long)(tick_ms - vision_phase_begin_ms) >=
                VISION_TURN_TIMEOUT_MS) {
            /* Snap to the ideal heading so successive turns stay square. */
            vision_hold_yaw_right_deg = vision_turn_target_yaw_deg;
            vision_turn_count++;
            vision_phase_begin_ms = tick_ms;
            vision_state = VISION_COOLDOWN;
        }
    } else if (vision_state == VISION_COOLDOWN) {
        if ((unsigned long)(tick_ms - vision_phase_begin_ms) >=
            VISION_DETECT_COOLDOWN_MS) {
            vision_state = VISION_STRAIGHT;
        }
    }

    turning = vision_state == VISION_TURNING;

    /* Yaw-angle P loop feeding the existing gyro rate PID. */
    heading_error_deg = WrapDeg180((turning ? vision_turn_target_yaw_deg :
                                              vision_hold_yaw_right_deg) -
                                   Vision_HeadingRightDeg());
    desired_yaw_rate_dps = ClampFloat(
        VISION_YAW_HOLD_KP * heading_error_deg,
        turning ? -VISION_TURN_RATE_LIMIT_DPS : -VISION_MAX_HOLD_RATE_DPS,
        turning ? VISION_TURN_RATE_LIMIT_DPS : VISION_MAX_HOLD_RATE_DPS);

    target_forward_speed = turning ? VISION_TURN_FORWARD_SPEED_CM_S :
                                     VISION_CRUISE_SPEED_CM_S;
    if (commanded_speed_cm_s < target_forward_speed) {
        commanded_speed_cm_s += START_ACCELERATION_CM_S2 * dt_s;
        if (commanded_speed_cm_s > target_forward_speed) {
            commanded_speed_cm_s = target_forward_speed;
        }
    } else if (commanded_speed_cm_s > target_forward_speed) {
        commanded_speed_cm_s -= SPEED_DECELERATION_CM_S2 * dt_s;
        if (commanded_speed_cm_s < target_forward_speed) {
            commanded_speed_cm_s = target_forward_speed;
        }
    }

    gyro_rate_pid.kp = turning ? GYRO_RATE_KP_CURVE : GYRO_RATE_KP_STRAIGHT;
    if (turning) {
        /* Wide clamp lets the inner wheel drop to zero for a tight pivot. */
        gyro_rate_pid.output_min = -VISION_TURN_STEERING_MAX_CM_S;
        gyro_rate_pid.output_max = VISION_TURN_STEERING_MAX_CM_S;
    } else {
        gyro_rate_pid.output_min = -STEERING_MAX_CORRECTION_CM_S;
        gyro_rate_pid.output_max = STEERING_MAX_CORRECTION_CM_S;
    }
    steering_correction = PID_Update(&gyro_rate_pid,
                                     desired_yaw_rate_dps -
                                     measured_yaw_rate_dps,
                                     dt_s);

    left_target_speed = ClampFloat(commanded_speed_cm_s +
                                   steering_correction,
                                   0.0f, LINE_MAX_SPEED_CM_S);
    right_target_speed = ClampFloat(commanded_speed_cm_s -
                                    steering_correction,
                                    0.0f, LINE_MAX_SPEED_CM_S);

    left_motor_duty = WheelSpeedControl_Update(&left_speed_pid,
                                               left_target_speed,
                                               measured_left_speed_cm_s,
                                               dt_s);
    right_motor_duty = WheelSpeedControl_Update(&right_speed_pid,
                                                right_target_speed,
                                                measured_right_speed_cm_s,
                                                dt_s);
    Motor_SetSpeed(MOTOR_LEFT, left_motor_duty);
    Motor_SetSpeed(MOTOR_RIGHT, right_motor_duty);
}

/* Returns true only on the loop where the 2 second delay finishes. */
static bool StartState_Update(unsigned long now_ms)
{
    bool press_event = StartButton_GetPressEvent(now_ms);

    if (run_state != RUN_STATE_RUNNING) Motor_Stop();

    if (press_event && run_state != RUN_STATE_RUNNING) {
#if VISION_DELIVERY_MODE
        /* Ignore the button until the camera has shown us a digit. */
        if (vision_candidate_digit != 0U) {
            vision_target_digit = vision_candidate_digit;
            (void)maixcam_comm_set_target(vision_target_digit);
            selected_task = TASK_VISION;
            run_state = RUN_STATE_START_DELAY;
            start_delay_begin_ms = now_ms;
        }
#else
        selected_task = selected_task >= TASK_4 ? TASK_1 :
                                                  (TaskId)(selected_task + 1);
        run_state = RUN_STATE_START_DELAY;
        start_delay_begin_ms = now_ms;
#endif
    }

    if (run_state == RUN_STATE_START_DELAY) {
        Motor_Stop();
        if ((unsigned long)(now_ms - start_delay_begin_ms) >=
            START_DELAY_MS) {
            Controller_Reset();
            if (selected_task == TASK_VISION) VisionDelivery_Reset();
            Motor_On();
            run_state = RUN_STATE_RUNNING;
            return true;
        }
    }

    return false;
}

static void GyroLineControl_Show(void)
{
    float display_distance_cm;
    maixcam_ocr_result_t ocr_result;

    /* Keep showing distance while Task 1 is selected during its start delay. */
    if (selected_task == TASK_1 && run_state != RUN_STATE_RUNNING) {
        distance_mm = Read_Ultrasonic();
    }
    display_distance_cm = (float)distance_mm / 10.0f;

    sprintf((char *)oled_buffer, "TASK:%u               ",
            (unsigned int)selected_task);
    OLED_ShowString(0, 0, oled_buffer, 8);
#if VISION_DELIVERY_MODE
    {
        char vision_state_char;

        if (run_state == RUN_STATE_WAIT_BUTTON) {
            vision_state_char = 'L';
        } else if (run_state == RUN_STATE_START_DELAY) {
            vision_state_char = 'D';
        } else if (vision_state == VISION_TURNING) {
            vision_state_char = 'T';
        } else if (vision_state == VISION_COOLDOWN) {
            vision_state_char = 'C';
        } else {
            vision_state_char = 'S';
        }
        sprintf((char *)oled_buffer, "V:%c TGT:%u N:%u    ",
                vision_state_char, (unsigned int)vision_target_digit,
                (unsigned int)vision_turn_count);
    }
#else
    sprintf((char *)oled_buffer, "BLACK:%u              ",
            (unsigned int)CountBlackSensors(gray_black_bits));
#endif
    OLED_ShowString(0, 1, oled_buffer, 8);
    sprintf((char *)oled_buffer, "Yaw:%6.1f          ", euler.angle.yaw);
    OLED_ShowString(0, 2, oled_buffer, 8);
    sprintf((char *)oled_buffer, "Pitch:%6.1f        ", euler.angle.pitch);
    OLED_ShowString(0, 3, oled_buffer, 8);
    sprintf((char *)oled_buffer, "Roll:%6.1f         ", euler.angle.roll);
    OLED_ShowString(0, 4, oled_buffer, 8);
    if (display_distance_cm >= ULTRASONIC_MIN_CM &&
        display_distance_cm <= ULTRASONIC_MAX_CM) {
        sprintf((char *)oled_buffer, "DIST:%5.1fcm        ",
                display_distance_cm);
    } else {
        sprintf((char *)oled_buffer, "DIST:---             ");
    }
    OLED_ShowString(0, 5, oled_buffer, 8);

    if (selected_task == TASK_3) {
        /* This is the A-marker counter; zero means A has not been crossed. */
        sprintf((char *)oled_buffer, "LAP:%u/3         ",
                (unsigned int)task3_lap_number);
        OLED_ShowString(0, 6, oled_buffer, 16);
    } else {
#if VISION_DELIVERY_MODE
        /* Learning candidate and the centre X of the last turn trigger. */
        sprintf((char *)oled_buffer, "C:%u X:%ld         ",
                (unsigned int)vision_candidate_digit,
                (long)vision_last_detect_x);
        OLED_ShowString(0, 6, oled_buffer, 8);
#else
        OLED_ShowString(0, 6, (uint8_t *)"                     ", 8);
#endif
        if (maixcam_comm_get_latest(&ocr_result) &&
            (uint32_t)((uint32_t)tick_ms - ocr_result.received_at_ms) <=
                MAIXCAM_LINK_TIMEOUT_MS) {
            sprintf((char *)oled_buffer, "OCR:%ld S%ld X%ld   ",
                    (long)ocr_result.digit,
                    (long)ocr_result.score_milli,
                    (long)ocr_result.center_x);
        } else {
            sprintf((char *)oled_buffer, "OCR:DISCONNECTED     ");
        }
        OLED_ShowString(0, 7, oled_buffer, 8);
    }
}

int main(void)
{
    unsigned long last_control_ms;
    unsigned long last_display_ms;
    unsigned long last_maixcam_enable_ms;
    uint32_t maixcam_last_sequence_seen = 0U;
    bool maixcam_handshake_complete = false;

    SYSCFG_DL_init();
    /* SysConfig also drives this pin low; repeat it here as a visible safety default. */
    DL_GPIO_clearPins(GPIO_BUZZER_PORT, GPIO_BUZZER_PIN_BUZZER_PIN);
    maixcam_comm_init();
    SysTick_Init();
    OLED_Init();
    OLED_Clear();

    GraySensor_Enable();
    DL_ADC12_startConversion(ADC_GRAY_INST);

    OLED_ShowString(0, 0, (uint8_t *)"KEEP CAR STILL", 8);
    OLED_ShowString(0, 2, (uint8_t *)"IMU CAL...", 8);
    IMU660RB_Init();
    Ultrasonic_Init();

    /* Initialise encoders only after IMU setup; both share GPIO group 1. */
    encoder_init();
    Interrupt_Init();

#if GRAY_SENSOR_TEST
    GraySensor_Test();
#endif

#if MOTOR_ENCODER_TEST
    MotorEncoder_Test();
#endif

    Controller_Init();
    Controller_Reset();
    Motor_Stop();
    GraySensor_ReadAll();
    line_error = GraySensor_GetLineError(&line_found);
    if (line_found) last_line_error = line_error;
    OLED_Clear();

    last_control_ms = tick_ms;
    last_display_ms = tick_ms - DISPLAY_PERIOD_MS;
    last_maixcam_enable_ms = tick_ms - MAIXCAM_ENABLE_RETRY_MS;

    while (1) {
        maixcam_ocr_result_t ocr_result;
        bool have_ocr_result;

        maixcam_comm_process();
        unsigned long now_ms = tick_ms;
        bool started_now = StartState_Update(now_ms);

        have_ocr_result = maixcam_comm_get_latest(&ocr_result);
        if (have_ocr_result &&
            ocr_result.sequence != maixcam_last_sequence_seen) {
            maixcam_last_sequence_seen = ocr_result.sequence;
            if (!maixcam_handshake_complete) {
                maixcam_handshake_complete = true;
#if VISION_DELIVERY_MODE
                /* The camera may have rebooted, or kept a stale target
                 * across an MCU reset; re-assert it on every handshake. */
                if (vision_target_digit != 0U) {
                    (void)maixcam_comm_set_target(vision_target_digit);
                } else {
                    (void)maixcam_comm_reset();
                }
#endif
            }
        }
        if (maixcam_handshake_complete && have_ocr_result &&
            (uint32_t)((uint32_t)now_ms - ocr_result.received_at_ms) >
                MAIXCAM_LINK_LOST_MS) {
            /* Enabled cameras stream at 10 Hz even with no digit in view,
             * so silence this long means the link or camera went down. */
            maixcam_handshake_complete = false;
        }
        if (!maixcam_handshake_complete &&
            (unsigned long)(now_ms - last_maixcam_enable_ms) >=
                MAIXCAM_ENABLE_RETRY_MS) {
            last_maixcam_enable_ms = now_ms;
            (void)maixcam_comm_enable();
        }

        if (started_now) last_control_ms = now_ms;

        if (run_state == RUN_STATE_WAIT_BUTTON) VisionLearning_Update();

        if (run_state == RUN_STATE_RUNNING &&
            (unsigned long)(now_ms - last_control_ms) >=
            CONTROL_PERIOD_MS) {
            float dt_s = (float)(now_ms - last_control_ms) / 1000.0f;
            last_control_ms = now_ms;
            if (selected_task == TASK_VISION) {
                VisionDelivery_Update(dt_s);
            } else {
                GyroLineControl_Update(dt_s);
            }
        }

        if ((unsigned long)(now_ms - last_display_ms) >=
            DISPLAY_PERIOD_MS) {
            last_display_ms = now_ms;
            if (run_state != RUN_STATE_RUNNING) {
                GraySensor_ReadAll();
                float raw_line_error =
                    GraySensor_GetLineError(&line_found);
                if (line_found) {
                    last_line_error = raw_line_error;
                    line_error = raw_line_error;
                }
                measured_yaw_rate_dps = GYRO_Z_DIRECTION *
                                        corrected_angular_rate_dps[2];
            }
            GyroLineControl_Show();
        }
    }
}
