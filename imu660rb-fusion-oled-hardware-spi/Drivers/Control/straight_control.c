#include "straight_control.h"
#include "../Encoder/encoder.h"
#include "../Motor/hal_tb6612.h"

#define STRAIGHT_TARGET_COUNTS_PER_20MS  (8.0f)
#define STRAIGHT_TARGET_TOTAL_COUNTS     (800L)
#define STRAIGHT_RAMP_STEP_COUNTS        (1.0f)
#define SPEED_CTRL_DIV                   (4U)
#define SPEED_KP                         (20.0f)
#define SPEED_KI                         (2.0f)
#define STRAIGHT_KP                      (0.15f)
#define STRAIGHT_KD                      (0.30f)
#define STRAIGHT_CORR_MAX_COUNTS         (4.0f)
#define PWM_OUTPUT_MAX                   (500.0f)
#define PWM_STEP_MAX                     (40.0f)
#define ENCODER_FAULT_PWM_THRESHOLD      (250.0f)
#define ENCODER_FAULT_ZERO_LIMIT         (25U)

typedef struct {
    float out;
    float last_err;
} speed_pi_t;

static StraightControlStatus_t s_status;
static speed_pi_t s_left_pi;
static speed_pi_t s_right_pi;
static uint8_t s_div_count = 0;
static float s_target_now = 0.0f;
static uint16_t s_left_zero_count = 0;
static uint16_t s_right_zero_count = 0;

static float Straight_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float Straight_Clamp(float value, float min_value, float max_value)
{
    if (value > max_value) {
        return max_value;
    }
    if (value < min_value) {
        return min_value;
    }
    return value;
}

static int16_t Straight_ToInt16(float value)
{
    if (value >= 0.0f) {
        return (int16_t)(value + 0.5f);
    }
    return (int16_t)(value - 0.5f);
}

static void Straight_ResetPi(void)
{
    s_left_pi.out = 0.0f;
    s_left_pi.last_err = 0.0f;
    s_right_pi.out = 0.0f;
    s_right_pi.last_err = 0.0f;
    s_div_count = 0;
    s_target_now = 0.0f;
    s_left_zero_count = 0;
    s_right_zero_count = 0;
}

static float Straight_RunPi(speed_pi_t *pi, float target, float feedback)
{
    float err = target - feedback;
    float add = SPEED_KP * (err - pi->last_err) + SPEED_KI * err;

    add = Straight_Clamp(add, -PWM_STEP_MAX, PWM_STEP_MAX);
    pi->out += add;
    pi->out = Straight_Clamp(pi->out, -PWM_OUTPUT_MAX, PWM_OUTPUT_MAX);
    pi->last_err = err;

    return pi->out;
}

static void Straight_CheckEncoderFault(void)
{
    if (!s_status.running) {
        return;
    }

    if ((Straight_Abs(s_left_pi.out) > ENCODER_FAULT_PWM_THRESHOLD) &&
        (s_status.left_actual_counts == 0)) {
        s_left_zero_count++;
    } else {
        s_left_zero_count = 0;
    }

    if ((Straight_Abs(s_right_pi.out) > ENCODER_FAULT_PWM_THRESHOLD) &&
        (s_status.right_actual_counts == 0)) {
        s_right_zero_count++;
    } else {
        s_right_zero_count = 0;
    }

    if ((s_left_zero_count >= ENCODER_FAULT_ZERO_LIMIT) ||
        (s_right_zero_count >= ENCODER_FAULT_ZERO_LIMIT)) {
        s_status.fault_code = STRAIGHT_FAULT_ENCODER;
        StraightControl_Stop();
    }
}

void StraightControl_Init(void)
{
    StraightControl_Stop();
    s_status.fault_code = STRAIGHT_FAULT_NONE;
}

void StraightControl_Start(void)
{
    Encoder_Reset();
    Straight_ResetPi();
    s_status.target_counts = (int16_t)STRAIGHT_TARGET_COUNTS_PER_20MS;
    s_status.left_counts = 0;
    s_status.right_counts = 0;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.left_target_counts = 0;
    s_status.right_target_counts = 0;
    s_status.left_actual_counts = 0;
    s_status.right_actual_counts = 0;
    s_status.left_total = 0;
    s_status.right_total = 0;
    s_status.diff_total = 0;
    s_status.fault_code = STRAIGHT_FAULT_NONE;
    s_status.running = 1U;
    Motor_Enable();
}

void StraightControl_Stop(void)
{
    s_status.running = 0U;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.left_target_counts = 0;
    s_status.right_target_counts = 0;
    Straight_ResetPi();
    Motor_SetPwm(0, 0);
}

void StraightControl_Task5ms(void)
{
    if (!s_status.running) {
        Motor_SetPwm(0, 0);
        return;
    }

    s_div_count++;
    if (s_div_count < SPEED_CTRL_DIV) {
        return;
    }
    s_div_count = 0;

    int16_t left_counts = Encoder_GetLeftDeltaAndClear();
    int16_t right_counts = Encoder_GetRightDeltaAndClear();

    s_status.left_counts = left_counts;
    s_status.right_counts = right_counts;
    s_status.left_actual_counts = left_counts;
    s_status.right_actual_counts = right_counts;
    s_status.left_total = Encoder_GetLeftTotal();
    s_status.right_total = Encoder_GetRightTotal();
    s_status.diff_total = s_status.left_total - s_status.right_total;

    if (s_target_now < STRAIGHT_TARGET_COUNTS_PER_20MS) {
        s_target_now += STRAIGHT_RAMP_STEP_COUNTS;
        if (s_target_now > STRAIGHT_TARGET_COUNTS_PER_20MS) {
            s_target_now = STRAIGHT_TARGET_COUNTS_PER_20MS;
        }
    }

    float diff = (float)s_status.diff_total;
    float speed_diff = (float)(left_counts - right_counts);
    float corr = STRAIGHT_KP * diff + STRAIGHT_KD * speed_diff;
    corr = Straight_Clamp(corr, -STRAIGHT_CORR_MAX_COUNTS, STRAIGHT_CORR_MAX_COUNTS);

    float left_target = s_target_now - corr;
    float right_target = s_target_now + corr;
    left_target = Straight_Clamp(left_target, 0.0f, STRAIGHT_TARGET_COUNTS_PER_20MS + STRAIGHT_CORR_MAX_COUNTS);
    right_target = Straight_Clamp(right_target, 0.0f, STRAIGHT_TARGET_COUNTS_PER_20MS + STRAIGHT_CORR_MAX_COUNTS);

    float left_pwm = Straight_RunPi(&s_left_pi, left_target, (float)left_counts);
    float right_pwm = Straight_RunPi(&s_right_pi, right_target, (float)right_counts);

    s_status.left_target_counts = Straight_ToInt16(left_target);
    s_status.right_target_counts = Straight_ToInt16(right_target);
    s_status.left_pwm = Straight_ToInt16(left_pwm);
    s_status.right_pwm = Straight_ToInt16(right_pwm);

    Motor_SetPwm(s_status.left_pwm, s_status.right_pwm);
    Straight_CheckEncoderFault();

    int32_t avg_total = (s_status.left_total + s_status.right_total) / 2;
    if (avg_total >= STRAIGHT_TARGET_TOTAL_COUNTS) {
        StraightControl_Stop();
    }
}

uint8_t StraightControl_IsRunning(void)
{
    return s_status.running;
}

void StraightControl_GetStatus(StraightControlStatus_t *status)
{
    if (status == 0) {
        return;
    }

    *status = s_status;
}
