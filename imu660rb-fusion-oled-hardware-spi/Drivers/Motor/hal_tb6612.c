#include "hal_tb6612.h"

#define MOTOR_PWM_PERIOD       (1000U)
#define MOTOR_PWM_MAX          (900U)
#define MOTOR_LEFT_DIR_SIGN    (+1)
#define MOTOR_RIGHT_DIR_SIGN   (+1)
#define MOTOR_LEFT_DEADZONE    (0U)
#define MOTOR_RIGHT_DEADZONE   (0U)

#define L_IN1_SET()    DL_GPIO_setPins(GPIO_MOTOR_L_IN1_PORT, GPIO_MOTOR_L_IN1_PIN)
#define L_IN1_CLR()    DL_GPIO_clearPins(GPIO_MOTOR_L_IN1_PORT, GPIO_MOTOR_L_IN1_PIN)
#define L_IN2_SET()    DL_GPIO_setPins(GPIO_MOTOR_L_IN2_PORT, GPIO_MOTOR_L_IN2_PIN)
#define L_IN2_CLR()    DL_GPIO_clearPins(GPIO_MOTOR_L_IN2_PORT, GPIO_MOTOR_L_IN2_PIN)

#define R_IN1_SET()    DL_GPIO_setPins(GPIO_MOTOR_R_IN1_PORT, GPIO_MOTOR_R_IN1_PIN)
#define R_IN1_CLR()    DL_GPIO_clearPins(GPIO_MOTOR_R_IN1_PORT, GPIO_MOTOR_R_IN1_PIN)
#define R_IN2_SET()    DL_GPIO_setPins(GPIO_MOTOR_R_IN2_PORT, GPIO_MOTOR_R_IN2_PIN)
#define R_IN2_CLR()    DL_GPIO_clearPins(GPIO_MOTOR_R_IN2_PORT, GPIO_MOTOR_R_IN2_PIN)

#define STBY_SET()     DL_GPIO_setPins(GPIO_MOTOR_STBY_PORT, GPIO_MOTOR_STBY_PIN)
#define STBY_CLR()     DL_GPIO_clearPins(GPIO_MOTOR_STBY_PORT, GPIO_MOTOR_STBY_PIN)

static uint16_t Motor_LimitPwm(uint16_t pwm)
{
    if (pwm > MOTOR_PWM_MAX) {
        pwm = MOTOR_PWM_MAX;
    }
    return pwm;
}

static uint16_t Motor_ApplyDeadzone(uint16_t pwm, uint16_t deadzone)
{
    if (pwm == 0U) {
        return 0U;
    }

    if (pwm < deadzone) {
        pwm = deadzone;
    }

    return Motor_LimitPwm(pwm);
}

static void Motor_SetLeftCompare(uint16_t compare)
{
    DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, compare, GPIO_PWM_MOTOR_C0_IDX);
}

static void Motor_SetRightCompare(uint16_t compare)
{
    DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, compare, GPIO_PWM_MOTOR_C1_IDX);
}

void Motor_Init(void)
{
    Motor_Stop();
    Motor_Enable();
}

void Motor_Enable(void)
{
    STBY_SET();
    DL_TimerA_startCounter(PWM_MOTOR_INST);
}

void Motor_Disable(void)
{
    Motor_Stop();
    STBY_CLR();
}

void Motor_Stop(void)
{
    L_IN1_CLR();
    L_IN2_CLR();
    R_IN1_CLR();
    R_IN2_CLR();
    Motor_SetLeftCompare(0U);
    Motor_SetRightCompare(0U);
}

void Motor_Foreward_Left(uint16_t pwm)
{
    pwm = Motor_ApplyDeadzone(pwm, MOTOR_LEFT_DEADZONE);
    L_IN1_SET();
    L_IN2_CLR();
    Motor_SetLeftCompare(pwm);
}

void Motor_Backward_Left(uint16_t pwm)
{
    pwm = Motor_ApplyDeadzone(pwm, MOTOR_LEFT_DEADZONE);
    L_IN1_CLR();
    L_IN2_SET();
    Motor_SetLeftCompare(pwm);
}

void Motor_Foreward_Right(uint16_t pwm)
{
    pwm = Motor_ApplyDeadzone(pwm, MOTOR_RIGHT_DEADZONE);
    R_IN1_SET();
    R_IN2_CLR();
    Motor_SetRightCompare(pwm);
}

void Motor_Backward_Right(uint16_t pwm)
{
    pwm = Motor_ApplyDeadzone(pwm, MOTOR_RIGHT_DEADZONE);
    R_IN1_CLR();
    R_IN2_SET();
    Motor_SetRightCompare(pwm);
}

void Motor_SetPwm(int16_t left_pwm, int16_t right_pwm)
{
    int32_t left = (int32_t)left_pwm * MOTOR_LEFT_DIR_SIGN;
    int32_t right = (int32_t)right_pwm * MOTOR_RIGHT_DIR_SIGN;

    if (left > (int32_t)MOTOR_PWM_MAX) {
        left = MOTOR_PWM_MAX;
    } else if (left < -(int32_t)MOTOR_PWM_MAX) {
        left = -(int32_t)MOTOR_PWM_MAX;
    }

    if (right > (int32_t)MOTOR_PWM_MAX) {
        right = MOTOR_PWM_MAX;
    } else if (right < -(int32_t)MOTOR_PWM_MAX) {
        right = -(int32_t)MOTOR_PWM_MAX;
    }

    if (left > 0) {
        Motor_Foreward_Left((uint16_t)left);
    } else if (left < 0) {
        Motor_Backward_Left((uint16_t)(-left));
    } else {
        L_IN1_CLR();
        L_IN2_CLR();
        Motor_SetLeftCompare(0U);
    }

    if (right > 0) {
        Motor_Foreward_Right((uint16_t)right);
    } else if (right < 0) {
        Motor_Backward_Right((uint16_t)(-right));
    } else {
        R_IN1_CLR();
        R_IN2_CLR();
        Motor_SetRightCompare(0U);
    }
}
