#include "motor.h"

#define PWM_PERIOD   1000

#define L_IN1_SET()   DL_GPIO_setPins(GPIO_MOTOR_L_IN1_PORT, GPIO_MOTOR_L_IN1_PIN)
#define L_IN1_CLR()   DL_GPIO_clearPins(GPIO_MOTOR_L_IN1_PORT, GPIO_MOTOR_L_IN1_PIN)
#define L_IN2_SET()   DL_GPIO_setPins(GPIO_MOTOR_L_IN2_PORT, GPIO_MOTOR_L_IN2_PIN)
#define L_IN2_CLR()   DL_GPIO_clearPins(GPIO_MOTOR_L_IN2_PORT, GPIO_MOTOR_L_IN2_PIN)
#define R_IN1_SET()   DL_GPIO_setPins(GPIO_MOTOR_R_IN1_PORT, GPIO_MOTOR_R_IN1_PIN)
#define R_IN1_CLR()   DL_GPIO_clearPins(GPIO_MOTOR_R_IN1_PORT, GPIO_MOTOR_R_IN1_PIN)
#define R_IN2_SET()   DL_GPIO_setPins(GPIO_MOTOR_R_IN2_PORT, GPIO_MOTOR_R_IN2_PIN)
#define R_IN2_CLR()   DL_GPIO_clearPins(GPIO_MOTOR_R_IN2_PORT, GPIO_MOTOR_R_IN2_PIN)
#define STBY_SET()    DL_GPIO_setPins(GPIO_MOTOR_STBY_PORT, GPIO_MOTOR_STBY_PIN)
#define STBY_CLR()    DL_GPIO_clearPins(GPIO_MOTOR_STBY_PORT, GPIO_MOTOR_STBY_PIN)

static uint32_t duty_to_compare(int16_t mag)
{
    if (mag < 0) mag = 0;
    if (mag > 100) mag = 100;
    return (uint32_t)((PWM_PERIOD * mag) / 100);
}

void Motor_On(void)
{
    STBY_SET();
    DL_TimerA_startCounter(PWM_MOTOR_INST);
}

void Motor_Off(void)
{
    STBY_CLR();
    L_IN1_CLR();
    L_IN2_CLR();
    R_IN1_CLR();
    R_IN2_CLR();
    DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C0_IDX);
    DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C1_IDX);
}

void Motor_SetSpeed(uint8_t side, int8_t duty)
{
    uint8_t forward = (duty >= 0);
    int16_t mag = forward ? duty : -duty;
    uint32_t compare = duty_to_compare(mag);

    if (side == MOTOR_LEFT) {
        if (forward) {
            L_IN1_SET();
            L_IN2_CLR();
        } else {
            L_IN1_CLR();
            L_IN2_SET();
        }
        DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, compare, GPIO_PWM_MOTOR_C0_IDX);
    } else {
        if (forward) {
            R_IN1_SET();
            R_IN2_CLR();
        } else {
            R_IN1_CLR();
            R_IN2_SET();
        }
        DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, compare, GPIO_PWM_MOTOR_C1_IDX);
    }
}

void Motor_Stop(void)
{
    L_IN1_CLR();
    L_IN2_CLR();
    R_IN1_CLR();
    R_IN2_CLR();
    DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C0_IDX);
    DL_TimerA_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C1_IDX);
}
