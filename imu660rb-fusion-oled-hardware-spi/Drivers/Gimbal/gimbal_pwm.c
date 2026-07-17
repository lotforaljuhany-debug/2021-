#include "gimbal_pwm.h"
#include "ti_msp_dl_config.h"

#define GIMBAL_PULSE_MIN_US  (500U)
#define GIMBAL_PULSE_MAX_US  (2500U)

static uint16_t clamp_pulse(uint16_t pulse_us)
{
    if (pulse_us < GIMBAL_PULSE_MIN_US) {
        return GIMBAL_PULSE_MIN_US;
    }
    if (pulse_us > GIMBAL_PULSE_MAX_US) {
        return GIMBAL_PULSE_MAX_US;
    }
    return pulse_us;
}

void gimbal_pwm_set_horizontal_us(uint16_t pulse_us)
{
    DL_TimerG_setCaptureCompareValue(PWM_GIMBAL_INST,
        clamp_pulse(pulse_us), GPIO_PWM_GIMBAL_C0_IDX);
}

void gimbal_pwm_set_vertical_us(uint16_t pulse_us)
{
    DL_TimerG_setCaptureCompareValue(PWM_GIMBAL_INST,
        clamp_pulse(pulse_us), GPIO_PWM_GIMBAL_C1_IDX);
}
