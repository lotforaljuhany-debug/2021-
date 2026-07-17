#ifndef GIMBAL_PWM_H
#define GIMBAL_PWM_H

#include <stdint.h>

/* TIMG7 is configured by SysConfig for PA3 (CCP0) and PA4 (CCP1), 50 Hz. */
void gimbal_pwm_set_horizontal_us(uint16_t pulse_us);
void gimbal_pwm_set_vertical_us(uint16_t pulse_us);

#endif /* GIMBAL_PWM_H */
