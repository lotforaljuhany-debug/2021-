#ifndef _HAL_TB6612_H_
#define _HAL_TB6612_H_

#include "ti_msp_dl_config.h"
#include <stdint.h>

/*
 * TB6612 两轮电机驱动
 *
 * 参考 C:\Users\ASUS\Desktop\资料库\24diansai-M0-3.7\keil\Hal\hal_tb6612.c/h
 * 的 2WD 写法，目标工程硬件映射如下：
 *   左 PWM : PB4  / TIMA1_CCP0 / PWM_MOTOR C0
 *   右 PWM : PB1  / TIMA1_CCP1 / PWM_MOTOR C1
 *   左方向: PA12 / PA24
 *   右方向: PB20 / PB13
 *   STBY  : PA15
 *
 * PWM 为正向 compare：0=停，1000=满占空比附近。
 */

void Motor_Init(void);
void Motor_Enable(void);
void Motor_Disable(void);
void Motor_Stop(void);

void Motor_Foreward_Left(uint16_t pwm);
void Motor_Backward_Left(uint16_t pwm);
void Motor_Foreward_Right(uint16_t pwm);
void Motor_Backward_Right(uint16_t pwm);

void Motor_SetPwm(int16_t left_pwm, int16_t right_pwm);

#endif /* _HAL_TB6612_H_ */
