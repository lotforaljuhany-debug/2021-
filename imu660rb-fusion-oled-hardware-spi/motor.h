#ifndef MOTOR_H
#define MOTOR_H

#include "ti_msp_dl_config.h"

#define MOTOR_LEFT   0
#define MOTOR_RIGHT  1

void Motor_On(void);
void Motor_Off(void);
void Motor_SetSpeed(uint8_t side, int8_t duty);
void Motor_Stop(void);

#endif
