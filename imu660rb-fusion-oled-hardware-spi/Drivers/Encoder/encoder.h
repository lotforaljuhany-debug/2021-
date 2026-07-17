#ifndef _ENCODER_H_
#define _ENCODER_H_

#include "ti_msp_dl_config.h"
#include <stdint.h>

/*
 * 双路 AB 相编码器
 *   左轮: A=PA28, B=PA31
 *   右轮: A=PB0,  B=PB12
 *
 * SysConfig 中四个输入均配置为上拉、上升沿中断。
 * 当前采用 A/B 两相上升沿 x2 计数。
 */

void Encoder_Init(void);
void Encoder_Reset(void);

void Encoder_HandleGPIOAInterrupt(void);
void Encoder_HandleGPIOBInterrupt(void);

int32_t Encoder_GetLeftTotal(void);
int32_t Encoder_GetRightTotal(void);
int16_t Encoder_GetLeftDeltaAndClear(void);
int16_t Encoder_GetRightDeltaAndClear(void);

float Encoder_CountsToCm(int32_t counts);

#endif /* _ENCODER_H_ */
