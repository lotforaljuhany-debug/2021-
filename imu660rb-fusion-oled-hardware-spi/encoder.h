#ifndef ENCODER_H
#define ENCODER_H

#include "ti_msp_dl_config.h"

void encoder_init(void);
void encoder_poll(void);
void encoder_gpioa_irq_handler(void);
void encoder_gpiob_irq_handler(void);
int32_t encoder_get_left(void);
int32_t encoder_get_right(void);
int16_t encoder_get_left_delta(void);
int16_t encoder_get_right_delta(void);
float encoder_to_cm(int32_t pulses);

#endif
