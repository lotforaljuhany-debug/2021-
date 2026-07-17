#ifndef _STRAIGHT_CONTROL_H_
#define _STRAIGHT_CONTROL_H_

#include "ti_msp_dl_config.h"
#include <stdint.h>

#define STRAIGHT_FAULT_NONE        (0U)
#define STRAIGHT_FAULT_ENCODER     (1U)

typedef struct {
    int16_t target_counts;
    int16_t left_counts;
    int16_t right_counts;
    int16_t left_pwm;
    int16_t right_pwm;
    int16_t left_target_counts;
    int16_t right_target_counts;
    int16_t left_actual_counts;
    int16_t right_actual_counts;
    int32_t left_total;
    int32_t right_total;
    int32_t diff_total;
    uint8_t running;
    uint8_t fault_code;
} StraightControlStatus_t;

void StraightControl_Init(void);
void StraightControl_Start(void);
void StraightControl_Stop(void);
void StraightControl_Task5ms(void);
uint8_t StraightControl_IsRunning(void);
void StraightControl_GetStatus(StraightControlStatus_t *status);

#endif /* _STRAIGHT_CONTROL_H_ */
