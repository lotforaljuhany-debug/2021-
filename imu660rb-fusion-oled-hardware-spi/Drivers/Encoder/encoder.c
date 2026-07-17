#include "encoder.h"

#define ENC_LEFT_SIGN             (+1)
#define ENC_RIGHT_SIGN            (+1)
#define ENC_COUNTS_PER_WHEEL_REV  (0.0f)
#define WHEEL_CIRCUMFERENCE_CM    (0.0f)

static volatile int32_t enc_left_total = 0;
static volatile int32_t enc_right_total = 0;
static volatile int16_t enc_left_delta = 0;
static volatile int16_t enc_right_delta = 0;

static void Encoder_AddLeft(int16_t delta)
{
    delta = (int16_t)(delta * ENC_LEFT_SIGN);
    enc_left_total += delta;
    enc_left_delta += delta;
}

static void Encoder_AddRight(int16_t delta)
{
    delta = (int16_t)(delta * ENC_RIGHT_SIGN);
    enc_right_total += delta;
    enc_right_delta += delta;
}

void Encoder_Init(void)
{
    Encoder_Reset();

    DL_GPIO_clearInterruptStatus(GPIO_ENC_E1A_PORT, GPIO_ENC_E1A_PIN);
    DL_GPIO_clearInterruptStatus(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN);
    DL_GPIO_clearInterruptStatus(GPIO_ENC_E2A_PORT, GPIO_ENC_E2A_PIN);
    DL_GPIO_clearInterruptStatus(GPIO_ENC_E2B_PORT, GPIO_ENC_E2B_PIN);

    DL_GPIO_enableInterrupt(GPIO_ENC_E1A_PORT, GPIO_ENC_E1A_PIN);
    DL_GPIO_enableInterrupt(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN);
    DL_GPIO_enableInterrupt(GPIO_ENC_E2A_PORT, GPIO_ENC_E2A_PIN);
    DL_GPIO_enableInterrupt(GPIO_ENC_E2B_PORT, GPIO_ENC_E2B_PIN);
}

void Encoder_Reset(void)
{
    __disable_irq();
    enc_left_total = 0;
    enc_right_total = 0;
    enc_left_delta = 0;
    enc_right_delta = 0;
    __enable_irq();
}

void Encoder_HandleGPIOAInterrupt(void)
{
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIOA,
        GPIO_ENC_E1A_PIN | GPIO_ENC_E1B_PIN);

    if (status & GPIO_ENC_E1A_PIN) {
        DL_GPIO_clearInterruptStatus(GPIOA, GPIO_ENC_E1A_PIN);
        if (DL_GPIO_readPins(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN)) {
            Encoder_AddLeft(1);
        } else {
            Encoder_AddLeft(-1);
        }
    }

    if (status & GPIO_ENC_E1B_PIN) {
        DL_GPIO_clearInterruptStatus(GPIOA, GPIO_ENC_E1B_PIN);
        if (DL_GPIO_readPins(GPIO_ENC_E1A_PORT, GPIO_ENC_E1A_PIN)) {
            Encoder_AddLeft(-1);
        } else {
            Encoder_AddLeft(1);
        }
    }
}

void Encoder_HandleGPIOBInterrupt(void)
{
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIOB,
        GPIO_ENC_E2A_PIN | GPIO_ENC_E2B_PIN);

    if (status & GPIO_ENC_E2A_PIN) {
        DL_GPIO_clearInterruptStatus(GPIOB, GPIO_ENC_E2A_PIN);
        if (DL_GPIO_readPins(GPIO_ENC_E2B_PORT, GPIO_ENC_E2B_PIN)) {
            Encoder_AddRight(1);
        } else {
            Encoder_AddRight(-1);
        }
    }

    if (status & GPIO_ENC_E2B_PIN) {
        DL_GPIO_clearInterruptStatus(GPIOB, GPIO_ENC_E2B_PIN);
        if (DL_GPIO_readPins(GPIO_ENC_E2A_PORT, GPIO_ENC_E2A_PIN)) {
            Encoder_AddRight(-1);
        } else {
            Encoder_AddRight(1);
        }
    }
}

int32_t Encoder_GetLeftTotal(void)
{
    int32_t total;
    __disable_irq();
    total = enc_left_total;
    __enable_irq();
    return total;
}

int32_t Encoder_GetRightTotal(void)
{
    int32_t total;
    __disable_irq();
    total = enc_right_total;
    __enable_irq();
    return total;
}

int16_t Encoder_GetLeftDeltaAndClear(void)
{
    int16_t delta;
    __disable_irq();
    delta = enc_left_delta;
    enc_left_delta = 0;
    __enable_irq();
    return delta;
}

int16_t Encoder_GetRightDeltaAndClear(void)
{
    int16_t delta;
    __disable_irq();
    delta = enc_right_delta;
    enc_right_delta = 0;
    __enable_irq();
    return delta;
}

float Encoder_CountsToCm(int32_t counts)
{
    if (ENC_COUNTS_PER_WHEEL_REV <= 0.0f) {
        (void)counts;
        return 0.0f;
    }

    return (float)counts * WHEEL_CIRCUMFERENCE_CM / ENC_COUNTS_PER_WHEEL_REV;
}
