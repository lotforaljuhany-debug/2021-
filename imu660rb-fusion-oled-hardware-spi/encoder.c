#include "encoder.h"

static volatile int32_t enc_l_total = 0, enc_r_total = 0;
static volatile int16_t enc_l_delta = 0, enc_r_delta = 0;

void encoder_init(void)
{
    enc_l_total = 0;
    enc_r_total = 0;
    enc_l_delta = 0;
    enc_r_delta = 0;

    DL_GPIO_initDigitalInputFeatures(GPIO_ENC_E1A_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ENC_E1B_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ENC_E2A_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ENC_E2B_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_GPIO_setUpperPinsPolarity(GPIO_ENC_E1B_PORT, DL_GPIO_PIN_31_EDGE_RISE);
    DL_GPIO_clearInterruptStatus(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN);
    DL_GPIO_enableInterrupt(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN);

    DL_GPIO_setLowerPinsPolarity(GPIO_ENC_E2A_PORT, DL_GPIO_PIN_0_EDGE_RISE);
    DL_GPIO_clearInterruptStatus(GPIO_ENC_E2A_PORT, GPIO_ENC_E2A_PIN);
    DL_GPIO_enableInterrupt(GPIO_ENC_E2A_PORT, GPIO_ENC_E2A_PIN);

    /*
     * Count one rising edge per quadrature period, just like the left wheel.
     * Counting both E2A and E2B with the old direction test made the two
     * increments cancel each other and caused a speed PID to saturate.
     */
    DL_GPIO_clearInterruptStatus(GPIO_ENC_E2B_PORT, GPIO_ENC_E2B_PIN);
    DL_GPIO_disableInterrupt(GPIO_ENC_E2B_PORT, GPIO_ENC_E2B_PIN);

    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}

void encoder_gpioa_irq_handler(void)
{
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN);

    if (status & GPIO_ENC_E1B_PIN) {
        DL_GPIO_clearInterruptStatus(GPIO_ENC_E1B_PORT, GPIO_ENC_E1B_PIN);
        if (DL_GPIO_readPins(GPIO_ENC_E1A_PORT, GPIO_ENC_E1A_PIN)) {
            enc_l_total++;
            enc_l_delta++;
        } else {
            enc_l_total--;
            enc_l_delta--;
        }
    }
}

void encoder_gpiob_irq_handler(void)
{
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIO_ENC_E2A_PORT,
                                                        GPIO_ENC_E2A_PIN);

    if (status & GPIO_ENC_E2A_PIN) {
        DL_GPIO_clearInterruptStatus(GPIO_ENC_E2A_PORT, GPIO_ENC_E2A_PIN);
        if (DL_GPIO_readPins(GPIO_ENC_E2B_PORT, GPIO_ENC_E2B_PIN)) {
            enc_r_total++;
            enc_r_delta++;
        } else {
            enc_r_total--;
            enc_r_delta--;
        }
    }
}

void encoder_poll(void) {}

int32_t encoder_get_left(void)
{
    return enc_l_total;
}

int32_t encoder_get_right(void)
{
    return enc_r_total;
}

int16_t encoder_get_left_delta(void)
{
    __disable_irq();
    int16_t delta = enc_l_delta;
    enc_l_delta = 0;
    __enable_irq();
    return delta;
}

int16_t encoder_get_right_delta(void)
{
    __disable_irq();
    int16_t delta = enc_r_delta;
    enc_r_delta = 0;
    __enable_irq();
    return delta;
}

float encoder_to_cm(int32_t pulses)
{
    return pulses * 0.05691f;
}
