#include "ultrasonic_gpio.h"
#include "clock.h"

#define ULTRASONIC_TIMEOUT_MS  (10)

void Ultrasonic_Init(void)
{
    static const DL_TimerA_ClockConfig clockConfig = {
        .clockSel    = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale    = 79U,
    };

    static const DL_TimerA_TimerConfig timerConfig = {
        .period     = TIMER_ULTRASONIC_INST_LOAD_VALUE,
        .timerMode  = DL_TIMER_TIMER_MODE_ONE_SHOT_UP,
        .startTimer = DL_TIMER_STOP,
    };

    DL_GPIO_initDigitalOutput(GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_IOMUX);
    DL_GPIO_initDigitalInputFeatures(GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_clearPins(GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PIN);
    DL_GPIO_enableOutput(GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PIN);
    DL_GPIO_disableOutput(GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_PIN);

    DL_TimerA_reset(TIMER_ULTRASONIC_INST);
    DL_TimerA_enablePower(TIMER_ULTRASONIC_INST);
    delay_cycles(POWER_STARTUP_DELAY);
    DL_TimerA_setClockConfig(TIMER_ULTRASONIC_INST, (DL_TimerA_ClockConfig *) &clockConfig);
    DL_TimerA_initTimerMode(TIMER_ULTRASONIC_INST, (DL_TimerA_TimerConfig *) &timerConfig);
    DL_TimerA_enableClock(TIMER_ULTRASONIC_INST);
}

uint16_t Read_Ultrasonic(void)
{
    unsigned long start, cur;
    uint16_t distVal;

    mspm0_get_clock_ms(&start);
    DL_Timer_setTimerCount(TIMER_ULTRASONIC_INST, 0);
    DL_Timer_clearInterruptStatus(TIMER_ULTRASONIC_INST, DL_TIMER_INTERRUPT_LOAD_EVENT);

    DL_GPIO_setPins(GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PIN);
    DL_Common_delayCycles(CPUCLK_FREQ/100000);
    DL_GPIO_clearPins(GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_TRIG_PIN);

    while (!DL_GPIO_readPins(GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_PIN))
    {
        mspm0_get_clock_ms(&cur);
        if(cur >= (start + ULTRASONIC_TIMEOUT_MS))
        {
            return 0;
        }
    }

    DL_Timer_startCounter(TIMER_ULTRASONIC_INST);

    while (DL_GPIO_readPins(GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_PORT, GPIO_ULTRASONIC_PIN_ULTRASONIC_ECHO_PIN))
    {
        if(DL_Timer_getRawInterruptStatus(TIMER_ULTRASONIC_INST, DL_TIMER_INTERRUPT_LOAD_EVENT))
        {
            DL_Timer_stopCounter(TIMER_ULTRASONIC_INST);
            return 0;
        }
    }

    DL_Timer_stopCounter(TIMER_ULTRASONIC_INST);
    distVal = DL_Timer_getTimerCount(TIMER_ULTRASONIC_INST) * 0.17;
    return distVal;
}