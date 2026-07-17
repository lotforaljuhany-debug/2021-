#ifndef PID_H
#define PID_H

#include <stdbool.h>

/*
 * Small, header-only PID controller for the MSPM0 project.  Keeping the
 * implementation here means CCS will not need an extra source-file entry.
 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float previous_error;
    float output_min;
    float output_max;
    float integral_min;
    float integral_max;
    bool has_previous_error;
} PID_Controller;

static inline float PID_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static inline void PID_Init(PID_Controller *pid,
                            float kp, float ki, float kd,
                            float output_min, float output_max,
                            float integral_min, float integral_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
    pid->has_previous_error = false;
}

static inline void PID_Reset(PID_Controller *pid)
{
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->has_previous_error = false;
}

/*
 * error must be "wanted value - measured value", except when the caller has
 * a more useful signed error (the following-distance loop is one example).
 * dt_s is the real controller period in seconds.
 */
static inline float PID_Update(PID_Controller *pid, float error, float dt_s)
{
    float derivative = 0.0f;
    float candidate_integral;
    float output;

    if (dt_s <= 0.0f) return 0.0f;

    if (pid->has_previous_error) {
        derivative = (error - pid->previous_error) / dt_s;
    }

    candidate_integral = PID_Clamp(pid->integral + error * dt_s,
                                   pid->integral_min,
                                   pid->integral_max);
    output = pid->kp * error + pid->ki * candidate_integral
             + pid->kd * derivative;

    /* Conditional integration prevents integral wind-up at output limits. */
    if (!((output > pid->output_max && error > 0.0f) ||
          (output < pid->output_min && error < 0.0f))) {
        pid->integral = candidate_integral;
    }

    output = pid->kp * error + pid->ki * pid->integral
             + pid->kd * derivative;
    pid->previous_error = error;
    pid->has_previous_error = true;
    return PID_Clamp(output, pid->output_min, pid->output_max);
}

#endif /* PID_H */
