#ifndef STM32_PID_H
#define STM32_PID_H
#include <stdint.h>
#include <stddef.h>

typedef struct
{
    float kp;
    float ki;
    float kd;

    float integral;
    float previous_feedback;

    float error;
    float derivative;
    float output;

    float integral_min;
    float integral_max;

    float output_min;
    float output_max;

    uint8_t initialized;

} PidController;

void PID_Init(PidController *pid, float kp, float ki, float kd, float integral_min, float integral_max, float output_min, float output_max);

void PID_Reset(PidController *pid);

void PID_SetGains(PidController *pid, float kp, float ki, float kd);

void PID_SetLimits(PidController *pid, float integral_min, float integral_max, float output_min, float output_max);

float PID_Update(PidController *pid, float target, float feedback, float dt_s);

#endif
