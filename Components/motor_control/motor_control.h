#ifndef STM32_MOTOR_CONTROL_H
#define STM32_MOTOR_CONTROL_H
#include <stdint.h>
#include "pid.h"
#include "motor_4ch.h"

#define MOTOR_CHANNEL_COUNT       4
#define MOTOR_CONTROL_PERIOD_S    0.02f
#define MOTOR_PWM_MIN             (-100.0f)
#define MOTOR_PWM_MAX             (100.0f)

typedef enum
{
    MOTOR_CHANNEL_A = 0,
    MOTOR_CHANNEL_B,
    MOTOR_CHANNEL_C,
    MOTOR_CHANNEL_D
} MotorChannel;

typedef struct
{
    float kp;
    float ki;
    float kd;

    float integral_min;
    float integral_max;

    float output_min;
    float output_max;
} MotorPidConfig;

void MotorControl_Init(const MotorPidConfig config[MOTOR_CHANNEL_COUNT]);

void MotorControl_Reset(void);

void MotorControl_Enable(uint8_t enable);

void MotorControl_SetTarget(MotorChannel channel, float target);

void MotorControl_SetTargets(float target_a, float target_b, float target_c, float target_d);

void MotorControl_SetGains(MotorChannel channel, float kp, float ki, float kd);

void MotorControl_SetLimits(MotorChannel channel, float integral_min, float integral_max, float output_min, float output_max);

void MotorControl_Update(float dt_s);

void MotorControl_Stop(void);

#endif
