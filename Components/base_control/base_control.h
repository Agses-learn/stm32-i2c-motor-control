#ifndef BASE_CONTROL_H
#define BASE_CONTROL_H
#include "odometry.h"
#include "kinematics.h"
#include "motor_4ch.h"

typedef struct
{
    int motor_max_rpm;
    float max_rpm_ratio;
    float motor_operating_voltage;
    float motor_power_max_voltage;
    float wheel_diameter;
    float wheel_track;
    float initial_x;
    float initial_y;
    float initial_yaw;
    float encoder_counts_per_revolution[4];
    int8_t encoder_sign[4];
} BaseControlConfig;

void BaseControl_Init(const BaseControlConfig *config);
void BaseControl_SetCommand(float linear_x, float linear_y, float angular_z);
void BaseControl_Update(float dt_s);
void BaseControl_GetVelocity(KinematicsVelocities *velocity, float dt_s);
void BaseControl_GetOdometry(Odometry *odometry);

#endif
