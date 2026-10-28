#ifndef BASE_CONTROL_H
#define BASE_CONTROL_H

#include <stdint.h>
#include "odometry.h"
#include "kinematics.h"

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
/* Queue the latest ROS chassis command; Update applies it to the board. */
void BaseControl_SetCommand(float linear_x, float angular_z,
                            uint32_t received_ms, uint32_t generation);
void BaseControl_ClearCommand(void);
/* Apply/expire commands and consume the encoder sample for odometry.
 * Returns 1 only when a fresh, calibrated odometry estimate was produced. */
uint8_t BaseControl_Update(uint32_t timestamp_ms,
                           const int32_t encoder_total[4],
                           uint8_t encoder_valid);
uint8_t BaseControl_IsCommandActive(void);
uint8_t BaseControl_HasMotorFault(void);
uint8_t BaseControl_GetVelocity(KinematicsVelocities *velocity);
uint8_t BaseControl_GetOdometry(Odometry *odometry);

#endif
