#ifndef KINEMATICS_H
#define KINEMATICS_H

#define RPM_TO_RPS (1.0f / 60.0f)
#define RPS_TO_RPM (60.0f)

typedef struct
{
    float motor1;
    float motor2;
    float motor3;
    float motor4;
} KinematicsRpm;

typedef struct
{
    float linear_x;
    float linear_y;
    float angular_z;
} KinematicsVelocities;
typedef struct
{
    float max_rpm_;
    float wheels_x_distance_;
    float wheels_y_distance_;
    float pwm_res_;
    float wheel_circumference_;
    int total_wheels_;
} KinematicsConfig;

void Kinematics_init(KinematicsConfig *config, int motor_max_rpm, float max_rpm_ratio,
                     float motor_operating_voltage, float motor_power_max_voltage,
                     float wheel_diameter, float wheels_y_distance);
void Kinematics_GetVelocities(float rpm1, float rpm2, float rpm3, float rpm4);

void Kinematics_CalculateRPM(KinematicsRpm *rpm, KinematicsConfig *config, float linear_x, float linear_y, float angular_z);
#endif
