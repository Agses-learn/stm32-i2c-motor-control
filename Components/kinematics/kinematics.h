#ifndef KINEMATICS_H
#define KINEMATICS_H

#define RPM_TO_RPS (1.0f / 60.0f)
#define RPS_TO_RPM 60.0f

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
    /* For a differential chassis this is the left-to-right wheel distance. */
    float wheels_y_distance_;
    float pwm_res_;
    float wheel_circumference_;
} KinematicsConfig;

/* wheel_diameter and wheels_y_distance are expressed in metres. */
void Kinematics_init(KinematicsConfig *config, int motor_max_rpm, float max_rpm_ratio,
                     float motor_operating_voltage, float motor_power_max_voltage,
                     float wheel_diameter, float wheels_y_distance);

/* Convert wheel RPM (A, B, C, D) back to chassis velocity. */
void Kinematics_GetVelocities(KinematicsVelocities *velocities,
                              const KinematicsConfig *config,
                              float rpm1, float rpm2, float rpm3, float rpm4);

/* Convert chassis velocity to wheel RPM (A, B, C, D).
 * Positive linear_x means forward. Apply the motor-board direction sign
 * when sending the result to the board. */
void Kinematics_CalculateRPM(KinematicsRpm *rpm, const KinematicsConfig *config,
                             float linear_x, float linear_y, float angular_z);

#endif
