#include "kinematics.h"
#include <math.h>

#define KINEMATICS_PI 3.14159265358979323846f

static float Kinematics_Clamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

void Kinematics_init(KinematicsConfig *config, int motor_max_rpm, float max_rpm_ratio,
                     float motor_operating_voltage, float motor_power_max_voltage,
                     float wheel_diameter, float wheels_y_distance)
{
    float power_voltage;

    if (config == 0)
        return;

    if (max_rpm_ratio < 0.0f)
        max_rpm_ratio = 0.0f;

    /* Match Linorobot's voltage derating: limit the configured motor power
     * voltage to the actual operating voltage before calculating max RPM. */
    if (motor_operating_voltage > 0.0f) {
        power_voltage = Kinematics_Clamp(motor_power_max_voltage,
                                         0.0f, motor_operating_voltage);
        config->max_rpm_ = ((power_voltage / motor_operating_voltage) *
                            (float)motor_max_rpm) * max_rpm_ratio;
    }
    else {
        config->max_rpm_ = 0.0f;
    }
    config->wheels_x_distance_ = 0.0f;
    config->wheels_y_distance_ = wheels_y_distance;
    config->pwm_res_ = 100.0f;
    config->wheel_circumference_ = KINEMATICS_PI * wheel_diameter;
}

void Kinematics_GetVelocities(KinematicsVelocities *velocities, const KinematicsConfig *config,
                              float rpm1, float rpm2, float rpm3, float rpm4)
{
    float left_rpm;
    float right_rpm;

    if (velocities == 0 || config == 0 ||
        config->wheel_circumference_ <= 0.0f ||
        config->wheels_y_distance_ <= 0.0f)
    {
        if (velocities != 0) {
            velocities->linear_x = 0.0f;
            velocities->linear_y = 0.0f;
            velocities->angular_z = 0.0f;
        }
        return;
    }

    /* A/C are the left side and B/D are the right side. */
    left_rpm = (rpm1 + rpm3) * 0.5f;
    right_rpm = (rpm2 + rpm4) * 0.5f;

    velocities->linear_x =
        (left_rpm + right_rpm) * 0.5f *
        config->wheel_circumference_ * RPM_TO_RPS;
    velocities->linear_y = 0.0f;
    velocities->angular_z =
        (right_rpm - left_rpm) * RPM_TO_RPS *
        config->wheel_circumference_ /
        config->wheels_y_distance_;
}

uint8_t Kinematics_CalculateWheelSpeeds(KinematicsWheelSpeeds *speeds,
                                        float linear_x, float angular_z,
                                        float wheel_track_m,
                                        float max_wheel_m_s)
{
    float left_m_s;
    float right_m_s;
    float max_abs_m_s;
    float scale;

    if (speeds == 0 || wheel_track_m < 0.0f || max_wheel_m_s <= 0.0f ||
        (wheel_track_m == 0.0f && angular_z != 0.0f))
    {
        return 0U;
    }

    left_m_s = linear_x - angular_z * wheel_track_m * 0.5f;
    right_m_s = linear_x + angular_z * wheel_track_m * 0.5f;

    /* Scale both sides together to retain the requested turn radius. */
    max_abs_m_s = fmaxf(fabsf(left_m_s), fabsf(right_m_s));
    if (max_abs_m_s > max_wheel_m_s)
    {
        scale = max_wheel_m_s / max_abs_m_s;
        left_m_s *= scale;
        right_m_s *= scale;
    }

    speeds->motor1 = left_m_s;
    speeds->motor2 = right_m_s;
    speeds->motor3 = left_m_s;
    speeds->motor4 = right_m_s;
    return 1U;
}

void Kinematics_CalculateRPM(KinematicsRpm *rpm, const KinematicsConfig *config,
                             float linear_x, float linear_y, float angular_z)
{
    KinematicsWheelSpeeds wheel_speeds;
    float rpm_per_m_s;

    if (rpm == 0 || config == 0 ||
        config->wheel_circumference_ <= 0.0f ||
        config->max_rpm_ <= 0.0f)
    {
        if (rpm != 0) {
            rpm->motor1 = 0.0f;
            rpm->motor2 = 0.0f;
            rpm->motor3 = 0.0f;
            rpm->motor4 = 0.0f;
        }
        return;
    }

    /* Differential drive has no lateral velocity component. */
    (void)linear_y;

    if (Kinematics_CalculateWheelSpeeds(
            &wheel_speeds, linear_x, angular_z,
            config->wheels_y_distance_,
            config->max_rpm_ * config->wheel_circumference_ * RPM_TO_RPS) == 0U)
    {
        rpm->motor1 = 0.0f;
        rpm->motor2 = 0.0f;
        rpm->motor3 = 0.0f;
        rpm->motor4 = 0.0f;
        return;
    }

    rpm_per_m_s = RPS_TO_RPM / config->wheel_circumference_;
    rpm->motor1 = Kinematics_Clamp(wheel_speeds.motor1 * rpm_per_m_s,
                                   -config->max_rpm_, config->max_rpm_);
    rpm->motor2 = Kinematics_Clamp(wheel_speeds.motor2 * rpm_per_m_s,
                                   -config->max_rpm_, config->max_rpm_);
    rpm->motor3 = Kinematics_Clamp(wheel_speeds.motor3 * rpm_per_m_s,
                                   -config->max_rpm_, config->max_rpm_);
    rpm->motor4 = Kinematics_Clamp(wheel_speeds.motor4 * rpm_per_m_s,
                                   -config->max_rpm_, config->max_rpm_);
}
