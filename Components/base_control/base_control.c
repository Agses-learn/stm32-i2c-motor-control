#include "base_control.h"

static KinematicsRpm s_rpm;
static KinematicsConfig s_kinematics_config;
static Odometry s_odometry;
static BaseControlConfig s_config;
static int16_t s_encoder[4];
static float s_rpm_actual[4];
static uint8_t s_initialized;

void BaseControl_Init(const BaseControlConfig *config)
{
    int i;

    s_initialized = 0;
    motor_speed_set(0.0f, 0.0f, 0.0f, 0.0f);

    if (config == 0 || config->motor_max_rpm <= 0 ||
        config->max_rpm_ratio <= 0.0f ||
        config->motor_operating_voltage <= 0.0f ||
        config->wheel_diameter <= 0.0f ||
        config->wheel_track <= 0.0f)
    {
        return;
    }

    s_config = *config;
    Kinematics_init(&s_kinematics_config,
                    s_config.motor_max_rpm,
                    s_config.max_rpm_ratio,
                    s_config.motor_operating_voltage,
                    s_config.motor_power_max_voltage,
                    s_config.wheel_diameter,
                    s_config.wheel_track);

    if (s_kinematics_config.max_rpm_ <= 0.0f ||
        s_kinematics_config.wheel_circumference_ <= 0.0f)
    {
        return;
    }

    s_rpm.motor1 = 0.0f;
    s_rpm.motor2 = 0.0f;
    s_rpm.motor3 = 0.0f;
    s_rpm.motor4 = 0.0f;
    for (i = 0; i < 4; i++) {
        s_encoder[i] = 0;
        s_rpm_actual[i] = 0.0f;
    }

    Odometry_Init(&s_odometry,
                  s_config.initial_x,
                  s_config.initial_y,
                  s_config.initial_yaw);
    s_initialized = 1;
}

void BaseControl_SetCommand(float linear_x, float linear_y, float angular_z)
{
    if (!s_initialized)
        return;

    Kinematics_CalculateRPM(&s_rpm, &s_kinematics_config,
                            linear_x, linear_y, angular_z);
    motor_speed_set(-s_rpm.motor1 / s_kinematics_config.max_rpm_,
                    -s_rpm.motor2 / s_kinematics_config.max_rpm_,
                    -s_rpm.motor3 / s_kinematics_config.max_rpm_,
                    -s_rpm.motor4 / s_kinematics_config.max_rpm_);
}

void BaseControl_Update(float dt_s)
{
    (void)dt_s;
}

void BaseControl_GetVelocity(KinematicsVelocities *velocity, float dt_s)
{
    int i;

    if (velocity == 0 || !s_initialized || dt_s <= 0.0f ||
        !Motor_ReadEncoder20ms(s_encoder))
    {
        if (velocity != 0) {
            velocity->linear_x = 0.0f;
            velocity->linear_y = 0.0f;
            velocity->angular_z = 0.0f;
        }
        return;
    }

    for (i = 0; i < 4; i++) {
        if (s_config.encoder_counts_per_revolution[i] <= 0.0f) {
            velocity->linear_x = 0.0f;
            velocity->linear_y = 0.0f;
            velocity->angular_z = 0.0f;
            return;
        }

        s_rpm_actual[i] =
            ((float)s_encoder[i] * (float)s_config.encoder_sign[i]) * 60.0f /
            (s_config.encoder_counts_per_revolution[i] * dt_s);
    }

    Kinematics_GetVelocities(velocity, &s_kinematics_config,
                             s_rpm_actual[0], s_rpm_actual[1],
                             s_rpm_actual[2], s_rpm_actual[3]);
}

void BaseControl_GetOdometry(Odometry *odometry)
{
    if (odometry == 0 || !s_initialized)
        return;

    *odometry = s_odometry;
}
