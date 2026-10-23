#include "kinematics.h"

float max_rpm_;
float wheels_y_distance_;
float pwm_res_;
float wheel_circumference_;
int total_wheels_;

void Kinematics_init(int motor_max_rpm, float max_rpm_ratio,
                     float motor_operating_voltage, float motor_power_max_voltage,
                     float wheel_diameter, float wheels_y_distance);

void Kinematics_CalculateRPM(KinematicsRpm *rpm, KinematicsConfig *config, float linear_x, float linear_y, float angular_z)
{

    float tangential_vel = angular_z * (config->wheels_y_distance_ / 2.0);

    // convert m/s to m/min
    float linear_vel_x_mins = linear_x * 60.0;
    float linear_vel_y_mins = linear_y * 60.0;
    // convert rad/s to rad/min
    float tangential_vel_mins = tangential_vel * 60.0;

    float x_rpm = linear_vel_x_mins / config->wheel_circumference_;
    float y_rpm = linear_vel_y_mins / config->wheel_circumference_;
    float tan_rpm = tangential_vel_mins / config->wheel_circumference_;

    float a_x_rpm = fabs(x_rpm);
    float a_y_rpm = fabs(y_rpm);
    float a_tan_rpm = fabs(tan_rpm);

    float xy_sum = a_x_rpm + a_y_rpm;
    float xtan_sum = a_x_rpm + a_tan_rpm;

    // calculate the scale value how much each target velocity
    // must be scaled down in such cases where the total required RPM
    // is more than the motor's max RPM
    // this is to ensure that the required motion is achieved just with slower speed
    if (xy_sum >= config->max_rpm_ && angular_z == 0)
    {
        float vel_scaler = config->max_rpm_ / xy_sum;

        x_rpm *= vel_scaler;
        y_rpm *= vel_scaler;
    }

    else if (xtan_sum >= config->max_rpm_ && linear_y == 0)
    {
        float vel_scaler = config->max_rpm_ / xtan_sum;

        x_rpm *= vel_scaler;
        tan_rpm *= vel_scaler;
    }

    // calculate for the target motor RPM and direction
    // front-left motor
    rpm->motor1 = x_rpm - y_rpm - tan_rpm;
    rpm->motor1 = constrain(rpm->motor1, -config->max_rpm_, config->max_rpm_);

    // front-right motor
    rpm->motor2 = x_rpm + y_rpm + tan_rpm;
    rpm->motor2 = constrain(rpm->motor2, -config->max_rpm_, config->max_rpm_);

    // rear-left motor
    rpm->motor3 = x_rpm + y_rpm - tan_rpm;
    rpm->motor3 = constrain(rpm->motor3, -config->max_rpm_, config->max_rpm_);

    // rear-right motor
    rpm->motor4 = x_rpm - y_rpm + tan_rpm;
    rpm->motor4 = constrain(rpm->motor4, -config->max_rpm_, config->max_rpm_);
}
