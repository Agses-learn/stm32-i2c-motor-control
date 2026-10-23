#include <math.h>
#include "odometry.h"

Odometry odom;

void Odometry_Init(Odometry *odom, float x_pos_, float y_pos_, float yaw_rad_)
{
    odom.x_pos = x_pos_;
    odom.y_pos = y_pos_;
    odom.yaw_rad = yaw_rad_;
}

void Odometry_Update(Odometry *odom, float vel_dt, float linear_vel_x, float linear_vel_y, float angular_vel_z)
{
    float delta_yaw = angular_vel_z * vel_dt; // radians
    float cos_yaw = cos(odom.yaw_rad);
    float sin_yaw = sin(odom.yaw_rad);
    float delta_x = (linear_vel_x * cos_yaw - linear_vel_y * sin_yaw) * vel_dt; // m
    float delta_y = (linear_vel_x * sin_yaw + linear_vel_y * cos_yaw) * vel_dt; // m

    // calculate current position of the robot
    odom.x_pos += delta_x;
    odom.y_pos += delta_y;
    odom.yaw_rad += delta_yaw;
}
