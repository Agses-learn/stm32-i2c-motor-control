#include <math.h>
#include "odometry.h"

#define ODOMETRY_PI       3.14159265358979323846f
#define ODOMETRY_TWO_PI  (2.0f * ODOMETRY_PI)

void Odometry_Init(Odometry *odom, float x_pos_, float y_pos_, float yaw_rad_)
{
    if (odom == 0)
        return;

    odom->x_pos = x_pos_;
    odom->y_pos = y_pos_;
    odom->yaw_rad = yaw_rad_;

    while (odom->yaw_rad > ODOMETRY_PI)
        odom->yaw_rad -= ODOMETRY_TWO_PI;
    while (odom->yaw_rad < -ODOMETRY_PI)
        odom->yaw_rad += ODOMETRY_TWO_PI;
}

void Odometry_Update(Odometry *odom, float vel_dt, float linear_vel_x, float linear_vel_y, float angular_vel_z)
{
    float delta_yaw;
    float cos_yaw;
    float sin_yaw;
    float delta_x;
    float delta_y;

    if (odom == 0 || vel_dt <= 0.0f)
        return;

    delta_yaw = angular_vel_z * vel_dt; // radians
    cos_yaw = cosf(odom->yaw_rad);
    sin_yaw = sinf(odom->yaw_rad);
    delta_x = (linear_vel_x * cos_yaw - linear_vel_y * sin_yaw) * vel_dt; // m
    delta_y = (linear_vel_x * sin_yaw + linear_vel_y * cos_yaw) * vel_dt; // m

    // calculate current position of the robot
    odom->x_pos += delta_x;
    odom->y_pos += delta_y;
    odom->yaw_rad += delta_yaw;

    while (odom->yaw_rad > ODOMETRY_PI)
        odom->yaw_rad -= ODOMETRY_TWO_PI;
    while (odom->yaw_rad < -ODOMETRY_PI)
        odom->yaw_rad += ODOMETRY_TWO_PI;
}
