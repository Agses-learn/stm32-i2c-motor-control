#ifndef ODOMETRY_H
#define ODOMETRY_H

typedef struct
{
    float x_pos;
    float y_pos;
    float yaw_rad;
} Odometry;

void Odometry_Init(Odometry *odom, float x_pos_, float y_pos_, float yaw_rad_);
void Odometry_Update(Odometry *odom, float vel_dt, float linear_vel_x, float linear_vel_y, float angular_vel_z);

#endif
