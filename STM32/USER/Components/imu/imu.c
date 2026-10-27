#include "imu.h"
#include "mpu6050.h"

uint8_t IMU_Init(void)
{
    return MPU_Init();
}

uint8_t IMU_ReadWhoAmI(uint8_t *who_am_i)
{
    if (who_am_i == 0) {
        return 1U;
    }
    return MPU_Read_Byte(MPU_WHO_AM_I_REG, who_am_i);
}

uint8_t IMU_ReadRaw(IMU_RawData *data)
{
    if (data == 0) {
        return 1U;
    }

    if (MPU_Get_Accelerometer(&data->accel_x,
                              &data->accel_y,
                              &data->accel_z) != 0U) {
        return 2U;
    }
    if (MPU_Get_Gyroscope(&data->gyro_x,
                          &data->gyro_y,
                          &data->gyro_z) != 0U) {
        return 3U;
    }
    if (MPU_Get_Temperature(&data->temperature_cdeg) != 0U) {
        return 4U;
    }
    return 0U;
}
