#ifndef IMU_H
#define IMU_H

#include "stm32f10x.h"

typedef struct
{
    int16_t accel_x;          /* 原始加速度，当前量程为 ±2 g */
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;           /* 原始角速度，当前量程为 ±2000 dps */
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t temperature_cdeg; /* 摄氏度乘 100，例如 2534 表示 25.34 °C */
} IMU_RawData;

uint8_t IMU_Init(void);
uint8_t IMU_ReadWhoAmI(uint8_t *who_am_i);
uint8_t IMU_ReadRaw(IMU_RawData *data);

#endif
