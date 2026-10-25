#ifndef MPU6050_H
#define MPU6050_H

#include "stm32f10x.h"

#define MPU_ADDR                 0x68U

#define MPU_SMPLRT_DIV_REG       0x19U
#define MPU_CONFIG_REG           0x1AU
#define MPU_GYRO_CONFIG_REG      0x1BU
#define MPU_ACCEL_CONFIG_REG     0x1CU
#define MPU_ACCEL_XOUT_H_REG     0x3BU
#define MPU_TEMP_OUT_H_REG       0x41U
#define MPU_GYRO_XOUT_H_REG      0x43U
#define MPU_PWR_MGMT_1_REG       0x6BU
#define MPU_PWR_MGMT_2_REG       0x6CU
#define MPU_WHO_AM_I_REG         0x75U

uint8_t MPU_Init(void);
uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len,
                      const uint8_t *buf);
uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len,
                     uint8_t *buf);
uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data);
uint8_t MPU_Read_Byte(uint8_t reg, uint8_t *data);

uint8_t MPU_Set_Gyro_Fsr(uint8_t fsr);
uint8_t MPU_Set_Accel_Fsr(uint8_t fsr);
uint8_t MPU_Set_LPF(uint16_t lpf);
uint8_t MPU_Set_Rate(uint16_t rate);

uint8_t MPU_Get_Temperature(int16_t *temperature_cdeg);
uint8_t MPU_Get_Gyroscope(int16_t *gx, int16_t *gy, int16_t *gz);
uint8_t MPU_Get_Accelerometer(int16_t *ax, int16_t *ay, int16_t *az);

#endif
