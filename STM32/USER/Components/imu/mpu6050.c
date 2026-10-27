#include "mpu6050.h"
#include "mpuiic.h"

extern void delay_ms(unsigned int t);

static uint8_t MPU_Set_AD0_Low(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 关闭 JTAG，保留 SWD，释放 PA15 为普通 GPIO。 */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    GPIO_ResetBits(GPIOA, GPIO_Pin_15);
    return 0U;
}

uint8_t MPU_Init(void)
{
    uint8_t who_am_i;

    MPU_Set_AD0_Low();
    MPU_IIC_Init();

    if (MPU_Write_Byte(MPU_PWR_MGMT_1_REG, 0x80U) != 0U) {
        return 1U;
    }
    delay_ms(100U);

    if (MPU_Write_Byte(MPU_PWR_MGMT_1_REG, 0x00U) != 0U ||
        MPU_Set_Gyro_Fsr(3U) != 0U ||
        MPU_Set_Accel_Fsr(0U) != 0U ||
        MPU_Set_Rate(50U) != 0U ||
        MPU_Write_Byte(0x38U, 0x00U) != 0U ||
        MPU_Write_Byte(0x6AU, 0x00U) != 0U ||
        MPU_Write_Byte(0x23U, 0x00U) != 0U ||
        MPU_Write_Byte(0x37U, 0x80U) != 0U) {
        return 2U;
    }

    if (MPU_Read_Byte(MPU_WHO_AM_I_REG, &who_am_i) != 0U) {
        return 3U;
    }
    if (who_am_i != MPU_ADDR) {
        return 4U;
    }

    if (MPU_Write_Byte(MPU_PWR_MGMT_1_REG, 0x01U) != 0U ||
        MPU_Write_Byte(MPU_PWR_MGMT_2_REG, 0x00U) != 0U ||
        MPU_Set_Rate(50U) != 0U) {
        return 5U;
    }
    return 0U;
}

uint8_t MPU_Set_Gyro_Fsr(uint8_t fsr)
{
    return MPU_Write_Byte(MPU_GYRO_CONFIG_REG, (uint8_t)(fsr << 3));
}

uint8_t MPU_Set_Accel_Fsr(uint8_t fsr)
{
    return MPU_Write_Byte(MPU_ACCEL_CONFIG_REG, (uint8_t)(fsr << 3));
}

uint8_t MPU_Set_LPF(uint16_t lpf)
{
    uint8_t data;

    if (lpf >= 188U) {
        data = 1U;
    } else if (lpf >= 98U) {
        data = 2U;
    } else if (lpf >= 42U) {
        data = 3U;
    } else if (lpf >= 20U) {
        data = 4U;
    } else if (lpf >= 10U) {
        data = 5U;
    } else {
        data = 6U;
    }
    return MPU_Write_Byte(MPU_CONFIG_REG, data);
}

uint8_t MPU_Set_Rate(uint16_t rate)
{
    uint8_t data;

    if (rate > 1000U) {
        rate = 1000U;
    }
    if (rate < 4U) {
        rate = 4U;
    }
    data = (uint8_t)(1000U / rate - 1U);
    if (MPU_Write_Byte(MPU_SMPLRT_DIV_REG, data) != 0U) {
        return 1U;
    }
    return MPU_Set_LPF(rate / 2U);
}

uint8_t MPU_Get_Temperature(int16_t *temperature_cdeg)
{
    uint8_t buf[2];
    int16_t raw;
    float temperature;

    if (temperature_cdeg == 0 || MPU_Read_Len(MPU_ADDR,
                                               MPU_TEMP_OUT_H_REG,
                                               2U, buf) != 0U) {
        return 1U;
    }
    raw = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    temperature = 36.53f + ((float)raw / 340.0f);
    *temperature_cdeg = (int16_t)(temperature * 100.0f);
    return 0U;
}

uint8_t MPU_Get_Gyroscope(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];

    if (gx == 0 || gy == 0 || gz == 0 ||
        MPU_Read_Len(MPU_ADDR, MPU_GYRO_XOUT_H_REG, 6U, buf) != 0U) {
        return 1U;
    }
    *gx = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *gy = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    *gz = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    return 0U;
}

uint8_t MPU_Get_Accelerometer(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];

    if (ax == 0 || ay == 0 || az == 0 ||
        MPU_Read_Len(MPU_ADDR, MPU_ACCEL_XOUT_H_REG, 6U, buf) != 0U) {
        return 1U;
    }
    *ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    *az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    return 0U;
}

uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len,
                      const uint8_t *buf)
{
    uint8_t i;

    if (buf == 0 || len == 0U) {
        return 1U;
    }
    MPU_IIC_Start();
    MPU_IIC_Send_Byte((uint8_t)((addr << 1) | 0U));
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Send_Byte(reg);
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    for (i = 0U; i < len; i++) {
        MPU_IIC_Send_Byte(buf[i]);
        if (MPU_IIC_Wait_Ack() != 0U) {
            MPU_IIC_Stop();
            return 1U;
        }
    }
    MPU_IIC_Stop();
    return 0U;
}

uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len,
                     uint8_t *buf)
{
    uint8_t i;

    if (buf == 0 || len == 0U) {
        return 1U;
    }
    MPU_IIC_Start();
    MPU_IIC_Send_Byte((uint8_t)((addr << 1) | 0U));
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Send_Byte(reg);
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Start();
    MPU_IIC_Send_Byte((uint8_t)((addr << 1) | 1U));
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    for (i = 0U; i < len; i++) {
        buf[i] = MPU_IIC_Read_Byte((i + 1U < len) ? 1U : 0U);
    }
    MPU_IIC_Stop();
    return 0U;
}

uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data)
{
    return MPU_Write_Len(MPU_ADDR, reg, 1U, &data);
}

uint8_t MPU_Read_Byte(uint8_t reg, uint8_t *data)
{
    return MPU_Read_Len(MPU_ADDR, reg, 1U, data);
}
