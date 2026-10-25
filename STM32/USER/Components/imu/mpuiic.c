#include "mpuiic.h"

/*
 * 以开漏输出模拟 I2C。SDA 在读 ACK/数据时切换为浮空输入，
 * 释放总线时写 1；ATK 模块应提供 SDA/SCL 上拉电阻。
 */
static void MPU_SDA_Input(void)
{
    GPIOB->CRH &= ~(0x0FUL << 12);
    GPIOB->CRH |= (0x04UL << 12); /* 浮空输入 */
}

static void MPU_SDA_Output(void)
{
    GPIOB->CRH &= ~(0x0FUL << 12);
    GPIOB->CRH |= (0x05UL << 12); /* 50 MHz 开漏输出 */
}

static void MPU_SCL_High(void)
{
    GPIO_SetBits(MPU_IIC_SCL_PORT, MPU_IIC_SCL_PIN);
}

static void MPU_SCL_Low(void)
{
    GPIO_ResetBits(MPU_IIC_SCL_PORT, MPU_IIC_SCL_PIN);
}

static void MPU_SDA_High(void)
{
    GPIO_SetBits(MPU_IIC_SDA_PORT, MPU_IIC_SDA_PIN);
}

static void MPU_SDA_Low(void)
{
    GPIO_ResetBits(MPU_IIC_SDA_PORT, MPU_IIC_SDA_PIN);
}

static uint8_t MPU_SDA_Read(void)
{
    return (uint8_t)GPIO_ReadInputDataBit(MPU_IIC_SDA_PORT,
                                          MPU_IIC_SDA_PIN);
}

static void MPU_IIC_Delay(void)
{
    volatile uint32_t i;

    /* 72 MHz 下提供数微秒的建立/保持时间，通信速率约为 100 kHz。 */
    for (i = 0U; i < 40U; i++) {
        __NOP();
    }
}

void MPU_IIC_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin = MPU_IIC_SCL_PIN | MPU_IIC_SDA_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_SCL_PORT, &gpio);

    MPU_SCL_High();
    MPU_SDA_High();
    MPU_IIC_Delay();
}

void MPU_IIC_Start(void)
{
    MPU_SDA_Output();
    MPU_SDA_High();
    MPU_SCL_High();
    MPU_IIC_Delay();
    MPU_SDA_Low();
    MPU_IIC_Delay();
    MPU_SCL_Low();
}

void MPU_IIC_Stop(void)
{
    MPU_SDA_Output();
    MPU_SCL_Low();
    MPU_SDA_Low();
    MPU_IIC_Delay();
    MPU_SCL_High();
    MPU_IIC_Delay();
    MPU_SDA_High();
    MPU_IIC_Delay();
}

uint8_t MPU_IIC_Wait_Ack(void)
{
    uint16_t timeout = 0U;

    MPU_SDA_Input();
    MPU_SDA_High();
    MPU_IIC_Delay();
    MPU_SCL_High();
    MPU_IIC_Delay();

    while (MPU_SDA_Read() != 0U) {
        timeout++;
        if (timeout > 250U) {
            MPU_IIC_Stop();
            return 1U;
        }
        MPU_IIC_Delay();
    }

    MPU_SCL_Low();
    return 0U;
}

void MPU_IIC_Ack(void)
{
    MPU_SCL_Low();
    MPU_SDA_Output();
    MPU_SDA_Low();
    MPU_IIC_Delay();
    MPU_SCL_High();
    MPU_IIC_Delay();
    MPU_SCL_Low();
}

void MPU_IIC_NAck(void)
{
    MPU_SCL_Low();
    MPU_SDA_Output();
    MPU_SDA_High();
    MPU_IIC_Delay();
    MPU_SCL_High();
    MPU_IIC_Delay();
    MPU_SCL_Low();
}

void MPU_IIC_Send_Byte(uint8_t data)
{
    uint8_t bit;

    MPU_SDA_Output();
    MPU_SCL_Low();
    for (bit = 0U; bit < 8U; bit++) {
        if ((data & 0x80U) != 0U) {
            MPU_SDA_High();
        } else {
            MPU_SDA_Low();
        }
        data <<= 1;
        MPU_IIC_Delay();
        MPU_SCL_High();
        MPU_IIC_Delay();
        MPU_SCL_Low();
        MPU_IIC_Delay();
    }
}

uint8_t MPU_IIC_Read_Byte(uint8_t ack)
{
    uint8_t bit;
    uint8_t data = 0U;

    MPU_SDA_Input();
    for (bit = 0U; bit < 8U; bit++) {
        MPU_SCL_Low();
        MPU_IIC_Delay();
        MPU_SCL_High();
        MPU_IIC_Delay();
        data <<= 1;
        if (MPU_SDA_Read() != 0U) {
            data |= 1U;
        }
    }

    if (ack != 0U) {
        MPU_IIC_Ack();
    } else {
        MPU_IIC_NAck();
    }
    return data;
}

uint8_t MPU_IIC_Write_One_Byte(uint8_t device_addr,
                               uint8_t reg_addr,
                               uint8_t data)
{
    MPU_IIC_Start();
    MPU_IIC_Send_Byte((uint8_t)((device_addr << 1) | 0U));
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Send_Byte(reg_addr);
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Send_Byte(data);
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Stop();
    return 0U;
}

uint8_t MPU_IIC_Read_One_Byte(uint8_t device_addr,
                              uint8_t reg_addr,
                              uint8_t *data)
{
    if (data == 0) {
        return 1U;
    }

    MPU_IIC_Start();
    MPU_IIC_Send_Byte((uint8_t)((device_addr << 1) | 0U));
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Send_Byte(reg_addr);
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    MPU_IIC_Start();
    MPU_IIC_Send_Byte((uint8_t)((device_addr << 1) | 1U));
    if (MPU_IIC_Wait_Ack() != 0U) {
        MPU_IIC_Stop();
        return 1U;
    }
    *data = MPU_IIC_Read_Byte(0U);
    MPU_IIC_Stop();
    return 0U;
}
