#ifndef MPU_IIC_H
#define MPU_IIC_H

#include "stm32f10x.h"

/* ATK-MPU6050 V1.1 的独立软件 I2C：PB10=SCL，PB11=SDA。 */
#define MPU_IIC_SCL_PORT       GPIOB
#define MPU_IIC_SCL_PIN        GPIO_Pin_10
#define MPU_IIC_SDA_PORT       GPIOB
#define MPU_IIC_SDA_PIN        GPIO_Pin_11

void MPU_IIC_Init(void);
void MPU_IIC_Start(void);
void MPU_IIC_Stop(void);
uint8_t MPU_IIC_Wait_Ack(void);
void MPU_IIC_Ack(void);
void MPU_IIC_NAck(void);
void MPU_IIC_Send_Byte(uint8_t data);
uint8_t MPU_IIC_Read_Byte(uint8_t ack);

uint8_t MPU_IIC_Write_One_Byte(uint8_t device_addr,
                               uint8_t reg_addr,
                               uint8_t data);
uint8_t MPU_IIC_Read_One_Byte(uint8_t device_addr,
                              uint8_t reg_addr,
                              uint8_t *data);

#endif
