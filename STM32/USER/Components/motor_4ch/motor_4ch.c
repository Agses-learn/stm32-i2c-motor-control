#include "motor_4ch.h"

// ==================== 配置宏定义 ====================
#define MOTOR_I2C_ADDR      0x51    // 电机驱动板 I2C 地址(7位)

// 寄存器地址
#define REG_ADC_BATTERY         0x00
#define REG_ENCODER_TOTAL       0x01
#define REG_ENCODER_20MS        0x02
#define REG_MOTOR_TYPE          0x03
#define REG_ENCODER_POLARITY    0x04
#define REG_MOTOR_PWM           0x05
#define REG_MOTOR_SPEED         0x06
#define REG_ENCODER_CLEAR       0x07

/* 超时回调函数 */
static uint32_t I2C_TIMEOUT_UserCallback(uint8_t errorCode)
{
	printf("Motor iic errorCode = %d\r\n", errorCode);
	i2c_stop(); // 超时后发送停止信号，释放总线
	return 0;
}

// ==================== 1. 设置电机类型 ====================
uint8_t Motor_SetType(uint8_t type)
{
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);  // 写
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(1);

    i2c_write_byte(REG_MOTOR_TYPE);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(2);

    i2c_write_byte(type);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(3);

    i2c_stop();
    return 1;
}

// ==================== 2. 设置编码器极性 ====================
uint8_t Motor_SetEncoderPolarity(uint8_t polarity)
{
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(4);

    i2c_write_byte(REG_ENCODER_POLARITY);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(5);

    i2c_write_byte(polarity);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(6);

    i2c_stop();
    return 1;
}

// ==================== 3. 电机开环 PWM 控制 ====================
uint8_t Motor_SetPWM(uint8_t pwmA, uint8_t pwmB, uint8_t pwmC, uint8_t pwmD)
{
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(7);

    i2c_write_byte(REG_MOTOR_PWM);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(8);

    i2c_write_byte(pwmA); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(33);
    i2c_write_byte(pwmB); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(34);
    i2c_write_byte(pwmC); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(35);
    i2c_write_byte(pwmD); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(36);

    i2c_stop();
    return 1;
}

// ==================== 4. 电机闭环速度控制 ====================
uint8_t Motor_SetSpeed(uint8_t speedA, uint8_t speedB, uint8_t speedC, uint8_t speedD)
{
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(9);

    i2c_write_byte(REG_MOTOR_SPEED);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(10);

    i2c_write_byte(speedA); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(43);
    i2c_write_byte(speedB); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(44);
    i2c_write_byte(speedC); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(45);
    i2c_write_byte(speedD); if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(46);

    i2c_stop();
    return 1;
}

// ==================== 5. 清零编码器累计值 ====================
uint8_t Motor_ClearEncoder(void)
{
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(11);

    i2c_write_byte(REG_ENCODER_CLEAR);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(12);

    /* 清零寄存器后发送参数0，完成编码器清零命令 */
    i2c_write_byte(0x00);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(22);

    i2c_stop();
    return 1;
}

// ==================== 6. 读取电池电压 ADC ====================
uint16_t Motor_ReadBattery(void)
{
    uint8_t h, l;
	uint16_t voltage;
	
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(13);

    i2c_write_byte(REG_ADC_BATTERY);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(14);
	
	delay_ms(2);
	
    // 重启读
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 1); // 读
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(15);

    h = i2c_read_byte(1);  // ACK
    l = i2c_read_byte(0);  // NACK

    i2c_stop();
    voltage = (h << 8) | l;
    return voltage;
}

// ==================== 7. 读取 20ms 编码器增量(16位) ====================
uint8_t Motor_ReadEncoder20ms(int16_t enc[4])
{
    uint8_t buf[8];
    uint8_t i;
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(16);

    i2c_write_byte(REG_ENCODER_20MS);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(17);
	
	delay_ms(2);
	
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 1);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(18);

    for(i = 0; i < 8; i++){
        buf[i] = i2c_read_byte(i < 7 ? 1 : 0);
    }

    i2c_stop();
    enc[0] = (buf[0]<<8) | buf[1];
    enc[1] = (buf[2]<<8) | buf[3];
    enc[2] = (buf[4]<<8) | buf[5];
    enc[3] = (buf[6]<<8) | buf[7];
    return 1;
}

// ==================== 8. 读取编码器累计值(32位) ====================
uint8_t Motor_ReadEncoderTotal(int32_t enc[4])
{
    uint8_t buf[16];
    uint8_t i;
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 0);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(19);

    i2c_write_byte(REG_ENCODER_TOTAL);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(20);
	
	delay_ms(2);
	
    i2c_start();
    i2c_write_byte(MOTOR_I2C_ADDR << 1 | 1);
    if(i2c_wait_ack()) return I2C_TIMEOUT_UserCallback(21);

    for(i = 0; i < 16; i++){
        buf[i] = i2c_read_byte(i < 15 ? 1 : 0);
    }

    i2c_stop();
    enc[0] = ((uint32_t)buf[0]<<24) | ((uint32_t)buf[1]<<16) | (buf[2]<<8) | buf[3];
    enc[1] = ((uint32_t)buf[4]<<24) | ((uint32_t)buf[5]<<16) | (buf[6]<<8) | buf[7];
    enc[2] = ((uint32_t)buf[8]<<24) | ((uint32_t)buf[9]<<16) | (buf[10]<<8) | buf[11];
    enc[3] = ((uint32_t)buf[12]<<24) | ((uint32_t)buf[13]<<16) | (buf[14]<<8) | buf[15];
    return 1;
}

/**
 * @简  述  设置 A B C D轮子的速度，单位m/s
 * @参  数  A B C D轮子的速度
 * @返回值  无
 */
void motor_speed_set(float A, float B, float C, float D)
{
	    /* Board speed register is a signed byte in 0.01 m/s units. */
	    if (A > 1.27f) A = 1.27f; else if (A < -1.27f) A = -1.27f;
	    if (B > 1.27f) B = 1.27f; else if (B < -1.27f) B = -1.27f;
	    if (C > 1.27f) C = 1.27f; else if (C < -1.27f) C = -1.27f;
	    if (D > 1.27f) D = 1.27f; else if (D < -1.27f) D = -1.27f;
	    // 浮点数转有符号速度 + 四舍五入
    int8_t sA = (int8_t)roundf(A * 100);
    int8_t sB = (int8_t)roundf(B * 100);
    int8_t sC = (int8_t)roundf(C * 100);
    int8_t sD = (int8_t)roundf(D * 100);

    Motor_SetSpeed(sA, sB, sC, sD);
}

uint8_t Motor_Init(void)
{
    /* Clear any retained speed before slower board configuration. */
    delay_ms(20U);
    if (Motor_SetSpeed(0U, 0U, 0U, 0U) == 0U)
    {
        return 0U;
    }
    // 初始化电机
    delay_ms(20U);
    if (Motor_SetType(0U) == 0U)
    {
        return 0U;
    }
    delay_ms(20U);
    if (Motor_SetEncoderPolarity(0U) == 0U)
    {
        return 0U;
    }
    delay_ms(20U);
    if (Motor_ClearEncoder() == 0U)
    {
        return 0U;
    }
    delay_ms(20U);
    return 1U;
}

