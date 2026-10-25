/*
单片机:STM32F103C8T6  倍频 72M
    根据车子类型选择合适的参数
*/
#include "main.h"
#include "imu.h"
#include "mpu6050.h"

#define tb_interrupt_open() {__enable_irq();}	//总中断打开
#define motor_mode   0  //0代表520电机   1代表TT马达    2代表310电机
#define encoder_mode  0  //设置编码方向极性:默认0，设置1取反
#define IMU_RAW_TEST 1   //第一阶段只测试 MPU6050 原始数据，禁止电机自动运行

static volatile u32 systick_ms = 0; /* 记录时间 */
void SysTick_Init(void);

int main(void)
{
    IMU_RawData imu_data;
    uint8_t who_am_i = 0U;
    uint8_t ret;
    uint8_t pwr_mgmt_1 = 0U;
    uint8_t pwr_mgmt_2 = 0U;
    uint8_t gyro_config = 0U;
    uint8_t accel_config = 0U;

    rcc_init();
    SysTick_Init();
    tb_interrupt_open();
    uart1_init(115200);

#if IMU_RAW_TEST
    printf("IMU raw test start\r\n");
    ret = IMU_Init();
    if (ret != 0U) {
        printf("IMU init failed, code=%u\r\n", ret);
        while (1) {
            delay_ms(500U);
        }
    }

    ret = IMU_ReadWhoAmI(&who_am_i);
    printf("IMU WHO_AM_I=0x%02X, ret=%u\r\n", who_am_i, ret);
    (void)MPU_Read_Byte(MPU_PWR_MGMT_1_REG, &pwr_mgmt_1);
    (void)MPU_Read_Byte(MPU_PWR_MGMT_2_REG, &pwr_mgmt_2);
    (void)MPU_Read_Byte(MPU_GYRO_CONFIG_REG, &gyro_config);
    (void)MPU_Read_Byte(MPU_ACCEL_CONFIG_REG, &accel_config);
    printf("IMU REG 6B=0x%02X,6C=0x%02X,1B=0x%02X,1C=0x%02X\r\n",
           pwr_mgmt_1, pwr_mgmt_2, gyro_config, accel_config);
    while (1) {
        ret = IMU_ReadRaw(&imu_data);
        if (ret == 0U) {
            /* 7 个纯数字字段，便于串口助手或 SerialPlot 直接解析。 */
            printf("%d,%d,%d,%d,%d,%d,%d\r\n",
                   imu_data.accel_x,
                   imu_data.accel_y,
                   imu_data.accel_z,
                   imu_data.gyro_x,
                   imu_data.gyro_y,
                   imu_data.gyro_z,
                   imu_data.temperature_cdeg);
        } else {
            printf("IMU read failed, code=%u\r\n", ret);
        }
        delay_ms(20U);
    }
#else
    soft_i2c_gpio_init();
    Motor_Init();
    delay_ms(20);

    /* 驱动板内部闭环速度控制，参数范围为 -1.0 到 1.0。 */
    motor_speed_set(-0.5f, -0.5f, -0.5f, -0.5f);

    while (1)
    {
        delay_ms(20);
    }
#endif
}
void rcc_init(void) {
	ErrorStatus HSEStartUpStatus;
	RCC_DeInit();
	RCC_HSEConfig(RCC_HSE_ON); 
	HSEStartUpStatus = RCC_WaitForHSEStartUp();
	while(HSEStartUpStatus == ERROR);
	RCC_HCLKConfig(RCC_SYSCLK_Div1);//SYSCLK
	RCC_PCLK1Config(RCC_HCLK_Div2);//APB1  MAX = 36M
	RCC_PCLK2Config(RCC_HCLK_Div1);//APB2  MAX = 72M
	RCC_PLLConfig(RCC_PLLSource_HSE_Div1, RCC_PLLMul_9);
	RCC_PLLCmd(ENABLE); 
	while(RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET);
	RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
	while(RCC_GetSYSCLKSource() != 0x08);
}


void delay_ms(unsigned int t) {
	int t1;
	while(t--) {
		t1 = 7200;
		while(t1--);
	}
}
//发送命令函数封装
void send_command(const char *format, ...)
{
    char cmd_buf[64];
    va_list args;
    va_start(args, format);
    vsprintf(cmd_buf, format, args);
    va_end(args);
    
    uart2_send_str(cmd_buf);  
}
// 发送电机类型设置命令
void send_motor_type_config(uint8_t type)
{
    send_command("$MOTOR_4CH_SET:%hhu!", type);
    delay_ms(50);  // 等待设备响应
}

// 发送编码器极性设置命令
void send_encoder_polarity_config(uint8_t polarity)
{
    send_command("$MOTOR_4CH_SET_ENCPDER_POLARITY:%hhu!", polarity);
    delay_ms(50);
}
void SysTick_Init(void) // 1毫秒@72MHz
{
	SystemCoreClockUpdate();
	SysTick_Config(SystemCoreClock / 1000);
}

/* SysTick中断 */
void SysTick_Handler(void)
{
	systick_ms++;
}

/* 获取滴答时钟数值 */
u32 millis(void)
{
	return systick_ms;
}
