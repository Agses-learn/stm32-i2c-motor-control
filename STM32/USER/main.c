/*
单片机:STM32F103C8T6  倍频 72M
    根据车子类型选择合适的参数
*/
#include "main.h"
#include "imu.h"
#include "telemetry.h"

#define tb_interrupt_open() {__enable_irq();}	//总中断打开
#define motor_mode   0  //0代表520电机   1代表TT马达    2代表310电机
#define encoder_mode  0  //设置编码方向极性:默认0，设置1取反

static volatile u32 systick_ms = 0; /* 记录时间 */
void SysTick_Init(void);

int main(void)
{
    uint8_t imu_ready;
    uint32_t last_sample_ms;

    rcc_init();
    SysTick_Init();
    tb_interrupt_open();
    uart1_init(115200);
    uart2_init(115200);

    soft_i2c_gpio_init();
    Motor_Init();
    delay_ms(20);
    imu_ready = (uint8_t)(IMU_Init() == 0U);
    if (imu_ready == 0U)
    {
        printf("IMU init failed\r\n");
    }

    /* 上传阶段默认停车，速度命令接收将在后续接入。 */
    motor_speed_set(0.0f, 0.0f, 0.0f, 0.0f);
    last_sample_ms = millis();

    while (1)
    {
        uint32_t now_ms = millis();
        if ((uint32_t)(now_ms - last_sample_ms) >= 20U)
        {
            last_sample_ms = now_ms;
            Telemetry_SendSample(now_ms, imu_ready);
        }
        else
        {
            __WFI();
        }
    }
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
