/*
单片机:STM32F103C8T6  倍频 72M
    根据车子类型选择合适的参数
*/
#include "main.h"
#include "imu.h"
#include "cmd_vel_receiver.h"
#include "telemetry.h"
#include "base_control.h"
#include "chassis_config.h"

#define tb_interrupt_open() {__enable_irq();}	//总中断打开
#define motor_mode   0  //0代表520电机   1代表TT马达    2代表310电机
#define encoder_mode  0  //设置编码方向极性:默认0，设置1取反

static volatile u32 systick_ms = 0; /* 记录时间 */
void SysTick_Init(void);
u32 millis(void);

int main(void)
{
    uint8_t imu_ready;
    uint32_t last_sample_ms;
    BaseControlConfig base_config = {0};
    CmdVelCommand command;

    rcc_init();
    SysTick_Init();
    tb_interrupt_open();
    uart1_init(115200);
    uart2_init(115200);

    soft_i2c_gpio_init();
    if (Motor_Init() == 0U)
    {
        printf("Motor init failed\r\n");
    }
    base_config.wheel_diameter =
        (float)CHASSIS_WHEEL_DIAMETER_MM / 1000.0f;
    base_config.wheel_track =
        (float)CHASSIS_WHEEL_TRACK_MM / 1000.0f;
    base_config.encoder_counts_per_revolution[0] = CHASSIS_ENCODER_CPR_A;
    base_config.encoder_counts_per_revolution[1] = CHASSIS_ENCODER_CPR_B;
    base_config.encoder_counts_per_revolution[2] = CHASSIS_ENCODER_CPR_C;
    base_config.encoder_counts_per_revolution[3] = CHASSIS_ENCODER_CPR_D;
    base_config.encoder_sign[0] = CHASSIS_ENCODER_SIGN_A;
    base_config.encoder_sign[1] = CHASSIS_ENCODER_SIGN_B;
    base_config.encoder_sign[2] = CHASSIS_ENCODER_SIGN_C;
    base_config.encoder_sign[3] = CHASSIS_ENCODER_SIGN_D;
    BaseControl_Init(&base_config);
    /* BaseControl_Init writes zero before the IMU reset delay. */
    CmdVelReceiver_Init();
    delay_ms(20);
    imu_ready = (uint8_t)(IMU_Init() == 0U);
    if (imu_ready == 0U)
    {
        printf("IMU init failed\r\n");
    }

    last_sample_ms = millis();

    while (1)
    {
        uint32_t now_ms = millis();
        CmdVelReceiver_Poll(now_ms);
        if (CmdVelReceiver_GetLatest(&command) != 0U)
        {
            BaseControl_SetCommand(command.linear_x, command.angular_z,
                                   command.received_ms, command.generation);
        }
        else
        {
            BaseControl_ClearCommand();
        }
        now_ms = millis();
        if ((uint32_t)(now_ms - last_sample_ms) >= 20U)
        {
            int32_t encoder_total[4] = {0, 0, 0, 0};
            KinematicsVelocities velocity = {0.0f, 0.0f, 0.0f};
            Odometry odometry = {0.0f, 0.0f, 0.0f};
            uint8_t odometry_valid;
            uint8_t encoder_valid;
            uint32_t sample_ms;

            encoder_valid = Motor_ReadEncoderTotal(encoder_total);
            sample_ms = millis();
            last_sample_ms = sample_ms;
            odometry_valid = BaseControl_Update(sample_ms, encoder_total,
                                                encoder_valid);
            BaseControl_GetVelocity(&velocity);
            BaseControl_GetOdometry(&odometry);
            Telemetry_SendSample(sample_ms, &velocity, &odometry,
                                 encoder_total, odometry_valid,
                                 encoder_valid, imu_ready);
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
