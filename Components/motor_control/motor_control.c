#include <math.h>
#include "motor_control.h"

static PidController s_pid[MOTOR_CHANNEL_COUNT];
static MotorPidConfig s_pid_config[MOTOR_CHANNEL_COUNT];
static float s_target[MOTOR_CHANNEL_COUNT];
static int16_t s_encoder[MOTOR_CHANNEL_COUNT];
static float s_output[MOTOR_CHANNEL_COUNT];
static int8_t s_pwm_command[MOTOR_CHANNEL_COUNT];
static uint8_t s_enabled;
static uint8_t s_initialized;

// ==================== 初始化四个PID ====================
void MotorControl_Init(const MotorPidConfig config[MOTOR_CHANNEL_COUNT])
{
    int i;
    if (config == NULL)
    {
        Motor_SetPWM(0, 0, 0, 0);
        s_initialized = 0;
        s_enabled = 0;
        return;
    }

    for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
    {
        // 保存四路 PID 参数
        s_pid_config[i] = config[i];
        // 初始化四个 PidController
        PID_Init(&s_pid[i], s_pid_config[i].kp, s_pid_config[i].ki, s_pid_config[i].kd, s_pid_config[i].integral_min,
                 s_pid_config[i].integral_max, s_pid_config[i].output_min, s_pid_config[i].output_max);
        s_target[i] = 0;
        s_encoder[i] = 0;
        s_output[i] = 0;
        // 清零 PWM 输出
        s_pwm_command[i] = 0;
    }

    s_enabled = 0;
    s_initialized = 1;
    // 发送一次零 PWM，确保电机不会突然动作
    Motor_SetPWM(0, 0, 0, 0);
    // delay_ms(20);
}

// ==================== 重置 ====================
void MotorControl_Reset(void)
{
    int i;
    s_enabled = 0;
    for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
    {
        // 调用四次 PID_Reset()
        PID_Reset(&s_pid[i]);
        // 清零目标数组
        s_target[i] = 0;
        // 清零反馈数组
        s_encoder[i] = 0;
        // 清零输出数组
        s_output[i] = 0;
        // 清零 PWM 命令
        s_pwm_command[i] = 0;
    }
    // 将四路 PWM 设置为 0
    Motor_SetPWM(0, 0, 0, 0);
}
// ==================== 使能控制 ====================
void MotorControl_Enable(uint8_t enable)
{
    int i;
    if (!s_initialized)
    {
        return;
    }

    s_enabled = enable;

    printf("enable = %d", enable);
    if (s_enabled == 0)
    {
        for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
        {
            // 清零目标数组
            s_target[i] = 0;
            // 清零反馈数组
            s_encoder[i] = 0;
            // 清零输出数组
            s_output[i] = 0;
            // 清零 PWM 命令
            s_pwm_command[i] = 0;
            // 调用四次 PID_Reset()
            PID_Reset(&s_pid[i]);
        }
        Motor_SetPWM(0, 0, 0, 0);
    }
    else
    {
        for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
        {
            s_encoder[i] = 0;
            s_output[i] = 0.0f;
            s_pwm_command[i] = 0;

            PID_Reset(&s_pid[i]);
        }
    }
}
// ==================== 设置单个电机目标值 ====================
void MotorControl_SetTarget(MotorChannel channel, float target)
{

    // 检查通道编号
    if ((int)channel < 0 || (int)channel > (MOTOR_CHANNEL_COUNT - 1))
        return;

    // 设置指定通道目标值
    s_target[channel] = target;
}

// ==================== 设置多个电机目标值 ====================
void MotorControl_SetTargets(float target_a, float target_b, float target_c, float target_d)
{

    s_target[0] = target_a;
    s_target[1] = target_b;
    s_target[2] = target_c;
    s_target[3] = target_d;
}

// ==================== 设置pid参数 ====================
void MotorControl_SetGains(MotorChannel channel, float kp, float ki, float kd)
{
    // 检查通道编号
    if ((int)channel < 0 || (int)channel > (MOTOR_CHANNEL_COUNT - 1))
        return;

    PID_SetGains(&s_pid[channel], kp, ki, kd);
}

// ==================== 设置参数阈值 ====================
void MotorControl_SetLimits(MotorChannel channel, float integral_min, float integral_max, float output_min, float output_max)
{
    // 检查通道编号
    if ((int)channel < 0 || (int)channel > (MOTOR_CHANNEL_COUNT - 1))
        return;

    PID_SetLimits(&s_pid[channel], integral_min, integral_max, output_min, output_max);
}

// ==================== 最大值/最小值判断 ====================
static float MotorControl_ClampPWM(float pwm)
{
    if (pwm < MOTOR_PWM_MIN)
        pwm = MOTOR_PWM_MIN;
    else if (pwm > MOTOR_PWM_MAX)
        pwm = MOTOR_PWM_MAX;

    return pwm;
}

// ==================== 浮点型转成整型 ====================
static int8_t MotorControl_FloatToPWM(float pwm)
{
    pwm = MotorControl_ClampPWM(pwm);

    return (int8_t)roundf(pwm);
}

// ==================== 发送PWM ====================
static void MotorControl_SendPWM(void)
{
    Motor_SetPWM((uint8_t)s_pwm_command[MOTOR_CHANNEL_A],
                 (uint8_t)s_pwm_command[MOTOR_CHANNEL_B],
                 (uint8_t)s_pwm_command[MOTOR_CHANNEL_C],
                 (uint8_t)s_pwm_command[MOTOR_CHANNEL_D]);
    delay_ms(2);
}

// ==================== 停止PWM发送 ====================
static void MotorControl_StopPWM(void)
{
    Motor_SetPWM(0, 0, 0, 0);
}

// ==================== 运动状态更新 ====================
void MotorControl_Update(float dt_s)
{
    int i;
    uint8_t ret = 0;
    // 检查是否已经初始化
    if (s_initialized == 0)
        return;

    // 检查是否使能
    if (s_enabled == 0)
    {
        MotorControl_StopPWM();
        return;
    }

    /* 控制周期无效 */
    if (dt_s <= 0.0f)
    {
        MotorControl_StopPWM();

        for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
        {
            PID_Reset(&s_pid[i]);
            s_output[i] = 0.0f;
            s_pwm_command[i] = 0;
        }
        return;
    }

    // 读取 20ms 编码器增量(16位)
    ret = Motor_ReadEncoder20ms(s_encoder);
    printf("encoder=%d,ret = %d\r\n", s_encoder[0], ret);
    // 如果读取失败，四路 PWM 清零
    if (!ret)
    {
        MotorControl_StopPWM();

        for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
        {
            PID_Reset(&s_pid[i]);
            s_output[i] = 0.0f;
            s_pwm_command[i] = 0;
        }
        return;
    }
    // 将四路编码器值分别送入对应 PID，得到四路 PID 输出
    for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
    {
        s_output[i] = PID_Update(&s_pid[i], s_target[i], (float)s_encoder[i], dt_s);
        s_pwm_command[i] = MotorControl_FloatToPWM(s_output[i]);
    }

    printf("s_output[0]=%f,s_output[1]=%f,s_output[2]=%f,s_output[3]=%f\n \
        s_encoder[0]=%d,s_encoder[1]=%d,s_encoder[2]=%d,s_encoder[3]=%d,s_target[0]=%f\n",
           s_output[0], s_output[1], s_output[2], s_output[3], s_encoder[0], s_encoder[1], s_encoder[2], s_encoder[3], s_target[0]);
    MotorControl_SendPWM();
}

// ==================== 运动停止 ====================
void MotorControl_Stop(void)
{
    int i;
    s_enabled = 0;
    for (i = 0; i < MOTOR_CHANNEL_COUNT; i++)
    {
        // 清零目标数组
        s_target[i] = 0;
        // 清零反馈数组
        s_encoder[i] = 0;
        // 清零输出数组
        s_output[i] = 0;
        // 清零 PWM 命令
        s_pwm_command[i] = 0;
        // 调用四次 PID_Reset()
        PID_Reset(&s_pid[i]);
    }
    MotorControl_StopPWM();
}
