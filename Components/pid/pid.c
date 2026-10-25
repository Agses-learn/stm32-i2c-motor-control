#include "pid.h"

// ==================== PID参数初始化 ====================
void PID_Init(PidController *pid, float kp, float ki, float kd, float integral_min, float integral_max, float output_min, float output_max) {
    float temp = 0.0f;

    if(pid == NULL) {
        return;
    }

    //初始化pid参数
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    //设置积分限制
    if(integral_min > integral_max) {
        temp = integral_min;
        integral_min = integral_max;
        integral_max = temp;
    }
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;

    //设置输出限制
    if(output_min > output_max) {
        temp = output_min;
        output_min = output_max;
        output_max = temp;
    }
    pid->output_min = output_min;
    pid->output_max = output_max;

    //初始化中间参数
    pid->integral = 0.0f;
    pid->previous_feedback = 0.0f;
    pid->error = 0.0f;
    pid->derivative = 0.0f;
    pid->output = 0.0f;

    //设置首次运行标志
    pid->initialized = 0;
}

// ==================== PID参数重置 ====================
void PID_Reset(PidController *pid) {
    if(pid == NULL) {
        return;
    }

    //清空中间参数
    pid->integral = 0.0f;
    pid->previous_feedback = 0.0f;
    pid->error = 0.0f;
    pid->derivative = 0.0f;
    pid->output = 0.0f;

    //清空首次运行标志
    pid->initialized = 0;
}

// ==================== PID最大值/最小值判断 ====================
static float PID_Clamp(float value, float min_value, float max_value) {
    if(value < min_value)
        value = min_value;
    else if(value > max_value)
        value = max_value;
    return value;
}

// ==================== PID参数设置 ====================
void PID_SetGains(PidController *pid, float kp, float ki, float kd) {
    if(pid == NULL) {
        return;
    }
    
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

// ==================== PID参数限制 ====================
void PID_SetLimits(PidController *pid, float integral_min, float integral_max, float output_min, float output_max) {
    float temp = 0.0f;

    if(pid == NULL) {
        return;
    }

    if(integral_min > integral_max) {
        temp = integral_min;
        integral_min = integral_max;
        integral_max = temp;
    }
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;

    if(output_min > output_max) {
        temp = output_min;
        output_min = output_max;
        output_max = temp;
    }
    pid->output_min = output_min;
    pid->output_max = output_max;

    //积分限幅
    pid->integral = PID_Clamp(pid->integral, pid->integral_min, pid->integral_max);

    //输出限幅
    pid->output = PID_Clamp(pid->output, pid->output_min, pid->output_max);
}
// ==================== PID更新 ====================
float PID_Update(PidController *pid, float target, float feedback, float dt_s) {
    if(pid == NULL) {
        return 0.0f;
    }
    if(dt_s <= 0.0f) {
        PID_Reset(pid);
        return 0.0f;
    }
    if(pid->initialized == 0) {
        pid->previous_feedback = feedback;
        pid->derivative = 0.0f;
        pid->initialized = 1;
    }

    //计算误差项
    pid->error = target - feedback;

    //更新积分项
    pid->integral += pid->error * dt_s;
    //积分限幅
    pid->integral = PID_Clamp(pid->integral, pid->integral_min, pid->integral_max);

    //计算微分项
    pid->derivative = -(feedback - pid->previous_feedback) / dt_s;

    //计算输出
    pid->output = (pid->kp * pid->error) + (pid->ki * pid->integral) + (pid->kd * pid->derivative);
    //输出限幅
    pid->output = PID_Clamp(pid->output, pid->output_min, pid->output_max);

    pid->previous_feedback = feedback;

    return pid->output;
}
