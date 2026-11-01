#include "base_control.h"
#include "chassis_config.h"
#include "motor_4ch.h"

#define BASE_CONTROL_MAX_SAMPLE_GAP_MS 1000U
#define BASE_CONTROL_MAX_PLAUSIBLE_WHEEL_M_S 2.54f
#define BASE_CONTROL_COMMAND_TIMEOUT_MS 300U
#define BASE_CONTROL_STOP_RETRY_MS 50U

#define BASE_CONTROL_COMMAND_INVALID 0U
#define BASE_CONTROL_COMMAND_APPLIED 1U
#define BASE_CONTROL_COMMAND_MOTOR_FAILURE 2U

static KinematicsConfig s_kinematics_config;
static Odometry s_odometry;
static BaseControlConfig s_config;
static KinematicsVelocities s_velocity;
static int32_t s_previous_encoder[4];
static float s_rpm_actual[4];
static uint32_t s_previous_timestamp_ms;
static uint8_t s_initialized;
static uint8_t s_odometry_configured;
static uint8_t s_has_encoder_baseline;
static uint8_t s_sample_valid;
static float s_command_linear_x;
static float s_command_angular_z;
static uint32_t s_command_received_ms;
static uint32_t s_command_generation;
static uint32_t s_applied_generation;
static uint32_t s_last_stop_attempt_ms;
static uint8_t s_has_command;
static uint8_t s_has_applied_generation;
static uint8_t s_command_active;
static uint8_t s_stop_pending;
static uint8_t s_motor_fault;

static void BaseControl_ClearVelocity(void)
{
    s_velocity.linear_x = 0.0f;
    s_velocity.linear_y = 0.0f;
    s_velocity.angular_z = 0.0f;
}

static void BaseControl_SaveEncoderBaseline(uint32_t timestamp_ms,
                                             const int32_t encoder_total[4])
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        s_previous_encoder[i] = encoder_total[i];
    }
    s_previous_timestamp_ms = timestamp_ms;
    s_has_encoder_baseline = 1U;
}

static int32_t BaseControl_EncoderDelta(int32_t current, int32_t previous)
{
    uint32_t difference = (uint32_t)current - (uint32_t)previous;

    if (difference <= 0x7FFFFFFFU)
    {
        return (int32_t)difference;
    }
    return -(int32_t)(~difference) - 1;
}

static int8_t BaseControl_ToBoardSpeed(float wheel_m_s, int8_t motor_sign)
{
    float board_units = wheel_m_s * 100.0f * (float)motor_sign;

    if (board_units >= 0.0f)
    {
        return (int8_t)(board_units + 0.5f);
    }
    return (int8_t)(board_units - 0.5f);
}

static uint8_t BaseControl_ApplyCommand(float linear_x, float angular_z)
{
    KinematicsWheelSpeeds wheel_speeds;
    int8_t board_speed[4];

    if (Kinematics_CalculateWheelSpeeds(
            &wheel_speeds, linear_x, angular_z,
            s_config.wheel_track,
            (float)CHASSIS_MAX_WHEEL_MM_S / 1000.0f) == 0U)
    {
        return BASE_CONTROL_COMMAND_INVALID;
    }

    board_speed[0] = BaseControl_ToBoardSpeed(wheel_speeds.motor1,
                                              CHASSIS_MOTOR_SIGN_A);
    board_speed[1] = BaseControl_ToBoardSpeed(wheel_speeds.motor2,
                                              CHASSIS_MOTOR_SIGN_B);
    board_speed[2] = BaseControl_ToBoardSpeed(wheel_speeds.motor3,
                                              CHASSIS_MOTOR_SIGN_C);
    board_speed[3] = BaseControl_ToBoardSpeed(wheel_speeds.motor4,
                                              CHASSIS_MOTOR_SIGN_D);
    if (Motor_SetSpeed((uint8_t)board_speed[0],
                       (uint8_t)board_speed[1],
                       (uint8_t)board_speed[2],
                       (uint8_t)board_speed[3]) == 0U)
    {
        return BASE_CONTROL_COMMAND_MOTOR_FAILURE;
    }
    return BASE_CONTROL_COMMAND_APPLIED;
}

static void BaseControl_UpdateDrive(uint32_t timestamp_ms)
{
    uint8_t result;
    uint8_t command_pending;
    uint8_t command_fresh;

    command_fresh = (uint8_t)(s_has_command != 0U &&
        (uint32_t)(timestamp_ms - s_command_received_ms) <
        BASE_CONTROL_COMMAND_TIMEOUT_MS);

    if (command_fresh != 0U)
    {
        if (s_has_applied_generation == 0U ||
            s_command_generation != s_applied_generation)
        {
            result = BaseControl_ApplyCommand(s_command_linear_x,
                                               s_command_angular_z);
            if (result == BASE_CONTROL_COMMAND_APPLIED)
            {
                /* Only acknowledge a generation after the I2C write succeeds. */
                s_applied_generation = s_command_generation;
                s_has_applied_generation = 1U;
                s_command_active = 1U;
                s_stop_pending = 0U;
                s_motor_fault = 0U;
            }
            else
            {
                /* Invalid geometry is a consumed command; a motor I2C failure
                 * remains pending so the same command is retried next cycle. */
                if (result == BASE_CONTROL_COMMAND_INVALID)
                {
                    s_applied_generation = s_command_generation;
                    s_has_applied_generation = 1U;
                }
                s_command_active = 0U;
                s_stop_pending = 1U;
                s_last_stop_attempt_ms = timestamp_ms -
                                         BASE_CONTROL_STOP_RETRY_MS;
                if (result == BASE_CONTROL_COMMAND_MOTOR_FAILURE)
                {
                    s_motor_fault = 1U;
                }
            }
        }
    }
    else if (s_command_active != 0U)
    {
        s_command_active = 0U;
        s_stop_pending = 1U;
        s_last_stop_attempt_ms = timestamp_ms - BASE_CONTROL_STOP_RETRY_MS;
    }

    if (s_stop_pending != 0U &&
        (uint32_t)(timestamp_ms - s_last_stop_attempt_ms) >=
            BASE_CONTROL_STOP_RETRY_MS)
    {
        s_last_stop_attempt_ms = timestamp_ms;
        if (Motor_SetSpeed(0U, 0U, 0U, 0U) == 1U)
        {
            s_stop_pending = 0U;
            command_pending = (uint8_t)(command_fresh != 0U &&
                (s_has_applied_generation == 0U ||
                 s_command_generation != s_applied_generation));
            if (command_pending == 0U)
            {
                s_motor_fault = 0U;
            }
        }
        else
        {
            s_motor_fault = 1U;
        }
    }
}

void BaseControl_Init(const BaseControlConfig *config)
{
    uint8_t i;

    s_initialized = 0U;
    s_odometry_configured = 0U;
    s_has_encoder_baseline = 0U;
    s_sample_valid = 0U;
    s_has_command = 0U;
    s_has_applied_generation = 0U;
    s_command_active = 0U;
    s_stop_pending = 1U;
    s_motor_fault = 0U;
    s_last_stop_attempt_ms = 0U;
    BaseControl_ClearVelocity();
    Odometry_Init(&s_odometry, 0.0f, 0.0f, 0.0f);

    if (config == 0)
    {
        return;
    }

    s_config = *config;
    Kinematics_init(&s_kinematics_config,
                    s_config.motor_max_rpm,
                    s_config.max_rpm_ratio,
                    s_config.motor_operating_voltage,
                    s_config.motor_power_max_voltage,
                    s_config.wheel_diameter,
                    s_config.wheel_track);

    for (i = 0; i < 4; i++) {
        s_previous_encoder[i] = 0;
        s_rpm_actual[i] = 0.0f;
    }

    Odometry_Init(&s_odometry,
                  s_config.initial_x,
                  s_config.initial_y,
                  s_config.initial_yaw);

    if (s_config.wheel_diameter > 0.0f &&
        s_config.wheel_track > 0.0f)
    {
        s_odometry_configured = 1U;
        for (i = 0U; i < 4U; i++)
        {
            if (s_config.encoder_counts_per_revolution[i] <= 0.0f ||
                (s_config.encoder_sign[i] != 1 &&
                 s_config.encoder_sign[i] != -1))
            {
                s_odometry_configured = 0U;
                break;
            }
        }
    }

    s_initialized = 1U;
    if (Motor_SetSpeed(0U, 0U, 0U, 0U) == 1U)
    {
        s_stop_pending = 0U;
    }
    else
    {
        s_motor_fault = 1U;
    }
}

void BaseControl_SetCommand(float linear_x, float angular_z,
                            uint32_t received_ms, uint32_t generation)
{
    s_command_linear_x = linear_x;
    s_command_angular_z = angular_z;
    s_command_received_ms = received_ms;
    s_command_generation = generation;
    s_has_command = 1U;
}

void BaseControl_ClearCommand(void)
{
    s_has_command = 0U;
}

uint8_t BaseControl_Update(uint32_t timestamp_ms,
                           const int32_t encoder_total[4],
                           uint8_t encoder_valid)
{
    uint8_t i;
    uint32_t elapsed_ms;
    float dt_s;
    float max_delta_counts;
    int32_t delta[4];

    if (s_initialized != 0U)
    {
        BaseControl_UpdateDrive(timestamp_ms);
    }
    s_sample_valid = 0U;
    BaseControl_ClearVelocity();
    if (s_initialized == 0U || s_odometry_configured == 0U ||
        encoder_valid == 0U || encoder_total == 0)
    {
        return 0U;
    }

    if (s_has_encoder_baseline == 0U)
    {
        BaseControl_SaveEncoderBaseline(timestamp_ms, encoder_total);
        return 0U;
    }

    elapsed_ms = (uint32_t)(timestamp_ms - s_previous_timestamp_ms);
    if (elapsed_ms == 0U)
    {
        return 0U;
    }
    if (elapsed_ms > BASE_CONTROL_MAX_SAMPLE_GAP_MS)
    {
        BaseControl_SaveEncoderBaseline(timestamp_ms, encoder_total);
        return 0U;
    }
    dt_s = (float)elapsed_ms / 1000.0f;

    for (i = 0U; i < 4U; i++)
    {
        delta[i] = BaseControl_EncoderDelta(encoder_total[i],
                                              s_previous_encoder[i]);
        /* A board reset can jump its cumulative counter back to zero. */
        max_delta_counts =
            s_config.encoder_counts_per_revolution[i] *
            BASE_CONTROL_MAX_PLAUSIBLE_WHEEL_M_S * dt_s /
            s_kinematics_config.wheel_circumference_ + 4.0f;
        if ((float)delta[i] > max_delta_counts ||
            (float)delta[i] < -max_delta_counts)
        {
            BaseControl_SaveEncoderBaseline(timestamp_ms, encoder_total);
            return 0U;
        }

        s_rpm_actual[i] =
            (float)delta[i] * (float)s_config.encoder_sign[i] * 60.0f /
            (s_config.encoder_counts_per_revolution[i] * dt_s);
    }

    Kinematics_GetVelocities(&s_velocity, &s_kinematics_config,
                             s_rpm_actual[0], s_rpm_actual[1],
                             s_rpm_actual[2], s_rpm_actual[3]);
    Odometry_Update(&s_odometry, dt_s,
                    s_velocity.linear_x, s_velocity.linear_y,
                    s_velocity.angular_z);
    BaseControl_SaveEncoderBaseline(timestamp_ms, encoder_total);
    s_sample_valid = 1U;
    return 1U;
}

uint8_t BaseControl_IsCommandActive(void)
{
    return s_command_active;
}

uint8_t BaseControl_HasMotorFault(void)
{
    return s_motor_fault;
}

uint8_t BaseControl_GetVelocity(KinematicsVelocities *velocity)
{
    if (velocity == 0)
    {
        return 0U;
    }
    *velocity = s_velocity;
    return s_sample_valid;
}

uint8_t BaseControl_GetOdometry(Odometry *odometry)
{
    if (odometry == 0)
        return 0U;

    *odometry = s_odometry;
    return s_sample_valid;
}
