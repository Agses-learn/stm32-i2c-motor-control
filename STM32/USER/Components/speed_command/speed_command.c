#include "speed_command.h"

#include "motor_4ch.h"
#include "y_usart.h"

#define SPEED_COMMAND_FRAME_SIZE     17U
#define SPEED_COMMAND_PAYLOAD_SIZE   8U
#define SPEED_COMMAND_STOP_RETRY_MS  50U
#define SPEED_COMMAND_RX_BYTES_PER_POLL 64U

static uint8_t s_frame[SPEED_COMMAND_FRAME_SIZE];
static uint8_t s_frame_length;
static uint8_t s_command_active;
static uint8_t s_stop_pending;
static uint8_t s_motor_fault;
static uint32_t s_last_command_ms;
static uint32_t s_last_stop_attempt_ms;
static uint32_t s_last_rx_overflow_count;

static uint16_t SpeedCommand_ReadU16(const uint8_t *source)
{
    return (uint16_t)((uint16_t)source[0] | ((uint16_t)source[1] << 8));
}

static uint16_t SpeedCommand_Crc16(const uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t bit;

    while (length-- != 0U)
    {
        crc ^= (uint16_t)((uint16_t)(*data++) << 8);
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static int8_t SpeedCommand_ToBoardSpeed(int16_t mm_s)
{
    if (mm_s >= 0)
    {
        return (int8_t)((mm_s + 5) / 10);
    }
    return (int8_t)(-(((-mm_s) + 5) / 10));
}

static void SpeedCommand_Resync(void)
{
    uint8_t start;
    uint8_t index;

    for (start = 1U; (uint8_t)(start + 1U) < s_frame_length; start++)
    {
        if (s_frame[start] == 0xA5U && s_frame[start + 1U] == 0x5AU)
        {
            for (index = start; index < s_frame_length; index++)
            {
                s_frame[index - start] = s_frame[index];
            }
            s_frame_length = (uint8_t)(s_frame_length - start);
            return;
        }
    }

    if (s_frame[s_frame_length - 1U] == 0xA5U)
    {
        s_frame[0] = 0xA5U;
        s_frame_length = 1U;
    }
    else
    {
        s_frame_length = 0U;
    }
}

static void SpeedCommand_Apply(uint32_t now_ms)
{
    int16_t wheel_mm_s[4];
    int8_t wheel_board_speed[4];
    uint8_t index;

    for (index = 0U; index < 4U; index++)
    {
        wheel_mm_s[index] = (int16_t)SpeedCommand_ReadU16(&s_frame[7U + 2U * index]);
        if (wheel_mm_s[index] < -SPEED_COMMAND_MAX_MM_S ||
            wheel_mm_s[index] > SPEED_COMMAND_MAX_MM_S)
        {
            return;
        }
        wheel_board_speed[index] = SpeedCommand_ToBoardSpeed(wheel_mm_s[index]);
    }

    if (Motor_SetSpeed((uint8_t)wheel_board_speed[0],
                       (uint8_t)wheel_board_speed[1],
                       (uint8_t)wheel_board_speed[2],
                       (uint8_t)wheel_board_speed[3]) == 1U)
    {
        s_last_command_ms = now_ms;
        s_command_active = 1U;
        s_stop_pending = 0U;
        s_motor_fault = 0U;
    }
    else
    {
        s_command_active = 0U;
        s_stop_pending = 1U;
        s_motor_fault = 1U;
        s_last_stop_attempt_ms = now_ms - SPEED_COMMAND_STOP_RETRY_MS;
    }
}

static void SpeedCommand_ParseByte(uint8_t value, uint32_t now_ms)
{
    if (s_frame_length == 0U)
    {
        if (value == 0xA5U)
        {
            s_frame[0] = value;
            s_frame_length = 1U;
        }
        return;
    }
    if (s_frame_length == 1U)
    {
        if (value == 0x5AU)
        {
            s_frame[1] = value;
            s_frame_length = 2U;
        }
        else if (value != 0xA5U)
        {
            s_frame_length = 0U;
        }
        return;
    }

    s_frame[s_frame_length++] = value;
    if (s_frame_length == 7U &&
        (s_frame[2] != 0x01U || s_frame[3] != 0x02U ||
         s_frame[6] != SPEED_COMMAND_PAYLOAD_SIZE))
    {
        SpeedCommand_Resync();
        return;
    }
    if (s_frame_length == SPEED_COMMAND_FRAME_SIZE)
    {
        if (s_frame[0] == 0xA5U && s_frame[1] == 0x5AU &&
            s_frame[2] == 0x01U && s_frame[3] == 0x02U &&
            s_frame[6] == SPEED_COMMAND_PAYLOAD_SIZE &&
            SpeedCommand_Crc16(&s_frame[2], 13U) ==
            SpeedCommand_ReadU16(&s_frame[15]))
        {
            SpeedCommand_Apply(now_ms);
            s_frame_length = 0U;
        }
        else
        {
            SpeedCommand_Resync();
        }
    }
}

void SpeedCommand_Init(uint32_t now_ms)
{
    s_frame_length = 0U;
    s_command_active = 0U;
    s_stop_pending = 1U;
    s_motor_fault = 0U;
    s_last_command_ms = now_ms;
    s_last_stop_attempt_ms = now_ms;
    s_last_rx_overflow_count = uart2_get_rx_overflow_count();

    if (Motor_SetSpeed(0U, 0U, 0U, 0U) == 1U)
    {
        s_stop_pending = 0U;
    }
    else
    {
        s_motor_fault = 1U;
    }
}

void SpeedCommand_Poll(uint32_t now_ms)
{
    uint8_t value;
    uint8_t processed = 0U;
    uint32_t overflow_count = uart2_get_rx_overflow_count();

    if (overflow_count != s_last_rx_overflow_count)
    {
        s_last_rx_overflow_count = overflow_count;
        s_frame_length = 0U;
    }

    while (processed < SPEED_COMMAND_RX_BYTES_PER_POLL &&
           uart2_read_byte(&value) != 0U)
    {
        SpeedCommand_ParseByte(value, now_ms);
        processed++;
    }

    if (s_command_active != 0U &&
        (uint32_t)(now_ms - s_last_command_ms) >= SPEED_COMMAND_TIMEOUT_MS)
    {
        s_command_active = 0U;
        s_stop_pending = 1U;
        s_last_stop_attempt_ms = now_ms - SPEED_COMMAND_STOP_RETRY_MS;
    }

    if (s_stop_pending != 0U &&
        (uint32_t)(now_ms - s_last_stop_attempt_ms) >= SPEED_COMMAND_STOP_RETRY_MS)
    {
        s_last_stop_attempt_ms = now_ms;
        if (Motor_SetSpeed(0U, 0U, 0U, 0U) == 1U)
        {
            s_stop_pending = 0U;
            s_motor_fault = 0U;
        }
        else
        {
            s_motor_fault = 1U;
        }
    }
}

uint8_t SpeedCommand_IsActive(void)
{
    return s_command_active;
}

uint8_t SpeedCommand_HasMotorFault(void)
{
    return s_motor_fault;
}
