#include "cmd_vel_receiver.h"

#include "y_usart.h"

#define CMD_VEL_RECEIVER_FRAME_SIZE     13U
#define CMD_VEL_RECEIVER_PAYLOAD_SIZE   4U
#define CMD_VEL_RECEIVER_RX_BYTES_PER_POLL 64U

static uint8_t s_frame[CMD_VEL_RECEIVER_FRAME_SIZE];
static uint8_t s_frame_length;
static CmdVelCommand s_command;
static uint8_t s_has_command;
static uint32_t s_last_rx_overflow_count;

static uint16_t CmdVelReceiver_ReadU16(const uint8_t *source)
{
    return (uint16_t)((uint16_t)source[0] | ((uint16_t)source[1] << 8));
}

static uint16_t CmdVelReceiver_Crc16(const uint8_t *data, uint8_t length)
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

static void CmdVelReceiver_Resync(void)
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

static void CmdVelReceiver_SaveCommand(uint32_t now_ms)
{
    int16_t linear_mm_s;
    int16_t angular_mrad_s;

    linear_mm_s = (int16_t)CmdVelReceiver_ReadU16(&s_frame[7]);
    angular_mrad_s = (int16_t)CmdVelReceiver_ReadU16(&s_frame[9]);
    if (linear_mm_s < -CMD_VEL_RECEIVER_MAX_LINEAR_MM_S ||
        linear_mm_s > CMD_VEL_RECEIVER_MAX_LINEAR_MM_S ||
        angular_mrad_s < -CMD_VEL_RECEIVER_MAX_ANGULAR_MRAD_S ||
        angular_mrad_s > CMD_VEL_RECEIVER_MAX_ANGULAR_MRAD_S)
    {
        s_has_command = 0U;
        return;
    }

    s_command.linear_x = (float)linear_mm_s / 1000.0f;
    s_command.angular_z = (float)angular_mrad_s / 1000.0f;
    s_command.received_ms = now_ms;
    s_command.generation++;
    s_has_command = 1U;
}

static void CmdVelReceiver_ParseByte(uint8_t value, uint32_t now_ms)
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
         s_frame[6] != CMD_VEL_RECEIVER_PAYLOAD_SIZE))
    {
        CmdVelReceiver_Resync();
        return;
    }
    if (s_frame_length == CMD_VEL_RECEIVER_FRAME_SIZE)
    {
        if (s_frame[0] == 0xA5U && s_frame[1] == 0x5AU &&
            s_frame[2] == 0x01U && s_frame[3] == 0x02U &&
            s_frame[6] == CMD_VEL_RECEIVER_PAYLOAD_SIZE &&
            CmdVelReceiver_Crc16(&s_frame[2], 9U) ==
            CmdVelReceiver_ReadU16(&s_frame[11]))
        {
            CmdVelReceiver_SaveCommand(now_ms);
            s_frame_length = 0U;
        }
        else
        {
            CmdVelReceiver_Resync();
        }
    }
}

void CmdVelReceiver_Init(void)
{
    s_frame_length = 0U;
    s_has_command = 0U;
    s_command.linear_x = 0.0f;
    s_command.angular_z = 0.0f;
    s_command.received_ms = 0U;
    s_command.generation = 0U;
    s_last_rx_overflow_count = uart2_get_rx_overflow_count();
}

void CmdVelReceiver_Poll(uint32_t now_ms)
{
    uint8_t value;
    uint8_t processed = 0U;
    uint32_t overflow_count = uart2_get_rx_overflow_count();

    if (overflow_count != s_last_rx_overflow_count)
    {
        s_last_rx_overflow_count = overflow_count;
        s_frame_length = 0U;
    }

    while (processed < CMD_VEL_RECEIVER_RX_BYTES_PER_POLL &&
           uart2_read_byte(&value) != 0U)
    {
        CmdVelReceiver_ParseByte(value, now_ms);
        processed++;
    }

}

uint8_t CmdVelReceiver_GetLatest(CmdVelCommand *command)
{
    if (command == 0 || s_has_command == 0U)
    {
        return 0U;
    }
    *command = s_command;
    return 1U;
}
