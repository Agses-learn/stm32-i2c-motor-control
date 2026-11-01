#include "telemetry.h"

#include <string.h>

#include "imu.h"
#include "base_control.h"
#include "y_usart.h"

#define TELEMETRY_PAYLOAD_SIZE   35U
#define TELEMETRY_CRC_OFFSET     42U
#define TELEMETRY_ENCODER_VALID  0x01U
#define TELEMETRY_IMU_VALID      0x02U
#define TELEMETRY_COMMAND_ACTIVE 0x04U
#define TELEMETRY_MOTOR_FAULT    0x08U

static uint16_t s_sequence;
static uint32_t s_dropped_frames;

static void Telemetry_WriteU16(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
}

static void Telemetry_WriteU32(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
    destination[2] = (uint8_t)(value >> 16);
    destination[3] = (uint8_t)(value >> 24);
}

static uint16_t Telemetry_Crc16(const uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t i;

    while (length-- != 0U)
    {
        crc ^= (uint16_t)((uint16_t)(*data++) << 8);
        for (i = 0U; i < 8U; i++)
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

uint8_t Telemetry_SendSample(uint32_t timestamp_ms,
                             const int32_t encoder_total[4],
                             uint8_t encoder_valid, uint8_t imu_ready)
{
    uint8_t frame[TELEMETRY_FRAME_SIZE];
    IMU_RawData imu = {0};
    uint8_t flags = 0U;
    uint8_t offset;
    uint8_t i;
    uint16_t crc;

    if (encoder_valid != 0U && encoder_total != 0)
    {
        flags |= TELEMETRY_ENCODER_VALID;
    }
    if (imu_ready != 0U)
    {
        if (IMU_ReadRaw(&imu) == 0U)
        {
            flags |= TELEMETRY_IMU_VALID;
        }
        else
        {
            /* A partial I2C read must not look like a complete sample. */
            memset(&imu, 0, sizeof(imu));
        }
    }
    if (BaseControl_IsCommandActive() != 0U)
    {
        flags |= TELEMETRY_COMMAND_ACTIVE;
    }
    if (BaseControl_HasMotorFault() != 0U)
    {
        flags |= TELEMETRY_MOTOR_FAULT;
    }

    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = 0x01U; /* protocol version */
    frame[3] = 0x01U; /* telemetry message */
    Telemetry_WriteU16(&frame[4], s_sequence++);
    frame[6] = TELEMETRY_PAYLOAD_SIZE;

    offset = 7U;
    Telemetry_WriteU32(&frame[offset], timestamp_ms);
    offset += 4U;
    frame[offset++] = flags;

    for (i = 0U; i < 4U; i++)
    {
        Telemetry_WriteU32(&frame[offset],
                           (uint32_t)((encoder_valid != 0U &&
                                       encoder_total != 0) ?
                                      encoder_total[i] : 0));
        offset += 4U;
    }

    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.accel_x); offset += 2U;
    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.accel_y); offset += 2U;
    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.accel_z); offset += 2U;
    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.gyro_x);  offset += 2U;
    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.gyro_y);  offset += 2U;
    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.gyro_z);  offset += 2U;
    Telemetry_WriteU16(&frame[offset], (uint16_t)imu.temperature_cdeg);

    crc = Telemetry_Crc16(&frame[2], TELEMETRY_CRC_OFFSET - 2U);
    Telemetry_WriteU16(&frame[TELEMETRY_CRC_OFFSET], crc);

    if (uart2_send_frame_async(frame, TELEMETRY_FRAME_SIZE) == 0U)
    {
        s_dropped_frames++;
        return 0U;
    }
    return 1U;
}

uint32_t Telemetry_GetDroppedFrameCount(void)
{
    return s_dropped_frames;
}
