#include "telemetry.h"

#include <limits.h>
#include <string.h>

#include "imu.h"
#include "base_control.h"
#include "y_usart.h"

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

static void Telemetry_WriteI32(uint8_t *destination, int32_t value)
{
    Telemetry_WriteU32(destination, (uint32_t)value);
}

static int32_t Telemetry_ScaleToI32(float value, float scale)
{
    float scaled = value * scale;

    if (!(scaled == scaled))
    {
        return 0;
    }
    if (scaled >= 2147483647.0f)
    {
        return INT32_MAX;
    }
    if (scaled <= -2147483648.0f)
    {
        return INT32_MIN;
    }
    if (scaled >= 0.0f)
    {
        return (int32_t)(scaled + 0.5f);
    }
    return (int32_t)(scaled - 0.5f);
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
                             const KinematicsVelocities *velocity,
                             const Odometry *odometry,
                             const int32_t encoder_total[4],
                             uint8_t odometry_valid,
                             uint8_t encoder_valid,
                             uint8_t imu_ready)
{
    uint8_t frame[TELEMETRY_FRAME_SIZE];
    IMU_RawData imu = {0};
    uint8_t flags = 0U;
    uint8_t offset;
    uint8_t i;
    uint16_t crc;

    if (encoder_valid != 0U && encoder_total != 0)
    {
        flags |= TELEMETRY_FLAG_ENCODER_VALID;
    }
    if (odometry_valid != 0U && velocity != 0 && odometry != 0)
    {
        flags |= TELEMETRY_FLAG_ODOMETRY_VALID;
    }
    if (imu_ready != 0U)
    {
        if (IMU_ReadRaw(&imu) == 0U)
        {
            flags |= TELEMETRY_FLAG_IMU_VALID;
        }
        else
        {
            /* A partial I2C read must not look like a complete sample. */
            memset(&imu, 0, sizeof(imu));
        }
    }
    if (BaseControl_IsCommandActive() != 0U)
    {
        flags |= TELEMETRY_FLAG_COMMAND_ACTIVE;
    }
    if (BaseControl_HasMotorFault() != 0U)
    {
        flags |= TELEMETRY_FLAG_MOTOR_FAULT;
    }

    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = TELEMETRY_PROTOCOL_VERSION;
    frame[3] = 0x01U; /* telemetry message */
    Telemetry_WriteU16(&frame[4], s_sequence++);
    frame[6] = TELEMETRY_PAYLOAD_SIZE;

    offset = 7U;
    Telemetry_WriteU32(&frame[offset], timestamp_ms);
    offset += 4U;
    frame[offset++] = flags;

    if ((flags & TELEMETRY_FLAG_ODOMETRY_VALID) != 0U)
    {
        Telemetry_WriteI32(&frame[offset],
                           Telemetry_ScaleToI32(odometry->x_pos, 1000.0f));
        offset += 4U;
        Telemetry_WriteI32(&frame[offset],
                           Telemetry_ScaleToI32(odometry->y_pos, 1000.0f));
        offset += 4U;
        Telemetry_WriteI32(&frame[offset],
                           Telemetry_ScaleToI32(odometry->yaw_rad, 1000.0f));
        offset += 4U;
        Telemetry_WriteI32(&frame[offset],
                           Telemetry_ScaleToI32(velocity->linear_x, 1000.0f));
        offset += 4U;
        Telemetry_WriteI32(&frame[offset],
                           Telemetry_ScaleToI32(velocity->linear_y, 1000.0f));
        offset += 4U;
        Telemetry_WriteI32(&frame[offset],
                           Telemetry_ScaleToI32(velocity->angular_z, 1000.0f));
        offset += 4U;
    }
    else
    {
        for (i = 0U; i < 6U; i++)
        {
            Telemetry_WriteI32(&frame[offset], 0);
            offset += 4U;
        }
    }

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
    offset += 2U;

    /* Keep the layout size explicit so protocol changes fail loudly here. */
    if (offset != TELEMETRY_CRC_OFFSET)
    {
        return 0U;
    }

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
