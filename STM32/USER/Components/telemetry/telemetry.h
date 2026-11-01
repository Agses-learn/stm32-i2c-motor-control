#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "kinematics.h"
#include "odometry.h"

/*
 * Protocol v3 frame:
 *   7-byte header, 43-byte payload, 2-byte CRC.
 *
 * Payload values use little-endian fixed-point integers:
 *   position: mm, heading: mrad, velocity: mm/s or mrad/s.
 */
#define TELEMETRY_PROTOCOL_VERSION 3U
#define TELEMETRY_PAYLOAD_SIZE 43U
#define TELEMETRY_CRC_OFFSET 50U
#define TELEMETRY_FRAME_SIZE 52U

#define TELEMETRY_FLAG_IMU_VALID       0x02U
#define TELEMETRY_FLAG_COMMAND_ACTIVE  0x04U
#define TELEMETRY_FLAG_MOTOR_FAULT     0x08U
#define TELEMETRY_FLAG_ODOMETRY_VALID  0x10U

/* Uses the sample already consumed by BaseControl_Update, reads IMU, builds a
 * frame, and queues it on USART2. */
uint8_t Telemetry_SendSample(uint32_t timestamp_ms,
                             const KinematicsVelocities *velocity,
                             const Odometry *odometry,
                             uint8_t odometry_valid,
                             uint8_t imu_ready);
uint32_t Telemetry_GetDroppedFrameCount(void);

#endif
