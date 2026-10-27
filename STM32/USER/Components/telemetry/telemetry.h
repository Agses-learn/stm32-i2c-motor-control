#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

/* Fixed protocol v1 frame: 7-byte header, 35-byte payload, 2-byte CRC. */
#define TELEMETRY_FRAME_SIZE 44U

/* Reads the sensors once, builds a frame, and queues it on USART2. */
uint8_t Telemetry_SendSample(uint32_t timestamp_ms, uint8_t imu_ready);
uint32_t Telemetry_GetDroppedFrameCount(void);

#endif
