#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

/* Fixed protocol v1 frame: 7-byte header, 35-byte payload, 2-byte CRC. */
#define TELEMETRY_FRAME_SIZE 44U

/* Uses the encoder sample already consumed by BaseControl_Update, reads IMU,
 * builds a frame, and queues it on USART2. */
uint8_t Telemetry_SendSample(uint32_t timestamp_ms,
                             const int32_t encoder_total[4],
                             uint8_t encoder_valid, uint8_t imu_ready);
uint32_t Telemetry_GetDroppedFrameCount(void);

#endif
