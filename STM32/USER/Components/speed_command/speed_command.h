#ifndef SPEED_COMMAND_H
#define SPEED_COMMAND_H

#include <stdint.h>

/* Host sends all four wheel speeds in mm/s, A/B/C/D order. */
#define SPEED_COMMAND_MAX_MM_S 500
#define SPEED_COMMAND_TIMEOUT_MS 300U

#if SPEED_COMMAND_MAX_MM_S <= 0 || SPEED_COMMAND_MAX_MM_S > 1270
#error SPEED_COMMAND_MAX_MM_S must fit the motor board signed speed byte
#endif

/* Call after motor-board setup, before slower sensor initialization. */
void SpeedCommand_Init(uint32_t now_ms);
/* Parse received UART bytes and enforce command-loss stopping in main loop. */
void SpeedCommand_Poll(uint32_t now_ms);
uint8_t SpeedCommand_IsActive(void);
uint8_t SpeedCommand_HasMotorFault(void);

#endif
