#ifndef CMD_VEL_RECEIVER_H
#define CMD_VEL_RECEIVER_H

#include <stdint.h>

/* ROS /cmd_vel uses m/s and rad/s. The serial frame stores each value
 * multiplied by 1000 as an int16; the receiver converts it back to SI. */
#define CMD_VEL_RECEIVER_MAX_LINEAR_MM_S 500
#define CMD_VEL_RECEIVER_MAX_ANGULAR_MRAD_S 3000

typedef struct
{
    float linear_x; /* m/s */
    float angular_z; /* rad/s */
    uint32_t received_ms;
    uint32_t generation;
} CmdVelCommand;

void CmdVelReceiver_Init(void);
/* Only parse and retain the latest valid serial command. */
void CmdVelReceiver_Poll(uint32_t now_ms);
/* Returns the last accepted command; BaseControl checks its age. */
uint8_t CmdVelReceiver_GetLatest(CmdVelCommand *command);

#endif
