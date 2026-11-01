#ifndef __MOTOR_4CH_H
#define __MOTOR_4CH_H
#include "main.h"

uint8_t Motor_SetType(uint8_t type);
uint8_t Motor_SetEncoderPolarity(uint8_t polarity);
uint8_t Motor_SetPWM(uint8_t pwmA, uint8_t pwmB, uint8_t pwmC, uint8_t pwmD);
uint8_t Motor_SetSpeed(uint8_t speedA, uint8_t speedB, uint8_t speedC, uint8_t speedD);
uint8_t Motor_ClearEncoder(void);
uint16_t Motor_ReadBattery(void);
uint8_t Motor_ReadEncoder20ms(int16_t enc[4]);
uint8_t Motor_ReadEncoderTotal(int32_t enc[4]);

void motor_speed_set(float A, float B, float C, float D);
/* Returns 1 when all initialization writes succeed, otherwise 0. */
uint8_t Motor_Init(void);
#endif
