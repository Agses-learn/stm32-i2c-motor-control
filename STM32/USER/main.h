#ifndef _MAIN_H_
#define _MAIN_H_
#include <stdio.h>  //标准库文件
#include <string.h> //标准库文件
#include <math.h>   //标准库文件
#include <stdlib.h>


#include "stm32f10x_conf.h"
#include "stm32f10x.h"

/* 驱动 */
#include "./y_usart.h" /* 串口相关函数 */
#include "./y_soft_i2c.h"
#include "./motor_4ch.h"

void rcc_init(void);							//主频设置
void delay_ms(unsigned int t);		//毫秒级别延时
#endif
