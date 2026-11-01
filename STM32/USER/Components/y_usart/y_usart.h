/****************************************************************************
 *	@笔者	：	Q
 *	@日期	：	2023年2月8日
 *	@所属	：	杭州松甲科技
 *	@功能	：	存放usart串口相关的函数
 ****************************************************************************/

#ifndef _Y_USART_H_
#define _Y_USART_H_
#include "main.h"

void uart1_init(uint32_t BaudRate); /* 初始化串口1 */
void uart1_send_str(char *s);         /* Usart1发送字符串 */
void uart1_send_int(int tmp);       /*	串口1发送数字 */

void uart3_init(u32 baud);
void uart3_send_str(char *s);

void uart2_init(u32 baud);
/* Copies one binary frame into an interrupt-driven TX buffer. 1 = queued. */
uint8_t uart2_send_frame_async(const uint8_t *data, uint8_t length);
/* Returns 1 when one received byte was copied to data, or 0 if empty. */
uint8_t uart2_read_byte(uint8_t *data);
uint32_t uart2_get_rx_overflow_count(void);


#endif
