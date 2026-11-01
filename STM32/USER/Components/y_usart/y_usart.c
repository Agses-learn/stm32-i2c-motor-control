/****************************************************************************
 *	@笔者	：	Q
 *	@日期	：	2023年2月8日
 *	@所属	：	杭州松甲科技
 *	@功能	：	存放usart串口相关的函数
 *	@函数列表:
 *	1.	void uart1_init(u32 baud) -- 初始化串口1
 *	2.	void uart3_init(u32 baud) -- 初始化串口3
 *	3.	void uart1_send_byte(char dat) -- 串口1发送字节
 *	4.	void uart3_send_byte(char dat) -- 串口3发送字节
 *	5.	void uart1_send_str(char *s) -- 串口1发送字符串
 *	6.	void uart3_send_str(char *s) -- 串口3发送字符串
 ****************************************************************************/

#include "y_usart.h"

#define UART2_TX_BUFFER_SIZE 80U /* Must hold the 68-byte telemetry v2 frame. */
#define UART2_RX_BUFFER_SIZE 64U

static uint8_t s_uart2_tx_buffer[UART2_TX_BUFFER_SIZE];
static volatile uint8_t s_uart2_tx_length;
static volatile uint8_t s_uart2_tx_position;
static volatile uint8_t s_uart2_tx_busy;
static volatile uint8_t s_uart2_rx_buffer[UART2_RX_BUFFER_SIZE];
static volatile uint8_t s_uart2_rx_head;
static volatile uint8_t s_uart2_rx_tail;
static volatile uint32_t s_uart2_rx_overflow_count;


/* 初始化串口1 */
void uart1_init(uint32_t BaudRate)
{
	USART_InitTypeDef USART_InitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	/* 使能端口时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

	USART_DeInit(USART1);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;		/* PA.9 */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; /* 复用推挽输出 */
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; 
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = BaudRate;									/* 串口波特率 */
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;						/* 字长为8位数据格式 */
	USART_InitStructure.USART_StopBits = USART_StopBits_1;							/* 字长为8位数据格式 */
	USART_InitStructure.USART_Parity = USART_Parity_No;								/* 无奇偶校验位 */
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;					/* 收发模式 */
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; /* 无硬件数据流控制 */
	USART_Init(USART1, &USART_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; /* 抢占优先级 */
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		  /* 子优先级 */
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  /* IRQ通道使能 */
	NVIC_Init(&NVIC_InitStructure);

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE); /* 开启串口接受中断 */
	USART_ITConfig(USART1, USART_IT_TXE, DISABLE); /* 禁止串口发送中断 */

	USART_Cmd(USART1, ENABLE); /* 使能串口1  */
}

/***********************************************
	函数名称:	uart3_init()
	功能介绍:	初始化串口3
	函数参数:	baud 波特率
	返回值:		无
 ***********************************************/
void uart2_init(u32 baud)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	s_uart2_tx_length = 0U;
	s_uart2_tx_position = 0U;
	s_uart2_tx_busy = 0U;
	s_uart2_rx_head = 0U;
	s_uart2_rx_tail = 0U;
	s_uart2_rx_overflow_count = 0U;
	USART_DeInit(USART2);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baud;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART2, &USART_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	USART_ITConfig(USART2, USART_IT_TXE, DISABLE); /* 禁止串口发送中断 */

	USART_Cmd(USART2, ENABLE);
}

/***********************************************
	函数名称:	uart3_init()
	功能介绍:	初始化串口3
	函数参数:	baud 波特率
	返回值:		无
 ***********************************************/
void uart3_init(u32 baud)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baud;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART3, &USART_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
	USART_ITConfig(USART3, USART_IT_TXE, DISABLE); /* 禁止串口发送中断 */

	USART_Cmd(USART3, ENABLE);
}




/***********************************************
	功能介绍：	串口1发送字节
	函数参数：	dat 发送的字节
	返回值：		无
 ***********************************************/
void uart1_send_byte(char dat)
{
	USART_SendData(USART1, dat);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
		;
}

/***********************************************
	功能介绍：	串口1发送字符串
	函数参数：	*s 发送的字符串
	返回值：		无
 ***********************************************/
void uart1_send_str(char *s)
{
	while (*s)
	{
		uart1_send_byte(*s++);
	}
}

/***********************************************
	功能介绍：	串口1发送数字
	函数参数：	tmp 发送的数字
	返回值：		无
 ***********************************************/
void uart1_send_int(int tmp)
{
	static char str[20];
	sprintf((char *)str, "%d", tmp);
	uart1_send_str(str);
}

/* 重定义fputc函数,写这个函数可以使用printf,记得开启Use MicroLIB */
int fputc(int ch, FILE *f)
{
	while ((USART1->SR & 0X40) == 0)
		; // 循环发送,直到发送完毕
	USART1->DR = (u8)ch;
	return ch;
}

uint8_t uart2_send_frame_async(const uint8_t *data, uint8_t length)
{
	uint8_t i;

	if (data == NULL || length == 0U || length > UART2_TX_BUFFER_SIZE ||
	    s_uart2_tx_busy != 0U)
	{
		return 0U;
	}

	/* TXE remains disabled while the main loop fills the shared buffer. */
	for (i = 0U; i < length; i++)
	{
		s_uart2_tx_buffer[i] = data[i];
	}
	s_uart2_tx_position = 0U;
	s_uart2_tx_length = length;
	s_uart2_tx_busy = 1U;
	USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
	return 1U;
}

uint8_t uart2_read_byte(uint8_t *data)
{
	uint8_t tail;

	if (data == NULL)
	{
		return 0U;
	}
	tail = s_uart2_rx_tail;
	if (tail == s_uart2_rx_head)
	{
		return 0U;
	}
	*data = s_uart2_rx_buffer[tail];
	s_uart2_rx_tail = (uint8_t)((tail + 1U) % UART2_RX_BUFFER_SIZE);
	return 1U;
}

uint32_t uart2_get_rx_overflow_count(void)
{
	return s_uart2_rx_overflow_count;
}
/***********************************************
	函数名称:	uart3_send_str()
	功能介绍:	串口3发送字符串
	函数参数:	*s 发送的字符串
	返回值:		无
 ***********************************************/
void uart3_send_str(char *s)
{
	while (*s)
	{
		USART_SendData(USART3, *s++);
		while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
			;
	}
}
/***********************************************
	函数名称:	uart4_send_str()
	功能介绍:	串口3发送字符串
	函数参数:	*s 发送的字符串
	返回值:		无
 ***********************************************/
void uart4_send_str(char *s)
{
	while (*s)
	{
		USART_SendData(UART4, *s++);
		while (USART_GetFlagStatus(UART4, USART_FLAG_TXE) == RESET)
			;
	}
}

/***********************************************
	函数名称:	uart5_send_str()
	功能介绍:	串口5发送字符串
	函数参数:	*s 发送的字符串
	返回值:		无
 ***********************************************/
void uart5_send_str(char *s)
{
	USART_ITConfig(UART5, USART_IT_RXNE, DISABLE);
	while (*s)
	{
		USART_SendData(UART5, *s++);
		while (USART_GetFlagStatus(UART5, USART_FLAG_TXE) == RESET)
			;
	}
	USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);
}
/* 串口1中断服务程序 */
void USART1_IRQHandler(void)
{
    uint32_t status = USART1->SR;

    /* Reading SR then DR clears RXNE and receive errors, including ORE.
     * Commands are not implemented yet, so received bytes are discarded. */
    if (status & (USART_FLAG_RXNE | USART_FLAG_ORE | USART_FLAG_NE |
                  USART_FLAG_FE | USART_FLAG_PE))
    {
        (void)USART1->DR;
    }
}

/* USART2 receives bridge commands and sends telemetry frames. */
void USART2_IRQHandler(void)
{
	uint32_t status = USART2->SR;

	if ((status & (USART_FLAG_RXNE | USART_FLAG_ORE | USART_FLAG_NE |
	               USART_FLAG_FE | USART_FLAG_PE)) != 0U)
	{
		uint8_t received = (uint8_t)USART2->DR;
		if ((status & (USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_FE |
		               USART_FLAG_PE)) == 0U)
		{
			uint8_t next = (uint8_t)((s_uart2_rx_head + 1U) % UART2_RX_BUFFER_SIZE);
			if (next != s_uart2_rx_tail)
			{
				s_uart2_rx_buffer[s_uart2_rx_head] = received;
				s_uart2_rx_head = next;
			}
			else
			{
				s_uart2_rx_overflow_count++;
			}
		}
	}

	if ((status & USART_FLAG_TXE) != 0U &&
	    (USART2->CR1 & USART_CR1_TXEIE) != 0U)
	{
		if (s_uart2_tx_position < s_uart2_tx_length)
		{
			USART2->DR = s_uart2_tx_buffer[s_uart2_tx_position++];
		}
		else
		{
			USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
			s_uart2_tx_busy = 0U;
		}
	}
}

/***********************************************
	函数名称:	void USART3_IRQHandler(void)
	功能介绍:	串口3中断函数
	函数参数:	无
	返回值:		无
 ***********************************************/
void USART3_IRQHandler(void)
{
	//先判断标志位
	if (USART_GetITStatus(USART3, USART_IT_RXNE) == SET)
	{
		USART_ClearITPendingBit(USART3, USART_IT_RXNE);  
	}

}
