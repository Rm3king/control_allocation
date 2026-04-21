#ifndef _Bsp_UART_H_
#define _Bsp_UART_H_
#include "main.h"



//已修改
#define	UART0_RX			GPIO_PA0_U0RX  
#define	UART0_TX			GPIO_PA1_U0TX
#define	UART0_PORT			GPIOA_BASE
#define	UART0_PIN_RX		GPIO_PIN_0
#define	UART0_PIN_TX		GPIO_PIN_1

//已修改
#define	UART1_RX			GPIO_PB0_U1RX  
#define	UART1_TX			GPIO_PB1_U1TX
#define	UART1_PORT			GPIOB_BASE
#define	UART1_PIN_RX		GPIO_PIN_0
#define	UART1_PIN_TX		GPIO_PIN_1

////已修改
//#define	UART2_RX			GPIO_PD6_U2RX
//#define	UART2_TX			GPIO_PD7_U2TX
//#define	UART2_PORT			GPIOD_BASE
//#define	UART2_PIN_RX		GPIO_PIN_6
//#define	UART2_PIN_TX		GPIO_PIN_7

//已修改
#define	UART2_RX			GPIO_PG4_U2RX
#define	UART2_TX			GPIO_PG5_U2TX
#define	UART2_PORT			GPIOG_BASE
#define	UART2_PIN_RX		GPIO_PIN_4
#define	UART2_PIN_TX		GPIO_PIN_5


#define	UART3_TX			GPIO_PC7_U3TX
#define	UART3_RX			GPIO_PC6_U3RX
#define	UART3_PORT			GPIOC_BASE
#define	UART3_PIN_TX		GPIO_PIN_7
#define	UART3_PIN_RX		GPIO_PIN_6

#define	UART4_RX			GPIO_PC4_U4RX
#define	UART4_TX			GPIO_PC5_U4TX
#define	UART4_PORT			GPIOC_BASE
#define	UART4_PIN_RX		GPIO_PIN_4
#define	UART4_PIN_TX		GPIO_PIN_5

//#define	UART5_RX			GPIO_PE4_U5RX
//#define	UART5_TX			GPIO_PE5_U5TX
//#define	UART5_PORT			GPIOE_BASE
//#define	UART5_PIN_RX		GPIO_PIN_4
//#define	UART5_PIN_TX		GPIO_PIN_5

//已修改
#define	UART5_RX			GPIO_PJ2_U5RX
#define	UART5_TX			GPIO_PE5_U5TX
#define	UART5RX_PORT			GPIOJ_BASE
#define	UART5TX_PORT			GPIOE_BASE
#define	UART5_PIN_RX		GPIO_PIN_2
#define	UART5_PIN_TX		GPIO_PIN_5

#define	UART6_RX			GPIO_PD4_U6RX
#define	UART6_TX			GPIO_PD5_U6TX
#define	UART6_PORT			GPIOD_BASE
#define	UART6_PIN_RX		GPIO_PIN_4
#define	UART6_PIN_TX		GPIO_PIN_5

#define	UART7_RX			GPIO_PE0_U7RX
#define	UART7_TX			GPIO_PE1_U7TX
#define	UART7_PORT			GPIOE_BASE
#define	UART7_PIN_RX		GPIO_PIN_0
#define	UART7_PIN_TX		GPIO_PIN_1

void Drv_Uart0Init(uint32_t baudrate);
void Drv_Uart0SendBuf(u8 *data, u8 len);
void Drv_Uart0TxCheck(void);

void Drv_Uart1Init(uint32_t baudrate);
void Drv_Uart1SendBuf(u8 *data, u8 len);
void Drv_Uart1TxCheck(void);

void Drv_Uart2Init(uint32_t baudrate);
void Drv_Uart2SendBuf(u8 *data, u8 len);
void Drv_Uart2TxCheck(void);

void Drv_Uart3Init(uint32_t baudrate);
void Drv_Uart3SendBuf(u8 *data, u8 len);
void Drv_Uart3TxCheck(void);

void Drv_Uart4Init(uint32_t baudrate);
void Drv_Uart4SendBuf(u8 *data, u8 len);
void Drv_Uart4TxCheck(void);

void Drv_Uart5Init(uint32_t baudrate);
void Drv_Uart5SendBuf(u8 *data, u8 len);
void Drv_Uart5TxCheck(void);

void Drv_Uart6Init(uint32_t baudrate);
void Drv_Uart6SendBuf(u8 *data, u8 len);
void Drv_Uart6TxCheck(void);

void Drv_Uart7Init(uint32_t baudrate);
void Drv_Uart7SendBuf(u8 *data, u8 len);
void Drv_Uart7TxCheck(void);

// SBUS接收部分，使用的UART3
#define SBUS_SYSCTL			SYSCTL_PERIPH_GPIOE
#define SBUS_UART			  UART7_BASE
#define SBUS_BAUDRATE		100000  // SBUS接收速率为100K
void RC_SBUS_Init(void);

/*获取Bsp层RC数据给上层使用*/
uint16_t* Bsp_RC_Get(void);

#endif
