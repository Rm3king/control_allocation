#ifndef _Bsp_SPI_H_
#define _Bsp_SPI_H_

#include "main.h"
#include "ssi.h"
/**********spi引脚配置*************/
/*传感器用*/
#define SPI0_SYSCTL			SYSCTL_PERIPH_GPIOA
#define SPI0_PROT			GPIOA_BASE
#define SPI0_CLK_PIN		GPIO_PIN_2
#define SPI0_RX_PIN			GPIO_PIN_4
#define SPI0_TX_PIN			GPIO_PIN_5
#define SPI0_CLK			GPIO_PA2_SSI0CLK
#define SPI0_RX				GPIO_PA4_SSI0RX
#define SPI0_TX				GPIO_PA5_SSI0TX
#define SPI0_BASE			SSI0_BASE

/*********************************/

void Drv_Spi0Init(void);
uint8_t Drv_Spi0SingleWirteAndRead(uint8_t SendData);
void Drv_Spi0Transmit(uint8_t *ucp_Data, uint16_t us_Size);
void Drv_Spi0Receive(uint8_t *ucp_Data, uint16_t us_Size);
#endif
