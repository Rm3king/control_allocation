#ifndef _Bsp_RCIN_H_
#define _Bsp_RCIN_H_

#include "main.h"

/**********PPM∂® ±∆˜≈‰÷√*************/
#define PPM_SYSCTL			SYSCTL_PERIPH_GPIOC
#define PPM_FUNCTION		GPIO_PC7_WT1CCP1
#define PPM_PORTS			  GPIOC_BASE
#define PPM_PIN				  GPIO_PIN_7
#define PULSE_MIN   800
#define PULSE_MAX   2200

/**********SBUS≈‰÷√*************/
#define SBUS_SYSCTL			SYSCTL_PERIPH_GPIOC
#define SBUS_UART			  UART3_BASE
#define SBUS_BAUDRATE		100000

//#define	UART3_TX			GPIO_PC7_U3TX
//#define	UART3_RX			GPIO_PC6_U3RX
//#define	UART3_PORT			GPIOC_BASE
//#define	UART3_PIN_TX		GPIO_PIN_7
//#define	UART3_PIN_RX		GPIO_PIN_6

/**********************************/

typedef struct
{
    int16_t Roll;
    int16_t Pitch;
    int16_t Throttle;
    int16_t Yaw;
    int16_t Aux1;
    int16_t Aux2;
    int16_t Aux3;
    int16_t Aux4;
    int16_t Aux5;
    int16_t Aux6;
    int16_t Aux7;
    int16_t Aux8;
    int16_t Aux9;
    int16_t Aux10;
    int16_t Aux11;
    int16_t Aux12;
} RCData_t;
union PPM
{
    uint16_t Captures[16];
    RCData_t Data;
} ;

//
extern union PPM  RC_PPM;
extern u16 Rc_Sbus_In[16];

void Drv_PpmInit(void);
void Drv_SbusInit(void);

#endif
