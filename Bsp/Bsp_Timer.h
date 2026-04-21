#ifndef __BSP_Bsp_Timer_H_
#define __BSP_Bsp_Timer_H_

#include "hw_types.h"
#include "hw_gpio.h"
#include "sysctl.h"
//#include "hw_memmap.h"

#include "timer.h"  //必要头文件

#include "main.h"

//======

void Timer1_Init(uint32_t load);

void SysTick_Init(uint32_t load);

void TM4C_DelayMs(u32 time);//ms延时函数

/**********PPM定时器配置*************/
//使用的是PC7,对应 WT1CCP1
//#define PPM_SYSCTL			SYSCTL_PERIPH_GPIOC
//#define PPM_FUNCTION		GPIO_PC7_WT1CCP1
//#define PPM_PORTS			  GPIOC_BASE
//#define PPM_PIN				  GPIO_PIN_7

//PG6
#define PPM_SYSCTL			SYSCTL_PERIPH_GPIOG
#define PPM_FUNCTION		GPIO_PG6_WT1CCP0
#define PPM_PORTS			  GPIOG_BASE
#define PPM_PIN				  GPIO_PIN_6

#define PULSE_MIN   800
#define PULSE_MAX   2200


void RC_PPm_Init(void);
static void PPM_Cal(uint32_t  PulseHigh);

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
union PPM_Union
{
    uint16_t Captures[16];
    RCData_t Data;
} ;
#endif
