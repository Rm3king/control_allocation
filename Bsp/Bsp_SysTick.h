#ifndef __BSP_SysTick_H_
#define __BSP_SysTick_H_

#include "hw_types.h"
#include "hw_gpio.h"
#include "sysctl.h"
//#include "hw_memmap.h"

#include "main.h"





void SysTick_Init(void );
uint32_t GetSysRunTimeMs(void);
uint32_t GetSysRunTimeUs(void);
void MyDelayMs(u32 time);



#endif
