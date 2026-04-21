#ifndef _MAIN_H_
#define _MAIN_H_


#include "TM4C123GH6PZ.h"
#include "rom.h"
#include "rom_map.h"
#include "sysctl.h"
#include "gpio.h"
#include "pin_map.h"

//#include "hw_memmap.h"
#include "hw_ints.h"
#include "hw_types.h"
#include "hw_gpio.h"

typedef	uint32_t 	u32;
typedef	uint16_t 	u16;
typedef	uint8_t 	u8;
typedef	int32_t 	s32;
typedef	int16_t 	s16;
typedef	int8_t 		s8;



/*中断号越小优先级越高*/
#define  USER_INT0  0x00
#define  USER_INT1  0x20
#define  USER_INT2  0x40
#define  USER_INT3  0x60
#define  USER_INT4  0x80
#define  USER_INT5  0xA0
#define  USER_INT6  0xD0
#define  USER_INT7  0xE0



////======
//#define ANO_DT_USE_USART2
//#define ANO_DT_USE_USB

//======
#define HW_TYPE	05
#define HW_VER	1
#define SOFT_VER 17  //软件版本
#define BL_VER	0
#define PT_VER	400


void MyDelayMs(u32 count);
#endif


