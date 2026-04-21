#ifndef BSP_ADC_H
#define BSP_ADC_H
#include "main.h"

#define ADC_PORT			GPIOD_BASE
#define ADC_PIN				GPIO_PIN_6

extern float Adc_Voltage;


void Bsp_Adc0_Init(void);
void Bsp_Adc0_Trigger(void);
float Get_Voltage(void);


#endif

