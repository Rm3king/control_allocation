#include "bsp_adc.h"
#include "adc.h"
#include "hw_ints.h"




float Adc_Voltage;
void ADC0_Handler(void)
{
	uint32_t AdcTemp=0;	
	
	ROM_ADCIntClear(ADC0_BASE, 0);
  ROM_ADCSequenceDataGet(ADC0_BASE, 0, &AdcTemp);
	Adc_Voltage = (AdcTemp*3.3/0xFFF)*11;
}
/**********************************************************************************************************
*函 数 名: ADC_Init
*功能说明: ADC模块初始化
*形    参: 无
*返 回 值: 无
*备    注：新飞控ADC引脚改为PD6
**********************************************************************************************************/
void Bsp_Adc0_Init(void)   
{    
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
	/*等待ADC模块初始化完成*/
	while(!ROM_SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0)); 
	ROM_GPIOPinTypeADC(ADC_PORT, ADC_PIN);
	/*配置采样序列的触发器源和优先级，使能第一个序列捕获通道的值 */
	ROM_ADCSequenceConfigure(ADC0_BASE,0,ADC_TRIGGER_PROCESSOR, 0); //1个通道，由处理器产生的触发,即ROM_ADCProcessorTrigger函数，最高优先级(0-3)
	/*使能模数转换器输入0 */	
	ROM_ADCSequenceStepConfigure(ADC0_BASE, 0, 0, ADC_CTL_CH5 |ADC_CTL_END | ADC_CTL_IE ); //1个通道，1个步骤，输入通道5，序列选择模式，允许中断    
	ADCIntRegister(ADC0_BASE, 0, ADC0_Handler);//注册中断服务函数
	ROM_IntPrioritySet( INT_ADC0SS0 , USER_INT6);//中断优先级
	ROM_ADCIntEnable(ADC0_BASE,0); 
	ROM_ADCSequenceEnable(ADC0_BASE, 0);   
	ROM_ADCIntClear(ADC0_BASE,0);
}   

void Bsp_Adc0_Trigger(void)
{
	//启动adc
	ROM_ADCProcessorTrigger(ADC0_BASE, 0); // Trigger the sample sequence
// Wait until the sample sequence has completed.
}

/*获取电压数据*/
float Get_Voltage(void)
{
	return Adc_Voltage;
}

