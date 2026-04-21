#include "main.h"
#include "bsp_test.h"
#include "DUT_Imu.h"
#include "IMU_heating.h"
#include "DUT_LED.h"
#include "DUT_RC.h"
#include "DUT_Icm.h"
#include "App_Scheduler.h"

extern s16 motor[8];

int main(void)
{
	Set_LockStatus(1);
	Set_Lockcmd(1);
	Set_Startstatus(1);
  BspInit();
	
	////111111%%%%%%%%%%%%%%%
//	temp_moto[5] = temp_moto[6] =520;
//	Parame_Reset();
//		//2/21手动设置输出，需注释  Main_Task()%%%%%%%%%%//
//		motor[5] = 520; //归中，需调整
//		motor[6] = 520; //归中，需调整
		//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%//		
	//GYRO_Offset_CALI();
	//ACC_Offset_CALI();
	//Bsp_Test();  //用来测试部分功能
	while(1)
	{
		//led_Toggle(LED_4);	
		//delay_ms(500);     
		
//		1/2%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%//
		Main_Task(); //任务循环
		//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%//
		
		
		//Bsp_Test();

		//2/21手动设置输出，需注释  Main_Task()%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%//
//		for(u8 i_tm = 0;i_tm<7;i_tm++)
//		{
//			Bsp_Motor_PWMSet(i_tm,motor[i_tm]);
//		}
		//%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%//		
	}
}

void MyDelayMs(u32 count)
{
//  ROM_SysCtlDelay(count*(SysCtlClockGet()/3000)); //40M下
	ROM_SysCtlDelay(count * 80000 /3); //40M下
	//SysCtlDelay为3个指令周期长，但可被中断打断，不可作为精确延时
}