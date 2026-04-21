#include "DUT_FcData.h" //相关变量标志位
//#include "Ano_Parameter.h"
#include "Bsp_EEPROM.h"  //
#include "DUT_Data.h"

//定义各类标志位

_switch_st switchs;
 _save_st save;
_flag flag;
_fc_sta_var_st fc_stv;
_sensor_hd_check_st sens_hd_check;



/*
功能：参数数据保存
输入：无
输出：无
描述：此函数的作用就是保存数据，但并不是直接写入flash，而是置标志位，等到无人机锁定后再将数据存入flash中。
para_sta.save_trig = 1;
这个标志位是判断是否需要存入数据的，如果有存入数据的需要就把这个标志位置1；
para_sta.save_en = !flag.unlock_sta;
这个标志位是判断是否可以进行写入操作的。当无人机处于解锁状态时，para_sta.save_en为0，不能写入；当无人机处于锁定状态时，para_sta.save_en为1，可以写入。
此函数在一下几处被调用：
Ano_MagProcess.c的Mag_Data_Deal_Task中：在磁力计矫正之后将磁力计零偏和校正比例的数据存入flash（未解锁状态下存入）
save.mag_offset[i] = 0.5f *(max_t[i] + min_t[i]);		//中值校准
save.mag_gain[i] = safe_div(200.0f ,(0.5f *(max_t[i] - min_t[i])),0);		//幅值校准
Ano_Sensor_Basic.c的MPU6050_Data_Offset函数中：两处用到此函数，分别保存陀螺仪和加速度计的偏离量。
save.gyro_offset[i] = (float)sum_temp[G_X+i]/OFFSET_AV_NUM;
save.acc_offset[i] = sum_temp[A_X+i]/OFFSET_AV_NUM;
剩下四处都是在Ano_DT.c中用到的，当接收到上位机相关命令后（恢复默认pid，恢复默认参数，恢复所有参数，修改参数）后把参数保存。

*/

void data_save(void)
{
//	para_sta.save_en = !flag.unlock_sta;
//	para_sta.save_trig = 1;
}

/*
输入：无
输出：无
描述：此函数只在Drv_Bsp.c的Drv_BspInit函数中被调用过一次，作用就是把flash的数据读取出来并赋值给Ano_Parame结构体变量。如果是第一次开机，由于flash中还没有保存相关数据，就会触发下列命令：
	if(Ano_Parame.set.frist_init != SOFT_VER)	//内容没有被初始化，则进行参数初始化工作
	{		
		Parame_Reset();
		PID_Rest();
		Ano_Parame_Write();
	}
也就是将程序中的相关参数数据写入flash中，当然在这些数据也是在Ano_Parame参数结构体中，故在下一次读flash之前用的都是这些参数。

*/
void Para_Data_Init()  //Bsp_Paramter.c中，
{

//	Ano_Parame_Read();  
}
