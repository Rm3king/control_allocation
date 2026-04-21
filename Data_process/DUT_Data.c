#include "DUT_Data.h"
#include "Att_Ctrl.h"
#include "Loc_Ctrl.h"
#include "Bsp_EEPROM.h"
#include "DUT_Icm.h"
#include "Data_mag.h"

float k_para_gain = 1.0f;

Parameter Para;
_parameter_state_st para_sta;
Sta status;
_fc_sta_var_st fc_stv;
/*遥控器有信号但是飞行器失控*/
void Set_ChlosssafeStatus(u8 value)
{
	status.chloss=value;
}
/*程序开始标示*/
void Set_Startstatus(u8 value)
{
	status.start=value;
}
/*选用光流类型*/
void Set_OF_type(u8 value)
{
	status.of_type = value;
}

void Set_Autotakeoffstatus(u8 value)
{
	status.autotakeoff = value;
}
/*气压计状态*/
void Set_Braostatus(u8 value)
{
	status.baro = value;
}
/*解锁错误状态*/
void Set_Unlock_err(u8 value)
{
	status.unlock_err = value;
}
/*遥控器油门低*/
void Set_Rc_thr_low(u8 value)
{
	status.thr_low = value;
}
/*惯性传感器状态*/
void Set_ICMstatus(u8 value)
{
	status.ICM = value;
}
/*优象激光数据是否有效*/
void Set_TOF_Valid(u8 value)
{
	status.tofvalid = value;
}
/*匿名激光数据是否有效*/
void Set_Ano_TOF_Valid(u8 value)
{
	status.anotofvalid = value;
}

/*函数说明: 光流是否完整有效*/
void Set_OF_State(u8 value)
{
	status.of_State = value;
}
/*(优像/匿名)光流/激光是否打开用于位置环（需要满足数据有效且处于定点模式）*/
void Set_OF_ON(u8 value)
{
	status.ofon=value;
}
/*匿名光流及激光是否数据完整*/
void Set_Ano_OF_State(u8 value)
{
	status.anoof=value;
}
void Set_autoheight(u8 value)  //value单位为cm
{
	Para.set.auto_take_off_height = value;
}
/*飞行器上锁状态*/
void Set_LockStatus(u8 value)
{
	status.lock = value;
}
/*飞行器上锁命令*/
void Set_Lockcmd(u8 value)
{
	status.lock_cmd = value;	
}

/*飞行器是否正在上锁*/
void Set_Locking(u8 value)
{
	status.locking = value;	
}
/*飞行器是否起飞*/
void Set_Takeoffstatus(u8 value)
{
	status.takeoff = value;
}
/**/
void Set_Alt_holdstatus(u8 value)
{
	status.althold = value;
}

/*飞行模式设置 
enum _flight_mode
{
	ATT_STAB = 0,//Attitude stabilization
	LOC_HOLD,
	RETURN_HOME,
	
};
*/
/*飞行模式设置 */
void Set_Flight_Mode(u8 value)
{
	status.flightmode = value;
}

/*GPS 状态*/
void Set_GPS_State(u8 value)
{
	status.gps = value;
}
/*UWB状态*/
void Set_UWB_State(u8 value)
{
	status.uwb = value;
}
/*openmv 状态*/
void Set_OPENMV_State(u8 value)
{
	status.openmv = value;
}
/*设置自动返航状态*/
void Set_RclossbackhomeStatus(u8 value)
{
	status.rclossbackhome = value;
}

/*遥控信号丢失 失控保护状态设置*/
void Set_RclosssafeStatus(u8 value)
{
	status.rclosssafe = value;	
}
/*设置电池电量状态*/
void Set_PowerState(u8 value)
{
	status.power_state = value;
}
/*设置飞行状态*/
void Set_Flystatus(u8 value)
{
	status.flying=value;
}

/*设置IMU状态*/
void Set_IMU_State(u8 value)
{
	status.imu=value;
}

/*设置马达状态*/
void Set_Motor_State(u8 value)
{
	status.motor=value;
}

/*PID参数初始化*/	
void All_PID_Init(void)
{
	
//	/*姿态控制，角速度PID初始化*/
//	Att1_PID_Init();
//	
//	/*姿态控制，角度PID初始化*/
//	Att2_PID_Init();
//	
//	/*高度控制，高度速度PID初始化*/
//	Alt1_PID_Init();
//	
//	/*高度控制，高度PID初始化*/
//	Alt2_PID_Init();
//	
//	
//	/*位置速度控制PID初始化*/
//	Loc1_PID_Init();

}

void PID_Rest()
{
//---	姿态控制角速度环PID参数
	Para.set.pid_att_1level[ROL][MKP] = 16.5f*k_para_gain; //姿态控制	角速度环PID参数  						
	Para.set.pid_att_1level[ROL][MKI] = 12.0f*k_para_gain;  //姿态控制 								角度环观测器 	
	Para.set.pid_att_1level[ROL][MKD] = 0.5f; 						 //姿态控制	角速度环PID参数  						
	Para.set.pid_att_1level[PIT][MKP] = 15.0f*k_para_gain; //姿态控制	角速度环PID参数  	26					
	Para.set.pid_att_1level[PIT][MKI] = 20.0f*k_para_gain;  //姿态控制  							角度环观测器  	10
	Para.set.pid_att_1level[PIT][MKD] = 0.5f; 						 //姿态控制	角速度环PID参数  			1.0			
	Para.set.pid_att_1level[YAW][MKP] = 12.5f*k_para_gain;  //姿态控制	角速度环PID参数   						
	Para.set.pid_att_1level[YAW][MKI] = 10.0f*k_para_gain;  //姿态控制  							角度环观测器   
	Para.set.pid_att_1level[YAW][MKD] = 0.5f; 						 //姿态控制	角速度环PID参数  						
//---	姿态控制角度环PID参数
	Para.set.pid_att_2level[ROL][MKP] = 5.0f*k_para_gain; 	//姿态控制 角度环PID参数														
	Para.set.pid_att_2level[ROL][MKI] = 200.0f*k_para_gain; //姿态控制 							角速度环观测器 
	Para.set.pid_att_2level[ROL][MKD] = 0.05f*k_para_gain; 
	Para.set.pid_att_2level[PIT][MKP] = 6.5f*k_para_gain; 	//姿态控制 角度环PID参数			4.5						
	Para.set.pid_att_2level[PIT][MKI] = 200.0f*k_para_gain; //姿态控制 							角速度环观测器	
	Para.set.pid_att_2level[PIT][MKD] = 0.05f*k_para_gain; 
	Para.set.pid_att_2level[YAW][MKP] = 4.0f*k_para_gain; 	//姿态控制 角度环PID参数								
	Para.set.pid_att_2level[YAW][MKI] = 200.0f*k_para_gain; //姿态控制 							角速度环观测器
	Para.set.pid_att_2level[YAW][MKD] = 0.5f*k_para_gain; 
//---	高度控制速度环PID参数	
	Para.set.pid_alt_1level[MKP] = 3.8f;
	Para.set.pid_alt_1level[MKI] = 200.0f*k_para_gain;		//Vz干扰估计增益
	Para.set.pid_alt_1level[MKD] = 0.0f;
//---	高度控制高度环PID参数
	Para.set.pid_alt_2level[MKP] = 2.0f;
	Para.set.pid_alt_2level[MKI] = 150.0f;	//Vz速度估计增益
	Para.set.pid_alt_2level[MKD] = 0.0f;
//---	位置控制速度环PID参数	
	Para.set.pid_loc_1level[MKP] = 2.4f;    //2.4
	Para.set.pid_loc_1level[MKI] = 200.0f*k_para_gain;		//Vxy干扰估计增益
	Para.set.pid_loc_1level[MKD] = 1.0f;//旋翼反扭修正 /10
//---	位置控制位置环PID参数
	Para.set.pid_loc_2level[MKP] = 1.4f;//速度反馈修正
	Para.set.pid_loc_2level[MKI] = 150.0f;		//Vxy速度估计增益
	Para.set.pid_loc_2level[MKD] = 0.0f;
////---	高度控制高度速度环PID参数	
//	Para.set.pid_alt_1level[MKP] = 2.0f;          //高度控制高度速度环PID参数
//	Para.set.pid_alt_1level[MKI] = 1.0f;          //高度控制高度速度环PID参数
//	Para.set.pid_alt_1level[MKD] = 0.05f;          //高度控制高度速度环PID参数
////---	高度控制高度环PID参数
//	Para.set.pid_alt_2level[MKP] = 1.0f;           //高度控制高度环PID参数
//	Para.set.pid_alt_2level[MKI] = 0;           //高度控制高度环PID参数(NULL)
//	Para.set.pid_alt_2level[MKD] = 0;           //高度控制高度环PID参数(NULL)
////---	位置控制位置速度环PID参数	
//	Para.set.pid_loc_1level[MKP] = 0.15f;          //位置控制位置速度环PID参数
//	Para.set.pid_loc_1level[MKI] = 0.10f;          //位置控制位置速度环PID参数
//	Para.set.pid_loc_1level[MKD] = 0.00f;          //位置控制位置速度环PID参数
////---	位置控制位置环PID参数
//	Para.set.pid_loc_2level[MKP] = 0;           //位置控制位置环PID参数
//	Para.set.pid_loc_2level[MKI] = 0;           //位置控制位置环PID参数
//	Para.set.pid_loc_2level[MKD] = 0;           //位置控制位置环PID参数
//---	GPS位置控制位置速度环PID参数	
	Para.set.pid_gps_loc_1level[MKP] = 15.0f;          //位置控制位置速度环PID参数
	Para.set.pid_gps_loc_1level[MKI] = 15.0f;          //位置控制位置速度环PID参数
	Para.set.pid_gps_loc_1level[MKD] = 0.00f;          //位置控制位置速度环PID参数
//---	GPS位置控制位置环PID参数
	Para.set.pid_gps_loc_2level[MKP] = 0.3f;           //位置控制位置环PID参数
	Para.set.pid_gps_loc_2level[MKI] = 0;           //位置控制位置环PID参数(NULL)
	Para.set.pid_gps_loc_2level[MKD] = 0;           //位置控制位置环PID参数(NULL)
	
	ANO_DT_SendString("PID reset!");
}


//注意这些仅仅是初始化存储区的默认参数，直接修改代码后，若没有触发写入对应存储区，参数不会生效！
void Parame_Reset(void)
{
	//参数初始化
	Para.set.pwmInMode = PPM;
	Para.set.heatSwitch = 0;
	Para.set.warn_power_voltage = 3.50f *3;
	Para.set.return_home_power_voltage = 3.7f *3;
	Para.set.lowest_power_voltage = 3.4f *3;
	
	Para.set.auto_take_off_height = 0;//cm
	Para.set.auto_take_off_speed = 60;
	Para.set.auto_landing_speed = 60;
	
	Para.set.idle_speed_pwm = 20;//20%
	
	for(u8 i = 0;i<3;i++)
	{
		//Para.set.acc_offset[i] = 0;
		//Para.set.acc_gain[i] = 1;
		Para.set.gyro_offset[i] = 0;
		Para.set.mag_offset[i] = 0;  
		Para.set.mag_gain[i] = 1;    
		
		Para.set.center_pos_cm[i] = 0;
	}
	
	//Parame_Copy_Para2fc();
		
	ANO_DT_SendString("parameter reset!");
}

/*读取ERROM的数据*/
static void Parame_Copy_Para2fc()
{
	for(u8 i = 0;i<3;i++)
	{	
		save.acc_offset[i]		=	Para.set.acc_offset[i] ;
		save.acc_gain[i]      = Para.set.acc_gain[i] ;
		save.gyro_offset[i]		=	Para.set.gyro_offset[i] ;
		save.mag_offset[i]		=	Para.set.mag_offset[i] ;  
		save.mag_gain[i]		=	Para.set.mag_gain[i] ;
		Set_ACC_GYR_OFFSET(save.acc_offset[i], save.acc_gain[i],save.gyro_offset[i], i);	
		Set_MAG_OFFSET(save.mag_offset[i], save.mag_gain[i], i);
//		ANO_DT_SendStrVal("GYR:",save.gyro_offset[i]*100);
//		Center_Pos_Set();
			
	}
}
/*存入数据*/
static void Parame_Copy_Fc2para()
{

	for(u8 i = 0;i<3;i++)
	{	
		
		Para.set.acc_offset[i]	=	save.acc_offset[i] ;
		Para.set.acc_gain[i]	=	save.acc_gain[i] ;
		Para.set.gyro_offset[i]	=	save.gyro_offset[i] ;
		Para.set.mag_offset[i]	=	save.mag_offset[i] ;  
		Para.set.mag_gain[i]		=	save.mag_gain[i] ;   
		//Para.set.acc_offset[i] = 0;
		//Para.set.acc_gain[i]	 = 1;
//		Para.set.gyro_offset[i]	= 0;
//		Para.set.mag_offset[i]	 = 0;  
		//Para.set.mag_gain[i]		 = 1;  			
		
		//center_pos参数不需要反向赋值
	}
}

static void Ano_Parame_Write(void)
{
	All_PID_Init();	//////存储PID参数后，重新初始化PID	
	Para.set.frist_init = SOFT_VER;

	Parame_Copy_Fc2para();
	
	Bsp_ParamterSave();
}
/**/
void Ano_Parame_Read(void)
{
	Bsp_ParamterRead();
	
	if(Para.set.frist_init != SOFT_VER)	//内容没有被初始化，则进行参数初始化工作
	{		
		Parame_Reset();
		PID_Rest();
		Ano_Parame_Write();
	}
	//Parame_Reset();	
	Parame_Copy_Para2fc();
	//Ano_Parame_Write();
	
}


void Ano_Parame_Write_task(u16 dT_ms)
{
	//因为写入flash耗时较长，我们飞控做了一个特殊逻辑，在解锁后，是不进行参数写入的，此时会置一个需要写入标志位，等飞机降落锁定后，再写入参数，提升飞行安全性
	//为了避免连续更新两个参数，造成flash写入两次，我们飞控加入一个延时逻辑，参数改变后三秒，才进行写入操作，可以一次写入多项参数，降低flash擦写次数
	if(para_sta.save_en )				//允许存储
	{
		if(para_sta.save_trig == 1) 	//如果触发存储标记1
		{
			//LED_STA.saving = 1;
			
			para_sta.time_delay = 0;  	//计时复位
			para_sta.save_trig = 2;   	//触发存储标记2
		}
		
		if(para_sta.save_trig == 2) 	//如果触发存储标记2
		{
			if(para_sta.time_delay<3000) //计时小于3000ms
			{
				para_sta.time_delay += dT_ms; //计时
			}
			else
			{
				
				para_sta.save_trig = 0;  //存储标记复位
				Ano_Parame_Write();      //执行存储
				ANO_DT_SendString("Set save OK!");
				//LED_STA.saving = 0;
			}
		}
		else
		{
			para_sta.time_delay = 0;
		}
		
	}
	else
	{
		para_sta.time_delay = 0;
		para_sta.save_trig = 0;
	}
}


//_switch_st switchs;
 _save_st save;
//_flag flag;
_fc_sta_var_st fc_stv;
//_sensor_hd_check_st sens_hd_check;



void data_save(void)
{
	para_sta.save_en = Get_LockStatus();
	para_sta.save_trig = 1;
}

u8 Get_Save_trig(void)
{
	return 	para_sta.save_trig ;
}
void Para_Data_Init()
{

	Ano_Parame_Read();
}



