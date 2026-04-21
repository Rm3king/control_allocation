
#include "Ano_Scheduler.h"
//#include "Drv_Bsp.h"
#include "bsp_test.h"
#include "Drv_icm20602.h"
#include "Ano_LED.h"
#include "Ano_FlightDataCal.h"
#include "Ano_Sensor_Basic.h"



#include "Drv_gps.h"
#include "Ano_DT.h"
#include "Ano_RC.h"
#include "Ano_Parameter.h"
#include "Bsp_led.h"   //DDD
#include "Drv_ak8975.h"
#include "Drv_spl06.h"
#include "Ano_FlightCtrl.h"
#include "Ano_AttCtrl.h"
#include "Ano_LocCtrl.h"
#include "Ano_AltCtrl.h"
#include "Ano_MotorCtrl.h"
#include "Ano_Parameter.h"
#include "Ano_MagProcess.h"
#include "Ano_Power.h"
#include "Ano_OF.h"
#include "Drv_heating.h"
#include "Ano_FlyCtrl.h"
#include "Ano_UWB.h"
#include "Drv_OpenMV.h"
#include "Ano_OPMV_CBTracking_Ctrl.h"
#include "Ano_OPMV_LineTracking_Ctrl.h"
#include "Ano_OPMV_Ctrl.h"
#include "Ano_OF_DecoFusion.h"





#define CIRCLE_NUM 20
static u8 lt0_run_flag;
//static u8 circle_cnt[2];

static u8 Icm_run_1ms_flag;
static u8 Icm_run_2ms_flag;
static u8 Icm_run_6ms_flag;
static u8 Icm_run_11ms_flag;
static u8 Icm_run_20ms_flag;
static u8 Icm_run_50ms_flag;

//由陀螺仪的1ms中断输出，在Drv_icm20602.c文件中
void INT_1ms_Task()  
{	
//  led_Toggle(LED_R); //翻转IO
	
	//标记1ms执行
	lt0_run_flag ++;
	//灯光驱动
//  LED_1ms_DRV();
//	//循环计数
//	circle_cnt[0] ++;
//	//20次循环
//	circle_cnt[0] %= CIRCLE_NUM;
//	//
//	if(!circle_cnt[0])
//	{
//	}
  Icm_run_1ms_flag++;
  Icm_run_2ms_flag++;
  Icm_run_6ms_flag++;
  Icm_run_11ms_flag++;
  Icm_run_20ms_flag++;
  Icm_run_50ms_flag++;		
}




static void Loop_Task_0()//1ms执行一次
{
	LED_1ms_DRV();  //用来实现对LED的1ms分时驱动
//	//	
	/*传感器数据读取*/
	Fc_Sensor_Get();
	
	
	
//	//调整物理坐标轴与软件坐标轴方向定义一致
//	sensor.Acc_Original[X] = temp[0][X];
//	sensor.Acc_Original[Y] = temp[0][Y];
//	sensor.Acc_Original[Z] = temp[0][Z];
//	
//	sensor.Gyro_Original[X] = temp[1][X];
//	sensor.Gyro_Original[Y] = temp[1][Y];
//	sensor.Gyro_Original[Z] = temp[1][Z];	
 //20ms读一次 磁力计与气压计	
//			/*读取电子罗盘磁力计数据*/
//			Drv_AK8975_Read();
////		for(u8 i=0; i<6; i++)
////		ak8975_buf[i] = Drv_Spi0SingleWirteAndRead(0xff);
//			/*读取气压计数据*/
//			baro_height = (s32)Drv_Spl0601_Read();	
	
	
	/*惯性传感器数据准备*/
	Sensor_Data_Prepare(1);//1对应1ms运行周期

//进行了静止检测，校准，旋转，软件滤波，角加速度计算
//sensor.Gyro[X+i] = gyr_f[0][i];//sensor_val_ref[G_X + i];
//sensor.Acc[X+i] = acc_f[0][i] - center_pos.linear_acc[i]/RANGE_PN16G_TO_CMSS;//sensor_val_ref[A_X+i];//
//			/*陀螺仪转换到度每秒，量程+-2000度*/
//			sensor.Gyro_deg[i] = sensor.Gyro[i] *0.061036f ;//  /65535 * 4000; +-2000度 0.061
//			/*陀螺仪转换到弧度度每秒，量程+-2000度*/
//			sensor.Gyro_rad[i] = sensor.Gyro_deg[i] *0.01745f;//sensor.Gyro[i] *RANGE_PN2000_TO_RAD ;//  0.001065264436f //微调值 0.0010652f		
//			/*加速度计转换到厘米每平方秒，量程+-16G*/
//			sensor.Acc_cmss[i] = (sensor.Acc[i] *RANGE_PN16G_TO_CMSS );//   /65535 * 16*981; +-8G

	
//	
	/*姿态解算更新*/
	IMU_Update_Task(1);//1对应1ms运行周期
	
	/*获取WC_Z加速度*/
	WCZ_Acc_Get_Task();
//void WCZ_Acc_Get_Task()//最小周期 一阶低通滤波器，利用旋转矩阵变换a_acc,得到地理系中的加速度值w_acc
//{
//	wcz_acc_use += 0.03f *(imu_data.w_acc[Z] - wcz_acc_use);
//}		
	WCXY_Acc_Get_Task();
	
//void WCXY_Acc_Get_Task(void)//最小周期，利用旋转矩阵变换a_acc,得到地理系中的加速度值w_acc
//{
//	wcx_acc_use += 0.015f *(imu_data.w_acc[X] - wcx_acc_use);
//	wcy_acc_use += 0.015f *(imu_data.w_acc[Y] - wcy_acc_use);
//}	
	
//	
	/*飞行状态任务*/
	Flight_State_Task(1,CH_N);

//		fs.speed_set_h[Z] += LIMIT((vel_z_tmp[1] - fs.speed_set_h[Z]),-0.8f,0.8f);//限制增量幅度
//	fs.speed_set_h[X] = fs.speed_set_h_cms[X];
//	fs.speed_set_h[Y] = fs.speed_set_h_cms[Y];	
//	
//	/*调用检测着陆的函数*/
//	land_discriminat(dT_ms);
//	
//	/*倾斜过大上锁*///磁力和重力重新校准
//	if(rolling_flag.rolling_step == ROLL_END)
//	/*校准中，复位重力方向*/
//	if(sensor.gyr_CALIBRATE != 0 || sensor.acc_CALIBRATE != 0 ||sensor.acc_z_auto_CALIBRATE)
//	{
//		imu_state.G_reset = 1;
//	}	
//	/*复位重力方向时，认为传感器失效*/
//	if(imu_state.G_reset == 1)
//	
//	/*飞行状态复位*/
//	if(flag.unlock_sta == 0)  //无人机处于上锁状态，以下5个变量全部重置

			
	/*开关状态任务*/
	Swtich_State_Task(1); //1对应1ms运行周期
//
//	switchs.baro_on = 1;  //使能气压计
//	//光流模块
//	if(sens_hd_check.of_ok || sens_hd_check.of_df_ok)
//	//激光模块
//	if(sens_hd_check.tof_ok)  //激光模块始终关闭
//	//UWB
//	if(uwb_data.online && flag.flight_mode == LOC_HOLD)
//	//OPMV
//	if(opmv.offline==0 && flag.flight_mode == LOC_HOLD)
		
	
	/*光流融合数据准备任务*/
	ANO_OF_Data_Prepare_Task(0.001f);
//	ANO_OF_Data_Get(&dT_s,OF_DATA_BUF);
//	OF_INS_Get(&dT_s,RADPS_X,RADPS_Y,imu_data.w_acc[0],imu_data.w_acc[1]);
	/*数传数据交换*/
	ANO_DT_Data_Exchange();	
}

static void Loop_Task_1(u32 dT_us)	//2ms执行一次
{
//////////////////////////////////////////////////////////////////////	
//	float t1_dT_s;
//	t1_dT_s = (float)dT_us *1e-6f;
//	//========================
	/*姿态角速度环控制*/
	Att_1level_Ctrl(2*1e-3f);

//	////////////////改变控制参数任务（最小控制周期内）////////////////////////
//	ctrl_parameter_change_task();
//	
//	/*目标角速度赋值*/
//	att_1l_ct.exp_angular_velocity[i] = val_2[i].out;// val_2[i].out;//外环角度PID的输出为内环的输入，也就是期望值

///*目标角速度限幅*/
//	att_1l_ct.exp_angular_velocity[ROL] = LIMIT(att_1l_ct.exp_angular_velocity[ROL],-MAX_ROLLING_SPEED,MAX_ROLLING_SPEED);
//	att_1l_ct.exp_angular_velocity[PIT] = LIMIT(att_1l_ct.exp_angular_velocity[PIT],-MAX_ROLLING_SPEED,MAX_ROLLING_SPEED);

//	/*反馈角速度赋值*/
//	att_1l_ct.fb_angular_velocity[ROL] = ( sensor.Gyro_deg[X] );
//	att_1l_ct.fb_angular_velocity[PIT] = (-sensor.Gyro_deg[Y] );
//	att_1l_ct.fb_angular_velocity[YAW] = (-sensor.Gyro_deg[Z] );	

//	/*PID计算*/									 
//		PID_calculate(  )	; 	
//	 ct_val[i] = (val_1[i].out);

//	/*赋值，最终比例调节*/
//	mc.ct_val_rol =                   FINAL_P *ct_val[ROL];
//	mc.ct_val_pit = X_PROPORTION_X_Y *FINAL_P *ct_val[PIT];
//	mc.ct_val_yaw =                   FINAL_P *ct_val[YAW];
//	/*输出量限幅*/
//	mc.ct_val_rol = LIMIT(mc.ct_val_rol,-1000,1000);
//	mc.ct_val_pit = LIMIT(mc.ct_val_pit,-1000,1000);
//	mc.ct_val_yaw = LIMIT(mc.ct_val_yaw,-400,400);	
// //内环即为输出	

	
//	/*电机输出控制*/
	Motor_Ctrl_Task(2);	

//	if(flag.motor_preparation == 1)
//	{	
//		motor_step[m1] = mc.ct_val_thr  +mc.ct_val_yaw -mc.ct_val_rol +mc.ct_val_pit;
//		motor_step[m2] = mc.ct_val_thr  -mc.ct_val_yaw +mc.ct_val_rol +mc.ct_val_pit;
//		motor_step[m3] = mc.ct_val_thr  +mc.ct_val_yaw +mc.ct_val_rol -mc.ct_val_pit;
//		motor_step[m4] = mc.ct_val_thr  -mc.ct_val_yaw -mc.ct_val_rol -mc.ct_val_pit;	
//		for(i=0;i<MOTORSNUM;i++)
//		{	
//			motor_step[i] = LIMIT(motor_step[i],IDLING,1000);	
//		}
//	}
//  motor[i] = LIMIT(motor_step[i],IDLING,999);
//	Drv_MotorPWMSet(i,motor[i]);

//////////////////////////////////////////////////////////////////////	
}

static void Loop_Task_2(u32 dT_us)	//6ms执行一次
{
//////////////////////////////////////////////////////////////////////	
//	float t2_dT_s;
//	t2_dT_s = (float)dT_us *1e-6f;
//	//========================
	/*获取姿态角（ROLL PITCH YAW）*/
	calculate_RPY();
//		if(ABS(imu_data.z_vec[Z])>0.05f)//避免奇点的运算
//		{
//			imu_data.pit =  fast_atan2(att_matrix[2][0],my_sqrt(t_temp))*57.30f;
//			imu_data.rol =  fast_atan2(att_matrix[2][1], att_matrix[2][2])*57.30f; 
//			imu_data.yaw = -fast_atan2(att_matrix[1][0], att_matrix[0][0])*57.30f; 
//		}
	/*姿态角度环控制*/
	Att_2level_Ctrl(6e-3f,CH_N);

//	/*积分微调*/
//	exp_rol_tmp = - loc_ctrl_1.out[Y];//位置环的输出作为角度环的输入
//	exp_pit_tmp = - loc_ctrl_1.out[X];

//	/*正负参考ANO坐标参考方向*/
//	att_2l_ct.exp_rol = exp_rol_tmp + att_2l_ct.exp_rol_adj;// + POS_V_DAMPING *imu_data.h_acc[Y];
//	att_2l_ct.exp_pit = exp_pit_tmp + att_2l_ct.exp_pit_adj;// + POS_V_DAMPING *imu_data.h_acc[X];
//	
//	/*期望角度限幅*/
//	att_2l_ct.exp_rol = LIMIT(att_2l_ct.exp_rol,-MAX_ANGLE,MAX_ANGLE);
//	att_2l_ct.exp_pit = LIMIT(att_2l_ct.exp_pit,-MAX_ANGLE,MAX_ANGLE);
//	
//	/*摇杆量转换为YAW期望角速度 + 程控期望角速度*/
//	set_yaw_av_tmp = (s32)(0.0023f *my_deadzone(CH_N[CH_YAW],0,65) *max_yaw_speed) + (-program_ctrl.yaw_pal_dps) + pc_user.pal_dps_set;
////设置期望角速度，依次来源于遥控器控制，上位机控制（之所以为负号，是因为逻辑的原因），最后一个是程序控制。	


//		/*赋值反馈角度值*/
//		att_2l_ct.fb_yaw = imu_data.yaw ;			
//		att_2l_ct.fb_rol = (imu_data.rol ) ;
//		att_2l_ct.fb_pit = (imu_data.pit ) ;
//		PID_calculate()	;


//////////////////////////////////////////////////////////////////////	
}


static void Loop_Task_5(u32 dT_us)	//11ms执行一次
{	
//////////////////////////////////////////////////////////////////////	
	float t2_dT_s = (float)dT_us *1e-6f;//0.008f;//
	//========================
//	/*遥控器数据处理*/
	RC_duty_task(11);
//  if(RC_IN_MODE == PPM || RC_IN_MODE == PWM)
//  //CH_N[]+1500为上位机显示通道值
//  CH_N[i] = ((s16)RC_PPM.Captures[i] - 1500); //1000 -- 2000us,处理成大约+-500摇杆量 DD
//		//解锁监测，进行解锁功能等	
//		unlock(dT_ms);
//		//摇杆触发功能监测，校准等功能
//		stick_function(dT_ms);	
//		//通道看门狗
//		ch_watch_dog(dT_ms);
//		//失控保护检查
//		fail_safe_check(dT_ms);//3ms

		
	/*飞行模式设置任务*/
	Flight_Mode_Set(11);	
//	//CH_N[]+1500为上位机显示通道值
//	if(CH_N[AUX1] <-100 && CH_N[AUX1]>-200)//接收机失控值，需要手工设置遥控器
//	{
//		//遥控设置的接收机输出的失控保护的信号。
//		flag.chn_failsafe = 1;
//	}
//	else
//	{
//		flag.chn_failsafe = 0;
//		////
//		if(CH_N[AUX1]<-300)
//		{
//			flag.flight_mode = ATT_STAB;  //姿态模式
//		}
//		else if(CH_N[AUX1]<200)
//		{
//			flag.flight_mode = LOC_HOLD;  //定点模式
//		}
//		else
//		{
//			flag.flight_mode = RETURN_HOME;  //返航模式
//		}
//	}
	
	/*高度数据融合任务*/
	WCZ_Fus_Task(11);
	GPS_Data_Processing_Task(11);
	
	/*高度速度环控制*/
	Alt_1level_Ctrl(11e-3f);
	
	/*高度环控制*/
	Alt_2level_Ctrl(11e-3f);
//	
//	/*--*/	
	AnoOF_DataAnl_Task(11);
//AnoOF_DataAnl为光流数据解析函数，可以通过本函数得到光流模块输出的各项数据
	/*灯光控制*/	
	LED_Task2(11);


//////////////////////////////////////////////////////////////////////		
}



static void Loop_Task_8(u32 dT_us)	//20ms执行一次
{
	u8 dT_ms = 20;//(u8)(dT_us *1e-3f);
	//==========================
	//
	/*罗盘数据处理任务*/
	Mag_Update_Task(20);
//	/*程序指令控制*/
	FlyCtrl_Task(20);	
	
//		//指令更新，复位数据,停止之前操作
//		FlyCtrlReset();
//		//
//		if(flag.rc_loss == 0 && flag.flight_mode == LOC_HOLD &&(switchs.of_flow_on || switchs.gps_on  ))
//		{
//			program_ctrl.state_ok = 1;
//		}
//	switch(program_ctrl.cmd_state[0])
//	{
//		case (0x01)://起飞		
//	//记录历史值
//	program_ctrl.cmd_state[1] = program_ctrl.cmd_state[0];
//	
//	//数据处理坐标转换等,以解锁时候机头指向为参考
//	if(flag.unlock_sta !=0)
//	{
//		//参考方向转世界坐标（本飞控为地理坐标）
//		h2w_2d_trans(program_ctrl.vel_cmps_ref,program_ctrl.ref_dir,program_ctrl.vel_cmps_w);
//		//世界坐标（本飞控为地理坐标）转水平航向坐标。
//		w2h_2d_trans(program_ctrl.vel_cmps_w,imu_data.hx_vec,program_ctrl.vel_cmps_h);
//		//水平方向变化，Z不变
//		program_ctrl.vel_cmps_h[Z] = program_ctrl.vel_cmps_w[Z] = program_ctrl.vel_cmps_ref[Z];
//	}
//	else
//	{
//		//记录机头指向为参考方向
//		program_ctrl.ref_dir[X] = imu_data.hx_vec[X];
//		program_ctrl.ref_dir[Y] = imu_data.hx_vec[Y];
//	}		
		
	ANO_OFDF_Task(20);

//*功能说明: 匿名科创光流解耦合与融合任务
//	OF_State();	//
//	ANO_OF_Decouple(&dT_ms);	//
//	ANO_OF_Fusion(&dT_ms,(s32)RELATIVE_HEIGHT_CM);

	Ano_UWB_Data_Calcu_Task(20);
	/*位置速度环控制*/
	Loc_1level_Ctrl(20,CH_N);
	
//	//仅有UWB(暂无)
//	if(switchs.uwb_on && (!switchs.of_flow_on) && (!switchs.gps_on))	
//	//仅有光流和UWB
//	else if(switchs.uwb_on && switchs.of_flow_on && (!switchs.gps_on))
//	//仅有光流
//	else if(switchs.of_flow_on && (!switchs.gps_on))
//	//仅有GPS
//	else if (switchs.gps_on)
//	else
//	{
//		mode_f[1] = 255;
//		if(mode_f[1] != mode_f[0])
//		{
//			Loc_1level_PID_Init();
//			mode_f[0] = mode_f[1];
//		}
//		////用期望速度转为角度（期望角度）
//		loc_ctrl_1.out[X] = (float)MAX_ANGLE/MAX_SPEED *fs.speed_set_h[X] ;
//		loc_ctrl_1.out[Y] = (float)MAX_ANGLE/MAX_SPEED *fs.speed_set_h[Y] ;
//	}

	
	/*OPMV检测是否掉线*/
	OpenMV_Offline_Check(20);
	/*OPMV色块追踪数据处理任务*/
	ANO_CBTracking_Task(20);
	/*OPMV寻线数据处理任务*/
	ANO_LTracking_Task(20);
	/*OPMV控制任务*/
	ANO_OPMV_Ctrl_Task(20);
}


static void Loop_Task_9(u32 dT_us)	//50ms执行一次
{
	//
	/*电压相关任务*/
	Power_UpdateTask(50);
	//恒温控制（不能直接注释掉，否则开机过不了校准）
	Thermostatic_Ctrl_Task(50);
	//	/*延时存储任务*/
	Ano_Parame_Write_task(50);
}


//////////////////////////
//调度器程序
//////////////////////////

typedef struct
{
	void(*task_func)(u32 dT_us);
//	u16 rate_hz;
	u32 interval_ticks;
	u32 last_run;
}sched_task_t;

//系统任务配置，创建不同执行频率的“线程”
static sched_task_t sched_tasks[] = 
{
	//任务n,    周期us,   上次时间us
	{Loop_Task_1 ,  2000,  0 },
	{Loop_Task_2 ,  6000,  0 },
//	{Loop_Task_2 ,  2500,  0 },
//	{Loop_Task_3 ,  2500,  0 },
//	{Loop_Task_4 ,  2500,  0 },
	{Loop_Task_5 ,  11000,  0 },
//	{Loop_Task_6 ,  9090,  0 },
//	{Loop_Task_7 ,  9090,  0 },
	{Loop_Task_8 , 20000,  0 },
	{Loop_Task_9 , 50000,  0 },
//	{Loop_Task_10,100000,  0 },
};

//根据数组长度，判断线程数量
#define TASK_NUM (sizeof(sched_tasks)/sizeof(sched_task_t))

/*用的轮循的方式，只是用for循环，和用if分别判断时间点是一样的*/

u8 Main_Task(void)
{
	uint8_t index = 0;
	
	//查询1ms任务是否需要执行
	if(lt0_run_flag!=0)
	{
		//
		lt0_run_flag--;
		Loop_Task_0();
	}
	//循环判断其他所有线程任务，是否应该执行
	uint32_t time_now,delta_time_us;
	for(index=0;index < TASK_NUM;index++)
	{
		//获取系统当前时间，单位US
		 time_now = GetSysRunTimeUs();//SysTick_GetTick();
		//SysTick 溢出时间预计30多天
		//进行判断，如果当前时间减去上一次执行的时间，大于等于该线程的执行周期，则执行线程
		if(time_now - sched_tasks[index].last_run >= sched_tasks[index].interval_ticks)
		{
			delta_time_us = (u32)(time_now - sched_tasks[index].last_run);

			//更新线程的执行时间，用于下一次判断
			sched_tasks[index].last_run = time_now;
			//执行线程函数，使用的是函数指针
			sched_tasks[index].task_func(delta_time_us);

		}	 
	}
	
	return 0;
}

void Main_Task_Me(void)
{
	if(Icm_run_1ms_flag>=1)
	{
	  Icm_run_1ms_flag = 0;
		Loop_Task_0();
	}
	if(Icm_run_2ms_flag>=2)
	{
	  Icm_run_2ms_flag = 0;
		Loop_Task_1(0);
	}
	if(Icm_run_6ms_flag>=6)
	{
	  Icm_run_6ms_flag = 0;
		Loop_Task_2(0);
	}	
	if(Icm_run_11ms_flag>=11)
	{
	  Icm_run_11ms_flag = 0;
		Loop_Task_5(0);
	}	
	if(Icm_run_20ms_flag>=20)
	{
	  Icm_run_20ms_flag = 0;
		Loop_Task_8(0);
	}
	if(Icm_run_50ms_flag>=50)
	{
	  Icm_run_50ms_flag = 0;
		Loop_Task_9(0);
	}
//	return 0;
}
//  Icm_run_2ms_flag++;
//  Icm_run_6ms_flag++;
//  Icm_run_11ms_flag++;
//  Icm_run_20ms_flag++;
//  Icm_run_50ms_flag++;		

/*
开机静止前	白色快闪	开机后默认状态，飞机正常初始化完毕，并静止后（尽量水平，但不必须），进入正常状态
正常运行提示	短闪+长间隔	飞控正常运行，灯光提示为模式提示+模块提示+长间隔
未解锁状态：模式提示为白色短闪，闪烁次数1-3，分别代表飞行模式1、2、3，分别为自稳，定点，返航
解锁状态：模式提示为绿色短闪，闪烁次数1-3，分别代表飞行模式1、2、3
GPS模块定位正常：模块提示为蓝色单闪
光流模块工作正常：模块提示为紫色单闪
示例：白-白-蓝-长间隔：表示模式2，未解锁，GPS定位正常
绿-绿-紫-长间隔：表示模式2，光流正常
罗盘校准步骤1	黄色快闪	罗盘校准第一步提示，请将飞机放平，自动进入步骤2
罗盘校准步骤2	绿色呼吸	水平旋转提示，绿色呼吸期间，飞机水平端在胸前，人原地顺时针转360度，若过程出错，比如水平倾斜太大，会返回步骤1
罗盘校准步骤3	紫色快闪	水平旋转完成标志，此时将飞机机头朝向天空，自动进入步骤4
罗盘校准步骤4	蓝色呼吸	直旋转提示，蓝色呼吸期间，飞机机头朝上端在胸前，人原地逆时针转360度，若过程出错，比如没有保持机身垂直，会返回步骤3
罗盘校准完毕	红色/绿色	常亮2秒，红色表示校准失败，绿色标识校准成功
数据保存中	绿色	在数据存储过程中，绿色常亮
传感器故障	红色短闪+长间隔	20602：快闪2次，8975：快闪3次，spl06：快闪4次
低压报警	红色短闪+短间隔	高频红色闪烁，表示电压低于报警电压
失控	红色呼吸	遥控接收机异常，飞机进入失控状态


*/

	

