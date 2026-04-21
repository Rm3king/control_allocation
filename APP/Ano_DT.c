#include "Ano_DT.h"
#include "Bsp_Uart.h"
#include "DUT_RC.h"
#include "DUT_Sensor_Basic.h"
#include "DUT_Data.h"
#include "DUT_IMU.h"
#include "Drv_icm20602.h"
#include "Data_Mag.h"
#include "Motor.h"
#include "APP_FlightCtrl.h"
#include "Bsp_Usb.h"
#include "Loc_Ctrl.h"
#include "Alt_Ctrl.h"
#include "Att_Ctrl.h"
#include "Bsp_UART.h"
#include "DUT_Icm.h"
#include "APP_Power.h"
#include "Obs_Att.h"
#include "Obs_Loc.h"

//设定期望偏航角速度
extern float set_att_rad_vel_yaw; 

extern float alpha_r; //倾转角度		
extern float alpha_l;

extern _obs_t obs_T;
extern _output_t_b  Out_T_b;//输出三轴转矩body
//姿态控制处理
extern _input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算In_Att.yaw_d

extern float obs_att_vel_rol;//角速度观测值
extern float obs_att_vel_pit;
extern float obs_att_vel_yaw;//

extern float obs_att_rol;//角度观测值
extern float obs_att_pit;
extern float obs_att_yaw;//



/*无人机期望角速度 rad*/
extern float desired_att_rad_vel_rol;		
extern float desired_att_rad_vel_pit;	
extern float desired_att_rad_vel_yaw;	

extern OF_Data_2 OF_data;
extern _imu_st imu_data;

//无人机姿态 rad	
extern float att_rad_rol;	
extern float att_rad_pit;	
extern float att_rad_yaw;  
//无人机角速度 rad
extern float att_rad_vel_rol;		
extern float att_rad_vel_pit;		
extern float att_rad_vel_yaw;  
/////////////////////////////////////////////////////////////////////////////////////
//数据拆分宏定义，在发送大于1字节的数据类型时，比如int16、float等，需要把数据拆分成单独字节进行发送
#define BYTE0(dwTemp)       ( *( (char *)(&dwTemp)		) )
#define BYTE1(dwTemp)       ( *( (char *)(&dwTemp) + 1) )
#define BYTE2(dwTemp)       ( *( (char *)(&dwTemp) + 2) )
#define BYTE3(dwTemp)       ( *( (char *)(&dwTemp) + 3) )

#define MYHWADDR	0x05
#define SWJADDR		0xAF
#define MOTORSNUM 4
#define PARNUM		100
s32 ParValList[100];		//参数列表

dt_flag_t f;					//需要发送数据的标志
u8 data_to_send[50];	//发送数据缓存
u8 checkdata_to_send,checksum_to_send;

/////////////////////////////////////////////////////////////////////////////////////
//Send_Data函数是协议中所有发送数据功能使用到的发送函数
//移植时，用户应根据自身应用的情况，根据使用的通信方式，实现此函数

#define ANO_DT_USE_USART0

void ANO_DT_Send_Data(u8 *dataToSend , u8 length)
{
#ifdef ANO_DT_USE_USB
	AnoUsbCdcSend( dataToSend , length );;//USB数据发送
#endif
	
#ifdef ANO_DT_USE_USART0
	Drv_Uart0SendBuf(data_to_send, length);
#endif
}

/////////////////////////////////////////////////////////////////////////////////////
//Data_Exchange函数处理各种数据发送请求，比如想实现每5ms发送一次传感器数据至上位机，即在此函数内实现
//此函数应由用户每1ms调用一次	
extern float ultra_dis_lpf;
void ANO_DT_Data_Exchange(void)
{
	static u16 cnt = 0;
	static u16 senser_cnt 	= 10;
	static u16 senser2_cnt 	= 50;
	static u16 user_cnt 	= 10;
	static u16 status_cnt 	= 15;
	static u16 rcdata_cnt 	= 20;
	static u16 motopwm_cnt	= 20;
	static u16 power_cnt	= 50;
	static u16 speed_cnt   	= 50;
	static u16 sensorsta_cnt = 500;
	static u16 omv_cnt = 100;
	static u16 location_cnt = 500;
	static u8	flag_send_omv = 0;

		
	if((cnt % senser_cnt) == (senser_cnt-1))
		f.send_senser = 1;

	if((cnt % senser2_cnt) == (senser2_cnt-1))
		f.send_senser2 = 1;	

	if((cnt % user_cnt) == (user_cnt-2))
		f.send_user = 1;
	
	if((cnt % status_cnt) == (status_cnt-1))
		f.send_status = 1;	
	
	if((cnt % rcdata_cnt) == (rcdata_cnt-1))
		f.send_rcdata = 1;	
	
	if((cnt % motopwm_cnt) == (motopwm_cnt-2))
		f.send_motopwm = 1;	
	
	if((cnt % power_cnt) == (power_cnt-2))
		f.send_power = 1;		
	
	if((cnt % speed_cnt) == (speed_cnt-3))
		f.send_speed = 1;		
	
	if((cnt % sensorsta_cnt) == (sensorsta_cnt-2))
	{
		f.send_sensorsta = 1;		
	}	
	
	if((cnt % omv_cnt) == (omv_cnt-2))
	{
		flag_send_omv = 1;		
	}	
	
	if((cnt % location_cnt) == (location_cnt-3))
	{
		f.send_location = 1;		
	}
	
	if(++cnt>1000) cnt = 0;
/////////////////////////////////////////////////////////////////////////////////////
	if(f.send_version)
	{
		f.send_version = 0;
		ANO_DT_Send_Version(4,300,100,400,0);
	}
	else if(f.paraToSend < 0xffff)
	{
		ANO_DT_SendParame(f.paraToSend);
		f.paraToSend = 0xffff;
	}
///////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_status)
	{
		f.send_status = 0;
		_imu_st *imu_data = Get_IMU_Data();
		ANO_DT_Send_Status(imu_data->rol,imu_data->pit,imu_data->yaw,Get_Wcz_Spe_or_Hei(height)->out,(Get_Flight_Mode()+1),Get_LockStatus()!=1);	
	}	
///////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_speed)
	{
		f.send_speed = 0;
		//_loc_ctrl_st *loc_ctrl_1=Get_Loc1_Ctrl_Value();
		//_alt_ctrl_st *alt_ctrl_1=Get_Alt_1level_Ctrl_Data();
//		ANO_DT_Send_Speed(Get_Loc1_Data(Y)->feedback,Get_Loc1_Data(X)->feedback,Get_Alt1_Data()->feedback);
	}
///////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_user)
	{
		f.send_user = 0;
		ANO_DT_Send_User();
	}
///////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_senser)
	{
		f.send_senser = 0;
		ANO_DT_Send_Senser(Get_IMU_Dat(ICM_ACC, X) ,Get_IMU_Dat(ICM_ACC, Y),Get_IMU_Dat(ICM_ACC, Z),Get_IMU_Dat(ICM_GYR, X),Get_IMU_Dat(ICM_GYR, Y),Get_IMU_Dat(ICM_GYR, Z),Get_MAG_Prepare_Dat(X),Get_MAG_Prepare_Dat(Y),Get_MAG_Prepare_Dat(Z));
	}	
/////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_senser2)
	{
		f.send_senser2 = 0;
		ANO_DT_Send_Senser2(Get_baro_height(),Get_ref_tof_height(),Get_ICM_Tempreature_C()*10);//原始数据
	}	
/////////////////////////////////////////////////////////////////////////////////////
/*	else if(flag_send_omv)
	{
		flag_send_omv = 0;
		if(f.send_omv_ct)
		{
			f.send_omv_ct = 0;
			ANO_DT_SendOmvCt(opmv.cb.color_flag,opmv.cb.sta,opmv.cb.pos_x,opmv.cb.pos_y,opmv.cb.dT_ms);
		}
		else if(f.send_omv_lt)
		{
			f.send_omv_lt = 0;
			ANO_DT_SendOmvLt(opmv.lt.sta, opmv.lt.angle, opmv.lt.deviation, opmv.lt.p_flag, opmv.lt.pos_x, opmv.lt.pos_y, opmv.lt.dT_ms);
		}
	}*/
/////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_rcdata)
	{
		f.send_rcdata = 0;
		s16 CH_GCS[CH_NUM];
		
		for(u8 i=0;i<CH_NUM;i++)
		{
			if((Get_RC_chn_en_bit() & (1<<i)))//(Rc_Pwm_In[i]!=0 || Rc_Ppm_In[i] !=0  )//该通道有值
			{
				CH_GCS[i] = Get_APP_RC_CH()[i] + 1500;
			}
			else
			{
				CH_GCS[i] = 0;
			}
		}
		ANO_DT_Send_RCData(CH_GCS[2],CH_GCS[3],CH_GCS[0],CH_GCS[1],CH_GCS[4],CH_GCS[5],CH_GCS[6],CH_GCS[7],0,0);
	}	
/////////////////////////////////////////////////////////////////////////////////////	
	else if(f.send_motopwm)
	{
		f.send_motopwm = 0;
//#if MOTORSNUM == 8
//		ANO_DT_Send_MotoPWM(motor[0],motor[1],motor[2],motor[3],motor[4],motor[5],motor[6],motor[7]);
//#elif MOTORSNUM == 6
//		ANO_DT_Send_MotoPWM(motor[0],motor[1],motor[2],motor[3],motor[4],motor[5],0,0);
//#elif MOTORSNUM == 4
//		ANO_DT_Send_MotoPWM(Get_Motor_CN(0),Get_Motor_CN(1),Get_Motor_CN(2),Get_Motor_CN(3),0,0,0,0);
//#else
		
//#endif
		ANO_DT_Send_MotoPWM(Get_Motor_CN(0),Get_Motor_CN(1),Get_Motor_CN(2),Get_Motor_CN(3),Get_Motor_CN(4),Get_Motor_CN(5),Get_Motor_CN(6),0);
	}	
/////////////////////////////////////////////////////////////////////////////////////
	else if(f.send_power)
	{
		f.send_power = 0;
		ANO_DT_Send_Power(Get_Plane_Votage()*100,0);
	}
	else if(f.send_sensorsta)
	{
		f.send_sensorsta = 0;
		ANO_DT_SendSensorSta(Get_OF_ON() ,Get_GPS_State(),Get_OPENMV_State(),Get_UWB_State(),(Get_TOF_Valid() || Get_Ano_TOF_Valid()));/*存疑*/
	}
	else if(f.send_location)
	{
		f.send_location = 0;
		//ANO_DT_Send_Location(Get_GPS_State(), Get_GPS_Info()->satellite_num,(s32)Get_GPS_Info()->longitude,(s32)Get_GPS_Info()->latitude,123,456);
		
	}
	else if(f.send_vef)
	{
		ANO_DT_Send_VER();
		f.send_vef = 0;
	}
/////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////
	ANO_DT_Data_Receive_Anl_Task();
/////////////////////////////////////////////////////////////////////////////////////
//	Usb_Hid_Send();					
/////////////////////////////////////////////////////////////////////////////////////
}



/////////////////////////////////////////////////////////////////////////////////////
//Data_Receive_Prepare函数是协议预解析，根据协议的格式，将收到的数据进行一次格式性解析，格式正确的话再进行数据解析
//移植时，此函数应由用户根据自身使用的通信方式自行调用，比如串口每收到一字节数据，则调用此函数一次
//此函数解析出符合格式的数据帧后，会自行调用数据解析函数
static u8 DT_RxBuffer[100],DT_data_cnt = 0,ano_dt_data_ok;
static u8 DT_RxBuffer_USB[100],DT_data_cnt_USB = 0,ano_dt_data_ok_USB;
void ANO_DT_Data_Receive_Prepare(u8 data)
{
	static u8 _data_len = 0;
	static u8 state = 0;
	
	if(state==0&&data==0xAA)	//帧头0xAA
	{
		state=1;
		DT_RxBuffer[0]=data;
	}
	else if(state==1&&data==0xAF)	//数据源，0xAF表示数据来自上位机
	{
		state=2;
		DT_RxBuffer[1]=data;
	}
	else if(state==2)		//数据目的地
	{
		state=3;
		DT_RxBuffer[2]=data;
	}
	else if(state==3)		//功能字
	{
		state=4;
		DT_RxBuffer[3]=data;
	}
	else if(state==4)		//数据长度
	{
		state = 5;
		DT_RxBuffer[4]=data;
		_data_len = data;
		DT_data_cnt = 0;
	}
	else if(state==5&&_data_len>0&&_data_len<80)
	{
		_data_len--;
		DT_RxBuffer[5+DT_data_cnt++]=data;
		if(_data_len==0)
			state = 6;
	}
	else if(state==6)
	{
		state = 0;
		DT_RxBuffer[5+DT_data_cnt]=data;
		ano_dt_data_ok = 1;//ANO_DT_Data_Receive_Anl(DT_RxBuffer,DT_data_cnt+5);
	}
	else
		state = 0;
}
void ANO_DT_Data_Receive_Prepare_USB(u8 data)
{
	static u8 _data_len = 0;
	static u8 state = 0;
	
	if(state==0&&data==0xAA)	//帧头0xAA
	{
		state=1;
		DT_RxBuffer_USB[0]=data;
	}
	else if(state==1&&data==0xAF)	//数据源，0xAF表示数据来自上位机
	{
		state=2;
		DT_RxBuffer_USB[1]=data;
	}
	else if(state==2)		//数据目的地
	{
		state=3;
		DT_RxBuffer_USB[2]=data;
	}
	else if(state==3)		//功能字
	{
		state=4;
		DT_RxBuffer_USB[3]=data;
	}
	else if(state==4)		//数据长度
	{
		state = 5;
		DT_RxBuffer_USB[4]=data;
		_data_len = data;
		DT_data_cnt_USB = 0;
	}
	else if(state==5&&_data_len>0)
	{
		_data_len--;
		DT_RxBuffer_USB[5+DT_data_cnt_USB++]=data;
		if(_data_len==0)
			state = 6;
	}
	else if(state==6)
	{
		state = 0;
		DT_RxBuffer_USB[5+DT_data_cnt_USB]=data;
		ano_dt_data_ok_USB = 1;
	}
	else
		state = 0;
}
void ANO_DT_Data_Receive_Anl_Task()
{
	static u8 usbdatarxbuf[100];
	
	if(ano_dt_data_ok)
	{
		ANO_DT_Data_Receive_Anl(DT_RxBuffer,DT_data_cnt+6);
		ano_dt_data_ok = 0;
	}
	u8 len = Tm4c_UsbCdcRead(usbdatarxbuf,100);
	if(len)
	{
		for(u8 i=0; i<len; i++)
			ANO_DT_Data_Receive_Prepare_USB(usbdatarxbuf[i]);
	}
	if(ano_dt_data_ok_USB)
	{
		ANO_DT_Data_Receive_Anl(DT_RxBuffer_USB,DT_data_cnt_USB+6);
		ano_dt_data_ok_USB = 0;
	}
}

/////////////////////////////////////////////////////////////////////////////////////
//Data_Receive_Anl函数是协议数据解析函数，函数参数是符合协议格式的一个数据帧，该函数会首先对协议数据进行校验
//校验通过后对数据进行解析，实现相应功能
//此函数可以不用用户自行调用，由函数Data_Receive_Prepare自动调用
u16 flash_save_en_cnt = 0;
void ANO_DT_Data_Receive_Anl(u8 *data_buf,u8 num)
{
	u8 sum = 0;
	for(u8 i=0;i<(num-1);i++)
		sum += *(data_buf+i);
	if(!(sum==*(data_buf+num-1)))		return;		//判断sum
	if(!(*(data_buf)==0xAA && *(data_buf+1)==0xAF))		return;		//判断帧头
	
	if(*(data_buf+2)==MYHWADDR)
	{
		if(*(data_buf+3)==0XE0)			//命令E0
		{
			switch(*(data_buf+5))		//FUN
			{
				case 0x01:
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0x01)
						ACC_Offset_CALI();//sensor.acc_CALIBRATE = 1;
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0x02)
						GYRO_Offset_CALI();//sensor.gyr_CALIBRATE = 1;
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0x04)
						MAG_Offset_CALI();//mag.mag_CALIBRATE = 1;
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0xB0)//读取版本信息
						f.send_version = 1;
					break;
				case 0x02:
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0xAA)	//恢复默认PID
					{
						PID_Rest();
						All_PID_Init();
						data_save();
					}
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0xAB)	//恢复默认参数
					{
						Parame_Reset();
						data_save();
					}
					if(*(data_buf+6)==0x00 && *(data_buf+7)==0xAF)	//恢复所有参数
					{
						PID_Rest();
						All_PID_Init();
						Parame_Reset();
						data_save();
					}
					break;
				case 0xE1:
					f.paraToSend = (u16)(*(data_buf+6)<<8)|*(data_buf+7);	//读取参数
					break;
				case 0x10://用户指令·操作飞机
//					FlyCtrlDataAnl(data_buf+5);
					break;
				case 0x11:
					break;
				default:
					break;
			}
			ANO_DT_SendCmd(SWJADDR,*(data_buf+5),(u16)(*(data_buf+6)<<8)|*(data_buf+7),(u16)(*(data_buf+8)<<8)|*(data_buf+9),(u16)(*(data_buf+10)<<8)|*(data_buf+11),(u16)(*(data_buf+12)<<8)|*(data_buf+13),(u16)(*(data_buf+14)<<8)|*(data_buf+15));
		}
		else if(*(data_buf+3)==0XE1)	//设置参数
		{
			u16 _paraNum = (u16)(*(data_buf+5)<<8)|*(data_buf+6);
			s32 _paraVal = (s32)(((*(data_buf+7))<<24) + ((*(data_buf+8))<<16) + ((*(data_buf+9))<<8) + (*(data_buf+10)));
			ANO_DT_GetParame(_paraNum,_paraVal);
		}
	}
}

void ANO_DT_SendCmd(u8 dest, u8 fun, u16 cmd1, u16 cmd2, u16 cmd3, u16 cmd4, u16 cmd5)
{
	u8 _cnt=0;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=dest;
	data_to_send[_cnt++]=0xE0;
	data_to_send[_cnt++]=0;
	data_to_send[_cnt++]=fun;
	data_to_send[_cnt++]=BYTE1(cmd1);
	data_to_send[_cnt++]=BYTE0(cmd1);
	data_to_send[_cnt++]=BYTE1(cmd2);
	data_to_send[_cnt++]=BYTE0(cmd2);
	data_to_send[_cnt++]=BYTE1(cmd3);
	data_to_send[_cnt++]=BYTE0(cmd3);
	data_to_send[_cnt++]=BYTE1(cmd4);
	data_to_send[_cnt++]=BYTE0(cmd4);
	data_to_send[_cnt++]=BYTE1(cmd5);
	data_to_send[_cnt++]=BYTE0(cmd5);
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;

	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_SendParame(u16 num)
{
	u8 _cnt=0;
	int32_t data;
	if(num > PARNUM)
		return;
	ANO_DT_ParUsedToParList();
	data = ParValList[num];
	data_to_send[_cnt++]=0xAA;//0xAA为帧头
	data_to_send[_cnt++]=MYHWADDR;//0x05为数据发送源，具体请参考匿名协议，本字节用户可以随意更改
	data_to_send[_cnt++]=SWJADDR;//0xAF为数据目的地，AF表示上位机，具体请参考匿名协议
	data_to_send[_cnt++]=0xE1;//0xF1，表示本帧为F1用户自定义帧，对应高级收码的F1功能帧 F1-FA
	data_to_send[_cnt++]=0;//本字节表示数据长度，这里先=0，函数最后再赋值，这样就不用人工计算长度了
	//data_to_send[_cnt++]=9;
	data_to_send[_cnt++]=BYTE1(num);
	data_to_send[_cnt++]=BYTE0(num);
	data_to_send[_cnt++]=BYTE3(data);
	data_to_send[_cnt++]=BYTE2(data);
	data_to_send[_cnt++]=BYTE1(data);
	data_to_send[_cnt++]=BYTE0(data);
	
	data_to_send[4] = _cnt-5;//_cnt用来计算数据长度，减5为减去帧开头5个非数据字节
	
	u8 sum = 0;//以下为计算sum校验字节，从0xAA也就是首字节，一直到sum字节前一字节
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;//将sum校验数据放置最后一字节

	ANO_DT_Send_Data(data_to_send, _cnt);//调用发送数据函数
}
void ANO_DT_GetParame(u16 num,s32 data)
{
	if(num > PARNUM)
		return;
	ParValList[num] = data;
	ANO_DT_ParListToParUsed();
	f.paraToSend = num;	//将接收到的参数发回上位机进行双向验证
	data_save();
}

void ANO_DT_ParListToParUsed(void)
{
	Para.set.pid_att_1level[ROL][MKP] = (float) ParValList[PAR_PID_1_P] / 100;
	Para.set.pid_att_1level[ROL][MKI] = (float) ParValList[PAR_PID_1_I] / 100;
	Para.set.pid_att_1level[ROL][MKD] = (float) ParValList[PAR_PID_1_D] / 100;
	Para.set.pid_att_1level[PIT][MKP] = (float) ParValList[PAR_PID_2_P] / 100;
	Para.set.pid_att_1level[PIT][MKI] = (float) ParValList[PAR_PID_2_I] / 100;
	Para.set.pid_att_1level[PIT][MKD] = (float) ParValList[PAR_PID_2_D] / 100;
	Para.set.pid_att_1level[YAW][MKP] = (float) ParValList[PAR_PID_3_P] / 100;
	Para.set.pid_att_1level[YAW][MKI] = (float) ParValList[PAR_PID_3_I] / 100;
	Para.set.pid_att_1level[YAW][MKD] = (float) ParValList[PAR_PID_3_D] / 100;
	
	Para.set.pid_att_2level[ROL][MKP] = (float) ParValList[PAR_PID_4_P] / 100;
	Para.set.pid_att_2level[ROL][MKI] = (float) ParValList[PAR_PID_4_I] / 100;
	Para.set.pid_att_2level[ROL][MKD] = (float) ParValList[PAR_PID_4_D] / 100;
	Para.set.pid_att_2level[PIT][MKP] = (float) ParValList[PAR_PID_5_P] / 100;
	Para.set.pid_att_2level[PIT][MKI] = (float) ParValList[PAR_PID_5_I] / 100;
	Para.set.pid_att_2level[PIT][MKD] = (float) ParValList[PAR_PID_5_D] / 100;
	Para.set.pid_att_2level[YAW][MKP] = (float) ParValList[PAR_PID_6_P] / 100;
	Para.set.pid_att_2level[YAW][MKI] = (float) ParValList[PAR_PID_6_I] / 100;
	Para.set.pid_att_2level[YAW][MKD] = (float) ParValList[PAR_PID_6_D] / 100;
	
	Para.set.pid_alt_1level[MKP] = (float) ParValList[PAR_PID_7_P] / 100;
	Para.set.pid_alt_1level[MKI] = (float) ParValList[PAR_PID_7_I] / 100;
	Para.set.pid_alt_1level[MKD] = (float) ParValList[PAR_PID_7_D] / 100;
	Para.set.pid_alt_2level[MKP] = (float) ParValList[PAR_PID_8_P] / 100;
	Para.set.pid_alt_2level[MKI] = (float) ParValList[PAR_PID_8_I] / 100;
	Para.set.pid_alt_2level[MKD] = (float) ParValList[PAR_PID_8_D] / 100;
	Para.set.pid_loc_1level[MKP] = (float) ParValList[PAR_PID_9_P] / 100; 
	Para.set.pid_loc_1level[MKI] = (float) ParValList[PAR_PID_9_I] / 100; 
	Para.set.pid_loc_1level[MKD] = (float) ParValList[PAR_PID_9_D] / 100; 
	
	
	Para.set.pid_loc_2level[MKP] = (float) ParValList[PAR_PID_10_P] / 100; 
	Para.set.pid_loc_2level[MKI] = (float) ParValList[PAR_PID_10_I] / 100; 
	Para.set.pid_loc_2level[MKD] = (float) ParValList[PAR_PID_10_D] / 100; 
	Para.set.pid_gps_loc_1level[MKP] = (float) ParValList[PAR_PID_11_P] / 100; 
	Para.set.pid_gps_loc_1level[MKI] = (float) ParValList[PAR_PID_11_I] / 100; 
	Para.set.pid_gps_loc_1level[MKD] = (float) ParValList[PAR_PID_11_D] / 100; 
	Para.set.pid_gps_loc_2level[MKP] = (float) ParValList[PAR_PID_12_P] / 100; 
	Para.set.pid_gps_loc_2level[MKI] = (float) ParValList[PAR_PID_12_I] / 100; 
	Para.set.pid_gps_loc_2level[MKD] = (float) ParValList[PAR_PID_12_D] / 100; 
	
//	att_KP 	= (float) ParValList[PAR_PID_13_P]/1000;
//	att_KI 	= (float) ParValList[PAR_PID_13_I]/1000;
//	att_KD 	= (float) ParValList[PAR_PID_13_D]/1000;
//	att_yaw_KP 	= (float) ParValList[PAR_PID_14_P]/1000;
//	att_yaw_KI 	= (float) ParValList[PAR_PID_14_I]/1000;
//	att_yaw_KD 	= (float) ParValList[PAR_PID_14_D]/1000;

//	dxy_KP  = (float) ParValList[PAR_PID_15_P]/1000;
//	dxy_KI  = (float) ParValList[PAR_PID_15_I]/1000;
//	dxy_KD  = (float) ParValList[PAR_PID_15_D]/1000;
//	dz_KP  = (float) ParValList[PAR_PID_16_P]/1000;
//	dz_KI  = (float) ParValList[PAR_PID_16_I]/1000;
//	dz_KD  = (float) ParValList[PAR_PID_16_D]/1000;	
	
//	L1_loc  = (float) ParValList[PAR_PID_17_P]/1000;
//	L2_loc  = (float) ParValList[PAR_PID_17_I]/1000;
//	L3_loc  = (float) ParValList[PAR_PID_17_D]/1000;
//	L1_att  = (float) ParValList[PAR_PID_17_P]/1000;
//	L2_att  = (float) ParValList[PAR_PID_17_I]/1000;
//	L3_att  = (float) ParValList[PAR_PID_17_D]/1000;		

	
	if(ParValList[PAR_RCINMODE] == 0)
		Para.set.pwmInMode = PWM;
	else if(ParValList[PAR_RCINMODE] == 1)
		Para.set.pwmInMode = PPM;
	else
		Para.set.pwmInMode = SBUS;
	
	Para.set.warn_power_voltage = (float) ParValList[PAR_LVWARN] / 10;
	Para.set.return_home_power_voltage = (float) ParValList[PAR_LVRETN] / 10;
	Para.set.lowest_power_voltage = (float) ParValList[PAR_LVDOWN] / 10;
	
	Para.set.auto_take_off_height = ParValList[PAR_TAKEOFFHIGH];//cm
	Para.set.auto_take_off_speed = ParValList[PAR_TAKEOFFSPEED];//cm/s
	Para.set.auto_landing_speed = ParValList[PAR_LANDSPEED];//cm/s
	Para.set.idle_speed_pwm	 = ParValList[PAR_UNLOCKPWM];
	
	if(ParValList[PAR_HEATSWITCH] == 0)
		Para.set.heatSwitch = 0;
	else
		Para.set.heatSwitch = 1;
}
void ANO_DT_ParUsedToParList(void)
{
	ParValList[PAR_PID_1_P] = Para.set.pid_att_1level[ROL][MKP] * 100;
	ParValList[PAR_PID_1_I] = Para.set.pid_att_1level[ROL][MKI] * 100;
	ParValList[PAR_PID_1_D] = Para.set.pid_att_1level[ROL][MKD] * 100;
	ParValList[PAR_PID_2_P] = Para.set.pid_att_1level[PIT][MKP] * 100;
	ParValList[PAR_PID_2_I] = Para.set.pid_att_1level[PIT][MKI] * 100;
	ParValList[PAR_PID_2_D] = Para.set.pid_att_1level[PIT][MKD] * 100;
	ParValList[PAR_PID_3_P] = Para.set.pid_att_1level[YAW][MKP] * 100;
	ParValList[PAR_PID_3_I] = Para.set.pid_att_1level[YAW][MKI] * 100;
	ParValList[PAR_PID_3_D] = Para.set.pid_att_1level[YAW][MKD] * 100;
	
	ParValList[PAR_PID_4_P] = Para.set.pid_att_2level[ROL][MKP] * 100;
	ParValList[PAR_PID_4_I] = Para.set.pid_att_2level[ROL][MKI] * 100;
	ParValList[PAR_PID_4_D] = Para.set.pid_att_2level[ROL][MKD] * 100;
	ParValList[PAR_PID_5_P] = Para.set.pid_att_2level[PIT][MKP] * 100;
	ParValList[PAR_PID_5_I] = Para.set.pid_att_2level[PIT][MKI] * 100;
	ParValList[PAR_PID_5_D] = Para.set.pid_att_2level[PIT][MKD] * 100;
	ParValList[PAR_PID_6_P] = Para.set.pid_att_2level[YAW][MKP] * 100;
	ParValList[PAR_PID_6_I] = Para.set.pid_att_2level[YAW][MKI] * 100;
	ParValList[PAR_PID_6_D] = Para.set.pid_att_2level[YAW][MKD] * 100;
	
	ParValList[PAR_PID_7_P] = Para.set.pid_alt_1level[MKP] * 100;
	ParValList[PAR_PID_7_I] = Para.set.pid_alt_1level[MKI] * 100;
	ParValList[PAR_PID_7_D] = Para.set.pid_alt_1level[MKD] * 100;
	ParValList[PAR_PID_8_P] = Para.set.pid_alt_2level[MKP] * 100;
	ParValList[PAR_PID_8_I] = Para.set.pid_alt_2level[MKI] * 100;
	ParValList[PAR_PID_8_D] = Para.set.pid_alt_2level[MKD] * 100;
	
	ParValList[PAR_PID_9_P] = Para.set.pid_loc_1level[MKP] * 100;
	ParValList[PAR_PID_9_I] = Para.set.pid_loc_1level[MKI] * 100;
	ParValList[PAR_PID_9_D] = Para.set.pid_loc_1level[MKD] * 100;
	ParValList[PAR_PID_10_P] = Para.set.pid_loc_2level[MKP] * 100;
	ParValList[PAR_PID_10_I] = Para.set.pid_loc_2level[MKI] * 100;
	ParValList[PAR_PID_10_D] = Para.set.pid_loc_2level[MKD] * 100;

	ParValList[PAR_PID_11_P] = Para.set.pid_gps_loc_1level[MKP] * 100;
	ParValList[PAR_PID_11_I] = Para.set.pid_gps_loc_1level[MKI] * 100;
	ParValList[PAR_PID_11_D] = Para.set.pid_gps_loc_1level[MKD] * 100;
	ParValList[PAR_PID_12_P] = Para.set.pid_gps_loc_2level[MKP] * 100;
	ParValList[PAR_PID_12_I] = Para.set.pid_gps_loc_2level[MKI] * 100;
	ParValList[PAR_PID_12_D] = Para.set.pid_gps_loc_2level[MKD] * 100;
	
//	ParValList[PAR_PID_13_P] = att_KP * 1000;
//	ParValList[PAR_PID_13_I] = att_KI * 1000;
//	ParValList[PAR_PID_13_D] = att_KD * 1000;
//	ParValList[PAR_PID_14_P] = att_yaw_KP * 1000;
//	ParValList[PAR_PID_14_I] = att_yaw_KI * 1000;
//	ParValList[PAR_PID_14_D] = att_yaw_KD * 1000;
//	
//	ParValList[PAR_PID_15_P] = dxy_KP * 1000;
//	ParValList[PAR_PID_15_I] = dxy_KI * 1000;
//	ParValList[PAR_PID_15_D] = dxy_KD * 1000;
//	ParValList[PAR_PID_16_P] = dz_KP * 1000;
//	ParValList[PAR_PID_16_I] = dz_KI * 1000;
//	ParValList[PAR_PID_16_D] = dz_KD * 1000;	
	
//	ParValList[PAR_PID_17_P] = L1_loc * 1000;
//	ParValList[PAR_PID_17_I] = L2_loc * 1000;
//	ParValList[PAR_PID_17_D] = L3_loc * 1000;
//	ParValList[PAR_PID_17_P] = L1_att * 1000;
//	ParValList[PAR_PID_17_I] = L2_att * 1000;
//	ParValList[PAR_PID_17_D] = L3_att * 1000;	

	if(Para.set.pwmInMode == PWM)
		ParValList[PAR_RCINMODE] = 0;
	else if(Para.set.pwmInMode == PPM)
		ParValList[PAR_RCINMODE] = 1;
	else
		ParValList[PAR_RCINMODE] = 2;

	ParValList[PAR_LVWARN] = Para.set.warn_power_voltage * 10;
	ParValList[PAR_LVRETN] = Para.set.return_home_power_voltage * 10;
	ParValList[PAR_LVDOWN] = Para.set.lowest_power_voltage * 10;
	
	ParValList[PAR_TAKEOFFHIGH] = Para.set.auto_take_off_height;
	ParValList[PAR_TAKEOFFSPEED] = Para.set.auto_take_off_speed;
	ParValList[PAR_LANDSPEED] = Para.set.auto_landing_speed;
	ParValList[PAR_UNLOCKPWM] = Para.set.idle_speed_pwm;
	
	if(Para.set.heatSwitch == 0)
		ParValList[PAR_HEATSWITCH] = 0;
	else
		ParValList[PAR_HEATSWITCH] = 1;
}

void ANO_DT_Send_VER(void)
{
	u8 temp[14];
	temp[0] = 0xAA;
	temp[1] = 0xAA;
	temp[2] = 0x00;
	temp[3] = 9;
	temp[4] = HW_TYPE;
	temp[5] = HW_VER/256;
	temp[6] = HW_VER%256;
	temp[7] = SOFT_VER/256;
	temp[8] = SOFT_VER%256;
	temp[9] = PT_VER/256;
	temp[10] = PT_VER%256;
	temp[11] = BL_VER/256;
	temp[12] = BL_VER%256;
	u8 check_sum = 0;
	for(u8 i=0;i<13;i++)
		check_sum += temp[i];
	temp[13] = check_sum;
	
	ANO_DT_Send_Data(temp,14);
}

void ANO_DT_Send_Version(u8 hardware_type, u16 hardware_ver,u16 software_ver,u16 protocol_ver,u16 bootloader_ver)
{
	u8 _cnt=0;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x00;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=hardware_type;
	data_to_send[_cnt++]=BYTE1(hardware_ver);
	data_to_send[_cnt++]=BYTE0(hardware_ver);
	data_to_send[_cnt++]=BYTE1(software_ver);
	data_to_send[_cnt++]=BYTE0(software_ver);
	data_to_send[_cnt++]=BYTE1(protocol_ver);
	data_to_send[_cnt++]=BYTE0(protocol_ver);
	data_to_send[_cnt++]=BYTE1(bootloader_ver);
	data_to_send[_cnt++]=BYTE0(bootloader_ver);
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
extern _fix_inte_filter_st wcz_spe_fus,wcz_hei_fus; 
void ANO_DT_Send_Speed(float x_s,float y_s,float z_s)
{
	u8 _cnt=0;
	s16 _temp;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x0B;
	data_to_send[_cnt++]=0;
	
	_temp = (int)(0.1f *x_s);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = (int)(0.1f *y_s);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = (int)(wcz_spe_fus.out * 0.01f);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);

}

void ANO_DT_Send_Location(u8 state,u8 sat_num,s32 lon,s32 lat,float back_home_angle,float back_home_dist)
{
	u8 _cnt=0;
	s16 _temp;
	s32 _temp2;
	u16 _temp3;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x04;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=state;
	data_to_send[_cnt++]=sat_num;
	
	_temp2 = lon;//经度
	data_to_send[_cnt++]=BYTE3(_temp2);
	data_to_send[_cnt++]=BYTE2(_temp2);	
	data_to_send[_cnt++]=BYTE1(_temp2);
	data_to_send[_cnt++]=BYTE0(_temp2);
	
	_temp2 = lat;//纬度
	data_to_send[_cnt++]=BYTE3(_temp2);
	data_to_send[_cnt++]=BYTE2(_temp2);	
	data_to_send[_cnt++]=BYTE1(_temp2);
	data_to_send[_cnt++]=BYTE0(_temp2);
	
	
	_temp = (s16)(10 *back_home_angle);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp3 = (u16)(back_home_dist);
	data_to_send[_cnt++]=BYTE1(_temp3);
	data_to_send[_cnt++]=BYTE0(_temp3);
	
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);

}


void ANO_DT_Send_Status(float angle_rol, float angle_pit, float angle_yaw, s32 alt, u8 fly_model, u8 armed)
{
	u8 _cnt=0;
	s16 _temp;
	s32 _temp2 = alt;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x01;
	data_to_send[_cnt++]=0;
	
	_temp = (int)(angle_rol*100);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = (int)(angle_pit*100);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = (int)(angle_yaw*100);
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	data_to_send[_cnt++]=BYTE3(_temp2);
	data_to_send[_cnt++]=BYTE2(_temp2);
	data_to_send[_cnt++]=BYTE1(_temp2);
	data_to_send[_cnt++]=BYTE0(_temp2);
	
	data_to_send[_cnt++] = fly_model;
	
	data_to_send[_cnt++] = armed;
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_Senser(s16 a_x,s16 a_y,s16 a_z,s16 g_x,s16 g_y,s16 g_z,s16 m_x,s16 m_y,s16 m_z)
{
	u8 _cnt=0;
	s16 _temp;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x02;
	data_to_send[_cnt++]=0;
	
	_temp = a_x;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = a_y;
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = a_z;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = g_x;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = g_y;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = g_z;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = m_x;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = m_y;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	_temp = m_z;	
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++] = sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_Senser2(s32 bar_alt,s32 csb_alt, s16 sensertmp)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x07;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=BYTE3(bar_alt);
	data_to_send[_cnt++]=BYTE2(bar_alt);
	data_to_send[_cnt++]=BYTE1(bar_alt);
	data_to_send[_cnt++]=BYTE0(bar_alt);

	data_to_send[_cnt++]=BYTE3(csb_alt);
	data_to_send[_cnt++]=BYTE2(csb_alt);
	data_to_send[_cnt++]=BYTE1(csb_alt);
	data_to_send[_cnt++]=BYTE0(csb_alt);
	
	data_to_send[_cnt++]=BYTE1(sensertmp);
	data_to_send[_cnt++]=BYTE0(sensertmp);
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	data_to_send[_cnt++] = sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_RCData(u16 thr,u16 yaw,u16 rol,u16 pit,u16 aux1,u16 aux2,u16 aux3,u16 aux4,u16 aux5,u16 aux6)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x03;
	data_to_send[_cnt++]=0;
	data_to_send[_cnt++]=BYTE1(thr);
	data_to_send[_cnt++]=BYTE0(thr);
	data_to_send[_cnt++]=BYTE1(yaw);
	data_to_send[_cnt++]=BYTE0(yaw);
	data_to_send[_cnt++]=BYTE1(rol);
	data_to_send[_cnt++]=BYTE0(rol);
	data_to_send[_cnt++]=BYTE1(pit);
	data_to_send[_cnt++]=BYTE0(pit);
	data_to_send[_cnt++]=BYTE1(aux1);
	data_to_send[_cnt++]=BYTE0(aux1);
	data_to_send[_cnt++]=BYTE1(aux2);
	data_to_send[_cnt++]=BYTE0(aux2);
	data_to_send[_cnt++]=BYTE1(aux3);
	data_to_send[_cnt++]=BYTE0(aux3);
	data_to_send[_cnt++]=BYTE1(aux4);
	data_to_send[_cnt++]=BYTE0(aux4);
	data_to_send[_cnt++]=BYTE1(aux5);
	data_to_send[_cnt++]=BYTE0(aux5);
	data_to_send[_cnt++]=BYTE1(aux6);
	data_to_send[_cnt++]=BYTE0(aux6);

	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_Power(u16 votage, u16 current)
{
	u8 _cnt=0;
	u16 temp;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x05;
	data_to_send[_cnt++]=0;
	
	temp = votage;
	data_to_send[_cnt++]=BYTE1(temp);
	data_to_send[_cnt++]=BYTE0(temp);
	temp = current;
	data_to_send[_cnt++]=BYTE1(temp);
	data_to_send[_cnt++]=BYTE0(temp);
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_Send_MotoPWM(u16 m_1,u16 m_2,u16 m_3,u16 m_4,u16 m_5,u16 m_6,u16 m_7,u16 m_8)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x06;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=BYTE1(m_1);
	data_to_send[_cnt++]=BYTE0(m_1);
	data_to_send[_cnt++]=BYTE1(m_2);
	data_to_send[_cnt++]=BYTE0(m_2);
	data_to_send[_cnt++]=BYTE1(m_3);
	data_to_send[_cnt++]=BYTE0(m_3);
	data_to_send[_cnt++]=BYTE1(m_4);
	data_to_send[_cnt++]=BYTE0(m_4);
	data_to_send[_cnt++]=BYTE1(m_5);
	data_to_send[_cnt++]=BYTE0(m_5);
	data_to_send[_cnt++]=BYTE1(m_6);
	data_to_send[_cnt++]=BYTE0(m_6);
	data_to_send[_cnt++]=BYTE1(m_7);
	data_to_send[_cnt++]=BYTE0(m_7);
	data_to_send[_cnt++]=BYTE1(m_8);
	data_to_send[_cnt++]=BYTE0(m_8);
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_SendString(const char *str)
{
	u8 _cnt=0;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0xA0;
	data_to_send[_cnt++]=0;
	u8 i = 0;
	while(*(str+i) != '\0')
	{
		data_to_send[_cnt++] = *(str+i++);
		if(_cnt > 50)
			break;
	}
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;

	ANO_DT_Send_Data(data_to_send, _cnt);
}
void ANO_DT_SendStrVal(const char *str, s32 val)
{
	u8 _cnt=0;
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0xA1;
	data_to_send[_cnt++]=0;
	data_to_send[_cnt++]=BYTE3(val);
	data_to_send[_cnt++]=BYTE2(val);
	data_to_send[_cnt++]=BYTE1(val);
	data_to_send[_cnt++]=BYTE0(val);
	u8 i = 0;
	while(*(str+i) != '\0')
	{
		data_to_send[_cnt++] = *(str+i++);
		if(_cnt > 50)
			break;
	}
	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;

	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_SendSensorSta(u8 of_sta,u8 gps_sta,u8 opmv_sta,u8 uwb_sta,u8 altadd_sta)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x08;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=of_sta;
	data_to_send[_cnt++]=gps_sta;
	data_to_send[_cnt++]=opmv_sta;
	data_to_send[_cnt++]=uwb_sta;
	data_to_send[_cnt++]=altadd_sta;


	
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_SendOmvCt(u8 color, u8 sta, s16 x, s16 y, u8 d_tim)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x41;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=color;
	data_to_send[_cnt++]=sta;
	data_to_send[_cnt++]=BYTE1(x);
	data_to_send[_cnt++]=BYTE0(x);
	data_to_send[_cnt++]=BYTE1(y);
	data_to_send[_cnt++]=BYTE0(y);
	data_to_send[_cnt++]=d_tim;

	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_SendOmvLt(u8 sta, s16 angle, s16 offset, u8 pflag, s16 x, s16 y, u8 d_tim)
{
	u8 _cnt=0;
	
	data_to_send[_cnt++]=0xAA;
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0x42;
	data_to_send[_cnt++]=0;
	
	data_to_send[_cnt++]=sta;
	data_to_send[_cnt++]=BYTE1(angle);
	data_to_send[_cnt++]=BYTE0(angle);
	data_to_send[_cnt++]=BYTE1(offset);
	data_to_send[_cnt++]=BYTE0(offset);
	data_to_send[_cnt++]=pflag;
	data_to_send[_cnt++]=BYTE1(x);
	data_to_send[_cnt++]=BYTE0(x);
	data_to_send[_cnt++]=BYTE1(y);
	data_to_send[_cnt++]=BYTE0(y);
	data_to_send[_cnt++]=d_tim;

	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;
	
	ANO_DT_Send_Data(data_to_send, _cnt);
}


//用户自定义数据发送
//#include "Ano_MotionCal.h"
//#include "Ano_OPMV_CBTracking_Ctrl.h"
//#include "Drv_OpenMV.h"
#include "Data_of.h"

extern _output_t_b Out_T_b;//三轴转矩
extern _input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算
extern _input_Vel Vel_set;//定义输入三轴速度

extern float Vx;//速度
extern float Vy;//速度
extern float Vz;//

extern s16 APP_RC_CH[CH_NUM];
extern float motor_step[8];
extern float Health_Fac;


extern float expect_h;
extern float h_UAV;
extern float h_UAV1;

extern _obs_f obs_F;//输出观测力
extern _obs_v obs_V;

extern float com_rol;
extern float tau_d_rol,tau_d_pit,tau_d_yaw;
extern float a_rol;
extern float a_pit;
extern float a_yaw;


extern float Fx;
extern float Fy;
extern float Fz;

extern float F1;
extern float F2;
extern float F3;
extern float F4;
extern float F5;

extern float Fr,tau_r;

extern float lambda1,lambda2, ar_ob;

extern _output_Force F_out;//定义输出xz合力
extern _output_t_b  Out_T_b;//输出三轴转矩body
extern _output_t_eta  Out_T;
extern float err_att_rad_rol;
extern float err_att_rad_pit;
extern float err_att_rad_rol_i;
extern float err_att_rad_pit_i;
extern float flag_stuck;
extern float alpha_cmd2;

void ANO_DT_Send_User()
{
	u8 _cnt=0;
	s16 _temp;
	
	data_to_send[_cnt++]=0xAA; 
	data_to_send[_cnt++]=MYHWADDR;
	data_to_send[_cnt++]=SWJADDR;
	data_to_send[_cnt++]=0xf1; //用户数据
	data_to_send[_cnt++]=0;
////////////////////////////////////////	
////=====================================

//	_temp = (s16)(of_rdf.gnd_vel_obs_h[0]);//         //1
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//	
//	_temp = (s16)(of_rdf.gnd_vel_est_h[0]);//         //2
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);		
//	
//	_temp = (s16)(of_rdf.gnd_vel_obs_h[1]);//         //3
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	_temp = (s16)(of_rdf.gnd_vel_est_h[1]);//         //4
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
////=====================================
////=====================================


////姿态控制处理
//extern _input_Att In_Att;//输入期望姿态，俯仰偏航来自遥控器，翻滚来自速度解算In_Att.yaw_d
/////////////////////////////////////////
	_temp = (s16)(In_Att.roll_d*57.3f);//1
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);		

	_temp = (s16)(In_Att.pitch_d*57.3f);//2 
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	

	_temp = (s16)(In_Att.yaw_d*57.3f*10.0f);//3 
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);

	_temp = (s16)(alpha_l*rad2deg*100.0f);//4          //obs_F.F_obs_x
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);		

	_temp = (s16)(alpha_r*rad2deg*100.0f);//5 
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	

	_temp = (s16)(Vel_set.Vx_d*100.0f);//6              
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);

	_temp = (s16)(Vel_set.Vy_d*100.0f);//7    
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);		
	
	_temp = (s16)(Fx*100.0f);//8
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	
		
	_temp = (s16)(Fy*100);//9
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);

	_temp = (s16)(Fz*100);//10
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);

	_temp = (s16)(Vx*100);//11
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);

	_temp = (s16)(Vy*100.0f);//12
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = (s16)(F1*100);//13
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = (s16)(F2*100);//14
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = (s16)(F5*100);//15
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = (s16)(F5);//16
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);

////	_temp = (s16)(h_UAV*100.0f);//10
////	data_to_send[_cnt++]=BYTE1(_temp);
////	data_to_send[_cnt++]=BYTE0(_temp);
//	_temp = (s16)(Vy*100);//11
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//		
//	_temp = (s16)(Vz*100);//12
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
	
//	_temp = (s16)(Vz*100.0f);//13
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);		
	
//	_temp = (s16)(Vx*1000.0f);//14
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//		
//	_temp = (s16)(Vx*1000.0f);//15
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	_temp = (s16)(Vx*1000.0f);//16
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);

/*未完成 openmv代码部分暂时注释
	_temp = (s16)(ano_opmv_cbt_ctrl.opmv_pos[1] );//         //1
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);		
	
	_temp = (s16)(ano_opmv_cbt_ctrl.decou_pos_pixel[1] );//         //2
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	
		
	_temp = (s16)(ano_opmv_cbt_ctrl.ground_pos_err_h_cm[1] );//         //3
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);
	
	_temp = (s16)(ano_opmv_cbt_ctrl.ground_pos_err_d_h_cmps[1] );//4
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	
	
	_temp = (s16)(ano_opmv_cbt_ctrl.target_gnd_velocity_cmps[1]); //5
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	

	_temp = (s16)(ano_opmv_cbt_ctrl.exp_velocity_h_cmps[1]); //6
	data_to_send[_cnt++]=BYTE1(_temp);
	data_to_send[_cnt++]=BYTE0(_temp);	
*/
////=====================================
//=====================================
//extern s32 sensor_val_ref[];
//	_temp = (s16)(sensor_val_ref[A_Z]);//          //1
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	

//	_temp = (s16)(wcz_acc_fus.out);//         //1
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//	
//	_temp = (s16)(wcz_spe_fus.out);//         //2
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//	
//	_temp = (s16)(wcz_hei_fus.out);//         //3
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//	
//	_temp = (s16)(wcz_ref_speed);//         //4
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	

//	_temp = (s16)(wcz_ref_height);//         //5
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	_temp = (s16)(mc.ct_val_thr);//         //6
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	_temp = (s16)(switchs.of_tof_on *1000);//         //7
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);	
//	
//	_temp = (s16)(ref_tof_height);//         //7
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);		
//=====================================
//#include "Ano_OF.h"
//static u16 tmp = 0;
//	tmp++;
//	_temp = (s16)(OF_DX2);//         //6
//	data_to_send[_cnt++]=BYTE1(tmp);
//	data_to_send[_cnt++]=BYTE0(tmp);

//	_temp = (s16)(OF_DY2);//         //6
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);

//	_temp = (s16)(OF_DX2FIX);//         //6
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	_temp = (s16)(OF_DY2FIX);//         //6
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	_temp = (s16)(100*sensor.Tempreature_C);//         //7
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
//	
//	extern float temperature_ctrl_val;
//	_temp = (s16)(100 *temperature_ctrl_val);//         //8
//	data_to_send[_cnt++]=BYTE1(_temp);
//	data_to_send[_cnt++]=BYTE0(_temp);
////////////////////////////////////////
	data_to_send[4] = _cnt-5;
	
	u8 sum = 0;
	for(u8 i=0;i<_cnt;i++)
		sum += data_to_send[i];
	
	data_to_send[_cnt++]=sum;

	ANO_DT_Send_Data(data_to_send, _cnt);
}

/******************* (C) COPYRIGHT 2014 ANO TECH *****END OF FILE************/
