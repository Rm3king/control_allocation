#include "Bsp_UART.h"
#include "DUT_RC.h"
#include "DUT_Math.h"
#include "DUT_Data.h"
#include "DUT_Icm.h"
#include "Data_mag.h"


static u16 RC_WG_cnt[10];  //遥控信号看门狗计数值
static u8 RC_chn_en_bit = 0;  //定义遥控通道信号的有效位，1表示该通道值有效
static u8 RC_Mode_Use = SBUS;  //接收机为SBUS/PPM模式
static u16 time_cnt[3];

typedef struct 
{

	u8 State;//遥控器 该通道的状态 1位最高 0为最低
	u8 Now_times; //遥控器该通道最高位和最低位的改变次数
	u16 Time_cnt;//持续时间记录
	
} RC_Mag;

static RC_Mag RC_mag;

static void RcCheck(u8 nms_Call);
static void RC_Unlock(u8 nms_Call);
static void RcCheckSticks(u8 nms_Call);
static void RcCheckFailsafe(u8 nms_Call);

u8 Get_RC_chn_en_bit()
{
	return RC_chn_en_bit;
}
/*
遥控通道计数值清零函数
在MCU_uart.c中调用，SBus数据正常时，对通道累加计数值清0。
RC_CH_watch_dog()函数通过判断通道累加计数值来得知通道的值是否有效

*/
void RC_CH_watch_dog_Clear(uint8_t channel)
{
  channel = LIMIT(channel,0,7); //限制通道数量，这里为0-7
	RC_WG_cnt[channel] = 0;
}	


/*
遥控通道监控函数，
*/
static void RC_CH_watch_dog(u8 dT_ms)//如果是PPM/SBUS模式，也只检测前8通道
{
	u8 i;
	for(i = 0;i<8;i++)  //只用了前8个通道
	{
		if(RC_WG_cnt[i]<500)  //如果在一定时间内收到遥控信号，也就是RC_WG_cnt[]被清零
		{
			RC_WG_cnt[i] += dT_ms;     //	通过调用累加通道计数值，该值在PPM遥控接收完1帧数据后会被清0
			RC_chn_en_bit |= 0x01<<i;  //	对通道的位进行置1
		}
		else
		{
			RC_chn_en_bit &= ~(0x01<<i);//	对通道的位进行置0
		}
	}
}

s16 APP_RC_CH[CH_NUM] = {0,0,0,0};
/*获取遥控器通道值*/
s16* Get_APP_RC_CH()
{
	return APP_RC_CH;
}

void RC_APP_task(u8 nms_Call)
{
	
	if(RC_Mode_Use == PPM)
	{
			for(u8 i=0;i<CH_NUM;i++)
			{
				if(RC_chn_en_bit & (1<<i))//(Rc_Ppm_In[i]!=0)//该通道有值
				{
					//CH_N[]+1500为上位机显示通道值
					APP_RC_CH[i] = ((s16)(Bsp_RC_Get()[i]) - 1500); //1000 -- 2000us,处理成大约+-500摇杆量 DD
				}
				else
				{
					APP_RC_CH[i] = 0;
				}
				APP_RC_CH[i] = LIMIT(APP_RC_CH[i],-500,500);//限制到+—500 DD
			}		   
	}
	else if(RC_Mode_Use == SBUS)
	{
			for(u8 i=0;i<CH_NUM;i++)
			{
				if(RC_chn_en_bit & (1<<i))//该通道有值
				{
					//CH_N[]+1500为上位机显示通道值
					APP_RC_CH[i] = 0.65f *((s16)(Bsp_RC_Get()[i]) - 1024); //248 --1024 --1800,处理成大约+-500摇杆量
				}
				else
				{
					APP_RC_CH[i] = 0;
				}
				APP_RC_CH[i] = LIMIT(APP_RC_CH[i],-500,500);//限制到+—500
			}			
	}		
			//通道看门狗
	RC_Unlock(nms_Call);
	RC_CH_watch_dog(nms_Call);
	RcCheck(nms_Call);
}


/**********************************************************************************************************
*函 数 名: FailSafeProtect
*功能说明: 失控保护
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
void FailSafeProtect()
{
	APP_RC_CH[CH_THR] = 0;
	APP_RC_CH[CH_ROL] = 0;
	APP_RC_CH[CH_PIT] = 0;
	APP_RC_CH[CH_YAW] = 0;
	if(Get_LockStatus() != 1)//如果解锁
	{
		if(Get_GPS_State() == 0)
		{
			Set_Autotakeoffstatus(AUTO_LAND); //如果解锁并且没有GPS，自动降落标记置位
			
		}
		else
		{
			//SetRclossbackhomeStatus(1);//如果解锁并且有GPS，设置遥控信号丢失 返航信号根据GPS返航
		}
		
	}	
}
/**********************************************************************************************************
*函 数 名: RcCheck
*功能说明: 遥控器各项数据以及失控检测
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
void RcCheck(u8 nms_Call)
{
    RcCheckSticks(nms_Call);
    RcCheckFailsafe(nms_Call);
}
/**********************************************************************************************************
*函 数 名: longtime_check
*功能说明: 判断动作的时间长短，是否误触校准动作
*形    参: 无
*返 回 值: 加速度陀螺仪，是否校准
**********************************************************************************************************/
bool longtime_check(u8 nms_Call,u8 Type,u16 Longtime)
{
	//nms_Call：调用间隔时间
	//time_cnt：积分时间
	//Longtime：阈值时间，超过这个时间则为满足条件
	if(time_cnt[Type]!=0)
	{
		time_cnt[Type] += nms_Call;
	}
	//时间积分满足时间阈值，则触发标记
	if(time_cnt[Type] >= Longtime)
	{
		time_cnt[Type] = 0;		
		return true;

	}
	return false;
	
}
/**********************************************************************************************************
*函 数 名: MagCalibrate_check
*功能说明: 判断校准罗盘的动作
*形    参: 无
*返 回 值: 罗盘是否校准 
**********************************************************************************************************/
bool MagCalibrate_check(u8 nms_Call)
{
		u8 now_State;
	/*当前遥控器状态储存，此时RC_mag.State内是上次的遥控器参数记录*/
		if(APP_RC_CH[CH_PIT]>350)
		{
			 now_State = 1;
		}
		else if(APP_RC_CH[CH_PIT]<50)
		{
			 now_State = 0;			
		}
		
	if(now_State == 1)	
	{
		RC_mag.Time_cnt = 0; //清除计时
		if(RC_mag.State == 0)//只有pit由下往上打才记录一次次数，并且更新状态否则不更新（也没必要更新）
		{
			if(RC_mag.Now_times!=0)
			{
				RC_mag.Now_times++;//进行计数
			}
			RC_mag.State = 1;
		}
	}
	else
	{
		RC_mag.State = 0;
		RC_mag.Time_cnt += nms_Call;
		if(RC_mag.Time_cnt > 1000)//超过一秒无变动重来
		{
			RC_mag.Now_times = 1; //清除记录次数，并且保证待机时变动次数>0，同时保证校准一次后1s后才能继续校准
		}
	}

	if(RC_mag.Now_times> 5)
	{
		RC_mag.Now_times = 0;
		return true;
	}	
	return false;
}
/**********************************************************************************************************
*函 数 名: RcCheckSticks
*功能说明: 检查摇杆位置，判断解锁动作，对加速度、陀螺仪、磁力计开启校准标志等
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/

static void RcCheckSticks(u8 nms_Call)
{
	if(Get_LockStatus() == 1)//获取是否上锁，如果上锁判断校准，进行校准使能
	{
		if(APP_RC_CH[CH_PIT]<-350 && APP_RC_CH[CH_ROL]>350 && APP_RC_CH[CH_THR]<-350 && APP_RC_CH[CH_YAW]>350)//确认机身水平静止后，在飞控加锁状态下，左右摇杆同时打到右下方，飞控指示灯开始白色闪烁，表示校准开始。
		{
					u8 flag = longtime_check(nms_Call, 0, 1000);//判断函数， 是不是误触发
					if(flag)
					{
							ACC_Offset_CALI();//加速度计校准使能
							
					}
		}
		else
		{
			time_cnt[0] = 1;		//不满足条件，时间积分恢复1 松手检测
		}
		if(APP_RC_CH[CH_PIT]<-350 && APP_RC_CH[CH_ROL]<-350 && APP_RC_CH[CH_THR]<-350 && APP_RC_CH[CH_YAW]<-350)//确认机身水平静止后，在飞控加锁状态下，左右摇杆同时打到左下方，飞控指示灯开始白色闪烁，表示校准开始。
		{
					u8 flag = longtime_check(nms_Call, 1, 1000);//判断函数， 是不是误触发
					if(flag)
					{
							GYRO_Offset_CALI();//陀螺仪校准使能	
							
					}
		}
		else
		{
			time_cnt[1] = 1;		//不满足条件，时间积分恢复1 松手检测
		}		

		if(MagCalibrate_check(nms_Call))
		{
					MAG_Offset_CALI();//	罗盘（磁力计）数据校准使能
		}			
	}		
		
}
/**********************************************************************************************************
*函 数 名: RcCheckFailsafe
*功能说明: 失控保护检测，主要分两种方式，一是接收不到遥控数据，二是遥控数据出现特定数值（遥控器上一般可设的失控保护）
*形    参: 无
*返 回 值: 无
**********************************************************************************************************/
static void RcCheckFailsafe(u8 nms_Call)
{
	static u16 Time_cnt;
	static s8 Times_cnt;
	
	Time_cnt += nms_Call;
	if(Time_cnt >= 500) //dT 毫秒
	{
		Time_cnt=0;
		
		if((RC_chn_en_bit & 0x0F) != 0x0F || Get_ChlosssafeStatus() ) //前4通道有任意一通道无信号或者受到接收机失控保护信号
		{
			Times_cnt ++;
		}
		else
		{
			Times_cnt --;	
		}
		
		if(Times_cnt>=2)//1s以上未收到信号
		{
			Times_cnt = 0;
			Set_RclosssafeStatus(1);//认为丢失遥控信号,设置失控保护状态 内部同时需要加入LED的变动     //LED_STA.noRc = 1;
			//SetLED_noRC(1);
			FailSafeProtect();     //把期望置0，进入下降模式
		}
		else if(Times_cnt<=-2) //认为信号正常,过界处理
		{
			Times_cnt = 0;
			
			if(Get_RclosssafeStatus())
			{
				Set_RclosssafeStatus(0);	//认为找回遥控信号,设置失控保护状态  内部同时需要加入LED的变动  			//LED_STA.noRc = 0;		
				//SetLED_noRC(0);
				if(Get_Takeoffstatus())
				{
					Set_Autotakeoffstatus(AUTO_TAKE_OFF_FINISH);			//解除下降
				}

			}
			
		}
	}
	
		
}
/*飞控解锁函数*/
u8 stick_fun_0;
u16 unlock_time = 200;
u16 unlock_f;
void RC_Unlock(u8 nms_Call)
{
	
	if(Get_PowerState() <=2 /*&& Get_Save_trig() == 0*/)//只有电池电压非最低并且没有操作flash时，才允许进行解锁
	{
		if( Get_ICMstatus() )//加速度传感器和惯性传感器是否正常
		{
			if( Get_Braostatus())//检测气压计。
			{
				if( Get_IMU_State())//imu传感器正常时，才允许解锁  flag.sensor_imu_ok 
				{
					Set_Unlock_err(0);// flag.unlock_err = 0;	//允许解锁标志位

				}
				else
				{
					Set_Unlock_err(1);//flag.unlock_err = 1;//imu异常，不允许解锁

				}
			}
			else
			{
				//LED_STA.errBaro = 1;
				Set_Unlock_err(2);//flag.unlock_err = 2;//气压计异常，不允许解锁。
			}
		}
		else
		{
			//LED_STA.errMpu = 1;
			Set_Unlock_err(3);//flag.unlock_err = 3;//惯性传感器异常，不允许解锁。
		}
	}
	else
	{
		Set_Unlock_err(4);//flag.unlock_err = 4;//电池电压异常，不允许解锁
	}
	
//	if(!Get_Temp_Status())
//	{
//		Set_Unlock_err(5);   //气温未升温完毕，不允许解锁
//	}
	
	//解锁操作
	if(Get_LockStatus()==1)//如果上锁
	{
		
		if(Get_Lockcmd() == 2)//解锁指令
		{		
					
			if(Get_Unlock_err() == 0)//无报错
			{
				Set_LockStatus( Get_Lockcmd());      //flag.unlock_sta = flag.unlock_cmd;
				ANO_DT_SendString("Unlock OK!");			
			}
			else 
			{
				//reset
				Set_Lockcmd(1); //flag.unlock_cmd = 0;   2是无命令等于之前的0  1上锁 0解锁
				ANO_DT_SendStrVal("ERR:  ",Get_Unlock_err());
				if(Get_Unlock_err() == 1)
				{
					ANO_DT_SendString("Unlock Fail!");
				}
				else if(Get_Unlock_err() == 2)
				{
					ANO_DT_SendString("Unlock Fail!");
				}
				else if(Get_Unlock_err() == 3)
				{
					ANO_DT_SendString("Unlock Fail!");
				}
				else if(Get_Unlock_err() == 4)
				{
					ANO_DT_SendString("Power Low,Unlock Fail!");
				}
				else if(Get_Unlock_err() == 5)
				{
					ANO_DT_SendString("Heating not finished,Unlock Fail!");
				}
				else
				{
				
				}
			}
		}
		else
		{
		
		}
	}
	else//上锁操作 无人机处于解锁状态
	{ 
		if( Get_Lockcmd() == 1)//上锁指令
		{
			ANO_DT_SendString(" FC Output Locked! ");
		}		
		Set_LockStatus( Get_Lockcmd());
	}
	
	////////////////////////////////////////////
	//所有功能判断，都要油门在低值时才进行
	if(APP_RC_CH[CH_THR] < -UN_THR_VALUE  )
	{

//		//判断用户是否想要上锁、解锁
//		if(ABS(APP_RC_CH[CH_YAW])>0.1f*UN_YAW_VALUE && APP_RC_CH[CH_PIT]< -0.1f*UN_PIT_VALUE)
//		{
//			if(Get_Locking()==0)
//				Set_Locking(1);
//		}
//		else
//		{
//				Set_Locking(0);
//		}

		//飞控上锁、解锁检测
		if(APP_RC_CH[CH_PIT]<-UN_PIT_VALUE && APP_RC_CH[CH_ROL]>UN_ROL_VALUE && APP_RC_CH[CH_YAW]<-UN_YAW_VALUE)
		{
				stick_fun_0 = 1;
				Set_Locking(2);
		}
		else if(APP_RC_CH[CH_PIT]<-UN_PIT_VALUE && APP_RC_CH[CH_ROL]<-UN_ROL_VALUE && APP_RC_CH[CH_YAW]>UN_YAW_VALUE)
		{
				stick_fun_0 = 1;
				Set_Locking(2);
		}		
		else
		{
				stick_fun_0 = 0;
		}
			
		
		u8 f = 1;		
		if(Get_LockStatus()!=1)
		{
			//如果为解锁状态，最终f=1，将f赋值给lockcmd，完成上锁指令
			f = 1;
			unlock_time = 1000;
		}
		else
		{
			//如果飞控为锁定状态，则f=0，将f赋值给lockcmd，飞控解锁指令
			f = 2;
			unlock_time = 200;
		}

		//进行最终的时间积分判断，摇杆必须满足条件unlock_time时间后，才会执行锁定和解锁动作
		if(stick_fun_0)
		{
			if(longtime_check(nms_Call, 2, unlock_time))
			{
				Set_Lockcmd(f);
			}
		}
		else
		{
			time_cnt[2] = 1;		//不满足条件，时间积分恢复1   松手检测
		}	
	}
	else//油门高
	{
		Set_Locking(0); 
		if( Get_Lockcmd() == 2)
		{
			Set_Lockcmd(0);
		}
	}

	
	if(APP_RC_CH[CH_THR]>-350)
	{
		Set_Rc_thr_low(0);//flag.thr_low = 0;//油门非低
	}
	else
	{
		Set_Rc_thr_low(1);//flag.thr_low = 1;//油门拉低
	}
}

