
#include "Ano_Imu.h"
#include "Ano_Math.h"
#include "Ano_Filter.h"

//#include "ANO_RC.h"



/*参考坐标，定义为ANO坐标*

俯视，机头方向为x正方向
     +x
     |
 +y--|--
     |
		 天为Z正。
		 
匿名坐标系定义
载体：机头为x正，左侧为y正，z方向满足笛卡尔直角坐标。
地理：北为x正，西为y正，天为z正。
注意：约定地理坐标约等于世界坐标，该坐标系为匿名科创拓空者飞控参考坐标系，程序里所涉及的所有直角坐标系定义均为此坐标系，欧拉角的定义除外

ps：如果想提升飞控在室外强光下定高稳定性，用户可将飞控亚克力外壳打开后，在飞控背面气压计处添加一块黑色海绵，将气压计遮光处理。

地理坐标系，标记为w（官方定义如下）
机体坐标系，标记为a（官方定义如下）
航向坐标系，标记为h（专门解释一下，
四旋翼飞行时，姿态角pitch和roll一般很小，在任意时刻，
如果我们粗略地认为飞行器始终与底面平行（把飞机摆正，使pitch=roll=0），此时的机体坐标系即为航向坐标系）


（1）匿名旋转坐标系
匿名的坐标系变换，是按是按ZYX顺序从地理坐标系转到机体坐标系的，这个旋转矩阵是前面提过的 (注意这三个式子中， θ \theta θ是绕Y轴转角， ϕ \phi ϕ是绕X轴转角， ψ \psi ψ是绕Z轴转角)
如果从n系到b系的旋转矩阵为C_n^b ​	
从b系到n系的旋转矩阵为{C_n^b}^T
Cw->a
​
					    cos(θ)cos(ψ)                       sin(ψ)cos(θ)                         −sin(θ)
C_w^a					sin(ϕ)sin(θ)cos(ψ)−cos(ϕ)sin(ψ)    sin(ϕ)sin(θ)sin(ψ)+cos(ϕ)cos(ψ)      sin(ϕ)cos(θ)
					    cos(ϕ)sin(θ)cos(ψ)+sin(ϕ)sin(ψ)    cos(ϕ)sin(θ)sin(ψ)−sin(ϕ)cos(ψ)      cos(ϕ)cos(θ)
​程序中用二维数组att_matrix表示从机体坐标系转到地理坐标系的旋转矩阵，是上面那个的转置​	
注意这里绕Y轴转角 θ \theta θ (pitch)，绕X轴转角 ϕ \phi ϕ (roll)都是很小的角  

*/	

//世界坐标平面XY转平面航向坐标XY
void w2h_2d_trans(float w[VEC_XYZ],float ref_ax[VEC_XYZ],float h[VEC_XYZ])
{
	h[X] =  w[X] *  ref_ax[X]  + w[Y] *ref_ax[Y];
	h[Y] =  w[X] *(-ref_ax[Y]) + w[Y] *ref_ax[X];
	
}

/*
h[X]   |  ref_ax[X]    ref_ax[Y]  |   w[X]
h[Y]   | −ref_ax[Y]    ref_ax[X]  |   w[Y]​	
可见航向坐标系h就是地理系w只绕Z轴旋转(yaw)，忽略pitch和roll旋转的结果

h[X] | cos(ψ)    sin(ψ) |    w[X]
h[Y] | −sin(ψ)   cos(ψ) |    w[Y]
​*/  

//平面航向坐标XY转世界坐标平面XY
void h2w_2d_trans(float h[VEC_XYZ],float ref_ax[VEC_XYZ],float w[VEC_XYZ])
{
	w[X] = h[X] *ref_ax[X] + h[Y] *(-ref_ax[Y]);
	w[Y] = h[X] *ref_ax[Y] + h[Y] *  ref_ax[X];
	
}

/*
w[X]   |  ref_ax[X]    −ref_ax[Y]  |   h[X]
w[Y]   |  ref_ax[Y]     ref_ax[X]  |   h[Y]​	
*/  

//载体坐标转世界坐标（ANO约定等同与地理坐标）
float att_matrix[3][3]; //必须由姿态解算算出该矩阵
void a2w_3d_trans(float a[VEC_XYZ],float w[VEC_XYZ])
{
		for(u8 i = 0;i<3;i++)
		{
			float temp = 0;
			for(u8 j = 0;j<3;j++)
			{
				
				temp += a[j] *att_matrix[i][j];
			}
			w[i] = temp;
		}
}




//float mag_yaw_calculate(float dT,float mag_val[VEC_XYZ],float g_z_vec[VEC_XYZ],float h_mag_val[VEC_XYZ])//
//{

//	vec_3dh_transition(g_z_vec, mag_val, h_mag_val);

//	return (fast_atan2(h_mag_val[Y], h_mag_val[X]) *57.3f) ;// 	
//}
	


#define USE_MAG
#define USE_LENGTH_LIM

//typedef struct
//{
//	float w;//q0;
//	float x;//q1;
//	float y;//q2;
//	float z;//q3;

//	float x_vec[VEC_XYZ];
//	float y_vec[VEC_XYZ];
//	float z_vec[VEC_XYZ];
//	float hx_vec[VEC_XYZ];

//	float a_acc[VEC_XYZ];
//	float w_acc[VEC_XYZ];
//	float h_acc[VEC_XYZ];
//	
//	float w_mag[VEC_XYZ];
//	
//	float gacc_deadzone[VEC_XYZ];
//	
//	float obs_acc_w[VEC_XYZ];
//	float obs_acc_a[VEC_XYZ];
//	float gra_acc[VEC_XYZ];
//	
//	float est_acc_a[VEC_XYZ];
//	float est_acc_h[VEC_XYZ];
//	float est_acc_w[VEC_XYZ];
//	
//	float est_speed_h[VEC_XYZ];
//	float est_speed_w[VEC_XYZ];



//	
//	float rol;
//	float pit;
//	float yaw;
//} _imu_st ;
//除了第一个1，0，0，0，其他可以都去掉。没写完的默认都是0,一般只写需要有初值的。
//全局变量和静态变量，默认都是0。只写需要有初值的就行了。
_imu_st imu_data =  {1,0,0,0,
					{0,0,0},
					{0,0,0},
					{0,0,0},
					{0,0,0},
					{0,0,0},
					{0,0,0},
					 0,0,0};

static float vec_err[VEC_XYZ];
static float vec_err_i[VEC_XYZ];
static float q0q1,q0q2,q1q1,q1q3,q2q2,q2q3,q3q3,q1q2,q0q3;//q0q0,				
static float mag_yaw_err,mag_err_dot_prudoct,mag_val_f[VEC_XYZ];					
static float imu_reset_val;		

static u16 reset_cnt;
					 
_imu_state_st imu_state = {1,1,1,1,1,1,1,1};

static float mag_2d_w_vec[2][2] = {{1,0},{1,0}};//地理坐标中，水平面磁场方向恒为南北 (1,0)

float imu_test[3];

//Ano_FlightDataCal中，IMU_update(dT_ms *1e-3f, &imu_state,sensor.Gyro_rad, sensor.Acc_cmss, mag.val,&imu_data);//x3_dT_1[2] * 0.000001f
void IMU_update(float dT,_imu_state_st *state,float gyr[VEC_XYZ], s32 acc[VEC_XYZ],s16 mag_val[VEC_XYZ],_imu_st *imu)
{
//	const float kp = 0.2f,ki = 0.001f;
//	const float kmp = 0.1f;
	
//输入量：float dT：函数执行的周期
//		imu_state_st *state：imu状态结构体
//float gyr[VEC_XYZ]：陀螺仪的三轴数据
//s32 acc[VEC_XYZ]：加速度计的三轴数据
//s16 mag_val[VEC_XYZ]：磁力计的三轴数据
//_imu_st *imu：imu数据结构体
//输入：acc是载体系a下的三轴加速度测量值(经过滤波和变换什么的)，是加速度计直接反馈的（包含重力加速度成分，匀速时是重力加速度在机体下的投影）
//		gyr:	陀螺仪数据（经过滤波和变换什么的），表示（载体系）相对地面系的三轴角速度
//		mag_val:磁力计数据（没滤过波），表示地理系正比方向在机体系的三轴投影
//		dT:		计算周期
//		*state:	imu的状态结构体
//		*imu:	imu相关数据，要向这里赋值

//此函数原型void IMU_update(float dT,_imu_state_st *state,float gyr[VEC_XYZ], s32 acc[VEC_XYZ],s16 mag_val[VEC_XYZ],_imu_st *imu)，
//参数包括计算周期dT，Imu标志*state，滤波转换后的三轴陀螺仪数据gyr，滤波转换后的三轴加速度计数据acc，滤波转换后的三轴磁力计数据gyr，Imu数据结构体*Imu

//任务：
//利用互补滤波方法，用加速度计和磁力计数据对陀螺仪数据进行补偿。
//使用一阶龙格库塔法更新四元数和旋转矩阵。
//利用旋转矩阵计算三个坐标系下的各项数据值，存入*Imu。
//根据*state中的标记，对互补滤波系数进行修正，进一步提高解算准确度。

//“标准值”是什么数据：通常我们用机体系下的地理重力加速度方向向量作为上面所说的标准值

//回顾一下上面旋转矩阵中的一列相关内容，直接拿出旋转矩阵的第三列，就是利用陀螺仪测算的机体系下地理重力加速度方向向量（可以看做是积分计算得到的理论重力加速度分量）
//加速度计可以直接计算加速度，当飞机匀速运动时，它可以直接输出机体系下地理重力加速度方向向量（可以看做是实际重力加速度分量）
//误差的计算：机体系下地理重力加速度方向向量实质是一个三维向量，所谓误差，实质就是两个三维方向向量的夹角，求这个夹角的方法相信大家高中都用过，就是计算向量叉积
//有 向 量 A , B ， 夹 角 为 θ ， 则 有向量A,B，夹角为\theta，则有向量A,B，夹角为θ，则
//A × B = ∣ A ∣ ⋅ ∣ B ∣ ⋅ s i n θ A\times B=|A|·|B|·sin\theta
//A×B=∣A∣⋅∣B∣⋅sinθ

//对于两个传感器的数据，我们可以认为数据偏差（也就是两个三维方向向量的夹角 θ \theta θ）很小，这时我们近似认为 s i n θ = θ sin\theta=\theta sinθ=θ
//在计算误差前，处理向量A,B为单位向量，这样就有 A × B = ∣ A ∣ ⋅ ∣ B ∣ ⋅ s i n θ = s i n θ = θ A\times B=|A|·|B|·sin\theta=sin\theta=\theta A×B=∣A∣⋅∣B∣⋅sinθ=sinθ=θ
//补偿的方法：构造一个PI (比例-积分）控制器进行补偿，
//G y r o _ c o m p e n s t a e = K p ⋅ e r r o r + K i ⋅ ∫ e r r o r Gyro\_compenstae=K_p·error+K_i·\int {error}
//Gyro_compenstae=Kp ⋅error+Ki ⋅∫error
//虽然形式上完全一致，但最好不要把这个理解成自动控制的那种控制器。请这样理解：积分项用来消除静态误差，比例项用来控制传感器的可信度

//小结一下加速度计和陀螺仪的互补融合：

//标准值（被测的）：地理系中重力方向[0,0,1]^T 在机体系的投影
//加速度计测算（实际值）：加速度计测算的加速度向量
//陀螺仪测算（理论值）： 旋转矩阵第三列，来自角速度积分
//偏差计算：两个传感器数据单位化，然后叉积
//补偿方法：PI控制器
//注意：被补偿的陀螺仪数据是机体系的，这里都是在机体系进行的计算，所以可以直接补偿

//匿名对互补融合滤波做了优化，进一步融合了磁力计的数据，下面类比加速度计的融合方法进行分析。

//磁力计测算什么：磁力计测算的是地理磁感线（正北方向）在机体坐标系下的投影。
//需要注意的是，虽然磁感线曲率和地球曲率不同，但是差距实际比较小，程序里直接把Z方向分量看做0了，这样可以简化单位化之类的计算
//磁力计的误差特点：和加速度计一样，也是高频误差
//标准值(真实值)：地理系中的正北方向向量（二维向量，忽略Z方向），根据匿名坐标系定义，这是个定值 [ 1 , 0 ] [1,0] [1,0]
//磁力计测算（理论值）：磁力计数据右乘旋转矩阵转到地理系，取XY分量组成二维向量
//偏差计算：传感器数据单位化，然后和 [ 1 , 0 ] [1,0] [1,0]叉积。
//注意这里和加速度计融合不太一样，因为那个偏差一般不超过45°，而这里可能很大。
//为了简化处理，直接用 s i n ψ sin\psi sinψ作为偏差值。
//还要注意， sinψ的极值1和-1出现在90°和-90°，对于超过这个范围的偏差角ψ，直接把误差值sinψ设为极值1或-1
//补偿方法：纯P控制器（我不太清楚为什么匿名的程序里为啥不用PI控制器了）
//注意：被补偿的陀螺仪数据是机体系的，这里都是在地理系进行的计算，所以补偿前要转换到机体系。
//（可以看出这里坐标系变来变去很麻烦，或许可以直接把地面系的[1 0]变换到机体系，直接和磁力计数据叉乘，进一步优化，不过我们没有试过这样可行不）

//https://blog.csdn.net/wxc971231/article/details/97449026#comments_14426937


	static float kp_use = 0,ki_use = 0,mkp_use = 0;

	float acc_norm_l,acc_norm_l_recip,q_norm_l;
		
	float acc_norm[VEC_XYZ];

	float d_angle[VEC_XYZ];
	
//	//互补滤波系数
//	static float kp_use = 0;		//(加速度计误差比例系数，越大越倾向加速度计)
//	static float ki_use = 0;		//(加速度计误差积分积分系数)
//	static float mkp_use = 0;		//(磁力计修正系数)

//	
//	float acc_norm_l;				//(加速度向量的模)
//	float acc_norm_l_recip;			//(加速度向量的模的倒数)
//	float q_norm_l;				    //(四元数的模)

//	float acc_norm[VEC_XYZ];		//(单位化的加速度向量)
//	float d_angle[VEC_XYZ];			//(微元转角，即滤波修正后的角速度值)

//(旋转矩阵需要的一些四元数，先算好调用快一点)	
//		q0q0 = imu->w * imu->w;							
		q0q1 = imu->w * imu->x;
		q0q2 = imu->w * imu->y;
		q1q1 = imu->x * imu->x;
		q1q3 = imu->x * imu->z;
		q2q2 = imu->y * imu->y;
		q2q3 = imu->y * imu->z;
		q3q3 = imu->z * imu->z;
		q1q2 = imu->x * imu->y;
		q0q3 = imu->w * imu->z;
	
	
	if(state->obs_en) //obs_en 一直为0，执行不到
		{
			//计算机体坐标下的运动加速度观测量。坐标系为北西天
			for(u8 i = 0;i<3;i++)
			{
				s32 temp = 0;
				for(u8 j = 0;j<3;j++)
				{
					
					temp += imu->obs_acc_w[j] *att_matrix[j][i];//t[i][j] 转置为 t[j][i]
				}
				imu->obs_acc_a[i] = temp;
				
				imu->gra_acc[i] = acc[i] - imu->obs_acc_a[i];//就是加速度计经过初始处理的结果
			}
		}
		else
		{
			for(u8 i = 0;i<3;i++)
			{			
				imu->gra_acc[i] = acc[i];  //（把加速度计测量值传给结构体保存）	
			}
		}
    ////(加速度向量模的倒数)
		acc_norm_l_recip = my_sqrt_reciprocal(my_pow(imu->gra_acc[X]) + my_pow(imu->gra_acc[Y]) + my_pow(imu->gra_acc[Z]));
		acc_norm_l = safe_div(1,acc_norm_l_recip,0); //计算模长  	//(加速度向量模)
		
		// 加速度计的读数，单位化。
		for(u8 i = 0;i<3;i++)
		{
			acc_norm[i] = imu->gra_acc[i] *acc_norm_l_recip;
		}

//////////////////下面的代码是把四元数转化为旋转矩阵		

		
	// 载体坐标下的x方向向量，单位化。
	//(att_matrix是从机体系a到地理系w的转换矩阵)
	// 载体坐标下的（地理）x方向向量，单位化。	(地面系北方x [1 0 0]T转到机体系中，w到a系旋转矩阵第一列，可以看作地理x方向在机体系的三个分量)																			

    att_matrix[0][0] = imu->x_vec[X] = 1 - (2*q2q2 + 2*q3q3);
    att_matrix[0][1] = imu->x_vec[Y] = 2*q1q2 - 2*q0q3;
    att_matrix[0][2] = imu->x_vec[Z] = 2*q1q3 + 2*q0q2;
		
	// 载体坐标下的y方向向量，单位化。
	// 载体坐标下的（地理）y方向向量，单位化。	(地面系西方y [0 1 0]T转到机体系中，w到a系旋转矩阵第二列，可以看作地理y方向在机体系的三个分量)															
		
    att_matrix[1][0] = imu->y_vec[X] = 2*q1q2 + 2*q0q3;
    att_matrix[1][1] = imu->y_vec[Y] = 1 - (2*q1q1 + 2*q3q3);
    att_matrix[1][2] = imu->y_vec[Z] = 2*q2q3 - 2*q0q1;
		
    // 载体坐标下的z方向向量（等效重力向量、重力加速度向量），单位化。
    // 载体坐标下的（地理）z方向向量（等效重力向量、重力加速度向量），单位化。	(地面系天空z [0 0 1]T转到机体系中，w到a系旋转矩阵第三列，可以看作地理z方向在机体系的三个分量)			

    att_matrix[2][0] = imu->z_vec[X] = 2*q1q3 - 2*q0q2;
    att_matrix[2][1] = imu->z_vec[Y] = 2*q2q3 + 2*q0q1;
    att_matrix[2][2] = imu->z_vec[Z] = 1 - (2*q1q1 + 2*q2q2);
		
	//水平面方向向量，计算机体系与世界系水平方向转化的系数
//水平面方向向量	(a到w系第一列XY，机体系x [1 0 0]T 转到地面系后的XY向量，也就是航向坐标系的机头指向)		
	float hx_vec_reci = my_sqrt_reciprocal(my_pow(att_matrix[0][0]) + my_pow(att_matrix[1][0]));
	imu->hx_vec[X] = att_matrix[0][0] *hx_vec_reci;
	imu->hx_vec[Y] = att_matrix[1][0] *hx_vec_reci;
	
	
	// 计算载体坐标下的运动加速度。(与姿态解算无关) //计算载体坐标下的运动加速度	(加速度传感器测量值去掉重力加速度成分，得到机体系中的a_acc,与姿态解算无关)
		for(u8 i = 0;i<3;i++)
		{
			imu->a_acc[i] = (s32)(acc[i] - 981 *imu->z_vec[i]);
		}
		
    
		//计算世界坐标下的运动加速度。坐标系为北西天  	(利用旋转矩阵变换a_acc,得到地理系中的加速度值w_acc)
		for(u8 i = 0;i<3;i++)
		{
			s32 temp = 0;
			for(u8 j = 0;j<3;j++)
			{
				
				temp += imu->a_acc[j] *att_matrix[i][j];
			}
			imu->w_acc[i] = temp;
		}
		//(再从地理系转换到航向系，得到航向系中加速度值h_acc)
		w2h_2d_trans(imu->w_acc,imu_data.hx_vec,imu->h_acc);
		//计算世界系的水平方向运动加速度
		
    // 测量值与等效重力向量的叉积（计算向量误差）。
 // 测量值与等效重力向量的叉积（计算向量误差）。		
	/*(这里是把加速度计测量的三轴向量，和载体坐标下的（地理）z方向向量imu->z_vec做叉乘，得到和二者垂直的新向量,	
	  acc_norm表示的重力方向来自加速度计，imu->z_vec表示的重力方向来自陀螺仪，这里计算向量外积实质上是在算二者夹角，准备进行融合滤波)		*/
		
    vec_err[X] =  (acc_norm[Y] * imu->z_vec[Z] - imu->z_vec[Y] * acc_norm[Z]);
    vec_err[Y] = -(acc_norm[X] * imu->z_vec[Z] - imu->z_vec[X] * acc_norm[Z]);
    vec_err[Z] = -(acc_norm[Y] * imu->z_vec[X] - imu->z_vec[Y] * acc_norm[X]);

/////////////下面为磁力计数据的处理
#ifdef USE_MAG

		//电子罗盘赋值为float矢量
		for(u8 i = 0;i<3;i++)
		{
			mag_val_f[i] = (float)mag_val[i];
		}	
			
		if(!(mag_val[X] ==0 && mag_val[Y] == 0 && mag_val[Z] == 0))
		{
			//把载体坐标下的罗盘数据转换到地理坐标下
			a2w_3d_trans(mag_val_f,imu->w_mag);
			//计算方向向量归一化系数（模的倒数）
			float l_re_tmp = my_sqrt_reciprocal(my_pow(imu->w_mag[0]) + my_pow(imu->w_mag[1]));
			//计算南北朝向向量
			mag_2d_w_vec[1][0] = imu->w_mag[0] *l_re_tmp;
			mag_2d_w_vec[1][1] = imu->w_mag[1] *l_re_tmp;
			//计算南北朝向误差(叉乘)，地理坐标中，水平面磁场方向向量应恒为南北 (1,0)
			mag_yaw_err = vec_2_cross_product(mag_2d_w_vec[1],mag_2d_w_vec[0]);
			//计算南北朝向向量点乘，判断同向或反向
			mag_err_dot_prudoct = vec_2_dot_product(mag_2d_w_vec[1],mag_2d_w_vec[0]);
			//若反向，直接给最大误差
			if(mag_err_dot_prudoct<0)
			{
				mag_yaw_err = my_sign(mag_yaw_err) *1.0f;
			}			
			//
			
		}
#endif
	
		for(u8 i = 0;i<3;i++)
		{
//(这个没用)
#ifdef USE_EST_DEADZONE	
			if(state->G_reset == 0 && state->obs_en == 0)
			{
				vec_err[i] = my_deadzone(vec_err[i],0,imu->gacc_deadzone[i]);
			}
#endif	
//////////////若加速度的模值过大或过小，停止加速度的修正
//(用了这个，这里是利用加速度模长判断，如果水平方向加速度太大，就不能直接把加速度数据看作重力加速度数据，这一轮计算的偏差清零不补偿了)
#ifdef USE_LENGTH_LIM			
			if(acc_norm_l>1060 || acc_norm_l<900)
			{
				vec_err[X] = vec_err[Y] = vec_err[Z] = 0;
			}
#endif
		//误差积分 //误差积分	（用于互补滤波的pi控制器）
		vec_err_i[i] +=  LIMIT(vec_err[i],-0.1f,0.1f) *dT *ki_use;

		
	// 构造增量旋转（含融合纠正）。	
	//    d_angle[X] = (gyr[X] + (vec_err[X]  + vec_err_i[X]) * kp_use - mag_yaw_err *imu->z_vec[X] *kmp_use *RAD_PER_DEG) * dT / 2 ;
	//    d_angle[Y] = (gyr[Y] + (vec_err[Y]  + vec_err_i[Y]) * kp_use - mag_yaw_err *imu->z_vec[Y] *kmp_use *RAD_PER_DEG) * dT / 2 ;
	//    d_angle[Z] = (gyr[Z] + (vec_err[Z]  + vec_err_i[Z]) * kp_use - mag_yaw_err *imu->z_vec[Z] *kmp_use *RAD_PER_DEG) * dT / 2 ;
			
			
#ifdef USE_MAG
			d_angle[i] = (gyr[i] + (vec_err[i]  + vec_err_i[i]) * kp_use + mag_yaw_err *imu->z_vec[i] *mkp_use) * dT / 2 ;
			//构造增量旋转  //（用的这个，在普通互补融合滤波基础上增加了磁力计补偿）
#else
			d_angle[i] = (gyr[i] + (vec_err[i]  + vec_err_i[i]) * kp_use ) * dT / 2 ;
			//（这个没用，普通的互补融合滤波，用加速度计pi控制器输出补偿陀螺仪）
#endif
		}
    // 计算姿态。

    imu->w = imu->w            - imu->x*d_angle[X] - imu->y*d_angle[Y] - imu->z*d_angle[Z];
    imu->x = imu->w*d_angle[X] + imu->x            + imu->y*d_angle[Z] - imu->z*d_angle[Y];
    imu->y = imu->w*d_angle[Y] - imu->x*d_angle[Z] + imu->y            + imu->z*d_angle[X];
    imu->z = imu->w*d_angle[Z] + imu->x*d_angle[Y] - imu->y*d_angle[X] + imu->z;
		
		q_norm_l = my_sqrt_reciprocal(imu->w*imu->w + imu->x*imu->x + imu->y*imu->y + imu->z*imu->z);
    imu->w *= q_norm_l;
    imu->x *= q_norm_l;
    imu->y *= q_norm_l;
    imu->z *= q_norm_l;
		

  
  /////////////////////修正开关///////////////////////////
#ifdef USE_MAG
		if(state->M_fix_en==0)//磁力
		{
			mkp_use = 0;//不修正
			state->M_reset = 0;//罗盘修正不复位，清除复位标记
		}
		else
		{
			if(state->M_reset)//
			{
				//通过增量进行对准
				mkp_use = 10.0f;
				if(mag_yaw_err != 0 && ABS(mag_yaw_err)<0.02f)
				{
					state->M_reset = 0;//误差小于2的时候，清除复位标记
				}
			}
			else
			{
				mkp_use = state->mkp; //正常修正
			}
		}
#endif
		
		if(state->G_fix_en==0)//重力方向修正 此变量一直为1，重力方向是一直要修正的
		{
			kp_use = 0;//不修正
		}
		else
		{
			if(state->G_reset == 0)//正常修正
			{			
				kp_use = state->gkp;
				ki_use = state->gki;
			}
			else//快速修正，通过增量进行对准  //飞机刚刚启动，加大kp快速修正，通过增量进行对准
			{
				kp_use = 10.0f;
				ki_use = 0.0f;
//				imu->est_speed_w[X] = imu->est_speed_w[Y] = 0;
//				imu->est_acc_w[X] = imu->est_acc_w[Y] = 0;
//				imu->est_acc_h[X] = imu->est_acc_h[Y] =0;
				
				//计算静态误差是否缩小
//				imu_reset_val += (ABS(vec_err[X]) + ABS(vec_err[Y])) *1000 *dT;
//				imu_reset_val -= 0.01f;
				imu_reset_val = (ABS(vec_err[X]) + ABS(vec_err[Y]));
				
				imu_reset_val = LIMIT(imu_reset_val,0,1.0f);
				
				if((imu_reset_val < 0.05f) && (state->M_reset == 0))  //校准状态下误差已经很小了
				{
					//计时
					reset_cnt += 2;
					if(reset_cnt>400)
					{
						reset_cnt = 0;
						state->G_reset = 0;//已经对准，清除复位标记
					}
				}
				else
				{
					reset_cnt = 0;
				}
			}
		}
}

static float t_temp;
void calculate_RPY()  //将变换矩阵转化为欧拉角，单位为度
{
	///////////////////////输出姿态角///////////////////////////////
	
		t_temp = LIMIT(1 - my_pow(att_matrix[2][0]),0,1);
		
		//imu_data.pit = asin(2*q1q3 - 2*q0q2)*57.30f;
	
		if(ABS(imu_data.z_vec[Z])>0.05f)//避免奇点的运算
		{
			imu_data.pit =  fast_atan2(att_matrix[2][0],my_sqrt(t_temp))*57.30f;
			imu_data.rol =  fast_atan2(att_matrix[2][1], att_matrix[2][2])*57.30f; 
			imu_data.yaw = -fast_atan2(att_matrix[1][0], att_matrix[0][0])*57.30f; 
		}
}


/******************* (C) COPYRIGHT 2016 ANO TECH *****END OF FILE************/

