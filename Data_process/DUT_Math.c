/******************** +++++++++++++++++++++++++++ ********************************
 * 描述    ：快速计算
**********************************************************************************/

#include "DUT_Math.h"

/******************************************************************************
* 函  数：float my_sqrt_reciprocal(float number)
* 功  能：快速计算平方根倒数
* 参  数：	number：要开平方的数
* 返回值：	number的平方根倒数
* 备  注：无
* 示  例：a = my_sqrt_reciprocal(b);
*******************************************************************************/
float my_sqrt_reciprocal(float number)
{
	long i;
	float x, y;

	x = number * 0.5F;
	y = number;
	i = * ( long * ) &y;
	i = 0x5f3759df - ( i >> 1 );

	y = * ( float * ) &i;
	y = y * ( 1.5f - ( x * y * y ) );
	y = y * ( 1.5f - ( x * y * y ) );
	
	return y;
}
/******************************************************************************
* 函  数：float my_sqrt(float number)
* 功  能：快速计算平方根
* 参  数：	number：要开平方的数
* 返回值：	number的平方根倒数
* 备  注：无
* 示  例：a = my_sqrt(b);
*******************************************************************************/
float my_sqrt(float number)
{
	if (number<0.0f)
	{
	return 0.0f;
	}
	else
	{return number * my_sqrt_reciprocal(number);}
}
/*arctan的查表数据，输出的数据范围为0~PI/4*/
const float fast_atan_table[257] = 
{
	0.000000e+00, 3.921549e-03, 7.842976e-03, 1.176416e-02,
	1.568499e-02, 1.960533e-02, 2.352507e-02, 2.744409e-02,
	3.136226e-02, 3.527947e-02, 3.919560e-02, 4.311053e-02,
	4.702413e-02, 5.093629e-02, 5.484690e-02, 5.875582e-02,
	6.266295e-02, 6.656816e-02, 7.047134e-02, 7.437238e-02,
	7.827114e-02, 8.216752e-02, 8.606141e-02, 8.995267e-02,
	9.384121e-02, 9.772691e-02, 1.016096e-01, 1.054893e-01,
	1.093658e-01, 1.132390e-01, 1.171087e-01, 1.209750e-01,
	1.248376e-01, 1.286965e-01, 1.325515e-01, 1.364026e-01,
	1.402496e-01, 1.440924e-01, 1.479310e-01, 1.517652e-01,
	1.555948e-01, 1.594199e-01, 1.632403e-01, 1.670559e-01,
	1.708665e-01, 1.746722e-01, 1.784728e-01, 1.822681e-01,
	1.860582e-01, 1.898428e-01, 1.936220e-01, 1.973956e-01,
	2.011634e-01, 2.049255e-01, 2.086818e-01, 2.124320e-01,
	2.161762e-01, 2.199143e-01, 2.236461e-01, 2.273716e-01,
	2.310907e-01, 2.348033e-01, 2.385093e-01, 2.422086e-01,
	2.459012e-01, 2.495869e-01, 2.532658e-01, 2.569376e-01,
	2.606024e-01, 2.642600e-01, 2.679104e-01, 2.715535e-01,
	2.751892e-01, 2.788175e-01, 2.824383e-01, 2.860514e-01,
	2.896569e-01, 2.932547e-01, 2.968447e-01, 3.004268e-01,
	3.040009e-01, 3.075671e-01, 3.111252e-01, 3.146752e-01,
	3.182170e-01, 3.217506e-01, 3.252758e-01, 3.287927e-01,
	3.323012e-01, 3.358012e-01, 3.392926e-01, 3.427755e-01,
	3.462497e-01, 3.497153e-01, 3.531721e-01, 3.566201e-01,
	3.600593e-01, 3.634896e-01, 3.669110e-01, 3.703234e-01,
	3.737268e-01, 3.771211e-01, 3.805064e-01, 3.838825e-01,
	3.872494e-01, 3.906070e-01, 3.939555e-01, 3.972946e-01,
	4.006244e-01, 4.039448e-01, 4.072558e-01, 4.105574e-01,
	4.138496e-01, 4.171322e-01, 4.204054e-01, 4.236689e-01,
	4.269229e-01, 4.301673e-01, 4.334021e-01, 4.366272e-01,
	4.398426e-01, 4.430483e-01, 4.462443e-01, 4.494306e-01,
	4.526070e-01, 4.557738e-01, 4.589307e-01, 4.620778e-01,
	4.652150e-01, 4.683424e-01, 4.714600e-01, 4.745676e-01,
	4.776654e-01, 4.807532e-01, 4.838312e-01, 4.868992e-01,
	4.899573e-01, 4.930055e-01, 4.960437e-01, 4.990719e-01,
	5.020902e-01, 5.050985e-01, 5.080968e-01, 5.110852e-01,
	5.140636e-01, 5.170320e-01, 5.199904e-01, 5.229388e-01,
	5.258772e-01, 5.288056e-01, 5.317241e-01, 5.346325e-01,
	5.375310e-01, 5.404195e-01, 5.432980e-01, 5.461666e-01,
	5.490251e-01, 5.518738e-01, 5.547124e-01, 5.575411e-01,
	5.603599e-01, 5.631687e-01, 5.659676e-01, 5.687566e-01,
	5.715357e-01, 5.743048e-01, 5.770641e-01, 5.798135e-01,
	5.825531e-01, 5.852828e-01, 5.880026e-01, 5.907126e-01,
	5.934128e-01, 5.961032e-01, 5.987839e-01, 6.014547e-01,
	6.041158e-01, 6.067672e-01, 6.094088e-01, 6.120407e-01,
	6.146630e-01, 6.172755e-01, 6.198784e-01, 6.224717e-01,
	6.250554e-01, 6.276294e-01, 6.301939e-01, 6.327488e-01,
	6.352942e-01, 6.378301e-01, 6.403565e-01, 6.428734e-01,
	6.453808e-01, 6.478788e-01, 6.503674e-01, 6.528466e-01,
	6.553165e-01, 6.577770e-01, 6.602282e-01, 6.626701e-01,
	6.651027e-01, 6.675261e-01, 6.699402e-01, 6.723452e-01,
	6.747409e-01, 6.771276e-01, 6.795051e-01, 6.818735e-01,
	6.842328e-01, 6.865831e-01, 6.889244e-01, 6.912567e-01,
	6.935800e-01, 6.958943e-01, 6.981998e-01, 7.004964e-01,
	7.027841e-01, 7.050630e-01, 7.073330e-01, 7.095943e-01,
	7.118469e-01, 7.140907e-01, 7.163258e-01, 7.185523e-01,
	7.207701e-01, 7.229794e-01, 7.251800e-01, 7.273721e-01,
	7.295557e-01, 7.317307e-01, 7.338974e-01, 7.360555e-01,
	7.382053e-01, 7.403467e-01, 7.424797e-01, 7.446045e-01,
	7.467209e-01, 7.488291e-01, 7.509291e-01, 7.530208e-01,
	7.551044e-01, 7.571798e-01, 7.592472e-01, 7.613064e-01,
	7.633576e-01, 7.654008e-01, 7.674360e-01, 7.694633e-01,
	7.714826e-01, 7.734940e-01, 7.754975e-01, 7.774932e-01,
	7.794811e-01, 7.814612e-01, 7.834335e-01, 7.853983e-01,
	7.853983e-01
};
/*TAN_MAP_RES为arctan表中最小的角度，小于该角度时利用arctan=x的近似作运算*/
#define TAN_MAP_RES     0.003921569f
/*TAN_MAP_SIZE为表的长度*/
#define TAN_MAP_SIZE    256
/******************************************************************************
* 函  数：float fast_atan2(float y, float x) 
* 功  能：快速计算反正切
* 参  数：	x,y:反正切的坐标值
* 返回值：	计算结果，范围-PI~PI
* 备  注：无
* 示  例：result = fast_atan2(y, x);
*******************************************************************************/
float fast_atan2(float y, float x) 
{
	float x_abs, y_abs, z;
	float alpha, angle, base_angle;
	int index;

	/* don't divide by zero! */
	if ((y == 0.0f) && (x == 0.0f))
		angle = 0.0f;
	else 
	{
		/* normalize to +/- 45 degree range */
		y_abs = ABS(y);
		x_abs = ABS(x);
		//z = (y_abs < x_abs ? y_abs / x_abs : x_abs / y_abs);
		if (y_abs < x_abs)
			z = y_abs / x_abs;
		else
			z = x_abs / y_abs;
		/* when ratio approaches the table resolution, the angle is */
		/*      best approximated with the argument itself...       */
		if (z < TAN_MAP_RES)
			base_angle = z;
		else 
		{
			/* find index and interpolation value */
			alpha = z * (float) TAN_MAP_SIZE - .5f;
			index = (int) alpha;
			alpha -= (float) index;
			/* determine base angle based on quadrant and */
			/* add or subtract table value from base angle based on quadrant */
			base_angle = fast_atan_table[index];
			base_angle += (fast_atan_table[index + 1] - fast_atan_table[index]) * alpha;
		}

		if (x_abs > y_abs) 
		{        /* -45 -> 45 or 135 -> 225 */
			if (x >= 0.0f) 
			{           /* -45 -> 45 */
				if (y >= 0.0f)
					angle = base_angle;   /* 0 -> 45, angle OK */
				else
					angle = -base_angle;  /* -45 -> 0, angle = -angle */
			} 
			else
			{                  /* 135 -> 180 or 180 -> -135 */
				angle = 3.14159265358979323846;

				if (y >= 0.0f)
					angle -= base_angle;  /* 135 -> 180, angle = 180 - angle */
				else
					angle = base_angle - angle;   /* 180 -> -135, angle = angle - 180 */
			}
		} 
		else 
		{                    /* 45 -> 135 or -135 -> -45 */
			if (y >= 0.0f) 
			{           /* 45 -> 135 */
				angle = 1.57079632679489661923;

				if (x >= 0.0f)
					angle -= base_angle;  /* 45 -> 90, angle = 90 - angle */
				else
					angle += base_angle;  /* 90 -> 135, angle = 90 + angle */
			} 
			else
			{                  /* -135 -> -45 */
				angle = -1.57079632679489661923;

				if (x >= 0.0f)
					angle += base_angle;  /* -90 -> -45, angle = -90 + angle */
				else
					angle -= base_angle;  /* -135 -> -90, angle = -90 - angle */
			}
		}
	}

#ifdef ZERO_TO_TWOPI
	if (angle < 0)
		return (angle + TWOPI);
	else
		return (angle);
#else
	return (angle);
#endif
}
/*与上函数相同*/
float my_atan(float x, float y)
{
	return fast_atan2(y, x);
}
/**********************************************************************************************************
*函 数 名: Matrix3MulVector3
*功能说明: 三维矩阵与三维向量相乘
*形    参: 三维矩阵 三维向量
*返 回 值: 乘积
**********************************************************************************************************/
Vector3f_t Matrix3MulVector3(float* m, Vector3f_t vector)
{
    Vector3f_t v_tmp;

    v_tmp.x = m[0] * vector.x + m[1] * vector.y + m[2] * vector.z;
    v_tmp.y = m[3] * vector.x + m[4] * vector.y + m[5] * vector.z;
    v_tmp.z = m[6] * vector.x + m[7] * vector.y + m[8] * vector.z;

    return v_tmp;
}
/**********************************************************************************************************
*函 数 名: EulerAngleToDCM
*功能说明: 欧拉角转方向余弦矩阵（参考系到机体系）
*形    参: 欧拉角 矩阵指针
*返 回 值: 无
**********************************************************************************************************/
void EulerAngleToDCM(Vector3f_t angle, float* dcM)
{
    Vector3f_t cos, sin;

    cos.x = cosf(angle.x);
    cos.y = cosf(angle.y);
    cos.z = cosf(angle.z);
    sin.x = sinf(angle.x);
    sin.y = sinf(angle.y);
    sin.z = sinf(angle.z);

    dcM[0] = cos.y * cos.z;
    dcM[1] = sin.z * cos.x + sin.x * sin.y * cos.z;
    dcM[2] = -sin.x * sin.z + sin.y * cos.x * cos.z;
    dcM[3] = -sin.z * cos.y;
    dcM[4] = cos.x * cos.z - sin.x * sin.y * sin.z;
    dcM[5] = -sin.x * cos.z - sin.y * sin.z * cos.x;
    dcM[6] = -sin.y;
    dcM[7] = sin.x * cos.y;
    dcM[8] = cos.x * cos.y;
}

/**********************************************************************************************************
*函 数 名: VectorRotateToBodyFrame
*功能说明: 三维向量旋转至机体系
*形    参: 三维向量 角度变化量（弧度）
*返 回 值: 旋转后的三维向量
**********************************************************************************************************/
Vector3f_t VectorRotateToBodyFrame(Vector3f_t vector, Vector3f_t deltaAngle)
{
    float dcMat[9];

    //欧拉角转为方向余弦矩阵
    EulerAngleToDCM(deltaAngle, dcMat);

    //方向余弦矩阵乘以向量，得到旋转后的新向量
    return Matrix3MulVector3(dcMat, vector);
}
/******************************************************************************
* 函  数：double mx_sin(double rad)
* 功  能：快速计算sin
* 参  数：	rad：输入量，单位为弧度，范围为-PI~PI
* 返回值：	计算结果
* 备  注：无
* 示  例：x = mx_sin(rad);
*******************************************************************************/
double mx_sin(double rad)
{   
	double sine;
	if (rad < 0)
		sine = rad*(1.27323954f + 0.405284735f * rad);
	else
		sine = rad * (1.27323954f - 0.405284735f * rad);
	if (sine < 0)
		sine = sine*(-0.225f * (sine + 1) + 1);
	else
		sine = sine * (0.225f *( sine - 1) + 1);
	return sine;
}
/******************************************************************************
* 函  数：double my_sin(double rad)
* 功  能：快速计算sin
* 参  数：	rad：输入量，单位为弧度，范围为-PI~2*PI
* 返回值：	计算结果
* 备  注：无
* 示  例：x = my_sin(rad);
*******************************************************************************/
double my_sin(double rad)
{
	signed char flag_ = 1;

	if (rad >= ONE_PI)
	{
		rad -= ONE_PI;
		flag_ = -1;
	}
	return mx_sin(rad) * flag_;
}
/******************************************************************************
* 函  数：double mx_cos(double rad)
* 功  能：快速计算cos
* 参  数：	rad：输入量，单位为弧度，范围为-PI~2*PI
* 返回值：	计算结果
* 备  注：无
* 示  例：x = my_cos(rad);
*******************************************************************************/
float my_cos(double rad)
{
	signed char _flag = 1;
	rad += ONE_PI/2.0;

	if (rad >= ONE_PI)
	{
		_flag = -1;
		rad -= ONE_PI;
	}
	return my_sin(rad)*_flag;
}
/******************************************************************************
* 函  数：float my_deadzone(float x,float ref,float zoom)
* 功  能：死区函数
* 参  数：	x：输入的数据
*			ref：死区的中心
*			zoom：死区的宽度
* 返回值：	计算结果
* 备  注：无
* 示  例：result = my_deadzone(x, ref, zoom);
*******************************************************************************/
float my_deadzone(float x,float ref,float zoom)
{
	float t;
	if(x>ref)
	{
		t = x - zoom;
		if(t<ref)
		{
			t = ref;
		}
	}
	else
	{
		t = x + zoom;
		if(t>ref)
		{
			t = ref;
		}
	}
  return (t);
}
/******************************************************************************
* 函  数：void length_limit(float in1,float in2,float limit,float out[2])
* 功  能：长度限幅，输入为二维向量（in1，in2），限幅在limit长度以内，方向不变
* 参  数：	in1；in2：输入的二维向量
*			limit：限幅的长度
*			out：输出的数据
* 返回值：无
* 备  注：无
* 示  例：length_limit(&speed_set_tmp[X],&speed_set_tmp[Y],fc_stv.vel_limit_xy,fs.speed_set_h_cms);
*******************************************************************************/
void length_limit(float in1,float in2,float limit,float out[2])
{
	float l = my_2_norm(in1,in2);
	float l_lim = LIMIT(l,0,limit);
	
	if(l==0)
	{
		out[0] = out[1] = 0;
	}
	else
	{
		out[0] = l_lim/l *in1;
		out[1] = l_lim/l *in2;
	}
}
/******************************************************************************
* 函  数：float vec_2_cross_product(float in1[2],float in2[2])
* 功  能：计算二维向量×积
* 参  数：	in1[2];in2[2]:输入向量的值
* 返回值：向量的×积
* 备  注：无
* 示  例：mag_yaw_err = vec_2_cross_product(mag_2d_w_vec[1],mag_2d_w_vec[0]);
*******************************************************************************/
float vec_2_cross_product(float in1[2],float in2[2]) //正负为in1->in2 夹角逆时针
{
	return (in1[0] *in2[1] - in1[1] *in2[0]);
}
/******************************************************************************
* 函  数：float vec_2_dot_product(float in1[2],float in2[2])
* 功  能：计算二维向量·积
* 参  数：	in1[2];in2[2]:输入向量的值
* 返回值：向量的·积
* 备  注：无
* 示  例：mag_err_dot_prudoct = vec_2_dot_product(mag_2d_w_vec[1],mag_2d_w_vec[0]);
*******************************************************************************/
float vec_2_dot_product(float in1[2],float in2[2]) //正负为in1->in2 夹角（空间实际夹角）
{
	return (in1[0]*in2[0] + in1[1]*in2[1]);
}
/******************************************************************************
* 函  数：void temp(double aa[],double bb[])
* 功  能：交换数组指定的两行，即进行行变换（具体为行交换）
* 参  数：double aa[],double bb[]
* 返回值：无
* 备  注：无
* 示  例：temp(a[1],a[2]);交换第二行和第三行
*******************************************************************************/   
void temp(float aa[],float bb[],int n)  
{  //交换数组指定的两行，即进行行变换（具体为行交换）  
    int i;  
    float temp1;  
    for(i=0; i<n; i++)  
    {  
        temp1 = aa[i];  
        aa[i] = bb[i];  
        bb[i] = temp1;   
    }    
}  
/******************************************************************************
* 函  数：double fun(double array[3][3]) 
* 功  能：计算输入矩阵的行列式
* 参  数：array矩阵 大小3*3
* 返回值：输入矩阵的行列式
* 备  注：无
* 示  例：det = fun(a);
*******************************************************************************/   
float fun(float array[3][3])  
{     
    int ii,jj,k,u;  
		int iter = 0;
    float det1=1,yin;  
  /*化为上三角矩阵*/
    for(ii=0; ii<3; ii++)  
    {     
        if(array[ii][ii] == 0)   
				{
						for(jj=ii;jj<3;jj++)  
            {    
                if(array[jj][ii] != 0) 
									{
                    temp(array[ii],array[jj],3);//交换两行   
										iter++;
									}
            }  
				}
        for(k=ii+1; k<3; k++)  
        {    
            yin = -1 * array[k][ii] / array[ii][ii];  
            for(u=0; u<3; u++)  
            {  
                array[k][u] = array[k][u] + array[ii][u] * yin;   
            }  
        }  
   }  
	/*对角线相乘*/	
  for(ii=0;ii<3;ii++)  
      det1 = det1 * array[ii][ii];  
  if(iter % 2 == 1)
	  det1 = -det1;
    return (det1);      //返回行列式的值  
} 


/******************************************************************************
* 函  数：void  inverse_matrix(double a[3][3],double ans[3][3])
* 功  能：计算矩阵的逆矩阵
* 参  数：double a[3][3],double ans[3][3]   a -->求逆矩阵  ans -->逆矩阵
* 返回值：无
* 备  注：无
* 示  例：inverse_matrix(samples_temp, samples_temp_inverse);
*******************************************************************************/ 
void  inverse_matrix(float a[3][3],float ans[3][3])  
{
	  int const n=3;
		int i,j,k,u;
		float yinzhi,bb,b[3][6],det1; 
    for(i=0;i<n;i++)  //初始化一个辅助矩阵  
        for(j=0;j<2*n;j++)  
            b[i][j]=0;  
     
    //把矩阵a复制给矩阵b  
        for(i=0;i<n;i++)  
          for(j=0;j<n;j++)  
             b[i][j]=a[i][j]; 
		  
       for(j=0;j<n;j++)  
           b[j][n+j]=1;  

 /*化为上三角矩阵*/
   for(i=0;i<n;i++)  
   {   
	   // b[i][i] 等于 0 的情况
       if(b[i][i]==0)   
       for(j=i;j<n;j++)  
       {    
           if(b[j][i]!=0)  
             temp(b[i],b[j],2*n);  //交换两行   
       }  
	   // b[i][i] 不等于 0 的情况
       for(k=i+1;k<n;k++)  
       {   
           yinzhi = -1 * b[k][i] / b[i][i];  
           for(u=0; u < 2*n; u++)  
           {   
              b[k][u] = b[k][u] + b[i][u] * yinzhi;  
           }  
      }   
   }  
 
 
   det1 = fun(a);//  获取行列式的值  

   
   if(det1 != 0)  
   {   
        for(i=0; i<n; i++)    //左矩阵 的对角线 全部 转化为  1
        {  
             bb = b[i][i];   //  bb 不会等于0 因为对角线有有一个为0 说明行列式的值为零，
             for(j=0; j<2*n; j++)  
                b[i][j] = b[i][j] / bb;  
        }  
        for(i=n-1; i>0; i--)  
        for(k=0; k<i; k++)  
        {  
            bb = b[k][i];  
            for(u=0; u<2*n; u++)  
                b[k][u] = b[k][u] - bb*b[i][u];  
        }  
   }  

  
   for(i=0; i<n; i++)  
     for(j=0; j<n; j++)  
         ans[i][j] = b[i][j+n];   
}



// 浮点数精度阈值（判定行列式是否为0）
#define EPS 1e-10

/**
 * @brief 计算5×5矩阵的行列式（基于高斯消元，同时为逆矩阵计算做准备）
 * @param A 输入矩阵（DIM×DIM）
 * @param aug 增广矩阵（DIM×2*DIM，前DIM列存A的行变换结果，后DIM列存单位矩阵）
 * @return 行列式值（若返回0且矩阵非零，说明奇异）
 */
float calc_determinant(float A[5][5], float aug[5][10]) {
    // 初始化增广矩阵：前5列=A，后5列=单位矩阵
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            aug[i][j] = A[i][j];
            aug[i][j+5] = (i == j) ? 1.0 : 0.0; // 单位矩阵初始化
        }
    }

    float det = 1.0; // 行列式初始值（单位矩阵行列式为1）
    int row_swap_count = 0; // 行交换次数（影响行列式符号）

    // 高斯消元：按列处理，将前5列化为上三角矩阵
    for (int col = 0; col < 5; col++) {
        // 步骤1：选主元（当前列绝对值最大的元素所在行）
        int pivot_row = col;
        for (int i = col; i < 5; i++) {
            if (fabs(aug[i][col]) > fabs(aug[pivot_row][col])) {
                pivot_row = i;
            }
        }

        // 若主元接近0，矩阵奇异（行列式为0）
        if (fabs(aug[pivot_row][col]) < EPS) {
            return 0.0;
        }

        // 步骤2：交换当前行与主元行（若需交换）
        if (pivot_row != col) {
            for (int j = 0; j < 10; j++) {
                float temp = aug[col][j];
                aug[col][j] = aug[pivot_row][j];
                aug[pivot_row][j] = temp;
            }
            row_swap_count++; // 行交换次数为奇数时，行列式变号
        }

        // 步骤3：记录主元（用于后续计算行列式），并将主元行缩放为“主元=1”
        float pivot = aug[col][col];
        det *= pivot; // 上三角矩阵行列式=对角线元素乘积
        for (int j = col; j < 10; j++) {
            aug[col][j] /= pivot; // 主元行除以主元，使当前列元素为1
        }

        // 步骤4：消去其他行的当前列元素（化为上三角后继续消为单位矩阵）
        for (int i = 0; i < 5; i++) {
            if (i != col && fabs(aug[i][col]) > EPS) {
                float factor = aug[i][col]; // 消元因子
                for (int j = col; j < 10; j++) {
                    aug[i][j] -= factor * aug[col][j]; // 其他行减去因子×主元行
                }
            }
        }
    }

    // 行交换次数为奇数时，行列式符号反转
    if (row_swap_count % 2 != 0) {
        det = -det;
    }
    return det;
}

/**
 * @brief 5×5矩阵求逆函数
 * @param A 输入矩阵（DIM×DIM，需为方阵）
 * @param invA 输出矩阵（DIM×DIM，存储逆矩阵，需提前分配空间）
 * @return 0：成功（矩阵可逆）；-1：失败（矩阵奇异或输入无效）
 */
int matrix_inverse_5x5(float A[5][5], float invA[5][5]) {
    float aug[5][10]; // 增广矩阵（5×10）
    float det;

    // 步骤1：计算行列式并初始化增广矩阵
    det = calc_determinant(A, aug);
    // 判定矩阵是否可逆（行列式接近0则不可逆）
    if (fabs(det) < EPS) {
        return 0;
    }

    // 步骤2：从增广矩阵中提取逆矩阵（后5列）
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            invA[i][j] = aug[i][j + 5];
        }
    }

    return 1;
}



void transpose_5x7_static(float A[5][7], float B[7][5]) {
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 7; j++) {
            B[j][i] = A[i][j];  // 直接写入静态数组B
        }
    }
}
/******************************************************************************
* 函  数：void matrix_multiplication(float a[3][3], float b[3][3], float ans[3][3])
* 功  能：矩阵乘法 矩阵a*矩阵b
* 参  数：float a[3][3], float b[3][3], float ans[3][3]
* 返回值：无
* 备  注：无
* 示  例：matrix_multiplication(initBeta, samples_temp_inverse, new_scale);
*******************************************************************************/ 
void matrix_multiplication(float a[3][3], float b[3][3], float ans[3][3])
{
	/*初始化*/
	for(int i=0;i<3;++i)
		for(int j=0;j<3;++j)
			ans[i][j]=0;
	
	for(int i=0;i<3;++i)
		for(int j=0;j<3;++j)
			for(int k=0;k<3;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	


/******************************************************************************
* 函  数：void matrix_multiplication(float a[3][3], float b[3][3], float ans[3][3])
* 功  能：矩阵乘法 矩阵a*矩阵b
* 参  数：float a[3][3], float b[3][3], float ans[3][3]
* 返回值：无
* 备  注：无
* 示  例：matrix_multiplication(initBeta, samples_temp_inverse, new_scale);
*******************************************************************************/ 
void matrix_multiplication755(float a[7][5], float b[5][5],float ans [7][5])
{
	/*初始化*/
	for (int i = 0; i < 7; i++) {
        for (int j = 0; j < 5; j++) {
            ans[i][j] = 0.0f;
        }
    }
	
	for(int i=0;i<7;++i)
		for(int j=0;j<5;++j)
			for(int k=0;k<5;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	

void matrix_multiplication575(float a[5][7], float b[7][5], float ans [5][5])
{
	/*初始化*/
		for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            ans[i][j] = 0.0f;
        }
    }
	for(int i=0;i<5;++i)
		for(int j=0;j<7;++j)
			for(int k=0;k<5;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	


void matrix_multiplication775(float a[7][7], float b[7][5], float ans [7][5])
{
	/*初始化*/
			for (int i = 0; i < 7; i++) {
        for (int j = 0; j < 5; j++) {
            ans[i][j] = 0.0f;
        }
    }
			
	for(int i=0;i<7;++i)
		for(int j=0;j<7;++j)
			for(int k=0;k<5;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	


void matrix_multiplication665(float a[6][6], float b[6][5], float ans [6][5])
{
	/*初始化*/
			for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 5; j++) {
            ans[i][j] = 0.0f;
        }
    }
			
	for(int i=0;i<6;++i)
		for(int j=0;j<6;++j)
			for(int k=0;k<5;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	



void matrix_multiplication565(float a[5][6], float b[6][5], float ans [5][5])
{
	/*初始化*/
			for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 5; j++) {
            ans[i][j] = 0.0f;
        }
    }
			
	for(int i=0;i<5;++i)
		for(int j=0;j<6;++j)
			for(int k=0;k<5;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	


void matrix_multiplication655(float a[6][5], float b[5][5], float ans [6][5])
{
	/*初始化*/
			for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 5; j++) {
            ans[i][j] = 0.0f;
        }
    }
			
	for(int i=0;i<6;++i)
		for(int j=0;j<5;++j)
			for(int k=0;k<5;++k)
			{
					ans[i][k]+=a[i][j]*b[j][k];
			}
}	

/**********************************************************************************************************
*函 数 名: matrix_transpose
*功能说明: 转置
*形    参: 变量a 变量b
**********************************************************************************************************/
void matrix_transpose(float a[5][7], float b[7][5]) {
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 7; j++) {
            b[j][i] = a[i][j];  // 核心：行变列，列变行
        }
    }
}



/**********************************************************************************************************
*函 数 名: matrix_transpose
*功能说明: 转置
*形    参: 变量a 变量b
**********************************************************************************************************/
void matrix_transpose6(float a[5][6], float b[6][5]) {
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 6; j++) {
            b[j][i] = a[i][j];  // 核心：行变列，列变行
        }
    }
}
/**********************************************************************************************************
*函 数 名: Pythagorous3
*功能说明: 3维向量长度
*形    参: 变量a 变量b 变量c
*返 回 值: 模值大小
**********************************************************************************************************/
float Pythagorous3(float a, float b, float c)
{
    return my_sqrt(a*a+b*b+c*c);
}

/**********************************************************************************************************
*函 数 名: constrainFloat
*功能说明: 浮点型限幅
*形    参: 输入值 限幅下限 限幅上限
*返 回 值: 限幅后的值
**********************************************************************************************************/
float ConstrainFloat(float amt, float low, float high)
{
    if (isnan(amt))
    {
        return (low+high)*0.5f;
    }
    return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}

double lm_lambda;

static void UpdateMatrices(float dS[6], float JS[6][6], float beta[6], float data[3]);
static void ResetMatrices(float dS[6], float JS[6][6]);
static void GaussEliminateSolveDelta(float dS[6], float JS[6][6], float delta[6]);

/**********************************************************************************************************
*函 数 名: LevenbergMarquardt
*功能说明: Levenberg-Marquardt算法求解传感器误差方程，得到校准参数
*形    参: 传感器采样数据（6组） 零偏误差指针 比例误差指针 方程初解 数据向量长度
*返 回 值: 无
**********************************************************************************************************/
void LevenbergMarquardt(Vector3f_t inputData[6], Vector3f_t* offset, Vector3f_t* scale, float initBeta[6], float length)
{
    uint32_t cnt    = 0;
    double   eps    = 1e-10;
    double   change = 100.0;
    double   changeTemp = 100.0;
    float    data[3];
    float    beta[6];      //方程解
    float    delta[6];     //迭代步长
    float    JtR[6];       //梯度矩阵
    float    JtJ[6][6];    //海森矩阵

    //方程解赋初值
    for(uint8_t i=0; i<6; i++)
    {
        beta[i] = initBeta[i];
    }

    //LM因子初始化
    lm_lambda = 0.1;

    //开始迭代，当迭代步长小于eps时结束计算，得到方程近似最优解
    while(change > eps)
    {
        //矩阵初始化
        ResetMatrices(JtR, JtJ);

        //计算误差方程函数的梯度JtR和海森矩阵JtJ
        for(uint8_t i=0; i<6; i++)
        {
            data[0] = inputData[i].x;
            data[1] = inputData[i].y;
            data[2] = inputData[i].z;
            UpdateMatrices(JtR, JtJ, beta, data);
        }

        //高斯消元法求解方程：(JtJ + lambda*I) * delta = JtR，得到delta
        GaussEliminateSolveDelta(JtR, JtJ, delta);

        //计算迭代步长
        changeTemp = delta[0]*delta[0] +
                     delta[0]*delta[0] +
                     delta[1]*delta[1] +
                     delta[2]*delta[2] +
                     delta[3]*delta[3] / (beta[3]*beta[3]) +
                     delta[4]*delta[4] / (beta[4]*beta[4]) +
                     delta[5]*delta[5] / (beta[5]*beta[5]);

        //根据步长大小更新LM因子
        //LM因子为0时，算法退化为高斯牛顿法，LM因子变大时，退化为步长较小的梯度下降法
        if(changeTemp < change)
        {
            //LM因子减小
            lm_lambda /= 3;

            //更新方程解
            for(uint8_t i=0; i<6; i++)
            {
                beta[i] -= delta[i];
            }

            change = changeTemp;
        }
        else
        {
            //LM因子增大
            lm_lambda *= 3;
            lm_lambda = ConstrainFloat(lm_lambda, 0, 1e10);
        }

        //限制迭代次数
        if(cnt++ > 1000)
            break;
    }

    //更新校准参数
    scale->x  = beta[3] * length;
    scale->y  = beta[4] * length;
    scale->z  = beta[5] * length;
    offset->x = beta[0];
    offset->y = beta[1];
    offset->z = beta[2];
}

/**********************************************************************************************************
*函 数 名: UpdateMatrices
*功能说明: 更新梯度与海森矩阵
*形    参: 梯度矩阵 海森矩阵 方程解 观测数据
*返 回 值: 无
**********************************************************************************************************/
static void UpdateMatrices(float JtR[6], float JtJ[6][6], float beta[6], float data[3])
{
    int16_t j, k;
    float dx, b;
    float residual = 1.0;
    float jacobian[6];

    //误差方程：residual = length2 - ((x-b0) * b3)2 + ((y-b1) * b4)2 + ((z-b2) * b5)2
    //前面对参数进行了归一化，所以这里的length == 1
    for(j=0; j<3; j++)
    {
        b = beta[3+j];
        dx = (float)data[j] - beta[j];
        //计算残差
        residual -= b*b*dx*dx;

        //计算雅可比矩阵
        jacobian[j] = 2.0f*b*b*dx;
        jacobian[3+j] = -2.0f*b*dx*dx;
    }

    for(j=0; j<6; j++)
    {
        //计算函数梯度
        JtR[j] += jacobian[j]*residual;

        for(k=0; k<6; k++)
        {
            //计算海森矩阵（简化形式，省略二阶偏导），即雅可比矩阵与其转置的乘积
            JtJ[j][k] += jacobian[j]*jacobian[k];
        }
    }
}

/**********************************************************************************************************
*函 数 名: ResetMatrices
*功能说明: 重置矩阵
*形    参: 梯度矩阵 海森矩阵
*返 回 值: 无
**********************************************************************************************************/
static void ResetMatrices(float JtR[6], float JtJ[6][6])
{
    int16_t j,k;
    for(j=0; j<6; j++)
    {
        JtR[j] = 0.0f;
        for(k=0; k<6; k++)
        {
            JtJ[j][k] = 0.0f;
        }
    }
}

/**********************************************************************************************************
*函 数 名: GaussEliminateSolveDelta
*功能说明: 高斯消元法求解方程: (JtJ + lambda*I) * delta = JtR
*形    参: 梯度矩阵 海森矩阵 delta
*返 回 值: 无
**********************************************************************************************************/

float clamp_lower(float value, float min) {
    // 三目运算符实现核心逻辑：如果value小于min则返回min，否则返回原value
    return (value < min) ? min : value;
}
static void GaussEliminateSolveDelta(float JtR[6], float JtJ[6][6], float delta[6])
{
    int16_t i,j,k;
    float mu;

    //加入LM因子
    for(i=0; i<6; i++)
    {
        JtJ[i][i] += lm_lambda;
    }

    //逐次消元，将线性方程组转换为上三角方程组
    for(i=0; i<6; i++)
    {
        //若JtJ[i][i]不为0，将该列在JtJ[i][i]以下的元素消为0
        for(j=i+1; j<6; j++)
        {
            mu = JtJ[i][j] / JtJ[i][i];
            if(mu != 0.0f)
            {
                JtR[j] -= mu * JtR[i];
                for(k=j; k<6; k++)
                {
                    JtJ[k][j] -= mu * JtJ[k][i];
                }
            }
        }
    }

    //回代得到方程组的解
    for(i=5; i>=0; i--)
    {
        JtR[i] /= JtJ[i][i];
        JtJ[i][i] = 1.0f;

        for(j=0; j<i; j++)
        {
            mu = JtJ[i][j];
            JtR[j] -= mu * JtR[i];
            JtJ[i][j] = 0.0f;
        }
    }

    for(i=0; i<6; i++)
    {
        delta[i] = JtR[i];
    }
}
