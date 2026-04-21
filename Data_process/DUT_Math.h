#ifndef __DUT_MATH_H__
#define __DUT_MATH_H__
#include "main.h"
#include <math.h>

typedef struct {
    float x;
    float y;
    float z;
} Vector3f_t;
/*定义常数PI*/
#define ONE_PI   (3.14159265)
#define TWO_PI   (2.0 * 3.14159265)

/*定义弧度与角度相互转化的常数*/
#define RAD_PER_DEG     0.017453293f
#define DEG_PER_RAD     57.29577951f

/*定义一些简单的函数*/

/*符号函数*/
#define my_sign(x) ( ((x) > 1e-6f) ? 1:( ((x)<-1e-6f) ? -1 : 0) )
/*三维向量长度计算*/
#define my_3_norm(x,y,z) (my_sqrt(my_pow((x)) + my_pow((y)) + my_pow((z))))
/*二维向量长度计算*/
#define my_2_norm(x,y) (my_sqrt(my_pow((x)) + my_pow((y))))
/*平方计算*/
#define my_pow(a) ((a)*(a))
/*安全的除法计算，如果除以0就输出safe_value，否则正常输出结果*/
#define safe_div(numerator,denominator,safe_value) ( (denominator == 0)? (safe_value) : ((numerator)/(denominator)) )
/*计算绝对值*/
#define ABS(x) ( (x)>0?(x):-(x) )
/*限幅函数*/
#define LIMIT( x,min,max ) ( ((x) <= (min)) ? (min) : ( ((x) > (max))? (max) : (x) ) )
/*变化限幅函数，x为原来的值，y为新输入的值，返回变化限幅的值*/
#define DELTA_LIMIT(x,dl,y) (y) += (LIMIT(((x) - (y)),-dl,dl))

/*最小值*/
#define _MIN(a, b) ((a) < (b) ? (a) : (b))
/*最大值*/
#define _MAX(a, b) ((a) > (b) ? (a) : (b))



/*快速计算平方根倒数*/
float my_sqrt_reciprocal(float number);
/*快速计算平方根*/
float my_sqrt(float number);
/*快速计算反正切*/
float fast_atan2(float y, float x);
/*快速计算反正切*/
float my_atan(float x, float y);
/*快速计算sin*/
double my_sin(double rad);	
/*快速计算cos*/
float my_cos(double rad);
/*死区函数*/
float my_deadzone(float x,float ref,float zoom);
/*长度限幅，输入为二维向量（in1，in2），限幅在limit长度以内，方向不变*/
void length_limit(float in1,float in2,float limit,float out[2]);
/*计算二维向量×积*/
float vec_2_cross_product(float in1[2],float in2[2]);
/*计算二维向量·积*/
float vec_2_dot_product(float in1[2],float in2[2]);
/*计算矩阵的逆*/
void inverse_matrix(float a[3][3],float ans[3][3]);

/*新增函数5*5*/
/*计算矩阵的逆5*5*/
int matrix_inverse_5x5(float A[5][5], float invA[5][5]);
float calc_determinant(float A[5][5], float aug[5][10]);
/*矩阵乘法*/
void matrix_multiplication755(float a[7][5], float b[5][5],float ans [7][5]);
void matrix_multiplication575(float a[5][7], float b[7][5], float ans [5][5]);
void matrix_multiplication775(float a[7][7], float b[7][5], float ans [7][5]);
void matrix_transpose(float a[5][7], float b[7][5]);
void matrix_multiplication(float a[3][3], float b[3][3], float ans[3][3]);
float clamp_lower(float value, float min);
/*3维向量长度*/
void matrix_transpose6(float a[5][6], float b[6][5]);
void matrix_multiplication665(float a[6][6], float b[6][5], float ans [6][5]);
void matrix_multiplication565(float a[5][6], float b[6][5], float ans [5][5]);
void matrix_multiplication655(float a[6][5], float b[5][5], float ans [6][5]);

float Pythagorous3(float a, float b, float c);
/*Levenberg-Marquardt算法求解传感器误差方程，得到校准参数*/
void LevenbergMarquardt(Vector3f_t inputData[6], Vector3f_t* offset, Vector3f_t* scale, float initBeta[6], float length);
#endif

