#ifndef _ADRC_H_
#define _ADRC_H_
#include <stdint.h>
class Fhan_Data
{
	public :	
float r;//时间尺度
float h;//ADRC系统积分时间
float w; //观测器带宽
float b0;//扰动补偿
float beta_1;//非线性组合参数
float beta_2;//u0=beta_1*e1+beta_2*e2+(beta_0*e0);
float alpha1;//u0=beta_1*fal(e1,alpha1,zeta)+beta_2*fal(e2,alpha2,zeta)
float alpha2;//0<alpha1<1<alpha2
float h0;
float zeta;//线性段的区间长度


/*****安排过度过程*******/
float x1;//跟踪微分期状态量
float x2;//跟踪微分期状态量微分项
//float r;//时间尺度
//float h;//ADRC系统积分时间
//uint16_t N0;//跟踪微分器解决速度超调h0=N*h

//float h0;
float fh;//最速微分加速度跟踪量
/*****扩张状态观测器*******/
/******已系统输出y和输入u来跟踪估计系统状态和扰动*****/
float z1;
float z2;
float z3;//根据控制对象输入与输出，提取的扰动信息
float e;//系统状态误差
float y;//系统输出量,实际数据
float speed; //系统实际速度
float fe;
float fe1;
float beta_01;
float beta_02;
float beta_03;
float eso_max;      //扰动补偿最值
float u_max;		//输出最值，根据a3飞控大飞机一般给到10，小飞机给到5
float k_angle;
float angle;
float punish_max;
float imax;
float  Ki;
/**********系统状态误差反馈率*********/
float e0;//状态误差积分项
float e1;//状态偏差
float e2;//状态量微分项
float u0;//非线性组合系统输出
float u;//带扰动补偿后的输出


/*********第一种组合形式*********/
//float beta_0;//线性
//float beta_1;//非线性组合参数
//float beta_2;//u0=beta_1*e1+beta_2*e2+(beta_0*e0);
/*********第二种组合形式*********/
//float alpha1;//u0=beta_1*fal(e1,alpha1,zeta)+beta_2*fal(e2,alpha2,zeta)
//float alpha2;//0<alpha1<1<alpha2
//float zeta;//线性段的区间长度
/*********第三种组合形式*********/
float h1;//u0=-fhan(e1,e2,r,h1);
//uint16_t N1;//跟踪微分器解决速度超调h0=N*h
/*********第四种组合形式*********/
//float c;//u0=-fhan(e1,c*e2*e2,r,h1);
//float b0;//扰动补偿
float KpTerm;
float KdTerm;
float KiTerm;
/***自动调参***/
float last_t;
float dt;
float error;
double  total_e;




float Constrain_Float(float amt, float low, float high);
int16_t Sign_ADRC(float Input);
int16_t Fsg_ADRC(float x,float d);
float Fal_ADRC(float e,float alpha,float zeta);
void ESO_ADRC();
void Nolinear_Conbination_ADRC();
void Fhan_ADRC(float expect_ADRC);
void ADRC_Control(float expect_ADRC,float feedback,float _speed,float dt,float _angle);
void Set_Beta_3(float _beta1,float _beta2,float _beta3,float _esomax,float _umax, float _k_angle,float _punish_max);
void Error_Cal(float Target,float Current);
void Reset();

};


extern Fhan_Data* adrc_position_x;
extern Fhan_Data* adrc_position_y;
extern Fhan_Data* adrc_position_z;
extern Fhan_Data* adrc_velocity_x;
extern Fhan_Data* adrc_velocity_y;
extern float ADRC_Unit[5][10];
extern void ADRC_Init(Fhan_Data *fhan_Input1,Fhan_Data *fhan_Input2,Fhan_Data *fhan_Input3);

#endif
