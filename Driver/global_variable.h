#ifndef __GLOBAL_VARIABLE_H
#define __GLOBAL_VARIABLE_H
#include "stm32f4xx.h"


typedef float  fp32;
typedef double fp64;

#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }
		
#define LimitMin(input, min)   \
    {                          \
        if (input < min)       \
        {                      \
            input = min;       \
        }                      \
    }		
		
#define rc_deadline_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }
		
#define HISTORY_DATA_LENGTH  20   //测距（测高）数组长度
#define RC_DEAD              500        //1000->500
#define SDK_MODE             0          //遥控使用的是SBUS，控制SDK模式的杆子打到SDK模式数值是0，用其他遥控的要自己看下自己的遥控数据
#define REMOTE_MODE          0              //与上面同理，遥控模式是0
#define CONTROL_TIMEOUT      300            
#define REMOTE_TO_ANGLE      1300.0f        //LB2的遥感是-10000 - 10000 ， 把遥控控制飞机姿态角度限制在-10度 - 10度，建议角度限制小一点，比较稳定       
#define REMOTE_TO_VEL        200.0f         //YAW轴的控制是采用角速度，使用角度控制，有点迟钝，可以自己使用角度控制，在模拟器中试试效果，推荐使用角速度控制。
#define REMOTE_TO_VERTICAL   7000.0f        //高度也是采用速度控制，比较灵活，注意API的速度单位是M来着，所以把速度限制在正负一米多内
#define ANGLE_MAX            15.0f          //光流飞行刹车以及定点悬停的最大角度为15度
#define PI                   180
#define RX_BUF_NUM           50u		
#define CONTROL_SPEED        5

typedef struct{
	 unsigned char Loop_Task_1000HZ;
	
	 unsigned char Loop_Task_250HZ;
	
	 unsigned char Loop_Task_100HZ;
	
	 unsigned char Loop_Task_50HZ;
	
	 unsigned char Loop_Task_10HZ;
	
	 unsigned char Loop_Task_1HZ;
	
	 unsigned char Loop_Task_Receiver;

}_Task_flag;

typedef struct _Flow             
{
	bool     DETERMINED;                                      	//光流目标高度确定标志位，当动油门后且确定目标高度时为真
	uint8_t  OF_QUALITY;	
	uint8_t  SUM;	
	/* 没用到的 */
	uint8_t  OF_STATE; 	
	int16_t  OF_DX;                                           	//XY轴像素移动速率
	int16_t  OF_DY;	
	int16_t  OF_DX2;                                          	//XY轴厘米移动速率
	int16_t  OF_DY2;	
	int16_t  OF_DX2FIX;                                       	//XY轴厘米移动速率修正值
	int16_t  OF_DY2FIX;	
	uint16_t OF_ALT;										  	//高度
	uint16_t OF_ALT2;								    	  	//融合后的高度		//OF_前缀为当前位置信息，2后缀为融合后
	uint16_t HISTORY_OF_ALT[HISTORY_DATA_LENGTH];	
    


	uint16_t TAR_ALT;	                                        //目标高度
	int16_t  ALT_RATE_OF_CHANGE;  							  	//最近两次测距（测高）差，即高度变化
	float DISTANCE_X0;	
	float DISTANCE_Y0;
	//注意，该变量在中断和主循环中都会更改，因此:在主循环中更改时需要屏蔽中断,需要声明为volatile	
	volatile float DISTANCE_X;    									  	//修正速度*时间获得的水平x方向位移，单位是cm
	volatile float DISTANCE_Y;	                                        //修正速度*时间获得的水平y方向位移，单位是cm
	
	float DIS_x_last;   									  	//X、Y轴的速度积分值（单纯积分，仅供参考，单位厘米，-32768~+32767 循环），上次值
	float DIS_y_last;	
	float DIS_X;       										  	//X、Y轴的速度积分值（单纯积分，仅供参考，单位厘米，-32768~+32767 循环）
	float DIS_Y;	
	
	float TAR_POSITION_X;       							  	//定点目标，为零
	float TAR_POSITION_Y;        							  	//定点目标，为零
	float TAR_SPEED_X;	
	float TAR_SPEED_Y;	
	float TAR_SPEED_Z;            							  	//输出给飞控的油门
	float TAR_ANGLE_PITCH;        							  	//输出给飞控
	float TAR_ANGLE_ROLL;         							  	//输出给飞控
	
	
	

	//从光流解析到的原始数据
	int16_t DX_0; //X、Y轴的光流信息，像素移动速率，单位：像素/20毫秒
	int16_t DY_0;
	int16_t DX_1; //X、Y轴的光流信息，地面速度,单位：厘米/秒，噪声大，不用于控制
	int16_t DY_1;
	int16_t DX_2; //X、Y轴的光流信息，对应融合后的移动的速度（地面速度,单位：厘米/秒）；
	int16_t DY_2;
	int16_t DX_FIX; //修正后的DX_2，DY_2，适用于积分计算（地面速度,单位：厘米/秒）； 
	int16_t DY_FIX;
    //DX_2，DY_2经过巴特沃斯滤波后的数值，在代码中用来积分和速度环控制
	float DX;     
	float DY;
	float Vz; //垂直速度，高度微分所得，单位厘米/秒
	
	int8_t QUALITY;
	int16_t INTEG_Y;
	int32_t ALT;  //高度信息
	int32_t HISTORY_ALT[20];
	
	float V_fusion_x=0;
	float V_fusion_y=0;
	float fusion_height = 0;

}_Flow;

extern _Flow  Flow;

#pragma pack(1)
struct S_GimbalData
{
	uint8_t ShootFre;
	uint8_t YawDir;
	int16_t YawSpd;
	float DelAng;
};
#pragma pack()



struct S_PidPara
{
    float kp;
    float ki;
    float kd;
    float I_Term_Max;
    float Out_Max;
    float I_SeparThresh;
};
#define Index_X  0
#define Index_Y  1
#define Index_Z  2
#define Index_Vx 3
#define Index_Vy 4


//管理PID参数
class PID_Parameter_ClassDef
{
public:
	enum  PID_Parameter_Index
	{
		X,
		Y,
		Z,
		Vx,
		Vy,
	};
    
	//速度环刹车参数
	S_PidPara brake_SeppdLoop={0.1, 0, 0, 0, 0.5, 400};	
    
     //无云台无弹丸
	// S_PidPara kg_10[5] = 
	// {   
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{1.3, 0, 0, 0, 15, 400},             //Pid_posx
	// 	{1.5, 0, 0, 0, 15, 400},             //Pid_posy
	// 	{0.03, 0, 0, 0, 1, 0},               //Pid_posz
	// 	{0.1, 0.04, 0, 1.8, 4, 40},          //Pid_velx
	// 	{0.12, 0.04, 0, 1.2, 4, 40}          //Pid_vely

	// };
    //有云台无弹丸
	// S_PidPara kg_13[5] = 
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{1.3, 0, 0, 0, 15, 400},             //Pid_posx
	// 	{1.5, 0, 0, 0, 15, 400},             //Pid_posy
	// 	{0.03, 0, 0, 0, 1, 0},               //Pid_posz
	// 	{0.1, 0.04, 0, 1.8, 4, 40},          //Pid_velx
	// 	{0.12, 0.04, 0, 1.2, 4, 40}          //Pid_vely
	// };
    //有云台有弹丸(1000发)
	// S_PidPara kg_16[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{1, 0, 0, 0, 15, 400},               //posx
	// 	{1.5, 0, 0, 0, 15, 400},             //posy
	// 	{0.03, 0, 0, 0, 1, 0},               //posz

	// 	{0.1, 0.04, 0, 1.8, 4, 40},          //velx
	// 	{0.12, 0.04, 0, 1.2, 4, 40}          //vely
        
	// 	//25/4/3
	// 	// //{p,i,d,imax,outmax,I_SeparThresh}
	// 	// {0.9, 0, 0, 0, 20, 400},               //posx
	// 	// {0.9, 0, 0, 0, 20, 400},             //posy
	// 	// {0.02, 0, 0, 0, 1, 0},               //posz
	// 	// {0.1, 0.01, 0, 1.2, 6, 40},          //velx
	// 	// {0.1, 0.01, 0, 1.2, 6, 40}          //vely
	// };
	//有云台有弹丸(1300发)
	// S_PidPara kg_17[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{1, 0, 0, 0, 15, 400},               //Pid_posx
	// 	{1.5, 0, 0, 0, 15, 400},             //Pid_posy
	// 	{0.03, 0, 0, 0, 1, 0},               //Pid_posz

	// 	{0.1, 0.04, 0, 1.8, 4, 40},          //Pid_velx
	// 	{0.12, 0.04, 0, 1.2, 4, 40}          //Pid_vely
	// };

	// S_PidPara kg_16_deepseek_recom[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{0.25, 0, 0.3, 40, 80, 400},               //Pid_posx, kp:0.2~0.3;kd:0.25~~0.35
	// 	{0.25, 0, 0.3, 40, 80, 400},             //Pid_posy  ,kp:0.2~0.3;kd:0.25~~0.35 
	// 	{0.03, 0, 0, 0, 1, 0},               //Pid_posz     

	// 	{0.2, 0, 0.1, 5, 10, 40},          //Pid_velx   kp:0.15~0.25;kd:0.08~0.12
	// 	{0.2, 0, 0.1, 5, 10, 40}          //Pid_vely    kp:0.15~0.25;kd:0.08~0.12
	// };
    
	//23分区赛参数
	// S_PidPara kg_16_oldfly_fqs[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{0.7, 0, 0, 70, 300, 400},               //Pid_posx
	// 	{0.675, 0, 0, 70, 300, 400},             //Pid_posy
	// 	{0.02, 0, 0, 0, 1, 0},               //Pid_posz

	// 	{0.115, 0, 0, 3, 7, 40},          //Pid_velx
	// 	{0.11, 0, 0, 3, 7, 40}          //Pid_vely
	// };

	// S_PidPara kg_13_403[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{0.7, 0, 0, 70, 300, 400},               //Pid_posx
	// 	{0.7, 0, 0, 70, 300, 400},             //Pid_posy
	// 	{0.02, 0, 0, 0, 1, 0},               //Pid_posz

	// 	{0.115, 0.01, 0, 3, 7, 40},          //Pid_velx
	// 	{0.11, 0.01, 0, 3, 7, 40}          //Pid_vely
	// };
    
	//比较好的参数，但是有时会颠勺
	// S_PidPara kg_16_406[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{0.8, 0, 0, 5, 30, 400},               //Pid_posx
	// 	{0.8, 0, 0, 5, 30, 400},             //Pid_posy
	// 	{0.02, 0, 0, 0, 1, 0},               //Pid_posz

	// 	{0.11, 0.2, 0, 3, 7, 40},          //Pid_velx
	// 	{0.11, 0.2, 0, 3, 7, 40}          //Pid_vely
	// };

	// S_PidPara kg_16_407[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{0.8, 0, 0, 5, 30, 400},               //Pid_posx
	// 	{0.8, 0, 0, 5, 30, 400},             //Pid_posy
	// 	{0.02, 0, 0, 0, 1, 0},               //Pid_posz

	// 	{0.07, 0.3, 0, 3, 7, 40},          //Pid_velx
	// 	{0.07, 0.3, 0, 3, 7, 40}          //Pid_vely
	// };

	// S_PidPara kg_16_410[5] =
	// {
	// 	//{p,i,d,imax,outmax,I_SeparThresh}
	// 	{1.5, 0, 0, 5, 30, 400},               //Pid_posx
	// 	{1.5, 0, 0, 5, 30, 400},             //Pid_posy
	// 	{0.025, 0, 0, 0, 1, 0},               //Pid_posz

	// 	{0.07, 0.25, 0, 3, 7, 40},          //Pid_velx
	// 	{0.07, 0.25, 0, 3, 7, 40}          //Pid_vely
	// };

	S_PidPara kg_16_413[5] =
	{
		//{p,i,d,imax,outmax,I_SeparThresh}
		{1.1, 0, 0, 5, 30, 400},               //Pid_posx
		{1.25, 0, 0, 5, 30, 400},             //Pid_posy
		{0.03, 0, 0, 0, 1, 0},               //Pid_posz

		{0.12, 0.01, 0, 2, 6, 40},          //Pid_velx
		{0.12, 0.01, 0, 2, 6, 40}          //Pid_vely
	};

	S_PidPara kg_16_417[5] =
	{
		//{p,i,d,imax,outmax,I_SeparThresh}
		{1.1, 0, 0, 5, 30, 400},               //Pid_posx
		{1.1, 0, 0, 5, 30, 400},             //Pid_posy
		{0.03, 0, 0, 0, 1, 0},               //Pid_posz

		{0.12, 0, 0, 2, 6, 40},          //Pid_velx
		{0.12, 0, 0, 2, 6, 40}          //Pid_vely
	};


};

struct S_AdrcPara
{

	//r       h       w             b0          beta_1          beta_2        alpha1      alpha2      h0          zeta
    float r;
	float h;
	float w;	
	float b0;
	float beta_1;
	float beta_2;
	float alpha1;
	float alpha2;
	float h0;
	float zeta;
	float Ki;
	float iMax;
};
class ADRC_Parameter_ClassDef
{
public:
	// S_AdrcPara kg_16_lastyear[5] =
	// {
	// 	//{r,h,w,b0,beta_1,beta_2,alpha1,alpha2,h0,zeta，Ki,imax}
	// 	{200, 0.02, 39, 0.025, 0.78, 0.18, 0.5, 0.3, 0.045, 0.01, 0, 0}, //x
	// 	{200, 0.02, 20, 1.6, 1.2, 0.3, 0.5, 0.3, 0.045, 0.025, 0, 0},    //y
	// 	{100, 0.02, 40, 150, 0.03, 0, 0.5, 0.25, 0.045, 0.06, 0, 0},     //z
	// 	{200, 0.015, 30, 150, 0.36, 0, 0.5, 0.25, 0.045, 0.01,0.00235, 1.5},//vx
	// 	{200, 0.015, 25, 100, 0.38, 0, 0.5, 0.25, 0.045, 0.01,0.0027, 2}    //vy
	// };

	// S_AdrcPara kg_16_417[5] =
	// {
	// 	//{r,h,w,b0,beta_1,beta_2,alpha1,alpha2,h0,zeta，Ki,imax}
	// 	{200, 0.02, 39, 0.025, 0.78, 0.12, 0.5, 0.3, 0.045, 0.01, 0, 0}, //x
	// 	{200, 0.02, 20, 1.6, 1.2, 0.2, 0.5, 0.3, 0.045, 0.025, 0, 0},    //y
	// 	{100, 0.02, 40, 150, 0.03, 0, 0.5, 0.25, 0.045, 0.06, 0, 0},     //z
	// 	{200, 0.015, 30, 150, 0.36, 0, 0.5, 0.25, 0.045, 0.01,0.00235, 1.5},//vx
	// 	{200, 0.015, 25, 100, 0.38, 0, 0.5, 0.25, 0.045, 0.01,0.0027, 2}    //vy
	// };

	// S_AdrcPara kg_16_501[5] =
	// {
	// 	//{r,h,w,b0,beta_1,beta_2,alpha1,alpha2,h0,zeta，Ki,imax}
	// 	{200, 0.02, 39, 0.025, 0.78, 0.12, 0.5, 0.3, 0.045, 0.01, 0, 0}, //x
	// 	{200, 0.02, 20, 1.6, 0.8, 0.2, 0.5, 0.3, 0.045, 0.025, 0, 0},    //y
	// 	{100, 0.02, 40, 150, 0.03, 0, 0.5, 0.25, 0.045, 0.06, 0, 0},     //z
	// 	{200, 0.015, 30, 150, 0.36, 0, 0.5, 0.25, 0.045, 0.01,0.00235, 1.5},//vx
	// 	{200, 0.015, 25, 100, 0.38, 0, 0.5, 0.25, 0.045, 0.01,0.0035, 2}    //vy
	// };

	// S_AdrcPara kg_16_504[5] =
	// {
	// 	//{r,h,w,b0,beta_1,beta_2,alpha1,alpha2,h0,zeta，Ki,imax}
	// 	{200, 0.02, 39, 0.025, 0.78, 0.12, 0.5, 0.3, 0.045, 0.01, 0, 0}, //x
	// 	{200, 0.02, 20, 1.6, 1.1, 0.8, 0.5, 0.3, 0.045, 0.025, 0, 0},    //y
	// 	{100, 0.02, 40, 150, 0.03, 0, 0.5, 0.25, 0.045, 0.06, 0, 0},     //z
	// 	{200, 0.015, 30, 150, 0.36, 0, 0.5, 0.25, 0.045, 0.01,0.00235, 1.5},//vx
	// 	{200, 0.015, 25, 100, 0.38, 0, 0.5, 0.25, 0.045, 0.01,0.0045, 1.8}    //vy
	// };

};


extern PID_Parameter_ClassDef PID_Parameter;
extern S_GimbalData  GimbalData;

#endif