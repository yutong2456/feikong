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
#define REMOTE_TO_ANGLE      1000.0f        //LB2的遥感是-10000 - 10000 ， 把遥控控制飞机姿态角度限制在-10度 - 10度，建议角度限制小一点，比较稳定       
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
	
	int8_t QUALITY;
	int16_t INTEG_Y;
	int32_t ALT;  //高度信息
	int32_t HISTORY_ALT[20];
	
	float V_fusion_x=0;
	float V_fusion_y=0;
	float fusion_height = 0;

}_Flow;

extern _Flow  Flow;

typedef __packed struct _GimbalData
{
	uint8_t ShootFre;
	uint8_t YawDir;
	int16_t YawSpd;
	float DelAng;
}_GimbalData;

#define Index_X  PID_Parameter_ClassDef::X
#define Index_Y  PID_Parameter_ClassDef::Y
#define Index_Z  PID_Parameter_ClassDef::Z
#define Index_Vx PID_Parameter_ClassDef::Vx
#define Index_Vy PID_Parameter_ClassDef::Vy
//管理PID参数
class PID_Parameter_ClassDef
{
protected:
	typedef struct
	{
		float P;               // 比例系数
		float I;               // 积分系数
		float D;               // 微分系数
		float I_Max;           // 积分最大值
		float OutMax;          // 输出最大值
		float I_SeparThresh;   // 积分分离阈值
	} PID_Parameter_StructDef;

public:
	enum  PID_Parameter_Index
	{
		X,
		Y,
		Z,
		Vx,
		Vy,
	};
    //无云台无弹丸
	PID_Parameter_StructDef kg_10[5] = 
	{   
		//{p,i,d,imax,outmax,I_SeparThresh}
		{1.3, 0, 0, 0, 15, 400},             //Pid_posx
		{1.5, 0, 0, 0, 15, 400},             //Pid_posy
		{0.03, 0, 0, 0, 1, 0},               //Pid_posz
		{0.1, 0.04, 0, 1.8, 4, 40},          //Pid_velx
		{0.12, 0.04, 0, 1.2, 4, 40}          //Pid_vely

	};
    //有云台无弹丸
	PID_Parameter_StructDef kg_13[5] = 
	{
		//{p,i,d,imax,outmax,I_SeparThresh}
		{1.3, 0, 0, 0, 15, 400},             //Pid_posx
		{1.5, 0, 0, 0, 15, 400},             //Pid_posy
		{0.03, 0, 0, 0, 1, 0},               //Pid_posz
		{0.1, 0.04, 0, 1.8, 4, 40},          //Pid_velx
		{0.12, 0.04, 0, 1.2, 4, 40}          //Pid_vely
	};
    //有云台有弹丸(1000发)
	PID_Parameter_StructDef kg_16[5] =
	{
		//{p,i,d,imax,outmax,I_SeparThresh}
		{1, 0, 0, 0, 15, 400},               //posx
		{1.5, 0, 0, 0, 15, 400},             //posy
		{0.03, 0, 0, 0, 1, 0},               //posz
		{0.1, 0.04, 0, 1.8, 4, 40},          //velx
		{0.12, 0.04, 0, 1.2, 4, 40}          //vely
	};
	//有云台有弹丸(1300发)
	PID_Parameter_StructDef kg_17[5] =
	{
		//{p,i,d,imax,outmax,I_SeparThresh}
		{1, 0, 0, 0, 15, 400},               //Pid_posx
		{1.5, 0, 0, 0, 15, 400},             //Pid_posy
		{0.03, 0, 0, 0, 1, 0},               //Pid_posz
		{0.1, 0.04, 0, 1.8, 4, 40},          //Pid_velx
		{0.12, 0.04, 0, 1.2, 4, 40}          //Pid_vely
	};

};

extern PID_Parameter_ClassDef PID_Parameter;
extern _GimbalData  GimbalData;

#endif