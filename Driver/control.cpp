#include "control.h"
#include "filters.h"
#include "main.h"
#include <math.h>
#include "SecondButterworthLPF.h"
#include "global_variable.h"
#include "adrc.h"


#ifdef PID_pid
bool auto_success_flag =false;
bool RC_move_flag = false;
bool Fixed_point_flag=false;  //定点锁敌标志位，用于锁住敌人，消除水平位移高度变化的影响
static bool sdk_mode = 0;     //是否进入二次开发代码标志，ture时获取控制权，false时释放控制权
float last_current_x[50];     //用于存储最近50次的x方向光流反馈值
float last_current_y[50];     //用于存储最近50次的y方向光流反馈值

// float position_x_p=1;    //2 ;         //2.4;    //2.5;//1.6;//1.0*0.7;//3;//1;      2.5 ->2.4 ->1.3->1(1.3是有云台无弹丸)
// float position_x_i= 0 ;    //50;//0.8;//1.2*0.7;//0.0004;//0;
// float position_x_d= 0   ; //0;//0.000002;//0.015*0.001*0.7;
// float position_x_imax=0 ; //5;
// float position_x_outmax=15 ;     //25 ;       //15;  //20;                                13.5->15  ->10 ->14

// float speed_x_p=0.12;         //0.11   ;    //0.16;//0.3;//0.12;//0.15//0.3                      ->0.16->0.14->0.13
// float speed_x_i= 0.05;          //40;                                                  ->40  ->50  ->
// float speed_x_d=   0;      //0;//0.022*0.001;//0.000032;//0.000045;//0;           
// float speed_x_imax=  1.2;     //1;                                                ->1   ->1.5 ->
// float speed_x_outmax= 4 ;        //4;    //6;                                                 ->3   ->5   ->

// //posi p = 3;i = 0.0004(speed p = 0.12;d = 0)
// float position_y_p=1.5;//1.65;//1.0*0.7;//3;//1;
// float position_y_i=0;//0.85;//1.2*0.7;//0.0004;//速度p=0.12d=0的情况//0;
// float position_y_d=0;//0.015*0.001*0.7;
// float position_y_imax=0;
// float position_y_outmax=15;

// float speed_y_p=0.1;//0.22;//0.3;//0.12;//0.15
// float speed_y_i=0.04;
// float speed_y_d=0;//0.0000001;//0.032*0.001;//0.000032;//0.000045;//0;//上位机调参出来此处要乘0.001！
// float speed_y_imax=1.8;
// float speed_y_outmax=4;

// float position_z_p=0.03;
// float position_z_i=0;
// float position_z_d=0;
// float position_z_imax=0;
// float position_z_outmax=1;

PID_Parameter_ClassDef PID_Param;

bool is_pitch_roll_0 = false;

float 	z_divisor=1;    //z方向第三方测距模块置信度,当底下有车经过时，光流反馈高度会突变，此时将置信度降低 
float 	xy_divisor=1;   //xy方向置信度              

//给速度环PID的输出滤波
MeanFilter<3> xfilter ;  
MeanFilter<3> yfilter ;
SecondOrderButterworthLPF xlpf(20,100);  //截止频率20Hz，采样频率100Hz
SecondOrderButterworthLPF ylpf(20,100);  //截止频率20Hz，采样频率100Hz

myPID  Pid_position_x;//= {  1.0   , 0 , 0    , 0  , 45.0       };p i d lm error om
myPID  Pid_position_y;// = {  1.0   , 0 , 0    , 0  , 45.0       };
myPID  Pid_position_z ;//= {  0.020 , 0 , 0    , 0  , 10.0       };
myPID  Pid_speed_x ;//   = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};
myPID  Pid_speed_y  ;//  = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};


bool autoflighting = false; //自动飞行标志位
bool armMotors = false;     
bool takeoff = false;
bool CarPass = false;       //底下高度突变，水平方向拨杆为零，且高度目标位为真（已确定目标高度）时，该标志位为真，即下方有物体经过
int CarPassTimes = 0;       
bool danger = false;         

bool flowTruth_x=true;      
bool flowTruth_y=true;
bool x_brake_flag=false;
bool y_brake_flag=false;

float control_dt; //adrc的dt
uint64_t control_tick; //adrc的时间戳
float FeedForward = -0.05;  
/**
 * @brief pid对象加载pid参数
 * @param None
 * @retval None
 */
void PIDParam_Load(myPID *_pidloop, S_PidPara _pid_para)
{
    _pidloop->SetPIDParam(_pid_para.kp, _pid_para.ki, _pid_para.kd, _pid_para.I_Term_Max, _pid_para.Out_Max);
    _pidloop->I_SeparThresh = _pid_para.I_SeparThresh;
}

void pid_config()
{   
    
    /* 配置PID时钟，用于PID积分微分运算等 */
    static bool runOnce_flag=false;
    if(runOnce_flag==false)
    {
        runOnce_flag=true;
        Pid_position_x.getMicroTick_regist(GetSysTick_us);  
        Pid_position_y.getMicroTick_regist(GetSysTick_us);
        Pid_position_z.getMicroTick_regist(GetSysTick_us);
        Pid_speed_x.getMicroTick_regist(GetSysTick_us);
        Pid_speed_y.getMicroTick_regist(GetSysTick_us);
    }

    /* 加载PID参数 */

    /* 带云台无弹丸13kg */
    // PIDParam_Load(&Pid_position_x,PID_Param.kg_13[Index_X]);0
    // PIDParam_Load(&Pid_position_y,PID_Param.kg_13[Index_Y]);
    // PIDParam_Load(&Pid_position_z,PID_Param.kg_13[Index_Z]);
    // PIDParam_Load(&Pid_speed_x,PID_Param.kg_13[Index_Vx]);
    // PIDParam_Load(&Pid_speed_y,PID_Param.kg_13[Index_Vy]);

    /* 带云台1000弹丸16kg */
    // PIDParam_Load(&Pid_position_x,PID_Param.kg_16[Index_X]);
    // PIDParam_Load(&Pid_position_y,PID_Param.kg_16[Index_Y]);
    // PIDParam_Load(&Pid_position_z,PID_Param.kg_16[Index_Z]);
    // PIDParam_Load(&Pid_speed_x,PID_Param.kg_16[Index_Vx]);
    // PIDParam_Load(&Pid_speed_y,PID_Param.kg_16[Index_Vy]);

    /* 带云台1300弹丸17kg */
    // PIDParam_Load(&Pid_position_x,PID_Param.kg_16[Index_X]);
    // PIDParam_Load(&Pid_position_y,PID_Param.kg_16[Index_Y]);
    // PIDParam_Load(&Pid_position_z,PID_Param.kg_16[Index_Z]);
    // PIDParam_Load(&Pid_speed_x,PID_Param.kg_16[Index_Vx]);
    // PIDParam_Load(&Pid_speed_y,PID_Param.kg_16[Index_Vy]);

    // PIDParam_Load(&Pid_position_x,PID_Param.kg_16_406[Index_X]);
    // PIDParam_Load(&Pid_position_y,PID_Param.kg_16_406[Index_Y]);
    // PIDParam_Load(&Pid_position_z,PID_Param.kg_16_406[Index_Z]);
    // PIDParam_Load(&Pid_speed_x,PID_Param.kg_16_406[Index_Vx]);
    // PIDParam_Load(&Pid_speed_y,PID_Param.kg_16_406[Index_Vy]);

	PIDParam_Load(&Pid_position_x,PID_Param.kg_16_413[Index_X]);
    PIDParam_Load(&Pid_position_y,PID_Param.kg_16_413[Index_Y]);
    PIDParam_Load(&Pid_position_z,PID_Param.kg_16_413[Index_Z]);
    PIDParam_Load(&Pid_speed_x,PID_Param.kg_16_413[Index_Vx]);
    PIDParam_Load(&Pid_speed_y,PID_Param.kg_16_413[Index_Vy]);
    
	for(int j=0;j<10;j++)
	{
		*((float*)adrc_position_z + j) = ADRC_Unit[2][j];
	}
    
}


/*
 解算倾角函数：
 输入射击方向需要倾斜的补偿角度及云台与x轴正方向夹角，
 输出x，y方向需要倾斜的补偿角度
*/
// delta:云台中值和飞控x正方向的夹角 
//#define PI 3.14159265

void DecomposeAngle(double alpha, double delta, double* xangle, double* yangle)
{
	*yangle = -2*asin(sin(delta*3.1415926/180)*sin(alpha/2*3.1415926/180))*180 / 3.1415926; 
	*xangle = 2*asin(sin((90.0 - delta)*3.1415926/180)*sin(alpha/2*3.1415926/180))*180 / 3.1415926; 
} 

// void DecomposeAngle(double alpha, double delta, double* xangle, double* yangle)
// {
//     double Pi = 3.1415926;
//     double alpha_rad = alpha / 2 * Pi / 180; // 将 alpha 的一半转换为弧度
//     double delta_rad = delta * Pi / 180;    // 将 delta 转换为弧度

//     *yangle = -2 * asin(sin(delta_rad) * sin(alpha_rad)) * 180 / Pi;
//     *xangle = 2 * asin(sin((90.0 - delta) * Pi / 180) * sin(alpha_rad)) * 180 / Pi;
// }
//onboard sdk 发送控制飞机位置指令
void control_task()
{    
	  static uint64_t tick             = 0;     //用于获取动油门的时间戳
	  static fp32 target_angle_yaw = 0.0f;
	  double xangle;
	  double yangle;
       
/*--------------------------------- 用遥控摇杆开启或者关闭onboard sdk模式------------------------------------------------------	  
		注意要夺回控制权或者放弃控制权  方便飞机出问题可以用遥控器退出开发者模式  将光流距离清除 */
        if (rc_data.gear <= SDK_MODE && sdk_mode == false)
    	{
    		sdk_mode = true;

			/* 获取控制权 */
    		v->obtainCtrlAuthority();
            
            /* 进入开发者模式后将光流距离清除(光流距离是通过光流速度积分得到的，这一步相当于以当前位置为XY方向的原点) */
			__disable_irq();
    		Flow.DISTANCE_X = Flow.DISTANCE_Y = 0;
            __enable_irq();
			/* 清除光流距离后以当前位置为原点，实现定点 */
    		Flow.TAR_POSITION_X =Flow.TAR_POSITION_Y =0;
            
            
			/* 这个divisor到底是啥!!!!为什么不写注释(🤔😡😡😡😡) */
    		xy_divisor = 1;

            /* 底下有车经过的标志设为0 */
    		CarPass = false;
    	}
    	else if (rc_data.gear > REMOTE_MODE && sdk_mode == true)
    	{
    		sdk_mode = false;	
			/* 释放控制权 */
    		v->releaseCtrlAuthority();
    		printf("release!\n");
    	}


    	//飞机没有起飞前把当前激光或者超声波高度数据记为目标高度(飞行过程中实际上靠飞机上的气压计，第三方测距只是防止飞机室内飞行)
    	if (v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::STOPED)
        {
        	Flow.TAR_ALT = Flow.ALT;
			/* 清除水平方向位移积分,重置PID积分项，防止起飞时水平方向受到积分项干扰 */
			__disable_irq();
    		Flow.DISTANCE_X = Flow.DISTANCE_Y = 0;
            __enable_irq();
			Pid_position_x.clean_intergral();
			Pid_position_y.clean_intergral();
			Pid_speed_x.clean_intergral();
			Pid_speed_y.clean_intergral();
    	}


    	//动油门摇杆后要重新确定第三方测距模块目标高度，方便飞行维持高度稳定
    	if ((rc_data.throttle != 0) && v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() !=  VehicleStatus::FlightStatus::STOPED)
    	{	
			/* 获取动油门的时刻 */		
			tick = GetSysTick_ms();	
			Flow.DETERMINED = false;
    	}
    	else //不动油门时确定测距模块高度为目标高度
    	{     
    		/* 动油门回中一段时间后(CONTROL_TIMEOUT300ms)再记下目标高度，先让飞机垂直方向上的速度降低，不然立马确认高度反应可能有点剧烈 */
    		if (GetSysTick_ms() - tick > CONTROL_TIMEOUT/8 && Flow.DETERMINED == false)                                                                                                                                                 
    	    {   
				/* 确定目标高度 */
				Flow.TAR_ALT = Flow.ALT;
				Flow.DETERMINED = true;
                                                                                     
				z_divisor = 1;
				CarPass = false;
				xy_divisor = 1;
    		}	

    	}
		
		//计算射击补偿并解算
		DecomposeAngle(GimbalData.ShootFre*FeedForward, //应朝枪口方向补偿的角度
									 GimbalData.DelAng, //枪口与飞控的角度差
									 &xangle, //解算粗来的xy补偿角度
									 &yangle); 
		

/*------------------------------ 调用姿态环API控制无人机位置，可以看下控制位置以及高度的API，可以根据自己的需求去修改API------------------------------
		不动水平方向摇杆的时候，水平位置使用光流数据进行PID控制，不动油门的时候，用激光或者超声波进行垂直方向的速度控制 */	
		// if ((rc_data.pitch != 0 || rc_data.roll != 0) && v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)//俯仰或横滚不为杆量为0的飞行状态
		// {
		// 	is_pitch_roll_0 = false;
		// 	Fixed_point_flag=0;
	    //  	if (rc_data.throttle != 0)
		// 	{
		// 		//v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE + yangle , -rc_data.pitch/REMOTE_TO_ANGLE + xangle , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
		// 	    v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE , -rc_data.pitch/REMOTE_TO_ANGLE  , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);	
		// 	}	
		// 	else 
		// 	{
		// 		//v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE + yangle , -rc_data.pitch/REMOTE_TO_ANGLE + xangle,  rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);
		// 		v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE  , -rc_data.pitch/REMOTE_TO_ANGLE ,  rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);	    					 				 
		// 	}			
		// }
		// else if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)//水平杆量为0 的飞行状态
		// {	
		//     //注意光流最终输出的角度要限制好幅度,包括api其他的角度控制。
		// 	is_pitch_roll_0 = true;
		// 	if (rc_data.throttle != 0)
		// 	{
		// 		//v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , -Flow.TAR_ANGLE_PITCH + xangle, rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
		// 		v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL  , -Flow.TAR_ANGLE_PITCH , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
		// 		Fixed_point_flag=0;
		// 	}  
	    // 	else
		// 	{
		// 	   //v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , -Flow.TAR_ANGLE_PITCH + xangle, rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);
		// 		v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL  , -Flow.TAR_ANGLE_PITCH , rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);
		// 	}
			        					 
		// }

		//ON_GROUND状态和IN_AIR状态的切换是由飞控完成的；如果在On_Ground状态调用API控制，则会自己停桨
        if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
        {
            if (rc_data.throttle != 0)
            {
                v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL  , -Flow.TAR_ANGLE_PITCH , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
			
            }
            else
            {
                v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL  , -Flow.TAR_ANGLE_PITCH , rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);
			
            }
        }

		// if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
        // {
		// 	v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL  , -Flow.TAR_ANGLE_PITCH , rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z);
        // }
		
}

void autoflight(void)
{
	
//	
//	if(autoflighting){
//		
//		if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::STOPED)
//		{
//			/*起桨*/
//			if(!armMotors){
//				//v->control->takeoff();
//				//v->control->action(FlightCommand::startMotor, wait_timeout);
//				v->control->armMotors();
//				armMotors = true;
//				Flow.TAR_POSITION_X = 0;
//				Flow.TAR_POSITION_Y = 0;
//			}
//			
//		}else if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::ON_GROUND)//||Flow.OF_ALT<35 光流死区
//		{
//				/*起飞*/
////				v->control->attitudeAndVertPosCtrl(0, 0, 0, 3500/REMOTE_TO_VERTICAL);
//				Flow.TAR_ALT = 150;
//				takeoff = true;
//		}else if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
//		{
//			/*定高*/
//			if(Flow.OF_ALT2 <= 140 || Flow.OF_ALT2 >= 160)
//			{
//				Flow.TAR_ALT = 150;
//				Flow.DETERMINED = true;
//				z_divisor = 1;
//				xy_divisor = 1;
////				Flow.TAR_POSITION_X = 0;
////				Flow.TAR_POSITION_Y = 0;
//				
//			}else
//			{
//				/*向前*/
//				Flow.TAR_POSITION_X = 250;
//				Flow.TAR_POSITION_Y = 0;
//			}
//		}
//	}
//	
}
void calculate_position(void)
{
      static bool     last_rc_pitch_x  = false; 	   //记录遥控的pitch拨杆是否拨动   
	  static bool     last_rc_roll_y   = false;        //记录遥控的roll拨杆是否拨动  
	  static uint64_t tick           = 0;              //时间戳
	  static uint8_t  frequency_50HZ = 0;
	  static bool altitude_mutation_flag = false;      //高度突变标志位
	  
	  input(Flow.DX,Flow.DY);
	  //sdk模式，遥控不在中间的时候，需要置相关标志位，关掉对应轴向的位置控制，回中时，使用光流数据进行刹车  
	  if (rc_data.pitch!= 0)
	  	 last_rc_pitch_x = true;
		
	  if (rc_data.roll != 0)
		last_rc_roll_y  = true;	
      
	  //debug先注释掉,防止参数不好导致的高度变化影响水平PID
      /*----------------------------------------------高度异常检测--------------------------------------------------------*/
	  /*在处于定位模式下时 Flow.DETERMINED == true 说明已经确定激光目标高度  
	    此时飞行过程中，有可能经过一些不平的地方或者小车从下面经过或者飞机偏航（激光不在飞机正中间），导致激光数据突变，
		如果变化超过一定范围（10cm），削弱激光修正高度的比例,不然飞机高度容易不稳定(激光修正的比例系数不能为0，室内气压定高不好)*/
// 		if ((Flow.ALT_RATE_OF_CHANGE >= 10) && altitude_mutation_flag == false && Flow.DETERMINED == true)
// 		{
// 		    altitude_mutation_flag = true;	
// 			z_divisor=0.01;                   //将激光反馈高度数据的置信度降低
// //			/*水平位置也确定时，高度变化过大应该是底下有车子经过，削弱光流的权重，防止跟着底下的车子跑了*/
// //			if(rc_data.pitch==0||rc_data.roll == 0)
// //				xy_divisor = 0;
// 		}
       
// 		if ((Flow.ALT_RATE_OF_CHANGE >= 10) && (rc_data.pitch==0||rc_data.roll == 0) && Flow.DETERMINED == true)
// 		{
// 			xy_divisor = 0;
// 			CarPass = true;
// 		}


		/*较长时间下方有车子移动，或者经常在不平的地面飞行，那么飞机因为激光修正的削弱，短时间不会出现掉高现象，
		当垂直的速度稳定一段时间，重新确定当前激光高度为目标高度，并且加大激光修正 ，
		这样可以防止车子停飞机下端或者飞机飞到一些与当前位置高度不同的地方出现高度变化严重现象*/
		// if (altitude_mutation_flag == true && (Flow.ALT_RATE_OF_CHANGE < 10))
		// {
		//     if (GetSysTick_ms() - tick > CONTROL_TIMEOUT)
		// 		{
		// 			z_divisor=1;
		// 			xy_divisor = 1;
		// 			altitude_mutation_flag = false;
		// 			Flow.TAR_ALT = Flow.ALT;
		// 		}
		// }
		// else
		// {
        //     tick = GetSysTick_ms();
		// }
		    	 	

/*--------------------------------------------------水平位置环+高度环------------------------------------------------------*/
		frequency_50HZ++;
		if (frequency_50HZ == 2)//高度位置&水平位置环采用50HZ执行频率，水平位置的速度环使用100HZ
		{
			frequency_50HZ = 0;
			control_dt = (GetSysTick_ms() - control_tick)/1000.f;
			control_tick = GetSysTick_ms();
 
            if(rc_data.pitch == 0 && last_rc_pitch_x==false)//不动摇杆不刹车的时候跑位置环;
            {
                Pid_position_x.Target=Flow.TAR_POSITION_X;
                Pid_position_x.Current=Flow.DISTANCE_X;
                Flow.TAR_SPEED_X=Pid_position_x.Adjust();
            }
            else //刹车或者动摇杆时重置PID
            {
				__disable_irq();
                Flow.DISTANCE_X=0;
                __enable_irq();

                Pid_position_x.Reset();
                Flow.TAR_SPEED_X=0;
            }

            if(rc_data.roll==0 && last_rc_roll_y==false)
            {
                Pid_position_y.Target=Flow.TAR_POSITION_Y;
                Pid_position_y.Current=Flow.DISTANCE_Y;
                Flow.TAR_SPEED_Y=Pid_position_y.Adjust();
            }
            else
            {
				__disable_irq();
                Flow.DISTANCE_Y=0;
                __enable_irq();
 			    Pid_position_y.Reset();
				Flow.TAR_SPEED_Y=0;
			}
			

			//debug，先删掉这段
			/* 改变高度的时候，可以把光流的参数改小点，等高度确定再恢复，因为飞机高度变化，会引起光流数据变化 */
			//  if (rc_data.throttle != 0)
			//  {
			//  __disable_irq();
    		//  Flow.DISTANCE_X = Flow.DISTANCE_Y = 0;//清零水平方向的位移
            //  __enable_irq();
			//  	xy_divisor = 1;
			//  	CarPass = false;
			//  }

			/* 油门回中并且目标高度确定，用PID输出控制飞机的垂直方向速度，防止飞机掉高严重 */
			if (rc_data.throttle == 0 && Flow.DETERMINED == 1) //油门回中一段时间后进入该分支,高度环定高
			{

				Pid_position_z.Current=Flow.ALT;
				Pid_position_z.Target=Flow.TAR_ALT;
				Flow.TAR_SPEED_Z= Pid_position_z.Adjust() *z_divisor; 
				Fixed_point_flag=1;

				// adrc_position_z->ADRC_Control(Flow.TAR_ALT,Flow.ALT,(float)2024,control_dt,0);
				// Flow.TAR_SPEED_Z=adrc_position_z->u; 
		        // Fixed_point_flag=1;
			}
			else
			{
				Flow.TAR_SPEED_Z= 0; 

			}

		}
		
 /*----------------X方向速度环----------1:刚回中，目标速度设为0用速度环刹车;--------2:目标速度设为x位置环的输出，双环PID定点*/
	     /*xy方向杆回中的时候，此时用光流的数据进行刹车并且悬停 ，
		   先让飞机停下来，所以把目标速度设置为0，当飞机水平位置移动变慢时，
		   确定一段时间内速度变慢。这时就可以把当前位置记为目标位置 */
		if (last_rc_pitch_x == true && rc_data.pitch == 0)//刚回中一段时间，目标速度置为0
		{
			static uint64_t tick = 0;          //用于记录变慢的时刻    
			x_brake_flag=1;

			static bool  runOnce_flag = false; //进入刹车仅需运行一次的代码:清除定点时的积分  
			if(runOnce_flag==false)
			{
				Pid_position_x.clean_intergral();     //清除位置误差积分
				Pid_speed_x.clean_intergral();        //清除速度误差积分、
				runOnce_flag=true;
			}

			Pid_speed_x.Target=0;          
			Pid_speed_x.Current=Flow.DX;
			//Pid_speed_x.Out=xfilter.f(Pid_speed_x.Adjust());
            Pid_speed_x.Out=Pid_speed_x.Adjust();

			//为避免刹车过程发生明显的姿态变化，对速度环输出进行再次限幅
			//Flow.TAR_ANGLE_PITCH=Pid_speed_x.Out*xy_divisor;
			Flow.TAR_ANGLE_PITCH=std_lib::constrain<float>(Pid_speed_x.Out*xy_divisor,-Pid_speed_x.Out_Max/4.0f ,Pid_speed_x.Out_Max/4.0f);
			if(Flow.DX < CONTROL_SPEED && Flow.DX > -CONTROL_SPEED)  //20->10   10->5
			{
				if (GetSysTick_ms() - tick > CONTROL_TIMEOUT/10)//变慢持续一段时间后，当前位置标记为目标位置，退出刹车进入定点
			 	{
					/* 刹车后清零光流距离，清除积分 */
					__disable_irq();
					Flow.DISTANCE_X = 0;      		   //当前位置标记为目标，水平方向距离清零
					__enable_irq();
					Flow.TAR_POSITION_X = 0;
					Pid_position_x.clean_intergral();     //清除位置误差积分
                    Pid_speed_x.clean_intergral();        //清除速度误差积分

					Flow.DIS_x_last=Flow.DIS_X;
					last_rc_pitch_x = false;
					runOnce_flag = false;
	
					tick = GetSysTick_ms();
					Fixed_point_flag=1;
					x_brake_flag=0;
				}
			}
			else
			{
				tick = GetSysTick_ms(); 
			}
				
		}
		else if(rc_data.pitch == 0 && last_rc_pitch_x==false)//双环PID定点
		{
			Pid_speed_x.Target=Flow.TAR_SPEED_X;
			Pid_speed_x.Current=(float)Flow.DX;
			//Pid_speed_x.Out=xfilter.f(Pid_speed_x.Adjust());
			Pid_speed_x.Out=Pid_speed_x.Adjust();
			Flow.TAR_ANGLE_PITCH = Pid_speed_x.Out*xy_divisor;
	
		}
        else if(rc_data.pitch!=0)//防止松遥控瞬间使用TAR_ANGLE_PITCH控制，但是TAR_ANGLE_PITCH值为位置速度环运算的结果，造成角度剧烈变化
        {
            Flow.TAR_ANGLE_PITCH = rc_data.pitch/REMOTE_TO_ANGLE; //遥控量
        }

 /*-------------------Y方向速度环----------1:刚回中，目标速度设为0用速度环刹车;---2:目标速度设为Y位置环的输出，双环PID定点*/
        if(last_rc_roll_y == true && rc_data.roll == 0 )  //速度环刹车
		{
			static uint64_t tick = 0;          //用于记录变慢的时刻
			y_brake_flag=1;
			static bool  runOnce_flag = false; //进入刹车仅需运行一次的代码:清除定点时的积分  
			if(runOnce_flag==false)
			{
				Pid_speed_y.clean_intergral();        //清除速度误差积分
				runOnce_flag=true;
			}
            
			Pid_speed_y.Target=0;           
			Pid_speed_y.Current=Flow.DY;
			
			//Pid_speed_y.Out=yfilter.f(Pid_speed_y.Adjust());
			Pid_speed_y.Out=Pid_speed_y.Adjust();

			//为避免刹车过程发生明显的姿态变化，对速度环输出进行再次限幅
			//Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*xy_divisor;
			Flow.TAR_ANGLE_ROLL=std_lib::constrain<float>(Pid_speed_y.Out*xy_divisor,-Pid_speed_y.Out_Max/4.0f ,Pid_speed_y.Out_Max/4.0f);
 
			if(Flow.DY < CONTROL_SPEED && Flow.DY > -CONTROL_SPEED)  //20->10  10->5
			{
			    if (GetSysTick_ms() - tick > CONTROL_TIMEOUT/10)  
				{   
					/* 刹车后清零光流距离，清除积分 */
					__disable_irq();
					Flow.DISTANCE_Y = 0;      		   //当前位置标记为目标，水平方向距离清零
					__enable_irq();
					Flow.TAR_POSITION_Y = 0;
					Pid_position_y.clean_intergral();  //清除位置误差积分
					Pid_speed_y.clean_intergral();     //清除速度误差积分

					Flow.DIS_y_last=Flow.DIS_Y;
					last_rc_roll_y = false;
					runOnce_flag = false;

					tick = GetSysTick_ms();
					Fixed_point_flag=1;
					y_brake_flag=0;
				}
			}
			else
			{
				tick = GetSysTick_ms();
			}					
		}
		else if(rc_data.roll==0 && last_rc_roll_y == false)  //刹车完成后:双环PID定点
		{		
			Pid_speed_y.Target=Flow.TAR_SPEED_Y;
			Pid_speed_y.Current=(float)Flow.DY;

	       //Pid_speed_y.Out=yfilter.f(Pid_speed_y.Adjust());
			Pid_speed_y.Out=Pid_speed_y.Adjust();
			
			Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*xy_divisor;
			
		}
        else if(rc_data.roll!=0) //使用遥控控制时，Y方向控制量赋值为遥控器输出
        {
           Flow.TAR_ANGLE_ROLL = -rc_data.roll/REMOTE_TO_ANGLE; //遥控量
        }		
}


//通过灯是否闪烁判断此时飞控处于onboard sdk模式还是遥控模式
uint8_t debug_a=0;
uint32_t debug_b,c,d;
void check_control_mode()
{
    if (control_device.deviceStatus == 2 && control_device.flightStatus == 1)
    {
        led_off;
    }
    else
    {
        //判断飞机的状态，一定要注意不在sdk模式要释放控制权，防止自己写的东西出问题，与N3飞控通讯失败，没释放控制权会导致飞机按照你最后发的指令一直执行，导致后面其他不可描述的事情发生 
        v->releaseCtrlAuthority(); 
        led_on; 
    }
}

void buzzer_task()
{
	//buzzer.SetMultiBeepMode(debug_a,debug_b,c,d);
    if (control_device.deviceStatus == 2 && control_device.flightStatus == 1)//SDK模式
    {   
        //遥控控制
        if(rc_data.pitch!=0 || rc_data.roll!=0)
        {
          buzzer.SetMultiBeepMode(3,200,10,1000);//哔哔哔，哔哔哔,哔哔哔......
        }
        else//定点/刹车
        {
		  
            if(x_brake_flag==1||y_brake_flag==1)//刹车
            {
                buzzer.SetMultiBeepMode(2,200,10,1000);//哔哔，哔哔，哔哔
            }
            //else
            {
                buzzer.SetMultiBeepMode(1,200,10,1000);//哔,哔，哔,......
            }

        }

    }
    else//遥控模式
    {   
        //v->releaseCtrlAuthority(); 

       // buzzer.SetMultiBeepMode(4,200,10,1000);//哔哔哔哔，哔哔哔哔
	   	buzzer.SetMultiBeepMode(20,100,50,0);

    }
	 buzzer.update(); 

}


void blink(void)//指示灯闪烁任务
{
		static uint64_t tick = 0;	
		if (control_device.deviceStatus == 2 && control_device.flightStatus == 1)//SDK模式
		{
			if(CarPass)
			{
				if(GetSysTick_ms() - tick >= 100)
				{
					tick=GetSysTick_ms();
    					led_toggle;
				}

			}
			else
			{//1s翻转一次
				if(GetSysTick_ms() - tick >= 1000)
				{
					tick=GetSysTick_ms();
					led_toggle;
				}
			}
		} 
		else
		{
			led_on;
		} 

		


}
#endif