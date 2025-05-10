#include "control.h"
#include "filters.h"
#include "main.h"
#include <math.h>
#include "adrc.h"

 #define ADRC_adrc

#ifdef ADRC_adrc
static bool sdk_mode = 0;  //是否进入二次开发代码标志，ture时获取控制权，false时释放控制权
float last_current_x[50];
float last_current_y[50];
float z_divisor=1;
float xy_divisor=1;
float x_divisor=1;
float y_divisor=1;
float FeedForward = -0.05;
int   CarPassTimes = 0;
uint8_t tik=0;
bool Fixed_point_flag=false;  //定点锁敌标志位，用于锁住敌人，消除水平位移高度变化的影响

int8_t control_flag;
int8_t one_flag;

uint64_t control_tick;   
float    control_dt;		//传入adrc控制器的h


MeanFilter<5> xfilter ;
MeanFilter<5> yfilter ;


bool flag = false;            //定点标志，当水平方向拨杆不动时，无人机定点飞行，标志位为真
bool autoflighting = false; 
bool armMotors = false;
bool takeoff = false;
bool CarPass = false;          //底下高度突变，水平方向拨杆为零，且高度目标位为真（已确定目标高度）时，该标志位为真，即下方有物体经过
bool danger = false;
bool flowTruth_x=true;
bool flowTruth_y=true;
bool RC_move_flag=false;        //波动任意摇杆置真
bool auto_success_flag=false ;  //粒子调完参置真


void pid_config()
{
	ADRC_Init(adrc_position_x,adrc_position_y,adrc_position_z);
}

uint64_t pid_gettick()
{
	return v->protocolLayer->getDriver()->getTimeStamp();
}

/**
 * @brief adrc对象加载参数
 * @param None
 * @retval None
 */
void ADRCParam_Load(Fhan_Data** _adrc_loop, S_AdrcPara _adrc_para)
{
	(*_adrc_loop)->r=_adrc_para.r;
	(*_adrc_loop)->h=_adrc_para.h;
	(*_adrc_loop)->w=_adrc_para.w;
	(*_adrc_loop)->b0=_adrc_para.b0;
	(*_adrc_loop)->beta_1=_adrc_para.beta_1;
	(*_adrc_loop)->beta_2=_adrc_para.beta_2;
	(*_adrc_loop)->alpha1=_adrc_para.alpha1;
	(*_adrc_loop)->alpha2=_adrc_para.alpha2;
	(*_adrc_loop)->h1=_adrc_para.h0;
	(*_adrc_loop)->zeta=_adrc_para.zeta;
	(*_adrc_loop)->Ki=_adrc_para.Ki;
	(*_adrc_loop)->imax=_adrc_para.iMax;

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
 
//onboard sdk 发送控制飞机位置指令
void control_task()
{    
	  
	  static uint64_t tick             = 0;
	  static fp32     target_angle_yaw = 0.0f;
	  double xangle;
	  double yangle;
	
	
    //用遥控摇杆开启或者关闭onboard sdk模式	  注意要夺回控制权或者放弃控制权  方便飞机出问题可以用遥控器退出开发者模式  将光流距离清除
	    if (rc_data.gear <= SDK_MODE && sdk_mode == false)
		{
			sdk_mode = true;
			v->obtainCtrlAuthority();
			Flow.DISTANCE_X = Flow.DISTANCE_Y = 0;
			Flow.DIS_x_last=Flow.DIS_X;
			Flow.DIS_y_last=Flow.DIS_Y;
			xy_divisor = 1;
			CarPass = false;
			adrc_velocity_x->e0 = 0;
			adrc_velocity_y->e0 = 0;
			
			adrc_position_x->KiTerm=0;
			adrc_velocity_x->KiTerm=0;
			adrc_position_y->KiTerm=0;
			adrc_velocity_y->KiTerm=0;

		}
	    else if (rc_data.gear > REMOTE_MODE && sdk_mode == true)
		{
			sdk_mode = false;	
			v->releaseCtrlAuthority();
			printf("release!\n");
		}
		//飞机没有起飞前把当前激光或者超声波高度数据记为目标高度(飞行过程中实际上靠飞机上的气压计，第三方测距只是防止飞机室内飞行)
		if (v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::STOPED)
	    {
            Flow.TAR_ALT = Flow.ALT;
			Flow.DISTANCE_X = Flow.DISTANCE_Y = 0;

		}
		//动油门摇杆后要重新确定第三方测距模块目标高度，方便飞行维持高度稳定
		if ((rc_data.throttle != 0) && v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() !=  VehicleStatus::FlightStatus::STOPED)
		{		
        	tick = v->protocolLayer->getDriver()->getTimeStamp();	//记录动油门时刻
        	Flow.DETERMINED = false;   

		}
		else
		{
			//动油门回中一段时间后再记下目标高度，先让飞机垂直方向上的速度降低，不然立马确认高度反应可能有点剧烈
			if (v->protocolLayer->getDriver()->getTimeStamp() - tick > CONTROL_TIMEOUT/8 && Flow.DETERMINED == false)                                                                                                                                                 
		    {
			    Flow.TAR_ALT = Flow.ALT;
				
				Flow.DETERMINED = true;
				z_divisor = 1;
				CarPass = false;
				xy_divisor = 1;
			}	
		}

//		/*旧的激光测距有问题，总会飞着飞着数据固定255或65535*/
//		if(Flow.OF_ALT == 255 || Flow.OF_ALT == 65535){
//			FlowDeadTimes += 1; 
//		}else{
//			FlowDeadTimes = 0;
//		}
//		if(FlowDeadTimes >= 200) {
//			FlowDead = true;
//			FlowDeadTimes = 0;
//		}//1秒内高度数据都是255 一般是激光测距没了
//		FlowDead = FlowDead ||(Flow.ALT_RATE_OF_CHANGE >= 180);
//		if(CarPass){
////			z_divisor = 0.001;
//			FlowDeadTimes = 0;
//		}
		
		//计算射击补偿并解算
		DecomposeAngle(GimbalData.ShootFre*FeedForward,//应朝枪口方向补偿的角度
									 GimbalData.DelAng, //枪口与飞控的角度差
									 &xangle, //解算粗来的xy补偿角度
									 &yangle); 
		
    //控制无人机位置 可以看下控制位置以及高度的API，可以根据自己的需求去修改API，不动方向摇杆的时候，水平位置使用光流数据进行闭环控制，不动油门的时候，用激光或者超声波进行垂直方向的速度控制	
// 		if ((rc_data.pitch != 0 || rc_data.roll != 0) && v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
// 		{
// 		    //俯仰或横滚不为0的飞行状态
// 			flag = false;
//             if (rc_data.throttle != 0)			
//                 v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE + yangle , -rc_data.pitch/REMOTE_TO_ANGLE + xangle , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);	
//        		else 
//  			    v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE + yangle , -rc_data.pitch/REMOTE_TO_ANGLE + xangle,  rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);	    					 				 
// 		}
// 		else if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
// 		{
// 		     //俯仰和横滚为0的飞行状态	
// 		     //注意光流最终输出的角度要限制好幅度	包括api其他的角度控制。
// 			flag = true;
// 			if (rc_data.throttle != 0)
// 			{
// 			   v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , -Flow.TAR_ANGLE_PITCH + xangle, rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);	
// //			   v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , 0, rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);					
// 			}
//             else	
// 			{
// 				v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , -Flow.TAR_ANGLE_PITCH + xangle, rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor); 			
// //			    v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , 0, rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);				
// 			}
 			       		 
// 		}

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
		
		/*自动航线部分*/
//		if(rc_data.gear < 0 && autoflighting == false)//左摇杆刚拨到上
//		{
//			armMotors = false;
//			takeoff = false;
//		}
//		if(rc_data.gear < 0)
//		{
//			autoflight();
//			autoflighting = true;
//		}else if(rc_data.gear == 0 && autoflighting == true){//左摇杆刚从上拨到中间
//			autoflighting = false;
//			Flow.TAR_POSITION_X = 0;
//			Flow.DISTANCE_X = 0;
//			Flow.TAR_ALT = Flow.OF_ALT2;
//		}
		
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
	static bool height_change_flag = false;     //高度突变标志位，当高度突变，高度变化大于10时，标志位为真
	static bool PITCH_ = false;   //当水平方向拨杆动时，标志位为真
	static bool ROLL_ = false;    //当水平方向拨杆动时，标志位为真
	static uint64_t tick           = 0; 
	static 	uint8_t frequency_50HZ =0;

	// adrc_position_x->Set_Beta_3();
	// adrc_position_y->Set_Beta_3();
	// adrc_position_z->Set_Beta_3();


	if(rc_data.pitch)
	{	PITCH_=true;  }
	if(rc_data.roll)
	{	ROLL_ =true;	}
	
	if((Flow.ALT_RATE_OF_CHANGE >=30)&&height_change_flag==false&& Flow.DETERMINED == true)
	{
		height_change_flag=true;
		z_divisor=0.01;
	}

	if ((Flow.ALT_RATE_OF_CHANGE >= 30) && (rc_data.pitch==0||rc_data.roll == 0) && Flow.DETERMINED == true)
	{
			xy_divisor = 0;
			CarPass = true;
	}	 

   if (height_change_flag == true && (Flow.ALT_RATE_OF_CHANGE < 30))
	{
	  if (pid_gettick() - tick > CONTROL_TIMEOUT)
				{
					z_divisor=1;
					xy_divisor = 1;
					CarPass=false;
					height_change_flag = false;
					Flow.TAR_ALT = Flow.ALT;
				}
	}
	else
	{  
	    tick = pid_gettick();
	}
		
	
		
	frequency_50HZ++;		
	if (frequency_50HZ==2)
	{
		frequency_50HZ=0;
		control_dt = (pid_gettick() - control_tick)/1000.f;
		control_tick = pid_gettick();

		if(rc_data.pitch==0 && PITCH_ ==false) // PITCH_ ==false说明没动过PITCH或者已经回中刹车完成，定点
		{ 
			adrc_position_x->ADRC_Control(Flow.TAR_POSITION_X,Flow.DISTANCE_X,Flow.DX_FIX,control_dt,pitch);
			adrc_velocity_x->ADRC_Control(adrc_position_x->u, Flow.DX_FIX,0, control_dt, pitch);
            Flow.TAR_ANGLE_PITCH = adrc_velocity_x->u*xy_divisor*x_divisor;
		}
		else
		{
			Flow.DISTANCE_X=0;
			adrc_position_x->Reset();
			//adrc_velocity_x->Reset();
		}

		if(rc_data.roll==0 && ROLL_ ==false) // ROLL_ ==false说明没动过ROLL，或者已经回中刹车完成，定点
		{
			adrc_position_y->ADRC_Control(Flow.TAR_POSITION_Y,Flow.DISTANCE_Y,Flow.DY_FIX,control_dt,roll);
			adrc_velocity_y->ADRC_Control(adrc_position_y->u, Flow.DY_FIX,0, control_dt, roll);
			Flow.TAR_ANGLE_ROLL = adrc_velocity_y->u*xy_divisor*y_divisor;
		}
		else
		{
			Flow.DISTANCE_Y=0;
			adrc_position_y->Reset();
			//adrc_velocity_y->Reset();
		}
	
		if ( rc_data.throttle == 0 &&Flow.DETERMINED == 1)
		{				
			adrc_position_z->ADRC_Control(Flow.TAR_ALT,Flow.ALT,(float)2024,control_dt,0);
			Flow.TAR_SPEED_Z=adrc_position_z->u; 
		}
		else
		{
			Flow.TAR_SPEED_Z=0;
		}
		
	}
	 
			
		
	if ((PITCH_ == true) && (rc_data.pitch == 0))//遥杆回中刹车
	{
		static uint64_t tick = pid_gettick();

		adrc_velocity_x->ADRC_Control(0, Flow.DX_FIX,0, control_dt, pitch);
		adrc_velocity_x->u=std_lib::constrain<float>(adrc_velocity_x->u,-adrc_velocity_x->u_max/3.0f,adrc_velocity_x->u_max/3.0f);

		Flow.TAR_ANGLE_PITCH=adrc_velocity_x->u*xy_divisor*x_divisor;

		if(Flow.DX  < 20 && Flow.DX > -20)
		{
			if (pid_gettick() - tick > CONTROL_TIMEOUT/4)
			{
				Flow.DISTANCE_X=0;
				Flow.TAR_POSITION_X = 0;
				adrc_position_x->e0=0;
				adrc_velocity_x->e0=0;
				adrc_position_x->KiTerm=0;
				adrc_velocity_x->KiTerm=0;
				adrc_velocity_x->Reset();

				PITCH_ = false;
				tick = pid_gettick();
			}
		}
		else
			tick = pid_gettick(); 
	}
	else if(rc_data.pitch!=0)//遥控控制
	{
		Flow.TAR_ANGLE_PITCH = rc_data.pitch/REMOTE_TO_ANGLE; //遥控量
	}
		
		
	if ((ROLL_ == true )&& (rc_data.roll == 0 )) //回中刹车 
	{
		static uint64_t tick = pid_gettick();				
		tik=0;

		adrc_velocity_y->ADRC_Control(0, Flow.DY_FIX,0, control_dt, roll);
		adrc_velocity_y->u=std_lib::constrain<float>(adrc_velocity_y->u,-adrc_velocity_y->u_max/3.0f,adrc_velocity_y->u_max/3.0f);

		Flow.TAR_ANGLE_ROLL = adrc_velocity_y->u*xy_divisor*y_divisor;
		if(Flow.DY < 20 && Flow.DY > -20)
		{
			if (pid_gettick() - tick > CONTROL_TIMEOUT/10)
			{
				adrc_position_y->e0=0;
				adrc_velocity_y->e0=0;
				adrc_position_y->KiTerm=0;
				adrc_velocity_y->KiTerm=0;
				Flow.TAR_POSITION_Y = 0;
				Flow.DISTANCE_Y=0;
				adrc_velocity_y->Reset();

				ROLL_ = false;
				tick = pid_gettick();
			}
		}
		else
			tick = pid_gettick();					
	}  
	else if(rc_data.roll!=0)//遥控控制
	{
		Flow.TAR_ANGLE_ROLL = - rc_data.roll/REMOTE_TO_ANGLE; //遥控量
	}
}


//通过灯是否闪烁判断此时飞控处于onboard sdk模式还是遥控模式
//通过灯是否闪烁判断此时飞控处于onboard sdk模式还是遥控模式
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
    // if (control_device.deviceStatus == 2 && control_device.flightStatus == 1)//SDK模式
    // {   
    //     //遥控控制
    //     if(rc_data.pitch!=0 || rc_data.roll!=0)
    //     {
    //       buzzer.SetMultiBeepMode(3,200,10,1000);//哔哔哔，哔哔哔,哔哔哔......
    //     }
    //     else//定点/刹车
    //     {
		  
    //         if(x_brake_flag==1||y_brake_flag==1)//刹车
    //         {
    //             buzzer.SetMultiBeepMode(2,200,10,1000);//哔哔，哔哔，哔哔
    //         }
    //         //else
    //         {
    //             buzzer.SetMultiBeepMode(1,200,10,1000);//哔,哔，哔,......
    //         }

    //     }

    // }
    // else//遥控模式
    // {   
    //     //v->releaseCtrlAuthority(); 

    //    // buzzer.SetMultiBeepMode(4,200,10,1000);//哔哔哔哔，哔哔哔哔
	//    	buzzer.SetMultiBeepMode(20,100,50,0);

    // }
	//  buzzer.update(); 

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