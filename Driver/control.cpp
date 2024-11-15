#include "control.h"
#include "filters.h"
#include "main.h"
#include <math.h>
#ifdef PID_pid
bool auto_success_flag =false;
bool RC_move_flag = false;
bool Fixed_point_flag=false;  //定点锁敌标志位，用于锁住敌人，消除水平位移高度变化的影响
static bool sdk_mode = 0;
float last_current_x[50];
float last_current_y[50];
//1-1.15-0
//1-0-0.015*0.001
//1-1.2-0.015*0.001
//1.5-1.0-0.015*0.001
float position_x_p=1.4;    //2 ;         //2.4;    //2.5;//1.6;//1.0*0.7;//3;//1;      2.5 ->2.4 ->1.3->
float position_x_i= 0 ;    //50;//0.8;//1.2*0.7;//0.0004;//0;
float position_x_d= 0   ; //0;//0.000002;//0.015*0.001*0.7;
float position_x_imax=0 ; //5;
float position_x_outmax=12 ;     //25 ;       //15;  //20;                                13.5->15  ->10 ->14

float speed_x_p=0.11 ;         //0.11   ;    //0.16;//0.3;//0.12;//0.15//0.3                      ->0.16->0.14->0.13
float speed_x_i=  80;      //40;                                                  ->40  ->50  ->
float speed_x_d=   0;      //0;//0.022*0.001;//0.000032;//0.000045;//0;           
float speed_x_imax=  1.5;     //1;                                                ->1   ->1.5 ->
float speed_x_outmax= 5 ;        //4;    //6;                                                 ->3   ->5   ->

//posi p = 3;i = 0.0004(speed p = 0.12;d = 0)
float position_y_p=1.8;//1.65;//1.0*0.7;//3;//1;
float position_y_i=0;//0.85;//1.2*0.7;//0.0004;//速度p=0.12d=0的情况//0;
float position_y_d=0;//0.015*0.001*0.7;
float position_y_imax=0;
float position_y_outmax=17;

float speed_y_p=0.12;//0.22;//0.3;//0.12;//0.15
float speed_y_i=50;
float speed_y_d=0;//0.0000001;//0.032*0.001;//0.000032;//0.000045;//0;//上位机调参出来此处要乘0.001！
float speed_y_imax=2;
float speed_y_outmax=5;

float position_z_p=0.03;
float position_z_i=0;
float position_z_d=0;
float position_z_imax=0;
float position_z_outmax=1;

bool flag = false;
//p=0.16;d=0.0185 195*0.001;i=0.015

//0.16-0-0.022
//0.12-0.2-0

//float speed_x_p=0.35;//0.3;//0.12;//0.15//0.3
//float speed_x_i=0;
//float speed_x_d=0;//0.022*0.001;//0.000032;//0.000045;//0;
//float speed_x_imax=0;
//float speed_x_outmax=5;

//0.16(0.14)-0.022
//float speed_y_p=0.26;//0.22;//0.3;//0.12;//0.15
//float speed_y_i=0;
//float speed_y_d=0;//0.0000001;//0.032*0.001;//0.000032;//0.000045;//0;//上位机调参出来此处要乘0.001！
//float speed_y_imax=0;
//float speed_y_outmax=10;
float 	z_divisor=1;
float 	xy_divisor=1;

int8_t control_flag;
int8_t one_flag;

MeanFilter<3> xfilter ;  //5->3
MeanFilter<3> yfilter ;
uint8_t tik=0;
myPID  Pid_position_x;//= {  1.0   , 0 , 0    , 0  , 45.0       };p i d lm error om
myPID  Pid_position_y;// = {  1.0   , 0 , 0    , 0  , 45.0       };
myPID  Pid_position_z ;//= {  0.020 , 0 , 0    , 0  , 10.0       };
myPID  Pid_speed_x ;//   = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};
myPID  Pid_speed_y  ;//  = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};

bool autoflighting = false; 
bool armMotors = false;
bool takeoff = false;
bool CarPass = false;
int CarPassTimes = 0;
bool danger = false;

bool flowTruth_x=true;
bool flowTruth_y=true;


float FeedForward = -0.05;

void pid_config()
{
	static bool tick=false;
	if(tick==false)
	{
		tick=true;
		Pid_position_x.getMicroTick_regist(pid_gettick);
		Pid_position_y.getMicroTick_regist(pid_gettick);
		Pid_position_z.getMicroTick_regist(pid_gettick);
		Pid_speed_x.getMicroTick_regist(pid_gettick);
		Pid_speed_y.getMicroTick_regist(pid_gettick);
	}
	Pid_position_x.SetPIDParam(position_x_p,position_x_i,position_x_d,position_x_imax,position_x_outmax);
	Pid_position_y.SetPIDParam(position_y_p,position_y_i,position_y_d,position_y_imax,position_y_outmax);
	Pid_position_z.SetPIDParam(position_z_p,position_z_i,position_z_d,position_z_imax,position_z_outmax);
	Pid_speed_x.SetPIDParam(speed_x_p,speed_x_i,speed_x_d,speed_x_imax,speed_x_outmax);
	Pid_speed_x.I_SeparThresh=20;
	Pid_speed_y.SetPIDParam(speed_y_p,speed_y_i,speed_y_d,speed_y_imax,speed_y_outmax);
	Pid_speed_y.I_SeparThresh=20;
	Pid_position_z.SetPIDParam(position_z_p,position_z_i,position_z_d,position_z_imax,position_z_outmax);
}
uint64_t pid_gettick()
{
	return v->protocolLayer->getDriver()->getTimeStamp();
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
    		  Flow.TAR_POSITION_X =Flow.TAR_POSITION_Y =0;
    		  Flow.DIS_x_last=Flow.DIS_X;
    		  Flow.DIS_y_last=Flow.DIS_Y;
    			xy_divisor = 1;
    			CarPass = false;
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
    	}
    	//动油门摇杆后要重新确定第三方测距模块目标高度，方便飞行维持高度稳定
    	if ((rc_data.throttle != 0) && v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() !=  VehicleStatus::FlightStatus::STOPED)
    	{			
        tick = v->protocolLayer->getDriver()->getTimeStamp();	
        Flow.DETERMINED = false;
    	}
    	else
    	{
    		  //动油门回中一段时间后再记下目标高度，先让飞机垂直方向上的速度降低，不然立马确认高度反应可能有点剧烈
    		  if (v->protocolLayer->getDriver()->getTimeStamp() - tick > CONTROL_TIMEOUT && Flow.DETERMINED == false)                                                                                                                                                 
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
		if ((rc_data.pitch != 0 || rc_data.roll != 0) && v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
		{
		//俯仰或横滚不为0的飞行状态
				flag = false;
				Fixed_point_flag=0;
	     if (rc_data.throttle != 0)			
	         //v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE + yangle , -rc_data.pitch/REMOTE_TO_ANGLE + xangle , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
			 v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE , -rc_data.pitch/REMOTE_TO_ANGLE  , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);	
	     else 
			      // v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE + yangle , -rc_data.pitch/REMOTE_TO_ANGLE + xangle,  rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);
				   v->control->attitudeAndVertPosCtrl( rc_data.roll/REMOTE_TO_ANGLE  , -rc_data.pitch/REMOTE_TO_ANGLE ,  rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);	    					 				 
		}
		else if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>() ==  VehicleStatus::FlightStatus::IN_AIR)
		{
		//俯仰和横滚为0的飞行状态	
		    //注意光流最终输出的角度要限制好幅度	包括api其他的角度控制。
				flag = true;
			if (rc_data.throttle != 0)
			  {
				  //v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , -Flow.TAR_ANGLE_PITCH + xangle, rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
				   v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL  , -Flow.TAR_ANGLE_PITCH , rc_data.yaw/REMOTE_TO_VEL , rc_data.throttle/REMOTE_TO_VERTICAL);
				   Fixed_point_flag=0;
			  }
			      
	    	else
			{
				//v->control->attitudeAndVertPosCtrl( -Flow.TAR_ANGLE_ROLL + yangle , -Flow.TAR_ANGLE_PITCH + xangle, rc_data.yaw/REMOTE_TO_VEL , Flow.TAR_SPEED_Z*z_divisor);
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
      static bool     last_rc_pitch  = false; 	  
	  static bool     last_rc_roll   = false; 
	  static uint64_t tick           = 0;
	  static uint8_t  frequency_50HZ = 0;
	  static bool height_change_flag = false;
	  
	  input(Flow.DX_2,Flow.DY_2);
	  //sdk模式，遥控不在中间的时候，需要置相关标志位，关掉对应轴向的位置控制，回中时，使用光流数据进行刹车  
	  if (rc_data.pitch!= 0)
			  last_rc_pitch = true;
		
	  if (rc_data.roll != 0)
			  last_rc_roll  = true;	


	  /*在处于定位模式下时 Flow.DETERMINED == true 说明已经确定激光目标高度  此时飞行过程中，有可能经过一些不平的地方或者小车从下面经过或者飞机偏航（激光不在飞机正中间），
	    导致激光数据突变，如果变化超过一定范围（10cm），削弱激光修正高度的比例,不然飞机高度容易不稳定（激光修正的比例系数不能为0，室内气压定高不好）*/
		if ((Flow.ALT_RATE_OF_CHANGE >= 10) && height_change_flag == false && Flow.DETERMINED == true)
		{
		    height_change_flag = true;	
				z_divisor=0.01;
//			/*水平位置也确定时，高度变化过大应该是底下有车子经过，削弱光流的权重，防止跟着底下的车子跑了*/
//			if(rc_data.pitch==0||rc_data.roll == 0)
//				xy_divisor = 0;
		}	 
		if ((Flow.ALT_RATE_OF_CHANGE >= 10) && (rc_data.pitch==0||rc_data.roll == 0) && Flow.DETERMINED == true)
		{
				xy_divisor = 0;
				CarPass = true;
		}	 
		/*较长时间下方有车子移动，或者经常在不平的地面飞行，那么飞机因为激光修正的削弱，短时间不会出现掉高现象，当垂直的速度稳定一段时间，
		重新确定当前激光高度为目标高度，并且加大激光修正 ，这样可以防止车子停飞机下端或者飞机飞到一些与当前位置高度不同的地方出现高度变化严重现象
		*/
		if (height_change_flag == true && (Flow.ALT_RATE_OF_CHANGE < 10))
		{
		    if (v->protocolLayer->getDriver()->getTimeStamp() - tick > CONTROL_TIMEOUT)
				{
					z_divisor=1;
					xy_divisor = 1;
					height_change_flag = false;
					Flow.TAR_ALT = Flow.ALT;
				}
		}
		else
		    tick = v->protocolLayer->getDriver()->getTimeStamp();	 	
		

		//高度位置&水平位置环采用50HZ执行频率，水平位置的速度环使用100HZ
		frequency_50HZ++;
		if (frequency_50HZ == 2)
		{
						/*通过左边拨杆更改target值*/
//			if(rc_data.gear<0)
//			{
//				  Flow.TAR_POSITION_X = 100;
//			}
//			else 
//			{
//				Flow.TAR_POSITION_X = 0;
//			}	
			
			  frequency_50HZ = 0;
				Pid_position_x.Target=Flow.TAR_POSITION_X;
				Pid_position_x.Current=Flow.DISTANCE_X;
			
				Pid_position_y.Target=Flow.TAR_POSITION_Y;
				Pid_position_y.Current=Flow.DISTANCE_Y;
			
				Flow.TAR_SPEED_X=Pid_position_x.Adjust();
				Flow.TAR_SPEED_Y=Pid_position_y.Adjust();
			  if (rc_data.throttle != 0)
				{
	        //改变高度的时候，可以把光流的参数改小点，等高度确定再恢复，因为飞机高度变化，会引起光流数据变化
					  Flow.DISTANCE_X = Flow.DISTANCE_Y = 0;
					  Flow.DIS_x_last=Flow.DIS_X;
					  Flow.DIS_y_last=Flow.DIS_Y;
						xy_divisor = 1;
						CarPass = false;
				}
		    //油门回中并且目标高度确定，用PID输出控制飞机的垂直方向速度，防止飞机掉高严重
				if (rc_data.throttle == 0 && Flow.DETERMINED == 1)
				{
						//Flow.TAR_SPEED_Z = Position_Type_PID(&err_position_z , &Pid_position_z , Flow.OF_ALT, Flow.TAR_ALT        );
						Pid_position_z.Current=Flow.ALT;
						Pid_position_z.Target=Flow.TAR_ALT;
						Flow.TAR_SPEED_Z=Pid_position_z.Adjust();
//						xy_divisor = 1;
						Fixed_point_flag=1;
				}					
		}
		

	  /*   方向杆回中的时候，此时用光流的数据进行刹车并且悬停 ，先让飞机停下来，所以把目标速度设置为0，当飞机水平位置移动变慢时，
		   确定一段时间内速度变慢。这时就可以把当前位置记为目标位置 
		*/
		
		if (last_rc_pitch == true && rc_data.pitch == 0)//刚回中一段时间，目标速度置为0
		{
			static uint64_t tick = 0;
			
			//Flow.TAR_ANGLE_PITCH = Position_Type_PID(&err_speed_x , &Pid_speed_x , (fp32)Flow.OF_DX2 , 0);



			Pid_speed_x.Target=Flow.TAR_SPEED_X;
			
			Pid_speed_x.Current=Flow.DX_2;

//    /*当光流模块由于环境因素无法正常读取数据时（即始终保持不变）让out=0，停止pid计算*/
      
//			if((last_current_x[0]==last_current_x[49])&&(last_current_x[0]==last_current_x[25])&&(last_current_x[0]!=0))
//			{
//				flowTruth_x=false;
//			}
//			if(flowTruth_x)
//				Pid_speed_x.Out=0;
//			else
			
			
			Pid_speed_x.Out=xfilter.f(Pid_speed_x.Adjust());
			//Pid_speed_x.Out=Pid_speed_x.Adjust();  //加了中值滤波后理论输出与实际输出相差过大
			Flow.TAR_ANGLE_PITCH=Pid_speed_x.Out*xy_divisor;

//			Flow.TAR_ANGLE_PITCH=Pid_speed_x.Out*1;
			
			if(Flow.DX_2 < CONTROL_SPEED && Flow.DX_2 > -CONTROL_SPEED)  //20->10   10->5
			{
				if (v->protocolLayer->getDriver()->getTimeStamp() - tick > CONTROL_TIMEOUT/4)//一段时间变慢  
			 	{
					Flow.DISTANCE_X = 0;//当前位置标记目标
					Flow.TAR_POSITION_X = 0;
					Flow.DIS_x_last=Flow.DIS_X;
					last_rc_pitch = false;
	
					tick = v->protocolLayer->getDriver()->getTimeStamp();
					Fixed_point_flag=1;
				}
			}
			else
				tick = v->protocolLayer->getDriver()->getTimeStamp(); 
		}
		else//回中一段时间后，目标速度为位置环计算出的速度
		{
//			if(rc_data.gear==0)
//			{
//				Flow.TAR_POSITION_X = 100;
//				//Pid_speed_y.Target = Flow.TAR_SPEED_Y;
//			}
//			else 
//			{
//				Flow.TAR_POSITION_X = 0;
//				//Pid_speed_y.Target =0;
//			}	

			Pid_speed_x.Target=Flow.TAR_SPEED_X;//？？改
			
			Pid_speed_x.Current=Flow.DX_2;

//			if(Pid_speed_x.Error>50)
//			{
//				Pid_speed_x.Kp=2;
//			}
			
			/*当光流模块由于环境因素无法正常读取数据时（即始终保持不变）让out=0，停止pid计算*/

//			if((last_current_x[0]==last_current_x[49])&&(last_current_x[0]==last_current_x[25])&&(last_current_x[0]!=0))
//			{
//				flowTruth_x=false;
//			}
//			if(flowTruth_x)
//				Pid_speed_x.Out=0;
//			else
			
			
			Pid_speed_x.Out=xfilter.f(Pid_speed_x.Adjust());
			//Pid_speed_x.Out=Pid_speed_x.Adjust();
			Flow.TAR_ANGLE_PITCH = Pid_speed_x.Out*xy_divisor;
//			Flow.TAR_ANGLE_PITCH = Pid_speed_x.Out*1;
		}
		
		if (last_rc_roll == true && rc_data.roll == 0 )  
		{
			static uint64_t tick = 0;
//			if(rc_data.gear==0)
//			{
//				Flow.TAR_SPEED_Y = 50;
//				//Pid_speed_y.Target = Flow.TAR_SPEED_Y;
//			}
//			else 
//			{
//				Flow.TAR_SPEED_Y = 0;
//				//Pid_speed_y.Target =0;
		
			Pid_speed_y.Target=Flow.TAR_SPEED_Y;
			tik=0;
			//Flow.TAR_SPEED_Y=0;//调速度环时注释

//			if(last_current_y-Flow.DY_2==0)
//				{
//			    Pid_speed_y .Current=Pid_speed_y.Target ;
//		    }
//		  else
//		    {
//		    	Pid_speed_y.Current=(fp32)Flow.DY_2;
//		    }
//		  last_current_y=Flow.DY_2;	


			Pid_speed_y.Current=Flow.DY_2;

//			/*当光流模块由于环境因素无法正常读取数据时（即始终保持不变）让out=0，停止pid计算*/
//	  	if(last_current_y-Flow.DY_2==0)
//  		{
//		  	Pid_speed_y .Out=0 ;
//  		}
//	  	else
//	  	{
//		  	Pid_speed_y.Out=xfilter.f(Pid_speed_y.Adjust());
//	  	}
//	  	last_current_y=Flow.DY_2;		

//			if((last_current_y[0]==last_current_y[49])&&(last_current_y[0]==last_current_y[25])&&(last_current_y[0]!=0))
//			{
//				flowTruth_y=false;
//			}
//			if(flowTruth_y)
//				Pid_speed_y.Out=0;
//			else
			Pid_speed_y.Out=yfilter.f(Pid_speed_y.Adjust());
			//Pid_speed_y.Out=Pid_speed_y.Adjust();
			Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*xy_divisor;
//			Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*1;
			if(Flow.DY_2 < CONTROL_SPEED && Flow.DY_2 > -CONTROL_SPEED)  //20->10  10->5
			{
			  if (v->protocolLayer->getDriver()->getTimeStamp() - tick > CONTROL_TIMEOUT/12)  //
				{
					Flow.DISTANCE_Y = 0;
					Flow.TAR_POSITION_Y = 0;
					Flow.DIS_y_last=Flow.DIS_Y;
					last_rc_roll = false;
					tick = v->protocolLayer->getDriver()->getTimeStamp();
					Fixed_point_flag=1;
				}
			}
			else
				tick = v->protocolLayer->getDriver()->getTimeStamp();					
		}
		else
		{
//			if(rc_data.gear==0)
//			{
//				Flow.TAR_SPEED_Y = 50;
//				//Pid_speed_y.Target = Flow.TAR_SPEED_Y;
//			}
//			else 
//			{
//				Flow.TAR_SPEED_Y = 0;
//				//Pid_speed_y.Target =0;
//			}			
			Pid_speed_y.Target=Flow.TAR_SPEED_Y;//？？改
			Pid_speed_y.Current=(fp32)Flow.DY_2;

//			if((last_current_y[0]==last_current_y[49])&&(last_current_y[0]==last_current_y[25])&&(last_current_y[0]!=0))
//			{
//				flowTruth_y=false;
//			}
//			if(flowTruth_y)
//				Pid_speed_y.Out=0;
//			else
			Pid_speed_y.Out=yfilter.f(Pid_speed_y.Adjust());
			//Pid_speed_y.Out=Pid_speed_y.Adjust();
			Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*xy_divisor;
//			//调速度
//				

////				if(rc_data.gear>=0)
////				{
////					Pid_speed_y.Target=0;
////					if((tik&0xf0)==0x10&&(tik&0x0f)==1)
////					{
////						tik=0x20;					
////					}
////					if((tik&0xf0)==0x20&&(tik&0x0f)==1)
////					{
////						tik=0x10;
////					}
////				}
////				if(tik==0)
////				{
////					Pid_speed_y.Target=0;
////					tik=0x11;
////				}
////				if(rc_data.gear<SDK_MODE&&tik==0x10)
////				{
////					Pid_speed_y.Target=Flow.TAR_SPEED_Y;
////					tik|=1;
////				}
////				if(rc_data.gear<SDK_MODE&&tik==0x20)
////				{
////					Pid_speed_y.Target=-Flow.TAR_SPEED_Y;
////					tik|=1;
////				}			
//    

////				//调位置
////				if(rc_data.gear>=0)
////				{
////					Flow.TAR_POSITION_Y = 0;
////					if((tik&0xf0)==0x10&&(tik&0x0f)==1)
////					{
////						tik=0x20;					
////					}
////					if((tik&0xf0)==0x20&&(tik&0x0f)==1)
////					{
////						tik=0x10;
////					}
////				}
////				if(tik==0)
////				{
////					Pid_speed_y.Target=0;
////					tik=0x11;
////				}
////				if(rc_data.gear<SDK_MODE&&tik==0x10)
////				{
////					Flow.TAR_POSITION_Y = 150;
////					tik|=1;
////				}
////				if(rc_data.gear<SDK_MODE&&tik==0x20)
////				{
////					Flow.TAR_POSITION_Y = -150;
////					tik|=1;
////				}		


//				Pid_speed_y.Current=(fp32)Flow.DY_2;
//				Pid_speed_y.Target=Flow.TAR_SPEED_Y;//调速度环时注释掉
////				Pid_speed_y.Target=0;
//				Pid_speed_y.Out=yfilter.f(Pid_speed_y.Adjust());
//				Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*xy_divisor;
////				Flow.TAR_ANGLE_ROLL = Pid_speed_y.Out*1;
		}
		
}


//通过灯是否闪烁判断此时飞控处于onboard sdk模式还是遥控模式
void control_mode()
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


void blink(void)//指示灯闪烁任务
{
		static uint64_t tick = 0;	
		static uint8_t toggle = 0;
		if(autoflighting){
				if(v->protocolLayer->getDriver()->getTimeStamp() - tick >= 1000)
				{
						
						toggle = ~toggle;
						if(toggle){
								led_off;
						}else{
								led_on;
						}
				tick = v->protocolLayer->getDriver()->getTimeStamp();	
				}
		}
		if(CarPass){
				if(v->protocolLayer->getDriver()->getTimeStamp() - tick >= 100)
				{
						toggle = ~toggle;
						if(toggle){
								led_off;
						}else{
								led_on;
						}
				tick = v->protocolLayer->getDriver()->getTimeStamp();	
				}
		}


}
#endif