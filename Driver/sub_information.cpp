#include "sub_information.h"
#include "main.h"
#include "data_fusion.h"
#include "quaternion_reslove.h"
#include "adrc.h"


static uint8_t pkgIndex=0;	
static uint8_t pkgIndex1;	
fp32 pitch , roll, yaw;
Telemetry::TypeMap<Telemetry::TOPIC_RC>::type                 	rc_data;
Telemetry::TypeMap<Telemetry::TOPIC_QUATERNION>::type         	quaternion;
Telemetry::Vector3f    AttitudeAngle;
Telemetry::TypeMap<Telemetry::TOPIC_STATUS_FLIGHT>::type      	status_flight;
Telemetry::TypeMap<Telemetry::TOPIC_HEIGHT_FUSION>::type      	height_fusion;
Telemetry::TypeMap<Telemetry::TOPIC_ACCELERATION_BODY>::type  	accel_body;
Telemetry::TypeMap<Telemetry::TOPIC_CONTROL_DEVICE>::type     	control_device;
Telemetry::TypeMap<Telemetry::TOPIC_HEIGHT_HOMEPOINT>::type   	height_homepoint;
Telemetry::TypeMap<Telemetry::TOPIC_ALTITUDE_FUSIONED>::type  	altitude_fusioned;      //飞控直接反馈的高度数据，用于融合激光模块
Telemetry::TypeMap<Telemetry::TOPIC_ALTITUDE_BAROMETER>::type 	altitude_barometer;
Telemetry::TypeMap<Telemetry::TOPIC_BATTERY_INFO>::type       	battery_info;
Telemetry::TypeMap<Telemetry::TOPIC_ACCELERATION_GROUND>::type  accel_ground={0};
Telemetry::TypeMap<Telemetry::TOPIC_VELOCITY>::type  			velocity_ground;
Telemetry::TypeMap<Telemetry::TOPIC_RC_WITH_FLAG_DATA>::type    rc_connect_state;  //遥控归一化通道数据和连接状态
float a3height;                                                                          //对飞控的高度数据进行处理后的数据，直接融合激光
uint8_t ready_flag;  
uint8_t remind_bullet_flag;

static bool Sub_50HZ_Information_Init();  
static bool Sub_100HZ_Information_Init(); 
static bool Sub_1000HZ_Information_Init();


//订阅N3飞控信息，具体订阅频率看DJI Assistant，可以通过上位机配置订阅信息频率
void Sub_50HZ_Information_Task(void)
{
	  static bool init_ready = false;
	  static bool init_flag  = false;
	  static bool run_once = false;
	  static float a3height_offset = 0;
	  static float flow_height_offset = 0;
	  if (init_flag == false)
	  {
		 init_ready = Sub_50HZ_Information_Init();
		 init_flag  = true;
		 delay_nms(500);
	  }

	  if(Flow.ALT&&altitude_fusioned)
	  {
		  if(!run_once)
		  {
			a3height_offset = altitude_fusioned;
			flow_height_offset = Flow.ALT;
			run_once = true;
		  }
	  }

		rc_data            =  v->subscribe->getValue<Telemetry::TOPIC_RC>();                 //遥控器数据
		height_fusion      =  v->subscribe->getValue<Telemetry::TOPIC_HEIGHT_FUSION>();      //当前地面相对高度
		altitude_barometer =  v->subscribe->getValue<Telemetry::TOPIC_ALTITUDE_BAROMETER>(); //气压计高度原始数据
		
		altitude_fusioned  =  v->subscribe->getValue<Telemetry::TOPIC_ALTITUDE_FUSIONED>();   //气压计融合高度,用于融合光流模块
		status_flight      =  v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>();		  //飞行状态，起飞还是降落
		control_device     =  v->subscribe->getValue<Telemetry::TOPIC_CONTROL_DEVICE>();      //控制模式，未用到
		battery_info	   =  v->subscribe->getValue<Telemetry::TOPIC_BATTERY_INFO>();        //电池信息
    	velocity_ground    =  v->subscribe->getValue<Telemetry::TOPIC_VELOCITY>();            //地面速度

		quaternion         =  v->subscribe->getValue<Telemetry::TOPIC_QUATERNION>();	      //飞行器四元数
		accel_body         =  v->subscribe->getValue<Telemetry::TOPIC_ACCELERATION_BODY>();
        
        rc_connect_state   =  v->subscribe->getValue<Telemetry::TOPIC_RC_WITH_FLAG_DATA>(); //遥控器连接状态和通道归一化数据
		
		accel_body.x=(fabs(accel_body.x)<0.15)?0:100*accel_body.x;  //死区控制 统一单位 cm/s^2
		accel_body.y=(fabs(accel_body.y)<0.15)?0:100*accel_body.y;
		

		
		//将机架的四元数转化为欧拉角
		yaw   = toEulerAngle((static_cast<void*>(&quaternion))).z / DEG2RAD;
  		pitch = toEulerAngle((static_cast<void*>(&quaternion))).x / DEG2RAD;
	 	roll  = toEulerAngle((static_cast<void*>(&quaternion))).y / DEG2RAD;
		float yaw2flow = 0;

		Accel_Quaternion_Reslove.reslove(accel_body,yaw2flow,pitch,roll);
		accel_ground = Accel_Quaternion_Reslove.AccelToGroundAxisAngle;

		//对飞控高度速度处理，统一单位和初始位置
		if(run_once)
		{
			a3height = (altitude_fusioned - a3height_offset)*100 + flow_height_offset;
		}
		

		rc_deadline_limit(rc_data.throttle , rc_data.throttle , RC_DEAD);  //死区控制1000，有点大，测试后看情况改小
		rc_deadline_limit(rc_data.pitch    , rc_data.pitch    , RC_DEAD);
		rc_deadline_limit(rc_data.roll     , rc_data.roll     , RC_DEAD);   
		rc_deadline_limit(rc_data.yaw      , rc_data.yaw      , RC_DEAD);

}

void Sub_100HZ_Information_Task(void)
{
	  static bool init_ready = false;
	  static bool init_flag  = false;
	  if (init_flag == false)
		{
			init_ready = Sub_100HZ_Information_Init();
			init_flag  = true;
			delay_nms(500);
		}
		quaternion         =  v->subscribe->getValue<Telemetry::TOPIC_QUATERNION>();	          //飞行器四元数
		accel_body         =  v->subscribe->getValue<Telemetry::TOPIC_ACCELERATION_BODY>();

		accel_body.x=(fabs(accel_body.x)<0.15)?0:100*accel_body.x;  //死区控制 统一单位 cm/s^2
		accel_body.y=(fabs(accel_body.y)<0.15)?0:100*accel_body.y;
		
		yaw   = toEulerAngle((static_cast<void*>(&quaternion))).z / DEG2RAD;
  	    pitch = toEulerAngle((static_cast<void*>(&quaternion))).x / DEG2RAD;
	    roll  = toEulerAngle((static_cast<void*>(&quaternion))).y / DEG2RAD;
		float yaw2flow = 0;

		Accel_Quaternion_Reslove.reslove(accel_body,yaw2flow,pitch,roll);
		accel_ground = Accel_Quaternion_Reslove.AccelToGroundAxisAngle;
}

#pragma pack(1)
typedef struct
{
	float pitch;       //-90~90
	float roll;        //-90~90
    float yaw;         //-180~180
	float height;      //
	float vx;          //光流
	float vy;          //
	float vz=0;          
	uint8_t Fixed_point_flag;   //定点悬停标志位
	uint8_t ready_flag;         //准备好标志位
	uint8_t remind_bullet_flag; //提醒射击标志位
	uint8_t crc8_check = 0x00;;               //CRC8校验
}Send2Gimbal_DataPack;
#pragma pack()

Send2Gimbal_DataPack Send2Gimbal;

          /*疑似有bug，卡了其他任务*/
// void Sent_EulerAngle(USART_TypeDef* usart)
// {
// 	Send2Gimbal.pitch = pitch;
// 	Send2Gimbal.roll  = roll;
// 	Send2Gimbal.yaw   = yaw;

// 	Send2Gimbal.height = (float)Flow.ALT;

// 	Send2Gimbal.vx = Flow.DX;
// 	Send2Gimbal.vy = Flow.DY;

// 	Send2Gimbal.Fixed_point_flag = Fixed_point_flag;
// 	Send2Gimbal.ready_flag = ready_flag;
// 	Send2Gimbal.remind_bullet_flag = remind_bullet_flag;
    
// 	Send2Gimbal.crc8_check = std_lib::CRC8((uint8_t *)&Send2Gimbal, sizeof(Send2Gimbal)-1);
	

// 	for(int i = 0;i<sizeof(Send2Gimbal_DataPack);i++)
// 	{   
// 		uint8_t *pdata = (uint8_t *)&Send2Gimbal;
// 		while (USART_GetFlagStatus(usart, USART_FLAG_TC) == RESET);	
// 		USART_SendData(usart, pdata[i]);
// 	}
// }
void Sent_EulerAngle()
{
	Send2Gimbal.pitch = pitch;
	Send2Gimbal.roll  = roll;
	Send2Gimbal.yaw   = yaw;

	Send2Gimbal.height = (float)Flow.ALT;

	Send2Gimbal.vx = Flow.DX;
	Send2Gimbal.vy = Flow.DY;

	Send2Gimbal.Fixed_point_flag = Fixed_point_flag;
	Send2Gimbal.ready_flag = ready_flag;
	Send2Gimbal.remind_bullet_flag = remind_bullet_flag;
    
	Send2Gimbal.crc8_check = std_lib::CRC8((uint8_t *)&Send2Gimbal, sizeof(Send2Gimbal)-1);

	Uart6_DMA_Send((uint8_t*)&Send2Gimbal,sizeof(Send2Gimbal));
}

//-------------------------------------------------------------------以上--
void BoardCommu()
{
	if(rc_data.gear == SDK_MODE)
	{
		ready_flag = 0; 
	}
	else
	{
		ready_flag = 1; 
	}
	if(rc_data.throttle < -5000)
	{
		remind_bullet_flag = 1;
	}
	else
	{
		remind_bullet_flag = 0;
	}
			
	//Sent_EulerAngle(USART3);
	Sent_EulerAngle();
}


void Sub_1000HZ_Information_Task(void)
{
	  static bool init_ready = false;
	  static bool init_flag  = false;
	
	  if (init_flag == false)
		{
			init_ready = Sub_1000HZ_Information_Init();
			init_flag  = true;
		}
	
	  if (init_ready != false)
       //! Start listening to subscribed packages
        v->subscribe->startPackage(pkgIndex1);		
		
		control_device = v->subscribe->getValue<Telemetry::TOPIC_CONTROL_DEVICE>();
		status_flight  = v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>();
}


static bool Sub_50HZ_Information_Init()
{
		if (v->getFwVersion() != Version::M100_31)
		{	
			pkgIndex = 0;
			int freq = 50;
			Telemetry::TopicName topicList50Hz[] = 
			{
				Telemetry::TOPIC_RC ,
				Telemetry::TOPIC_HEIGHT_FUSION ,
				Telemetry::TOPIC_ALTITUDE_BAROMETER , 
				Telemetry::TOPIC_ALTITUDE_FUSIONED,
				Telemetry::TOPIC_STATUS_FLIGHT,
				Telemetry::TOPIC_CONTROL_DEVICE,
				Telemetry::TOPIC_QUATERNION,
				Telemetry::TOPIC_ACCELERATION_BODY,
				Telemetry::TOPIC_BATTERY_INFO,
				Telemetry::TOPIC_VELOCITY,
				Telemetry::TOPIC_RC_WITH_FLAG_DATA //遥控器连接判断
			};				
			int numTopic = sizeof(topicList50Hz) / sizeof(topicList50Hz[0]);
			bool enableTimestamp = false;

			bool pkgStatus = v->subscribe->initPackageFromTopicList( pkgIndex, numTopic, topicList50Hz, enableTimestamp, freq);
			if (!(pkgStatus))
			{
				return pkgStatus;
			}			
			v->subscribe->startPackage(pkgIndex);	
		}

}

static bool Sub_100HZ_Information_Init()
{
		if (v->getFwVersion() != Version::M100_31)
		{	
			// Telemetry: Subscribe freq 100 Hz
			pkgIndex                             = 1;
			int                  freq            = 100;
			Telemetry::TopicName topicList100Hz[] = {Telemetry::TOPIC_QUATERNION,
			Telemetry::TOPIC_ACCELERATION_BODY};			
			int  numTopic        = sizeof(topicList100Hz) / sizeof(topicList100Hz[0]);
			bool enableTimestamp = false;

			bool pkgStatus = v->subscribe->initPackageFromTopicList(
				pkgIndex, numTopic, topicList100Hz, enableTimestamp, freq);
			if (!(pkgStatus))
			{
				return pkgStatus;
			}			
			v->subscribe->startPackage(pkgIndex);	
		}

}

	
static bool Sub_1000HZ_Information_Init()
{
		if (v->getFwVersion() != Version::M100_31)
		{	
			// Telemetry: Subscribe to flight status and mode at freq 10 Hz
			pkgIndex                             = 0;
			int                  freq            = 10;
			Telemetry::TopicName topicList1000Hz[] = {
					Telemetry::TOPIC_STATUS_FLIGHT , Telemetry::TOPIC_CONTROL_DEVICE
			};
			int  numTopic        = sizeof(topicList1000Hz) / sizeof(topicList1000Hz[0]);
			bool enableTimestamp = false;

			bool pkgStatus = v->subscribe->initPackageFromTopicList(
				pkgIndex1, numTopic, topicList1000Hz, enableTimestamp, freq);
			if (!(pkgStatus))
			{
				return pkgStatus;
			}			
		}	
}
