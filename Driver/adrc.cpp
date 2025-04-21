#include "adrc.h"
#include "math.h"
#include "main.h"
#include "ZPSOAlgorithm.h"


Fhan_Data* adrc_position_x=new Fhan_Data;
Fhan_Data* adrc_position_y=new Fhan_Data;
Fhan_Data* adrc_position_z=new Fhan_Data;
Fhan_Data* adrc_velocity_x=new Fhan_Data;
Fhan_Data* adrc_velocity_y=new Fhan_Data;


float Cal_time;

float ADRC_Unit[5][10]=
{
/*TD跟踪微分器   改进最速TD,h0=N*h      扩张状态观测器ESO           扰动补偿     非线性组合*/
/*  r       h       w             b0          beta_1          beta_2        alpha1      alpha2      h0          zeta*/
//  {200  ,0.015 ,   30,       150,      0.63,        0,          0.5,        0.25,      0.045,      0.01},
 {200,    0.02,    38.9994698,   0.025,        0.78,    						0.18,   					0.5,        0.3,      0.045,      0.01},
 //{200  ,0.015 ,   27,       250,      1.60,        0,          0.5,        0.25,      0.045,      0.01},
//  {200  ,0.015 ,   25,       100,      0.7,         0,          0.5 ,       0.25,      0.045,      0.01},
// {200,    0.02,    20,           1.6,        1.2,          			 0.3,              0.5,        0.3,      0.045,      0.025},
 {200,    0.02,    20,           1.6,        1.2,          			 0.5,              0.5,        0.3,      0.045,      0.025},

 {100,    0.02,    40,           150,        0.03,          			0,            0.5,        0.25,      0.045,      0.06},
 {200  ,  0.015 ,   30,         150,        0.36,                 0,            0.5,        0.25,      0.045,      0.01},
 {200  ,  0.015 ,   25,         100,        0.38,                  0,            0.5 ,       0.25,      0.045,      0.01}
};
//adrc_position_x.beta_2:0.18->0.12
//adrc_position_y.beta_2:0.3->0.2

float Fhan_Data::Constrain_Float(float amt, float low, float high){
  return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}

/* 符号函数 */
int16_t Fhan_Data::Sign_ADRC(float Input)
{
    int16_t output=0;
    if(Input>1E-10) output=1;
    else if(Input<-1E-10) output=-1;
    else output=0;
    return output;
}

int16_t Fhan_Data::Fsg_ADRC(float x,float d)
{
  int16_t output=0;
  output=(Sign_ADRC(x+d)-Sign_ADRC(x-d))/2;
  return output;
}

void ADRC_Init(Fhan_Data *fhan_Input1,Fhan_Data *fhan_Input2,Fhan_Data *fhan_Input3)
{
	for(int j=0;j<10;j++)
	{
			*((float*)adrc_position_x+j)= ADRC_Unit[0][j];
			*((float*)adrc_position_y + j) = ADRC_Unit[1][j];
			*((float*)adrc_position_z + j) = ADRC_Unit[2][j];
      *((float*)adrc_velocity_x + j) = ADRC_Unit[3][j];
      *((float*)adrc_velocity_y + j) = ADRC_Unit[4][j];

	}

}

 

//ADRC最速跟踪微分器TD，改进的算法fhan
void Fhan_Data::Fhan_ADRC(float expect_ADRC)//安排ADRC过度过程
{
  float d=0,a0=0,y=0,a1=0,a2=0,a=0;
  float x1_delta=0;//ADRC状态跟踪误差项
  x1_delta=this->x1-expect_ADRC;//用x1-v(k)替代x1得到离散更新公式
  //this->h0=this->N0*this->h;//用h0替代h，解决最速跟踪微分器速度超调问题
  d=this->r*this->h0*this->h0;//d=rh^2;
  a0=this->h0*this->x2;//a0=h*x2
  y=x1_delta+a0;//y=x1+a0
  a1=sqrt(d*(d+8*abs(y)));//a1=sqrt(d*(d+8*ABS(y))])
  a2=a0+Sign_ADRC(y)*(a1-d)/2;//a2=a0+sign(y)*(a1-d)/2;
  a=(a0+y)*Fsg_ADRC(y,d)+a2*(1-Fsg_ADRC(y,d));
  this->fh=-this->r*(a/d)*Fsg_ADRC(a,d)
                  -this->r*Sign_ADRC(a)*(1-Fsg_ADRC(a,d));//得到最速微分加速度跟踪量
  this->x1+=this->h*this->x2;//跟新最速跟踪状态量x1
  this->x2+=this->h*this->fh;//跟新最速跟踪状态量微分x2
}


//原点附近有连线性段的连续幂次函数
float Fhan_Data::Fal_ADRC(float e,float alpha,float zeta)
{
int16_t s=0;
float fal_output=0;
s=(Sign_ADRC(e+zeta)-Sign_ADRC(e-zeta))/2;
fal_output=e*s/(powf(zeta,1-alpha))+powf(abs(e),alpha)*Sign_ADRC(e)*(1-s);
return fal_output;
}

 


/************扩张状态观测器********************/
//状态观测器参数beta01=1/h  beta02=1/(3*h^2)  beta03=2/(8^2*h^3) ...
void Fhan_Data::ESO_ADRC( )
{
  this->e=this->z1-this->y;//状态误差

  this->fe=Fal_ADRC(this->e,0.5,this->h);//非线性函数，提取跟踪状态与当前状态误差
  this->fe1=Fal_ADRC(this->e,0.25,this->h);

   /*************扩展状态量更新**********/
  this->z1+=this->h*(this->z2-this->beta_01*this->e);
  this->z2+=this->h*(this->z3-this->beta_02*this->e+this->b0*this->u);
  z2 = std_lib::constrain(z2, -80.f, 80.f);
  //ESO估计状态加速度信号，进行扰动补偿，传统MEMS陀螺仪漂移较大，估计会产生漂移
  z3 = std_lib::constrain(z3, -eso_max*b0, eso_max*b0);
}


/************非线性组合****************/
/*
void Nolinear_Conbination_ADRC(Fhan_Data *fhan_Input)
{
  float d=0,a0=0,y=0,a1=0,a2=0,a=0;
  float Sy=0,Sa=0;//ADRC状态跟踪误差项
  this->h1=this->N1*this->h;
  d=this->r*this->h1*this->h1;
  a0=this->h1*this->c*this->e2;
  y=this->e1+a0;
  a1=sqrt(d*(d+8*ABS(y)));
  a2=a0+Sign_ADRC(y)*(a1-d)/2;
  Sy=Fsg_ADRC(y,d);
  a=(a0+y-a2)*Sy+a2;
  Sa=Fsg_ADRC(a,d);
  this->u0=-this->r*((a/d)-Sign_ADRC(a))*Sa-this->r*Sign_ADRC(a);
  //a=(a0+y)*Fsg_ADRC(y,d)+a2*(1-Fsg_ADRC(y,d));
  //this->fh=-this->r*(a/d)*Fsg_ADRC(a,d)
  //                -this->r*Sign_ADRC(a)*(1-Fsg_ADRC(a,d));//得到最速微分加速度跟踪量
}
*/

/* 非线性组合 */
void Fhan_Data::Nolinear_Conbination_ADRC()          
{
   KpTerm = this->beta_1*Fal_ADRC(this->e1,this->alpha1,this->zeta);
   KdTerm = this->beta_2*Fal_ADRC(e2,this->alpha2,this->zeta);
	 KiTerm += Ki*e1;
	 KiTerm = Constrain_Float(this->KiTerm,-imax,imax);
   this->u0 = KpTerm + KdTerm +KiTerm;


  /**********�Ŷ�����*******/
  this->u = this->u0 - this->z3/this->b0-std_lib::constrain(k_angle*angle,-punish_max,punish_max);
  //����MEMS������Ư�ƱȽ����أ���beta_03ȡֵ�Ƚϴ�ʱ����ʱ��z3Ư�ƱȽϴ�Ŀǰ�������Ŷ�����������???
  this->u = Constrain_Float(this->u,-u_max,u_max);
}


void Fhan_Data::ADRC_Control(float expect_ADRC,float feedback,float _speed,float dt,float _angle)
{

  h = dt;
  h = std_lib::constrain(h, 0.015f,0.03f);
    /*自抗扰控制器第1步*/
      /*****
      安排过度过程，输入为期望给定，
      由TD跟踪微分器得到：
      过度期望信号x1，过度期望微分信号x2
      ******/
      Fhan_ADRC(expect_ADRC);
      
   /*自抗扰控制器第2步*/
    /************系统输出值为反馈量，状态反馈，ESO扩张状态观测器的输入*********/
      this->y=feedback;
    
      /*****
      扩张状态观测器，得到反馈信号的扩张状态：
      1、状态信号z1；
      2、状态速度信号z2；
      3、状态加速度信号z3。
      其中z1、z2用于作为状态反馈与TD微分跟踪器得到的x1,x2做差后，
      经过非线性函数映射，乘以beta系数后，
      组合得到未加入状态加速度估计扰动补偿的原始控制量u
      *********/
      ESO_ADRC();//低成本MEMS会产生漂移，扩展出来的z3此项会漂移，目前暂时未想到办法解决，未用到z3
      speed = _speed;
      if(speed == (float)2024)
      {
        speed = z2;
        x1 = Flow.TAR_ALT;
        z1 = Flow.ALT;
      }
   /*自抗扰控制器第3步*/

      /********状态误差反馈率***/
      this->e0 += this->e1*this->h;
      this->e1 = this->x1-this->y;
      this->e2 = this->x2-this->speed;
    
      angle = _angle;
    
       /********线性组合*******/
     /*
      this->u0=//this->beta_0*this->e0
                    +this->beta_1*this->e1
                    +this->beta_2*this->e2;
    */
      Nolinear_Conbination_ADRC();

}
void Fhan_Data::Set_Beta_3(float _beta1,float _beta2,float _beta3,float _esomax,float _umax, float _k_angle,float _punish_max)
{
	this->beta_01= _beta1;
  this->beta_02= _beta2;
  this->beta_03= _beta3;
  eso_max = _esomax;
  u_max = _umax;
  k_angle = _k_angle;
  punish_max = _punish_max;
}
void Fhan_Data::Reset()
{
    // 重置跟踪微分器状态
    this->x1 = 0; // 初始位置设为 0
    this->x2 = 0; // 初始速度设为 0

    // 重置扩张状态观测器状态
    this->z1 = 0; // 初始位置设为 0
    this->z2 = 0; // 初始速度设为 0
    this->z3 = 0; // 初始加速度设为 0

    // 重置误差项
    this->e0 = 0;
    this->e1 = 0;
    this->e2 = 0;

    // 重置积分项
    this->KiTerm = 0;

    // 重置控制输出
    this->u0 = 0;
    this->u = 0;
}
void Fhan_Data::Error_Cal(float Target,float Current)
{
	this->error=abs(Current-Target);
	//避免拨动摇杆造成误差不准确的影响
	if((rc_data.roll!=0)||(rc_data.pitch!=0)||(rc_data .throttle!=0)||(rc_data .yaw!=0))
	{
		RC_move_flag=true;
		Cal_time=v->protocolLayer->getDriver()->getTimeStamp();
	}
	else 
	{
		 RC_move_flag=false;
	}		
//		if(v->subscribe->getValue<Telemetry::TOPIC_STATUS_FLIGHT>()!=VehicleStatus::FlightStatus::IN_AIR)
//	{
//		RC_move_flag=true;             
//	}
	
	if(RC_move_flag)
	{this->dt=0;}
	else
	{
	this->dt=v->protocolLayer->getDriver()->getTimeStamp()-this->last_t;
	}
	
	this->total_e+=this->error*this->dt;
	this->last_t=v->protocolLayer->getDriver()->getTimeStamp();
}
