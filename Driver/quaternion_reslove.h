/**
  ******************************************************************************
  * Copyright (c) 2019 - ~, SCUT-RobotLab Development Team
  * @file    quaternion_reslove.h
  * @author  cyj
  * @brief   Header file 
  ******************************************************************************
  * @attention
  * 
  * if you had modified this file, please make sure your code does not have many
  * bugs, update the version Number, write dowm your name and the date, the most
  * important is make sure the users will have clear and definite understanding 
  * through your new brief.
  *
  * <h2><center>&copy; Copyright (c) 2019 - ~, SCUT-RobotLab Development Team.
  * All rights reserved.</center></h2>
  ******************************************************************************
  */
#ifndef _QUATERNION_RESLOVE_H
#define _QUATERNION_RESLOVE_H


/* Includes ------------------------------------------------------------------*/
#include "arm_math.h" 
#include "dji_telemetry.hpp"
using namespace DJI::OSDK::Telemetry;
#ifdef __cplusplus
/* Private macros ------------------------------------------------------------*/

/* Private type --------------------------------------------------------------*/

#define Deg2Rad (PI / 180.f) // 角度转弧度
#define Rad2Deg (180.f / PI) // 弧度转角度



/**
 * @brief ZYX欧拉角结构体
 */
typedef struct __ThreeAxisStructdef
{
  float yaw ;
  float pitch;
  float roll ;
} ThreeAxisStructdef;

//定义四元数结构体
struct QuaternionStructdef
{
  /* 初始化参数表示无旋转 */
  float w ;
  float x ;
  float y ;
  float z ;
};
     

class Quaternion_Reslove_Classdef
{
private:
  QuaternionStructdef RotationQuaternion;        //基座相对于地面四元数（x轴与飞机正方向绑定）
  QuaternionStructdef AccelToGroundQuaternion;   //加速度相对于地面的姿态四元数
  QuaternionStructdef AccelToBaseQuaternion;     //加速度相对于基座的姿态四元数

  /* 欧拉角转四元数 */
  QuaternionStructdef axisangle2quaternion(const float& _yaw, const float& _pitch, const float& _roll);
  /* 四元数转欧拉角 */
  ThreeAxisStructdef quaternion2axisangle(QuaternionStructdef _quaternion);
  /* 四元数求共轭 */
  QuaternionStructdef quaternion_conjugate(const QuaternionStructdef& pInputQuaternions);
  /* 四元数求逆 */
  QuaternionStructdef quaternion_inverse(const QuaternionStructdef& pInputQuaternions);
  /* 四元数相乘 */
  QuaternionStructdef quaternion_mult(const QuaternionStructdef& qa, const QuaternionStructdef& qb);
  /* 向量转四元数 */
  QuaternionStructdef vector2quaternion(Vector3f _vector);
  /* 四元数转向量 */
  Vector3f quaternion2vector (QuaternionStructdef _quaternion);



public:
  Vector3f AccelToGroundAxisAngle;  //加速度相对于地面的向量
  bool reslove(Vector3f _accel_body,float _yaw,float _pitch,float _roll);

};



/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
extern Quaternion_Reslove_Classdef Accel_Quaternion_Reslove;

/* Exported function declarations --------------------------------------------*/





#endif
#endif

/************************ COPYRIGHT(C) SCUT-ROBOTLAB **************************/
