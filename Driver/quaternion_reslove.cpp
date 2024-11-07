/**
  ******************************************************************************
  * Copyright (c) 2019 - ~, SCUT-RobotLab Development Team
  * @file    quaternion_reslove.cpp
  * @author  cyj 
  * @brief   
  * @date    2024/01/13 22:07:34
  * @version 1.0
  * @par Change Log:
  * <table>
  * <tr><th>Date <th>Version <th>Author <th>Description
  * <tr><td>2024-01-13 <td> 1.0 <td>S.B. <td>Creator
  * </table>
  *
  ==============================================================================
                               How to use this Lib  
  ==============================================================================
    @note
      -# 
      -# 
    @warning
      -# 
      -# 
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


/* Includes ------------------------------------------------------------------*/
#include "quaternion_reslove.h"
#include "math.h"

/* Private define ------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
Quaternion_Reslove_Classdef Accel_Quaternion_Reslove;

/* Private type --------------------------------------------------------------*/



/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/
QuaternionStructdef Quaternion_Reslove_Classdef::axisangle2quaternion(const float& _yaw, const float& _pitch, const float& _roll)
{
  float sa = sinf(_yaw * 0.5f * Deg2Rad);
  float ca = cosf(_yaw * 0.5f * Deg2Rad);
  float sb = sinf(_pitch * 0.5f * Deg2Rad);
  float cb = cosf(_pitch * 0.5f * Deg2Rad);
  float sy = sinf(_roll * 0.5f * Deg2Rad);
  float cy = cosf(_roll * 0.5f * Deg2Rad);

  QuaternionStructdef pOutPutQuaternions;
  /* 欧拉角转为四元数 */
  pOutPutQuaternions.w = ca * cb * cy + sa * sb * sy;
  pOutPutQuaternions.x = ca * cb * sy - sa * sb * cy;
  pOutPutQuaternions.y = ca * sb * cy + sa * cb * sy;
  pOutPutQuaternions.z = sa * cb * cy - ca * sb * sy;
  return pOutPutQuaternions;
}

ThreeAxisStructdef Quaternion_Reslove_Classdef::quaternion2axisangle(QuaternionStructdef _quaternion)
{
  float q0 = _quaternion.w;
  float q1 = _quaternion.x;
  float q2 = _quaternion.y;
  float q3 = _quaternion.z;

  ThreeAxisStructdef pOutPutaxisangle;

  /* 解算出欧拉角 */
  pOutPutaxisangle.yaw = atan2f(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)) * Rad2Deg;
  pOutPutaxisangle.pitch = asinf(2 * (q0 * q2 - q1 * q3)) * Rad2Deg;
  return pOutPutaxisangle;
}

QuaternionStructdef Quaternion_Reslove_Classdef::quaternion_conjugate(const QuaternionStructdef& pInputQuaternions)
{
  /* 求共轭四元数 */
  QuaternionStructdef pConjugateQuaternions;
  pConjugateQuaternions.w = pInputQuaternions.w;
  pConjugateQuaternions.x = -pInputQuaternions.x;
  pConjugateQuaternions.y = -pInputQuaternions.y;
  pConjugateQuaternions.z = -pInputQuaternions.z;
  return pConjugateQuaternions;
}

QuaternionStructdef Quaternion_Reslove_Classdef::quaternion_inverse(const QuaternionStructdef& pInputQuaternions)
{
  float mod;  //计算模长
  mod = sqrtf(powf(pInputQuaternions.w,2)+powf(pInputQuaternions.x,2)+powf(pInputQuaternions.y,2)+powf(pInputQuaternions.z,2));
  QuaternionStructdef qr;
  qr = quaternion_conjugate(pInputQuaternions);
  qr.w /= mod;
  qr.x /= mod;
  qr.y /= mod;
  qr.z /= mod;
  return qr;

  
}


QuaternionStructdef Quaternion_Reslove_Classdef::quaternion_mult(const QuaternionStructdef& qa, const QuaternionStructdef& qb)
{
  /* 四元数相乘 */
  QuaternionStructdef qr;
  qr.w = qa.w * qb.w - qa.x * qb.x - qa.y * qb.y - qa.z * qb.z;
  qr.x = qa.w * qb.x + qa.x * qb.w + qa.y * qb.z - qa.z * qb.y;
  qr.y = qa.w * qb.y + qa.y * qb.w + qa.z * qb.x - qa.x * qb.z;
  qr.z = qa.w * qb.z + qa.z * qb.w + qa.x * qb.y - qa.y * qb.x;
  return qr;
}

QuaternionStructdef Quaternion_Reslove_Classdef::vector2quaternion(Vector3f _vector)
{
  QuaternionStructdef qr;
  qr.w=0;
  qr.x=_vector.x;
  qr.y=_vector.y;
  qr.z=_vector.z;
  return qr;
}

Vector3f Quaternion_Reslove_Classdef::quaternion2vector (QuaternionStructdef _quaternion)
{
  Vector3f vr;
  vr.x=_quaternion.x;
  vr.y=_quaternion.y;
  vr.z=_quaternion.z;
  return vr;
}




bool Quaternion_Reslove_Classdef::reslove( Vector3f _accel_body,float _yaw,float _pitch,float _roll)
{

  /* 基座对地姿态转换为四元数 */
  RotationQuaternion = axisangle2quaternion(_yaw, _pitch, _roll);
	/* 地对基座，从基座到地的四元数 */
  RotationQuaternion = quaternion_conjugate(RotationQuaternion);

  /* 判断四元数是否全为零 */
  if (RotationQuaternion.w == 0 && RotationQuaternion.x == 0 && RotationQuaternion.y == 0 && RotationQuaternion.z == 0)
  {
    return false;
  }

  /* 相对于基座的加速度向量转换为四元数 */
  AccelToBaseQuaternion = vector2quaternion(_accel_body);

  /* 四元数乘向量获得相对于地的加速度向量四元数 */
//  QuaternionStructdef temp = quaternion_mult(BaseToGroundQuaternion,AccelToBaseQuaternion);
//  QuaternionStructdef AccelToBaseQuaternion_Inverse = quaternion_conjugate(AccelToBaseQuaternion);
//  AccelToGroundQuaternion = quaternion_mult(temp,AccelToBaseQuaternion_Inverse);

	AccelToGroundQuaternion = quaternion_mult(RotationQuaternion,AccelToBaseQuaternion);
	RotationQuaternion = quaternion_conjugate(RotationQuaternion);

	AccelToGroundQuaternion = quaternion_mult(AccelToGroundQuaternion,RotationQuaternion);  
	
	/* 获得对地加速度 */
	
	
	AccelToGroundAxisAngle = quaternion2vector(AccelToGroundQuaternion);


  return true;
}




/************************ COPYRIGHT(C) SCUT-ROBOTLAB **************************/
