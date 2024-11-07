/**
  ******************************************************************************
  * Copyright (c) 2019 - ~, SCUT-RobotLab Development Team
  * @file    data_fusion.h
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
#ifndef _DATA_FUSION_H_
#define _DATA_FUSION_H_


/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "sub_information.h"


/* Private macros ------------------------------------------------------------*/

/* Private type --------------------------------------------------------------*/










class Data_Fusion_Class
{
private:


    fp32 dt;                // 离散时间间隔

    float X_prior;          // 先验卡尔曼状态量
    float X_posterior;      // 后验卡尔曼状态量

    float Z;                // 观测向量
    float U;                // 输入向量,上一次的值


    float K;                // 卡尔曼增益

    float P_prior;          // 先验估计协方差矩阵
    float P_posterior;      // 后验估计协方差矩阵
    float Q;                // 过程噪声协方差矩阵   
    float R;                // 观测噪声协方差矩阵



public:

    float update_velocity(float _Z,float _accel,float time_stamp);

    //赋初值和噪声
    void parameter_config(const float & X_0, const float & P_0,const float & _Q,const float & _R);

    float get_posterior();

    void chagne_R(float _R);

    float get_R()
    {
      return R;
    }
    
 

};

extern Data_Fusion_Class data_fusion_x;
extern Data_Fusion_Class data_fusion_y;
extern Data_Fusion_Class data_fusion_z;
/* Exported macros -----------------------------------------------------------*/




/* Exported types ------------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/





#endif

/************************ COPYRIGHT(C) SCUT-ROBOTLAB **************************/
