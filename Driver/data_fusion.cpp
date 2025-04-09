/**
  ******************************************************************************
  * Copyright (c) 2019 - ~, SCUT-RobotLab Development Team
  * @file    data_fusion.cpp
  * @author  cyj 
  * @brief   
  * @date    2024/02/19 20:40:48
  * @version 1.0
  * @par Change Log:
  * <table>
  * <tr><th>Date <th>Version <th>Author <th>Description
  * <tr><td>2024-02-19 <td> 1.0 <td>S.B. <td>Creator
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
#include "data_fusion.h"

/* Private define ------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private type --------------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/


Data_Fusion_Class data_fusion_x;
Data_Fusion_Class data_fusion_y;

Data_Fusion_Class data_fusion_z;

vz_KalmanFilter vz_kalman_filter(10, 0.1); // 过程噪声q=0.01, 测量噪声r=0.5
// xy_KalmanFilter x_kalman_filter(10, 0.1); // 过程噪声q=0.01, 测量噪声r=0.5
// xy_KalmanFilter y_kalman_filter(10, 0.1); // 过程噪声q=0.01, 测量噪声r=0.5

float Data_Fusion_Class::update_velocity(float _Z,float _accel,float _dt)
{

    Z=_Z;

    dt=_dt;

    /* 状态预测 */
    X_prior=X_posterior+dt*(U+_accel)/2;
    /* 协方差矩阵预测 */
    P_prior=P_posterior+Q;
    /* 计算增益K */
    K=P_prior/(P_prior+R);
    /* 校正状态 */
    X_posterior=X_prior+K*(Z-X_prior);
    /* 校正协方差矩阵 */
    P_posterior=(1-K)*P_prior;
    
    U=_accel;
    return X_posterior;
}

void Data_Fusion_Class::parameter_config(const float & X_0, const float & P_0,const float & _Q,const float & _R)
    {
        X_posterior = X_0;
        P_posterior = P_0;
        Q=_Q;        
        R=_R;
    }

float Data_Fusion_Class::get_posterior()
{
  return X_posterior;
}

void Data_Fusion_Class::chagne_R(float _R)
{
  R = _R;
}



/* function prototypes -------------------------------------------------------*/



/************************ COPYRIGHT(C) SCUT-ROBOTLAB **************************/

