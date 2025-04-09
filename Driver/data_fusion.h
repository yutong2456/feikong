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


    float dt;                // 离散时间间隔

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

//求垂直速度的卡尔曼滤波
class vz_KalmanFilter 
{
public:
    // 初始化滤波器 (q: 过程噪声, r: 测量噪声)
    vz_KalmanFilter(float q, float r) : q_(q), r_(r), is_initialized_(false) {}

    // 处理新数据 (z_measure: 高度测量值, dt: 时间间隔秒)
    void process(float z_measure, float dt) 
    {
        if (!is_initialized_) 
        {
            Initialize(z_measure);
            return;
        }
        Predict(dt);
        Update(z_measure);
    }

    // 获取垂直速度 (cm/s)
    float GetVelocity() const { return velocity_; }

private:
    void Initialize(float z_measure) 
    {
        height_ = z_measure;
        velocity_ = 0.0f;
        p11_ = 1000.0f;   // 高度方差初始值
        p12_ = 0.0f;
        p22_ = 1000.0f;   // 速度方差初始值
        is_initialized_ = true;
    }

    void Predict(float dt) 
    {
        // 1. 预测状态
        height_ += velocity_ * dt;
        
        // 2. 预测协方差 (简化Q, 仅保留dt^2项)
        float dt2 = dt * dt;
        p11_ = p11_ + 2*dt*p12_ + dt2*p22_ + 0;       // Q11=0
        p12_ = p12_ + dt*p22_;
        p22_ = p22_ + q_ * dt2;                       // Q22=q*dt^2
    }

    void Update(float z_measure) 
    {
        // 3. 计算卡尔曼增益
        float s = p11_ + r_;
        float k1 = p11_ / s;
        float k2 = p12_ / s;

        // 4. 更新状态
        float y = z_measure - height_;
        height_ += k1 * y;
        velocity_ += k2 * y;

        // 5. 更新协方差
        float p11_new = (1 - k1) * p11_;
        float p12_new = (1 - k1) * p12_;
        p22_ = p22_ - k2 * p12_; 

        p11_ = p11_new;
        p12_ = p12_new;
    }

    bool is_initialized_;
    float q_, r_;       // 过程噪声q, 测量噪声r
    float height_;      // 估计高度 (cm)
    float velocity_;    // 估计速度 (cm/s)
    float p11_, p12_, p22_; // 协方差矩阵P
};

// class xy_KalmanFilter
// { 
//   public:
//       // 初始化滤波器 (q: 过程噪声, r: 测量噪声)
//       xy_KalmanFilter(float q, float r) : q_(q), r_(r), is_initialized_(false) {}
  
//       // 处理新速度数据 (velocity_measure: 速度测量值, dt: 时间间隔秒)
//       void ProcessMeasurement(float velocity_measure, float dt) 
//       {
//           if (!is_initialized_)
//           {
//               Initialize(velocity_measure);
//               return;
//           }
//           Predict(dt);
//           Update(velocity_measure);
//       }
  
//       // 获取水平位移 (cm)
//       float GetDisplacement() const { return displacement_; }
  
//   private:
//       void Initialize(float velocity_measure) 
//       {
//           displacement_ = 0.0f;    // 初始位移假设为0
//           velocity_ = velocity_measure;
//           p11_ = 1000.0f;          // 位移方差初始值
//           p12_ = 0.0f;
//           p22_ = 1000.0f;          // 速度方差初始值
//           is_initialized_ = true;
//       }
  
//       void Predict(float dt) 
//       {
//           // 1. 预测状态
//           displacement_ += velocity_ * dt;
          
//           // 2. 预测协方差 (简化Q)
//           float dt2 = dt * dt;
//           p11_ += 2 * dt * p12_ + dt2 * p22_ + q_ * dt2 * dt2;  // Q11 = q*dt^4
//           p12_ += dt * p22_ + q_ * dt * dt2;                    // Q12 = q*dt^3
//           p22_ += q_ * dt2;                                     // Q22 = q*dt^2
//       }
  
//       void Update(float velocity_measure) 
//       {
//           // 3. 计算卡尔曼增益
//           float s = p22_ + r_;
//           float k1 = p12_ / s;
//           float k2 = p22_ / s;
  
//           // 4. 更新状态
//           float y = velocity_measure - velocity_;
//           displacement_ += k1 * y;
//           velocity_ += k2 * y;
  
//           // 5. 更新协方差
//           float p11_new = p11_ - k1 * p12_;
//           float p12_new = p12_ - k1 * p22_;
//           p22_ = p22_ - k2 * p22_;
  
//           p11_ = p11_new;
//           p12_ = p12_new;
//       }
  
//       bool is_initialized_;
//       float q_, r_;           // 过程噪声q, 测量噪声r
//       float displacement_;     // 估计位移 (cm)
//       float velocity_;         // 估计速度 (cm/s)
//       float p11_, p12_, p22_;  // 协方差矩阵P
//   };

extern Data_Fusion_Class data_fusion_x;
extern Data_Fusion_Class data_fusion_y;
extern Data_Fusion_Class data_fusion_z;

extern vz_KalmanFilter vz_kalman_filter;
// extern xy_KalmanFilter x_kalman_filter; // 过程噪声q=0.01, 测量噪声r=0.5
// extern xy_KalmanFilter y_kalman_filter; // 过程噪声q=0.01, 测量噪声r=0.5

/* Exported macros -----------------------------------------------------------*/




/* Exported types ------------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/





#endif

/************************ COPYRIGHT(C) SCUT-ROBOTLAB **************************/
