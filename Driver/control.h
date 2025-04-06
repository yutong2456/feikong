#ifndef __CONTROL_H
#define __CONTROL_H
#include "stm32f4xx.h"
#include "PID.h"

extern int8_t control_flag;

//控制任务，包含整个控制流程
extern void control_task(void);           
extern void calculate_position(void);   

//控制模式判断，通过灯是否闪烁判断此时飞控处于onboard sdk模式还是遥控模式
void buzzer_task();
extern void check_control_mode(void);           
//指示灯闪烁任务
extern void blink(void);                  
//自动飞行任务
extern void autoflight(void);
//获取时间戳             
extern uint64_t pid_gettick();            
//PID参数配置
void pid_config();                        

extern  uint8_t tik;
extern  myPID  Pid_position_x;//= {  1.0   , 0 , 0    , 0  , 45.0       };p i d lm error om
extern  myPID  Pid_position_y;// = {  1.0   , 0 , 0    , 0  , 45.0       };
extern  myPID  Pid_position_z ;//= {  0.020 , 0 , 0    , 0  , 10.0       };

extern  myPID  Pid_speed_x ;//   = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};
extern  myPID  Pid_speed_y  ;//  = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};



#endif