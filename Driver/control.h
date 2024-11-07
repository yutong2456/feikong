#ifndef __CONTROL_H
#define __CONTROL_H
#include "stm32f4xx.h"
#include "PID.h"

extern int8_t control_flag;

extern void control_task(void);
extern void calculate_position(void);
extern void control_mode(void);
extern void blink(void);
extern void autoflight(void);
extern uint64_t pid_gettick();
void pid_config();
extern  uint8_t tik;
extern  myPID  Pid_position_x;//= {  1.0   , 0 , 0    , 0  , 45.0       };p i d lm error om
extern  myPID  Pid_position_y;// = {  1.0   , 0 , 0    , 0  , 45.0       };
extern  myPID  Pid_position_z ;//= {  0.020 , 0 , 0    , 0  , 10.0       };
extern  myPID  Pid_speed_x ;//   = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};
extern  myPID  Pid_speed_y  ;//  = {  0.12  , 0 , 0.05 , 0  , 60.0 , 15.0};
#endif