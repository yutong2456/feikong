/*! @file main.cpp
*  @version 3.1.8
 *  @date Aug 05 2016
 *
 *  @brief
 *  An exmaple program of DJI-onboard-SDK portable for stm32
 *
 *  @Copyright (c) 2016-2017 DJI
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 */

#ifndef MAIN_H
#define MAIN_H

//#define PID_pid
#define ADRC_adrc

#include "Activate.h"
#include "BspUsart.h"
#include "CameraGimbalSample.h"
#include "FlightControlSample.h"
#include "MissionSample.h"
#include "MobileSample.h"
#include "PayloadSample.h"
#include "Receive.h"
#include "TelemetrySample.h"
#include "TimeSyncSample.h"
#include "bsp.h"
#include "cppforstm32.h"
#include "dji_vehicle.hpp"
#include "stm32f4xx_conf.h"
#include "timer.h"
#include "stm32f4xx.h"
#include "misc.h"
#include "dji_vehicle.hpp"
#include "string.h"



#include "led.h"
#include "driver.h"
#include "buzzer.h"
#include "sub_information.h"
#include "global_variable.h"
#include "math.h"
#include "time.h"
#include "control.h"
#include "optical_flow.h"
#include "pid.h"
#include "comunication.h"
#include "openlog.h"
#include "srml_std_lib.h"
//#define LogMode 1;//openlog or uppermonitor

extern Vehicle* v;
extern float flow_time;
extern uint32_t tick; // tick is the time stamp,which record how many ms since u
                      // initialize the system.
// warnning: after 49 days of non-reset running, tick will RESET to ZERO.
extern fp32 pitch , roll, yaw;
extern Vehicle  vehicle;
extern Control  control;
extern RecvContainer  receivedFramie;
extern RecvContainer* rFrame;
extern uint8_t come_data;
extern uint8_t Rx_length;
extern int32_t Rx_adr;
extern int32_t Rx_Handle_Flag;
extern uint8_t Rx_buff[];
extern int32_t Rx_Handle_Flag;
//extern TerminalCommand myTerminal;
extern bool    isFrame;
extern DJI::OSDK::ACK::ErrorCode waitForACK();
extern Telemetry::TypeMap<Telemetry::TOPIC_RC>::type rc_data;
extern Telemetry::TypeMap<Telemetry::TOPIC_STATUS_FLIGHT>::type      status_flight;
extern Telemetry::TypeMap<Telemetry::TOPIC_ACCELERATION_BODY>::type accel_body;
extern Telemetry::TypeMap<Telemetry::TOPIC_QUATERNION>::type quat;
extern Telemetry::TypeMap<Telemetry::TOPIC_HEIGHT_FUSION>::type height_fusion;
extern Telemetry::TypeMap<Telemetry::TOPIC_ALTITUDE_FUSIONED>::type altitude_fusioned;
extern Telemetry::TypeMap<Telemetry::TOPIC_ALTITUDE_BAROMETER>::type altitude_barometer;
extern Telemetry::TypeMap<Telemetry::TOPIC_CONTROL_DEVICE>::type control_device; 
extern Telemetry::TypeMap<Telemetry::TOPIC_BATTERY_INFO>::type       	battery_info;
extern Telemetry::TypeMap<Telemetry::TOPIC_RC_WITH_FLAG_DATA>::type    rc_connect_state;  //遥控归一化通道数据和连接状态

extern float a3height;

extern float last_current_x[50];
extern float last_current_y[50];
extern bool auto_success_flag;
extern bool RC_move_flag;
extern bool Time_flag;
extern bool Fixed_point_flag;
extern uint8_t ready_flag;        //通过云台图传发送到云台手，飞机是否就绪
extern uint8_t remind_bullet_flag;  //通过云台图传发送给云台手，是否需要补弹提示

/* 配置一些可选操作 */
#define USE_UPPERMONITOR   0
#define USE_OPENLOG         0
#define USE_VOFAMONITOR    1



#endif // MAIN_H
