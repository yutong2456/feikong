#include "driver.h"
#include "UpperMonitor.h"
#include "ZPSOAlgorithm.h"
#include "adrc.h"
#include "aerial_iwdg.h"
#include "data_fusion.h"
#include "flash_test.h"
#include "global_variable.h"
#include "main.h"
#include "time.h"
#include "stm32f4xx_iwdg.h"
#include "VofaMonitor.h"
#include "comunication.h"
#include "SecondButterworthLPF.h"


static void Nvic_Init();
static void IWDG_Init();
float g_vx;
float g_vy;
uint16_t sysReset_cout;

// float debug_signal_vave_orign,f1,max1;
// float debug_signal_vave_noise,f2,max2;
// float debug_signal_vave;

// BSF_SecondOrder_Classdef  debug_bpf_20hz(13, 200, 0.2,1);  float result_debug_bpf_20hz;
// SecondOrderButterworthLPF debug_lpf_5hz(3, 200);  float result_debug_lpf_5hz;
// SecondOrderButterworthLPF debug_lpf_10hz(10, 200);float result_debug_lpf_10hz;
// SecondOrderButterworthLPF debug_lpf_15hz(15, 200);float result_debug_lpf_15hz;
// SecondOrderButterworthLPF debug_lpf_20hz(20, 200);float result_debug_lpf_20hz;
// SecondOrderButterworthLPF debug_lpf_25hz(25, 200);float result_debug_lpf_25hz;
// SecondOrderButterworthLPF debug_lpf_30hz(30, 200);float result_debug_lpf_30hz;


void Underlying_initialization() 
{
    Nvic_Init();
    Timer_Condfig();
    Led_Gpio_Config();
    //Buzzer_gpio_Config();
    Optical_Usart_Init();
    UsartConfig();
    
    pid_config();
    
    
    data_fusion_x.parameter_config(0, 1, 0.01, 50);
    data_fusion_y.parameter_config(0, 1, 0.01, 50);
    data_fusion_z.parameter_config(0, 1, 0.5, 0.5);

    adrc_position_x->Set_Beta_3(60.f, 1000.f, 800.f, 0, 10.f, 0.01, 0);
    adrc_position_y->Set_Beta_3(60.f, 1000.f, 8000.f, 0, 8.f, 0.02, 0);
    adrc_position_z->Set_Beta_3(30.f, 300.f, 1000.f, 0, 1, 0, 0);
    adrc_velocity_x->Set_Beta_3(60.f, 1000.f, 800.f, 0, 4.f, 0.01, 0);
    adrc_velocity_y->Set_Beta_3(60.f, 1000.f, 8000.f, 0, 4.f, 0.02, 0);

    // adrc_velocity_y->Ki = 0.0022;
    // adrc_velocity_y->Ki = 0.0028;
    adrc_velocity_y->Ki   = 0.002;
    adrc_velocity_y->imax = 1.5;

    // adrc_velocity_x->Ki = 0.00225;
    adrc_velocity_x->Ki   = 0.00235;
    adrc_velocity_x->imax = 1.5;
    #if USE_OPENLOG
    OpenLogInit();
    #endif
    VofaMonitorInit(); 
    //	IWDG_Init();

}

void Loop_Task(void)
{
    static uint64_t tick[8] = { 0 };
    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[0] >= 5) // 200HZ 控制指令频率需要高点，不然出现飞机迟钝现象
    {
        control_task();
        //IWDG_ReloadCounter();
        blink();
        tick[0] = v->protocolLayer->getDriver()->getTimeStamp();
    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[1] >= 10) // 100HZ计算，同时进行100HZ信息读取
    {
        calculate_position();
        tick[1] = v->protocolLayer->getDriver()->getTimeStamp();

    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[2] >= 20) // 50HZ信息读取
    {
        Sub_50HZ_Information_Task();

        tick[2] = v->protocolLayer->getDriver()->getTimeStamp();
    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[3] >= 250) // 4HZ模式查询，添加led/蜂鸣器用于判断是否进入了SDK模式
    {
        check_control_mode();
        
        //buzzer_task();
        tick[3] = v->protocolLayer->getDriver()->getTimeStamp();
    }
    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[4] >= 5) // 200HZ发送上位机
    {

    #if USE_OPENLOG
        oplog.record_format("running");
        oplog.Send();
    #elif USE_UPPERMONITOR
        Sent_Contorl(USART6);
    #elif USE_VOFAMONITOR  

   /*------------------------------------------PID_X----------------------------------------------------------------*/                                            
//     vofa.sendData<float>(
//         (float)Pid_position_x.Current,
//                 Pid_position_x.P_Term,
//                 //Pid_position_x.I_Term,
//                 (float)Pid_position_x.Out, 
//                 (float)Pid_speed_x.Current,
//                 Pid_speed_x.P_Term,
//                 Pid_speed_x.I_Term,
//                 (float)Flow.TAR_ANGLE_PITCH, //Flow.TAR_ANGLE_PITCH=Pid_speed_x.Out * xy_divisor，真正给到姿态环的输出
//    /*------------------------------------------PID_Y----------------------------------------------------------------*/  
//     // vofa.sendData(
//         (float)Pid_position_y.Current,
//         (float)Pid_position_y.Out, 
//         (float)Pid_speed_y.Current,
//         (float)Flow.TAR_ANGLE_ROLL ,//Flow.TAR_ANGLE_ROLL=Pid_speed_y.Out * xy_divisor，真正给到姿态环的输出,
//         adrc_position_z->z2,
//    /*------------------------------------------PID_Z----------------------------------------------------------------*/ 
//         Flow.ALT,
//         Flow.TAR_ALT


     vofa.sendData<float>(
        //  (float)Pid_position_z.Current,
        //  (float)Pid_position_z.Target,
        //  (float)Flow.TAR_SPEED_Z,   //Flow.TAR_SPEED_Z=Pid_speed_z.Out * z_divisor，真正给到姿态环的输出
        //  (float) rc_data.pitch,
        //  (float) rc_data.roll,
        //  (float) rc_data.throttle, 
        //Flow.Vz,
        // Pid_position_z.Target,
        // Flow.ALT,
        // Flow.TAR_SPEED_Z
        // velocity_ground.data.z //垂直速度，飞机反馈
        // battery_info.voltage ,   //电池电压
        // Flow.DX,
        // Flow.DY,
        // velocity_ground.data.x //地面速度，飞机反馈
        // velocity_ground.data.y//地面速度，飞机反馈
    
        Flow.DISTANCE_X,
        adrc_position_x->u,
        Flow.DX_FIX,
        adrc_velocity_x->KiTerm,
        adrc_velocity_x->u,
        Flow.DISTANCE_Y,
        adrc_position_y->u,
        Flow.DY_FIX,
        adrc_velocity_y->KiTerm,
        adrc_velocity_y->u,
        Flow.ALT,
        Flow.TAR_ALT,
        Flow.TAR_SPEED_Z
//        Flow.DX_2,
//        Flow.DY_2



        

//         v->protocolLayer->getDriver()->getTimeStamp()

   /*------------------------------------------光流----------------------------------------------------------------*/  
    //    vofa.sendData<float>(Flow.ALT,
    //            Flow.DX_2,
    //            Flow.DY_2,
    //            Flow.DX_FIX,
    //            Flow.DY_FIX,
    //            Flow.DX,  //二阶低通滤波之后的光流速度
    //            Flow.DY,
    //             (float) rc_data.pitch,
    //             (float) rc_data.roll,
    //             (float) rc_data.throttle

            //  float debug_t = v->protocolLayer->getDriver()->getTimeStamp();
            // //debug验证滤波器
            // debug_signal_vave_orign=max1*sinf(2*3.1415926*f1*(debug_t/1000.f));
            // debug_signal_vave_noise=max2*sinf(2*3.1415926*f2*(debug_t/1000.f));
            // debug_signal_vave=debug_signal_vave_orign+debug_signal_vave_noise;
            // result_debug_lpf_5hz=debug_lpf_5hz.f(debug_signal_vave);
            // result_debug_lpf_10hz=debug_lpf_10hz.f(debug_signal_vave);
            // result_debug_bpf_20hz=debug_bpf_20hz.f(debug_signal_vave);
            // result_debug_lpf_15hz=debug_lpf_15hz.f(debug_signal_vave);
            // result_debug_lpf_20hz=debug_lpf_20hz.f(debug_signal_vave);
            // result_debug_lpf_25hz=debug_lpf_25hz.f(debug_signal_vave);
            // result_debug_lpf_30hz=debug_lpf_30hz.f(debug_signal_vave);

    // vofa.sendData<float>(debug_signal_vave_orign,
    //                     debug_signal_vave_noise,
    //                     debug_signal_vave,
    //                     result_debug_lpf_5hz,
    //                     result_debug_lpf_10hz,
    //                     result_debug_lpf_15hz,
    //                     result_debug_lpf_20hz,
    //                     result_debug_lpf_25hz,
    //                     result_debug_lpf_30hz,
    //                     result_debug_bpf_20hz


        
    );


    #endif

        tick[4] = v->protocolLayer->getDriver()->getTimeStamp();
    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[5] >= 5) // 100HZ板间通信（发送A3陀螺仪给云台）
    {
        BoardCommu();
        tick[5] = v->protocolLayer->getDriver()->getTimeStamp();
    }
}

static void Nvic_Init()
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    //	  NVIC_InitTypeDef  NVIC_InitStructure_TIM3;
    //		NVIC_InitStructure_TIM3.NVIC_IRQChannel                     =
    //TIM3_IRQn; 		NVIC_InitStructure_TIM3.NVIC_IRQChannelCmd                  =
    //ENABLE; 		NVIC_InitStructure_TIM3.NVIC_IRQChannelPreemptionPriority   = 0X02;
    //		NVIC_InitStructure_TIM3.NVIC_IRQChannelSubPriority          =
    //0X00; 		NVIC_Init(&NVIC_InitStructure_TIM3);

    NVIC_InitTypeDef NVIC_InitStructure_USART1;
    NVIC_InitStructure_USART1.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure_USART1.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_InitStructure_USART1.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure_USART1.NVIC_IRQChannelSubPriority        = 0;
    NVIC_Init(&NVIC_InitStructure_USART1);

    NVIC_InitTypeDef NVIC_InitStructure_USART3;
    NVIC_InitStructure_USART3.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure_USART3.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure_USART3.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure_USART3.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure_USART3);

    NVIC_InitTypeDef NVIC_InitStructure_UART4;
    NVIC_InitStructure_UART4.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure_UART4.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure_UART4.NVIC_IRQChannel                   = UART4_IRQn;
    NVIC_InitStructure_UART4.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure_UART4);

    NVIC_InitTypeDef NVIC_InitStructure_USART6;
    NVIC_InitStructure_USART6.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure_USART6.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure_USART6.NVIC_IRQChannel                   = USART6_IRQn;
    NVIC_InitStructure_USART6.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure_USART6);
}
static void IWDG_Init() // 640ms
{
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable); // 使能写入PR和RLR
    IWDG_SetPrescaler(IWDG_Prescaler_128);        // 写入PR预分频值
    IWDG_SetReload(200);                          // 写入RLR
    IWDG_Enable();                                // KR写入0xCCCC
}


//如果进入硬件错误中断的处理方式:
// __attribute__((naked)) void HardFault_Handler(void)
// {
//     __attribute__((naked)) void HardFault_Handler(void)
//     {
//         __asm volatile(
//             "tst lr, #4\t\n"   // 检查EXC_RETURN的位2
//             "ite eq\t\n"        // 如果为0（使用MSP）
//             "mrseq r0, msp\t\n" // 主堆栈指针
//             "mrsne r0, psp\t\n" // 进程堆栈指针
//             "b HardFault_Handler_C\t\n" // 跳转到C处理函数
//         );
//     }
// }

// extern "C" void HardFault_Handler_C(uint32_t* stack_frame)
// {
//     // 1. 立即关闭所有中断
//     __disable_irq();
//     sysReset_cout++;
//     NVIC_SystemReset();
   
// }
uint64_t hardfault_timeStamp=0;
void HardFault_Handler(void)
{   
    hardfault_timeStamp=tick;
    while(1){};
}

