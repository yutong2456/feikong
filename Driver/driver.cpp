#include "driver.h"
#include "UpperMonitor.h"
#include "ZPSOAlgorithm.h"
#include "adrc.h"
#include "aerial_iwdg.h"
#include "data_fusion.h"
#include "flash_test.h"
#include "global_variable.h"
#include "main.h"
#include "stm32f4xx_iwdg.h"
#include "VofaMonitor.h"
#include "comunication.h"

static void Nvic_Init();
static void IWDG_Init();
float g_vx;
float g_vy;


void Underlying_initialization()
{
    Nvic_Init();
    Timer_Condfig();
    Led_Gpio_Config();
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
    adrc_velocity_y->Ki   = 0.0027;
    adrc_velocity_y->imax = 2;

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
        tick[0] = v->protocolLayer->getDriver()->getTimeStamp();
    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[1] >= 10) // 100HZ数据处理，同时进行100HZ信息读取
    {
        //Sub_100HZ_/tion_Task();
        calculate_position();
        tick[1] = v->protocolLayer->getDriver()->getTimeStamp();
    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[2] >= 20) // 50HZ信息读取
    {
        Sub_50HZ_Information_Task();

        tick[2] = v->protocolLayer->getDriver()->getTimeStamp();
    }

    if (v->protocolLayer->getDriver()->getTimeStamp() - tick[3] >= 250) // 4HZ模式查询，添加led用于判断是否进入了SDK模式
    {
        control_mode();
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
    vofa.sendData<float>((float)Pid_position_x.Current,
                (float)Pid_position_x.Out, 
                (float)Pid_speed_x.Current,
                (float)Flow.TAR_ANGLE_PITCH, //Flow.TAR_ANGLE_PITCH=Pid_speed_x.Out * xy_divisor，真正给到姿态环的输出
   /*------------------------------------------PID_Y----------------------------------------------------------------*/  
    // vofa.sendData(
        (float)Pid_position_y.Current,
        (float)Pid_position_y.Out, 
        (float)Pid_speed_y.Current,
        (float)Flow.TAR_ANGLE_ROLL, //Flow.TAR_ANGLE_ROLL=Pid_speed_y.Out * xy_divisor，真正给到姿态环的输出
   /*------------------------------------------PID_Z----------------------------------------------------------------*/  
    // vofa.sendData<float>(
         (float)Pid_position_z.Current,
         (float)Pid_position_z.Target,
         (float)Flow.TAR_SPEED_Z   //Flow.TAR_SPEED_Z=Pid_speed_z.Out * z_divisor，真正给到姿态环的输出      
   /*------------------------------------------光流----------------------------------------------------------------*/  
//        vofa.sendData<float>((float)Flow.ALT,
//                (float)Flow.DX_2,
//                (float)Flow.DY_2,
//                (float)Flow.DIS_X,
//                (float)Flow.DIS_Y

        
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
    NVIC_InitStructure_USART1.NVIC_IRQChannelPreemptionPriority = 0X00;
    NVIC_InitStructure_USART1.NVIC_IRQChannelSubPriority        = 0X00;
    NVIC_Init(&NVIC_InitStructure_USART1);

    NVIC_InitTypeDef NVIC_InitStructure_USART3;
    NVIC_InitStructure_USART3.NVIC_IRQChannelPreemptionPriority = 0X03;
    NVIC_InitStructure_USART3.NVIC_IRQChannelSubPriority        = 0X00;
    NVIC_InitStructure_USART3.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure_USART3.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure_USART3);

    NVIC_InitTypeDef NVIC_InitStructure_UART4;
    NVIC_InitStructure_UART4.NVIC_IRQChannelPreemptionPriority = 0X02;
    NVIC_InitStructure_UART4.NVIC_IRQChannelSubPriority        = 0X00;
    NVIC_InitStructure_UART4.NVIC_IRQChannel                   = UART4_IRQn;
    NVIC_InitStructure_UART4.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure_UART4);

    NVIC_InitTypeDef NVIC_InitStructure_USART6;
    NVIC_InitStructure_USART6.NVIC_IRQChannelPreemptionPriority = 0X01;
    NVIC_InitStructure_USART6.NVIC_IRQChannelSubPriority        = 0X00;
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
