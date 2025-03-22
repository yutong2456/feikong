#include "time.h"
#include "main.h"
#include "ZPSOAlgorithm.h"
#include "adrc.h"
#include "stdint.h"


int8_t cnt=0;
uint32_t tick = 0;         //1tick=1ms
uint32_t cnt_timer2IT = 0; //定时器四中断计数,每1us计数值加1，每65535次计数进一次中断

bool Time_flag=false;      //定时器4隔一段时间置真进入适应度计算
extern TerminalCommand myTerminal;

static void Timer_Init(unsigned int Handler_Frequency)
{

	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);
	
	TIM_DeInit(TIM3);
	
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 1000*1000/Handler_Frequency;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 84-1;
	TIM_TimeBaseInit(TIM3,&TIM_TimeBaseInitStructure);
	
	TIM_ClearFlag(TIM3,TIM_FLAG_Update);
	
	TIM_ITConfig(TIM3,TIM_IT_Update,ENABLE);
	
	TIM_Cmd(TIM3,ENABLE);

}

static void Timer1Config()
{
		TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
		NVIC_InitTypeDef NVIC_InitStructure;

		RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
		TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
		TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
		TIM_TimeBaseInitStructure.TIM_Period =
			(200 - 1); // t is the time between each Timer irq.
		TIM_TimeBaseInitStructure.TIM_Prescaler =
			(8400 - 1); // t = (1+TIM_Prescaler/SystemCoreClock)*(1+TIM_Period)
		TIM_TimeBaseInitStructure.TIM_RepetitionCounter =
			0x00; // here configure TIM1 in 50Hz
		TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

		NVIC_InitStructure.NVIC_IRQChannel                   = TIM1_UP_TIM10_IRQn;
		NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
		NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 3;
		NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
		NVIC_Init(&NVIC_InitStructure);

		TIM_ClearFlag(TIM1, TIM_FLAG_Update);
		TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
		TIM_Cmd(TIM1, DISABLE);
}

//1us计时器
static void Timer2Config()
{
		TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
		RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
		NVIC_InitTypeDef NVIC_InitStructure;

		RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
		TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
		TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
		TIM_TimeBaseInitStructure.TIM_Period = 65535;     
		TIM_TimeBaseInitStructure.TIM_Prescaler = 84 - 1; //预分频器，84MHz / 84 = 1MHz (1us)
		TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

		NVIC_InitStructure.NVIC_IRQChannel                   = TIM2_IRQn;
		NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
		NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 3;
		NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
		NVIC_Init(&NVIC_InitStructure);

		TIM_ClearFlag(TIM2, TIM_FLAG_Update);
		TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
		TIM_Cmd(TIM2, ENABLE);
}

//1s
static void Timer4Config()
{
	
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	//1.ʹ�ܶ�ʱ��ʱ�� TIM4
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4,ENABLE);   //ʹ��
	
	//2.��ʼ����ʱ�������������Զ���װ�ء���Ƶϵ����������ʽ��
	TIM_TimeBaseInitStructure.TIM_Period=42000;    //�Զ�װ��ֵ
	TIM_TimeBaseInitStructure.TIM_Prescaler=2000; //��Ƶϵ��
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1;  //ʱ�ӷ�Ƶ����
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up; //�������ϼ���ģʽ
	TIM_TimeBaseInit(TIM4,&TIM_TimeBaseInitStructure);
	
	//3.���ö�ʱ���ж�����
	TIM_ITConfig(TIM4,TIM_IT_Update,ENABLE);  //������ʱ���ж�
	TIM_ClearITPendingBit(TIM4,TIM_IT_Update);
	
	//4.���ö�ʱ���ж����ȼ�
	NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;//��ʱ���ж�ͨ��
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2;//��ռ���ȼ�
	NVIC_InitStructure.NVIC_IRQChannelSubPriority =3;		//�����ȼ�
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQͨ��ʹ��
	NVIC_Init(&NVIC_InitStructure);	
	
	//5.������ʱ��
	TIM_Cmd(TIM4,ENABLE); //ʹ�ܶ�ʱ��
}

void SystickConfig()
{
		if (SysTick_Config(SystemCoreClock / 1000)) // 1000 ticks per second.
		{
				while (1)
					; // run here when error.
		}
}

void Timer_Condfig()
{
	SystickConfig();
	Timer1Config();
	Timer2Config(); //用于1us计时器
	Timer4Config();
}

void delay_nms(uint16_t time)
{
		u32 i = 0;
		while (time--)
		{
				i = 30000;
				while (i--)
					;
		}
}

uint64_t GetSysTick_us(void)
{
	return cnt_timer2IT*65535+TIM_GetCounter(TIM2); //us
}
uint64_t GetSysTick_ms(void)
{
	return (cnt_timer2IT*65535+TIM_GetCounter(TIM2))/1000.f; //ms
}

#ifdef __cplusplus
extern "C" {
#endif //__cplusplus

//维护一个ms级时基，目前使用us级时基代替
void SysTick_Handler(void)
{
		if (tick > 4233600000ll) // 49 days non-reset would cost a tick reset.
		{
			tick = 0;
		}
		tick++;
}
void TIM1_UP_TIM10_IRQHandler(void)
{
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			//    virtualrc.sendData(myVRCdata);
		}
		TIM_ClearFlag(TIM1, TIM_FLAG_Update);
}

// 定时器2中断处理函数，维护一个us级时基
void TIM2_IRQHandler()
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
    {
        cnt_timer2IT++;
        // 清除定时器2更新中断标志
        TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    }
}


void TIM4_IRQHandler()
{
	
	if(TIM_GetITStatus(TIM4,TIM_IT_Update))
{
	 if(rc_data.gear<0&&(auto_success_flag==false)&&(RC_move_flag ==false) )
	 {			 
		cnt++;
		if(cnt==SECONDS)
		{
			cnt=0;
      Time_flag=true;
		}
	}
}
	TIM_ClearITPendingBit(TIM4,TIM_IT_Update);	
}


#ifdef __cplusplus

#endif //__cplusplus


}
