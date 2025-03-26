#include "buzzer.h"

void Buzzer_Init(uint16_t arr, uint16_t psc)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);	
	
	  GPIO_PinAFConfig(GPIOD, GPIO_PinSource2, GPIO_AF_TIM4);
	
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOD, &GPIO_InitStructure);	
	
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_TIM4, DISABLE);	
	
    TIM_TimeBaseInitStructure.TIM_Period        = arr - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler     = psc - 1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);	

    TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
    TIM_OCInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_Low;
    TIM_OCInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Set;
    TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCIdleState_Reset;
    TIM_OCInitStructure.TIM_Pulse        = 0;
    TIM_OC3Init(TIM4, &TIM_OCInitStructure);
		
    TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM4, ENABLE);
    TIM_CtrlPWMOutputs(TIM4, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
		
	buzzer_off();

}

void buzzer_on(uint16_t psc, uint16_t pwm)
{
    TIM4->PSC = psc;
    TIM_SetCompare3(TIM4, pwm);	 
}

void buzzer_off(void)
{
	  TIM_SetCompare3(TIM4, 0);
}



void Buzzer::Set_mode(float frequency, float duty_cycle) 
{
    if (frequency <= 0 || duty_cycle <= 0)
    {
        stop();
        return;
    }

    // 计算周期参数
    const uint32_t total_cycle = (uint32_t)(1000.0f / frequency);  // 周期(ms)
    on_duration = (uint32_t)(total_cycle * duty_cycle);            // 一个周期发声持续时间(ms)
    off_duration = total_cycle - on_duration;                      // 一个周期静音持续时间(ms)

    // 初始化状态
    state = State::Beeping;
    set_state(true);
    next_toggle = GetTick() + on_duration;
}

void Buzzer::stop() 
{
    state= State::Idle;
    set_state(false);
}

void Buzzer::update() 
{
    if (state == State::Idle) return;
    
    if (GetTick() >= next_toggle) 
    {
        toggle_state();

    }
}

void Buzzer::toggle_state() 
{
    switch (state) 
    {
        case State::Beeping:
            state = State::Silent;
            set_state(false);
            next_toggle += off_duration;
            break;

        case State::Silent:
            state = State::Beeping;
            set_state(true);
            next_toggle += on_duration;
            break;

        default:
            break;
    }
}



