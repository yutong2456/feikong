#include "buzzer.h"
#include "time.h"
// void Buzzer_Init(uint16_t arr, uint16_t psc)
// {
//     GPIO_InitTypeDef GPIO_InitStructure;
//     TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
//     TIM_OCInitTypeDef TIM_OCInitStructure;

//     RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
//     RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);	
	
// 	GPIO_PinAFConfig(GPIOD, GPIO_PinSource2, GPIO_AF_TIM4);
	
//     GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_2;
//     GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
//     GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
//     GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
//     GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
//     GPIO_Init(GPIOD, &GPIO_InitStructure);	
	
//     RCC_APB1PeriphResetCmd(RCC_APB1Periph_TIM4, ENABLE);
//     RCC_APB1PeriphResetCmd(RCC_APB1Periph_TIM4, DISABLE);	
	
//     TIM_TimeBaseInitStructure.TIM_Period        = arr - 1;
//     TIM_TimeBaseInitStructure.TIM_Prescaler     = psc - 1;
//     TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
//     TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
//     TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);	

//     TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
//     TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
//     TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
//     TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
//     TIM_OCInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_Low;
//     TIM_OCInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Set;
//     TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCIdleState_Reset;
//     TIM_OCInitStructure.TIM_Pulse        = 0;
//     TIM_OC3Init(TIM4, &TIM_OCInitStructure);
		
//     TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
//     TIM_ARRPreloadConfig(TIM4, ENABLE);
//     TIM_CtrlPWMOutputs(TIM4, ENABLE);
//     TIM_Cmd(TIM4, ENABLE);
		
// 	buzzer_off();

// }

void Buzzer_gpio_Config(void) //PB4
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_3;        // 引脚4
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;     // 普通输出模式
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;  // 输出速度 50MHz
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;     // 推挽输出
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;  // 无上下拉
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 设置初始状态为高电平
    GPIO_SetBits(GPIOB, GPIO_Pin_3);
    GPIO_SetBits(GPIOB, GPIO_Pin_4);  

}
/**
 * @brief 
 * @param  state 1：打开蜂鸣器，0：关闭蜂鸣器
 */
void buzzer_Ctrl(bool state)
{
    GPIO_WriteBit(GPIOB, GPIO_Pin_4, (BitAction)!state); // 直接设置引脚状态
}


Buzzer_Classdef buzzer(buzzer_Ctrl, GetSysTick_ms); // 创建蜂鸣器对象

// void Buzzer_Classdef::Set_mode(float frequency, float duty_cycle) 
// {
//     if (frequency <= 0 || duty_cycle <= 0)
//     {
//         stop();
//         return;
//     }

//     // 计算周期参数
//     const uint32_t total_cycle = (uint32_t)(1000.0f / frequency);  // 周期(ms)
//     on_duration = (uint32_t)(total_cycle * duty_cycle);            // 一个周期发声持续时间(ms)
//     off_duration = total_cycle - on_duration;                      // 一个周期静音持续时间(ms)

//     // 初始化状态
//     state = State::Beeping;
//     set_state(true);
//     next_toggle = GetTick() + on_duration;
// }

void Buzzer_Classdef::Set_mode(float frequency, float duty_cycle) 
{
    // 转换为等效多脉冲参数
    const uint32_t period_ms = 1000.0f / frequency;
    SetMultiBeepMode(1, period_ms * duty_cycle, 0,period_ms * (1.0f - duty_cycle));
}

void Buzzer_Classdef::SetMultiBeepMode(uint8_t beep_count,uint32_t pulse_ms,uint32_t interval_ms,uint32_t silent_ms) 
{

    // 检查是否与上一次的参数相同
    if (beep_count == last_beep_count &&
        pulse_ms == last_pulse_ms &&
        interval_ms == last_interval_ms &&
        silent_ms == last_silent_ms) 
    {
        return; // 参数相同，直接返回，不重复设置
    }



    // 参数校验
    total_beeps = (beep_count > 0) ? beep_count : 1;
    pulse_duration = (pulse_ms > 0) ? pulse_ms : 10;
    interval_duration = interval_ms;
    cycle_silent = silent_ms;

    last_beep_count = beep_count;       // 缓存上一次的脉冲次数
    last_pulse_ms = pulse_ms;           // 缓存上一次的脉冲持续时间
    last_interval_ms = interval_ms;    // 缓存上一次的脉冲间隔时间
    last_silent_ms = silent_ms;        // 缓存上一次的静音时间

    // 状态初始化
    current_beep = 0;
    state = State::BeepOn;
    set_state(true);
    next_toggle = GetTick() + pulse_duration;


}
void Buzzer_Classdef::stop() 
{
    state = State::Idle;
    set_state(false);
}

void Buzzer_Classdef::update()
{
    if (state == State::Idle) return;
    
    now = GetTick();
    if (now < next_toggle) return;

    switch (state) 
    {
        case State::BeepOn:
            handleBeepOnState(now);
            break;
        
        case State::BeepOff:
            handleBeepOffState(now);
            break;
        
        case State::LongSilent:
            handleLongSilentState(now);
            break;
        
        default: break;
    }
}

void Buzzer_Classdef::handleBeepOnState(uint64_t now) 
{  
    
    set_state(false);
    current_beep++;
    
    if (current_beep < total_beeps) 
    {
        // 进入脉冲间间隔
        state = State::BeepOff;
        next_toggle = now + interval_duration;
    } 
    else 
    {
        // 所有脉冲完成，进入长静音
        state = State::LongSilent;
        next_toggle = now + cycle_silent;
    }
}

void Buzzer_Classdef::handleBeepOffState(uint64_t now) 
{
    set_state(true);  // 开启下一个脉冲
    state = State::BeepOn;
    next_toggle = now + pulse_duration;
}

void Buzzer_Classdef::handleLongSilentState(uint64_t now) 
{
    // 重置计数器，开启新周期
    current_beep = 0;
    set_state(true);
    state = State::BeepOn;
    next_toggle = now + pulse_duration;
}
// void Buzzer_Classdef::stop() 
// {
//     state= State::Idle;
//     set_state(false);
// }

// void Buzzer_Classdef::update() 
// {
//     if (state == State::Idle) return;
    
//     if (GetTick() >= next_toggle) 
//     {
//         toggle_state();

//     }
// }

// void Buzzer_Classdef::toggle_state() 
// {
//     switch (state) 
//     {
//         case State::Beeping:
//             state = State::Silent;
//             set_state(false);
//             next_toggle += off_duration;
//             break;

//         case State::Silent:
//             state = State::Beeping;
//             set_state(true);
//             next_toggle += on_duration;
//             break;

//         default:
//             break;
//     }
// }



