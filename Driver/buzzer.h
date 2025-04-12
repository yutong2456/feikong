#ifndef __BUZZER_H
#define __BUZZER_H
#include "stm32f4xx.h"
#include <cstdint>

class Buzzer_Classdef;

// extern void Buzzer_Init(uint16_t arr, uint16_t psc);
// extern void buzzer_on(uint16_t psc, uint16_t pwm);
// extern void buzzer_off(void);

void Buzzer_gpio_Config(void);
extern Buzzer_Classdef buzzer;
void buzzer_Ctrl(bool state);

/**
 * @brief 有源蜂鸣器类
 * 
 */
class Buzzer_Classdef 
{
public:
        Buzzer_Classdef(void(*set_state_callback)(bool), uint64_t(*GetTime_callback)(void))
            : set_state(set_state_callback), GetTick(GetTime_callback) {}
    
        /**
         * @brief 原单脉冲模式设置（通过频率和占空比）
         * @param frequency 频率(Hz)
         * @param duty_cycle 占空比(0.0-1.0)
         */
        void Set_mode(float frequency, float duty_cycle);
        
        /**
         * @brief 设置多脉冲模式
         * @param beep_count 脉冲次数
         * @param pulse_ms 单脉冲持续时间(ms)
         * @param interval_ms 脉冲间间隔(ms)
         * @param silent_ms 周期静音时间(ms)
         */
        void SetMultiBeepMode(uint8_t beep_count,uint32_t pulse_ms,uint32_t interval_ms,uint32_t silent_ms);
            
        void stop();
    
        void update();
    
private:
    // 状态枚举
    enum class State {
        Idle,       // 空闲
        BeepOn,     // 脉冲发声
        BeepOff,    // 脉冲间间隔
        LongSilent  // 周期静音（兼容旧版的占空比静音）
    };
    
    // 状态处理函数
    void handleBeepOnState(uint64_t now);
    void handleBeepOffState(uint64_t now);
    void handleLongSilentState(uint64_t now);
    
    // 回调函数
    void(*set_state)(bool) = nullptr;
    uint64_t(*GetTick)(void) = nullptr;

    // 状态控制变量
    State state = State::Idle;
    uint64_t next_toggle = 0;     // 下次状态切换时间戳
    
    // 脉冲参数
    uint8_t total_beeps;        // 总脉冲次数
    uint8_t current_beep;       // 当前脉冲计数
    uint32_t pulse_duration;    // 单次脉冲持续时间(ms)
    uint32_t interval_duration; // 脉冲间间隔(ms)
    uint32_t cycle_silent;      // 周期静音时间(ms)

    uint8_t last_beep_count = 0;       // 缓存上一次的脉冲次数
    uint32_t last_pulse_ms = 0;       // 缓存上一次的脉冲持续时间
    uint32_t last_interval_ms = 0;    // 缓存上一次的脉冲间隔时间
    uint32_t last_silent_ms = 0;      // 缓存上一次的静音时间
    
    uint64_t now;


};

#endif 
