#ifndef __BUZZER_H
#define __BUZZER_H
#include "stm32f4xx.h"
#include <cstdint>

extern void Buzzer_Init(uint16_t arr, uint16_t psc);
extern void buzzer_on(uint16_t psc, uint16_t pwm);
extern void buzzer_off(void);

/**
 * @brief 有源蜂鸣器类
 * 
 */
class Buzzer 
{
public:
    /**
     * @brief 构造函数
     * @param set_state 控制蜂鸣器引脚状态的回调函数（true=发声，false=静音）
     * @param GetTick 获取系统时间戳的回调函数,1tick=1ms
     */
    Buzzer(void(*set_state_callback)(bool), uint32_t(*GetTime_callback)(void))
    :set_state(set_state_callback), GetTick(GetTime_callback) {};

    /**
     * @brief 启动蜂鸣模式
     * @param frequency 蜂鸣频率（每秒完整周期数）
     * @param duty_cycle 占空比（0.0-1.0，发声时间占比）
     */
    void Set_mode(float frequency, float duty_cycle);

    /**
     * @brief 停止蜂鸣器 
     */
    void stop();

    /**
     * @brief 在主循环中调用
     * 
     */
    void update();

private:
    enum class State 
    {
        Idle,       // 空闲状态
        Beeping,    // 发声状态
        Silent      // 静音状态
    };

    void(*set_state)(bool)=nullptr;        // 设置蜂鸣器状态(开关)的回调函数
    uint32_t(*GetTick)(void)=nullptr;      // 获取系统当前时间
    
    State state = State::Idle;
    uint32_t next_toggle = 0;   // 下次状态切换时间戳
    uint32_t on_duration = 0;   // 单次发声持续时间（ms）
    uint32_t off_duration = 0;  // 单次静音持续时间（ms）
    
    /**
     * @brief 切换蜂鸣器状态
     * 
     */
    void toggle_state();
};

#endif 
