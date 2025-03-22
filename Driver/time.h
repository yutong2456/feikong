#ifndef __TIME_H
#define __TIME_H

#include "stm32f4xx.h"
#include "stdint.h"

extern void Timer_Condfig();
extern void SystickConfig();
extern uint32_t tick;
uint64_t GetSysTick_us(void);
uint64_t GetSysTick_ms(void);

#endif
