#ifndef __LED_H
#define __LED_H
#include "stm32f4xx.h"

#define led_toggle   GPIO_ToggleBits(GPIOA , GPIO_Pin_5);
#define led_on       GPIO_ResetBits(GPIOA    , GPIO_Pin_5);
#define led_off      GPIO_SetBits(GPIOA    , GPIO_Pin_5);


#define LED_Ctrl(state)  GPIO_WriteBit(GPIOA, GPIO_Pin_5, (BitAction)state); 

extern void Led_Gpio_Config(void);


#endif