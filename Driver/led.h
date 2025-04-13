#ifndef __LED_H
#define __LED_H
#include "stm32f4xx.h"

#define led_toggle   GPIO_ToggleBits(GPIOB , GPIO_Pin_4);
#define led_on       GPIO_SetBits(GPIOB    , GPIO_Pin_4);
#define led_off      GPIO_ResetBits(GPIOB    , GPIO_Pin_4);


#define LED_Ctrl(state)  GPIO_WriteBit(GPIOB, GPIO_Pin_4, (BitAction)!state); 

extern void Led_Gpio_Config(void);


#endif