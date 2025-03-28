#ifndef __DRIVER_H
#define __DRIVER_H

#include "SecondButterworthLPF.h"

extern void Underlying_initialization();
extern void Loop_Task();

void HardFault_Handler(void);
extern "C" void HardFault_Handler_C(uint32_t* stack_frame);

extern float g_vx;
extern float g_vy;

extern float result_debug_lpf_5hz;
extern float result_debug_lpf_10hz;
extern float result_debug_lpf_15hz;
extern float result_debug_lpf_20hz;
extern float result_debug_lpf_25hz;
extern float result_debug_lpf_30hz;

#endif
