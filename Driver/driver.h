#ifndef __DRIVER_H
#define __DRIVER_H

extern void Underlying_initialization();
extern void Loop_Task();

void HardFault_Handler(void);
extern float g_vx;
extern float g_vy;
#endif
