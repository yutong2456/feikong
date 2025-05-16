#ifndef __COMUNICATION_H
#define __COMUNICATION_H
#include "dji_vehicle.hpp"
#include "openlog.h"
#include "VofaMonitor.h"



extern VofaMonitor& vofa;
void VofaMonitorInit(void);
extern void UsartConfig();
extern void OpenLogInit();
uint32_t Uart6_Transmit(uint8_t* buf, uint16_t len);
extern openlog_c<16> oplog;
uint8_t Uart6_DMA_Send(uint8_t *buffer,uint16_t len);

#endif