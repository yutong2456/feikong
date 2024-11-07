#ifndef __COMUNICATION_H
#define __COMUNICATION_H
#include "dji_vehicle.hpp"
#include "openlog.h"
extern void UsartConfig();
extern void OpenLogInit();
extern openlog_c<16> oplog;

#endif