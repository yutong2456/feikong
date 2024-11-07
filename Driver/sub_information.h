#ifndef __SUB_INFORMATION_H
#define __SUB_INFORMATION_H
#include "dji_vehicle.hpp"
#include "global_variable.h"

extern void Sub_50HZ_Information_Task();
extern void Sub_100HZ_Information_Task();
extern void BoardCommu();
extern void Sub_1000HZ_Information_Task();

extern Telemetry::TypeMap<Telemetry::TOPIC_ACCELERATION_GROUND>::type  accel_ground;
extern Telemetry::TypeMap<Telemetry::TOPIC_ACCELERATION_GROUND>::type  accel_body;
extern Telemetry::TypeMap<Telemetry::TOPIC_VELOCITY>::type  velocity_ground;
  
#endif
