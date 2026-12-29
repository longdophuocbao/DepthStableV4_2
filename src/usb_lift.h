#pragma once
#include "config.h"
#if USB_EXPERIMENT
bool takeSoilWrite(float &height);
void finishSoilWrite(float height,bool ok);
bool serviceLift(bool sensorOk);
void writeLiftStatus();
#endif
