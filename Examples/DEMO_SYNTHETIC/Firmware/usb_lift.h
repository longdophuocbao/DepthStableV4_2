#pragma once
#include "config.h"
#if USB_EXPERIMENT
// panelAllowed is called under g_mutex. Only sensorReadTask changes the mode for USB.
bool panelAllowed();
bool serviceLift(bool sensorOk);
void writeLiftStatus();
#endif
