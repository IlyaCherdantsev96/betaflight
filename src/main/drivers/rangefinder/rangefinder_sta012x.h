#pragma once

#include "drivers/rangefinder/rangefinder.h"
#include "sensors/rangefinder.h"

#ifdef USE_RANGEFINDER_STA012X
bool sta012xDetect(rangefinderDev_t *dev, rangefinderType_e rfType);
void sta012xUpdate(rangefinderDev_t *dev);
#endif