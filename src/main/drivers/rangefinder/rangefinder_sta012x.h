#pragma once

#include "drivers/rangefinder/rangefinder.h"
#include "sensors/rangefinder.h"

bool sta012xDetect(rangefinderDev_t *dev);
void sta012xUpdate(rangefinderDev_t *dev);