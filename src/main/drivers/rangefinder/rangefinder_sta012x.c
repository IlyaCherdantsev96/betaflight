#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_RANGEFINDER_STA012X

#include "build/build_config.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/io.h"
#include "drivers/time.h"
#include "drivers/serial.h"
#include "io/serial.h"

#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_sta012x.h"

#include "sensors/rangefinder.h"

#define STA012X_HEADER_H 0x55
#define STA012X_HEADER_L 0xAA
#define STA012X_CMD_MEASURE 0x88

static const uint8_t cmd_continuous[] = {0x55, 0xAA, 0x89, 0xFF, 0xFF, 0xFF, 0xFF, 0x85};

static serialPort_t *sta012xSerialPort = NULL;
static int32_t sta012xDistance = RANGEFINDER_OUT_OF_RANGE;

static void sta012x_init(rangefinderDev_t *dev);
void sta012xUpdate(rangefinderDev_t *dev);
static int32_t sta012xGetDistance(rangefinderDev_t *dev);

static void sta012x_init(rangefinderDev_t *dev)
{
    UNUSED(dev);
    if (sta012xSerialPort) {
        serialWriteBuf(sta012xSerialPort, cmd_continuous, sizeof(cmd_continuous));
    }
}

bool sta012xDetect(rangefinderDev_t *dev)
{
    const serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_LIDAR_TF);
    if (!portConfig) {
        return false;
    }

    sta012xSerialPort = openSerialPort(portConfig->identifier, FUNCTION_LIDAR_TF, NULL, NULL, 115200, MODE_RXTX, 0);
    if (!sta012xSerialPort) {
        return false;
    }

    dev->delayMs = 50;
    dev->maxRangeCm = 12000;
    dev->detectionConeDeciDegrees = 300;
    dev->detectionConeExtendedDeciDegrees = 300;

    dev->init = &sta012x_init;
    dev->update = &sta012xUpdate;
    dev->read = &sta012xGetDistance;

    return true;
}

void sta012xUpdate(rangefinderDev_t *dev)
{
    UNUSED(dev);
    if (!sta012xSerialPort) {
        return;
    }

    uint8_t buf[8];

    if (serialRxBytesWaiting(sta012xSerialPort) >= 8) {
        for (int i = 0; i < 8; i++) {
            buf[i] = serialRead(sta012xSerialPort);
        }

        if (buf[0] != STA012X_HEADER_H || buf[1] != STA012X_HEADER_L) {
            return;
        }

        if (buf[2] != STA012X_CMD_MEASURE) {
            return;
        }

        uint16_t sum = buf[2] + buf[3] + buf[4] + buf[5] + buf[6];
        if ((uint8_t)(sum & 0xFF) != buf[7]) {
            return;
        }

        if (buf[3] != 0x01) {
            sta012xDistance = RANGEFINDER_OUT_OF_RANGE;
            return;
        }

        uint16_t rawDistance = (buf[5] << 8) | buf[6];
        sta012xDistance = rawDistance / 10;
    }
}

static int32_t sta012xGetDistance(rangefinderDev_t *dev)
{
    UNUSED(dev);
    const int32_t result = sta012xDistance;
    sta012xDistance = RANGEFINDER_NO_NEW_DATA;
    return result;
}

#endif // USE_RANGEFINDER_STA012X
