#ifndef LAUNCHER_HAL_POWER_GAUGE_H
#define LAUNCHER_HAL_POWER_GAUGE_H

#include "../device.h"

bool hal_gauge_init(const DeviceGauge &cfg);

int hal_gauge_get_percent();

bool hal_gauge_is_charging();

// Cell voltage in mV, or -1 when no gauge answers / value is implausible.
int hal_gauge_get_voltage_mv();

#endif
