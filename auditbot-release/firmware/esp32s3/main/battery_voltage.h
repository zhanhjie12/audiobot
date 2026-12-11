#pragma once

#include "esp_err.h"

esp_err_t battery_voltage_init(void);
/* raw/millivolts are -1 when unavailable; voltage is NAN without calibration. */
esp_err_t battery_voltage_read(int *raw, int *millivolts, double *voltage);
