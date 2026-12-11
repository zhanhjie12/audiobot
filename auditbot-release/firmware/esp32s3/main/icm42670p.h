#pragma once

#include "esp_err.h"

typedef struct
{
    float accel_x;
    float accel_y;
    float accel_z;

    float gyro_x;
    float gyro_y;
    float gyro_z;
} icm42670p_data_t;

esp_err_t icm42670p_init(void);
esp_err_t icm42670p_read(icm42670p_data_t *data);

