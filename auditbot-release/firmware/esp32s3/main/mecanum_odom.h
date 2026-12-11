#pragma once

#include "esp_err.h"

#include "mecanum_geometry.h"

typedef struct {
    double x;
    double y;
    double yaw;
    double vx;
    double vy;
    double wz;
} mecanum_odom_state_t;

esp_err_t mecanum_odom_init(void);
esp_err_t mecanum_odom_update(mecanum_odom_state_t *state);
