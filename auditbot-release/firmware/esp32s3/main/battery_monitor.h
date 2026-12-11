#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int raw;
    int adc_mv;
    double voltage;
    esp_err_t error;
    bool ready;
    bool low;
    bool buzzer_on;
    bool beep_busy;
    uint32_t beep_requests;
} battery_monitor_status_t;

esp_err_t battery_monitor_start(void);
void battery_monitor_get_status(battery_monitor_status_t *status);
/* Queue 1–3 short beeps; low battery and an active pattern take priority. */
bool battery_monitor_beep(uint8_t count);
