#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef enum {
    ENCODER_M1 = 0,
    ENCODER_M2,
    ENCODER_M3,
    ENCODER_M4,
    ENCODER_COUNT
} encoder_id_t;

esp_err_t encoder_init(void);
int64_t encoder_get_count(encoder_id_t id);
void encoder_get_all_counts(int64_t counts[ENCODER_COUNT]);
esp_err_t encoder_clear_count(encoder_id_t id);
void encoder_clear_all(void);
