#include "mecanum_odom.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "encoder.h"
#include "esp_timer.h"

#define M_PI_D 3.14159265358979323846
#define ODOM_MAX_DT_S 0.5

static const int encoder_sign[ENCODER_COUNT] = MECANUM_ENCODER_SIGNS;
static int64_t previous_counts[ENCODER_COUNT];
static int64_t previous_time_us;
static bool odom_initialized;

static double normalize_yaw(double yaw)
{
    while (yaw > M_PI_D) yaw -= 2.0 * M_PI_D;
    while (yaw < -M_PI_D) yaw += 2.0 * M_PI_D;
    return yaw;
}

esp_err_t mecanum_odom_init(void)
{
    encoder_get_all_counts(previous_counts);
    previous_time_us = esp_timer_get_time();
    odom_initialized = true;
    return ESP_OK;
}

esp_err_t mecanum_odom_update(mecanum_odom_state_t *state)
{
    if (state == NULL || !odom_initialized) return ESP_ERR_INVALID_STATE;

    int64_t current_counts[ENCODER_COUNT];
    encoder_get_all_counts(current_counts);
    int64_t now_us = esp_timer_get_time();
    int64_t elapsed_us = now_us - previous_time_us;

    if (elapsed_us <= 0 || elapsed_us > (int64_t)(ODOM_MAX_DT_S * 1000000.0)) {
        for (int i = 0; i < ENCODER_COUNT; ++i) {
            previous_counts[i] = current_counts[i];
        }
        previous_time_us = now_us;
        state->vx = 0.0;
        state->vy = 0.0;
        state->wz = 0.0;
        return ESP_OK;
    }

    const double dt = (double)elapsed_us / 1000000.0;
    const double radians_per_count = 2.0 * M_PI_D / COUNTS_PER_REV;
    double wheel_omega[ENCODER_COUNT];
    for (int i = 0; i < ENCODER_COUNT; ++i) {
        int64_t delta_count = current_counts[i] - previous_counts[i];
        previous_counts[i] = current_counts[i];
        double delta_theta = (double)(encoder_sign[i] * delta_count)
                           * radians_per_count;
        wheel_omega[i] = delta_theta / dt;
    }
    previous_time_us = now_us;

    const double r_over_4 = WHEEL_RADIUS_M / 4.0;
    const double r_over_4l = WHEEL_RADIUS_M
                           / (4.0 * (HALF_LENGTH_M + HALF_WIDTH_M));
    state->vx = r_over_4 * (wheel_omega[0] + wheel_omega[1]
                          + wheel_omega[2] + wheel_omega[3]);
    state->vy = r_over_4 * (-wheel_omega[0] + wheel_omega[1]
                          + wheel_omega[2] - wheel_omega[3]);
    state->wz = r_over_4l * (-wheel_omega[0] - wheel_omega[1]
                           + wheel_omega[2] + wheel_omega[3]);

    const double cos_yaw = cos(state->yaw);
    const double sin_yaw = sin(state->yaw);
    state->x += (state->vx * cos_yaw - state->vy * sin_yaw) * dt;
    state->y += (state->vx * sin_yaw + state->vy * cos_yaw) * dt;
    state->yaw = normalize_yaw(state->yaw + state->wz * dt);
    return ESP_OK;
}
