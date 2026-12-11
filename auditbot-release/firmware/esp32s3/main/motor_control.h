#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "drive_controller.h"

typedef struct {
    bool ready;
    bool estop;
    bool physical_stop;
    bool fault;
    bool has_command;
    drive_fault_t fault_reason;
    esp_err_t driver_error;
    uint32_t commands_received;
    uint32_t commands_accepted;
    int64_t last_command_age_ms; /* -1 before any command. */
    double control_dt_ms;
    double target[DRIVE_WHEELS];
    double measured[DRIVE_WHEELS];
    int64_t encoder_counts[DRIVE_WHEELS];
    double duty[DRIVE_WHEELS]; /* Requested signed duty, before reversal interlock. */
    uint32_t pwm[8]; /* Last successfully requested hardware duty, A/B per wheel. */
} motor_control_status_t;

esp_err_t motor_control_init(void);
void motor_control_command(double vx, double vy, double wz);
void motor_control_emergency_stop(bool active);
void motor_control_fault(void);
void motor_control_get_status(motor_control_status_t *status);
