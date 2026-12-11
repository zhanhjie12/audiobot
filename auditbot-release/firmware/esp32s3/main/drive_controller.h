#pragma once

#include <stdbool.h>
#include <stdint.h>

#define DRIVE_WHEELS 4
#define DRIVE_COMMAND_TIMEOUT_US 300000LL
#define DRIVE_MAX_LINEAR_MPS 0.20
#define DRIVE_MAX_ANGULAR_RADPS 1.0
#define DRIVE_MAX_WHEEL_RADPS 10.0
#define DRIVE_MAX_DUTY 0.70

/* Initial commissioning gains: tune with wheels raised before floor tests. */
#define DRIVE_KP 0.025
#define DRIVE_KI 0.08
#define DRIVE_KD 0.0
#define DRIVE_KFF 0.025
/* Measured unloaded holding duty is about 0.50 before the speed-dependent term. */
#define DRIVE_KSTATIC 0.50

typedef enum {
    DRIVE_FAULT_NONE,
    DRIVE_FAULT_TIMING,
    DRIVE_FAULT_FEEDBACK,
    DRIVE_FAULT_EXTERNAL,
} drive_fault_t;

typedef struct {
    double target[DRIVE_WHEELS];
    double integral[DRIVE_WHEELS];
    double previous_measured[DRIVE_WHEELS];
    int64_t command_time_us;
    bool has_command;
    bool estop_latched;
    bool fault_latched;
    bool physical_stop;
    drive_fault_t fault_reason;
} drive_controller_t;

void drive_controller_init(drive_controller_t *controller);
bool drive_controller_command(drive_controller_t *controller,
                              double vx, double vy, double wz, int64_t now_us);
/* Release clears previous commands; a new /cmd_vel is always required. */
void drive_controller_estop(drive_controller_t *controller, bool active);
void drive_controller_physical_stop(drive_controller_t *controller, bool active);
/* Hardware/control faults require reboot, not an /emergency_stop release. */
void drive_controller_fault(drive_controller_t *controller);
void drive_controller_step(drive_controller_t *controller,
                           const double measured[DRIVE_WHEELS],
                           double dt, int64_t now_us,
                           double duty[DRIVE_WHEELS]);
