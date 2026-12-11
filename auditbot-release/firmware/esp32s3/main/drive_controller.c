#include "drive_controller.h"

#include <math.h>
#include <string.h>

#include "mecanum_geometry.h"

static double clamp(double value, double limit)
{
    return fmax(-limit, fmin(limit, value));
}

static void clear_motion(drive_controller_t *controller)
{
    memset(controller->target, 0, sizeof(controller->target));
    memset(controller->integral, 0, sizeof(controller->integral));
    memset(controller->previous_measured, 0, sizeof(controller->previous_measured));
    controller->has_command = false;
}

void drive_controller_init(drive_controller_t *controller)
{
    memset(controller, 0, sizeof(*controller));
}

bool drive_controller_command(drive_controller_t *controller,
                              double vx, double vy, double wz, int64_t now_us)
{
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz) || now_us < 0) {
        drive_controller_estop(controller, true);
        return false;
    }
    if (controller->estop_latched || controller->fault_latched || controller->physical_stop) {
        return false;
    }
    if (vx == 0.0 && vy == 0.0 && wz == 0.0) {
        clear_motion(controller);
        return true;
    }
    /* Limit the translation vector while preserving its direction. */
    double linear_peak = fmax(fabs(vx), fabs(vy));
    if (linear_peak > DRIVE_MAX_LINEAR_MPS) {
        vx = vx / linear_peak * DRIVE_MAX_LINEAR_MPS;
        vy = vy / linear_peak * DRIVE_MAX_LINEAR_MPS;
    }
    double linear_speed = hypot(vx, vy);
    if (linear_speed > DRIVE_MAX_LINEAR_MPS) {
        vx *= DRIVE_MAX_LINEAR_MPS / linear_speed;
        vy *= DRIVE_MAX_LINEAR_MPS / linear_speed;
    }
    wz = clamp(wz, DRIVE_MAX_ANGULAR_RADPS);
    double turn = (HALF_LENGTH_M + HALF_WIDTH_M) * wz;
    double previous_target[DRIVE_WHEELS];
    memcpy(previous_target, controller->target, sizeof(previous_target));
    /* M1/M2/M3/M4 correspond to LF/LR/RF/RR in existing odometry. */
    controller->target[0] = (vx - vy - turn) / WHEEL_RADIUS_M;
    controller->target[1] = (vx + vy - turn) / WHEEL_RADIUS_M;
    controller->target[2] = (vx + vy + turn) / WHEEL_RADIUS_M;
    controller->target[3] = (vx - vy + turn) / WHEEL_RADIUS_M;
    double peak = 0.0;
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        peak = fmax(peak, fabs(controller->target[i]));
    }
    if (peak > DRIVE_MAX_WHEEL_RADPS) {
        for (int i = 0; i < DRIVE_WHEELS; ++i) {
            controller->target[i] *= DRIVE_MAX_WHEEL_RADPS / peak;
        }
    }
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        /* Residual integral must not drive a wheel in the old direction. */
        if (fabs(controller->target[i]) < 1e-6 ||
            controller->target[i] * previous_target[i] < 0.0) {
            controller->integral[i] = 0.0;
        }
    }
    controller->command_time_us = now_us;
    controller->has_command = true;
    return true;
}

void drive_controller_estop(drive_controller_t *controller, bool active)
{
    /* Do not allow a remote release while the physical input is asserted. */
    if (active || !controller->physical_stop) {
        controller->estop_latched = active;
        clear_motion(controller);
    }
}

void drive_controller_physical_stop(drive_controller_t *controller, bool active)
{
    controller->physical_stop = active;
    if (active) {
        drive_controller_estop(controller, true);
    }
}

void drive_controller_fault(drive_controller_t *controller)
{
    if (!controller->fault_latched && controller->fault_reason == DRIVE_FAULT_NONE) {
        controller->fault_reason = DRIVE_FAULT_EXTERNAL;
    }
    controller->fault_latched = true;
    clear_motion(controller);
}

void drive_controller_step(drive_controller_t *controller,
                           const double measured[DRIVE_WHEELS],
                           double dt, int64_t now_us,
                           double duty[DRIVE_WHEELS])
{
    memset(duty, 0, sizeof(double) * DRIVE_WHEELS);
    if (!isfinite(dt) || dt <= 0.0 || dt > 0.05) {
        if (!controller->fault_latched) controller->fault_reason = DRIVE_FAULT_TIMING;
        drive_controller_fault(controller);
    }
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        if (!isfinite(measured[i])) {
            if (!controller->fault_latched) controller->fault_reason = DRIVE_FAULT_FEEDBACK;
            drive_controller_fault(controller);
        }
    }
    if (controller->estop_latched || controller->fault_latched ||
        controller->physical_stop || !controller->has_command ||
        now_us < controller->command_time_us ||
        now_us - controller->command_time_us >= DRIVE_COMMAND_TIMEOUT_US) {
        clear_motion(controller);
        return;
    }
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        /* Stop unused wheels rather than applying PID braking torque. */
        if (fabs(controller->target[i]) < 1e-6) {
            controller->integral[i] = 0.0;
            controller->previous_measured[i] = measured[i];
            continue;
        }
        double error = controller->target[i] - measured[i];
        double candidate_i = clamp(controller->integral[i] + DRIVE_KI * error * dt,
                                   DRIVE_MAX_DUTY);
        double base = copysign(DRIVE_KSTATIC, controller->target[i])
            + DRIVE_KFF * controller->target[i] + DRIVE_KP * error
            - DRIVE_KD * (measured[i] - controller->previous_measured[i]) / dt;
        double output = base + candidate_i;
        /* Conditional integration avoids accumulating error into saturation. */
        if (fabs(output) <= DRIVE_MAX_DUTY || output * error <= 0.0) {
            controller->integral[i] = candidate_i;
        }
        duty[i] = clamp(base + controller->integral[i], DRIVE_MAX_DUTY);
        controller->previous_measured[i] = measured[i];
    }
}
