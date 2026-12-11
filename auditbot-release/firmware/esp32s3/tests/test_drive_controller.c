#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

#include "drive_controller.h"
#include "mecanum_geometry.h"

static void assert_stopped(const double duty[DRIVE_WHEELS])
{
    for (int i = 0; i < DRIVE_WHEELS; ++i) assert(duty[i] == 0.0);
}

static void assert_body_velocity(const drive_controller_t *c,
                                 double vx, double vy, double wz)
{
    const double *w = c->target;
    double actual_vx = WHEEL_RADIUS_M / 4 * (w[0] + w[1] + w[2] + w[3]);
    double actual_vy = WHEEL_RADIUS_M / 4 * (-w[0] + w[1] + w[2] - w[3]);
    double actual_wz = WHEEL_RADIUS_M / (4 * (HALF_LENGTH_M + HALF_WIDTH_M))
        * (-w[0] - w[1] + w[2] + w[3]);
    assert(fabs(actual_vx - vx) < 1e-9);
    assert(fabs(actual_vy - vy) < 1e-9);
    assert(fabs(actual_wz - wz) < 1e-9);
}

int main(void)
{
    drive_controller_t c;
    double measured[DRIVE_WHEELS] = {0};
    double duty[DRIVE_WHEELS];
    drive_controller_init(&c);
    drive_controller_step(&c, measured, 0.01, 1000000, duty);
    assert_stopped(duty);

    /* The measured hardware does not start below about 55% duty. Low-speed
     * commands must overcome this threshold without waiting for integral windup. */
    assert(drive_controller_command(&c, 0.05, 0, 0, 1000000));
    drive_controller_step(&c, measured, 0.01, 1000000, duty);
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        assert(duty[i] > 0.55 && duty[i] <= DRIVE_MAX_DUTY);
    }
    assert(drive_controller_command(&c, 0, 0, 0, 1000000));
    drive_controller_step(&c, measured, 0.01, 1000000, duty);
    assert_stopped(duty);

    /* Forward, sideways, rotation and mixed commands match forward odometry. */
    const double cases[][3] = {{0.1, 0, 0}, {0, 0.1, 0}, {0, 0, 0.5},
                               {-0.05, 0.03, -0.2}};
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        assert(drive_controller_command(&c, cases[i][0], cases[i][1], cases[i][2], 1000000));
        assert_body_velocity(&c, cases[i][0], cases[i][1], cases[i][2]);
    }
    /* Limit large finite inputs without overflow, including diagonal movement. */
    assert(drive_controller_command(&c, DBL_MAX, DBL_MAX, DBL_MAX, 1000000));
    for (int i = 0; i < DRIVE_WHEELS; ++i) {
        assert(isfinite(c.target[i]));
        assert(fabs(c.target[i]) <= DRIVE_MAX_WHEEL_RADPS);
    }
    assert(drive_controller_command(&c, 0.1, 0, 0, 1000000));
    drive_controller_step(&c, measured, 0.01, 1299999, duty);
    assert(duty[0] > 0);
    drive_controller_step(&c, measured, 0.01, 1300000, duty);
    assert_stopped(duty);
    assert(!c.has_command);

    /* Zero velocity stops immediately, including previously charged integrators. */
    assert(drive_controller_command(&c, 0.1, 0, 0, 2000000));
    drive_controller_step(&c, measured, 0.01, 2000000, duty);
    assert(drive_controller_command(&c, 0, 0, 0, 2010000));
    drive_controller_step(&c, measured, 0.01, 2010000, duty);
    assert_stopped(duty);

    /* E-stop cannot be overridden by commands; release never resumes old motion. */
    assert(drive_controller_command(&c, 0.1, 0, 0, 3000000));
    drive_controller_estop(&c, true);
    assert(!drive_controller_command(&c, 0.1, 0, 0, 3010000));
    drive_controller_step(&c, measured, 0.01, 3010000, duty);
    assert_stopped(duty);
    drive_controller_estop(&c, false);
    drive_controller_step(&c, measured, 0.01, 3020000, duty);
    assert_stopped(duty);
    assert(drive_controller_command(&c, 0.1, 0, 0, 3030000));

    /* Releasing the button leaves a latch; remote release is blocked while held. */
    drive_controller_physical_stop(&c, true);
    drive_controller_estop(&c, false);
    assert(c.estop_latched);
    drive_controller_physical_stop(&c, false);
    assert(c.estop_latched);
    drive_controller_estop(&c, false);
    assert(!c.estop_latched && !c.has_command);

    /* Invalid commands latch a stop instead of poisoning PWM calculations. */
    assert(!drive_controller_command(&c, NAN, 0, 0, 4000000));
    assert(c.estop_latched);
    drive_controller_estop(&c, false);
    assert(!drive_controller_command(&c, 0, INFINITY, 0, 4000000));
    drive_controller_estop(&c, false);

    /* Saturation must not wind up the integral during a stalled wheel. */
    for (int i = 0; i < 1000; ++i) {
        int64_t now = 5000000 + i * 10000LL;
        assert(drive_controller_command(&c, 0.2, 0, 0, now));
        drive_controller_step(&c, measured, 0.01, now, duty);
        for (int j = 0; j < DRIVE_WHEELS; ++j) {
            assert(fabs(duty[j]) <= DRIVE_MAX_DUTY);
            assert(fabs(c.integral[j]) <= DRIVE_MAX_DUTY);
        }
    }
    for (int j = 0; j < DRIVE_WHEELS; ++j) {
        double saturation_margin = fmax(0.0, DRIVE_MAX_DUTY - DRIVE_KSTATIC -
            (DRIVE_KFF + DRIVE_KP) * DRIVE_MAX_LINEAR_MPS / WHEEL_RADIUS_M);
        assert(c.integral[j] < saturation_margin + 0.01);
    }
    assert(drive_controller_command(&c, -0.2, 0, 0, 16000000));
    drive_controller_step(&c, measured, 0.01, 16000000, duty);
    for (int j = 0; j < DRIVE_WHEELS; ++j) assert(duty[j] < 0.0);

    /* Measured hardware has substantial dead-zone duty. Use an independent
     * friction model instead of assuming rotation is proportional to all PWM. */
    drive_controller_init(&c);
    for (int j = 0; j < DRIVE_WHEELS; ++j) measured[j] = 0.0;
    for (int i = 0; i < 1000; ++i) {
        int64_t now = 17000000 + i * 10000LL;
        if (i % 5 == 0) assert(drive_controller_command(&c, 0.09, 0, 0, now));
        drive_controller_step(&c, measured, 0.01, now, duty);
        for (int j = 0; j < DRIVE_WHEELS; ++j) {
            double plant_speed = 35.0 * copysign(fmax(0.0, fabs(duty[j]) - 0.50), duty[j]);
            measured[j] += (plant_speed - measured[j]) * 0.01 / 0.15;
        }
    }
    for (int j = 0; j < DRIVE_WHEELS; ++j) assert(fabs(measured[j] - 3.0) < 0.05);

    /* Scheduling gaps and invalid feedback fault permanently until reboot. */
    drive_controller_step(&c, measured, 0.06, 30000000, duty);
    assert(c.fault_latched);
    assert(c.fault_reason == DRIVE_FAULT_TIMING);
    assert_stopped(duty);
    drive_controller_estop(&c, false);
    assert(!drive_controller_command(&c, 0.1, 0, 0, 20000000));
    drive_controller_init(&c);
    assert(drive_controller_command(&c, 0.1, 0, 0, 21000000));
    measured[0] = NAN;
    drive_controller_step(&c, measured, 0.01, 21000000, duty);
    assert(c.fault_latched);
    assert(c.fault_reason == DRIVE_FAULT_FEEDBACK);
    drive_controller_fault(&c);
    assert(c.fault_reason == DRIVE_FAULT_FEEDBACK); /* Preserve first cause. */
    assert_stopped(duty);
    puts("drive_controller: all tests passed");
    return 0;
}
