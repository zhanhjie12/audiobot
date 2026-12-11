#pragma once

#include <stdbool.h>
#include <math.h>

#define BATTERY_ALARM_THRESHOLD_V 6.0
#define BATTERY_ALARM_RECOVERY_V 6.3
#define BATTERY_ALARM_SAMPLE_MS 100
#define BATTERY_ALARM_CONFIRM_SAMPLES 10
#define BATTERY_ALARM_BEEP_SAMPLES 2

typedef struct {
    bool low;
    unsigned low_samples;
    unsigned recovery_samples;
    unsigned beep_remaining;
} battery_alarm_t;

/* Called once per 100 ms sample. Invalid samples cannot trigger or clear an alarm. */
static inline bool battery_alarm_update(battery_alarm_t *s, double voltage)
{
    if (!isfinite(voltage)) {
        s->low_samples = 0;
        s->recovery_samples = 0;
    } else if (!s->low) {
        s->low_samples = voltage <= BATTERY_ALARM_THRESHOLD_V ? s->low_samples + 1 : 0;
        if (s->low_samples >= BATTERY_ALARM_CONFIRM_SAMPLES) {
            s->low = true;
            s->low_samples = 0;
            s->beep_remaining = BATTERY_ALARM_BEEP_SAMPLES;
        }
    } else {
        s->recovery_samples = voltage >= BATTERY_ALARM_RECOVERY_V ? s->recovery_samples + 1 : 0;
        if (s->recovery_samples >= BATTERY_ALARM_CONFIRM_SAMPLES) {
            s->low = false;
            s->recovery_samples = 0;
        }
    }
    bool on = s->beep_remaining > 0;
    if (on) s->beep_remaining--;
    return on;
}
