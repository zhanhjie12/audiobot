#include <assert.h>
#include <stdio.h>
#include "battery_alarm.h"

int main(void)
{
    battery_alarm_t alarm = {0};
    for (int i = 0; i < 100; i++) assert(!battery_alarm_update(&alarm, 7.0));
    /* A short dip, invalid sample, or interrupted low sequence cannot trigger. */
    for (int i = 0; i < 9; i++) assert(!battery_alarm_update(&alarm, 5.9));
    assert(!battery_alarm_update(&alarm, NAN));
    assert(!alarm.low);
    for (int i = 0; i < 9; i++) assert(!battery_alarm_update(&alarm, 6.0));
    assert(!battery_alarm_update(&alarm, 6.01));
    for (int i = 0; i < 9; i++) assert(!battery_alarm_update(&alarm, 6.0));
    assert(battery_alarm_update(&alarm, 6.0));
    assert(alarm.low);
    assert(battery_alarm_update(&alarm, 5.8));
    for (int i = 0; i < 1000; i++) assert(!battery_alarm_update(&alarm, 5.8));
    /* Noise and failed reads do not rearm the one-shot alarm. */
    for (int i = 0; i < 100; i++) assert(!battery_alarm_update(&alarm, 6.29));
    for (int i = 0; i < 9; i++) assert(!battery_alarm_update(&alarm, 6.3));
    assert(!battery_alarm_update(&alarm, INFINITY));
    for (int i = 0; i < 9; i++) assert(!battery_alarm_update(&alarm, 6.3));
    assert(alarm.low);
    assert(!battery_alarm_update(&alarm, 6.3));
    assert(!alarm.low);
    for (int i = 0; i < 9; i++) assert(!battery_alarm_update(&alarm, 5.9));
    assert(battery_alarm_update(&alarm, 5.9));
    assert(battery_alarm_update(&alarm, NAN));
    assert(!battery_alarm_update(&alarm, NAN));
    assert(alarm.low);
    puts("Battery alarm threshold, debounce, one-shot and recovery tests passed");
    return 0;
}
