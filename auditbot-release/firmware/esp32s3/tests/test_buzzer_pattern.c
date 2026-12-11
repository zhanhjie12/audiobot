#include <assert.h>
#include <stdio.h>
#include "battery_alarm.h"
#include "buzzer_pattern.h"

int main(void)
{
    buzzer_pattern_t p = {0};
    assert(!buzzer_pattern_start(&p, 0));
    assert(!buzzer_pattern_start(&p, 4));
    assert(buzzer_pattern_start(&p, 2));
    assert(!buzzer_pattern_start(&p, 1));
    assert(buzzer_pattern_update(&p, false));
    assert(!buzzer_pattern_update(&p, false));
    assert(buzzer_pattern_update(&p, false));
    assert(!buzzer_pattern_update(&p, false));
    assert(!p.remaining);
    assert(buzzer_pattern_start(&p, 3));
    assert(!buzzer_pattern_update(&p, true));
    assert(!p.remaining);
    /* Low-battery one-shot remains independent and overrides voice. */
    battery_alarm_t alarm = {0};
    for (int i=0; i<9; i++) assert(!battery_alarm_update(&alarm, 5.8));
    assert(battery_alarm_update(&alarm, 5.8));
    assert(buzzer_pattern_start(&p, 2));
    assert(!buzzer_pattern_update(&p, alarm.low));
    assert(!p.remaining);
    puts("Buzzer bounds, timing and battery priority passed");
}
