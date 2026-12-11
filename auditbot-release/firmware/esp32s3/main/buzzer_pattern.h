#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Called every 100 ms by the battery task, the sole GPIO owner. */
typedef struct { uint8_t remaining; } buzzer_pattern_t;

static inline bool buzzer_pattern_start(buzzer_pattern_t *p, uint8_t count)
{
    if (count < 1 || count > 3 || p->remaining) return false;
    p->remaining = 2 * count; /* includes a final silent tick */
    return true;
}

static inline bool buzzer_pattern_update(buzzer_pattern_t *p, bool inhibited)
{
    if (inhibited) p->remaining = 0;
    if (!p->remaining) return false;
    bool on = (p->remaining % 2) == 0;
    p->remaining--;
    return on;
}
