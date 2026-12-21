#include "CalTable.h"
#include <math.h>

float calInterpolate(const AxisCal& c, float absG) {
    if (c.len == 0)                  return 0.0f;
    if (absG <= c.table[0].g)        return c.table[0].factor;
    if (absG >= c.table[c.len-1].g)  return c.table[c.len-1].factor;

    for (uint8_t i = 1; i < c.len; i++) {
        if (absG <= c.table[i].g) {
            float span = c.table[i].g - c.table[i-1].g;
            if (span < 1e-6f) return c.table[i].factor;  // guard: duplicate G value
            float t = (absG - c.table[i-1].g) / span;
            return c.table[i-1].factor + t * (c.table[i].factor - c.table[i-1].factor);
        }
    }
    return 0.0f;  // unreachable with correct len/table state
}

float calApply(const AxisCal& c, float rawG) {
    float g = rawG - c.zeroOffset;
    if (c.len > 0) g *= (1.0f + calInterpolate(c, fabsf(g)));
    return g;
}

void calInsert(AxisCal& c, float g, float factor) {
    if (c.len < ACCEL_CAL_POINTS) {
        // Find the correct sorted position.
        uint8_t pos = c.len;
        for (uint8_t i = 0; i < c.len; i++) {
            if (g < c.table[i].g) { pos = i; break; }
        }
        // Shift entries right to open a slot.
        for (uint8_t i = c.len; i > pos; i--) {
            c.table[i] = c.table[i-1];
        }
        c.table[pos] = {g, factor};
        c.len++;
    } else {
        // Table full: overwrite the ring-buffer slot then re-sort in-place.
        // Ring eviction means we cycle through positions 0→7→0, replacing the
        // "oldest" entry rather than the nearest-G entry — same strategy as
        // PotatoMelt.  For 8 entries an insertion sort is negligible.
        c.table[c.evictPos] = {g, factor};
        c.evictPos = (c.evictPos + 1) % ACCEL_CAL_POINTS;

        for (uint8_t i = 1; i < c.len; i++) {
            CalPoint key = c.table[i];
            int8_t   j   = (int8_t)i - 1;
            while (j >= 0 && c.table[j].g > key.g) {
                c.table[j+1] = c.table[j];
                j--;
            }
            c.table[j+1] = key;
        }
    }
}
