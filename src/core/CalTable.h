#ifndef MELTYBRAIN_CAL_TABLE_H
#define MELTYBRAIN_CAL_TABLE_H

// Accelerometer calibration table maths, in plain C++ (no Arduino) so it can
// be unit-tested on a PC — see test/. AccelCalibrationManager stores six of
// these tables and saves them to EEPROM.

#include <stdint.h>

static constexpr uint8_t ACCEL_CAL_POINTS = 8;   // max entries per table

/**
 * One entry in the piecewise-linear correction table.
 *
 * The correction is applied as:
 *   corrected_G = (raw_G − zeroOffset) × (1 + interpolated_factor)
 *
 * A factor of 0 means no correction.  A factor of +0.05 scales the reading up
 * by 5 %.  The table is kept sorted ascending by .g so interpolation is O(n).
 */
struct CalPoint {
    float g;       // G magnitude at which this entry was captured (always ≥ 0)
    float factor;  // fractional gain correction: 0 = identity, ±0.1 = ±10 %
};

/**
 * Calibration data for one axis of one accelerometer.
 *
 * sizeof(AxisCal) on Teensy 4.0 (ARM, 4-byte float alignment):
 *   float zeroOffset    =  4 bytes
 *   CalPoint table[8]   = 64 bytes  (8 × 2 floats)
 *   uint8_t len         =  1 byte
 *   uint8_t evictPos    =  1 byte
 *   2 bytes padding to next 4-byte boundary
 *   Total               = 72 bytes
 */
struct AxisCal {
    float    zeroOffset;                  // DC bias at rest, subtracted before any scaling
    CalPoint table[ACCEL_CAL_POINTS];     // sorted ascending by .g
    uint8_t  len;                         // active entries (0 … ACCEL_CAL_POINTS)
    uint8_t  evictPos;                    // ring-buffer pointer for when the table is full
};
// Saved calibrations are read back byte for byte, so a size change would
// scramble them. If this fires, bump ACCEL_CAL_SENTINEL_B and fix the number.
static_assert(sizeof(AxisCal) == 72, "AxisCal size changed — bump ACCEL_CAL_SENTINEL_B");

// Gain factor at |g|: linear between the surrounding entries, the end
// entry's factor beyond either end, 0 for an empty table.
float calInterpolate(const AxisCal& c, float absG);

// (raw − zeroOffset) × (1 + factor at |raw − zeroOffset|).
float calApply(const AxisCal& c, float rawG);

// Add an entry, keeping the table sorted by g. When full, overwrites the
// oldest entry (ring order) and re-sorts.
void calInsert(AxisCal& c, float g, float factor);

#endif // MELTYBRAIN_CAL_TABLE_H
