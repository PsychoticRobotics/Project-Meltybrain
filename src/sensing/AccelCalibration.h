#pragma once

#include <Arduino.h>
#include "Vec3.h"

// ─── Configuration ────────────────────────────────────────────────────────────

static constexpr uint8_t  ACCEL_CAL_POINTS       = 8;     // max entries per table
static constexpr uint16_t ACCEL_CAL_ZERO_SAMPLES  = 200;  // readings averaged for zero-G
static constexpr uint16_t ACCEL_CAL_EEPROM_BASE   = 0;    // first EEPROM byte we use

// Increment applied to the working factor per stick-input tick in calibration mode.
// 0.005 = 0.5 % per tap; 100 taps covers the ±50 % range that handles real-world
// sensor variation.
static constexpr float    ACCEL_CAL_FACTOR_STEP   = 0.005f;

// EEPROM validity sentinels — change either byte to force a clean reset after
// a firmware update that alters the EEPROM layout.
static constexpr uint8_t  ACCEL_CAL_SENTINEL_A    = 0xAC;
static constexpr uint8_t  ACCEL_CAL_SENTINEL_B    = 0xC4;  // bumped: full gain tables for y and z

// ─── Data structures ──────────────────────────────────────────────────────────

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
 * Calibration data for one axis of one accelerometer. Six of these (3 axes ×
 * 2 sensors) are stored in EEPROM.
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

// ─── AccelCalibrationManager ──────────────────────────────────────────────────

/**
 * Runtime calibration for all three axes of both accelerometers.
 *
 * WHAT IT CORRECTS
 * ─────────────────
 * 1. Zero-G DC offset — the LIS331 at ±400 G range can have up to ±2.5 G of
 *    zero-offset error.  Captured once at rest and subtracted on every read.
 *
 * 2. Range-dependent gain nonlinearity — the sensor's sensitivity (G/LSB) is
 *    nominally flat but drifts slightly across the ±400 G range.  Up to
 *    ACCEL_CAL_POINTS operating points are captured during spinning; the manager
 *    linearly interpolates between them at runtime.
 *
 * WHAT IT DOESN'T CORRECT
 * ─────────────────────────
 * Cross-axis contamination and physical mounting misalignment.
 *
 * AXIS NOTE
 * ──────────
 * Every axis gets the same kind of correction (zero offset + gain table), but
 * HeadingEstimator only uses x (left-right, the separation axis), which feeds
 * the differential ω formula.
 *
 * HOW CALIBRATION IS APPLIED
 * ───────────────────────────
 *   corrected = (raw − zeroOffset) × (1 + interpolate(|raw − zeroOffset|))
 *
 * EEPROM USAGE
 * ─────────────
 * Starts at ACCEL_CAL_EEPROM_BASE.  Total footprint:
 *   2 sentinel bytes + 6 × sizeof(AxisCal) = 434 bytes.
 * Teensy 4.0 provides 1080 bytes of emulated EEPROM, so this fits.
 * Floats are written byte by byte with EEPROM.update() (unlike PotatoMelt,
 * which uses the single-byte EEPROM.write() on floats, silently corrupting them).
 *
 * CALIBRATION PROCEDURE (summary — controls in modes/CalibrationMode.h)
 * ─────────────────────────────────────────────────────────────────────────
 * Step 1  Zero-G capture — robot still, trigger captureZeroG() (also runs
 *         automatically at every boot; the EEPROM value is the fallback):
 *           Averages ACCEL_CAL_ZERO_SAMPLES reads per sensor, stores mean as
 *           zeroOffset.  Compensates for sensor DC bias and gravity component
 *           along each axis.
 *
 * Step 2  Per-RPM gain calibration — robot spinning at a stable RPM:
 *           a. Needs a reference for the true heading. The "drift °/s" readout
 *              came from the magnetometer, which is disabled, so for now
 *              this step has no signal and only Step 1 is useful.
 *              (With the magnetometer: if drift ≠ 0, the computed ω is wrong.)
 *           b. Tap sticks to nudge workingFactor up/down until drift ≈ 0.
 *           c. Trigger commitPoint() — records the current G reading and
 *              factor for every axis of both sensors at once.
 *           d. Repeat at up to ACCEL_CAL_POINTS different RPMs covering the
 *              full operating range.
 *
 * Step 3  Exit calibration mode — triggers save() to persist to EEPROM.
 */
class AccelCalibrationManager {
public:
    // ── Persistence ──────────────────────────────────────────────────────────

    /**
     * Load calibration from EEPROM.  Call once from setup().
     * If EEPROM is blank or the sentinel bytes don't match (firmware change),
     * resets to neutral defaults so the robot still runs.
     */
    void load();

    /** Write current calibration to EEPROM.  Call when exiting calibration mode. */
    void save(void (*idle)() = nullptr);   // idle() runs between byte writes

    // ── Runtime correction ────────────────────────────────────────────────────

    /**
     * Apply the full correction (zero offset + gain table) to every axis of
     * one raw reading. sensor: 0 = accel1, 1 = accel2.
     */
    Vec3 apply(uint8_t sensor, const Vec3& raw) const;

    // ── Calibration session API ───────────────────────────────────────────────

    /** Store the zero-G offsets for one sensor (mean raw reading at rest). */
    void captureZero(uint8_t sensor, const Vec3& mean);

    /**
     * The correction factor currently being tuned.
     * Adjusted interactively in calibration mode; committed with commitPoint().
     */
    float workingFactor() const          { return _workingFactor; }
    void  adjustFactor(float delta)      { _workingFactor += delta; }
    void  resetWorkingFactor()           { _workingFactor = 0.0f; }

    /**
     * Commit the current workingFactor to every table of both sensors.
     * Pass the raw (pre-calibration) readings from fetchRawXYZ1/2().
     * All tables receive the same factor; G values differ per axis so each table
     * builds its own piecewise curve independently.
     */
    void commitPoint(const Vec3& raw1, const Vec3& raw2);

    /** Clear every gain table (zero offsets are kept). */
    void clearAllTables();

    // ── Diagnostics ──────────────────────────────────────────────────────────

    /** Print every table to Serial. */
    void printTable() const;

private:
    static constexpr uint8_t X = 0, Y = 1, Z = 2;

    // [axis][sensor]. This order matches the EEPROM layout
    // (x S0, x S1, y S0, y S1, z S0, z S1), and save()/load() copy it whole.
    AxisCal _cal[3][2];
    float   _workingFactor = 0.0f;

    void reset();   // neutral defaults (RAM only)
};
