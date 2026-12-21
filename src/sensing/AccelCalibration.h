#pragma once

#include <Arduino.h>
#include "Vec3.h"
#include "CalTable.h"

// ─── Configuration ────────────────────────────────────────────────────────────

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

// Table types (CalPoint, AxisCal) and their maths live in core/CalTable.h.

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
