#include "Accelerometer.h"
#include "Config.h"
#include <Wire.h>

static constexpr uint8_t LIS331_WHO_AM_I    = 0x0F;
static constexpr uint8_t H3LIS331DL_ID      = 0x32;  // a missing chip reads 0xFF
static constexpr float   ACCEL_ZERO_MAX_G   = 5.0f;  // larger at-rest average = bad capture

bool Accelerometer::init(int addr, uint8_t* idOut) {
    base.setI2CAddr(addr);
    base.begin(LIS331::USE_I2C);
    // Check the chip actually answers before trusting its readings.
    uint8_t id = base.readReg(LIS331_WHO_AM_I);
    if (idOut) *idOut = id;
    if (id != H3LIS331DL_ID) {
        initialized = false;
        return false;
    }
    base.setFullScale(LIS331::HIGH_RANGE);   // ±400 g range
    base.setBDU(true);                       // never mix bytes from two samples
    base.setODR(LIS331::DR_1000HZ);
    uint8_t reg4 = base.readReg(CTRL_REG4);
    if ((reg4 & 0xB0) != 0xB0)
        Serial.printf("WARNING: accel 0x%02X CTRL_REG4=0x%02X (expected BDU + ±400 g bits 0xB0)\n",
                      addr, reg4);
    initialized = true;
    return true;
}

// Set per-axis offset (additive) and scale (multiplicative) for this accelerometer.
// Applied as: adjusted = (raw + offset) * scale
void Accelerometer::setAdjustment(Vec3d offset, Vec3d scale) {
    _offset = offset;
    _scale  = scale;
}

Vec3d Accelerometer::fetch() {
    // Physical axis convention (both sensors mounted identically):
    //   x → right  (positive = toward the right side of the robot)
    //   y → forward (positive = toward the front of the robot)
    //   z → up     (positive = away from the arena floor)
    int16_t x, y, z;
    base.readAxes(x, y, z);

    Vec3d raw{
        base.convertToG(400, x),  // right
        base.convertToG(400, y),  // forward
        base.convertToG(400, z)   // up
    };

    // Apply per-accelerometer offset then scale
    Vec3d adjusted{
        (raw.x() + _offset.x()) * _scale.x(),
        (raw.y() + _offset.y()) * _scale.y(),
        (raw.z() + _offset.z()) * _scale.z()
    };

    return adjusted;
}

// ─── AccelerometerManager ────────────────────────────────────────────────────

static void reportInit(const char* name, int addr, bool ok, uint8_t id) {
    if (ok) Serial.printf("%s found at 0x%02X\n", name, addr);
    else    Serial.printf("WARNING: %s NOT FOUND at 0x%02X (WHO_AM_I=0x%02X, expected 0x%02X)\n",
                          name, addr, id, H3LIS331DL_ID);
}

void AccelerometerManager::init(int addr1, int addr2) {
    uint8_t id1 = 0, id2 = 0;
    bool ok1 = accel1.init(addr1, &id1);
    bool ok2 = accel2.init(addr2, &id2);
    reportInit("Accelerometer 1", addr1, ok1, id1);
    reportInit("Accelerometer 2", addr2, ok2, id2);
    if (!ok1)
        Serial.println("WARNING: no accelerometer 1 — spin speed and heading are unavailable.");
    else if (!ok2)
        Serial.println("WARNING: running on accelerometer 1 alone (single-sensor fallback).");
}

void AccelerometerManager::init(int addr) {
    uint8_t id = 0;
    bool ok = accel1.init(addr, &id);
    reportInit("Accelerometer", addr, ok, id);
}

// Set per-accelerometer adjustments independently.
// offset: additive correction per axis  (e.g. bias zeroing)
// scale:  multiplicative correction per axis (e.g. sensitivity mismatch)
// Applied as: adjusted = (raw + offset) * scale
void AccelerometerManager::setAdjustments(
    Vec3d offset1, Vec3d scale1,
    Vec3d offset2, Vec3d scale2)
{
    accel1.setAdjustment(offset1, scale1);
    accel2.setAdjustment(offset2, scale2);
}

// Read sensors once and cache the result. Call at the start of each loop iteration.
// If a calibration manager is attached, each sensor's reading is corrected
// before averaging: the separation axis (x) gets the zero offset and gain
// table, y and z get the zero offset only.
void AccelerometerManager::refresh() {
    if (!accel1.initialized) return;

    _cache1 = accel1.fetch();
    _cache2 = accel2.initialized ? accel2.fetch() : _cache1;

    // Snapshot before runtime calibration (used when committing cal points).
    _raw1 = _cache1;
    _raw2 = _cache2;

    if (_cal) {
        // x (separation axis, left-right): full correction — zero offset + gain table.
        _cache1.x() = _cal->apply (0, (float)_cache1.x());
        _cache2.x() = _cal->apply (1, (float)_cache2.x());
        // y (forward axis) and z (up axis): zero offset only.
        _cache1.y() = _cal->applyY(0, (float)_cache1.y());
        _cache2.y() = _cal->applyY(1, (float)_cache2.y());
        _cache1.z() = _cal->applyZ(0, (float)_cache1.z());
        _cache2.z() = _cal->applyZ(1, (float)_cache2.z());
    }

    _cache = accel2.initialized ? (_cache1 + _cache2) * 0.5 : _cache1;
}

// Returns the averaged (or single-sensor) raw XYZ reading — call refresh() first.
Vec3d AccelerometerManager::fetchXYZ() {
    return _cache;
}


// Individual per-sensor raw readings — call refresh() first.
// Used by HeadingEstimator for the differential centre-of-rotation calculation.
// If only one accelerometer is fitted, both return the same value.
Vec3d AccelerometerManager::fetchXYZ1() { return _cache1; }
Vec3d AccelerometerManager::fetchXYZ2() { return _cache2; }

// Blocking zero-G capture (~400 ms).
// Reads ACCEL_CAL_ZERO_SAMPLES raw samples directly from each sensor (bypassing
// the cached / calibrated path so the capture is self-consistent), averages them,
// and stores the result via the attached calibration manager.
// The robot MUST be stationary during this call.
bool AccelerometerManager::captureZeroG(void (*idle)()) {
    if (!accel1.initialized || !_cal) return false;

    Serial.println("[AccelCal] Capturing zero-G — keep robot still for ~400 ms...");

    // Accumulate raw readings for both axes on both sensors.
    // Reading directly from sensor objects (not cached path) so the offsets are
    // measured in the same raw space that apply() / applyY() operate on.
    float sumX0 = 0.0f, sumX1 = 0.0f;
    float sumY0 = 0.0f, sumY1 = 0.0f;
    float sumZ0 = 0.0f, sumZ1 = 0.0f;
    bool dual = accel2.initialized;

    for (uint16_t i = 0; i < ACCEL_CAL_ZERO_SAMPLES; i++) {
        Vec3d r0 = accel1.fetch();
        Vec3d r1 = dual ? accel2.fetch() : r0;
        sumX0 += (float)r0.x();  sumX1 += (float)r1.x();
        sumY0 += (float)r0.y();  sumY1 += (float)r1.y();
        sumZ0 += (float)r0.z();  sumZ1 += (float)r1.z();
        // ~2 ms per sample → 200 samples ≈ 400 ms total. Run the idle hook
        // while waiting so the caller can keep the motors serviced.
        uint32_t t0 = micros();
        while (micros() - t0 < 2000) {
            if (idle) idle();
        }
    }

    float n = (float)ACCEL_CAL_ZERO_SAMPLES;

    // Reject a capture that can't be a robot at rest (a hard knock or a
    // misbehaving sensor) and keep the offsets that were loaded from EEPROM.
    float means[6] = { sumX0/n, sumY0/n, sumZ0/n, sumX1/n, sumY1/n, sumZ1/n };
    for (float m : means) {
        if (fabsf(m) > ACCEL_ZERO_MAX_G) {
            Serial.printf("[AccelCal] Zero-G REJECTED (an axis averaged %+.1f g) — keeping saved offsets.\n", m);
            return false;
        }
    }

    _cal->captureZero (0, sumX0 / n);
    _cal->captureZero (1, dual ? sumX1 / n : sumX0 / n);
    _cal->captureZeroY(0, sumY0 / n);
    _cal->captureZeroY(1, dual ? sumY1 / n : sumY0 / n);
    _cal->captureZeroZ(0, sumZ0 / n);
    _cal->captureZeroZ(1, dual ? sumZ1 / n : sumZ0 / n);

    Serial.println("[AccelCal] Zero-G capture complete.");
    return true;
}

