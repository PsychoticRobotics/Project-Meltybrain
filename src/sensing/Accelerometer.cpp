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

Vec3 Accelerometer::fetch() {
    // Physical axis convention (both sensors mounted identically):
    //   x → right  (positive = toward the right side of the robot)
    //   y → forward (positive = toward the front of the robot)
    //   z → up     (positive = away from the arena floor)
    int16_t x, y, z;
    base.readAxes(x, y, z);
    return { base.convertToG(400, x), base.convertToG(400, y), base.convertToG(400, z) };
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

// The chips make a new sample every ~1000 µs, timed by their own oscillator,
// which can run a few percent fast or slow. Reading every 900 µs picks up
// each new sample without spending ~0.5 ms of I2C on a repeat read every loop.
static constexpr uint32_t ACCEL_READ_PERIOD_US = 900;

// Read both sensors (if a new sample can be ready) and cache the result. If a
// calibration manager is attached, each reading gets its zero offsets and
// gain tables applied.
void AccelerometerManager::refresh(uint32_t now_us) {
    _fresh = false;
    if (!accel1.initialized) return;
    if (_haveRead && now_us - _lastReadUs < ACCEL_READ_PERIOD_US) return;
    _lastReadUs = now_us;
    _haveRead   = true;
    _fresh      = true;

    _raw1 = accel1.fetch();
    _raw2 = accel2.initialized ? accel2.fetch() : _raw1;

    _cache1 = _cal ? _cal->apply(0, _raw1) : _raw1;
    _cache2 = _cal ? _cal->apply(1, _raw2) : _raw2;
}

// Blocking zero-G capture (~400 ms) — see Accelerometer.h.
bool AccelerometerManager::captureZeroG(void (*idle)()) {
    if (!accel1.initialized || !_cal) return false;

    Serial.println("[AccelCal] Capturing zero-G — keep robot still for ~400 ms...");

    // Read directly from the sensors (not the cached, calibrated path) so the
    // offsets are measured in the same raw space that apply() works in.
    // Without a second sensor, sensor 2 gets sensor 1's readings.
    bool dual = accel2.initialized;
    Vec3 sum1, sum2;
    for (uint16_t i = 0; i < ACCEL_CAL_ZERO_SAMPLES; i++) {
        Vec3 r1 = accel1.fetch();
        Vec3 r2 = dual ? accel2.fetch() : r1;
        sum1 = sum1 + r1;
        sum2 = sum2 + r2;
        // ~2 ms per sample → 200 samples ≈ 400 ms total. Run the idle hook
        // while waiting so the caller can keep the motors serviced.
        uint32_t t0 = micros();
        while (micros() - t0 < 2000) {
            if (idle) idle();
        }
    }
    Vec3 mean1 = sum1 * (1.0f / ACCEL_CAL_ZERO_SAMPLES);
    Vec3 mean2 = sum2 * (1.0f / ACCEL_CAL_ZERO_SAMPLES);

    // Reject a capture that can't be a robot at rest (a hard knock or a
    // misbehaving sensor) and keep the offsets that were loaded from EEPROM.
    const float means[6] = { mean1.x, mean1.y, mean1.z, mean2.x, mean2.y, mean2.z };
    for (float m : means) {
        if (fabsf(m) > ACCEL_ZERO_MAX_G) {
            Serial.printf("[AccelCal] Zero-G REJECTED (an axis averaged %+.1f g) — keeping saved offsets.\n", m);
            return false;
        }
    }

    _cal->captureZero(0, mean1);
    _cal->captureZero(1, mean2);

    Serial.println("[AccelCal] Zero-G capture complete.");
    return true;
}

