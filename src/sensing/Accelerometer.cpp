#include "Accelerometer.h"
#include "Config.h"
#include <Wire.h>

static constexpr uint8_t  LIS331_WHO_AM_I    = 0x0F;
static constexpr uint8_t  H3LIS331DL_ID      = 0x32;  // a missing chip reads 0xFF
static constexpr float    ACCEL_ZERO_MAX_G   = 5.0f;  // larger at-rest average = bad capture

// The chips make a new sample every ~1000 µs, timed by their own oscillator,
// which can run a few percent fast or slow. Reading every 900 µs picks up
// each new sample without spending ~0.5 ms of I2C on a repeat read every loop.
static constexpr uint32_t ACCEL_READ_PERIOD_US = 900;

// Health tracking (see AccelerometerManager::refresh).
static constexpr uint8_t  ACCEL_FAILS_TO_DROP  = 5;    // failed reads in a row (~5 ms)
static constexpr uint32_t ACCEL_RETRY_MS       = 100;  // re-init a dropped sensor this often
static constexpr uint32_t ACCEL_CHECK_MS       = 250;  // check a healthy sensor's settings this often

// ─── Accelerometer ───────────────────────────────────────────────────────────

bool Accelerometer::init(int address, uint8_t* idOut) {
    addr        = address;
    initialized = false;
    if (idOut) *idOut = 0xFF;

    // Cheap presence check first (one address byte), so retrying a missing
    // chip every ACCEL_RETRY_MS costs almost nothing.
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) return false;

    base.setI2CAddr(addr);
    base.begin(LIS331::USE_I2C);
    uint8_t id = base.readReg(LIS331_WHO_AM_I);
    if (idOut) *idOut = id;
    if (id != H3LIS331DL_ID) return false;

    base.setFullScale(LIS331::HIGH_RANGE);   // ±400 g range
    base.setBDU(true);                       // never mix bytes from two samples
    base.setODR(LIS331::DR_1000HZ);
    _reg1 = base.readReg(CTRL_REG1);
    _reg4 = base.readReg(CTRL_REG4);
    if ((_reg4 & 0xB0) != 0xB0)
        Serial.printf("WARNING: accel 0x%02X CTRL_REG4=0x%02X (expected BDU + ±400 g bits 0xB0)\n",
                      addr, _reg4);
    fails       = 0;
    initialized = true;
    return true;
}

bool Accelerometer::fetch(Vec3& out) {
    // Physical axis convention (both sensors mounted identically):
    //   x → right  (positive = toward the right side of the robot)
    //   y → forward (positive = toward the front of the robot)
    //   z → up     (positive = away from the arena floor)
    int16_t x, y, z;
    if (!base.readAxes(x, y, z)) return false;
    out = { base.convertToG(400, x), base.convertToG(400, y), base.convertToG(400, z) };
    return true;
}

bool Accelerometer::configOk() {
    uint8_t r1, r4;
    if (!base.LIS331_read(CTRL_REG1, &r1, 1) || !base.LIS331_read(CTRL_REG4, &r4, 1))
        return true;
    return r1 == _reg1 && r4 == _reg4;
}

// ─── AccelerometerManager ────────────────────────────────────────────────────

static void reportInit(const char* name, int addr, bool ok, uint8_t id) {
    if (ok) Serial.printf("%s found at 0x%02X\n", name, addr);
    else    Serial.printf("WARNING: %s NOT FOUND at 0x%02X (WHO_AM_I=0x%02X, expected 0x%02X)\n",
                          name, addr, id, H3LIS331DL_ID);
}

void AccelerometerManager::init(int addr1, int addr2) {
    uint8_t id1 = 0, id2 = 0;
    bool ok1 = _accel[0].init(addr1, &id1);
    bool ok2 = _accel[1].init(addr2, &id2);
    reportInit("Accelerometer 1", addr1, ok1, id1);
    reportInit("Accelerometer 2", addr2, ok2, id2);
    if (!ok1 && !ok2)
        Serial.println("WARNING: no accelerometers — spin speed and heading are unavailable.");
    else if (!ok1 || !ok2)
        Serial.printf("WARNING: running on accelerometer %d alone (single-sensor fallback).\n",
                      ok1 ? 1 : 2);
}

bool AccelerometerManager::readSensor(uint8_t i) {
    Accelerometer& a = _accel[i];
    if (!a.initialized) return false;

    Vec3 r;
    if (a.fetch(r)) {
        a.fails   = 0;
        _raw[i]   = r;
        _cache[i] = _cal ? _cal->apply(i, r) : r;
        return true;
    }
    if (++a.fails >= ACCEL_FAILS_TO_DROP) {
        a.initialized = false;
        a.lastTryMs   = millis();
        Serial.printf("WARNING: accelerometer %d stopped answering — dropped, retrying every %lu ms.\n",
                      i + 1, (unsigned long)ACCEL_RETRY_MS);
    }
    return false;
}

void AccelerometerManager::maintain() {
    uint32_t ms = millis();
    for (uint8_t k = 0; k < 2; k++) {
        uint8_t i = (_maintNext + k) & 1;
        Accelerometer& a = _accel[i];
        if (!a.initialized) {
            if (ms - a.lastTryMs < ACCEL_RETRY_MS) continue;
            a.lastTryMs = ms;
            if (a.init(a.addr)) Serial.printf("[Accel] accelerometer %d is answering again.\n", i + 1);
        } else {
            if (ms - a.lastCheckMs < ACCEL_CHECK_MS) continue;
            a.lastCheckMs = ms;
            if (!a.configOk()) {
                Serial.printf("WARNING: accelerometer %d lost its settings (chip reset?) — reconfiguring.\n", i + 1);
                a.init(a.addr);
            }
        }
        _maintNext = i ^ 1;   // look at the other sensor first next time
        return;               // one I2C action per call
    }
}

// Read both sensors if a new sample can be ready; otherwise use the spare
// loop for at most one health action, so it never adds to a read loop.
void AccelerometerManager::refresh(uint32_t now_us) {
    _fresh = false;
    if (_haveRead && now_us - _lastReadUs < ACCEL_READ_PERIOD_US) {
        maintain();
        return;
    }
    _lastReadUs = now_us;
    _haveRead   = true;

    bool got1 = readSensor(0);
    bool got2 = readSensor(1);
    _fresh = got1 || got2;
}

// Blocking zero-G capture (~400 ms) — see Accelerometer.h.
bool AccelerometerManager::captureZeroG(void (*idle)()) {
    if (!_cal || (!isAccel1() && !isAccel2())) return false;

    Serial.println("[AccelCal] Capturing zero-G — keep robot still for ~400 ms...");

    // Read directly from the sensors (not the cached, calibrated path) so the
    // offsets are measured in the same raw space that apply() works in.
    Vec3     sum[2];
    uint16_t good[2] = {0, 0};
    for (uint16_t n = 0; n < ACCEL_CAL_ZERO_SAMPLES; n++) {
        for (uint8_t i = 0; i < 2; i++) {
            Vec3 r;
            if (_accel[i].initialized && _accel[i].fetch(r)) {
                sum[i] = sum[i] + r;
                good[i]++;
            }
        }
        // ~2 ms per sample → 200 samples ≈ 400 ms total. Run the idle hook
        // while waiting so the caller can keep the motors serviced.
        uint32_t t0 = micros();
        while (micros() - t0 < 2000) {
            if (idle) idle();
        }
    }

    bool stored = false;
    for (uint8_t i = 0; i < 2; i++) {
        if (!_accel[i].initialized) continue;
        if (good[i] < ACCEL_CAL_ZERO_SAMPLES / 2) {
            Serial.printf("[AccelCal] Zero-G S%u REJECTED (only %u of %u reads worked) — keeping saved offsets.\n",
                          i, good[i], ACCEL_CAL_ZERO_SAMPLES);
            continue;
        }
        Vec3 mean = sum[i] * (1.0f / good[i]);
        // Reject a capture that can't be a robot at rest (a hard knock or a
        // misbehaving sensor) and keep the offsets that were loaded from EEPROM.
        float worst = fmaxf(fabsf(mean.x), fmaxf(fabsf(mean.y), fabsf(mean.z)));
        if (worst > ACCEL_ZERO_MAX_G) {
            Serial.printf("[AccelCal] Zero-G S%u REJECTED (an axis averaged %.1f g) — keeping saved offsets.\n",
                          i, worst);
            continue;
        }
        _cal->captureZero(i, mean);
        stored = true;
    }

    if (stored) Serial.println("[AccelCal] Zero-G capture complete.");
    return stored;
}
