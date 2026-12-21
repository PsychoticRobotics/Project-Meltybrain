#ifndef MELTYBRAIN_ACCELEROMETER_H
#define MELTYBRAIN_ACCELEROMETER_H

#include <LIS331.h>
// LIS331.h defines STATUS_REG as a macro — undef it before any other header
// can try to declare a variable with the same name (e.g. SparkFun MMC5983MA).
#ifdef STATUS_REG
#undef STATUS_REG
#endif
#include "AccelCalibration.h"
#include "Config.h"
#include "Vec3.h"

class Accelerometer {
public:
    bool initialized = false;   // configured and answering

    // Configures the chip. False if it doesn't answer or isn't an H3LIS331DL.
    bool init(int addr, uint8_t* idOut = nullptr);
    bool fetch(Vec3& out);      // one I2C read, in g. False if the read failed.
    // False if the chip's settings no longer match what init() wrote (it was
    // reset, e.g. by a power glitch). A failed read counts as "still OK"; the
    // read path catches chips that stop answering.
    bool configOk();

    int      addr        = 0;
    uint8_t  fails       = 0;   // consecutive failed reads
    uint32_t lastTryMs   = 0;   // last re-init attempt while not answering
    uint32_t lastCheckMs = 0;   // last settings check while healthy

private:
    LIS331  base;
    uint8_t _reg1 = 0, _reg4 = 0;   // CTRL_REG1 / CTRL_REG4 as init() left them
};

class AccelerometerManager {
public:
    void init(int addr1, int addr2);

    /**
     * Attach a runtime calibration manager.  Once attached, refresh() applies
     * its corrections to each sensor's reading.
     * Call from setup() after accelCal.load().
     */
    void attachCalibration(AccelCalibrationManager* cal) { _cal = cal; }

    /**
     * Call every loop. Reads both sensors only when the chips can have a new
     * sample (they make one per ms); otherwise keeps the cached readings.
     *
     * A sensor that fails ACCEL_FAILS_TO_DROP reads in a row is dropped
     * (isAccel1/2() turns false) and retried every 100 ms. Healthy sensors
     * have their settings checked every 250 ms and are reconfigured if the
     * chip was reset. A failed read keeps the last good reading.
     */
    void refresh(uint32_t now_us);

    /** True if the last refresh() call read at least one new sample. */
    bool fresh() const { return _fresh; }

    /** Sensor health, updated by refresh(). */
    bool isDual()   const { return isAccel1() && isAccel2(); }
    bool isAccel1() const { return _accel[0].initialized; }
    bool isAccel2() const { return _accel[1].initialized; }

    // ── Per-sensor readings (cached by refresh()) ─────────────────────────
    // fetchXYZ1/2: calibration applied (use these in the estimator).
    // fetchRawXYZ1/2: before runtime calibration (use when committing cal points).
    // A sensor that isn't answering keeps its last good reading (zero if it
    // never answered).
    Vec3 fetchXYZ1()    const { return _cache[0]; }
    Vec3 fetchXYZ2()    const { return _cache[1]; }
    Vec3 fetchRawXYZ1() const { return _raw[0]; }
    Vec3 fetchRawXYZ2() const { return _raw[1]; }

    /**
     * Zero-G offset capture (blocking, ~400 ms). Runs at every boot.
     * Averages ACCEL_CAL_ZERO_SAMPLES raw samples of all three axes on each
     * answering sensor and stores them as its zero offsets via the calibration
     * manager. A sensor is skipped (its saved offsets kept) if it isn't
     * answering, if fewer than half its reads succeed, or if any axis averages
     * more than ACCEL_ZERO_MAX_G. Returns true if at least one sensor stored.
     * The robot MUST be completely stationary during this call.
     * The calibration manager must already be attached (attachCalibration).
     */
    bool captureZeroG(void (*idle)() = nullptr);   // idle() runs while it waits between samples

private:
    bool readSensor(uint8_t i);   // one read + calibration; tracks failures
    void maintain();              // at most one retry or settings check

    Accelerometer _accel[2];
    AccelCalibrationManager* _cal = nullptr;  // null = no calibration

    uint32_t _lastReadUs = 0;
    bool     _haveRead   = false;  // false until the first read
    bool     _fresh      = false;
    uint8_t  _maintNext  = 0;      // which sensor maintain() looks at first

    Vec3 _cache[2];  // readings with calibration applied
    Vec3 _raw[2];    // readings before runtime calibration
};

#endif //MELTYBRAIN_ACCELEROMETER_H
