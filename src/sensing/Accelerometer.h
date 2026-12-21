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
    bool initialized = false;

    bool init(int addr, uint8_t* idOut = nullptr);  // false if the chip doesn't answer
    Vec3 fetch();                                   // one I2C read, in g
private:
    LIS331 base;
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
     */
    void refresh(uint32_t now_us);

    /** True if the last refresh() call read new samples. */
    bool fresh() const { return _fresh; }

    /** True when both accelerometers are present and initialised. */
    bool isDual()   const { return accel1.initialized && accel2.initialized; }
    bool isAccel1() const { return accel1.initialized; }
    bool isAccel2() const { return accel2.initialized; }

    // ── Per-sensor readings (cached by refresh()) ─────────────────────────
    // fetchXYZ1/2: calibration applied (use these in the estimator).
    // fetchRawXYZ1/2: before runtime calibration (use when committing cal points).
    // If only one sensor is fitted, sensor-2 variants mirror sensor 1.
    Vec3 fetchXYZ1()    const { return _cache1; }
    Vec3 fetchXYZ2()    const { return _cache2; }
    Vec3 fetchRawXYZ1() const { return _raw1; }
    Vec3 fetchRawXYZ2() const { return _raw2; }

    /**
     * Zero-G offset capture (blocking, ~400 ms). Runs at every boot.
     * Averages ACCEL_CAL_ZERO_SAMPLES raw samples of all three axes on each
     * sensor and stores them as the zero offsets via the calibration manager.
     * If any axis averages more than ACCEL_ZERO_MAX_G the capture is rejected
     * and the offsets loaded from EEPROM are kept. Returns true if stored.
     * The robot MUST be completely stationary during this call.
     * The calibration manager must already be attached (attachCalibration).
     */
    bool captureZeroG(void (*idle)() = nullptr);   // idle() runs while it waits between samples

private:
    Accelerometer accel1;
    Accelerometer accel2;

    AccelCalibrationManager* _cal = nullptr;  // null = no calibration

    uint32_t _lastReadUs = 0;
    bool     _haveRead   = false;  // false until the first read
    bool     _fresh      = false;

    Vec3 _cache1;  // accel1 reading (calibration applied)
    Vec3 _cache2;  // accel2 reading (mirrors _cache1 if not fitted)
    Vec3 _raw1;    // accel1 before runtime calibration
    Vec3 _raw2;    // accel2 before runtime calibration
};

#endif //MELTYBRAIN_ACCELEROMETER_H
