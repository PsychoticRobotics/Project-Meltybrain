#ifndef MELTYBRAIN_CALIBRATION_MODE_H
#define MELTYBRAIN_CALIBRATION_MODE_H

#include <stdint.h>

class AccelerometerManager;
class AccelCalibrationManager;
class HeadingEstimator;

// Accelerometer calibration mode, driven from the transmitter.
//
// Enter: hold CH9 (channels[8]) above 1700 µs for 2 s while the throttle
//        (CH3) is below 1100 µs. The drive loop doesn't run while it's active,
//        so the robot stays still.
//
// While active (thresholds in µs, RC_MID = 1500; 1700 / 1300 / 1100 are
// STICK_HIGH_US / STICK_LOW_US / THROTTLE_LOW_US in Config.h):
//   CH1 > 1700 / < 1300   → nudge the working gain factor up / down
//   CH2 < 1200, held 2 s  → zero-G capture (robot must be still)
//   CH9 > 1700, held 2 s  → commit the current point to the gain tables
//   CH9 > 1700, held 4 s  → clear all gain tables (zero offsets kept)
//   CH9 < 1300, held 2 s  → exit and save to EEPROM
//
// Note: CH9 is still high right after entry, so keep holding it and the
// commit (2 s) and clear (4 s) timers start. Release it after entering.
class CalibrationMode {
public:
    // idle() is called during the slow steps (zero-G capture, EEPROM save)
    // so the caller can keep the motors serviced.
    CalibrationMode(AccelerometerManager& accel,
                    AccelCalibrationManager& cal,
                    HeadingEstimator& estimator,
                    void (*idle)() = nullptr);

    // Watches for the entry gesture. Returns true on the loop it enters.
    bool checkEntry(const uint16_t* ch);

    // One tick while active. Leaves the mode (and saves) on the exit gesture.
    void update(const uint16_t* ch);

    bool active() const { return _active; }

private:
    AccelerometerManager*    _accel;
    AccelCalibrationManager* _cal;
    HeadingEstimator*        _estimator;
    void                   (*_idle)();

    bool     _active           = false;
    uint32_t _entryStartMs     = 0;  // when the entry gesture started
    uint32_t _saveStartMs      = 0;  // when the commit/clear gesture started
    uint32_t _exitStartMs      = 0;  // when the exit gesture started
    uint32_t _zeroStartMs      = 0;  // when the zero-G gesture started
    uint32_t _lastPrintMs      = 0;
    uint32_t _lastFactorTickMs = 0;
};

#endif // MELTYBRAIN_CALIBRATION_MODE_H
