#include "CalibrationMode.h"
#include "Accelerometer.h"
#include "AccelCalibration.h"
#include "HeadingEstimator.h"
#include "Config.h"
#include <Arduino.h>

// Channels: CAL_ENTRY_CH (CH9) enters / commits / clears / exits,
// STICK_X_CH (CH1) adjusts the working factor, STICK_Y_CH (CH2) pulled back
// triggers zero-G capture. Thresholds and channel numbers are in Config.h.
static constexpr uint16_t ZERO_STICK_MAX_US = 1200;  // CH2 "pulled back" for zero-G
static constexpr uint32_t HOLD_MS           = 2000;  // enter / zero-G / commit / exit
static constexpr uint32_t CLEAR_HOLD_MS     = 4000;  // clear tables
static constexpr uint32_t FACTOR_TICK_MS    =   80;  // working-factor nudge rate
static constexpr uint32_t PRINT_MS          =  500;  // status print interval

CalibrationMode::CalibrationMode(AccelerometerManager& accel,
                                 AccelCalibrationManager& cal,
                                 HeadingEstimator& estimator,
                                 void (*idle)())
    : _accel(&accel), _cal(&cal), _estimator(&estimator), _idle(idle) {}

bool CalibrationMode::checkEntry(const uint16_t* ch) {
    if (_active) return false;

    if (ch[CAL_ENTRY_CH] > STICK_HIGH_US && ch[THROTTLE_CH] < THROTTLE_LOW_US) {
        if (_entryStartMs == 0) _entryStartMs = millis();
        if (millis() - _entryStartMs >= HOLD_MS) {
            _active       = true;
            _entryStartMs = 0;
            _saveStartMs  = 0;
            _exitStartMs  = 0;
            _zeroStartMs  = 0;
            _lastPrintMs  = 0;
            _cal->resetWorkingFactor();
            Serial.println("[AccelCal] *** Calibration mode entered. ***");
            _cal->printTable();
            return true;
        }
    } else {
        _entryStartMs = 0;
    }
    return false;
}

// Uses start timestamps so hold durations are accurate regardless of loop speed.
void CalibrationMode::update(const uint16_t* ch) {
    uint32_t now = millis();

    // ── Working-factor adjustment ─────────────────────────────────────────────
    // Rate-limited to ~12 taps/s so one full deflection changes the factor by
    // ~0.06 per second — fast enough to tune but not so fast it overshoots.
    if (now - _lastFactorTickMs >= FACTOR_TICK_MS) {
        if      (ch[STICK_X_CH] > STICK_HIGH_US) _cal->adjustFactor(+ACCEL_CAL_FACTOR_STEP);
        else if (ch[STICK_X_CH] < STICK_LOW_US)  _cal->adjustFactor(-ACCEL_CAL_FACTOR_STEP);
        _lastFactorTickMs = now;
    }

    // ── Zero-G capture: CH2 back, held 2 s ───────────────────────────────────
    if (ch[STICK_Y_CH] < ZERO_STICK_MAX_US) {
        if (_zeroStartMs == 0)             _zeroStartMs = now;
        if (now - _zeroStartMs >= HOLD_MS) {
            _accel->captureZeroG(_idle); // ~400 ms, robot must be stationary; motors stay serviced
            _cal->resetWorkingFactor();
            _zeroStartMs = UINT32_MAX;   // prevent re-trigger until stick released
        }
    } else {
        _zeroStartMs = 0;
    }

    // ── Commit / clear: CAL_ENTRY_CH held high ───────────────────────────────
    if (ch[CAL_ENTRY_CH] > STICK_HIGH_US) {
        _exitStartMs = 0;  // can't exit while holding high
        if (_saveStartMs == 0) _saveStartMs = now;
        uint32_t held = now - _saveStartMs;

        if (held >= CLEAR_HOLD_MS && _saveStartMs != UINT32_MAX) {
            // 4-second hold → clear all correction tables.
            _cal->clearAllTables();
            _cal->resetWorkingFactor();
            _saveStartMs = UINT32_MAX;   // prevent re-trigger until released
            Serial.println("[CalMode] Tables cleared — zero offsets preserved.");
        } else if (held >= HOLD_MS && _saveStartMs != UINT32_MAX) {
            // 2-second hold → commit current G readings + workingFactor.
            _cal->commitPoint(_accel->fetchRawXYZ1(), _accel->fetchRawXYZ2());
            _cal->resetWorkingFactor();
            _saveStartMs = UINT32_MAX;   // prevent re-trigger at 4 s
        }
    } else {
        _saveStartMs = 0;
    }

    // ── Exit: CAL_ENTRY_CH held low 2 s ──────────────────────────────────────
    if (ch[CAL_ENTRY_CH] < STICK_LOW_US) {
        if (_exitStartMs == 0) _exitStartMs = now;
        if (now - _exitStartMs >= HOLD_MS) {
            _active = false;
            _cal->save(_idle);
            Serial.println("[AccelCal] *** Calibration mode exited — saved to EEPROM. ***");
            _exitStartMs = 0;
            return;
        }
    } else if (ch[CAL_ENTRY_CH] <= STICK_HIGH_US) {
        _exitStartMs = 0;
    }

    // ── Periodic status print (every 500 ms) ─────────────────────────────────
    if (now - _lastPrintMs >= PRINT_MS) {
        _lastPrintMs = now;

        // Drift rate: measures how fast the integrated angle diverges from the
        // magnetometer heading.  This is the calibration signal — drive it to ≈0.
        //   drift > 0 → ω is over-estimated → reduce workingFactor (← stick left)
        //   drift < 0 → ω is under-estimated → increase workingFactor (→ stick right)
        // ACCEL-ONLY: drift needs the magnetometer, so it always reads 0 now.
        float driftDegPerSec = 0.0f;
        // if (mag.isAngleValid()) {
        //     static float    prevMagAngle = 0.0f;
        //     static float    prevEstAngle = 0.0f;
        //     static uint32_t prevPrintMs  = 0;
        //     float dt = (now - prevPrintMs) * 0.001f;
        //     if (dt > 0.1f && prevPrintMs != 0) {
        //         float magDelta = mag.getAngle(micros()) - prevMagAngle;
        //         float estDelta = _estimator->getAngle() - prevEstAngle;
        //         // Wrap both deltas to [-π, π] to handle wrap-around at 0/2π.
        //         auto wrap = [](float a) {
        //             while (a >  PI) a -= 2*PI;
        //             while (a < -PI) a += 2*PI;
        //             return a;
        //         };
        //         driftDegPerSec = wrap(estDelta - magDelta) * (180.0f / PI) / dt;
        //     }
        //     prevMagAngle = mag.getAngle(micros());
        //     prevEstAngle = _estimator->getAngle();
        //     prevPrintMs  = now;
        // }

        (void)driftDegPerSec;  // only set by the magnetometer block above, so not printed
        Serial.printf("[CalMode] factor=%+.4f  ω=%.1frad/s  G0=%+.2fg  G1=%+.2fg\n",
                      _cal->workingFactor(),
                      _estimator->getOmega(),
                      _accel->fetchXYZ1().x,
                      _accel->fetchXYZ2().x);
        Serial.println("  [←→]=factor  [CH2 back 2s]=zero-G  [CH9 high 2s]=commit  [CH9 high 4s]=clear  [CH9 low 2s]=exit+save");
    }
}
