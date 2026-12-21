#include "CalibrationMode.h"
#include "Accelerometer.h"
#include "AccelCalibration.h"
#include "HeadingEstimator.h"
#include <Arduino.h>

// RC channel assignments (0-based indices) — adjust to match your transmitter.
static constexpr uint8_t CAL_ENTRY_CH  = 8;   // CH9: enter / commit / clear / exit
static constexpr uint8_t CAL_FACTOR_CH = 0;   // CH1: left/right adjusts the working factor
static constexpr uint8_t CAL_ZERO_CH   = 1;   // CH2: pull low + hold 2 s → zero-G capture
static constexpr uint8_t THROTTLE_CH   = 2;   // CH3: must be low to enter

CalibrationMode::CalibrationMode(AccelerometerManager& accel,
                                 AccelCalibrationManager& cal,
                                 HeadingEstimator& estimator,
                                 void (*idle)())
    : _accel(&accel), _cal(&cal), _estimator(&estimator), _idle(idle) {}

bool CalibrationMode::checkEntry(const uint16_t* ch) {
    if (_active) return false;

    if (ch[CAL_ENTRY_CH] > 1700 && ch[THROTTLE_CH] < 1100) {
        if (_entryStartMs == 0) _entryStartMs = millis();
        if (millis() - _entryStartMs >= 2000) {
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
    if (now - _lastFactorTickMs >= 80) {
        if      (ch[CAL_FACTOR_CH] > 1700) _cal->adjustFactor(+ACCEL_CAL_FACTOR_STEP);
        else if (ch[CAL_FACTOR_CH] < 1300) _cal->adjustFactor(-ACCEL_CAL_FACTOR_STEP);
        _lastFactorTickMs = now;
    }

    // ── Zero-G capture: CH2 back, held 2 s ───────────────────────────────────
    if (ch[CAL_ZERO_CH] < 1200) {
        if (_zeroStartMs == 0)          _zeroStartMs = now;
        if (now - _zeroStartMs >= 2000) {
            _accel->captureZeroG(_idle); // ~400 ms, robot must be stationary; motors stay serviced
            _cal->resetWorkingFactor();
            _zeroStartMs = UINT32_MAX;   // prevent re-trigger until stick released
        }
    } else {
        _zeroStartMs = 0;
    }

    // ── Commit / clear: CAL_ENTRY_CH held high ───────────────────────────────
    if (ch[CAL_ENTRY_CH] > 1700) {
        _exitStartMs = 0;  // can't exit while holding high
        if (_saveStartMs == 0) _saveStartMs = now;
        uint32_t held = now - _saveStartMs;

        if (held >= 4000 && _saveStartMs != UINT32_MAX) {
            // 4-second hold → clear all correction tables.
            _cal->clearAllTables();
            _cal->resetWorkingFactor();
            _saveStartMs = UINT32_MAX;   // prevent re-trigger until released
            Serial.println("[CalMode] Tables cleared — zero offsets preserved.");
        } else if (held >= 2000 && _saveStartMs != UINT32_MAX) {
            // 2-second hold → commit current G readings + workingFactor.
            Vec3d raw1 = _accel->fetchRawXYZ1();
            Vec3d raw2 = _accel->fetchRawXYZ2();
            _cal->commitPoint(
                (float)raw1.x(), (float)raw2.x(),
                (float)raw1.y(), (float)raw2.y(),
                (float)raw1.z(), (float)raw2.z()
            );
            _cal->resetWorkingFactor();
            _saveStartMs = UINT32_MAX;   // prevent re-trigger at 4 s
        }
    } else {
        _saveStartMs = 0;
    }

    // ── Exit: CAL_ENTRY_CH held low 2 s ──────────────────────────────────────
    if (ch[CAL_ENTRY_CH] < 1300) {
        if (_exitStartMs == 0) _exitStartMs = now;
        if (now - _exitStartMs >= 2000) {
            _active = false;
            _cal->save(_idle);
            Serial.println("[AccelCal] *** Calibration mode exited — saved to EEPROM. ***");
            _exitStartMs = 0;
            return;
        }
    } else if (ch[CAL_ENTRY_CH] <= 1700) {
        _exitStartMs = 0;
    }

    // ── Periodic status print (every 500 ms) ─────────────────────────────────
    if (now - _lastPrintMs >= 500) {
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
                      (float)_accel->fetchXYZ1().x(),
                      (float)_accel->fetchXYZ2().x());
        Serial.println("  [←→]=factor  [CH2 back 2s]=zero-G  [CH9 high 2s]=commit  [CH9 high 4s]=clear  [CH9 low 2s]=exit+save");
    }
}
