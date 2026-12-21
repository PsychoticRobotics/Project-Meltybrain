#include "HeadingEstimator.h"
#include "Angle.h"
#include <math.h>

// Accelerometer readings arrive in g; multiply by this to get m/s² so that
// ω² = a / r comes out in rad²/s² with r in metres.
static constexpr float G_TO_MPS2 = 9.80665f;

// Smoothing time constants. Applied per second rather than per loop, so the
// filtering doesn't change with loop speed. Both equal the old per-loop
// weights (0.8/0.2 and 0.9/0.1) at a 1 kHz loop.
static constexpr float OMEGA_FILTER_TAU_S  = 0.004f;  // two-sensor ω
static constexpr float SINGLE_FILTER_TAU_S = 0.009f;  // single-sensor accel

// ACCEL-ONLY: magnetometer and its fusion gain removed
// HeadingEstimator::HeadingEstimator(AccelerometerManager& accel,
//                                MagnetometerTracker&  mag,
//                                float y1,
//                                float y2,
//                                float fusionGain)
//     : _accel(&accel), _mag(&mag),
//       _y1(y1), _y2(y2),
//       _fusionGain(fusionGain)
// {}
HeadingEstimator::HeadingEstimator(AccelerometerManager& accel,
                               float r1,
                               float r2)
    : _accel(&accel),
      _r1(r1), _r2(r2)
{}

void HeadingEstimator::update(uint32_t t_us) {
    if (_firstUpdate) {
        _lastTime    = t_us;
        _firstUpdate = false;
        return;
    }

    float dt = (float)(t_us - _lastTime) * 1e-6f;  // seconds
    _lastTime = t_us;

    // ── Pick the sensors ──────────────────────────────────────────────────────
    Source src = _accel->isDual()   ? Source::BOTH
               : _accel->isAccel1() ? Source::ONLY1
               : _accel->isAccel2() ? Source::ONLY2
               :                      Source::NONE;
    if (src != _source) {
        // Seed the single-sensor filter from the current ω so the estimate
        // carries on smoothly instead of restarting from zero.
        float r = (src == Source::ONLY2) ? _r2 : _r1;
        _filteredAccel = _omega * _omega * r / G_TO_MPS2;
        static const char* names[] = { "no sensors — holding the last spin rate",
                                       "both sensors", "sensor 1 only", "sensor 2 only" };
        Serial.printf("[Heading] now using %s\n", names[(int)src]);
        _source = src;
    }

    // ── ω estimation ──────────────────────────────────────────────────────────
    if (src == Source::BOTH) {
        // ── Two-sensor differential formula ──────────────────────────────────
        //
        // Physical layout:
        //   Both sensors have identical orientation: x = right, y = forward, z = up.
        //   They sit on the left-right axis of the robot, 22.6 mm chip-to-chip.
        //   The midpoint is the geometric centre.
        //     accel1 (0x18): one side,  _r1 = 11.3 mm from centre
        //     accel2 (0x19): other side, _r2 = 11.3 mm from centre
        //   (verify in hardware which address is left vs right)
        //
        // The separation axis is sensor-x (left-right).  Centripetal acceleration
        // at each sensor has a component along that axis proportional to distance
        // from the spin centre (Cx) in that direction:
        //
        //   ax1 = −ω² × (Cx − _r1)   (sign depends on which side is accel1)
        //   ax2 = −ω² × (Cx + _r2)
        //
        // Subtracting eliminates Cx:
        //   ax1 − ax2 = ω² × (_r1 + _r2)   →   ω² = (ax1 − ax2) / (_r1 + _r2)
        //
        // If ω² comes out negative, the sign convention is flipped (accel1 is on
        // the opposite side from assumed); swap ax1/ax2 or negate _r1/_r2.

        // Separation axis (left-right = sensor x). Must call refresh() first.
        float ax1 = _accel->fetchXYZ1().x;
        float ax2 = _accel->fetchXYZ2().x;

        float omegaSq = (ax1 - ax2) * G_TO_MPS2 / (_r1 + _r2);

        if (omegaSq > 0.0f) {
            // Gentle low-pass on ω to smooth sensor noise.
            float omegaRaw = sqrtf(omegaSq);
            _omega += dt / (OMEGA_FILTER_TAU_S + dt) * (omegaRaw - _omega);
        }
        // omegaSq ≤ 0 → robot is not yet spinning (or sign convention is flipped);
        // hold the previous _omega until a valid reading arrives.

    } else if (src != Source::NONE) {
        // ── Single-sensor fallback ────────────────────────────────────────────
        // Centripetal acceleration ≈ sensor x (right axis), with that sensor's
        // distance from centre as the fixed spin radius. From the formulas
        // above with Cx = 0: ax1 = +ω²·_r1 and ax2 = −ω²·_r2.
        float normalAccel = (src == Source::ONLY1) ?  _accel->fetchXYZ1().x
                                                   : -_accel->fetchXYZ2().x;
        float r = (src == Source::ONLY1) ? _r1 : _r2;
        _filteredAccel   += dt / (SINGLE_FILTER_TAU_S + dt) * (normalAccel - _filteredAccel);
        _omega = sqrtf(fmaxf(_filteredAccel * G_TO_MPS2 / r, 0.0f));
    }
    // Source::NONE: hold the last ω, so the heading keeps turning at the last
    // known rate until a sensor answers again.

    _angle += _omega * dt;

    // ACCEL-ONLY: magnetometer drift correction disabled
    // // ── Magnetometer: slowly correct accumulated drift ─────────────────────────
    // // mag.update() must be called before this
    // if (_mag->isAngleValid()) {
    //     float magAngle = _mag->getAngle(t_us);
    //     // Wrap error to [-π, π] so correction always takes the short way around.
    //     float error = fmodf(magAngle - _angle + 3.0f * PI, 2.0f * PI) - PI;
    //     _angle += _fusionGain * error;
    // }

    _angle = wrapAngle(_angle);
}

void HeadingEstimator::correctAngle(float delta) {
    // Apply an external angle correction (e.g., from an IR beacon fix) and
    // re-wrap into [0, 2π].  Intentionally separate from update() so the IR
    // system can be added or removed in main.cpp without touching this class.
    _angle = wrapAngle(_angle + delta);
}
