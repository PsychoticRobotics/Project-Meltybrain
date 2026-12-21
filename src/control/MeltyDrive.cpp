#include "MeltyDrive.h"
#include "MeltyMath.h"
#include "Angle.h"
#include "Config.h"
#include <ESCCMD.h>

// A new motor command only reaches the ESC at the next DShot frame, so on
// average it takes effect half a frame period after the ideal moment.
static constexpr float FRAME_DELAY_S = ESCCMD_TIMER_PERIOD * 0.5e-6f;

// A gap longer than this means move() wasn't being called (disarmed, tank
// mode, radio lost), so don't apply a turn for the whole gap.
static constexpr float MAX_TURN_DT_S = 0.05f;

MeltyDrive::MeltyDrive(HeadingEstimator& estimator, MotorManager& motors)
    : _estimator(&estimator), _motors(&motors) {}

void MeltyDrive::move(float x, float y, float throttle, float turn, uint32_t now_us) {
    float dt = _haveLast ? (now_us - _lastUs) * 1e-6f : 0.0f;
    _lastUs   = now_us;
    _haveLast = true;
    if (dt > MAX_TURN_DT_S) dt = 0.0f;

    // ── Turning: rotate "forward" ─────────────────────────────────────────────
    // Adding to the estimated angle moves the point where it reads 0 (forward,
    // and where the LED lights) against the spin. So a right (clockwise) turn
    // subtracts in clockwise spin and adds in counter-clockwise spin.
    if (turn != 0.0f && dt > 0.0f) {
        float delta = turn * TURN_RATE_DEG_S * DEG_TO_RAD_F * dt;
        _estimator->correctAngle(spinReversed ? delta : -delta);
    }

    // ── Phase lead ────────────────────────────────────────────────────────────
    // Switch the motors where the robot will be when the push actually lands:
    // a fixed lead for motor lag plus the DShot frame delay at the current
    // spin speed. The estimated angle counts up in either spin direction, so
    // the lead is always added.
    float lead  = PHASE_LEAD_DEG * DEG_TO_RAD_F + _estimator->getOmega() * FRAME_DELAY_S;
    float theta = wrapAngle(_estimator->getAngle() + lead);

    MotorPair m = meltyMotors(x, y, throttle, theta, spinReversed);
    _motors->on(m.left, m.right);
}
