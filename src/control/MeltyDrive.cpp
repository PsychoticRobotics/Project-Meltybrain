#include "MeltyDrive.h"
#include "Config.h"

MeltyDrive::MeltyDrive(HeadingEstimator& estimator, MotorManager& motors)
    : _estimator(&estimator), _motors(&motors) {}

// True when theta is within ±90° of direction.
static bool isWithinHalfTurn(float theta, float direction) {
    float diff = fmodf(direction - theta + 2 * PI, 2 * PI);
    return diff < PI / 2 || diff >= 3 * PI / 2;
}

void MeltyDrive::move(float x, float y, float throttle) {
    throttle = constrain(throttle, 0.0f, 1.0f);
    if (throttle < 0.05f) throttle = 0;   // throttle deadband

    float direction = atan2f(x, y);
    if (direction < 0) direction += 2 * PI;
    // The estimated angle always counts up, but in reversed (CCW) spin the real
    // heading counts down, so mirror the stick (right <-> left) to match.
    if (spinReversed) direction = 2 * PI - direction;
    float magnitude = sqrtf(x * x + y * y);
    if (magnitude > 1.0f) magnitude = 1.0f;
    magnitude *= MAX_DRIVE_MAGNITUDE;  // map full stick [0, 1] onto [0, MAX_DRIVE_MAGNITUDE]
    // Clamp magnitude so the average stays exactly at throttle, the high side
    // stays ≤ 1, and the low side stays ≥ MOTOR_MIN_THROTTLE (lower commands are
    // dropped by Motor::on, which would leave that motor stuck at the high side).
    magnitude = fminf(magnitude, fminf(2.0f * (throttle - MOTOR_MIN_THROTTLE),
                                       2.0f * (1.0f - throttle)));
    if (magnitude < 0.0f) magnitude = 0.0f;   // throttle below the minimum: no translation

    float lo = throttle - magnitude / 2.0f;
    float hi = throttle + magnitude / 2.0f;

    bool inHalf = isWithinHalfTurn(_estimator->getAngle(), direction);
    if (spinReversed) inHalf = !inHalf;   // reversed spin also flips which way the speed difference pushes
    if (inHalf) {
        _motors->on(lo, hi);
    } else {
        _motors->on(hi, lo);
    }
}
