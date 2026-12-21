#include "MeltyDrive.h"
#include "Config.h"
#include "Receiver.h"

MeltyDrive::MeltyDrive(HeadingEstimator& estimator, MotorManager& motors)
    : _estimator(&estimator), _motors(&motors) {}

void MeltyDrive::updateTheta() {
    theta = _estimator->getAngle();
}

bool MeltyDrive::isWithinHalfTurn(double theta, double direction) {
    double diff = fmod(direction - theta + 2 * PI, 2 * PI);
    return diff < PI / 2 || diff >= 3 * PI / 2;
}

void MeltyDrive::move(float channel1, float channel2, float channel3) {
    // Map receiver µs (RC_MIN..RC_MAX, already clamped by CrsfReceiver) to
    // [-1, 1] for the sticks and [0, 1] for the throttle.
    const float half = (RC_MAX - RC_MIN) * 0.5f;
    channel1 = constrain((channel1 - RC_MID) / half, -1.0f, 1.0f);
    channel2 = constrain((channel2 - RC_MID) / half, -1.0f, 1.0f);
    channel3 = (channel3 - RC_MIN) / (float)(RC_MAX - RC_MIN);

    if (channel3 < 0.05) channel3 = 0;
    if (channel3 > 1)    channel3 = 1;

    float throttle  = channel3;
    float direction = atan2(channel1, channel2);
    if (direction < 0) direction += 2 * PI;
    // The estimated angle always counts up, but in reversed (CCW) spin the real
    // heading counts down, so mirror the stick (right <-> left) to match.
    if (spinReversed) direction = 2 * PI - direction;
    float magnitude = sqrtf(channel1 * channel1 + channel2 * channel2);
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

    updateTheta();  // reads latest fused angle from HeadingEstimator

    bool inHalf = isWithinHalfTurn(theta, direction);
    if (spinReversed) inHalf = !inHalf;   // reversed spin also flips which way the speed difference pushes
    if (inHalf) {
        _motors->on(lo, hi);
    } else {
        _motors->on(hi, lo);
    }
}
