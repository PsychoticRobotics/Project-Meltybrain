#include "MeltyMath.h"
#include "Angle.h"
#include "Config.h"
#include <math.h>

bool isWithinHalfTurn(float theta, float direction) {
    float diff = fmodf(direction - theta + TWO_PI_F, TWO_PI_F);
    return diff < PI_F / 2 || diff >= 3 * PI_F / 2;
}

MotorPair meltyMotors(float x, float y, float throttle, float theta, bool reversed) {
    throttle = fminf(fmaxf(throttle, 0.0f), 1.0f);
    if (throttle < 0.05f) throttle = 0;   // throttle deadband

    float direction = atan2f(x, y);
    if (direction < 0) direction += TWO_PI_F;
    // The estimated angle always counts up, but in reversed (CCW) spin the real
    // heading counts down, so mirror the stick (right <-> left) to match.
    if (reversed) direction = TWO_PI_F - direction;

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

    bool inHalf = isWithinHalfTurn(theta, direction);
    if (reversed) inHalf = !inHalf;   // reversed spin also flips which way the speed difference pushes
    return inHalf ? MotorPair{lo, hi} : MotorPair{hi, lo};
}
