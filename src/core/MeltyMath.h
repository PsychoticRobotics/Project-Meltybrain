#ifndef MELTYBRAIN_MELTY_MATH_H
#define MELTYBRAIN_MELTY_MATH_H

// The melty translation maths, in plain C++ (no Arduino) so it can be
// unit-tested on a PC — see test/. MeltyDrive feeds it and sends the result.

struct MotorPair {
    float left;
    float right;
};

// True when theta is within ±90° of direction (both in radians).
bool isWithinHalfTurn(float theta, float direction);

// Split the spin throttle into left/right motor commands for this instant.
//   x, y:      translation stick, each in [-1, 1] (x = right, y = forward)
//   throttle:  spin throttle in [0, 1] (below 0.05 counts as 0)
//   theta:     heading to switch on, radians — the estimated angle plus any
//              phase lead
//   reversed:  true for CCW spin
// The average of the two always equals the throttle; the speed difference is
// the stick magnitude scaled to MAX_DRIVE_MAGNITUDE, limited so neither motor
// goes above 1 or below MOTOR_MIN_THROTTLE (see Config.h).
MotorPair meltyMotors(float x, float y, float throttle, float theta, bool reversed);

#endif // MELTYBRAIN_MELTY_MATH_H
