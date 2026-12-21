#ifndef MELTYBRAIN_MELTY_DRIVE_H
#define MELTYBRAIN_MELTY_DRIVE_H

#include "HeadingEstimator.h"
#include "Motors.h"
#include <Arduino.h>

class MeltyDrive {
public:
    MeltyDrive(HeadingEstimator& estimator, MotorManager& motors);

    // Call every loop while melty driving.
    //   x, y:     translation stick, each in [-1, 1] (x = right, y = forward)
    //   throttle: spin throttle in [0, 1]
    //   turn:     turn rate, [-1, 1] of TURN_RATE_DEG_S (+ = right)
    //   now_us:   micros(), for the turn rate
    void move(float x, float y, float throttle, float turn, uint32_t now_us);

    bool spinReversed = false;  // true = CCW, false = CW

private:
    HeadingEstimator* _estimator;
    MotorManager*     _motors;
    uint32_t          _lastUs   = 0;
    bool              _haveLast = false;
};

#endif // MELTYBRAIN_MELTY_DRIVE_H
