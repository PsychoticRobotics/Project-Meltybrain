#ifndef MELTYBRAIN_MELTY_DRIVE_H
#define MELTYBRAIN_MELTY_DRIVE_H

#include "HeadingEstimator.h"
#include "Motors.h"
#include <Arduino.h>

class MeltyDrive {
public:
    MeltyDrive(HeadingEstimator& estimator, MotorManager& motors);

    // x, y:     translation stick, each in [-1, 1] (x = right, y = forward)
    // throttle: spin throttle in [0, 1]
    void move(float x, float y, float throttle);

    bool spinReversed = false;  // true = CCW, false = CW

private:
    HeadingEstimator* _estimator;
    MotorManager*     _motors;
};

#endif // MELTYBRAIN_MELTY_DRIVE_H
