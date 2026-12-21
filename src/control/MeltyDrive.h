#ifndef MELTYBRAIN_MELTY_DRIVE_H
#define MELTYBRAIN_MELTY_DRIVE_H

#include "HeadingEstimator.h"
#include "Motors.h"
#include <Arduino.h>

class MeltyDrive {
public:
    MeltyDrive(HeadingEstimator& estimator, MotorManager& motors);

    void move(float channel1, float channel2, float channel3);
    bool isWithinHalfTurn(double theta, double direction);

    double theta        = 0.0f;   // robot's orientation angle in radians
    bool   spinReversed = false;  // true = CCW, false = CW

private:
    void updateTheta();   // reads latest angle from estimator

    HeadingEstimator* _estimator;
    MotorManager*   _motors;
};

#endif // MELTYBRAIN_MELTY_DRIVE_H
