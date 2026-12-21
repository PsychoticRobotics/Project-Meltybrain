#ifndef MELTYBRAIN_DEBUG_PRINT_H
#define MELTYBRAIN_DEBUG_PRINT_H

#include <stdint.h>

class AccelerometerManager;
class HeadingEstimator;
class MotorManager;

// Serial debug output. Lines starting with '>' are Teleplot plot values.

// Call once per loop; feeds the loop-rate figure in debugPeriodic().
void debugCountLoop();

// Raw + filtered accelerometer readings, angle and ω while the radio link is
// lost (the robot is still and safe to probe). Filters update on each new
// sample; printing is limited to 100 Hz so it doesn't slow the loop.
void debugRadioLost(AccelerometerManager& accel, HeadingEstimator& estimator);

// Once-a-second status while armed: loop rate, DShot interrupt counts, RC
// channels and the last motor commands.
void debugPeriodic(const uint16_t* channels, const MotorManager& motors, bool spinReversed);

#endif // MELTYBRAIN_DEBUG_PRINT_H
