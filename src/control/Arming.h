#ifndef MELTYBRAIN_ARMING_H
#define MELTYBRAIN_ARMING_H

#include <stdint.h>

// Arm switch (CH5) with a throttle-low interlock.
//
// The robot is armed only once the arm switch has been turned on while the
// throttle (CH3) was below ARM_THROTTLE_MAX_US, so it never spins up the moment
// it's armed. Turning the switch off disarms it. Call reset() after a radio
// dropout or calibration mode so the throttle has to be lowered again.
// Thresholds live in Config.h.
class Arming {
public:
    // Call every loop with the RC channels. Returns true when armed.
    // While disarmed, prints the reason once a second.
    bool update(const uint16_t* channels);

    void reset() { _latched = false; }

private:
    bool     _latched     = false;
    uint32_t _lastPrintMs = 0;
};

#endif // MELTYBRAIN_ARMING_H
