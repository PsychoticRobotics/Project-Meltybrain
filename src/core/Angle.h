#ifndef MELTYBRAIN_ANGLE_H
#define MELTYBRAIN_ANGLE_H

// Plain C++ (no Arduino) so it can be unit-tested on a PC — see test/.
// Named PI_F / TWO_PI_F because Arduino already defines PI and TWO_PI as macros.

#include <math.h>

constexpr float PI_F       = 3.14159265358979f;
constexpr float TWO_PI_F   = 2.0f * PI_F;
constexpr float DEG_TO_RAD_F = PI_F / 180.0f;

// Wrap an angle into [0, 2π).
inline float wrapAngle(float a) {
    a = fmodf(a, TWO_PI_F);
    if (a < 0.0f) a += TWO_PI_F;
    return a;
}

#endif // MELTYBRAIN_ANGLE_H
