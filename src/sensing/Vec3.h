#ifndef MELTYBRAIN_VEC3_H
#define MELTYBRAIN_VEC3_H

// Three floats: one accelerometer reading in g (x right, y forward, z up).
struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s)       const { return {x * s,   y * s,   z * s};   }
};

#endif // MELTYBRAIN_VEC3_H
