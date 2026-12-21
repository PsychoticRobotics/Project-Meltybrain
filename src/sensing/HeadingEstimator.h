#ifndef MELTYBRAIN_HEADING_ESTIMATOR_H
#define MELTYBRAIN_HEADING_ESTIMATOR_H

// Usage:
//
//   // Defaults: r1 = r2 = 11.3 mm (v1 board). With one accelerometer, r1 is
//   // used as the spin radius for the single-sensor fallback.
//   HeadingEstimator estimator(accelerometers);
//
//   // Other geometry: distance from the geometric centre to each sensor (m)
//   HeadingEstimator estimator(accelerometers, /*r1=*/0.0127f, /*r2=*/0.0127f);
//
//   setup():
//     accelerometers.init(addr1, addr2);  // both sensors for dual mode
//
//   loop():
//     accelerometers.refresh(now);
//     estimator.update(now);           // must come after refresh()
//     float angle = estimator.getAngle();
//     float omega = estimator.getOmega();

#include "Accelerometer.h"
// #include "Magnetometer.h"   // ACCEL-ONLY: magnetometer disabled

class HeadingEstimator {
public:
    // r1, r2     : distance from the robot's geometric centre to each accelerometer
    //              along the separation axis (left-right = sensor x), in metres.
    //              The two sensors are 22.6 mm chip-to-chip; midpoint = centre,
    //              so r1 = r2 = 11.3 mm = 0.0113 m.
    //              When only one accelerometer is fitted, r1 is used as the spin
    //              radius for the single-sensor fallback.
    // fusionGain : magnetometer soft-correction weight per update (try 0.005)
    // ACCEL-ONLY: magnetometer and its fusion gain removed from the constructor
    // HeadingEstimator(AccelerometerManager& accel,
    //                MagnetometerTracker&  mag,
    //                float y1         = 0.0113f,
    //                float y2         = 0.0113f,
    //                float fusionGain = 0.005f);
    HeadingEstimator(AccelerometerManager& accel,
                   float r1         = 0.0113f,
                   float r2         = 0.0113f);

    void  update(uint32_t t_us);

    float getAngle() const { return _angle; }   // radians, [0, 2π]
    float getOmega() const { return _omega; }   // rad/s

    // Apply an external angle correction delta (radians) — for example from an
    // IR beacon fix.  The result is wrapped back into [0, 2π].
    // Typical call:  estimator.correctAngle(IR_SNAP_GAIN * beacons.getHeadingError())
    void  correctAngle(float delta);

private:
    AccelerometerManager* _accel;
    // MagnetometerTracker*  _mag;   // ACCEL-ONLY

    float    _r1;            // physical distance from geometric centre to accel1 (m)
    float    _r2;            // physical distance from geometric centre to accel2 (m)
    // float    _fusionGain;   // ACCEL-ONLY

    float    _angle         = 0.0f;
    float    _omega         = 0.0f;
    float    _filteredAccel = 0.0f;  // used in single-sensor fallback path only

    // Which sensors the ω estimate uses. Chosen every update from the
    // accelerometers' health, so a sensor dropping out mid-fight switches to
    // the single-sensor formula instead of feeding it a dead reading.
    enum class Source : uint8_t { NONE, BOTH, ONLY1, ONLY2 };
    Source   _source        = Source::BOTH;

    uint32_t _lastTime      = 0;
    bool     _firstUpdate   = true;
};

#endif //MELTYBRAIN_HEADING_ESTIMATOR_H
