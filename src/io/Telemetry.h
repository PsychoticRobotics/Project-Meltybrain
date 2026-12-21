#ifndef MELTYBRAIN_TELEMETRY_H
#define MELTYBRAIN_TELEMETRY_H

// Usage:
//
//   Telemetry telemetry(estimator, motors, rc, accelerometers);
//
//   setup():
//     telemetry.init();
//
//   loop():
//     telemetry.update(currentTime, channels, rc.isLost());
//
// Streams a binary TelemetryPacket out Serial4 (TX pin 17) to an ESP32,
// rate-limited internally to TELEM_INTERVAL_US. See TelemetryPacket.h for the
// wire format. One-way for now; Serial4 RX (pin 16) is left free so this can be
// extended to bidirectional later without moving pins.

#include <stdint.h>
#include "TelemetryPacket.h"

// Forward declarations keep this header light — full definitions are only
// needed in Telemetry.cpp.
class HeadingEstimator;
// class MagnetometerTracker;   // ACCEL-ONLY
class MotorManager;
class CrsfReceiver;
class AccelerometerManager;

class Telemetry {
public:
    // ACCEL-ONLY: magnetometer removed
    // Telemetry(HeadingEstimator& estimator,
    //           MagnetometerTracker& mag,
    //           MotorManager& motors);
    Telemetry(HeadingEstimator& estimator,
              MotorManager& motors,
              CrsfReceiver& rc,
              AccelerometerManager& accel);

    void init();                                              // opens Serial4
    void update(uint32_t t_us,
                const uint16_t* channels,                     // RC channels (may be null)
                bool rcLost);                                 // builds + sends if due

    // Call each loop when position is known (e.g. from IRArenaTracker).
    // Stays valid until clearPosition() is called.
    void setPosition(float x, float y);
    void clearPosition();

    // Call each loop when an opponent bearing is available (IR sweep hit).
    // Stays valid until clearOpponent() is called.
    void setOpponent(float bearing);
    void clearOpponent();

private:
    void send(const TelemetryPacket& pkt);                    // frame + write

    HeadingEstimator*    _estimator;
    // MagnetometerTracker* _mag;   // ACCEL-ONLY
    MotorManager*        _motors;
    CrsfReceiver*        _rc;
    AccelerometerManager* _accel;
    uint32_t             _lastSend  = 0;
    float                _posX        = 0.0f;
    float                _posY        = 0.0f;
    bool                 _posValid    = false;
    float                _oppBearing  = 0.0f;
    bool                 _oppValid    = false;
};

#endif // MELTYBRAIN_TELEMETRY_H
