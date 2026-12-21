#include "Telemetry.h"
#include "HeadingEstimator.h"
// #include "Magnetometer.h"   // ACCEL-ONLY
#include "Motors.h"
#include "Receiver.h"
#include "Accelerometer.h"
#include "Config.h"
#include <Arduino.h>
#include <string.h>

// ACCEL-ONLY: magnetometer removed
// Telemetry::Telemetry(HeadingEstimator& estimator,
//                      MagnetometerTracker& mag,
//                      MotorManager& motors)
//     : _estimator(&estimator), _mag(&mag), _motors(&motors) {}
Telemetry::Telemetry(HeadingEstimator& estimator,
                     MotorManager& motors,
                     CrsfReceiver& rc,
                     AccelerometerManager& accel)
    : _estimator(&estimator), _motors(&motors), _rc(&rc), _accel(&accel) {}

void Telemetry::init() {
    Serial4.begin(TELEM_BAUD);
    // The core's TX buffer is 40 bytes but a frame is 60, so write() would
    // wait for the UART to drain (~0.2 ms each frame). Room for two frames
    // means write() just copies and returns.
    static uint8_t txExtra[2 * (3 + sizeof(TelemetryPacket))];
    Serial4.addMemoryForWrite(txExtra, sizeof(txExtra));
}

void Telemetry::update(uint32_t t_us, const uint16_t* channels, bool rcLost) {
    // Rate limit. Unsigned subtraction handles micros() wraparound correctly.
    if (t_us - _lastSend < TELEM_INTERVAL_US) return;
    _lastSend = t_us;

    TelemetryPacket pkt = {};            // zero-init: missing fields stay 0
    pkt.timestamp_us = t_us;
    pkt.angle  = _estimator->getAngle();
    pkt.omega  = _estimator->getOmega();
    // pkt.magRPM = _mag->getRPM();   // ACCEL-ONLY: stays 0

    // ESC telemetry — getters return false when the data isn't valid yet, in
    // which case the corresponding field keeps its zero-initialised value.
    int16_t rpm   = 0;
    float   value = 0.0f;
    uint8_t deg   = 0;
    if (_motors->getRPM(1, rpm))       pkt.rpm1   = rpm;
    if (_motors->getRPM(2, rpm))       pkt.rpm2   = rpm;
    if (_motors->getVoltage(1, value)) pkt.volts1 = value;
    if (_motors->getVoltage(2, value)) pkt.volts2 = value;
    if (_motors->getCurrent(1, value)) pkt.amps1  = value;
    if (_motors->getCurrent(2, value)) pkt.amps2  = value;
    if (_motors->getTemp(1, deg))      pkt.temp1  = deg;
    if (_motors->getTemp(2, deg))      pkt.temp2  = deg;

    if (channels) {
        pkt.ch1 = channels[0];
        pkt.ch2 = channels[1];
        pkt.ch3 = channels[2];
    }
    pkt.lq   = _rc->linkQuality();
    pkt.rssi = _rc->rssiDbm();

    pkt.flags = 0;
    if (rcLost)               pkt.flags |= TELEM_FLAG_RC_LOST;
    // if (_mag->isAngleValid()) pkt.flags |= TELEM_FLAG_MAG_VALID;   // ACCEL-ONLY
    // if (_mag->isSpinning())   pkt.flags |= TELEM_FLAG_SPINNING;    // ACCEL-ONLY
    // Spinning fast enough for melty driving (same threshold the drive code uses).
    if (_estimator->getOmega() >= MIN_DRIVE_OMEGA) pkt.flags |= TELEM_FLAG_SPINNING;
    if (_accel->isAccel1()) pkt.flags |= TELEM_FLAG_ACCEL1_OK;
    if (_accel->isAccel2()) pkt.flags |= TELEM_FLAG_ACCEL2_OK;
    if (_posValid) {
        pkt.flags |= TELEM_FLAG_POS_VALID;
        pkt.pos_x  = _posX;
        pkt.pos_y  = _posY;
    }
    if (_oppValid) {
        pkt.flags       |= TELEM_FLAG_OPP_VALID;
        pkt.opp_bearing  = _oppBearing;
    }

    send(pkt);
}

void Telemetry::setPosition(float x, float y) {
    _posX     = x;
    _posY     = y;
    _posValid = true;
}

void Telemetry::clearPosition() {
    _posX     = 0.0f;
    _posY     = 0.0f;
    _posValid = false;
}

void Telemetry::setOpponent(float bearing) {
    _oppBearing = bearing;
    _oppValid   = true;
}

void Telemetry::clearOpponent() {
    _oppBearing = 0.0f;
    _oppValid   = false;
}

void Telemetry::send(const TelemetryPacket& pkt) {
    // Assemble the whole frame in one buffer, then write once: SYNC0, SYNC1,
    // payload, CRC8 (over payload only).
    uint8_t frame[3 + sizeof(TelemetryPacket)];
    frame[0] = TELEM_SYNC0;
    frame[1] = TELEM_SYNC1;
    memcpy(&frame[2], &pkt, sizeof(pkt));
    frame[2 + sizeof(pkt)] = telem_crc8(frame + 2, sizeof(pkt));

    Serial4.write(frame, sizeof(frame));
}
