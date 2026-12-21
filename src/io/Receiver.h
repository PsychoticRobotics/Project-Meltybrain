#pragma once

#include <Arduino.h>

// ─── CRSF Protocol Constants ─────────────────────────────────────────────────
// RadioMaster RP2 (ExpressLRS) outputs CRSF at 420000 baud, 8N1.
// Wiring: Receiver TX pad  →  Teensy 4.0 Pin 21 (Serial5 RX)
//         Receiver GND     →  Teensy GND
//         Receiver 5V pad  →  Teensy 5V (or regulated 3.3 V — check your RX)
//
// NOTE: Serial1 (pin 0) is reserved for ESC 1 telemetry (ESCCMD index 0).
//       CRSF uses Serial5 to avoid that conflict.

// Channel counts, RC_MIN/MID/MAX and the decoding / stick-scaling maths
// (rcStick, rcThrottle, rcDeadband) are in core/RcInput.h.
#include "RcInput.h"

#define CRSF_FAILSAFE_TIMEOUT_MS  200   // ms without an RC frame before the link counts as lost

// ─── Status ──────────────────────────────────────────────────────────────────

struct CrsfStatus {
    bool linkOk;        // true: frame received within CRSF_FAILSAFE_TIMEOUT_MS
    uint8_t rssi1;      // RSSI antenna 1 (dBm magnitude, 0 = no data yet)
    uint8_t rssi2;      // RSSI antenna 2
    uint8_t lq;         // Link Quality 0–100 %
    int8_t  snr;        // SNR in dB
    uint8_t rfMode;     // RF mode index reported by TX
    uint8_t txPower;    // TX power index
};

// ─── CrsfReceiver class ───────────────────────────────────────────────────────

class CrsfReceiver {
public:
    /**
     * Set up Serial5 (pin 21 RX) for CRSF.
     * Call once from setup().
     *
     * @param baud  Override baud rate if needed (default 420000).
     */
    void init(uint32_t baud = 420000);

    /**
     * Drain Serial5 and decode any complete CRSF frames.
     * Call every loop() — it is non-blocking.
     *
     * @param channels  Array of exactly CRSF_NUM_CHANNELS uint16_t values.
     *                  Each entry is a channel value in microseconds (RC_MIN–RC_MAX).
     *                  Values are held at their last good reading until a new frame
     *                  arrives, so the array is always safe to read.
     * @param status    Optional pointer to a CrsfStatus struct; filled if provided.
     * @return          true if a new RC-channels frame was decoded this call.
     */
    bool fetch(uint16_t channels[CRSF_NUM_CHANNELS], CrsfStatus* status = nullptr);

    /** True when no valid frame has arrived within CRSF_FAILSAFE_TIMEOUT_MS. */
    bool isLost() const;

    /** Uplink link quality, 0–100 % (0 until the first link-stats frame). */
    uint8_t linkQuality() const { return _lq; }

    /** Stronger antenna's uplink RSSI as a positive number (45 = −45 dBm); 0 = no data. */
    uint8_t rssiDbm() const;

private:
    // Frame parsing
    bool readFrame();
    void decodeRcChannels(const uint8_t* payload);
    void decodeLinkStats(const uint8_t* payload);

    // Serial buffer
    static constexpr uint8_t CRSF_MAX_FRAME = 64;
    uint8_t _buf[CRSF_MAX_FRAME];
    uint8_t _bufLen  = 0;

    // Channel storage (last-good values, µs)
    uint16_t _channels[CRSF_NUM_CHANNELS] = {};

    // Link stats
    uint8_t _rssi1   = 0;
    uint8_t _rssi2   = 0;
    uint8_t _lq      = 0;
    int8_t  _snr     = 0;
    uint8_t _rfMode  = 0;
    uint8_t _txPower = 0;

    uint32_t _lastFrameMs = 0;
};

