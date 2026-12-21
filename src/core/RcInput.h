#ifndef MELTYBRAIN_RC_INPUT_H
#define MELTYBRAIN_RC_INPUT_H

// CRSF frame decoding and stick scaling, in plain C++ (no Arduino) so it can
// be unit-tested on a PC — see test/. CrsfReceiver does the serial side.

#include <stdint.h>

#define CRSF_NUM_CHANNELS       16      // analog channels in one RC frame
#define CRSF_RAW_MIN            172     // raw 11-bit minimum
#define CRSF_RAW_MID            992     // raw 11-bit midpoint
#define CRSF_RAW_MAX            1811    // raw 11-bit maximum

#define RC_MIN                  1000    // output range in microseconds
#define RC_MID                  1500
#define RC_MAX                  2000

// Unpack a 22-byte CRSF RC-channels payload: 16 channels × 11 bits, LSB first.
void crsfUnpackChannels(const uint8_t* payload, uint16_t raw[CRSF_NUM_CHANNELS]);

// CRC-8/DVB-S2 (polynomial 0xD5, init 0), as CRSF uses over type + payload.
uint8_t crsfCrc8(const uint8_t* buf, uint8_t len);

// Raw 11-bit value (172–1811) → microseconds (1000–2000), clamped. Same
// rounding as the Teensy core's map().
uint16_t crsfRawToUs(uint16_t raw);

// Receiver µs → stick position in [-1, 1] (RC_MID = 0).
float rcStick(float us);

// Receiver µs → throttle in [0, 1].
float rcThrottle(float us);

// Zero inside ±deadband, then rescaled so the output still runs 0 … ±1.
float rcDeadband(float stick, float deadband);

#endif // MELTYBRAIN_RC_INPUT_H
