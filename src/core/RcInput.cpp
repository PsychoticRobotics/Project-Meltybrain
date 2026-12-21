#include "RcInput.h"
#include <math.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

void crsfUnpackChannels(const uint8_t* p, uint16_t raw[CRSF_NUM_CHANNELS]) {
    raw[0]  = ((p[0]        | (uint16_t)p[1]  << 8)  & 0x07FF);
    raw[1]  = ((p[1]  >> 3  | (uint16_t)p[2]  << 5)  & 0x07FF);
    raw[2]  = ((p[2]  >> 6  | (uint16_t)p[3]  << 2  | (uint16_t)p[4]  << 10) & 0x07FF);
    raw[3]  = ((p[4]  >> 1  | (uint16_t)p[5]  << 7)  & 0x07FF);
    raw[4]  = ((p[5]  >> 4  | (uint16_t)p[6]  << 4)  & 0x07FF);
    raw[5]  = ((p[6]  >> 7  | (uint16_t)p[7]  << 1  | (uint16_t)p[8]  << 9)  & 0x07FF);
    raw[6]  = ((p[8]  >> 2  | (uint16_t)p[9]  << 6)  & 0x07FF);
    raw[7]  = ((p[9]  >> 5  | (uint16_t)p[10] << 3)  & 0x07FF);
    raw[8]  = ((p[11]       | (uint16_t)p[12] << 8)  & 0x07FF);
    raw[9]  = ((p[12] >> 3  | (uint16_t)p[13] << 5)  & 0x07FF);
    raw[10] = ((p[13] >> 6  | (uint16_t)p[14] << 2  | (uint16_t)p[15] << 10) & 0x07FF);
    raw[11] = ((p[15] >> 1  | (uint16_t)p[16] << 7)  & 0x07FF);
    raw[12] = ((p[16] >> 4  | (uint16_t)p[17] << 4)  & 0x07FF);
    raw[13] = ((p[17] >> 7  | (uint16_t)p[18] << 1  | (uint16_t)p[19] << 9)  & 0x07FF);
    raw[14] = ((p[19] >> 2  | (uint16_t)p[20] << 6)  & 0x07FF);
    raw[15] = ((p[20] >> 5  | (uint16_t)p[21] << 3)  & 0x07FF);
}

uint8_t crsfCrc8(const uint8_t* buf, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t crsfRawToUs(uint16_t raw) {
    // The Teensy core's map(): scale, round half the input range, truncate.
    // Inputs below CRSF_RAW_MIN would go below RC_MIN, so clamp them first;
    // the clamp at the end catches inputs above CRSF_RAW_MAX.
    if (raw <= CRSF_RAW_MIN) return RC_MIN;
    const long inRange  = CRSF_RAW_MAX - CRSF_RAW_MIN;
    const long outRange = RC_MAX - RC_MIN;
    long us = ((long)(raw - CRSF_RAW_MIN) * outRange + inRange / 2) / inRange + RC_MIN;
    return (uint16_t)(us > RC_MAX ? RC_MAX : us);
}

float rcStick(float us) {
    return clampf((us - RC_MID) / ((RC_MAX - RC_MIN) * 0.5f), -1.0f, 1.0f);
}

float rcThrottle(float us) {
    return clampf((us - RC_MIN) / (float)(RC_MAX - RC_MIN), 0.0f, 1.0f);
}

float rcDeadband(float stick, float deadband) {
    float m = fabsf(stick);
    if (m < deadband) return 0.0f;
    return copysignf((m - deadband) / (1.0f - deadband), stick);
}
