#include "Receiver.h"

// ─── CRSF frame constants ─────────────────────────────────────────────────────

static constexpr uint8_t CRSF_SYNC_BYTE       = 0xC8;  // flight controller address
static constexpr uint8_t CRSF_FRAMETYPE_RC    = 0x16;  // RC channels packed
static constexpr uint8_t CRSF_FRAMETYPE_LINK  = 0x14;  // link statistics
static constexpr uint8_t CRSF_PAYLOAD_RC_LEN  = 22;    // 16 ch × 11 bits = 22 bytes
static constexpr uint8_t CRSF_PAYLOAD_LNK_LEN = 10;

// Frame layout: [sync/addr][length][type][payload...][crc]
// 'length' field = number of bytes from 'type' to end of CRC (inclusive)
// Minimum frame: sync + length + type + crc = 4 bytes

// ─── Public ───────────────────────────────────────────────────────────────────

void CrsfReceiver::init(uint32_t baud) {
    // Pre-fill channels to mid-stick — safe default before first frame.
    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) {
        _channels[i] = RC_MID;
    }

    // Serial5: Pin 21 (RX5), Pin 20 (TX5) on Teensy 4.0.
    // Serial1 (pin 0) is occupied by ESC 1 telemetry (ESCCMD index 0) —
    // using Serial5 here avoids that conflict.
    // Physical change: move the receiver TX wire from pin 0 → pin 21.
    Serial5.begin(baud, SERIAL_8N1);
}

bool CrsfReceiver::fetch(uint16_t channels[CRSF_NUM_CHANNELS], CrsfStatus* status) {
    bool gotRcFrame = false;

    // Read all available bytes and try to assemble complete frames.
    while (Serial5.available()) {
        uint8_t b = (uint8_t)Serial5.read();

        // If buffer is empty, only accept a sync byte to start.
        if (_bufLen == 0) {
            if (b != CRSF_SYNC_BYTE) continue;
        }

        // Guard against overrun (malformed stream).
        if (_bufLen >= CRSF_MAX_FRAME) {
            _bufLen = 0;
            continue;
        }

        _buf[_bufLen++] = b;

        // We need at least 2 bytes (sync + length) to know the frame size.
        if (_bufLen < 2) continue;

        uint8_t frameLen = _buf[1];          // bytes remaining after the length field
        uint8_t totalLen = 2 + frameLen;     // sync + length + type + payload + crc

        // Sanity-check the declared length.
        if (frameLen < 2 || totalLen > CRSF_MAX_FRAME) {
            _bufLen = 0;   // discard and resync
            continue;
        }

        // Not enough data yet — keep buffering.
        if (_bufLen < totalLen) continue;

        // We have a complete frame — validate CRC.
        // CRC covers bytes from 'type' byte to end of payload (excludes sync, length, crc).
        uint8_t crcPos = totalLen - 1;
        if (crsfCrc8(&_buf[2], frameLen - 1) == _buf[crcPos]) {
            uint8_t frameType = _buf[2];
            const uint8_t* payload = &_buf[3];

            if (frameType == CRSF_FRAMETYPE_RC && frameLen - 2 == CRSF_PAYLOAD_RC_LEN) {
                decodeRcChannels(payload);
                _lastFrameMs = millis();
                gotRcFrame = true;
            } else if (frameType == CRSF_FRAMETYPE_LINK && frameLen - 2 == CRSF_PAYLOAD_LNK_LEN) {
                decodeLinkStats(payload);
            }
        }

        // Consume the frame from the buffer regardless of CRC result.
        _bufLen = 0;
    }

    // Copy last-good channel values into the caller's array.
    memcpy(channels, _channels, sizeof(uint16_t) * CRSF_NUM_CHANNELS);

    if (status) {
        status->linkOk  = !isLost();
        status->rssi1   = _rssi1;
        status->rssi2   = _rssi2;
        status->lq      = _lq;
        status->snr     = _snr;
        status->rfMode  = _rfMode;
        status->txPower = _txPower;
    }

    return gotRcFrame;
}

bool CrsfReceiver::isLost() const {
    return (_lastFrameMs == 0) ||
           ((millis() - _lastFrameMs) >= CRSF_FAILSAFE_TIMEOUT_MS);
}

// ─── Private ─────────────────────────────────────────────────────────────────

/**
 * Decode a 22-byte CRSF RC-channels payload.
 * 16 channels packed as 11-bit values, LSB first.
 */
void CrsfReceiver::decodeRcChannels(const uint8_t* p) {
    uint16_t raw[CRSF_NUM_CHANNELS];
    crsfUnpackChannels(p, raw);
    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) {
        _channels[i] = crsfRawToUs(raw[i]);
    }
}

/**
 * Decode a 10-byte CRSF link-statistics payload.
 * Byte order per the CRSF spec:
 *   [0] uplink RSSI ant1  [1] uplink RSSI ant2  [2] uplink LQ
 *   [3] uplink SNR        [4] active antenna    [5] RF mode
 *   [6] TX power          [7] downlink RSSI     [8] downlink LQ
 *   [9] downlink SNR
 */
void CrsfReceiver::decodeLinkStats(const uint8_t* p) {
    _rssi1    = p[0];
    _rssi2    = p[1];
    _lq       = p[2];
    _snr      = (int8_t)p[3];
    _rfMode   = p[5];
    _txPower  = p[6];
}

uint8_t CrsfReceiver::rssiDbm() const {
    if (_rssi1 == 0) return _rssi2;
    if (_rssi2 == 0) return _rssi1;
    return _rssi1 < _rssi2 ? _rssi1 : _rssi2;   // smaller magnitude = stronger
}
