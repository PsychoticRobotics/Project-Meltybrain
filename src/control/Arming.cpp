#include "Arming.h"
#include "Config.h"
#include <Arduino.h>

bool Arming::update(const uint16_t* ch) {
    bool armSwitch = ch[ARM_CH] >= ARM_THRESHOLD;
    if (!armSwitch)                                     _latched = false;
    else if (!_latched && ch[2] < ARM_THROTTLE_MAX_US)  _latched = true;   // ch[2] = throttle (CH3)

    if (!_latched && millis() - _lastPrintMs >= 1000) {
        _lastPrintMs = millis();
        if (armSwitch)
            Serial.printf("[Disarmed] lower throttle to arm (ch3=%d, need <%d)\n",
                          ch[2], ARM_THROTTLE_MAX_US);
        else
            Serial.printf("[Disarmed] ch5=%d (need >=%d to arm)\n",
                          ch[ARM_CH], ARM_THRESHOLD);
    }
    return _latched;
}
