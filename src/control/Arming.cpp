#include "Arming.h"
#include "Config.h"
#include <Arduino.h>

bool Arming::update(const uint16_t* ch) {
    bool armSwitch = ch[ARM_CH] >= ARM_THRESHOLD;
    if (!armSwitch)                                     _latched = false;
    else if (!_latched && ch[THROTTLE_CH] < THROTTLE_LOW_US)  _latched = true;

    if (!_latched && millis() - _lastPrintMs >= 1000) {
        _lastPrintMs = millis();
        if (armSwitch)
            Serial.printf("[Disarmed] lower throttle to arm (ch3=%d, need <%d)\n",
                          ch[THROTTLE_CH], THROTTLE_LOW_US);
        else
            Serial.printf("[Disarmed] ch5=%d (need >=%d to arm)\n",
                          ch[ARM_CH], ARM_THRESHOLD);
    }
    return _latched;
}
