#include "DebugPrint.h"
#include "Accelerometer.h"
#include "HeadingEstimator.h"
#include "Motors.h"
#include <DSHOT.h>
#include <Arduino.h>

static uint32_t loopCount = 0;

void debugCountLoop() {
    loopCount++;
}

void debugRadioLost(AccelerometerManager& accel, HeadingEstimator& estimator) {
    static uint32_t lastLostMs = 0;
    if (millis() - lastLostMs >= 1000) {
        lastLostMs = millis();
        Serial.println("CRSF signal lost.");
    }
    static float f1x=0,f1y=0,f1z=0, f2x=0,f2y=0,f2z=0;
    const float alpha = 0.1f;
    float angleDeg = estimator.getAngle() * (180.0f / PI);
    float omegaRad = estimator.getOmega();
    // Filters update every loop; printing is limited to 100 Hz so the
    // serial output doesn't slow the loop (still plenty for Teleplot).
    static uint32_t lastLostPrintMs = 0;
    bool printNow = millis() - lastLostPrintMs >= 10;
    if (printNow) lastLostPrintMs = millis();
    if (accel.isAccel1()) {
        Vec3d a1 = accel.fetchXYZ1();
        f1x += alpha*((float)a1.x()-f1x); f1y += alpha*((float)a1.y()-f1y); f1z += alpha*((float)a1.z()-f1z);
        if (printNow) {
        Serial.printf("[Accel1] x=%8.3f y=%8.3f z=%8.3f  lpf=%8.3f %8.3f %8.3f\n", (float)a1.x(), (float)a1.y(), (float)a1.z(), f1x, f1y, f1z);
        Serial.printf(">A1x:%.3f\n>A1y:%.3f\n>A1z:%.3f\n", (float)a1.x(), (float)a1.y(), (float)a1.z());
        Serial.printf(">A1xf:%.3f\n>A1yf:%.3f\n>A1zf:%.3f\n", f1x, f1y, f1z);
        }
    } else if (printNow) {
        Serial.println("[Accel1] NOT FOUND");
    }
    if (accel.isAccel2()) {
        Vec3d a2 = accel.fetchXYZ2();
        f2x += alpha*((float)a2.x()-f2x); f2y += alpha*((float)a2.y()-f2y); f2z += alpha*((float)a2.z()-f2z);
        if (printNow) {
        Serial.printf("[Accel2] x=%8.3f y=%8.3f z=%8.3f  lpf=%8.3f %8.3f %8.3f\n", (float)a2.x(), (float)a2.y(), (float)a2.z(), f2x, f2y, f2z);
        Serial.printf(">A2x:%.3f\n>A2y:%.3f\n>A2z:%.3f\n", (float)a2.x(), (float)a2.y(), (float)a2.z());
        Serial.printf(">A2xf:%.3f\n>A2yf:%.3f\n>A2zf:%.3f\n", f2x, f2y, f2z);
        }
    } else if (printNow) {
        Serial.println("[Accel2] NOT FOUND");
    }
    if (printNow) {
        Serial.printf("[Angle]  %7.2f deg  omega=%7.2f rad/s\n", angleDeg, omegaRad);
        Serial.printf(">angle:%.2f\n>omega:%.2f\n", angleDeg, omegaRad);
    }
}

void debugPeriodic(const uint16_t* channels, const MotorManager& motors, bool spinReversed) {
    static uint32_t lastDiagMs = 0;
    if (millis() - lastDiagMs < 1000) return;

    uint32_t nowMs = millis();
    Serial.printf("[Loop] %lu Hz\n", (unsigned long)(loopCount * 1000UL / (nowMs - lastDiagMs)));
    loopCount  = 0;
    lastDiagMs = nowMs;
    Serial.printf("[DSHOT] ISR0=%lu  ISR1=%lu\n",
                  (unsigned long)DSHOT_isr_count[0],
                  (unsigned long)DSHOT_isr_count[1]);
    Serial.printf("[RC] ch1=%d ch2=%d ch3=%d ch4=%d ch5=%d ch6=%d ch7=%d ch8=%d\n",
                  channels[0], channels[1], channels[2], channels[3],
                  channels[4], channels[5], channels[6], channels[7]);
    Serial.printf("[Motors] left=%.2f  right=%.2f  dir=%s\n",
                  motors.lastLeft, motors.lastRight,
                  spinReversed ? "CCW" : "CW");
}
