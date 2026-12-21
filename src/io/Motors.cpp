#include "Motors.h"
#include "Config.h"
#include <ESCCMD.h>
#include <Arduino.h>

// The melty low side must stay at or above the deadband, or Motor::on would
// drop it and that motor would stay at the high-side speed.
static_assert((int)(MOTOR_MIN_THROTTLE * ESCCMD_MAX_3D_THROTTLE) >= MOTOR_DEADBAND_CMD,
              "MOTOR_MIN_THROTTLE is inside the Motor::on deadband");

// --- Motor ---

void Motor::init(int index) {
    motorIndex = index;
}

void Motor::on(float throttle) {
    throttle = constrain(throttle, -1.0f, 1.0f);
    int16_t cmd = (int16_t)(throttle * ESCCMD_MAX_3D_THROTTLE);
    // Deadband: skip very low commands that cause BOING startup-failure in 3D mode.
    // Values below the threshold are treated as stop — the ESCCMD throttle watchdog
    // fires after ~40 ms and sends DShot MOTOR_STOP (command 0) automatically.
    if (abs(cmd) < MOTOR_DEADBAND_CMD) return;
    ESCCMD_throttle(motorIndex, cmd);
}

// --- MotorManager ---

void MotorManager::init() {
    ESCCMD_init(2);
    int r;
    r = ESCCMD_3D_on_silent();
    Serial.printf("[Motors] 3D_on_silent: %d\n", r);
    r = ESCCMD_arm_all();
    Serial.printf("[Motors] arm_all: %d\n", r);
    r = ESCCMD_start_timer();
    Serial.printf("[Motors] start_timer: %d\n", r);
    motor1.init(0);
    motor2.init(1);
}

// Sends any DShot frames that are due and reads ESC telemetry. Call at least
// every few ms: if it isn't called for 250 ms, teensyshot marks the ESCs
// disarmed and only a reboot re-arms them. Drains all pending tics in case
// the caller was late.
void MotorManager::service() {
    for (int n = 0; n < 250; n++) {
        if (ESCCMD_tic() != ESCCMD_TIC_OCCURED) break;
    }
}

void MotorManager::on(float throttle1, float throttle2) {
    lastLeft  = throttle1;
    lastRight = throttle2;
    motor1.on(throttle1);
    motor2.on(throttle2);
}

bool MotorManager::getRPM(int motor, int16_t &rpm) {
    return ESCCMD_read_rpm(motor - 1, &rpm) == 0;
}

bool MotorManager::getVoltage(int motor, float &volts) {
    uint16_t raw;
    if (ESCCMD_read_volt(motor - 1, &raw) != 0) return false;
    volts = raw * 0.01f;
    return true;
}

bool MotorManager::getCurrent(int motor, float &amps) {
    uint16_t raw;
    if (ESCCMD_read_amp(motor - 1, &raw) != 0) return false;
    amps = raw * 0.01f;
    return true;
}

bool MotorManager::getTemp(int motor, uint8_t &degC) {
    return ESCCMD_read_deg(motor - 1, &degC) == 0;
}
