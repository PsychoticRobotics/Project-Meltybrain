#ifndef MELTYBRAIN_MOTORS_H
#define MELTYBRAIN_MOTORS_H

#include <stdint.h>

class Motor {
public:
    void init(int index);       // 0 = left, 1 = right
    void on(float throttle);    // -1.0 to 1.0

private:
    int motorIndex;
};

class MotorManager {
public:
    void init();                                        // arm both ESCs
    void service();                                     // send due DShot frames — call often
    void on(float throttle);                            // both motors, -1.0 to 1.0
    void on(float throttle1, float throttle2);          // individual, -1.0 to 1.0

    bool getRPM(int motor, int16_t &rpm);               // motor 1 or 2
    bool getVoltage(int motor, float &volts);
    bool getCurrent(int motor, float &amps);
    bool getTemp(int motor, uint8_t &degC);

    float lastLeft  = 0.0f;
    float lastRight = 0.0f;

private:
    Motor motor1;
    Motor motor2;
};

#endif //MELTYBRAIN_MOTORS_H
