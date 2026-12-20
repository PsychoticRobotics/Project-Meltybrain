#include "Config.h"          // must be first — defines IR_MODE, arena constants, etc.
#include "Autonomy.h"
#include "Accelerometer.h"
#include "AccelCalibration.h"
// #include "Magnetometer.h"   ACCEL-ONLY: magnetometer disabled
#include "AngleEstimator.h"
#include "Motor.h"
#include "../lib/teensyshot/ESCCMD.h"
#include "../lib/teensyshot/DSHOT.h"
#include "Receiver.h"
#include "Robot.h"
#include "Telemetry.h"
// ACCEL-ONLY: IR disabled
// #include "IR.h"
// #if IR_MODE == 1
// #include "IRArena.h"
// #endif
#include <Wire.h>


AccelerometerManager     accelerometers;
AccelCalibrationManager  accelCal;
// MagnetometerTracker      mag;   ACCEL-ONLY: magnetometer disabled
// AngleEstimator           estimator(accelerometers, mag);
AngleEstimator           estimator(accelerometers);
MotorManager             motors;
CrsfReceiver             rc;
Robot                    robot(estimator, motors);
// Telemetry                telemetry(estimator, mag, motors);   ACCEL-ONLY: no magnetometer
Telemetry                telemetry(estimator, motors);
Autonomy                 autonomy;
// ACCEL-ONLY: IR disabled
// #if IR_MODE == 0
// IRBeaconTracker          beacons;
// IRSweep                  sweep;
// #else
// IRArenaTracker           arena;
// #endif

unsigned currentTime = 0;

// ─── Accelerometer calibration mode ──────────────────────────────────────────
// How to enter:  hold CH9 (channels[8]) above 1700 µs for 2 seconds while
//                throttle (CH3, channels[2]) is at minimum (< 1100 µs).
// While in cal mode the main drive loop does NOT run (robot stays still).
// RC channel assignments in this block — adjust to match your transmitter:
static constexpr uint8_t  CAL_ENTRY_CH   = 8;   // 0-based channel index (CH9) — moved off CH6
static constexpr uint8_t  CAL_SAVE_CH    = 8;   // same channel — held=commit, tap=factor change
static constexpr uint8_t  CAL_FACTOR_CH  = 0;   // CH1: left/right stick adjusts working factor
static constexpr uint8_t  CAL_ZERO_CH    = 1;   // CH2: pull low + hold 2 s → zero-G capture

static bool     inCalMode          = false;
static uint32_t calEntryStartMs    = 0;  // when CAL_ENTRY_CH first went high (entry path)
static uint32_t calSaveStartMs     = 0;  // when the commit/clear gesture started
static uint32_t calExitStartMs     = 0;  // when the exit gesture (ch low) started
static uint32_t calZeroStartMs     = 0;  // when the zero-G hold gesture started
static uint32_t lastCalPrintMs     = 0;

/**
 * Handle one tick of calibration mode.
 * Called from loop() whenever inCalMode == true.
 * Uses proper start-timestamp tracking so hold durations are accurate regardless
 * of loop speed.
 *
 * Stick layout (all thresholds in µs, RC_MID = 1500):
 *   CAL_FACTOR_CH > 1700  → increment working factor by ACCEL_CAL_FACTOR_STEP
 *   CAL_FACTOR_CH < 1300  → decrement working factor
 *   CAL_ZERO_CH   < 1200, held 2 s → captureZeroG() (robot must be still)
 *   CAL_ENTRY_CH  > 1700, held 2 s → commit current point to both tables
 *   CAL_ENTRY_CH  > 1700, held 4 s → clear all tables (zero offsets untouched)
 *   CAL_ENTRY_CH  < 1300, held 2 s → EXIT calibration mode and save to EEPROM
 */
void handleCalibration(const uint16_t* ch) {
    uint32_t now = millis();

    // ── Working-factor adjustment ─────────────────────────────────────────────
    // Rate-limited to ~12 taps/s so one full deflection changes the factor by
    // ~0.06 per second — fast enough to tune but not so fast it overshoots.
    static uint32_t lastFactorTickMs = 0;
    if (now - lastFactorTickMs >= 80) {
        if      (ch[CAL_FACTOR_CH] > 1700) accelCal.adjustFactor(+ACCEL_CAL_FACTOR_STEP);
        else if (ch[CAL_FACTOR_CH] < 1300) accelCal.adjustFactor(-ACCEL_CAL_FACTOR_STEP);
        lastFactorTickMs = now;
    }

    // ── Zero-G capture: CH2 back, held 2 s ───────────────────────────────────
    if (ch[CAL_ZERO_CH] < 1200) {
        if (calZeroStartMs == 0)          calZeroStartMs = now;
        if (now - calZeroStartMs >= 2000) {
            accelerometers.captureZeroG();  // blocking ~400 ms, robot must be stationary
            accelCal.resetWorkingFactor();
            calZeroStartMs = UINT32_MAX;    // prevent re-trigger until stick released
        }
    } else {
        calZeroStartMs = 0;
    }

    // ── Commit / clear: CAL_ENTRY_CH held high ───────────────────────────────
    if (ch[CAL_ENTRY_CH] > 1700) {
        calExitStartMs = 0;  // can't exit while holding high
        if (calSaveStartMs == 0) calSaveStartMs = now;
        uint32_t held = now - calSaveStartMs;

        if (held >= 4000 && calSaveStartMs != UINT32_MAX) {
            // 4-second hold → clear all correction tables.
            accelCal.clearAllTables();
            accelCal.resetWorkingFactor();
            calSaveStartMs = UINT32_MAX;    // prevent re-trigger until released
            Serial.println("[CalMode] Tables cleared — zero offsets preserved.");
        } else if (held >= 2000 && calSaveStartMs != UINT32_MAX) {
            // 2-second hold → commit current G readings + workingFactor.
            Vec3d raw1 = accelerometers.fetchRawXYZ1();
            Vec3d raw2 = accelerometers.fetchRawXYZ2();
            accelCal.commitPoint(
                (float)raw1.x(), (float)raw2.x(),
                (float)raw1.y(), (float)raw2.y(),
                (float)raw1.z(), (float)raw2.z()
            );
            accelCal.resetWorkingFactor();
            calSaveStartMs = UINT32_MAX;    // prevent re-trigger at 4 s
        }
    } else {
        calSaveStartMs = 0;
    }

    // ── Exit: CAL_ENTRY_CH held low 2 s ──────────────────────────────────────
    if (ch[CAL_ENTRY_CH] < 1300) {
        if (calExitStartMs == 0) calExitStartMs = now;
        if (now - calExitStartMs >= 2000) {
            inCalMode = false;
            accelCal.save();
            Serial.println("[AccelCal] *** Calibration mode exited — saved to EEPROM. ***");
            calExitStartMs = 0;
            return;
        }
    } else if (ch[CAL_ENTRY_CH] <= 1700) {
        calExitStartMs = 0;
    }

    // ── Periodic status print (every 500 ms) ─────────────────────────────────
    if (now - lastCalPrintMs >= 500) {
        lastCalPrintMs = now;

        // Drift rate: measures how fast the integrated angle diverges from the
        // magnetometer heading.  This is the calibration signal — drive it to ≈0.
        //   drift > 0 → ω is over-estimated → reduce workingFactor (← stick left)
        //   drift < 0 → ω is under-estimated → increase workingFactor (→ stick right)
        // ACCEL-ONLY: drift needs the magnetometer, so it always reads 0 now.
        float driftDegPerSec = 0.0f;
        // if (mag.isAngleValid()) {
        //     static float    prevMagAngle = 0.0f;
        //     static float    prevEstAngle = 0.0f;
        //     static uint32_t prevPrintMs  = 0;
        //     float dt = (now - prevPrintMs) * 0.001f;
        //     if (dt > 0.1f && prevPrintMs != 0) {
        //         float magDelta = mag.getAngle(micros()) - prevMagAngle;
        //         float estDelta = estimator.getAngle()   - prevEstAngle;
        //         // Wrap both deltas to [-π, π] to handle wrap-around at 0/2π.
        //         auto wrap = [](float a) {
        //             while (a >  PI) a -= 2*PI;
        //             while (a < -PI) a += 2*PI;
        //             return a;
        //         };
        //         driftDegPerSec = wrap(estDelta - magDelta) * (180.0f / PI) / dt;
        //     }
        //     prevMagAngle = mag.getAngle(micros());
        //     prevEstAngle = estimator.getAngle();
        //     prevPrintMs  = now;
        // }

        (void)driftDegPerSec;  // only set by the magnetometer block above, so not printed
        Serial.printf("[CalMode] factor=%+.4f  ω=%.1frad/s  G0=%+.2fg  G1=%+.2fg\n",
                      accelCal.workingFactor(),
                      estimator.getOmega(),
                      (float)accelerometers.fetchXYZ1().x(),
                      (float)accelerometers.fetchXYZ2().x());
        Serial.println("  [←→]=factor  [CH2 back 2s]=zero-G  [CH9 high 2s]=commit  [CH9 high 4s]=clear  [CH9 low 2s]=exit+save");
    }
}

uint16_t channels[CRSF_NUM_CHANNELS];
CrsfStatus status;

const int YELLOW_LED_PIN = 5;   // was 8 — pin 8 is DShot ch2 output, moved to free pin 5
const int GREEN_LED_PIN = 6;

// True once the arm switch has been turned on with the throttle low.
// Cleared by the switch going off, a radio dropout, or calibration mode.
static bool armLatched = false;

// Telemetry + heading LED. Runs whether armed or not, so the dashboard and
// LED work on the bench. The LED is lit while the robot's "forward" is within
// ±22.5° of the estimated angle 0, the direction full forward stick pushes.
static void reportStatus(uint32_t t_us, const uint16_t* chans, bool rcLost) {
    telemetry.update(t_us, chans, rcLost);   // rate-limited inside
    float a = estimator.getAngle();
    bool lit = a < PI/8 || a > 15*PI/8;
    digitalWrite(GREEN_LED_PIN, lit ? HIGH : LOW);
    digitalWrite(YELLOW_LED_PIN, lit ? HIGH : LOW);
}

// Tank stick [-1, 1] → motor command. Inside a small deadband: stop. Past it the
// command starts at MOTOR_MIN_THROTTLE (Motor::on drops anything lower) and
// rises to TANK_POWER_SCALE at full stick.
static float tankOut(float stick) {
    const float DEADBAND = 0.05f;
    float m = fabsf(stick);
    if (m < DEADBAND) return 0.0f;
    float out = MOTOR_MIN_THROTTLE
              + (m - DEADBAND) / (1.0f - DEADBAND) * (TANK_POWER_SCALE - MOTOR_MIN_THROTTLE);
    return copysignf(out, stick);
}

void setup() {
    Serial.begin(9600);
    delay(1000);
    if (CrashReport) {
        Serial.print(CrashReport); // Print any previous crash info
    }
    Serial.println("--- SETUP START ---");
    pinMode(GREEN_LED_PIN, OUTPUT);
    pinMode(YELLOW_LED_PIN, OUTPUT);

    Serial.println("Loading accelerometer calibration from EEPROM...");
    accelCal.load();
    accelerometers.attachCalibration(&accelCal);
    Serial.println("...Calibration loaded.");

    Serial.println("Initializing Accelerometers...");
    Wire.begin();
    Wire.setClock(400000);   // 400 kHz fast mode
    accelerometers.init(0x18, 0x19);
    Serial.println("...Accelerometers Initialized.");

    Serial.println("Initializing Receiver...");
    rc.init();
    Serial.println("...Receiver Initialized.");

    // ACCEL-ONLY: magnetometer disabled
    // Serial.println("Initializing Magnetometer...");
    // if (!mag.init()) {
    //     Serial.println("WARNING: Magnetometer not found — running on accelerometer only.");
    // } else {
    //     Serial.println("...Magnetometer Initialized.");
    // }

    // ACCEL-ONLY: IR disabled
// #if IR_MODE == 0
//     Serial.println("Initializing IR beacons...");
//     beacons.init();       // attaches interrupts on IR_BEACON_A_PIN and IR_BEACON_B_PIN
//     beacons.calibrate();  // first spin sets each beacon's phase automatically
//     sweep.init();         // sets up 36 kHz PWM emitter and sweep receiver interrupt
//     sweep.enable();       // start emitting — comment out if not using active sweep
//     Serial.println("...IR beacons Initialized.");
// #else
//     Serial.println("Initializing IR arena tracker...");
//     arena.init();
//     arena.setSquareArena(ARENA_SIZE_M);
//     arena.enable();
//     Serial.println("...IR arena tracker Initialized.");
// #endif

    Serial.println("Initializing Telemetry link...");
    telemetry.init();
    Serial.println("...Telemetry link Initialized.");

    Serial.println("Capturing zero-G baseline — keep robot still...");
    accelerometers.captureZeroG();
    Serial.println("...Zero-G capture complete.");

    // Arm motors last — everything above takes >1 s, giving the ESC plenty of
    // boot time. The main loop starts immediately after so ESCCMD_tic() is
    // called every iteration and the 250 ms watchdog never fires.
    Serial.println("Initializing Motors & Arming ESCs...");
    motors.init();
    Serial.println("...Motors Armed.");

    Serial.println("--- SETUP COMPLETE, entering main loop ---");
}


void loop() {
    static uint32_t loopCount = 0;
    loopCount++;

    // Drain all pending DShot tics. Calling tic() once per loop is insufficient
    // when the loop runs slower than the 500 Hz timer — tic_pend accumulates and
    // the ESCCMD watchdog (125 missed tics = 250 ms) disarms the ESCs.
    for (int ticN = 0; ticN < 250; ticN++) {
        if (ESCCMD_tic() != ESCCMD_TIC_OCCURED) break;
    }
    rc.fetch(channels, &status);
    if (rc.isLost()) {
        armLatched = false;   // after the link returns, re-arm with throttle low
        accelerometers.refresh();
        // mag.update(micros());   // ACCEL-ONLY
        estimator.update(micros());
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
        if (accelerometers.isAccel1()) {
            Vec3d a1 = accelerometers.fetchXYZ1();
            f1x += alpha*((float)a1.x()-f1x); f1y += alpha*((float)a1.y()-f1y); f1z += alpha*((float)a1.z()-f1z);
            if (printNow) {
            Serial.printf("[Accel1] x=%8.3f y=%8.3f z=%8.3f  lpf=%8.3f %8.3f %8.3f\n", (float)a1.x(), (float)a1.y(), (float)a1.z(), f1x, f1y, f1z);
            Serial.printf(">A1x:%.3f\n>A1y:%.3f\n>A1z:%.3f\n", (float)a1.x(), (float)a1.y(), (float)a1.z());
            Serial.printf(">A1xf:%.3f\n>A1yf:%.3f\n>A1zf:%.3f\n", f1x, f1y, f1z);
            }
        } else if (printNow) {
            Serial.println("[Accel1] NOT FOUND");
        }
        if (accelerometers.isAccel2()) {
            Vec3d a2 = accelerometers.fetchXYZ2();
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
        reportStatus(micros(), nullptr, true);
        return;
    }

    // ── Calibration mode entry ────────────────────────────────────────────────
    // Hold CH9 (channels[8]) above 1700 µs for 2 s while throttle is low (< 1100).
    if (!inCalMode) {
        if (channels[CAL_ENTRY_CH] > 1700 && channels[2] < 1100) {
            if (calEntryStartMs == 0) calEntryStartMs = millis();
            if (millis() - calEntryStartMs >= 2000) {
                inCalMode = true;
                armLatched = false;   // re-arming after cal mode needs throttle low again
                calEntryStartMs = 0;
                calSaveStartMs  = 0;
                calExitStartMs  = 0;
                calZeroStartMs  = 0;
                lastCalPrintMs  = 0;
                accelCal.resetWorkingFactor();
                Serial.println("[AccelCal] *** Calibration mode entered. ***");
                accelCal.printTable();
            }
        } else {
            calEntryStartMs = 0;
        }
    }

    // ── Calibration mode active — skip drive logic ────────────────────────────
    if (inCalMode) {
        accelerometers.refresh();
        // mag.update(micros());   // ACCEL-ONLY
        estimator.update(micros());
        handleCalibration(channels);
        digitalWrite(GREEN_LED_PIN, HIGH);
        digitalWrite(YELLOW_LED_PIN, HIGH);
        return;
    }
    currentTime = micros();
    accelerometers.refresh();       // 1. read accelerometer
    // mag.update(currentTime);        // 2. read magnetometer   ACCEL-ONLY
    estimator.update(currentTime);  // 2. estimate angle + omega from the accelerometers

    // ACCEL-ONLY: IR heading correction disabled
// #if IR_MODE == 0
//     // 4. IR heading correction — runs after the estimator so it has fresh
//     //    angle/omega, and before robot.move() so the robot acts on the
//     //    corrected angle.
//     beacons.update(currentTime, estimator.getAngle(), estimator.getOmega());
//     if (beacons.hasHeadingFix()) {
//         estimator.correctAngle(IR_SNAP_GAIN * beacons.getHeadingError());
//         beacons.clearHeadingFix();
//     }
//     // Keep the sweep beacon filter in sync with the latest measured angles so
//     // confirmed beacon directions are excluded from unknown-target hits.
//     if (beacons.seenA()) sweep.setBeaconAPhase(beacons.getLastAngleA());
//     if (beacons.seenB()) sweep.setBeaconBPhase(beacons.getLastAngleB());
//     sweep.update(currentTime, estimator.getAngle(), estimator.getOmega());
// #else
//     // 4. IR arena heading + position — wall reflections replace external beacons.
//     arena.update(currentTime, estimator.getAngle(), estimator.getOmega());
//     if (arena.hasHeadingFix()) {
//         estimator.correctAngle(ARENA_SNAP_GAIN * arena.getHeadingError());
//         arena.clearHeadingFix();
//     }
// #endif

    // ── Autonomy dispatch ─────────────────────────────────────────────────────
    // Gather position + opponent + wall data then hand off to the autonomy
    // system, which picks the right mode (TANK/MELTY/AUTO) based on
    // the RC switch and returns a DriveCommand.
    // ACCEL-ONLY: no IR, so autonomy gets "no walls, no opponent, no position".
// #if IR_MODE == 1
//     float auto_wall_dist    = arena.getNearestWallDist();
//     float auto_wall_bearing = arena.getNearestWallBearing();
//     bool  auto_opp_valid    = arena.getOpponentHitCount() > 0;
//     float auto_opp_bearing  = auto_opp_valid ? arena.getOpponentHitAngle(0) : 0.0f;
//     float auto_pos_x        = arena.getX();
//     float auto_pos_y        = arena.getY();
//     bool  auto_pos_valid    = arena.hasPosition();
// #else
    float auto_wall_dist    = 999.0f;
    float auto_wall_bearing = 0.0f;
    bool  auto_opp_valid    = false;
    float auto_opp_bearing  = 0.0f;
    float auto_pos_x        = 0.0f;
    float auto_pos_y        = 0.0f;
    bool  auto_pos_valid    = false;
// #endif

    // ── Arm / Disarm (CH5) ───────────────────────────────────────────────────
    // Armed = switch on AND it was turned on with the throttle low (see Config.h).
    bool armSwitch = channels[ARM_CH] >= ARM_THRESHOLD;
    if (!armSwitch)                                           armLatched = false;
    else if (!armLatched && channels[2] < ARM_THROTTLE_MAX_US) armLatched = true;
    if (!armLatched) {
        static uint32_t lastDisarmMs = 0;
        if (millis() - lastDisarmMs >= 1000) {
            lastDisarmMs = millis();
            if (armSwitch)
                Serial.printf("[Disarmed] lower throttle to arm (ch3=%d, need <%d)\n",
                              channels[2], ARM_THROTTLE_MAX_US);
            else
                Serial.printf("[Disarmed] ch5=%d (need >=%d to arm)\n",
                              channels[ARM_CH], ARM_THRESHOLD);
        }
        reportStatus(currentTime, channels, false);
        return;
    }

    DriveCommand cmd = autonomy.update(
        channels,
        estimator.getOmega(),
        auto_pos_x, auto_pos_y, auto_pos_valid,
        auto_opp_bearing, auto_opp_valid,
        auto_wall_dist, auto_wall_bearing
    );


    // ── Spin direction (CH8) ─────────────────────────────────────────────────
    robot.spinReversed = channels[SPIN_DIR_CH] < SPIN_DIR_THRESHOLD;

    if (cmd.isTank) {
        motors.on(tankOut(cmd.left), tankOut(cmd.right));
    } else {
        robot.move(cmd.ch1_us, cmd.ch2_us, cmd.ch3_us);
    }

    static uint32_t lastDiagMs = 0;
    if (millis() - lastDiagMs >= 1000) {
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
                      robot.spinReversed ? "CCW" : "CW");
    }

    // ACCEL-ONLY: no IR position or opponent to send
// #if IR_MODE == 1
//     // Feed position into telemetry every loop so the packet is always current.
//     if (arena.hasPosition()) {
//         telemetry.setPosition(arena.getX(), arena.getY());
//     } else {
//         telemetry.clearPosition();
//     }
//     // Feed nearest opponent bearing (first hit from the sweep ring buffer).
//     if (arena.getOpponentHitCount() > 0) {
//         telemetry.setOpponent(arena.getOpponentHitAngle(0));
//     } else {
//         telemetry.clearOpponent();
//     }
// #endif

    reportStatus(currentTime, channels, false);  // telemetry to ESP32 + heading LED

}