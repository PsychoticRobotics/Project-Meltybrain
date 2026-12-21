#include "Config.h"          // must be first — defines IR_MODE, arena constants, etc.
#include "DriveModes.h"
#include "Accelerometer.h"
#include "AccelCalibration.h"
// #include "Magnetometer.h"   ACCEL-ONLY: magnetometer disabled
#include "HeadingEstimator.h"
#include "Motors.h"
#include <ESCCMD.h>
#include "Receiver.h"
#include "MeltyDrive.h"
#include "Telemetry.h"
#include "Arming.h"
#include "CalibrationMode.h"
#include "DebugPrint.h"
// ACCEL-ONLY: IR disabled
// #include "IR.h"
// #if IR_MODE == 1
// #include "IRArena.h"
// #endif
#include <Wire.h>


AccelerometerManager     accelerometers;
AccelCalibrationManager  accelCal;
// MagnetometerTracker      mag;   ACCEL-ONLY: magnetometer disabled
// HeadingEstimator           estimator(accelerometers, mag);
HeadingEstimator         estimator(accelerometers);
MotorManager             motors;
CrsfReceiver             rc;
MeltyDrive               melty(estimator, motors);
// Telemetry                telemetry(estimator, mag, motors);   ACCEL-ONLY: no magnetometer
Telemetry                telemetry(estimator, motors);
DriveModes               driveModes;
Arming                   arming;
CalibrationMode          calMode(accelerometers, accelCal, estimator);
// ACCEL-ONLY: IR disabled
// #if IR_MODE == 0
// IRBeaconTracker          beacons;
// IRSweep                  sweep;
// #else
// IRArenaTracker           arena;
// #endif

unsigned currentTime = 0;

uint16_t channels[CRSF_NUM_CHANNELS];
CrsfStatus status;

const int YELLOW_LED_PIN = 5;   // was 8 — pin 8 is DShot ch2 output, moved to free pin 5
const int GREEN_LED_PIN = 6;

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
    debugCountLoop();

    // Drain all pending DShot tics. Calling tic() once per loop is insufficient
    // when the loop runs slower than the 500 Hz timer — tic_pend accumulates and
    // the ESCCMD watchdog (125 missed tics = 250 ms) disarms the ESCs.
    for (int ticN = 0; ticN < 250; ticN++) {
        if (ESCCMD_tic() != ESCCMD_TIC_OCCURED) break;
    }
    rc.fetch(channels, &status);
    if (rc.isLost()) {
        arming.reset();   // after the link returns, re-arm with throttle low
        accelerometers.refresh();
        // mag.update(micros());   // ACCEL-ONLY
        estimator.update(micros());
        debugRadioLost(accelerometers, estimator);
        reportStatus(micros(), nullptr, true);
        return;
    }

    // ── Calibration mode (see CalibrationMode.h) ─────────────────────────────
    if (calMode.checkEntry(channels)) arming.reset();   // re-arming after cal mode needs throttle low again
    if (calMode.active()) {
        accelerometers.refresh();
        // mag.update(micros());   // ACCEL-ONLY
        estimator.update(micros());
        calMode.update(channels);
        digitalWrite(GREEN_LED_PIN, HIGH);   // both LEDs on = calibration mode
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
//     //    angle/omega, and before melty.move() so the robot acts on the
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

    // ── Drive mode dispatch ─────────────────────────────────────────────────────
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

    // ── Arm / Disarm (CH5, with throttle-low interlock — see Arming.h) ───────
    if (!arming.update(channels)) {
        reportStatus(currentTime, channels, false);
        return;
    }

    DriveCommand cmd = driveModes.update(
        channels,
        estimator.getOmega(),
        auto_pos_x, auto_pos_y, auto_pos_valid,
        auto_opp_bearing, auto_opp_valid,
        auto_wall_dist, auto_wall_bearing
    );


    // ── Spin direction (CH8) ─────────────────────────────────────────────────
    melty.spinReversed = channels[SPIN_DIR_CH] < SPIN_DIR_THRESHOLD;

    if (cmd.isTank) {
        motors.on(cmd.left, cmd.right);   // already mixed and scaled by DriveModes
    } else {
        melty.move(cmd.ch1_us, cmd.ch2_us, cmd.ch3_us);
    }

    debugPeriodic(channels, motors, melty.spinReversed);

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