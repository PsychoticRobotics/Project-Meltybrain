//
// Created by Atharv Goel on 9/28/25.
// Updated last by Atharv Goel on 10/02/25.
//

#ifndef MAIN_CONFIG_H
#define MAIN_CONFIG_H

// IR mode:  0 = external beacons (IRBeaconTracker + IRSweep)
//           1 = beacon-free arena tracking (IRArenaTracker)
// In arena mode pins 2 and 3 are freed up — no external beacons needed.
#define IR_MODE  1

// Arena size in metres — only used when IR_MODE == 1.
// Common sizes: 8 ft = 2.44 m, 12 ft = 3.66 m, 16 ft = 4.88 m.
#define ARENA_SIZE_M  2.44f

// ─── Sticks ───────────────────────────────────────────────────────────────────
// 0-based channel indices (channels[0] = CH1).
#define STICK_X_CH           0           // CH1: melty translation left/right
#define STICK_Y_CH           1           // CH2: melty translation forward/back
#define THROTTLE_CH          2           // CH3: spin throttle
#define TURN_CH              3           // CH4: melty turn (rotates "forward")
// Throttle below this counts as "low": needed to arm (see below) and to enter
// calibration mode.
#define THROTTLE_LOW_US   1100
// A stick or switch above STICK_HIGH_US / below STICK_LOW_US counts as pushed
// high / low (calibration-mode gestures).
#define STICK_HIGH_US     1700
#define STICK_LOW_US      1300

// ─── Arm / Disarm ─────────────────────────────────────────────────────────────
// CH5 (channels[4]): below threshold = disarmed (motors silenced).
#define ARM_CH               4           // 0-based channel index (CH5)
#define ARM_THRESHOLD     1500           // µs: below = disarmed, above = armed
// Arming also needs the throttle below THROTTLE_LOW_US when the switch turns
// on, or after a radio dropout, so the robot never spins up the moment it's armed.

// ─── Calibration mode ─────────────────────────────────────────────────────────
// CH9 (channels[8]) enters, commits, clears and exits — see modes/CalibrationMode.h.
#define CAL_ENTRY_CH         8           // 0-based channel index (CH9)

// ─── Control mode selection ───────────────────────────────────────────────────
// Wire a 3-position switch to CH6 (channels[5]) (~1000 / ~1500 / ~2000 µs):
//   high=TANK  mid=MELTY  low=AUTO (or MELTY while AUTO_ENABLED is 0)
#define MODE_SELECT_CH           5       // 0-based channel index (CH6)
#define MODE_THRESHOLD_MELTY  1700       // µs: at or above → TANK, below → MELTY
#define MODE_THRESHOLD_AUTO   1300       // µs: below this → AUTO

// AUTO needs wall and opponent sensing. Accelerometer-only, it would spin up
// and wander in circles with no driver input, so the AUTO switch position
// falls back to MELTY until this is set to 1.
#define AUTO_ENABLED  0

// ─── Melty translation ────────────────────────────────────────────────────────
// Full stick is scaled down to this translation magnitude (hi - lo motor command).
// Past it the tyres just slip harder: little extra speed, lots of lost spin.
// v1: 0.44, from melty_sim.m in Meltybrain-Sim (J_wheel 7.4e-6, ~52% throttle):
// top translation speed with air drag, ~1-2.5% spin lost. 1.0 = no cap.
#define MAX_DRIVE_MAGNITUDE  0.44f

// Push earlier by this much to make up for motor lag (the wheels take time to
// change speed, so each push lands late, rotated the way the robot spins).
// The sim puts the lag at ~30° at half stick and ~58-66° at full stick for v1;
// 50 is a middle value. Tune by driving: if the robot moves off to the side of
// the LED's direction, change this. The DShot frame delay (half a frame on
// average) is added on top automatically, scaled by spin speed.
#define PHASE_LEAD_DEG  50.0f

// ─── Melty turning (CH4) ──────────────────────────────────────────────────────
// CH4 rotates the robot's idea of "forward" (and the heading LED with it), to
// steer and to cancel heading drift. Full stick turns this fast; inside the
// deadband nothing happens. If it turns the wrong way, make the rate negative.
#define TURN_RATE_DEG_S  360.0f
#define TURN_DEADBAND    0.05f

// ─── Spin direction ───────────────────────────────────────────────────────────
// CH8 (channels[7]): below threshold = clockwise, above = counter-clockwise.
#define SPIN_DIR_CH          7           // 0-based channel index (CH8)
#define SPIN_DIR_THRESHOLD 1500          // µs

// ─── Lowest motor command ─────────────────────────────────────────────────────
// Motor::on() drops DShot commands below MOTOR_DEADBAND_CMD (of 999) to avoid
// 3D-mode startup failures, so the ESC keeps its previous command. In melty
// mode the low-side motor is never commanded below MOTOR_MIN_THROTTLE, so it
// actually slows each half-turn. Motors.cpp checks that the two agree.
#define MOTOR_DEADBAND_CMD  48
#define MOTOR_MIN_THROTTLE  0.05f

// ─── Tank drive power scale ───────────────────────────────────────────────────
#define TANK_POWER_SCALE  0.2f   // motor command at full tank stick — set to 1.0f for full power

// ─── AUTO mode tuning ─────────────────────────────────────────────────────────
#define SPIN_UP_OMEGA     150.0f   // rad/s — "at operating speed" threshold
#define MIN_DRIVE_OMEGA    30.0f   // rad/s — below this, melty translation is unreliable
                                   //         (also sets the telemetry SPINNING flag)
#define WALL_AVOID_DIST    0.4f    // m — begin wall avoidance within this distance
#define WALL_SAFE_DIST     0.7f    // m — wall considered safe again beyond this
#define ATTACK_THROTTLE    1.0f    // AUTO: spin throttle [0-1] in ATTACK state
#define SEEK_THROTTLE      0.85f   // AUTO: spin throttle [0-1] in SEEK/EVADE states

#endif //MAIN_CONFIG_H
