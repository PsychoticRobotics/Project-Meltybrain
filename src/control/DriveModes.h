#ifndef MELTYBRAIN_DRIVE_MODES_H
#define MELTYBRAIN_DRIVE_MODES_H

// ─── DriveModes ───────────────────────────────────────────────────────────────
//
// Handles all three drive modes and the autonomous state machine.
//
// Typical loop() integration:
//
//   DriveCommand cmd = driveModes.update(
//       channels, estimator.getOmega(),
//       pos_x, pos_y, pos_valid,
//       opp_bearing, opp_valid,
//       wall_dist, wall_bearing
//   );
//   if (cmd.isTank) motors.on(cmd.left, cmd.right);
//   else            melty.move(cmd.x, cmd.y, cmd.throttle, cmd.turn, now_us);
//
// Mode is selected by an RC switch on MODE_SELECT_CH (see Config.h).

#include <stdint.h>
#include <Arduino.h>
#include "Config.h"

// ─── Mode and state enums ─────────────────────────────────────────────────────

enum class RobotMode : uint8_t {
    TANK     = 0,   // non-spinning differential drive
    MELTY    = 1,   // RC-controlled melty-brain translation
    AUTO     = 2,   // fully autonomous state machine
};

enum class AutoState : uint8_t {
    IDLE    = 0,   // motors off
    SPIN_UP = 1,   // spinning to operating speed; no translation yet
    SEEK    = 2,   // at speed, searching for / approaching opponent
    ATTACK  = 3,   // opponent confirmed — commit
    EVADE   = 4,   // near wall or recovering from impact — get clear
};

// ─── Drive command ────────────────────────────────────────────────────────────
// Produced by DriveModes::update().
// isTank == true  → call motors.on(left, right)
// isTank == false → call melty.move(x, y, throttle, turn, now_us)

struct DriveCommand {
    bool  isTank;
    // TANK fields
    float left;          // left  motor command, [-1, 1], already scaled for tank mode
    float right;         // right motor command, [-1, 1], already scaled for tank mode
    // MELTY fields
    float x;             // translation, [-1, 1], + = right
    float y;             // translation, [-1, 1], + = forward
    float throttle;      // spin throttle, [0, 1]
    float turn;          // turn rate, [-1, 1] of TURN_RATE_DEG_S, + = right
};

// ─── DriveModes ─────────────────────────────────────────────────────────────────

class DriveModes {
public:
    // Main update — call every loop after sensors/estimators have run.
    DriveCommand update(
        const uint16_t* rc,            // raw RC channels (µs)
        float omega,                    // current spin rate (rad/s)
        float pos_x,   float pos_y,    // arena position (m from centre)
        bool  pos_valid,
        float opp_bearing,             // bearing to nearest opponent (rad)
        bool  opp_valid,
        float wall_dist,               // distance to nearest wall (m)
        float wall_bearing             // bearing to nearest wall (rad)
    );

private:
    // Per-mode handlers
    DriveCommand _tank    (const uint16_t* rc);
    DriveCommand _melty   (const uint16_t* rc);
    DriveCommand _auto    (float omega, float dt,
                           float opp_bearing, bool opp_valid,
                           float wall_dist,   float wall_bearing);

    void _changeState(AutoState s);

    // Build a melty DriveCommand from a desired arena-frame translation.
    // bearing: direction to move toward (rad, arena frame)
    // mag:     translation magnitude [0, 1]
    // throttle: spin motor throttle  [0, 1]
    static DriveCommand _steer(float bearing, float mag, float throttle);

    // State
    RobotMode _mode         = RobotMode::MELTY;
    AutoState _state        = AutoState::IDLE;
    uint32_t  _stateMs      = 0;      // millis() when current state was entered
    uint32_t  _lastUpdateMs = 0;      // for dt computation inside update()
    float     _searchDir    = 0.0f;   // slowly-rotating search bearing (rad)
    uint32_t  _lastOppMs    = 0;      // millis() of last opponent sighting
};

#endif // MELTYBRAIN_DRIVE_MODES_H
