#include "DriveModes.h"
#include "Receiver.h"
#include <math.h>

// AUTO state-machine timings
static constexpr uint32_t OPP_LOST_MS  = 1500;   // ms — leave ATTACK if opponent unseen
static constexpr uint32_t EVADE_MIN_MS =  800;   // ms — minimum time spent in EVADE

// SEEK search pattern
static constexpr float SEARCH_RAD_S = 0.8f;   // rad/s — how fast the search bearing rotates


// ─── Public: update ───────────────────────────────────────────────────────────

DriveCommand DriveModes::update(
    const uint16_t* rc,
    float omega,
    float pos_x, float pos_y, bool pos_valid,
    float opp_bearing, bool opp_valid,
    float wall_dist, float wall_bearing)
{
    // dt for smooth search-pattern rotation.
    uint32_t now = millis();
    float dt = (_lastUpdateMs == 0) ? 0.001f
                                    : (float)(now - _lastUpdateMs) * 0.001f;
    _lastUpdateMs = now;
    dt = fmaxf(0.0f, fminf(0.1f, dt));   // clamp to [0, 100ms] — guard against stalls

    // ── Mode detection from RC switch ─────────────────────────────────────────
    uint16_t  mode_us = rc[MODE_SELECT_CH];
    RobotMode newMode;
    if      (mode_us >= MODE_THRESHOLD_MELTY) newMode = RobotMode::TANK;
    else if (mode_us >= MODE_THRESHOLD_AUTO)  newMode = RobotMode::MELTY;
    else                                       newMode = AUTO_ENABLED ? RobotMode::AUTO
                                                                      : RobotMode::MELTY;

    if (newMode != _mode) {
        _mode  = newMode;
        _state = AutoState::IDLE;  // reset state machine whenever mode changes
        Serial.printf("[Mode] → %s\n",
            _mode == RobotMode::TANK     ? "TANK"     :
            _mode == RobotMode::MELTY    ? "MELTY"    : "AUTO");
    }

    // ── Dispatch ──────────────────────────────────────────────────────────────
    switch (_mode) {
        case RobotMode::TANK:
            return _tank(rc);
        case RobotMode::MELTY:
            return _melty(rc);
        case RobotMode::AUTO:
            return _auto(omega, dt, opp_bearing, opp_valid, wall_dist, wall_bearing);
    }
    return _melty(rc);  // unreachable — silences compiler warning
}


// ─── TANK ─────────────────────────────────────────────────────────────────────
// Arcade mixer:
//   left  = fwd + turn
//   right = fwd − turn
// NOTE: fwd comes from CH1 and turn from CH2, the opposite of melty mode's
// layout (CH1 = left/right, CH2 = forward/back). Kept as found until it's
// confirmed on the robot which one is right.

// Mixed stick [-1, 1] → motor command. Inside a small deadband: stop. Past it
// the command starts at MOTOR_MIN_THROTTLE (Motor::on drops anything lower)
// and rises to TANK_POWER_SCALE at full stick.
static float tankOut(float stick) {
    const float DEADBAND = 0.05f;
    float m = fabsf(stick);
    if (m < DEADBAND) return 0.0f;
    float out = MOTOR_MIN_THROTTLE
              + (m - DEADBAND) / (1.0f - DEADBAND) * (TANK_POWER_SCALE - MOTOR_MIN_THROTTLE);
    return copysignf(out, stick);
}

DriveCommand DriveModes::_tank(const uint16_t* rc) {
    float fwd  = rcStick(rc[STICK_X_CH]);   // CH1, see NOTE above
    float turn = rcStick(rc[STICK_Y_CH]);   // CH2

    DriveCommand cmd = {};
    cmd.isTank = true;
    cmd.left   = tankOut(fmaxf(-1.0f, fminf(1.0f, fwd + turn)));
    cmd.right  = tankOut(fmaxf(-1.0f, fminf(1.0f, fwd - turn)));
    return cmd;
}


// ─── MELTY ────────────────────────────────────────────────────────────────────
// Sticks straight through.  melty.move() handles the melty translation timing.

DriveCommand DriveModes::_melty(const uint16_t* rc) {
    DriveCommand cmd = {};
    cmd.isTank   = false;
    cmd.x        = rcStick(rc[STICK_X_CH]);
    cmd.y        = rcStick(rc[STICK_Y_CH]);
    cmd.throttle = rcThrottle(rc[THROTTLE_CH]);
    cmd.turn     = rcDeadband(rcStick(rc[TURN_CH]), TURN_DEADBAND);
    return cmd;
}


// ─── AUTO state machine ───────────────────────────────────────────────────────
//
// States and transitions:
//
//   IDLE  ──always──►  SPIN_UP
//
//   SPIN_UP  ──ω ≥ SPIN_UP_OMEGA──►  SEEK
//
//   SEEK  ──opp visible──►  ATTACK
//         ──wall close───►  EVADE
//         ──ω too low────►  SPIN_UP
//
//   ATTACK  ──opp lost (1.5 s)──►  SEEK
//            ──wall close──────►  EVADE
//            ──ω too low───────►  SPIN_UP
//
//   EVADE  ──(≥800 ms AND wall safe)──►  SEEK or SPIN_UP
//
// Actions:
//   IDLE    : stop everything
//   SPIN_UP : full throttle, no translation
//   SEEK    : moderate throttle; steer toward opponent or slowly circle to search
//   ATTACK  : full throttle; steer toward opponent bearing
//   EVADE   : moderate throttle; steer directly away from wall

DriveCommand DriveModes::_auto(
    float omega, float dt,
    float opp_bearing, bool opp_valid,
    float wall_dist,   float wall_bearing)
{
    uint32_t now     = millis();
    uint32_t inState = now - _stateMs;

    // ── Track last opponent sighting ──────────────────────────────────────────
    if (opp_valid) _lastOppMs = now;

    // ── State transitions ─────────────────────────────────────────────────────
    switch (_state) {
        case AutoState::IDLE:
            _changeState(AutoState::SPIN_UP);
            break;

        case AutoState::SPIN_UP:
            if (omega >= SPIN_UP_OMEGA)
                _changeState(AutoState::SEEK);
            break;

        case AutoState::SEEK:
            if      (wall_dist < WALL_AVOID_DIST)  _changeState(AutoState::EVADE);
            else if (opp_valid)                     _changeState(AutoState::ATTACK);
            else if (omega < MIN_DRIVE_OMEGA)       _changeState(AutoState::SPIN_UP);
            break;

        case AutoState::ATTACK:
            if      (wall_dist < WALL_AVOID_DIST)             _changeState(AutoState::EVADE);
            else if ((now - _lastOppMs) > OPP_LOST_MS)        _changeState(AutoState::SEEK);
            else if (omega < MIN_DRIVE_OMEGA)                  _changeState(AutoState::SPIN_UP);
            break;

        case AutoState::EVADE:
            if (inState > EVADE_MIN_MS && wall_dist > WALL_SAFE_DIST)
                _changeState(omega >= SPIN_UP_OMEGA ? AutoState::SEEK : AutoState::SPIN_UP);
            break;
    }

    // ── Advance search bearing (for SEEK with no opponent) ────────────────────
    _searchDir = fmodf(_searchDir + SEARCH_RAD_S * dt, 2.0f * PI);

    // ── Actions ───────────────────────────────────────────────────────────────
    switch (_state) {
        case AutoState::IDLE:
            return _steer(0.0f, 0.0f, 0.0f);

        case AutoState::SPIN_UP:
            // Throttle up, no translation until we're at speed.
            return _steer(0.0f, 0.0f, SEEK_THROTTLE);

        case AutoState::SEEK:
            if (opp_valid)
                return _steer(opp_bearing, 0.6f, SEEK_THROTTLE);   // head toward opponent
            else
                return _steer(_searchDir,  0.3f, SEEK_THROTTLE);   // slowly circle to search

        case AutoState::ATTACK:
            // Commit — full throttle, steer toward last known bearing.
            return _steer(opp_valid ? opp_bearing : _searchDir,
                          1.0f, ATTACK_THROTTLE);

        case AutoState::EVADE:
            // Drive directly away from the wall.
            return _steer(wall_bearing + PI, 0.8f, SEEK_THROTTLE);
    }

    return _steer(0.0f, 0.0f, 0.0f);  // unreachable
}


// ─── Private helpers ──────────────────────────────────────────────────────────

void DriveModes::_changeState(AutoState s) {
    if (s == _state) return;
    const char* names[] = { "IDLE", "SPIN_UP", "SEEK", "ATTACK", "EVADE" };
    Serial.printf("[Auto] %s → %s\n", names[(int)_state], names[(int)s]);
    _state   = s;
    _stateMs = millis();
}

DriveCommand DriveModes::_steer(float bearing, float mag, float throttle) {
    mag      = fmaxf(0.0f, fminf(1.0f, mag));
    throttle = fmaxf(0.0f, fminf(1.0f, throttle));

    DriveCommand cmd = {};
    cmd.isTank   = false;
    cmd.x        = sinf(bearing) * mag;   // lateral
    cmd.y        = cosf(bearing) * mag;   // forward
    cmd.throttle = throttle;              // spin
    return cmd;
}
