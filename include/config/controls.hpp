#pragma once

#include "pros/misc.hpp"

// Every controller binding, named after what it does.
namespace config::controls {

using Axis = pros::controller_analog_e_t;
using Button = pros::controller_digital_e_t;

inline constexpr Axis kThrottle = pros::E_CONTROLLER_ANALOG_LEFT_Y;
inline constexpr Axis kTurn = pros::E_CONTROLLER_ANALOG_RIGHT_X;

// Pick the next level up (to config::driver::kTopStage) or down (to L1).
inline constexpr Button kStageUp = pros::E_CONTROLLER_DIGITAL_L1;
inline constexpr Button kStageDown = pros::E_CONTROLLER_DIGITAL_L2;
// Hold: the elevator goes to the picked level's scoring height (the lift first, then the arm). Let go: it drops the
// piece and homes.
inline constexpr Button kScore = pros::E_CONTROLLER_DIGITAL_R1;
// Toggle the claw: closing grabs (and carries the piece off the floor), opening drops it where it is.
inline constexpr Button kClaw = pros::E_CONTROLLER_DIGITAL_A;
// Home and reset: cancels any score, homes the arm (re-zeroing it on its hard stop), brings the lift down and forces the
// last inch at full power until it stalls, re-zeroing it there (as at power-on), then the lift goes to its home height.
// The claw is left as it is.
inline constexpr Button kHomeReset = pros::E_CONTROLLER_DIGITAL_B;
// Test: the 15 s auton's preload score motion on its own (swing, slam, score), with the robot already at a goal.
inline constexpr Button kPreloadTest = pros::E_CONTROLLER_DIGITAL_X;
// Hold: both side toggles spin.
inline constexpr Button kSideToggleSpin = pros::E_CONTROLLER_DIGITAL_Y;
// Press: print every log file on the SD card over the terminal (tools/pull-logs.ps1 collects them).
inline constexpr Button kLogDump = pros::E_CONTROLLER_DIGITAL_LEFT;

// Odometry check (config::driver::kOdomCheckMode): A marks the next checkpoint.
inline constexpr Button kOdomCheckpoint = pros::E_CONTROLLER_DIGITAL_A;
// Bench tuning (main.cpp, with config::driver::kBenchMode): the left stick swings the arm, the right stick drives the
// lift, A toggles the claw.
inline constexpr Axis kBenchArm = pros::E_CONTROLLER_ANALOG_LEFT_Y;
inline constexpr Axis kBenchLift = pros::E_CONTROLLER_ANALOG_RIGHT_Y;
inline constexpr Button kBenchClaw = pros::E_CONTROLLER_DIGITAL_A;
// Bench tuning (bench/seat_test.cpp): Y starts the stack run (A hands it each piece), and B stops it (so does either
// stick).
inline constexpr Button kBenchSeatTest = pros::E_CONTROLLER_DIGITAL_Y;
inline constexpr Button kBenchStop = pros::E_CONTROLLER_DIGITAL_B;
// Bench tuning: R1 / R2 step the elevator up / down through home and the alliance presets.
inline constexpr Button kBenchStageUp = pros::E_CONTROLLER_DIGITAL_R1;
inline constexpr Button kBenchStageDown = pros::E_CONTROLLER_DIGITAL_R2;

}
