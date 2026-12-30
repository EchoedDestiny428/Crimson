#pragma once

#include "pros/misc.hpp"

// Every controller binding, named after what it does.
namespace config::controls {

using Axis = pros::controller_analog_e_t;
using Button = pros::controller_digital_e_t;

inline constexpr Axis kThrottle = pros::E_CONTROLLER_ANALOG_LEFT_Y;
inline constexpr Axis kTurn = pros::E_CONTROLLER_ANALOG_RIGHT_X;

// Select the next stage up (to config::presets::kTopStage) or down (to L1). Holding both tunes the selected preset instead.
inline constexpr Button kStageUp = pros::E_CONTROLLER_DIGITAL_R1;
inline constexpr Button kStageDown = pros::E_CONTROLLER_DIGITAL_R2;
// Hold: go to the selected stage. Release: score.
inline constexpr Button kScore = pros::E_CONTROLLER_DIGITAL_L1;
// Cycle the goal: alliance, neutral, center.
inline constexpr Button kGoalCycle = pros::E_CONTROLLER_DIGITAL_RIGHT;
// Skills only (autons::skills_selected), where the side toggles are off the robot: select the alliance goal and stage 1
// (the user, 2026-12-28).
inline constexpr Button kAllianceReset = pros::E_CONTROLLER_DIGITAL_Y;
// Home, then open the claw once there.
inline constexpr Button kHomeOpenClaw = pros::E_CONTROLLER_DIGITAL_B;
// Home now with the claw left as it is, overriding a held L1 until it is let go.
inline constexpr Button kHomeKeepClaw = pros::E_CONTROLLER_DIGITAL_A;
// Toggle the claw.
inline constexpr Button kClawToggle = pros::E_CONTROLLER_DIGITAL_L2;
inline constexpr Button kClawToggleAlt = pros::E_CONTROLLER_DIGITAL_X;
// Hold: the lift alone, by hand; it holds where it is let go. Also the lift steps while tuning.
inline constexpr Button kLiftUp = pros::E_CONTROLLER_DIGITAL_UP;
inline constexpr Button kLiftDown = pros::E_CONTROLLER_DIGITAL_DOWN;
// While tuning: the arm steps.
inline constexpr Axis kTuneArm = pros::E_CONTROLLER_ANALOG_RIGHT_Y;
// Hold: both side toggles spin. Not in skills (kAllianceReset).
inline constexpr Button kSideToggleSpin = pros::E_CONTROLLER_DIGITAL_Y;
// Press: print every log file on the SD card over the terminal (tools/pull-logs.ps1 collects them). Commented out
// (the user, 2026-12-17): Left is driver skills' takeover.
// inline constexpr Button kLogDump = pros::E_CONTROLLER_DIGITAL_LEFT;
// Press while driver skills runs the skills auton (config::driver::kDriverRunsSkills): stop it there and hand over to
// the driver.
inline constexpr Button kSkillsTakeover = pros::E_CONTROLLER_DIGITAL_LEFT;
// goofy-testing only: run the arm test on the selected stage and goal (subsystems::elevator::swing_test). A or a stick
// stops it.
inline constexpr Button kArmTest = pros::E_CONTROLLER_DIGITAL_LEFT;

}
