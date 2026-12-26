#pragma once

#include "pros/misc.hpp"
#include <cstdint>

// Front and back preset tuning (autons::preset_tune), run in driver control: its buttons and step sizes.
//
// Zeroing, as the bot does it now:
// - Arm: at power-on the arm rests on its front hard stop, and arm::init() zeroes the motor encoder there
//   (motor.reset()). The code counts that stop as config::elevator::kArmHardstopDeg (25, placeholder) from straight
//   down, so arm angle = motor degrees + kArmHardstopDeg. Homing swings the arm to kHomeArmDeg (30), pushes it onto
//   the front hard stop until it stalls, and re-zeroes the encoder there if it stalled near the stop.
//   kArmAtHardstopDeg (30, measured 2026-12-12) is only used for the claw's reach.
// - Lift: zero_lift() forces the lift down at full power until it stalls, and calls that bottom 0. Going up, the motor
//   first takes up config::elevator::lift::kSlackDeg of string slack before the lift rises, so a height of h cm is
//   h * kLiftMotorTurnsPerCm * 360 + kSlackDeg motor degrees. The encoder counts motor turns, not where the lift is:
//   if something holds the lift up, the reading can say 0 while the lift is still up.
// - Chain, 2026-12-26: the first stage of the cascade is a chain, so kSlackDeg is 0. The ratio is 914 motor degrees
//   for 56 cm, counted from the bottom zero. Slack and the ratio are in include/config/elevator.hpp.
//
// Measurements the readings depend on live in include/config/elevator.hpp, where the elevator itself reads them, so
// edit them there: kArmHardstopDeg, kHomeArmDeg, kArmAtHardstopDeg, kLiftMotorTurnsPerCm (the lift gearing, measured
// as 914 motor degrees for 56 cm; the code has no pulley diameter), lift::kSlackDeg, kArmLengthCm, kPivotHeightCm.
namespace config::preset_tune {

using Button = pros::controller_digital_e_t;

// Confirm the preset being tuned: prints its row on the controller, then moves to the next preset.
inline constexpr Button kConfirm = pros::E_CONTROLLER_DIGITAL_LEFT;
// Hold R1 and R2 together: show every current preset on the brain. Press again to hide.
// Once the elevator has reached the preset, with nothing held: Up / Down step the lift, the right stick steps the arm.
inline constexpr Button kLiftUp = pros::E_CONTROLLER_DIGITAL_UP;
inline constexpr Button kLiftDown = pros::E_CONTROLLER_DIGITAL_DOWN;
inline constexpr pros::controller_analog_e_t kTuneArm = pros::E_CONTROLLER_ANALOG_RIGHT_Y;

// Microadjust steps. Lift matches driver control's live tuning; the arm stays half of that.
inline constexpr double kLiftStepCm = 3;
inline constexpr double kArmStepDeg = 0.5;
inline constexpr int kStickThreshold = 40;
inline constexpr std::uint32_t kRepeatMs = 200;
inline constexpr std::uint32_t kLoopMs = 20;

// How long a confirmed row stays on the controller before the next preset.
// Shortest wait after sending the elevator to a preset before it can count as arrived.
inline constexpr std::uint32_t kArriveMinMs = 300;
// Longest wait for the elevator to reach a preset before adjusting is allowed anyway.
inline constexpr std::uint32_t kArriveTimeoutMs = 4000;
// How often the controller readout is refreshed.
inline constexpr std::uint32_t kShowEveryMs = 100;
inline constexpr std::uint32_t kShowResultMs = 3000;

}
