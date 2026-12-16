#pragma once

#include <cstdint>

// Driver-control tuning: how the mechanisms answer the controller, and what the controller shows.
namespace config::driver {

// true: driver control is the pose check (bench/pose_check.hpp): odometry set to the selected auton's start, every
// motor coasting (drive with the sticks or push by hand), the pose on the controller.
inline constexpr bool kPoseCheckMode = false;

// How often each driver-control task runs.
inline constexpr std::uint32_t kLoopMs = 20;

// Side toggle power while Y is held (out of 127). Negative spins them the way Y has to.
inline constexpr int kSideTogglePower = -127;

// Driver control's home: the lift waits kRestLiftCm over the slack with the claw open (the user, 2026-12-16), after
// the zero at driver start and on every home.
inline constexpr double kRestLiftCm = 2.5;
// Closing the claw (L2 or X) raises the lift to at least kClampLiftCm, kClampLiftDelayMs later, so the cup doesn't drag
// on the floor; opening it puts the lift back if nothing has moved it more than kClampStillThereCm since.
inline constexpr double kClampLiftCm = 5.0;
inline constexpr std::uint32_t kClampLiftDelayMs = 200;
inline constexpr double kClampStillThereCm = 0.9;
// Holding a piece at home, the lift stays at least kCarryLiftCm up so a cup-pin hanging from the claw stays off the
// floor. Closing the claw at home raises it there kCarryDelayMs later, so the claw has hold of the piece first.
inline constexpr double kCarryLiftCm = 5.0;
inline constexpr std::uint32_t kCarryDelayMs = 500;
// B homes, then opens the claw once the arm is on the hard stop and the lift is home, or after this long.
inline constexpr std::uint32_t kHomeReleaseTimeoutMs = 2000;
// Right cycles the goal (alliance, neutral, center). Away from a stage it only shifts the lift, this much per goal.
inline constexpr double kGoalShiftCm = 7.0;
// Manual lift power: full up; down is capped by config::elevator::lift::kDownPower.
inline constexpr int kLiftUpPower = 127;

// Live preset tuning (R1+R2 held): each step moves the selected preset's lift kTuneLiftStepCm (Up / Down) or its arm
// kTuneArmStepDeg (right stick past kTuneStickThreshold; up raises the pin, which is a smaller angle), at most once per
// kTuneRepeatMs, within the limits below. The arm reaches 90 because L7 scores in front.
inline constexpr double kTuneLiftStepCm = 0.5;
inline constexpr double kTuneArmStepDeg = 1.0;
inline constexpr int kTuneStickThreshold = 40;
inline constexpr std::uint32_t kTuneRepeatMs = 200;
inline constexpr double kTuneLiftMinCm = 0.0;
inline constexpr double kTuneLiftMaxCm = 80.0;
inline constexpr double kTuneArmMinDeg = 90.0;
inline constexpr double kTuneArmMaxDeg = 320.0;

// Two short buzzes when R1 / R2 select this stage, so the driver feels it without looking.
inline constexpr int kBuzzStage = 3;
// V5 motors halve their current limit at 55 C and keep cutting it as they heat further; the controller shows the
// hottest motor from here on.
inline constexpr double kMotorWarnC = 55.0;

}
