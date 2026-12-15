#pragma once

#include <cstdint>

// Driver-control tuning: how the mechanisms answer the controller, and what the controller shows.
namespace config::driver {

// How often each driver-control task runs.
inline constexpr std::uint32_t kLoopMs = 20;

// true: driver control is bench tuning (main.cpp's bench mode and the stack run) instead of driving.
inline constexpr bool kBenchMode = false;
// true: driver control is the odometry check (bench/odom_check.hpp): drive, and A marks a checkpoint in the log. The
// mechanisms aren't driven (the arm holds). Ignored with kBenchMode.
inline constexpr bool kOdomCheckMode = false;
// true: driver control is the pose check (bench/pose_check.hpp): odometry set to Astraea's start, every motor coasting,
// the pose on the controller. Ignored with kBenchMode or kOdomCheckMode.
inline constexpr bool kPoseCheckMode = false;
// true: driver control is the lift test (autons::skills::run_lift_test): Up / Down spin the lift at 20%, its motor
// degrees on the controller. Ignored with kBenchMode.
inline constexpr bool kLiftTestMode = false;

// Side toggle power while Y is held (out of 127). Negative spins them the way Y has to.
inline constexpr int kSideTogglePower = -127;

// L1 / L2 pick L1 to kTopStage on an alliance goal (L7 is left out for now).
inline constexpr int kTopStage = 6;

// Grabbing (A closes the claw): kCarryDelayMs later, once the claw has hold, the lift carries the piece at
// kCarryLiftCm if it is lower, so a cup-pin hanging from the claw stays off the floor. Home keeps it there while a
// piece is held.
inline constexpr double kCarryLiftCm = 5.0;
inline constexpr std::uint32_t kCarryDelayMs = 500;

// B, home and reset: the lift comes down on its normal move to 0 (at most config::elevator::lift::kDownPower) until it
// is within kResetForceWithinCm of the bottom (or kResetLowerTimeoutMs passes), then is forced down the last inch at
// config::elevator::lift::kZeroPower until it stalls, and is re-zeroed there.
inline constexpr double kResetForceWithinCm = 2.54;
inline constexpr std::uint32_t kResetLowerTimeoutMs = 3000;

// Scoring (R1): held, the lift goes to the level's preset and then the arm swings there (the arm aimed within
// kScoreArmMatchDeg of it counts as there). Let go, the drop waits until it is there, or kScoreMoveTimeoutMs. L1 then
// slams down at kSlamPower until it stalls on the bottom (moving less than kSlamStallCm in kSlamStallMs) or
// kSlamTimeoutMs passes, and brakes. The claw opens; kReleaseMs later (the claw
// drags as it opens) the arm swings home on a paced swing with the lift held (a piece dropped with 0.5 in to spare
// lets the arm pull back without lifting), and once it is within kHomeArriveDeg of home the lift comes down and the
// arm is pushed onto its stop, as the bench run did.
inline constexpr std::uint32_t kScoreMoveTimeoutMs = 3000;
inline constexpr double kScoreArmMatchDeg = 1.0;
inline constexpr int kSlamPower = 76; // 60%: the slam is the lift falling into the string's slack, so more power doesn't
                                      // slam it harder (agent.md, 2026-12-12)
inline constexpr double kSlamStallCm = 0.1;
inline constexpr std::uint32_t kSlamStallMs = 100;
inline constexpr std::uint32_t kSlamTimeoutMs = 1500;
inline constexpr std::uint32_t kReleaseMs = 1000;
inline constexpr double kHomeArriveDeg = 3.0;

// Bench tuning: a stick inside kBenchDeadband holds the arm or lift where it is, and the readout moves on one line
// every kBenchPrintMs (the controller takes one line per ~50 ms).
inline constexpr int kBenchDeadband = 8;
inline constexpr std::uint32_t kBenchPrintMs = 60;

// Two short buzzes when R1 / R2 select this stage, so the driver feels it without looking.
inline constexpr int kBuzzStage = 3;
// V5 motors halve their current limit at 55 C and keep cutting it as they heat further; the controller shows the
// hottest motor from here on.
inline constexpr double kMotorWarnC = 55.0;

}
