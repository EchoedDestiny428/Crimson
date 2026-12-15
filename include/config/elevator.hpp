#pragma once

#include <cstdint>

// Elevator tuning: its geometry, the lift's and arm's control, and the moves both driver and autons use.
namespace config::elevator {

// Arm pivot axis to the claw (measured 2026-12-12; was 29).
inline constexpr double kArmLengthCm = 30.0;
// Arm pivot height above the tiles with the lift down.
inline constexpr double kPivotHeightCm = 39.6;
// Lift gearing, measured: 1100 motor degrees raise it 33 cm (10.8 cm per motor turn).
inline constexpr double kLiftMotorTurnsPerCm = (1100.0 / 360.0) / 33.0;
// The arm is direct drive.
inline constexpr double kArmMotorTurnsPerArmTurn = 1.0;
// The arm's front hard stop, in degrees from straight down. The arm rests on it at every power-on, so it is the
// encoder's zero, and homing drives into it.
inline constexpr double kArmHardstopDeg = 25.0; // placeholder
// The arm's back soft limit: setpoints are clamped below it, and manual power stops there.
inline constexpr double kArmMaxDeg = 315.0;
// Straight up.
inline constexpr double kArmVerticalDeg = 180.0;
// Home: the arm swings to this angle, then is pushed onto the hard stop.
inline constexpr double kHomeArmDeg = 30.0;

// How far ahead of the robot's centre the claw grabs, with the arm on its hard stop (measured 2026-12-12 after the
// rebuild): what moveClawTo steers by (autons::mech::claw_reach). With the arm raised for a wall pin it reaches about
// 0.7 in further.
inline constexpr double kClawReachIn = 5.25; // was 5.75 (2026-12-12)
// The arm's real angle from straight down on its hard stop (measured 2026-12-12), for how the reach changes with the
// arm off the stop (autons::mech::claw_reach_at_arm). The encoder and presets still count from kArmHardstopDeg.
inline constexpr double kArmAtHardstopDeg = 30.0;

// The lift counts as arrived within this of its target.
inline constexpr double kLiftArrivedCm = 1.5;

// While the claw holds a piece and the arm is below kFloorClearDeg, a swing to a pose whose lift is under
// kSwingCarryLiftCm holds the lift there until the arm passes kFloorClearDeg (at most kFloorClearMaxMs), so the piece
// doesn't drag on the floor. At 60 deg the claw is already 25 cm up, higher than at home with the lift at the carry
// height.
inline constexpr double kSwingCarryLiftCm = 5.0;
inline constexpr double kFloorClearDeg = 60.0;
inline constexpr std::uint32_t kFloorClearMaxMs = 2000;

// wait_steady(): with the lift above kSteadyLiftCm, wait until the robot's tilt rate (IMU x and y) stays under
// kSteadyDegPerS for kSteadyHoldMs, at most kSteadyTimeoutMs. At L7 the robot sways about once a second and the rate is
// near 0 only briefly at each end of the sway, so holding 100 ms only passes once the sway is about 1 deg (~2 cm at the
// claw). With the lift down it barely rocks, so the check is skipped.
inline constexpr double kSteadyLiftCm = 15.0;
inline constexpr double kSteadyDegPerS = 2.0;
inline constexpr std::uint32_t kSteadyHoldMs = 100;
inline constexpr std::uint32_t kSteadyTimeoutMs = 1000;

// A two-move aim's arm counts as at its first angle within kViaArrivedDeg, and the lift as up to its fraction within
// kViaLiftToleranceCm (the lift reads a little under 0 at the bottom).
inline constexpr double kViaArrivedDeg = 5.0;
inline constexpr double kViaLiftToleranceCm = 1.0;

namespace lift {

// PID on the motors' encoders, in motor degrees: kP 3 is full power until ~42 deg (1.3 cm) out, and D damps the stop.
inline constexpr float kP = 3.0f;
inline constexpr float kI = 0.0f;
inline constexpr float kD = 4.0f;
// Brakes (HOLD) after kSettleTimeMs inside kSettleRangeDeg (~0.6 cm), or after kHoldTimeMs inside the wider
// kHoldRangeDeg (~1.5 cm) instead of chattering around the target; it drives again only if it sags out of that range.
inline constexpr float kSettleRangeDeg = 20.0f;
inline constexpr std::uint32_t kSettleTimeMs = 100;
inline constexpr float kHoldRangeDeg = 50.0f;
inline constexpr std::uint32_t kHoldTimeMs = 1000;
// The lift never comes down faster than this (70% of 127), in every mode except the zero's force (kZeroPower).
inline constexpr int kDownPower = 89;
// The zero's force down, full power: the banding pulls the lift up, and at 70% it may not stall firmly on the bottom.
// Only from rest: at power-on, and in B's home and reset for the last inch (config::driver::kResetForceWithinCm).
inline constexpr int kZeroPower = 127;
// The zero (elevator::zero_lift(), at power-on): forced down at kZeroPower until it moves less than kZeroStallDeg in
// kZeroStallMs (at most kZeroTimeoutMs), the lift reads kZeroForcedDeg, which puts 0 where its string relaxes after
// being forced down. Since 2026-12-15 that is 0: the bottom, with the string pulled down. Going up from there the
// motor first takes up kSlackDeg of string slack before the lift rises, so every height above 0 is that much more
// motor turn (lift::to_motor_deg); a height is the lift's real height above the bottom.
inline constexpr double kZeroForcedDeg = 0.0;
// The string's slack going up from the bottom: motor degrees before the lift starts rising (measured 2026-12-15 with
// the lift test).
inline constexpr double kSlackDeg = 140.0;
inline constexpr double kZeroStallDeg = 3.0;
inline constexpr std::uint32_t kZeroStallMs = 100;
inline constexpr std::uint32_t kZeroTimeoutMs = 1500;
// A move's power cap below 1 (driver control) applies above kHighSlowAboveCm, easing in over the kHighSlowRampCm below
// it, so the lift slows gradually instead of stopping hard.
inline constexpr double kHighSlowAboveCm = 33.8;
// Resting at the bottom: with the target at 0 and the lift under kRestWithinCm, it is pushed down at kRestPower instead
// of the PID, which hunted around 0 (+-1.5 cm, ~9 times a second, +-8 V) against the banding and the slack string and
// shook the arm 2-4 deg (runs 82, 113, 128-134).
inline constexpr double kRestWithinCm = 2.0;
inline constexpr float kRestPower = 30.0f;
// The rest push fades from kRestPower at kRestWithinCm to nothing here.
inline constexpr double kRestFloorCm = -0.3;
inline constexpr double kHighSlowRampCm = 6.0;

}

namespace arm {

// Red cartridge: 1800 raw encoder counts per output turn, read directly because the PROS gearset setting didn't take.
inline constexpr float kDegreesPerCount = 360.0f / 1800.0f;
// PID on the arm angle, with a minimum push that stays on the whole move: kP 1.15 is full power until ~110 deg out, kD
// damps the approach, and whenever the PID asks for less than kMinPower toward the target (outside the settle range)
// the push is raised to it, so friction and gravity can't stall the arm short. kMinPower 45 brings an arm that
// overshot L3 with a cup-pin back within 2 deg (30 could barely lift it back).
inline constexpr float kP = 1.15f;
inline constexpr float kD = 6.0f;
inline constexpr float kMinPower = 45.0f;
// Brakes (HOLD) after kSettleTimeMs inside kSettleRangeDeg, or after kHoldTimeMs inside kHoldRangeDeg.
inline constexpr float kSettleRangeDeg = 1.0f;
inline constexpr std::uint32_t kSettleTimeMs = 150;
inline constexpr float kHoldRangeDeg = 2.0f;
inline constexpr std::uint32_t kHoldTimeMs = 350;
// A move with a slow finish (L1) runs its last kSlowRangeDeg at kSlowPower.
inline constexpr float kSlowRangeDeg = 35.0f;
inline constexpr float kSlowPower = 30.0f;
// Within kLimitSlowRangeDeg of either limit, anything driving toward it is capped at kLimitSlowPower; below
// kFrontSlowBelowDeg, anything driving toward the front hard stop is capped at kFrontSlowPower.
inline constexpr double kLimitSlowRangeDeg = 15.0;
inline constexpr float kLimitSlowPower = 25.0f;
inline constexpr double kFrontSlowBelowDeg = 50.0;
inline constexpr float kFrontSlowPower = 30.0f;

// Active hold (elevator::set_arm_active_hold, Astraea only): instead of braking anywhere within kHoldRangeDeg (which
// left it 0.4-2.2 deg low and let the turn or a pin knock it 4-7 deg off, runs 100-115) the arm keeps being driven.
// Gravity feedforward kHoldGravityPower * sin(real angle from straight down), only while holding (on every swing it
// sped the homes up): ~1 V held it at ~60 deg (run 113).
// Within kHoldNearRangeDeg of a reached target, a spring of kHoldNearKp per deg, damped kHoldNearKd per deg/s,
// replaces the minimum push, which bounced it across its gear slack on arrival.
inline constexpr float kHoldGravityPower = 12.0f;
inline constexpr float kHoldNearRangeDeg = 5.0f;
inline constexpr float kHoldNearKp = 5.0f;
inline constexpr float kHoldNearKd = 0.05f;

// Swing profile: the arm speeds up and slows down by at most a set rate instead of full power until the PID lets go.
// With a cup-pin and the lift down, 3000 deg/s^2 reached L3 0.2 s sooner than full power and slid the robot half as
// far. With the lift up the arm's shove tips the robot about its wheels (at L7 it rocks 2.3 deg at 1000, 7.5 at 3000),
// so the rate scales with 1 / pivot height: kSwingAccelLiftDownDegPerS2 with the lift down, about 1100 at L7, never
// under kSwingAccelMinDegPerS2. The height is the higher of where the lift is and where it is going.
inline constexpr double kSwingAccelLiftDownDegPerS2 = 3000.0;
inline constexpr double kSwingAccelMinDegPerS2 = 1000.0;
// A red motor tops out at 600 deg/s; the rest is room for the PID.
inline constexpr float kSwingMaxSpeedDegPerS = 480.0f;
// Power per deg/s of setpoint speed (full power is ~600 deg/s).
inline constexpr float kSwingKV = 127.0f / 600.0f;
// The setpoint waits for the arm if it gets this far ahead.
inline constexpr float kSwingMaxLagDeg = 15.0f;
// The speed push fades out over the first kSwingAheadFadeDeg the arm gets ahead of its setpoint (gravity carrying it
// down the far side), so the PID can brake; while the arm is ahead and faster than its setpoint it is pushed back
// kSwingAheadBrake per deg/s of the difference. Homes run without the brake.
inline constexpr float kSwingAheadFadeDeg = 5.0f;
inline constexpr float kSwingAheadBrake = 0.3f;
// Swings out run their last kOutFinishFraction at kOutFinishSpeedDegPerS: past the top the arm runs ahead of the motor
// into its gear slack, so arriving slower leaves less to carry it past (L1 / L2 overshoot 2-3 deg, every swing ends
// within 1.7 deg).
inline constexpr float kOutFinishFraction = 0.2f;
inline constexpr float kOutFinishSpeedDegPerS = 0.4f * kSwingMaxSpeedDegPerS;
// Homes run near full speed onto the padded hard stop, easing in over only their last 15% at 60% speed.
inline constexpr float kHomeFinishFraction = 0.15f;
inline constexpr float kHomeFinishSpeedDegPerS = 0.6f * kSwingMaxSpeedDegPerS;
// Fast swings (the preload): a 600 deg/s top speed, only the last kFastFinishFraction at kFastFinishSpeedDegPerS, and
// the back limit's slowdown over only its last kFastLimitSlowRangeDeg.
inline constexpr float kFastSwingSpeedDegPerS = 600.0f;
inline constexpr float kFastFinishFraction = 0.15f;
inline constexpr float kFastFinishSpeedDegPerS = 190.0f;
inline constexpr double kFastLimitSlowRangeDeg = 5.0;
// Paced swings (driver scoring and homing, the bench run): aimed straight at their end, only the speed cap changing on
// the way, so they never slow to a stop partway (a stop near horizontal with a cup-pin and the lift up stalled the arm
// for 4 s: bench run 319). Climbing toward vertical the cap is kPaceFastDegPerS more than kPaceFastBeyondDeg from it,
// then kPaceClimbDegPerS; within kPaceHandoffDeg of the top, over it, or falling away from it, kPaceOverDegPerS
// (gravity helps there, and a fast swing over the top tips the robot). kPaceVerticalDeg is straight up as measured:
// 164.2 past the front stop (2026-12-11).
inline constexpr float kPaceFastDegPerS = 480.0f;
inline constexpr double kPaceFastBeyondDeg = 45.0;
inline constexpr float kPaceClimbDegPerS = 300.0f;
inline constexpr float kPaceOverDegPerS = 120.0f;
inline constexpr double kPaceHandoffDeg = 5.0;
inline constexpr double kPaceVerticalDeg = kArmHardstopDeg + 164.2;

// push_to_back_stop(): within kBackPushHandoffDeg of the back limit, a steady kBackPushPower push into the stop, held
// until the next arm command so it can't bounce back off it.
inline constexpr float kBackPushHandoffDeg = 3.0f;
inline constexpr int kBackPushPower = 27;

// home(): within kHomeHandoffDeg of the home angle, push down at kHomePushPower until the arm has moved less than
// kHomeStallDeg over kHomeStallWindowMs (or kHomePushTimeoutMs passes), then keep it pressed down at kHomeRestPower
// until the next arm command: the counterbanding (2026-12-14) lifts the arm off the stop if it is only held. Stalled
// within kRezeroWindowDeg of the hard stop, the encoder is reset to it, so a slipped arm comes back right after every
// home. elevator::zero_arm() (at power-on) pushes the same way and always resets the encoder to the stop.
inline constexpr float kHomeHandoffDeg = 2.0f;
inline constexpr int kHomePushPower = -20;
inline constexpr int kHomeRestPower = -40; // not capped by kLimitSlowPower
inline constexpr float kHomeStallDeg = 0.5f;
inline constexpr std::uint32_t kHomeStallWindowMs = 100;
inline constexpr std::uint32_t kHomePushTimeoutMs = 1500;
inline constexpr double kRezeroWindowDeg = 10.0;

}

}
