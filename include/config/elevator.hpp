#pragma once

#include <array>
#include <cstdint>

// Elevator tuning: its geometry, the lift's and arm's control, and the moves both driver and autons use.
namespace config::elevator {

// Arm pivot axis to the claw.
inline constexpr double kArmLengthCm = 29.0;
// Arm pivot height above the tiles with the lift down.
inline constexpr double kPivotHeightCm = 39.6;
// Lift gearing, measured 2026-12-28 on the claw tip, the motors set to green: 17.8 motor degrees per cm.
inline constexpr double kLiftMotorTurnsPerCm = 17.8 / 360.0;
// The arm is direct drive.
inline constexpr double kArmMotorTurnsPerArmTurn = 1.0;
// The arm's front hard stop, in degrees from straight down. The arm rests on it at every power-on, so it is the
// encoder's zero, and homing drives into it.
inline constexpr double kArmHardstopDeg = 25.0; // placeholder
// The arm's back soft limit: setpoints are clamped below it, and manual power stops there.
inline constexpr double kArmMaxDeg = 330.0;
// Straight up.
inline constexpr double kArmVerticalDeg = 180.0;
// Home: the arm swings to this angle, then is pushed onto the hard stop.
inline constexpr double kHomeArmDeg = 30.0;

// How far ahead of the robot's centre the claw grabs, with the arm on its hard stop (measured 2026-12-12 after the
// rebuild, from new-new-robot): what moveClawTo steers by (autons::mech::claw_reach). With the arm raised for a wall
// pin it reaches about 0.7 in further.
inline constexpr double kClawReachIn = 5.25;
// The arm's real angle from straight down on its hard stop (measured 2026-12-12), for how the reach changes with the
// arm off the stop (autons::mech::claw_reach_at_arm). The encoder and presets still count from kArmHardstopDeg.
inline constexpr double kArmAtHardstopDeg = 30.0;

// The lift counts as arrived within this of its target.
inline constexpr double kLiftArrivedCm = 1.5;

// The lift's two pickup heights, real heights over the slack, shared by driver control and the autons (the user,
// 2026-12-16): kRestLiftCm, where it waits before a grab (home with the claw open, the approach to a loader or a free
// pin), and kCarryLiftCm, where it lifts a grabbed piece (the clamp, holding a piece at home, after an auton grab).
// Rest 6.5 (the user, 2026-12-17: 3.5, then 4.5, then 2 cm more).
inline constexpr double kRestLiftCm = 5.0;
inline constexpr double kCarryLiftCm = 8.0;
// While the claw holds a piece and the arm is below kFloorClearDeg, a swing to a pose whose lift is under kCarryLiftCm
// holds the lift there until the arm passes kFloorClearDeg (at most kFloorClearMaxMs), so the piece doesn't drag on the
// floor. At 60 deg the claw is already 25 cm up, higher than at home with the lift at the carry height.
inline constexpr double kFloorClearDeg = 60.0;
inline constexpr std::uint32_t kFloorClearMaxMs = 2000;

// wait_steady(): with the lift above kSteadyLiftCm, wait until the robot's tilt rate (IMU x and y) stays under
// kSteadyDegPerS for kSteadyHoldMs, at most kSteadyTimeoutMs. At L7 the robot sways about once a second and the rate is
// near 0 only briefly at each end of the sway, so holding 100 ms only passes once the sway is about 1 deg (~2 cm at the
// claw). With the lift down it barely rocks, so the check is skipped.
inline constexpr double kSteadyLiftCm = 11.08;
inline constexpr double kSteadyDegPerS = 2.0;
inline constexpr std::uint32_t kSteadyHoldMs = 100;
inline constexpr std::uint32_t kSteadyTimeoutMs = 1000;

// A two-move aim's arm counts as at its first angle within kViaArrivedDeg, and the lift as up to its fraction within
// kViaLiftToleranceCm (the lift reads a little under 0 at the bottom).
inline constexpr double kViaArrivedDeg = 5.0;
inline constexpr double kViaLiftToleranceCm = 1.0;

namespace lift {

// Smooth moves (2026-12-31): the lift speeds up and slows down by at most kAccelCmPerS2 / kDecelCmPerS2, up to
// kMaxSpeedCmPerS, with the power each part of that needs worked out ahead and a PD only for what is left. The PID it
// replaced (kP 9 per motor degree) was at full power until 0.8 cm out, then slammed into reverse and shook at 8 Hz,
// 24-30 reversals a stop (runs 29-42), which yanked the chain harder than the motors alone could. The arm is slower
// than the lift on every stage, so the gentler lift costs no scoring time.
inline constexpr double kAccelCmPerS2 = 250.0;
inline constexpr double kDecelCmPerS2 = 200.0;
inline constexpr double kMaxSpeedCmPerS = 42.0;
// Power per motor deg/s and deg/s^2 of the setpoint, against friction, and to hold the lift's weight; then the PD, and a
// trim that builds up while the lift is stopped short. The setpoint waits if the lift falls kMaxLagDeg behind.
inline constexpr float kFfKV = 0.110f;
inline constexpr float kFfKA = 0.0028f;
inline constexpr float kFfFriction = 7.0f;
inline constexpr float kHoldPower = 7.0f;
inline constexpr float kP = 2.5f;
inline constexpr float kD = 8.0f;
inline constexpr float kTrimGain = 0.25f;
inline constexpr float kTrimMaxPower = 45.0f;
inline constexpr float kTrimBelowDegPerS = 25.0f;
inline constexpr float kTrimFade = 0.1f;
inline constexpr float kMaxLagDeg = 40.0f;
// Brakes after kSettleTimeMs inside kSettleRangeDeg (0.2 cm; at 0.4 it stopped up to 0.35 off its preset, and at 0.1 it
// kept twitching for up to a second, runs 29-41), driving again if it leaves that. After kHoldTimeMs inside
// kHoldRangeDeg (~0.8 cm) it stops for good: braked, no PID, sagging slowly if it must, until the next lift command (the
// user, 2026-12-28; driving back up each time it sagged out made it jitter).
inline constexpr float kSettleRangeDeg = 3.6f;
inline constexpr std::uint32_t kSettleTimeMs = 100;
inline constexpr float kHoldRangeDeg = 15.0f;
inline constexpr std::uint32_t kHoldTimeMs = 1000;
// Down power. kDownPower, full (2026-12-15, the user), for the zero, the preload slam and driver control's manual down.
// kMoveDownPower capped the PID's height moves before the smooth ones, which kMaxSpeedCmPerS limits instead
// (2026-12-17, the user): lowered from 28-40 cm at 127 while the robot drove, the lift's landing stopped the vertical
// tracking wheel for 110-170 ms and odometry lost 2-4 in (runs 540-542); at 89 before 2026-12-15 it lost about 1 in at
// most.
inline constexpr int kDownPower = 127;
inline constexpr int kMoveDownPower = 89;
// Lift heights are real heights: 0 is the bottom, the lift forced all the way down. No slack (the user, 2026-12-28: 17.8
// for everything; the one reading at the bottom suggested 82 motor degrees of it, maybe a measuring error).
inline constexpr double kSlackDeg = 0.0;
// No commanded height goes above this; manual power isn't limited. A generous top limit (the user, 2026-12-28): where L7
// was being sent, which the lift can't quite reach.
inline constexpr double kMaxCm = 55.6;
// The zero (elevator::zero_lift(), at power-on): forced down at kDownPower until it moves less than kZeroStallDeg in
// kZeroStallMs (at most kZeroTimeoutMs), and that bottom is 0.
inline constexpr double kZeroStallDeg = 1.0;
inline constexpr std::uint32_t kZeroStallMs = 100;
inline constexpr std::uint32_t kZeroTimeoutMs = 1500;
// The re-zero after a home (elevator::zero_lift_after_home(): the driver's A, B, Right onto alliance and every score)
// waits for the arm and lift to be home first, at most this long, or skips it. An auton's score allows only
// kAutonRezeroWaitMs, so the lift isn't still dipping when the claw gets to the next pin.
inline constexpr std::uint32_t kRezeroArmWaitMs = 3000;
inline constexpr std::uint32_t kAutonRezeroWaitMs = 1600;
// How hard a re-zero pushes down, from the rest height just above the bottom: gently, so it doesn't yank the chain.
inline constexpr int kRezeroPower = 60;
// A re-zero that stops higher than this isn't at the bottom (the claw is on a piece), so it is ignored. Skipped chain
// teeth have put the real bottom at up to 3.3 cm (runs 24-28).
inline constexpr double kRezeroMaxCm = 4.0;
// The chain skips a tooth (about 20 motor degrees) on one side as the lift takes off, mostly on port 2, which then reads
// high: the average was 0.5 cm off per tooth. Twist alone puts the motors up to 13 apart at rest, so past kSkipApartDeg
// one has skipped and the lower one is used, until the next zero or until they are within kSkipClearDeg. Less force
// didn't stop the skipping: at 1.9 A 16 of 24 lifts skipped, against 1 in 3 at full force (runs 17-41).
inline constexpr float kSkipApartDeg = 15.0f;
inline constexpr float kSkipClearDeg = 8.0f;
// A move's power cap below 1 (driver control) applies above kHighSlowAboveCm, easing in over the kHighSlowRampCm below
// it, so the lift slows gradually instead of stopping hard.
inline constexpr double kHighSlowAboveCm = 29.88;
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
// Model-based swings out (goofy-testing, 2026-12-30), from a model fitted to runs 6-18: gravity and the bands pull on
// the arm differently at every angle, and there is 16-20 deg of slack between the motor and the arm, so a late brake
// lets the arm coast into the back stop. The arm slows by at most kSwingDecelDegPerS2 and runs its last kSwingFinishDeg
// at kSwingFinishSpeedDegPerS, so it crosses the slack and reaches the stop slowly. 800 and 190 (were 1800 and 150) won
// the arm test on L2 (run 20): slowing before 235 deg, where the robot starts to tip back, it tipped 2.8 deg against
// 4.3 and was steady in 1.25 s against 1.34.
inline constexpr float kSwingDecelDegPerS2 = 800.0f;
inline constexpr float kSwingFinishDeg = 45.0f;
inline constexpr float kSwingFinishSpeedDegPerS = 190.0f;
// The power that holds the arm still every kLoadStepDeg from kLoadFromDeg, with the claw open and closed on a pin:
// + pushes it toward the back. Refit these when the bands or the claw change. The pin's table and the gains below are
// from a refit on runs 17-24: the arm is about twice as heavy for its motor as in the first one, so slowing it needs 5
// times the power it was given, and on the high arm it swung 8-11 deg past and back.
inline constexpr double kLoadFromDeg = 20.0;
inline constexpr double kLoadStepDeg = 20.0;
inline constexpr std::array<float, 17> kLoadOpen{7.2f, 6.8f, 5.1f,  3.7f,  3.8f,   5.4f,   7.8f,  9.4f, 8.6f,
                                                 5.1f, -0.5f, -6.5f, -10.8f, -12.0f, -9.6f, -4.7f, 0.9f};
inline constexpr std::array<float, 17> kLoadPin{-10.9f, -4.9f, 4.2f,  13.6f, 20.5f, 22.7f, 19.6f, 12.6f, 4.1f,
                                                -3.0f,  -7.0f, -7.8f, -6.8f, -5.8f, -6.4f, -8.7f, -11.6f};
// Power per deg/s and per deg/s^2 of the setpoint, and against friction; then the PD on what is left, and the trim.
inline constexpr float kSwingFfKV = 0.170f;
inline constexpr float kSwingFfKA = 0.025f;
inline constexpr float kSwingFfFriction = 11.7f;
inline constexpr float kSwingFfKP = 4.0f;
inline constexpr float kSwingFfKD = 20.0f;
inline constexpr float kSwingFfKI = 0.3f;
inline constexpr float kSwingFfMaxTrim = 40.0f;
inline constexpr float kSwingFfTrimFade = 0.1f;
inline constexpr float kSwingFfTrimBelowDegPerS = 25.0f;
// The back limit's cap (kLimitSlowPower) during one: it is already slow there, and this leaves room to correct.
inline constexpr float kSwingLimitPower = 45.0f;
// Homes run near full speed onto the padded hard stop, easing in over only their last 15% at 60% speed.
inline constexpr float kHomeFinishFraction = 0.15f;
inline constexpr float kHomeFinishSpeedDegPerS = 0.6f * kSwingMaxSpeedDegPerS;
// Fast swings (the preload): a 600 deg/s top speed, only the last kFastFinishFraction at kFastFinishSpeedDegPerS, and
// the back limit's slowdown over only its last kFastLimitSlowRangeDeg.
inline constexpr float kFastSwingSpeedDegPerS = 600.0f;
inline constexpr float kFastFinishFraction = 0.15f;
inline constexpr float kFastFinishSpeedDegPerS = 190.0f;
inline constexpr double kFastLimitSlowRangeDeg = 5.0;

// push_to_back_stop(): within kBackPushHandoffDeg of the back limit, a steady kBackPushPower push into the stop, held
// until the next arm command so it can't bounce back off it.
inline constexpr float kBackPushHandoffDeg = 3.0f;
inline constexpr int kBackPushPower = 27;

// home(): within kHomeHandoffDeg of the home angle, push down at kHomePushPower until the arm has moved less than
// kHomeStallDeg over kHomeStallWindowMs (or kHomePushTimeoutMs passes), then hold. Stalled within kRezeroWindowDeg of
// the hard stop, the encoder is reset to it, so a slipped arm comes back right after every home.
inline constexpr float kHomeHandoffDeg = 2.0f;
inline constexpr int kHomePushPower = -20;
inline constexpr float kHomeStallDeg = 0.5f;
inline constexpr std::uint32_t kHomeStallWindowMs = 100;
inline constexpr std::uint32_t kHomePushTimeoutMs = 1500;
inline constexpr double kRezeroWindowDeg = 10.0;

}

}
