#pragma once

#include <cstdint>

// Bench tuning's stack run (bench/seat_test.cpp), from the 2026-12-11 measurements on the restrung cascade. Lift
// heights are lift motor degrees above the lift's zero, the moment turning the motor starts lifting it. Arm angles are
// arm motor degrees past the front hard stop, where the arm is zeroed pushed down.
namespace config::bench {

// The lift: 66 motor degrees per inch (660 over 10 in). Forced down until it stalls, it sits kLiftSlackDeg under its
// zero: the string's slack between forced down and the start of the rise (-81.6 to 62.4 driven).
inline constexpr double kLiftDegPerIn = 66.0;
inline constexpr double kLiftSlackDeg = 144.0;
// The run's zero sits kRiseAboveZeroDeg over the robot's own (elevator::zero_lift(): where the string relaxes after
// being forced down, -68.4 to 62.4 measured); the run puts the robot's back when it ends, so the presets still fit.
inline constexpr double kRiseAboveZeroDeg = 130.8;
// Moves up always run at kLiftUpPower (a slower finish couldn't lift the loaded lift: runs 318-319). Moves that end
// carrying the lift push to their height, then hold there on the PID. Moves that end in the slack cut the push
// kLiftBrakeEarlyDeg short and brake: with no weight on it the lift spins up to ~2800 deg/s, and stopping at the
// height overshot by ~100 and bounced on the PID for half a second (run 314).
inline constexpr int kLiftUpPower = 127;
inline constexpr double kLiftBrakeEarlyDeg = 90.0;

// Auto-zero: the arm is pushed onto its front stop at kZeroArmPower and the lift down at the lift's down power, each
// until it moves less than its stall step over kStallWindowMs (or kZeroTimeoutMs passes); then the lift comes back up
// to 0.
inline constexpr int kZeroArmPower = 20;
inline constexpr double kArmStallDeg = 0.5;
inline constexpr double kLiftStallDeg = 3.0;
inline constexpr std::uint32_t kStallWindowMs = 100;
inline constexpr std::uint32_t kZeroTimeoutMs = 2500;

// Scoring arm angles. Bottom scoring is past the back limit (config::elevator::kArmMaxDeg) as the code counts it, so
// the run stops there and says so until the two are reconciled.
inline constexpr double kArmBottomScoreDeg = 298.6;
inline constexpr double kArmTopScoreDeg = 201.8;
// The arm motor drops out (runs 302 and 311-320: frozen for 1-9 s, coming back reading 0, or gone all run). While its
// readings are frozen the arm runs blind: in run 320 it kept swinging and slammed into the back stop. The run stops
// when the motor isn't detected on its port; when its readings are frozen (position, speed, voltage and current all
// unchanged for kArmFrozenTicks loop ticks while it is driven over kArmFrozenMinMv, which a live motor never does);
// when its reading vanishes or jumps more than kArmJumpDeg in one step; or when a swing moves it less than
// kArmStuckDeg in kArmStuckMs. On a stop the arm motor is let go (braked on its own encoder), not held on a reading
// that may be wrong.
inline constexpr int kArmFrozenTicks = 5;
inline constexpr double kArmFrozenMinMv = 500.0;
inline constexpr double kArmJumpDeg = 25.0;
inline constexpr double kArmStuckDeg = 0.5;
inline constexpr std::uint32_t kArmStuckMs = 600;

// At bottom scoring the piece's bottom is level with an alliance goal's top at kCupLevelLiftDeg (the 2026-12-11
// reading, 219.6 with the lift's released bottom at -31.2, lined up both a cup-pin's cup and its pin). Pieces hover
// kClearanceIn over what they go onto.
inline constexpr double kCupLevelLiftDeg = 120.0;
inline constexpr double kClearanceIn = 1.0;

// The stack run (Y), on an alliance goal. L1, the preload: the lift up to kPreloadLiftDeg (the pin's bottom
// kClearanceIn over the goal) while the arm swings to bottom scoring; there the right stick can nudge it, and A slams
// it down kPreloadSlamFraction of the way from the hover to the hard stop (forced down, kLiftSlackDeg under 0), then
// brakes. Then a cup-pin for every level up to kTopLevel, from kFirstTopLevel on with the arm at top scoring, each
// starting kStartMarginIn over its measured height below.
inline constexpr double kPreloadLiftDeg = kCupLevelLiftDeg + kClearanceIn * kLiftDegPerIn; // placeholder
inline constexpr double kPreloadSlamFraction = 0.75;
inline constexpr int kTopLevel = 6;
inline constexpr int kFirstTopLevel = 4;
inline constexpr double kStartMarginIn = 2.0;
// Where each cup-pin level drops from on an alliance goal (the user, 2026-12-12): where it was stacked (run 321, read
// with the lift still pushing down: 136.8, 640.8, 33.6 and 451.2 for L2-L5), plus a cup-pin's height over a pin's
// (kCupPinIn - kPinIn), plus kClearanceIn to float above, plus the lift's slack (kLiftSlackDeg). L6's arm motor dropped
// out mid-run, so L6 is L5 plus the L4-L5 step.
inline constexpr double kCupPinIn = 9.75;
inline constexpr double kPinIn = 6.5;
inline constexpr double kL2LiftDeg = 561.3;
inline constexpr double kL3LiftDeg = 1065.3;
inline constexpr double kL4LiftDeg = 458.1;
inline constexpr double kL5LiftDeg = 875.7;
inline constexpr double kL6LiftDeg = 1293.3; // placeholder

// Swings are paced (config::elevator::arm's kPace* speeds, the same as driver control's) and done within kArmArriveDeg
// of their end.
inline constexpr double kArmArriveDeg = 3.0;
inline constexpr std::uint32_t kMoveTimeoutMs = 5000;
inline constexpr std::uint32_t kGripMs = 300;
inline constexpr std::uint32_t kSettleMs = 600;

// Lowering at kLowerPower: kBaselineSkipMs to get going, kBaselineMs to learn the loaded current. While the lift's
// weight drives it down the motors read about 0 mA; once the cup seats they turn the slack on their own, and the higher
// of the two motors' currents rises. Contact is that current kContactRiseMa over the loaded one for kContactHoldMs (run
// 321: it put L2 at 137, where the hand check said 133). The lift brakes there: driving on into the slack's stall pulls
// the claw down past the piece, whose grip is light. If contact isn't found it brakes at the stall (under
// kStallDegPerS for kStallHoldMs), or after kLowerTimeoutMs.
inline constexpr int kLowerPower = 20;
inline constexpr std::uint32_t kBaselineSkipMs = 100;
inline constexpr std::uint32_t kBaselineMs = 200;
inline constexpr double kContactRiseMa = 10.0;
inline constexpr std::uint32_t kContactHoldMs = 40;
inline constexpr double kStallDegPerS = 10.0;
inline constexpr std::uint32_t kStallHoldMs = 100;
inline constexpr std::uint32_t kLowerTimeoutMs = 8000;

// Letting go: the claw opens with the lift braked, and nothing moves for kReleaseMs (the claw drags as it opens). A
// cup-pin first takes up the slack it lowered into, back to kSlackMarginDeg under where contact was (or a full slack
// over the stall), so the lift carries itself without lifting the seated piece. Afterwards, before swinging home, it
// raises the lift to the level's drop height (the arm sits behind the cup, and needs that much room to come back), or
// kRaiseClearIn if contact wasn't found.
inline constexpr std::uint32_t kReleaseMs = 1000;
inline constexpr double kSlackMarginDeg = 10.0;
inline constexpr double kRaiseClearIn = 2.0;

// Abort if the robot pitches or rolls more than kMaxTiltDeg from where it started (the arm's swing rocks it in roll
// with this IMU mounting: 5 deg in run 320).
inline constexpr double kMaxTiltDeg = 5.0;

// The printout: the lowering trace, one sample every kTraceEveryMs.
inline constexpr std::uint32_t kTraceEveryMs = 20;

}
