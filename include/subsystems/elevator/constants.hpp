#pragma once

// Shared by the elevator extension and arm pivot.

#include <array>
#include <cmath>

namespace subsystems::elevator::constants {

// Geometry and gearing.
inline constexpr double kArmLengthCm = 29.0;                         // arm pivot axis to claw
inline constexpr double kArmPivotMotorRotationsPerArmRotation = 1.0; // direct drive
inline constexpr double kExtensionMotorRotationsPerCm = (1100.0 / 360.0) / 33.0; // measured: 1100 motor deg raises it 33 cm (10.8 cm/rev)
// Lift rotation sensor on the center of the elevator shaft, 1:1 with the motor output (2026-12-04). The PID reads it
// in motor degrees, so the cm math above stays put. 100 centidegrees = 1 motor degree. Up reads positive.
inline constexpr double kExtensionRotationCentidegPerMotorDeg = 100.0;

// Commanded speeds (motor rpm).
inline constexpr int kExtensionMaxRpm = 600;
inline constexpr int kExtensionDownPower = 89; // 70% of 127: the lift never comes down faster than this

// Lower hardstop: the arm rests on it at every power-on, so the encoder's zero is this angle,
// and homing drives into it. TODO: 25 is a placeholder until the real angle is measured.
// The pivot height and setpoints are still from the 32 deg / 29 cm solve.
inline constexpr double kArmHardstopDeg = 25.0;
inline constexpr double kArmStartDeg = kArmHardstopDeg;
inline constexpr double kClawStartHeightCm = 15.0;  // claw height above the ground
inline constexpr double kPivotStartHeightCm = 39.6; // arm pivot height above the ground (15 + 29 * cos(32))
// Slack adjustment: every scoring arm setpoint is commanded this many degrees closer to
// straight up (180) than planned: behind the pivot (angles over 180) the slack lets the claw
// sag toward more angle, so it is commanded to less angle to end where it was meant to.
inline constexpr double kArmSlackAdjustmentDeg = 3.5;
// The piece releases this far toward the robot's front from the arm tip, so behind the
// pivot only once arm length * sin(arm) < -kClawReleaseOffsetCm: arm >= 180 + asin(7 / 29)
// = 194.0 deg. Straight up (180) would drop it 7 cm in front of the pivot.
inline constexpr double kClawReleaseOffsetCm = 7.0;

// Driver scoring stages, all behind (reverse scoring) except L7 (in front): {lift cm, arm deg from straight down}.
// The arm has two hard scoring angles, mirrored about horizontal behind (270 deg), so the
// claw is the same distance behind the pivot at both (29 * sin(40) - 7 = 15.2 cm) and the
// piece releases in the same spot; the lift makes up the rest of the height.
//   L1-L2 at kArmScoreLowDeg (312): claw tip about 20 cm up with the lift down.
//   L3+ at kArmScoreHighDeg (228): claw tip about 59 cm up with the lift down.
// Lift = release height - that tip height, plus about 5 cm found on the robot (the lifts below
// are the measured ones). L1 can't go lower than the low angle's ~20 cm.
// Release heights (alliance goal): L1 17.5 cm (the first pin alone), L2 36 cm, then
// +17 cm per stage. L3 (53 cm) is about what the high angle already reaches with the lift
// down, so it uses the high angle with no lift.
inline constexpr double kArmScoreLowDeg = 312.0;
inline constexpr double kArmScoreHighDeg = 228.0;
struct Setpoint {
    double lift_cm;
    double arm_deg;
};
inline constexpr std::array<Setpoint, 8> kStageSetpoints{{
    {0.0, 30.0},               // home / intake: PID to 30 deg, then pushed onto the hardstop
    {3.0, kArmScoreLowDeg},    // L1  20.5 cm (lift 3 cm up: new-robot found 0 / 17.5 cm too low)
    // Live pose L 22 / A 307.8 (2026-12-05). Past 270, so only the 3.5 deg slack is added: it sits at 307.8.
    {22.0, 311.3},             // L2
    // L3-L6 are the driver's tuned presets (2026-12-03), now the base for driver, skills and the 15 s auton alike:
    // L3 1 in higher, L4 1 cm lower with the chain bar 1 deg toward vertical, L5 and L6 2 in lower.
    {4.54, kArmScoreHighDeg},          // L3  57.5 cm (was 2.54)
    {17.3, kArmScoreHighDeg - 1.0},    // L4 (2026-12-05)
    {33.8 - 2 * 2.54 + 2.0, kArmScoreHighDeg}, // L5  83.9 cm (was 28.72)
    {50.8 - 2 * 2.54, kArmScoreHighDeg}, // L6  98.9 cm (was 50.8)
    // L7 from the FRONT (2026-12-02), so the driver can back straight away after scoring: the chain bar forward and up at
    // 155 deg (claw ~6.2 in ahead of the robot's centre, over the goal with the robot's front against it), the lift
    // making up the height. Same claw-tip height as the old behind L7 (67.8 at 228): 39.6 + 60.9 - 29 cos 155 = 126.8.
    // Chain bar 5 deg closer to vertical (2026-12-03, was 155): tip 127.7 cm, 2.3 cm less far forward.
    // Another 3 deg closer (2026-12-04, was 160).
    {60.9, 163.0},             // L7 121.0 cm, in front
}};
inline constexpr int kTopStage = static_cast<int>(kStageSetpoints.size()) - 1;
// Autons' L3 on an alliance goal (macros::stage(3, 0)), the match auton's cup pin 2: the claw at the low angle (312)
// with the lift up, instead of lift 0 at the high arm (2026-12-02). Lift 37 at 312 is L3's release height at the low
// angle (L2's 20 + 17 per stage, the one tried for a day on 2026-12-01); kAllianceL3LowerCm less, to get it closer to
// the post. The high-arm version swung 228 overshot to ~233 (runs 142 / 144). Neutral goals keep L3 at the high arm
// (see kNeutralL3ArmDeg). Driver control's alliance L3 uses it too, and it's 1 in higher like the other L3s
// (2026-12-03): 36.5 cm. Chain bar 5 deg less (2026-12-05): sits at 303.5, was 308.5. L1 stays at 312.
// Lift 2 cm higher (2026-12-05): 38.5 cm.
inline constexpr double kAllianceL3LowerCm = 3.0;
inline constexpr Setpoint kAllianceL3Setpoint{37.0 - kAllianceL3LowerCm + 2.54 + 2.0, kArmScoreLowDeg - 5.0};
// Neutral goals (tier 1), as tuned on the 15 s auton (2026-12-02): the lift kNeutralLiftTrimCm (0.75 in) under the usual
// kGoalTierStepCm offset, and L3 another kNeutralL3LowerCm lower with the chain bar at kNeutralL3ArmDeg (228's fast
// swing overshoots). Driver control's neutral stages use them too (2026-12-03).
inline constexpr double kNeutralLiftTrimCm = 0.75 * 2.54;
inline constexpr double kNeutralL3LowerCm = 2.0;
inline constexpr double kNeutralL3ArmDeg = kArmScoreHighDeg - 7.0;
// Driver control only (2026-12-03): every high-angle stage (chain bar between vertical and horizontal behind, 180-270)
// gets kDriverHighAngleExtraSlackDeg more slack adjustment toward vertical.
inline constexpr double kDriverHighAngleExtraSlackDeg = 1.0;
// The chain bar vertical (straight up) is kArmVerticalDeg: going to L6 it waits there until the lift reaches L6 (or
// kL6ArmWaitMs passes), then swings back; scoring L7, once the claw has opened it goes vertical while the lift comes
// down and stays there (the driver homes with B once they've driven out).
inline constexpr double kArmVerticalDeg = 180.0;
inline constexpr int kL6ArmWaitMs = 3000;
// Scoring (L1 release): after the claw opens, wait this long and raise the lift this far.
inline constexpr int kOuttakeRaiseDelayMs = 300;
inline constexpr double kOuttakeRaiseCm = 11.0;
// L6 goes to at least this (L7's lift) before the chain bar starts home. L5 climbs only a third of that gap.
// The lift stays there until the bar passes vertical, then comes down. A goal already higher keeps its lift.
inline constexpr double kHighScoreReturnLiftCm = 60.9;
// Clamping the claw (L2 or X) raises the lift to at least this height, kClampLiftDelayMs after
// the clamp, so the cup doesn't drag on the floor. It doesn't change the selected stage.
inline constexpr double kClampLiftCm = 9.0;
inline constexpr int kClampLiftDelayMs = 200;
// Holding a piece (claw closed), home never brings the lift below this (cm), so a cup-pin hanging from the claw stays
// off the floor. Closing the claw at home raises the lift to it, kCarryDelayMs later so the claw has hold of the piece
// first; opening the claw at home brings it straight back to 0. (new-robot has the same idea at 9 cm after 200 ms.)
inline constexpr double kCarryLiftCm = 10.0;
// The autons' carry height (macros' aim / aim_lift / swing_arm / home_clear_async, and the match auton's lift after a
// grab): lower than driver control's, so the claw is back down sooner for the next pin (the user, 2026-11-30: "after
// grabbing a pin go up 5 cm").
inline constexpr double kAutonCarryLiftCm = 5.0;
inline constexpr int kCarryDelayMs = 500;
// Right cycles the goal: neutral = alliance + 7 cm of lift, center = alliance + 14.
inline constexpr double kGoalTierStepCm = 7.0;

// Unit conversions.
constexpr double extension_cm_to_motor_deg(double cm) {
    return cm * kExtensionMotorRotationsPerCm * 360.0;
}

constexpr double extension_motor_deg_to_cm(double motor_deg) {
    return motor_deg / 360.0 / kExtensionMotorRotationsPerCm;
}

// The arm pivot motor is tared at startup, so motor 0 is the starting angle (kArmStartDeg).
constexpr double arm_deg_to_motor_deg(double arm_deg) {
    return (arm_deg - kArmStartDeg) * kArmPivotMotorRotationsPerArmRotation;
}

constexpr double arm_motor_deg_to_deg(double motor_deg) {
    return motor_deg / kArmPivotMotorRotationsPerArmRotation + kArmStartDeg;
}

}
