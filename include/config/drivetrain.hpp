#pragma once

#include "util/units.hpp"
#include <cstdint>

// Drivetrain tuning: geometry, LemLib's PID, odometry, and the chassis's goal pushes and donuts. PointWeaver leaves any
// donut or goal-push setting that equals the defaults here out of the code it writes, so its own defaults
// (src/editor/types.ts) must match them.
namespace config::drivetrain {

// Measured on this robot.
inline constexpr float kTrackWidthIn = util::cm_to_in(28.5f);
inline constexpr float kDriveRpm = 360.0f;
// LemLib's horizontal drift for omni-wheel drives.
inline constexpr float kHorizontalDrift = 2.0f;
inline constexpr float kTrackingWheelDiameterIn = 2.0f;
inline constexpr float kVerticalWheelOffsetIn = 0.0f;
inline constexpr float kHorizontalWheelOffsetIn = 1.4f;
// The IMU's rotation times this is the robot's real rotation (motion/scaled_imu.hpp). Measured by hand-spinning whole
// turns (2026-12-08/09): 10 turns read 3577 cw and 3580 / 3581 ccw, 15 cw 5369.3, 9 cw 3229, 5 ccw 1793, so the IMU reads
// 0.52% low either way (no direction dependence). Uncorrected that is 0.6 deg per 120 deg turned, 1.4 deg per 270. 1.0
// turns the correction off.
inline constexpr double kImuScale = 1.0052;

// The tracking wheels report every 5 ms instead of the default 10: at 10 they changed only every 20 ms and a few ms
// behind the IMU, which LemLib pairs them with, so fast turns drifted.
inline constexpr std::uint32_t kOdomDataRateMs = 5;

// Where the robot's turning centre starts, and its heading, in the field frame (constants/field.hpp), for an auton
// with no start of its own (None); the rest start at their auton's start_pose() (autons::place_at_start(), at
// power-on, on picking one, at auton start and at driver start). Heading must be right: the IMU only knows how far
// it has turned since.
inline constexpr double kStartXIn = 72.0;
inline constexpr double kStartYIn = 72.0;
inline constexpr double kStartHeadingDeg = 0.0;

// LemLib's lateral and angular controllers, field for field as lemlib::ControllerSettings takes them.
struct ControllerTuning {
    float kp;
    float ki;
    float kd;
    float windup_range;
    float small_error;
    float small_error_timeout_ms;
    float large_error;
    float large_error_timeout_ms;
    float slew;
};
// Large-error timeouts of 200 / 150 ms end stops that stall just short (inside 1 in / 3 deg, never reaching 0.2 in /
// 1 deg) without sitting still for half a second.
inline constexpr ControllerTuning kLinear{9.5f, 0.0f, 12.0f, 1.0f, 0.2f, 100.0f, 1.0f, 200.0f, 40.0f};
inline constexpr ControllerTuning kAngular{5.5f, 0.0f, 40.0f, 3.0f, 1.0f, 50.0f, 3.0f, 150.0f, 0.0f};

// Goal centre to robot centre with the robot's front, or back, pressed against a goal.
inline constexpr float kGoalResetFrontIn = util::cm_to_in(15.0f);
inline constexpr float kGoalResetBackIn = util::cm_to_in(18.2f);

// setPoseFromGoal's defaults (GoalPoseParams): push toward the goal at this power for up to this long, count the robot
// as against the goal below this speed, and skip any reset that would move the pose further than this. At 2 in/s, not
// 1, goal pushes that creep against the goal end 0.3 s sooner with the pose within 0.2 in of the slower stop.
inline constexpr int kGoalPushPower = 40;
inline constexpr int kGoalPushTimeoutMs = 500;
inline constexpr float kGoalStillInPerS = 2.0f;
inline constexpr float kGoalMaxCorrectionIn = 10.0f;

// pushUntilStopped: below kPushStillInPerS (its default) for kPushStoppedMs, after at least kPushMinMs of pushing, the
// robot is against something.
inline constexpr float kPushStillInPerS = 1.0f;
inline constexpr std::uint32_t kPushStoppedMs = 60;
inline constexpr std::uint32_t kPushMinMs = 80;
// setPoseFromGoal's fallback: a push that timed out still resets if raw odometry moved under kPushFallbackNetIn over
// its last kPushFallbackWindowMs and the correction is at most kPushFallbackMaxCorrectionIn. A robot rocking against a
// goal moves about 0.16 in in that time; a real miss at 40/127 moves 3 in or more.
inline constexpr float kPushFallbackNetIn = 0.5f;
inline constexpr std::uint32_t kPushFallbackWindowMs = 200;
inline constexpr float kPushFallbackMaxCorrectionIn = 2.0f;

// The donut's default split (DonutParams): at full turn one side drives +127 and the other -25. At 127/35 the robot
// walked off the goal; at 127/25 it stays within 7.8 in of the goal centre (7.17 seated).
inline constexpr int kDonutFastSpeed = 127;
inline constexpr int kDonutSlowSpeed = 25;
// A donut's re-anchor only applies if the IMU heading ended within kDonutReanchorMaxDeg of the target and the goal
// odometry implies moved under kDonutReanchorMaxDriftIn.
inline constexpr float kDonutReanchorMaxDeg = 10.0f;
inline constexpr float kDonutReanchorMaxDriftIn = 2.0f;
// Once the heading error changes sign inside this window, the donut is settling and stops forcing its direction.
inline constexpr float kDonutSettleWindowDeg = 90.0f;
// Stall rescue (DonutParams::stallInner): from kDonutStallAfterMs in, a heading that moved under kDonutStallDeg over
// kDonutStallWindowMs (25 deg/s) at full split boosts the inner side for kDonutStallBoostMs. With DonutParams::kP set
// it only starts more than kDonutStallPdMinErrorDeg out. It is a jam, not a slip, only while the outer side's motors
// average under kDonutStallOuterMaxRpm: a jam holds them at 0-74 rpm, a slip spins them at 360-440.
inline constexpr std::uint32_t kDonutStallAfterMs = 300;
inline constexpr std::uint32_t kDonutStallWindowMs = 150;
inline constexpr float kDonutStallDeg = 3.75f;
inline constexpr std::uint32_t kDonutStallBoostMs = 250;
inline constexpr float kDonutStallPdMinErrorDeg = 10.0f;
inline constexpr double kDonutStallOuterMaxRpm = 150.0;
// DonutParams::exitHold ends once the turn is slower than this.
inline constexpr float kDonutExitHoldRateDegPerS = 20.0f;
// Without an IMU reading, the turn rate comes from the heading change over at least this long.
inline constexpr std::uint32_t kDonutRateWindowMs = 30;

}
