#pragma once

#include <cstdint>

// Vision tuning: the camera's calibration and mount, how its estimate feeds odometry, and the localizer's, pose
// filter's and tag solver's thresholds.
namespace config::vision {

// How old a picture is by the time the code reads it: each picture is solved with odometry from that moment, then moved
// forward by however far odometry has driven since. Measured on the robot at 254 ms overall (218-276 ms across turning
// and driving speeds), so about 250 +- 25 ms. Keep it under the localizer's odometry history (1.28 s).
inline constexpr std::uint32_t kCameraLatencyMs = 250;

// Camera readings further than this (robot centre to the tag) are ignored. Against odometry they were within about 1 in
// up to 20 in, and about 2.5 in at 20-28 in, where the tag is only 6-8 px tall.
inline constexpr double kCameraMaxRangeIn = 20.0;

// The camera feed slides odometry toward the localizer's estimate (odometry plus camera fixes, weighted by how sure
// each is), x and y only; the IMU keeps heading. It moves at most kCameraFeedInPerS, so a motion in progress sees a
// slow drift and never a jump; only while the estimate is within kCameraFeedMaxIn of odometry (further is more likely
// the camera locked onto the twin goal); and leaves gaps under kCameraFeedDeadbandIn alone. The 2026-12-11 log analysis
// found it changes odometry very little; it stays on. false: the camera keeps its own estimate only (the dashboard and
// log still show it, and reset_odometry() can still apply it). The odometry check turns it off
// (vision::localizer::detach_odometry()).
inline constexpr bool kCameraFeedsOdometry = true;
inline constexpr double kCameraFeedInPerS = 3.0;
inline constexpr double kCameraFeedMaxIn = 6.0;
inline constexpr double kCameraFeedDeadbandIn = 0.05;

// Lens height above the tiles, measured to the middle of the lens glass. With one tag in view, range comes mostly from
// this number. Stay well clear of the tag heights (37.8, 101.8 and 178.0 mm): level with a tag, range is unusable.
inline constexpr double kCameraHeightMm = 282.5;

// Focal lengths and image centre in pixels. kFocalYPx and kCenterYPx were fitted together from the centre tag at
// 35-65 cm and a red goal tag at 47-66 cm; kCenterXPx is the column the centre tag sits in when the camera is square to
// it; kFocalXPx comes from sliding the camera 10 cm either side of the centre tag at 56 cm.
inline constexpr double kFocalXPx = 233.0;
inline constexpr double kFocalYPx = 219.0;
inline constexpr double kCenterXPx = 170.0;
// Fitted with the camera level, so it also absorbs any small tilt that mount had (1 deg moves it about 3.8 px). Leave
// it alone when changing kCameraPitchDeg.
inline constexpr double kCenterYPx = 115.3;

// How far the lens points below level. Tune this, not kCenterYPx, against taped-out distances. Fitted on the robot from
// the turning centre 17, 24 and 31 in from a neutral and an alliance goal: all six tag rows agree on 41.2 deg within
// 0.9 deg, and ranges then come out within 0.3 in.
inline constexpr double kCameraPitchDeg = 41.2;

// Where the lens sits relative to the robot's turning centre (ahead, negative is behind; right), and which way it
// faces, clockwise from the robot's front (180 looks out the back). The solver fits the lens, then steps back to the
// turning centre with these.
inline constexpr double kCameraForwardIn = -5.5;
inline constexpr double kCameraRightIn = 0.0;
inline constexpr double kCameraYawDeg = 180.0;

// The localizer reads the camera this often, and shows a lock for this long after its last accepted picture.
inline constexpr std::uint32_t kCameraReadMs = 30;
inline constexpr std::uint32_t kLockHoldMs = 500;
// How unsure the estimate starts: at boot, and after a setPose the code made on purpose. Contact resets land within
// about half an inch, so after one a camera reading only nudges the pose; the uncertainty grows again as the robot
// drives, and the camera gets more say the further it goes. At 100 mm, one reading from 27 in away moved the pose 1.1
// in the wrong way.
inline constexpr double kBootSigmaMm = 300.0;
inline constexpr double kResetSigmaMm = 19.0;
// A picture is only used if the robot was nearly still from kStillLeadMs before it was taken until now: slower than
// kStillMaxInPerS and kStillMaxDegPerS. One taken at 25-30 in/s and 55 deg/s slid the pose 0.6 in the wrong way.
inline constexpr std::uint32_t kStillLeadMs = 50;
inline constexpr double kStillMaxInPerS = 2.0;
inline constexpr double kStillMaxDegPerS = 15.0;
// reset_odometry(): odometry moving more than this from where the robot stopped restarts its still clock.
inline constexpr double kResetStillDriftIn = 0.25;
inline constexpr double kResetStillTurnDeg = 1.0;

// Pose filter. The heading's uncertainty at a reset.
inline constexpr double kStartHeadingSigmaDeg = 3.0;
// Odometry drift: variance grows by this many mm^2 per mm driven, about 30 mm (3%) after a metre and 42 mm after two.
// A guess to tune from logs (camera minus odometry while driving).
inline constexpr double kOdomDriftMm2PerMm = 0.9;
// The floor on drift with time, so the estimate never gets so sure of itself that a real correction can't get in.
inline constexpr double kPositionDriftMmPerRootS = 10.0;
inline constexpr double kHeadingDriftDegPerRootS = 0.1;
// A camera fix's position uncertainty: kBaseSigmaMm plus kSigmaPerRange of its range, scaled by kManyGoalsSigmaScale
// when it saw two or more goals; and its heading uncertainty when it measured heading.
inline constexpr double kBaseSigmaMm = 20.0;
inline constexpr double kSigmaPerRange = 0.05;
inline constexpr double kManyGoalsSigmaScale = 0.5;
inline constexpr double kYawSigmaDeg = 1.0;
// Fixes further than kGateSigmas from the estimate are rejected; kRelockFrames rejected fixes in a row within
// kRelockRadiusMm of each other move the estimate there anyway.
inline constexpr double kGateSigmas = 4.0;
inline constexpr int kRelockFrames = 5;
inline constexpr double kRelockRadiusMm = 200.0;

// Tag solver gates. A tag is only used if it is at least kMinTagHeightPx tall and seen within kMaxObliqueDeg of square
// on; a seen tag matches a predicted one within kMatchRadiusPx.
inline constexpr double kMinTagHeightPx = 2.0;
inline constexpr double kMaxObliqueDeg = 75.0;
inline constexpr double kMatchRadiusPx = 100.0;
// A fit is kept if its error is at most kMaxErrorPx, its heading is within kMaxYawCorrectionDeg of the robot's, and the
// pose is legal: inside the field plus kFieldMarginMm and no closer than kGoalKeepoutMm to a goal.
inline constexpr double kMaxErrorPx = 3.0;
inline constexpr double kMaxYawCorrectionDeg = 20.0;
inline constexpr double kFieldMarginMm = 75.0;
inline constexpr double kGoalKeepoutMm = 100.0;
// Two fits within kRivalMarginPx of each other's error but more than kMaxYawSpreadDeg apart in heading are ambiguous.
inline constexpr double kRivalMarginPx = 0.3;
inline constexpr double kMaxYawSpreadDeg = 1.0;
// Fits within kMergeRadiusMm of each other count as one.
inline constexpr double kMergeRadiusMm = 150.0;
// Points closer to the lens than kMinDepthMm, or rays pointing less than kMinForwardRay forward, can't be projected.
inline constexpr double kMinDepthMm = 50.0;
inline constexpr double kMinForwardRay = 0.05;

}
