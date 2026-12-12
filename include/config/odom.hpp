#pragma once

namespace config {

// Tracking wheels: their diameter, and how far each sits from the robot's turning centre (LemLib's offsets). The
// offsets were measured on the new bot (newbot-localization); the diameter is the nominal 2 in.
inline constexpr float kTrackingWheelDiameterIn = 2.0f;
inline constexpr float kVerticalWheelOffsetIn = 0.0f;
inline constexpr float kHorizontalWheelOffsetIn = 1.4f;

// The IMU's rotation times this is the robot's real rotation (motion/scaled_imu.hpp). Measured by hand-spinning whole
// turns on the debug branch's calibration screen (2026-12-08/09): 10 turns read 3577 cw and 3580 / 3581 ccw, 15 cw
// 5369.3, 9 cw 3229, 5 ccw 1793, so the IMU reads 0.52% low either way (no direction dependence). Uncorrected that is
// 0.6 deg per 120 deg turned, 1.4 deg per 270. 1.0 turns the correction off.
inline constexpr double kImuScale = 1.0052;

}
