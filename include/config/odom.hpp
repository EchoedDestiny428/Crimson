#pragma once

namespace config {

// Tracking wheels: their diameter, and how far each sits from the robot's turning centre (LemLib's offsets). The
// offsets were measured on the new bot (newbot-localization); the diameter is the nominal 2 in. The debug branch's
// calibration screen (debug/calibration.cpp) shows what to measure them against.
inline constexpr float kTrackingWheelDiameterIn = 2.0f;
inline constexpr float kVerticalWheelOffsetIn = 0.0f;
inline constexpr float kHorizontalWheelOffsetIn = 1.4f;

}
