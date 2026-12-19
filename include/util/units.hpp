#pragma once

// Unit conversions, so no file writes 2.54 or 25.4 by hand.
namespace util {

inline constexpr double kCmPerIn = 2.54;
inline constexpr double kMmPerIn = 25.4;

/** Inches to cm. */
constexpr double in_to_cm(double in) {
    return in * kCmPerIn;
}

/** cm to inches (float, as LemLib takes them). */
constexpr float cm_to_in(float cm) {
    return cm / static_cast<float>(kCmPerIn);
}

}
