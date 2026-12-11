#pragma once

#include <cstddef>

namespace subsystems::elevator {

// A lift height (cm above where it boots) and an arm angle (degrees from straight down), as the motors are told.
struct Pose {
    double lift_cm;
    double arm_deg;
};

// The goal being scored on.
enum class Goal { Alliance, Neutral, Center };
inline constexpr std::size_t kGoalCount = 3;

}
