#pragma once

#include "pros/abstract_motor.hpp"
#include <cstdint>

// Wiring: every port, every motor's cartridge, and the motor current limit. A negative port reverses that motor.
namespace config::ports {

inline constexpr std::int8_t kVision = 5;
inline constexpr std::int8_t kImu = 13;

inline constexpr std::int8_t kLeftDriveA = -17;
inline constexpr std::int8_t kLeftDriveB = -18;
inline constexpr std::int8_t kRightDriveA = 19;
inline constexpr std::int8_t kRightDriveB = 20;

inline constexpr std::int8_t kVerticalOdom = 12;
inline constexpr std::int8_t kHorizontalOdom = -16;

inline constexpr std::int8_t kLiftA = 10;
inline constexpr std::int8_t kLiftB = -9;

inline constexpr std::int8_t kArm = 7;

// One 5.5 W motor per side, spun together. Negate one to reverse which way that side spins.
inline constexpr std::int8_t kSideToggleLeft = 2;
inline constexpr std::int8_t kSideToggleRight = -3;

// ADI port of the claw's piston.
inline constexpr char kClawPiston = 'A';
// ADI port of the lift's limit switch, pressed with the lift at the bottom.
inline constexpr char kLiftLimit = 'B';

inline constexpr pros::MotorGears kDriveGears = pros::MotorGears::blue;
inline constexpr pros::MotorGears kLiftGears = pros::MotorGears::blue;
inline constexpr pros::MotorGears kArmGears = pros::MotorGears::red;
// 5.5 W motors have a fixed 200 rpm gearbox, so this only names it.
inline constexpr pros::MotorGears kSideToggleGears = pros::MotorGears::green;

// The V5 maximum, set explicitly on every 11 W motor. The side toggle's 5.5 W motors keep their own limit.
inline constexpr std::int32_t kMotorCurrentLimitMa = 2500;

}
