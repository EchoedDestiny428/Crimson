#pragma once

#include "pros/abstract_motor.hpp"
#include <cstdint>

// Wiring: every port, every motor's cartridge, and the motor current limit. A negative port reverses that motor.
namespace config::ports {

// inline constexpr std::int8_t kVision = 0
// The robot drives on this one since run 58 (2026-12-31): flat on the red wall after a run it read 179 deg, and the old
// one on port 4 read 172.
inline constexpr std::int8_t kImu = 20;
// The old inertial, only logged. Fine unplugged.
inline constexpr std::int8_t kImu2 = 4;

inline constexpr std::int8_t kLeftDriveA = -6; //changed
inline constexpr std::int8_t kLeftDriveB = -13; //changed
inline constexpr std::int8_t kRightDriveA = 11; // changed
inline constexpr std::int8_t kRightDriveB = 5; //changed

// Changed to port 7 (was 12).
inline constexpr std::int8_t kVerticalOdom = 7; //changed
inline constexpr std::int8_t kHorizontalOdom = -12;

inline constexpr std::int8_t kLiftA = 2; //changed
inline constexpr std::int8_t kLiftB = -10; //

inline constexpr std::int8_t kArm = 14; // chagned


// One 5.5 W motor per side, spun together. Negate one to reverse which way that side spins.
// Port 9, not reversed (was 2).
inline constexpr std::int8_t kSideToggleLeft = -3; // rewired 2026-12-30 (was 9), reversed: it spun the wrong way
inline constexpr std::int8_t kSideToggleRight = -9; // rewired 2026-12-30 (was -3)

// ADI port of the claw's piston.
inline constexpr char kClawPiston = 'H';

inline constexpr pros::MotorGears kDriveGears = pros::MotorGears::blue;
inline constexpr pros::MotorGears kLiftGears = pros::MotorGears::green;
inline constexpr pros::MotorGears kArmGears = pros::MotorGears::red;
// 5.5 W motors have a fixed 200 rpm gearbox, so this only names it.
inline constexpr pros::MotorGears kSideToggleGears = pros::MotorGears::green;

// The V5 maximum, set explicitly on every 11 W motor. The side toggle's 5.5 W motors keep their own limit.
inline constexpr std::int32_t kMotorCurrentLimitMa = 2500;

}
