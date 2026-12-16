#pragma once

#include "api.h"
#include "display/dashboard.hpp"
#include "lemlib/api.hpp"
#include "motion/chassis.hpp"
#include "motion/scaled_imu.hpp"
#include "telemetry/logger.hpp"

// Every device on the robot, built from config/ports.hpp and config/drivetrain.hpp. Outside its own subsystem, a
// device is only read (the logger, the motor-temperature readout). PointWeaver's route code calls `chassis` by name.
extern pros::Controller controller;
extern crimson::ScaledImu imu; // rotation scaled by config::drivetrain::kImuScale for odometry
extern display::Dashboard dashboard;
extern telemetry::Logger logger;

extern pros::MotorGroup left_motors;
extern pros::MotorGroup right_motors;
extern pros::MotorGroup lift_motors;
extern pros::MotorGroup arm_motor;
extern pros::MotorGroup side_toggle_motors;
extern pros::Rotation vertical_odom;
extern pros::Rotation horizontal_odom;
extern pros::adi::Pneumatics claw_piston;
extern pros::adi::DigitalIn lift_limit;

extern crimson::Chassis chassis;

void init_devices();
