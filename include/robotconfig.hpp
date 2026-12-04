#pragma once

#include "api.h"
#include "display/dashboard.hpp"
#include "lemlib/api.hpp"
#include "motion/chassis.hpp"
#include "telemetry/logger.hpp"

extern pros::Controller controller;
extern pros::Imu imu;
extern display::Dashboard dashboard;

extern pros::MotorGroup left_motors;
extern pros::MotorGroup right_motors;
extern pros::MotorGroup extension_motors;
extern pros::Rotation extension_rotation; // on the lift shaft; the lift PID reads this, not the motor encoders
extern pros::MotorGroup arm_pivot_motor;
extern pros::MotorGroup side_toggle_motors; // left and right side toggle
extern telemetry::Logger logger;
extern pros::Rotation vertical_odom;
extern pros::Rotation horizontal_odom;

extern pros::adi::Pneumatics claw_piston;

extern crimson::Chassis chassis;

void apply_motor_config();
