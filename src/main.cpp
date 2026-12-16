#include "main.h"
#include "autons/autons.hpp"
#include "bench/pose_check.hpp"
#include "config/driver.hpp"
#include "devices.hpp"
#include "display/controller_hud.hpp"
#include "display/screen.hpp"
#include "subsystems/drive.hpp"
#include "subsystems/elevator/driver.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "subsystems/side_toggle.hpp"
#include "telemetry/robot_fields.hpp"
#include "util/driver_task.hpp"
#include "vision/localizer.hpp"

namespace elevator = subsystems::elevator;

namespace {

/** One driver-control tick of the mechanisms: the elevator (with the claw) and the side toggles. */
void update_mechanisms() {
    elevator::driver::update();
    subsystems::side_toggle::update();
}

/** Ends driver control of the mechanisms. */
void stop_mechanisms() {
    elevator::driver::stop();
    subsystems::side_toggle::stop();
}

}

/**
 * Runs once at power-on: devices, odometry (at the selected auton's start), the elevator (and the lift's zero at the
 * bottom), the side toggles, the logger, the screen and the camera.
 */
void initialize() {
    controller.clear();
    init_devices();
    dashboard.initialize();
    dashboard.show_status("CALIBRATING");

    subsystems::drive::calibrate();
    autons::place_at_start();
    elevator::init();
    elevator::zero_lift();
    subsystems::side_toggle::init();
    telemetry::register_robot_fields();
    logger.start();

    display::screen::start();
    vision::localizer::start();
}

/** Disabled: the arm coasts, the lift holds, and the screen offers the auton selector. */
void disabled() {
    elevator::disable();
    autons::select();
}

/** Competition switch connected: the auton selector. */
void competition_initialize() {
    autons::select();
}

/** Runs the selected auton. */
void autonomous() {
    elevator::enable();
    elevator::set_rest_lift_cm(0.0);
    autons::run_selected();
}

/**
 * Driver control: odometry back at the selected auton's start (not where the auton ended), the drive coasting, the lift
 * zeroed again at the bottom (at power-on the robot may be disabled, so that zero can't force it down) and then homed
 * to its driver rest height (config::driver::kRestLiftCm; the carry height with a piece held), the mechanisms and the
 * HUD in their own tasks, the drive here on the main task.
 */
void opcontrol() {
    if (config::driver::kPoseCheckMode) {
        logger.begin_run("posecheck", false);
        chassis.cancelAllMotions();
        bench::pose_check::start();
        std::uint32_t now = pros::millis();
        while (true) {
            subsystems::drive::update();
            bench::pose_check::tick();
            pros::Task::delay_until(&now, config::driver::kLoopMs);
        }
    }
    logger.begin_run("driver", false);
    chassis.cancelAllMotions();
    autons::place_at_start();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    elevator::enable();
    elevator::zero_lift();
    elevator::set_rest_lift_cm(config::driver::kRestLiftCm);
    elevator::home();
    util::start_driver_task("Mechanisms", update_mechanisms, stop_mechanisms);
    util::start_driver_task("HUD", display::controller_hud::update);

    std::uint32_t now = pros::millis();
    while (true) {
        subsystems::drive::update();
        pros::Task::delay_until(&now, config::driver::kLoopMs);
    }
}
