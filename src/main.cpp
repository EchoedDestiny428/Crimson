#include "main.h"
#include "autons/autons.hpp"
#include "config/driver.hpp"
#include "config/drivetrain.hpp"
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

/** Runs once at power-on: devices, odometry, the elevator, the side toggles, the logger, the screen and the camera. */
void initialize() {
    controller.clear();
    init_devices();
    dashboard.initialize();
    dashboard.show_status("CALIBRATING");

    subsystems::drive::calibrate();
    chassis.setPose(config::drivetrain::kStartXIn, config::drivetrain::kStartYIn, config::drivetrain::kStartHeadingDeg);
    elevator::init();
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
    autons::run_selected();
}

/** Driver control: the mechanisms and the HUD in their own tasks, the drive here on the main task. */
void opcontrol() {
    logger.begin_run("driver", false);
    chassis.cancelAllMotions();
    elevator::enable();
    util::start_driver_task("Mechanisms", update_mechanisms, stop_mechanisms);
    util::start_driver_task("HUD", display::controller_hud::update);

    std::uint32_t now = pros::millis();
    while (true) {
        subsystems::drive::update();
        pros::Task::delay_until(&now, config::driver::kLoopMs);
    }
}
