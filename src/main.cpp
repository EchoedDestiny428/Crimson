#include "main.h"
#include "autons/autons.hpp"
#include "autons/mechanism.hpp"
#include "autons/preset_tune.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/elevator.hpp"
#include "devices.hpp"
#include "display/controller_hud.hpp"
#include "display/screen.hpp"
#include "subsystems/drive.hpp"
#include "subsystems/elevator/driver.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "subsystems/elevator/swing_test.hpp"
#include "subsystems/side_toggle.hpp"
#include "telemetry/robot_fields.hpp"
#include "util/driver_task.hpp"
// #include "vision/localizer.hpp"
#include <atomic>

namespace elevator = subsystems::elevator;

namespace {

/** One driver-control tick of the mechanisms: the elevator (with the claw) and the side toggles (off the
 * robot in skills). kArmTest runs the arm test, which takes the elevator until it ends. */
void update_mechanisms() {
    if (autons::preset_tune_selected()) {
        autons::preset_tune::update();
        return;
    }
    if (controller.get_digital_new_press(config::controls::kArmTest)) {
        elevator::swing_test::run(elevator::driver::selected_stage(), elevator::driver::goal());
    }
    elevator::driver::update();
    if (!autons::skills_selected()) {
        subsystems::side_toggle::update();
    }
}

/** The controller readout, except during an arm test, which writes its own. */
void update_hud() {
    if (!elevator::swing_test::running()) {
        display::controller_hud::update();
    }
}

/** Ends driver control of the mechanisms. */
void stop_mechanisms() {
    elevator::driver::stop();
    subsystems::side_toggle::stop();
}

std::atomic<bool> skills_running{false};

/**
 * Driver skills (config::driver::kDriverRunsSkills): runs skills with no donut in its own task, as autonomous() would,
 * and returns once it ends, or as soon as the driver presses config::controls::kSkillsTakeover, which removes the task
 * and stops the auton where it is (autons::mech::stop_auton()) so driver control takes over.
 */
void run_skills_until_takeover() {
    elevator::enable();
    elevator::set_rest_lift_cm(config::elevator::kRestLiftCm);
    skills_running = true;
    pros::Task skills([] {
        autons::run_skills();
        skills_running = false;
    });
    while (skills_running) {
        if (controller.get_digital_new_press(config::controls::kSkillsTakeover)) {
            skills.remove();
            skills_running = false;
            autons::mech::stop_auton();
            return;
        }
        pros::delay(config::driver::kLoopMs);
    }
}

}

/**
 * Runs once at power-on: devices, odometry (at the selected auton's start), the elevator (and the lift's zero at the
 * bottom), the side toggles, the logger and the screen.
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
    // vision::localizer::start();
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
    elevator::set_rest_lift_cm(config::elevator::kRestLiftCm);
    autons::run_selected();
}

/**
 * Driver control: with config::driver::kDriverRunsSkills, skills with no donut runs first (driver skills), until it
 * ends or the driver presses config::controls::kSkillsTakeover (run_skills_until_takeover()). Then odometry back at
 * the selected auton's start (not where the auton ended), the drive coasting, the lift zeroed again at the bottom (at
 * power-on the robot may be disabled, so that zero can't force it down) and then homed to its rest height
 * (config::elevator::kRestLiftCm; the carry height with a piece held), the mechanisms
 * and the HUD in their own tasks, the drive here on the main task.
 */
void opcontrol() {
    if (config::driver::kDriverRunsSkills) {
        run_skills_until_takeover();
    }
    logger.begin_run("driver", false);
    chassis.cancelAllMotions();
    autons::place_at_start();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    elevator::enable();
    elevator::zero_lift();
    elevator::set_rest_lift_cm(config::elevator::kRestLiftCm);
    elevator::home();
    elevator::driver::start(autons::skills_selected());
    const bool tuning = autons::preset_tune_selected();
    if (tuning) {
        autons::preset_tune::start();
    }
    util::start_driver_task("Mechanisms", update_mechanisms, stop_mechanisms);
    if (!tuning) {
        util::start_driver_task("HUD", update_hud);
    }

    std::uint32_t now = pros::millis();
    while (true) {
        subsystems::drive::update();
        pros::Task::delay_until(&now, config::driver::kLoopMs);
    }
}
