#include "main.h"
#include "autons/autons.hpp"
#include "bench/odom_check.hpp"
#include "bench/pose_check.hpp"
#include "bench/seat_test.hpp"
#include "config/bench.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/drivetrain.hpp"
#include "config/elevator.hpp"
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
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>

namespace elevator = subsystems::elevator;

namespace {

std::atomic<bool> preload_scoring{false};
bool preload_held = false;

/**
 * X, like R1: pressing swings the preload to the 15 s auton's hover; letting go slams and scores it in its own task
 * (autons::match::default_match::preload_test_*). Ignored while that score is still running.
 */
void preload_test_button() {
    const bool held = controller.get_digital(config::controls::kPreloadTest);
    if (held && !preload_held && !preload_scoring) {
        autons::match::default_match::preload_test_aim();
    } else if (!held && preload_held && !preload_scoring.exchange(true)) {
        pros::Task task([] {
            autons::match::default_match::preload_test_score();
            preload_scoring = false;
        });
    }
    preload_held = held;
}

/** One driver-control tick of the mechanisms: the elevator (with the claw) and the side toggles. */
void update_mechanisms() {
    elevator::driver::update();
    subsystems::side_toggle::update();
    preload_test_button();
}

/** Ends driver control of the mechanisms. */
void stop_mechanisms() {
    elevator::driver::stop();
    subsystems::side_toggle::stop();
}

bool arm_driven = false;
bool lift_driven = false;
int bench_stage = 0;
std::uint32_t next_print_ms = 0;
int print_line = 0;

/** Steps the elevator `step` stages (home is 0) through the alliance presets up to L6, at full lift power. */
void step_stage(int step) {
    bench_stage = std::clamp(bench_stage + step, 0, config::bench::kTopLevel);
    elevator::to_stage(bench_stage, elevator::Goal::Alliance, 1.0f);
}

/** A stick's value, or 0 inside config::driver::kBenchDeadband. */
int bench_stick(config::controls::Axis axis) {
    const int value = controller.get_analog(axis);
    return std::abs(value) > config::driver::kBenchDeadband ? value : 0;
}

/**
 * The bench readout, one line per config::driver::kBenchPrintMs: the arm in motor degrees from its zero and in the
 * code's degrees, the lift in motor degrees from its zero and in inches (config::bench::kLiftDegPerIn), then the
 * stack run's phase or the selected stage and the claw, then the same on the terminal.
 */
void print_bench_readout() {
    const std::uint32_t now = pros::millis();
    if (now < next_print_ms) {
        return;
    }
    next_print_ms = now + config::driver::kBenchPrintMs;
    const elevator::Pose pose = elevator::pose();
    const double arm_motor_deg =
        (pose.arm_deg - config::elevator::kArmHardstopDeg) * config::elevator::kArmMotorTurnsPerArmTurn;
    const double lift_motor_deg = pose.lift_cm * 360.0 * config::elevator::kLiftMotorTurnsPerCm;
    const double lift_in = lift_motor_deg / config::bench::kLiftDegPerIn;
    if (print_line == 0) {
        controller.print(0, 0, "ARM %7.1f %6.1f   ", arm_motor_deg, pose.arm_deg);
    } else if (print_line == 1) {
        controller.print(1, 0, "LFT %7.1f %5.2fin ", lift_motor_deg, lift_in);
    } else if (bench::seat_test::running()) {
        controller.print(2, 0, "SEAT %-14s", bench::seat_test::phase_name());
    } else {
        const char* claw = elevator::claw_closed() ? "closed" : "open";
        if (bench_stage == 0) {
            controller.print(2, 0, "HOME CLAW %-6s   ", claw);
        } else {
            controller.print(2, 0, "L%d   CLAW %-6s   ", bench_stage, claw);
        }
        std::printf("arm motor %.1f deg (arm %.1f deg) | lift motor %.1f deg (%.2f in)\n", arm_motor_deg, pose.arm_deg,
                    lift_motor_deg, lift_in);
    }
    print_line = (print_line + 1) % 3;
}

/**
 * Bench tuning, one tick: Y starts the stack run, and while it runs, B or either stick stops it (except the right
 * stick at L1's hover, where it nudges the lift). Otherwise R1 / R2 step the elevator up / down through home and the
 * alliance presets, the left stick drives the arm and the right stick the lift, open-loop (down capped at
 * config::elevator::lift::kDownPower), each holding where it is let go, and A toggles the claw.
 */
void bench_tune() {
    const int arm_power = bench_stick(config::controls::kBenchArm);
    const int lift_stick = bench_stick(config::controls::kBenchLift);
    if (bench::seat_test::running()) {
        const bool lift_stick_free = bench::seat_test::takes_lift_stick();
        if (arm_power != 0 || (lift_stick != 0 && !lift_stick_free) ||
            controller.get_digital_new_press(config::controls::kBenchStop)) {
            bench::seat_test::abort("stopped from the controller");
            arm_driven = lift_driven = false;
        } else {
            if (lift_stick_free) {
                bench::seat_test::lift_stick(std::max(lift_stick, -config::elevator::lift::kDownPower));
            }
            bench::seat_test::tick();
            print_bench_readout();
            return;
        }
    } else if (controller.get_digital_new_press(config::controls::kBenchSeatTest)) {
        bench::seat_test::start();
        print_bench_readout();
        return;
    }
    if (arm_power != 0) {
        elevator::set_arm_power(arm_power);
        arm_driven = true;
    } else if (arm_driven) {
        elevator::hold_arm();
        arm_driven = false;
    }
    const int lift_power = std::max(lift_stick, -config::elevator::lift::kDownPower);
    if (lift_power != 0) {
        elevator::set_lift_power(lift_power);
        lift_driven = true;
    } else if (lift_driven) {
        elevator::hold_lift();
        lift_driven = false;
    }
    if (controller.get_digital_new_press(config::controls::kBenchClaw)) {
        elevator::toggle_claw();
    }
    if (controller.get_digital_new_press(config::controls::kBenchStageUp)) {
        step_stage(1);
    }
    if (controller.get_digital_new_press(config::controls::kBenchStageDown)) {
        step_stage(-1);
    }
    print_bench_readout();
}

}

/**
 * Runs once at power-on: devices, odometry, the elevator (and the lift's and arm's zeros), the side toggles, the
 * logger, the screen and the camera.
 */
void initialize() {
    controller.clear();
    init_devices();
    dashboard.initialize();
    dashboard.show_status("CALIBRATING");

    subsystems::drive::calibrate();
    chassis.setPose(config::drivetrain::kStartXIn, config::drivetrain::kStartYIn, config::drivetrain::kStartHeadingDeg);
    elevator::init();
    elevator::zero_lift();
    elevator::zero_arm();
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

/**
 * Driver control: the mechanisms and the HUD in their own tasks, the drive here on the main task. With
 * config::driver::kBenchMode it is bench tuning instead, with no driving; with config::driver::kOdomCheckMode it drives
 * and marks odometry checkpoints (bench/odom_check.hpp) instead of running the mechanisms.
 */
void opcontrol() {
    const bool odom_check = config::driver::kOdomCheckMode && !config::driver::kBenchMode;
    chassis.setPose(135.4, 78, 180); // the default's x, 6 in up the wall (was 2.75), facing blue
    const bool pose_check = config::driver::kPoseCheckMode && !config::driver::kBenchMode && !odom_check;
    if (config::driver::kLiftTestMode && !config::driver::kBenchMode) {
        logger.begin_run("lifttest", false);
        chassis.cancelAllMotions();
        elevator::enable();
        autons::skills::run_lift_test(); // never returns
    }
    logger.begin_run(odom_check ? "odomcheck" : (pose_check ? "posecheck" : "driver"), false);
    chassis.cancelAllMotions();
    elevator::enable();
    if (config::driver::kBenchMode) {
        controller.clear();
    } else if (odom_check) {
        bench::odom_check::start();
    } else if (pose_check) {
        bench::pose_check::start();
    } else {
        util::start_driver_task("Mechanisms", update_mechanisms, stop_mechanisms);
        util::start_driver_task("HUD", display::controller_hud::update);
    }

    std::uint32_t now = pros::millis();
    while (true) {
        if (config::driver::kBenchMode) {
            bench_tune();
        } else {
            subsystems::drive::update();
            if (odom_check) {
                bench::odom_check::tick();
            }
            if (pose_check) {
                bench::pose_check::tick();
            }
        }
        pros::Task::delay_until(&now, config::driver::kLoopMs);
    }
}
