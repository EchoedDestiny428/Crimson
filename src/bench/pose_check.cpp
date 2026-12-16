#include "bench/pose_check.hpp"
#include "autons/autons.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "subsystems/elevator/elevator.hpp"
#include <cstdint>

namespace bench::pose_check {

namespace {

std::uint32_t next_print_ms = 0;
int print_line = 0;

}

/** Odometry to the selected auton's start, and every motor coasting. */
void start() {
    autons::place_at_start();
    subsystems::elevator::disable(); // the arm coasts
    subsystems::elevator::set_lift_power(0);
    for (pros::MotorGroup* group : {&left_motors, &right_motors, &lift_motors, &arm_motor, &side_toggle_motors}) {
        group->set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        group->brake();
    }
    controller.clear();
}

/** One controller line per ~60 ms (it takes one line per ~50 ms): x, y, heading. */
void tick() {
    const std::uint32_t now = pros::millis();
    if (static_cast<std::int32_t>(now - next_print_ms) < 0) {
        return;
    }
    next_print_ms = now + 60;
    const lemlib::Pose pose = chassis.getPose();
    switch (print_line) {
    case 0:
        controller.print(0, 0, "x %7.2f        ", pose.x);
        break;
    case 1:
        controller.print(1, 0, "y %7.2f        ", pose.y);
        break;
    default:
        controller.print(2, 0, "th %7.2f       ", pose.theta);
        break;
    }
    print_line = (print_line + 1) % 3;
}

}
