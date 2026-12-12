#include "bench/odom_check.hpp"
#include "config/controls.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "telemetry/logger.hpp"
#include <cstdint>
#include <cstdio>

namespace bench::odom_check {

namespace {

// The controller takes one line per ~50 ms, so the three lines take turns.
constexpr std::uint32_t kPrintMs = 60;

int checkpoint = 0;
lemlib::Pose at_checkpoint{0, 0, 0};
std::uint32_t next_print_ms = 0;
int print_line = 0;

/** The checkpoint's mark in the log, its pose on the controller (rumbled), and an ODOMCP line on the terminal. */
void mark_checkpoint() {
    at_checkpoint = chassis.getPose();
    telemetry::mark(checkpoint);
    std::printf("ODOMCP,%d,%lu,%.2f,%.2f,%.2f,%.2f,%d,%d\n", checkpoint, static_cast<unsigned long>(pros::millis()),
                at_checkpoint.x, at_checkpoint.y, at_checkpoint.theta, imu.get_rotation(),
                vertical_odom.get_position(), horizontal_odom.get_position());
    controller.rumble(".");
}

}

/** Odometry to (0, 0, 0), and checkpoint 0 there. */
void start() {
    checkpoint = 0;
    chassis.setPose(0, 0, 0);
    controller.clear();
    mark_checkpoint();
}

/** A: the next checkpoint. Then one controller line: the checkpoint, and where odometry put it. */
void tick() {
    if (controller.get_digital_new_press(config::controls::kOdomCheckpoint)) {
        ++checkpoint;
        mark_checkpoint();
    }
    const std::uint32_t now = pros::millis();
    if (static_cast<std::int32_t>(now - next_print_ms) < 0) {
        return;
    }
    next_print_ms = now + kPrintMs;
    switch (print_line) {
    case 0:
        controller.print(0, 0, "CP %-3d  A: next   ", checkpoint);
        break;
    case 1:
        controller.print(1, 0, "x%6.1f y%6.1f  ", at_checkpoint.x, at_checkpoint.y);
        break;
    default:
        controller.print(2, 0, "th%7.1f         ", at_checkpoint.theta);
        break;
    }
    print_line = (print_line + 1) % 3;
}

}
