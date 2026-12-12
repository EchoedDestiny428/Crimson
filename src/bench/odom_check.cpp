#include "bench/odom_check.hpp"
#include "config/controls.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "telemetry/logger.hpp"
#include "vision/localizer.hpp"
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>

namespace bench::odom_check {

namespace {

// The controller takes one line per ~50 ms, so the three lines take turns.
constexpr std::uint32_t kPrintMs = 60;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

int checkpoint = 0;
lemlib::Pose at_checkpoint{0, 0, 0};
vision::localizer::Snapshot camera_at_checkpoint{};
// The last camera read that solved (a repeat of the same picture doesn't), so a checkpoint still gets its fit.
std::optional<vision::localizer::Snapshot> last_solved;
std::uint32_t next_print_ms = 0;
int print_line = 0;

/** Remembers the camera's latest read if it solved. */
void follow_camera() {
    const vision::localizer::Snapshot camera = vision::localizer::snapshot();
    if (camera.candidates > 0) {
        last_solved = camera;
    }
}

/**
 * The checkpoint's mark in the log, its pose on the controller (rumbled), and an ODOMCP line on the terminal:
 * checkpoint, ms, odometry x, y, theta, IMU rotation, vertical and horizontal wheel (centidegrees); then the camera's
 * estimate x, y, theta (field frame, always there: odometry's moves between fixes), locked (0/1), tags in view, the
 * largest tag's ID (-1 none), and from the last solved picture its range, its fit on its own x, y, theta and how old
 * that read is in ms (NaN and -1 with no tag in view or nothing solved yet).
 */
void mark_checkpoint() {
    at_checkpoint = chassis.getPose();
    follow_camera();
    camera_at_checkpoint = vision::localizer::snapshot();
    const vision::localizer::Snapshot& camera = camera_at_checkpoint;
    const std::uint32_t now = pros::millis();
    const bool solved = camera.tags > 0 && last_solved && last_solved->fix;
    telemetry::mark(checkpoint);
    std::printf("ODOMCP,%d,%lu,%.2f,%.2f,%.2f,%.2f,%d,%d,%.2f,%.2f,%.2f,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%ld\n",
                checkpoint, static_cast<unsigned long>(now), at_checkpoint.x, at_checkpoint.y, at_checkpoint.theta,
                imu.get_rotation(), vertical_odom.get_position(), horizontal_odom.get_position(), camera.pose.x_in,
                camera.pose.y_in, camera.pose.heading_deg,
                camera.status == vision::localizer::Status::Locked ? 1 : 0, camera.tags,
                camera.raw ? camera.raw->id : -1, solved ? last_solved->range_in : kNaN,
                solved ? last_solved->fix->x_in : kNaN, solved ? last_solved->fix->y_in : kNaN,
                solved ? last_solved->fix->heading_deg : kNaN,
                solved ? static_cast<long>(now - last_solved->read_ms) : -1L);
    controller.rumble(".");
}

}

/**
 * The camera stops feeding odometry (its estimate stays in the field frame), odometry to (0, 0, 0), and checkpoint 0
 * there.
 */
void start() {
    vision::localizer::detach_odometry();
    checkpoint = 0;
    last_solved.reset();
    chassis.setPose(0, 0, 0);
    controller.clear();
    mark_checkpoint();
}

/**
 * A: the next checkpoint. Then one controller line: the checkpoint, where odometry put it, and whether the camera was
 * locked there, saw tags, or saw none.
 */
void tick() {
    follow_camera();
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
        controller.print(2, 0, "th%7.1f cam %s ", at_checkpoint.theta,
                         camera_at_checkpoint.status == vision::localizer::Status::Locked ? "lock"
                         : camera_at_checkpoint.tags > 0                                  ? "tags"
                                                                                          : "none");
        break;
    }
    print_line = (print_line + 1) % 3;
}

}
