#pragma once

#include "vision/tag_solver.hpp"
#include <cstdint>
#include <optional>

// The camera localizer: a pose estimate from odometry and AprilTag fixes, and an odometry reset from it.
namespace vision::localizer {

// What the dashboard shows about the camera.
enum class Status { Calibrating, NoOdometry, NoSensor, Searching, Ambiguous, Locked };

// What happened to the last picture read.
enum class Outcome {
    // Nothing known in view.
    NoTags,
    // Tags in view, but no pose explains them well enough.
    NoFit,
    // Moved the estimate.
    Accepted,
    // Two or more poses fit about as well, nothing changed.
    Ambiguous,
    // Far from the estimate; five in a row in one place jump the estimate there.
    Rejected,
    // Same corners as the last read: the same picture again, skipped (each picture counts once).
    Stale,
    // Turning around the time the picture was taken (over kStillMaxDegPerS), skipped.
    Turning,
    // Taken before the last setPose, skipped.
    NoHistory,
    // Every answer was further than config::vision::kCameraMaxRangeIn: too rough to correct with, skipped.
    TooFar,
    // Driving around the time the picture was taken (over kStillMaxInPerS), skipped.
    Moving,
};

// Estimated robot position in inches and heading in degrees, in the frame described in field_constants.hpp.
struct FieldPose {
    double x_in;
    double y_in;
    double heading_deg;
};

// Largest tag in view, unsolved, for calibrating against a tape measure (and from logs, against odometry).
struct RawTag {
    int id;
    double u;
    double v;
    double width_px;
    double height_px;
    // As order_corners() puts them: top left, top right, bottom right, bottom left.
    std::array<Pixel, 4> corners;
};

struct Snapshot {
    FieldPose pose{};
    Status status = Status::Calibrating;
    int tags = 0;
    int goals = 0;
    int candidates = 0;
    double error_px = 0.0;
    double range_in = 0.0;
    std::optional<RawTag> raw;
    // The next tallest tags after raw, unsolved; empty when fewer are in view.
    std::array<std::optional<RawTag>, 2> more_raw;
    // The best fit of the last solved picture on its own, before the filter blends it with odometry (moved forward to
    // when it was read); empty when the picture wasn't solved or nothing fit.
    std::optional<FieldPose> fix;
    Outcome outcome = Outcome::NoTags;
    // How far the last accepted picture moved the estimate.
    double correction_in = 0.0;
    // Accepted pictures since boot; goes up by one per fix.
    std::uint32_t accepted = 0;
    // Pros::millis() when the sensor was last read (the picture is older by the latency)
    std::uint32_t read_ms = 0;
    // Sensor reads since boot; goes up by one per read, tags or not.
    std::uint32_t reads = 0;
};

void start();
Snapshot snapshot();
void detach_odometry();

// ---- Resetting odometry from the camera when the robot stops ----

struct ResetParams {
    // How long the robot has to stand still before the camera is trusted. Pictures are config::vision::kCameraLatencyMs
    // old when they arrive, so waiting a bit longer than that means every picture used was taken after the robot
    // stopped. 0 resets as soon as the camera agrees, trusting the latency correction instead.
    std::uint32_t still_ms = 350;
    // Accepted camera pictures needed after the robot stopped.
    int fixes = 2;
    // Give up after this long and leave odometry alone (no tag in view, still moving, camera unsure).
    std::uint32_t timeout_ms = 1000;
    // A bigger difference is more likely the camera picking the twin goal than odometry drifting: refuse it.
    double max_correction_in = 6.0;
    // Smaller differences are left alone; a reset restarts the camera's estimate, so tiny ones aren't worth it.
    double min_correction_in = 0.25;
};

enum class ResetOutcome {
    // Odometry moved to the camera's position (heading kept from the IMU).
    Applied,
    // Camera and odometry already within min_correction_in.
    Agreed,
    // Camera disagrees by more than max_correction_in; odometry left alone.
    TooFar,
    // No locked camera fix after the robot stopped before the timeout.
    NoCamera,
    // The robot never stood still for still_ms before the timeout.
    StillMoving,
};

struct ResetResult {
    ResetOutcome outcome;
    // Camera minus odometry distance when it decided (0 if it never got that far)
    double difference_in;
};

ResetResult reset_odometry(const ResetParams& params = {});

}
