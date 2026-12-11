#pragma once

#include <array>
#include <cstddef>
#include <span>

// Solving the robot's field pose from the AprilTags the camera sees.
namespace vision {

// An image point in pixels.
struct Pixel {
    double u;
    double v;
};

// One tag the camera saw: its ID and corners.
struct Detection {
    int id;
    std::array<Pixel, 4> corners;
};

// A field pose in mm and degrees.
struct Pose {
    double x_mm;
    double y_mm;
    double heading_deg;
};

// The camera's intrinsics and mount.
struct Camera {
    double height_mm;
    double fx;
    double fy;
    double cx;
    double cy;
    // How far the lens points below level, in degrees. 0 is a level camera.
    double pitch_deg = 0.0;
    // Where the lens sits relative to the robot's turning centre: ahead (negative is behind) and to the right.
    double forward_mm = 0.0;
    double right_mm = 0.0;
    // Which way the lens faces, clockwise from the robot's front. 180 looks out the back.
    double yaw_deg = 0.0;
};

// One pose that explains a view: its fit error, range, goals in view, and whether it measured heading.
struct Candidate {
    Pose pose;
    double error_px;
    double range_mm;
    int goals;
    // True when pose.heading_deg is a measurement of heading worth feeding back, not just a by-product of the fit.
    bool yaw_solved;
};

inline constexpr std::size_t kMaxDetections = 8;
inline constexpr std::size_t kMaxCandidates = 4;

// Best fit first. Tag IDs repeat across the field, so one view can fit more than one pose.
struct Solution {
    std::array<Candidate, kMaxCandidates> candidates{};
    std::size_t count = 0;
};

std::array<Pixel, 4> order_corners(std::array<Pixel, 4> corners);

Solution solve(std::span<const Detection> detections, double heading_deg, const Camera& camera);

}
