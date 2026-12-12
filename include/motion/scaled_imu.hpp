#pragma once

#include "api.h"
#include <cmath>
#include <cstdint>

namespace crimson {

// A pros::Imu whose rotation and heading are scaled by a measured factor (config::drivetrain::kImuScale), so LemLib's odometry
// (which reads get_rotation()) turns by the robot's real angle. Everything else (calibration, gyro rate, pitch, roll)
// is the plain IMU. The raw readings stay available as rawRotation() / rawHeading() (the telemetry log uses them).
class ScaledImu : public pros::Imu {
public:
    ScaledImu(std::uint8_t port, double scale) : pros::Imu(port), scale_(scale) {}

    double get_rotation() const override {
        const double raw = rawRotation();
        return std::isfinite(raw) ? raw * scale_ : raw; // PROS_ERR_F passes through
    }

    // 0 to 360, from the scaled rotation (the raw heading and rotation agree after a reset; nothing here sets either).
    double get_heading() const override {
        const double rotation = get_rotation();
        if (!std::isfinite(rotation)) return rotation;
        const double heading = std::fmod(rotation, 360.0);
        return heading < 0 ? heading + 360.0 : heading;
    }

    double rawRotation() const { return pros::Imu::get_rotation(); }
    double rawHeading() const { return pros::Imu::get_heading(); }
    double scale() const { return scale_; }

private:
    double scale_;
};

}
