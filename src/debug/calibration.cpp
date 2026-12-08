#include "debug/calibration.hpp"
#include "config/odom.hpp"
#include "robotconfig.hpp"
#include "subsystems/screen.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace debug::calibration {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kStartRpm = 200;  // drive motor rpm (blue, 600 max)
constexpr int kRpmStep = 50;
constexpr int kMinRpm = 50;
constexpr int kMaxRpm = 600;
constexpr std::uint32_t kLoopMs = 20;
constexpr std::uint32_t kScreenEveryMs = 100;
constexpr std::uint32_t kControllerEveryMs = 150; // the controller takes one line per ~50 ms
constexpr double kMinSpinDeg = 90.0;              // the offset estimates need a real turn to divide by

// Rotation sensors report centidegrees; LemLib turns them into inches with the configured diameter.
double centideg_to_deg(double centideg) {
    return centideg / 100.0;
}

double deg_to_wheel_in(double deg) {
    return deg / 360.0 * kPi * config::kTrackingWheelDiameterIn;
}

double average(const std::vector<double>& values) {
    double sum = 0.0;
    int count = 0;
    for (const double value : values) {
        if (std::isfinite(value)) {
            sum += value;
            ++count;
        }
    }
    return count > 0 ? sum / count : NAN;
}

// Every reading at the last A press, so the screen shows changes from there without touching the sensors themselves
// (resetting a tracking wheel's rotation sensor would make LemLib's odometry jump).
struct Zero {
    double vertical_centideg = 0.0;
    double horizontal_centideg = 0.0;
    double imu_deg = 0.0;
    double left_deg = 0.0;
    double right_deg = 0.0;
};

struct Reading {
    double vertical_centideg;
    double horizontal_centideg;
    double imu_deg;
    double imu_heading_deg;
    double left_deg;
    double right_deg;
    double left_rpm;
    double right_rpm;
    lemlib::Pose pose;
};

Reading read() {
    return {static_cast<double>(vertical_odom.get_position()),
            static_cast<double>(horizontal_odom.get_position()),
            imu.get_rotation(),
            imu.get_heading(),
            average(left_motors.get_position_all()),
            average(right_motors.get_position_all()),
            average(left_motors.get_actual_velocity_all()),
            average(right_motors.get_actual_velocity_all()),
            chassis.getPose()};
}

Zero zero_at(const Reading& now) {
    return {now.vertical_centideg, now.horizontal_centideg, now.imu_deg, now.left_deg, now.right_deg};
}

void drive(int left_rpm, int right_rpm) {
    left_motors.move_velocity(left_rpm);
    right_motors.move_velocity(right_rpm);
}

void coast() {
    left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    left_motors.brake();
    right_motors.brake();
}

}

void run() {
    subsystems::screen::set_paused(true);
    pros::screen::set_eraser(0x000000);
    pros::screen::erase();
    coast();

    int rpm = kStartRpm;
    Zero zero = zero_at(read());
    chassis.setPose(0, 0, 0);
    const char* mode = "idle";
    std::uint32_t now = pros::millis();
    std::uint32_t last_screen = 0;
    std::uint32_t last_controller = 0;
    int controller_line = 0;

    while (true) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            rpm = std::min(kMaxRpm, rpm + kRpmStep);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
            rpm = std::max(kMinRpm, rpm - kRpmStep);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            zero = zero_at(read());
            chassis.setPose(0, 0, 0);
        }

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            mode = "straight fwd";
            drive(rpm, rpm);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            mode = "straight back";
            drive(-rpm, -rpm);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            mode = "spin ccw";
            drive(-rpm, rpm);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            mode = "spin cw";
            drive(rpm, -rpm);
        } else {
            mode = "idle (coast)";
            left_motors.brake();
            right_motors.brake();
        }

        const Reading r = read();
        // Raw, then converted.
        const double vertical_deg = centideg_to_deg(r.vertical_centideg - zero.vertical_centideg);
        const double horizontal_deg = centideg_to_deg(r.horizontal_centideg - zero.horizontal_centideg);
        const double vertical_in = deg_to_wheel_in(vertical_deg);
        const double horizontal_in = deg_to_wheel_in(horizontal_deg);
        const double turned_deg = r.imu_deg - zero.imu_deg;
        const double turned_rad = turned_deg * kPi / 180.0;
        const double left_deg = r.left_deg - zero.left_deg;
        const double right_deg = r.right_deg - zero.right_deg;
        // Derived, to compare with what you measure.
        const bool spun = std::fabs(turned_deg) >= kMinSpinDeg;
        const double vertical_offset_in = spun ? vertical_in / turned_rad : NAN;
        const double horizontal_offset_in = spun ? horizontal_in / turned_rad : NAN;
        const double squareness_deg =
            std::fabs(vertical_in) > 1.0 ? std::atan2(horizontal_in, vertical_in) * 180.0 / kPi : NAN;
        const double full_turns = std::round(std::fabs(turned_deg) / 360.0);
        const double imu_scale = full_turns >= 1.0 ? full_turns * 360.0 / std::fabs(turned_deg) : NAN;
        const double diameter_48_in =
            std::fabs(vertical_in) > 1.0 ? config::kTrackingWheelDiameterIn * 48.0 / std::fabs(vertical_in) : NAN;
        const double diameter_72_in =
            std::fabs(vertical_in) > 1.0 ? config::kTrackingWheelDiameterIn * 72.0 / std::fabs(vertical_in) : NAN;

        const std::uint32_t t = pros::millis();
        if (t - last_screen >= kScreenEveryMs) {
            last_screen = t;
            // Short lines: the small font fits about 48 characters across the brain screen.
            int line = 0;
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "CAL %-14s rpm %3d          ", mode, rpm);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "A zero  U/D straight  L/R spin  R1/R2 rpm");
            pros::screen::print(pros::E_TEXT_SMALL, line++, "V raw %9.0f cdeg %9.2f deg   ",
                                r.vertical_centideg - zero.vertical_centideg, vertical_deg);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "V   -> %9.3f in  (D %.3f in)   ", vertical_in,
                                config::kTrackingWheelDiameterIn);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "H raw %9.0f cdeg %9.2f deg   ",
                                r.horizontal_centideg - zero.horizontal_centideg, horizontal_deg);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "H   -> %9.3f in                ", horizontal_in);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "IMU %9.2f deg %7.3f turns hdg %6.1f ", turned_deg,
                                turned_deg / 360.0, r.imu_heading_deg);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "odom x %7.2f y %7.2f th %7.2f  ", r.pose.x, r.pose.y,
                                r.pose.theta);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "drive L %5.1f R %5.1f rpm diff %5.1f  ", r.left_rpm,
                                r.right_rpm, r.left_rpm - r.right_rpm);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "straight: hdg chg %6.2f  sq %6.2f deg  ", r.pose.theta,
                                squareness_deg);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "spin offset V %6.3f H %6.3f (cfg %.1f %.1f) ",
                                vertical_offset_in, horizontal_offset_in, config::kVerticalWheelOffsetIn,
                                config::kHorizontalWheelOffsetIn);
            pros::screen::print(pros::E_TEXT_SMALL, line++, "D if 48in %.3f 72in %.3f  imu sc %.5f ", diameter_48_in,
                                diameter_72_in, imu_scale);
            std::printf("CAL,%lu,%s,%d,%.0f,%.0f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f\n",
                        static_cast<unsigned long>(t), mode, rpm, r.vertical_centideg - zero.vertical_centideg,
                        r.horizontal_centideg - zero.horizontal_centideg, vertical_in, horizontal_in, turned_deg,
                        r.imu_heading_deg, left_deg, right_deg, r.left_rpm, r.right_rpm, r.pose.x, r.pose.y,
                        r.pose.theta);
        }
        if (t - last_controller >= kControllerEveryMs) {
            last_controller = t;
            switch (controller_line) {
            case 0:
                controller.print(0, 0, "%-9.9s rpm%3d  ", mode, rpm);
                break;
            case 1:
                controller.print(1, 0, "V%6.2f H%6.2f ", vertical_in, horizontal_in);
                break;
            default:
                controller.print(2, 0, "IMU%8.2f      ", turned_deg);
                break;
            }
            controller_line = (controller_line + 1) % 3;
        }

        pros::Task::delay_until(&now, kLoopMs);
    }
}

}
