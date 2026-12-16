#include "devices.hpp"
#include "config/drivetrain.hpp"
#include "config/ports.hpp"
#include <utility>

namespace {

namespace ports = config::ports;
namespace drivetrain_cfg = config::drivetrain;

/** LemLib's controller settings from a config::drivetrain::ControllerTuning. */
lemlib::ControllerSettings controller_settings(const drivetrain_cfg::ControllerTuning& tuning) {
    return {tuning.kp,          tuning.ki,
            tuning.kd,          tuning.windup_range,
            tuning.small_error, tuning.small_error_timeout_ms,
            tuning.large_error, tuning.large_error_timeout_ms,
            tuning.slew};
}

}

pros::Controller controller(pros::E_CONTROLLER_MASTER);
crimson::ScaledImu imu(ports::kImu, drivetrain_cfg::kImuScale);
display::Dashboard dashboard;

pros::MotorGroup left_motors({ports::kLeftDriveA, ports::kLeftDriveB}, ports::kDriveGears, pros::MotorUnits::degrees);
pros::MotorGroup right_motors({ports::kRightDriveA, ports::kRightDriveB}, ports::kDriveGears,
                              pros::MotorUnits::degrees);
pros::MotorGroup lift_motors({ports::kLiftA, ports::kLiftB}, ports::kLiftGears, pros::MotorUnits::degrees);
pros::MotorGroup arm_motor({ports::kArm}, ports::kArmGears, pros::MotorUnits::degrees);
pros::MotorGroup side_toggle_motors({ports::kSideToggleLeft, ports::kSideToggleRight}, ports::kSideToggleGears);
telemetry::Logger logger;
pros::Rotation vertical_odom(ports::kVerticalOdom);
pros::Rotation horizontal_odom(ports::kHorizontalOdom);

pros::adi::Pneumatics claw_piston(ports::kClawPiston, false);
pros::adi::DigitalIn lift_limit(ports::kLiftLimit);

namespace {

lemlib::Drivetrain drivetrain(&left_motors, &right_motors, drivetrain_cfg::kTrackWidthIn, lemlib::Omniwheel::NEW_325,
                              drivetrain_cfg::kDriveRpm, drivetrain_cfg::kHorizontalDrift);

lemlib::ControllerSettings linear_controller = controller_settings(drivetrain_cfg::kLinear);
lemlib::ControllerSettings angular_controller = controller_settings(drivetrain_cfg::kAngular);

lemlib::TrackingWheel vertical_tracking_wheel(&vertical_odom, drivetrain_cfg::kTrackingWheelDiameterIn,
                                              drivetrain_cfg::kVerticalWheelOffsetIn);
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_odom, drivetrain_cfg::kTrackingWheelDiameterIn,
                                                drivetrain_cfg::kHorizontalWheelOffsetIn);

lemlib::OdomSensors sensors(&vertical_tracking_wheel, nullptr, &horizontal_tracking_wheel, nullptr, &imu);

}

crimson::Chassis chassis(drivetrain, linear_controller, angular_controller, sensors);

/**
 * Runs once at power-on. Sets every 11 W motor's cartridge, encoder units (degrees) and current limit at runtime: the
 * global constructors run before the devices are up, so the settings they pass can silently not take, leaving the
 * default green cartridge (a red arm then reads double its real angle) or whatever encoder units the last program used.
 * Then speeds up the tracking wheels' reports.
 */
void init_devices() {
    const std::pair<pros::MotorGroup*, pros::MotorGears> groups[] = {
        {&left_motors, ports::kDriveGears},
        {&right_motors, ports::kDriveGears},
        {&lift_motors, ports::kLiftGears},
        {&arm_motor, ports::kArmGears},
    };
    for (const auto& [group, gears] : groups) {
        group->set_gearing_all(gears);
        group->set_encoder_units_all(pros::MotorUnits::degrees);
        group->set_current_limit_all(ports::kMotorCurrentLimitMa);
    }
    vertical_odom.set_data_rate(drivetrain_cfg::kOdomDataRateMs);
    horizontal_odom.set_data_rate(drivetrain_cfg::kOdomDataRateMs);
}
