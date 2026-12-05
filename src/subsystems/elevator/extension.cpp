#include "subsystems/elevator/extension.hpp"
#include "lemlib/smartMotor.hpp"
#include "robotconfig.hpp"
#include <cmath>
#include <atomic>
#include <algorithm>

namespace subsystems::elevator::extension {

namespace {

// SmartMotor PID on the motors' encoders, in motor degrees (33 cm per 1100 deg). Every
// move's distance is known up front (hard setpoints), so the PID runs the whole way.
// Error is in motor deg: kP 3 is full power until ~42 deg (1.3 cm) out. D damps the stop.
// Coming down it is capped at kExtensionDownPower (70%).
constexpr float kP = 3.0f;
constexpr float kI = 0.0f;
constexpr float kD = 4.0f;
constexpr float kSettleRange = 20.0f;          // motor deg (~0.6 cm)
constexpr std::uint32_t kSettleTimeMs = 100;   // brakes (HOLD) after this long inside kSettleRange
// Close enough: once within kHoldRange for kHoldTimeMs, stop the PID and hold (HOLD brake) instead of chattering
// around the target at kP 3 (full power ~1.3 cm out); it only drives again if it sags out of kHoldRange.
constexpr float kHoldRange = 50.0f;            // motor deg (~1.5 cm)
constexpr std::uint32_t kHoldTimeMs = 1000;

lemlib::SmartMotor motor(&extension_motors, lemlib::PID(kP, kI, kD), kSettleRange);

// set_high_slow(): above kHighSlowAboveCm (L5's lift) the power is capped at kHighSlowFraction of full, the cap easing
// down from full over the kHighSlowRampCm below it, so the lift slows gradually instead of stopping hard. Only for
// moves to a target (the stage macros: a stage, the score's lift-up, home); the driver's manual lift (set_manual) is
// never capped.
std::atomic<bool> high_slow{false};
std::atomic<bool> manual_now{false}; // the last command was set_manual()
constexpr double kHighSlowAboveCm = 33.8; // L5's lift before the driver presets moved into the base (2026-12-03)
constexpr double kHighSlowRampCm = 6.0;
constexpr float kHighSlowFraction = 0.75f;
std::atomic<float> high_slow_fraction{kHighSlowFraction}; // set_high_slow_fraction(): L5/L6's lift-up runs at 85%
float high_slow_filter(float position, float output) {
    if (!high_slow || manual_now) {
        return output;
    }
    const double cm = constants::extension_motor_deg_to_cm(position);
    const double start = kHighSlowAboveCm - kHighSlowRampCm;
    if (!(cm > start)) { // also catches a NaN position
        return output;
    }
    const double t = std::min(1.0, (cm - start) / kHighSlowRampCm);
    const float cap = 127.0f * static_cast<float>(1.0 - t * (1.0 - high_slow_fraction.load()));
    return std::clamp(output, -cap, cap);
}

}

void init() {
    extension_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motor.setSettleTime(kSettleTimeMs);
    motor.setSettleHold(kHoldRange, kHoldTimeMs);
    motor.setOutputFilter(high_slow_filter);
    motor.reset();
    motor.setMaxReversePower(constants::kExtensionDownPower); // coming down at 70% at most
    motor.start();
}

void set_high_slow_fraction(float fraction) {
    high_slow_fraction = fraction;
}

void set_high_slow(bool on) {
    high_slow = on;
}

void hold() {
    const double current = height();
    if (std::isfinite(current)) {
        set_target(current);
    } else {
        motor.holdCurrent();
    }
}

void set_target(double height) {
    manual_now = false;
    motor.setTarget(static_cast<float>(height));
}

// No software limits on purpose: if the encoder skips, the driver still has full manual control.
void set_manual(int power) {
    manual_now = true;
    motor.setManual(power);
}

double height() {
    return motor.getRotation();
}

double target() {
    return motor.getTarget();
}

bool is_settled() {
    return motor.isSettled();
}

}
