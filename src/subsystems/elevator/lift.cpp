#include "subsystems/elevator/lift.hpp"
#include "config/elevator.hpp"
#include "control/smart_motor.hpp"
#include "devices.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>

namespace subsystems::elevator::lift {

namespace {

namespace cfg = config::elevator::lift;

std::atomic<bool> manual{false};
std::atomic<float> power_fraction_now{1.0f};
std::atomic<std::uint32_t> command_count{0};

/** Motor degrees for a lift height in cm: above the bottom, plus the string's slack (cfg::kSlackDeg) taken up first. */
double to_motor_deg(double cm) {
    const double deg = cm * config::elevator::kLiftMotorTurnsPerCm * 360.0;
    return cm > 0.0 ? deg + cfg::kSlackDeg : deg;
}

/** Lift height in cm for a motor position in degrees: 0 while the motor is still in the slack. */
double to_cm(double motor_deg) {
    if (motor_deg > cfg::kSlackDeg) {
        return (motor_deg - cfg::kSlackDeg) / 360.0 / config::elevator::kLiftMotorTurnsPerCm;
    }
    return motor_deg > 0.0 ? 0.0 : motor_deg / 360.0 / config::elevator::kLiftMotorTurnsPerCm;
}

/**
 * Caps a move's output at its power fraction above cfg::kHighSlowAboveCm, easing the cap in over the
 * cfg::kHighSlowRampCm below it. Manual power is never capped.
 */
float high_slow_filter(float position, float output) {
    const float fraction = power_fraction_now;
    if (manual || fraction >= 1.0f) {
        return output;
    }
    const double cm = to_cm(position);
    const double start = cfg::kHighSlowAboveCm - cfg::kHighSlowRampCm;
    if (!(cm > start)) {
        return output;
    }
    const double t = std::min(1.0, (cm - start) / cfg::kHighSlowRampCm);
    const float cap = 127.0f * static_cast<float>(1.0 - t * (1.0 - fraction));
    return std::clamp(output, -cap, cap);
}

/** The power that holds the lift's weight, the same at every height. */
float hold_power(float) {
    return cfg::kHoldPower;
}

constexpr control::SmartMotor::Feedforward kLiftModel{.load = hold_power,
                                                      .kv = cfg::kFfKV,
                                                      .ka = cfg::kFfKA,
                                                      .friction = cfg::kFfFriction,
                                                      .kp = cfg::kP,
                                                      .kd = cfg::kD,
                                                      .ki = cfg::kTrimGain,
                                                      .max_trim = cfg::kTrimMaxPower,
                                                      .trim_below = cfg::kTrimBelowDegPerS,
                                                      .trim_fade = cfg::kTrimFade};

constexpr double kMotorDegPerCm = config::elevator::kLiftMotorTurnsPerCm * 360.0;

control::SmartMotor motor(lift_motors,
                          {.kp = cfg::kP,
                           .kd = cfg::kD,
                           .settle_range = cfg::kSettleRangeDeg,
                           .settle_time_ms = cfg::kSettleTimeMs,
                           .hold_range = cfg::kHoldRangeDeg,
                           .hold_time_ms = cfg::kHoldTimeMs,
                           .stop_after_hold = true,
                           .skip_apart = cfg::kSkipApartDeg,
                           .skip_clear = cfg::kSkipClearDeg,
                           .max_reverse_power = static_cast<float>(cfg::kMoveDownPower)},
                          high_slow_filter);

}

/**
 * Brakes in BRAKE, not HOLD, so once stopped it can sag slowly (the user, 2026-12-28). Sets up its smooth moves
 * (kLiftModel). Zeroes the lift where it is.
 */
void init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    motor.set_profile(static_cast<float>(cfg::kAccelCmPerS2 * kMotorDegPerCm),
                      static_cast<float>(cfg::kMaxSpeedCmPerS * kMotorDegPerCm), 0.0f, cfg::kMaxLagDeg, 0.0f, 0.0f);
    motor.set_profile_deceleration(static_cast<float>(cfg::kDecelCmPerS2 * kMotorDegPerCm));
    motor.set_feedforward(&kLiftModel);
    motor.reset();
}

/** One control step; the elevator task calls it. */
void tick() {
    motor.tick();
}

/**
 * Drives the lift to `cm`. Above L5's height the move runs at most `power_fraction` of full power (driver control's
 * stage moves); 1 leaves it uncapped. Going down is always capped at cfg::kMoveDownPower. Never above cfg::kMaxCm.
 */
void set_target_cm(double cm, float power_fraction) {
    ++command_count;
    manual = false;
    power_fraction_now = power_fraction;
    motor.set_target(static_cast<float>(to_motor_deg(std::min(cm, cfg::kMaxCm))));
}

/** Holds the lift where it is now, with the same power cap as set_target_cm. */
void hold(float power_fraction) {
    ++command_count;
    const double now = motor.position();
    if (std::isfinite(now)) {
        manual = false;
        power_fraction_now = power_fraction;
        motor.set_target(static_cast<float>(now));
    } else {
        motor.hold_current();
    }
}

/** Open-loop power, never capped and with no software limits, so the driver keeps control if the encoder skips. */
void set_manual(int power) {
    ++command_count;
    manual = true;
    motor.set_manual(power);
}

/** Declares the lift to be at `cm` now (re-zeroing its encoders), and holds there. */
void set_height_cm(double cm) {
    ++command_count;
    manual = false;
    power_fraction_now = 1.0f;
    motor.set_position(static_cast<float>(to_motor_deg(cm)));
}

/** The lift motors' position in degrees from the bottom (0), the string's slack included. */
double motor_deg() {
    return motor.position();
}

/** Lift height now, in cm. */
double height_cm() {
    return to_cm(motor.position());
}

/** Lift target, in cm. */
double target_cm() {
    return to_cm(motor.target());
}

/** Whether the PID has settled on its target. */
bool is_settled() {
    return motor.is_settled();
}

/** How many lift commands (a target, a hold, manual power, a re-zero) there have been: a change means a new one. */
std::uint32_t commands() {
    return command_count;
}

}
