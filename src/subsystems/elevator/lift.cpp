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
// The target is the bottom (0 or under), where the lift rests on a push down instead of the PID.
std::atomic<bool> target_at_bottom{false};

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
    const double cm = to_cm(position);
    if (!manual && target_at_bottom && cm < cfg::kRestWithinCm) {
        // Resting on the bottom: a push down instead of hunting around 0, easing off to nothing at kRestFloorCm so it
        // doesn't haul the lift below its zero (a flat 30 held it at -4.8 cm, runs 189-190).
        const double t = std::clamp((cm - cfg::kRestFloorCm) / (cfg::kRestWithinCm - cfg::kRestFloorCm), 0.0, 1.0);
        return -cfg::kRestPower * static_cast<float>(t);
    }
    const float fraction = power_fraction_now;
    if (manual || fraction >= 1.0f) {
        return output;
    }
    const double start = cfg::kHighSlowAboveCm - cfg::kHighSlowRampCm;
    if (!(cm > start)) {
        return output;
    }
    const double t = std::min(1.0, (cm - start) / cfg::kHighSlowRampCm);
    const float cap = 127.0f * static_cast<float>(1.0 - t * (1.0 - fraction));
    return std::clamp(output, -cap, cap);
}

control::SmartMotor motor(lift_motors,
                          {.kp = cfg::kP,
                           .ki = cfg::kI,
                           .kd = cfg::kD,
                           .settle_range = cfg::kSettleRangeDeg,
                           .settle_time_ms = cfg::kSettleTimeMs,
                           .hold_range = cfg::kHoldRangeDeg,
                           .hold_time_ms = cfg::kHoldTimeMs,
                           .max_reverse_power = static_cast<float>(cfg::kDownPower)},
                          high_slow_filter);

}

/** Brakes in HOLD and zeroes the lift where it is. */
void init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motor.reset();
}

/** One control step; the elevator task calls it. */
void tick() {
    motor.tick();
}

/**
 * Drives the lift to `cm`. Above L5's height the move runs at most `power_fraction` of full power (driver control's
 * stage moves); 1 leaves it uncapped. Going down is always capped at cfg::kDownPower.
 */
void set_target_cm(double cm, float power_fraction) {
    manual = false;
    power_fraction_now = power_fraction;
    target_at_bottom = cm <= 0.0;
    motor.set_target(static_cast<float>(to_motor_deg(cm)));
}

/** Holds the lift where it is now, with the same power cap as set_target_cm. */
void hold(float power_fraction) {
    const double now = motor.position();
    target_at_bottom = false;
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
    manual = true;
    motor.set_manual(power);
}

/** Declares the lift to be at `cm` now (re-zeroing its encoders), and holds there. */
void set_height_cm(double cm) {
    manual = false;
    target_at_bottom = false;
    power_fraction_now = 1.0f;
    motor.set_position(static_cast<float>(to_motor_deg(cm)));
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

}
