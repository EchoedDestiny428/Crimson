#include "subsystems/elevator/extension.hpp"
#include "lemlib/smartMotor.hpp"
#include "pros/rtos.hpp"
#include "robotconfig.hpp"
#include <atomic>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace subsystems::elevator::extension {

namespace {

// SmartMotor PID on the lift rotation sensor, scaled into motor degrees (33 cm per 1100 deg) so the cm
// setpoints stay as they are. The motor encoders are not the position: a chain slip counts on them and not on the
// shaft the sensor is on. Error is in those degrees: kP 3 is full power until ~42 deg (1.3 cm) out. D damps the stop.
// Coming down it is capped at kExtensionDownPower (70%).
constexpr float kP = 3.0f;
constexpr float kI = 0.0f;
constexpr float kD = 4.0f;
constexpr float kSettleRange = 8.0f;           // motor deg (~0.24 cm): it has to finish the drop, not stop short
constexpr std::uint32_t kSettleTimeMs = 100;   // brakes (HOLD) after this long inside kSettleRange
// Close enough: once within kHoldRange for kHoldTimeMs, stop the PID and hold (HOLD brake) instead of chattering
// around the target. Wider than the settle, but not the old 1.5 cm, which braked the home drop still above the bottom.
// A move to 0 does not stop on either range: it seats on the bottom stop and rezeros (below).
constexpr float kHoldRange = 20.0f;            // motor deg (~0.6 cm)
constexpr std::uint32_t kHoldTimeMs = 1000;

lemlib::SmartMotor motor(&extension_motors, &extension_rotation, lemlib::PID(kP, kI, kD), kSettleRange, 0.0f,
                         1.0f / static_cast<float>(constants::kExtensionRotationCentidegPerMotorDeg));

// Moves to encoder 0 are the physical bottom. The settle band above brakes a home still short of that stop, so once
// within kBottomHandoffDeg (outside kHoldRange, so the hold timer never gets to brake it), push down until the
// carriage stalls, then hold there. Do not tare, and do not aim the PID back at 0: the carriage is still above 0, and
// kP drives full power until 1.3 cm out, so that chase chatters. A stall above the real stop used to call
// setPosition(0), which renamed that high spot to 0, so the next raise (same encoder number) sat higher every grab.
enum class Bottom { Idle, Approach, Push };
std::atomic<Bottom> bottom{Bottom::Idle};
constexpr float kBottomTargetDeg = 2.0f;          // a command this close to 0 is a bottom home
constexpr float kBottomHandoffDeg = 25.0f;        // ~0.75 cm: past kHoldRange (20), before the PID may brake
constexpr int kBottomPushPower = -40;             // of 127. A seat, not the 70% travel cap
constexpr float kBottomStallDeg = 3.0f;           // ~0.09 cm over kBottomStallWindowMs
constexpr std::uint32_t kBottomStallWindowMs = 150;
constexpr std::uint32_t kBottomPushMinMs = 200;   // the first moment of the push is stiction, not the stop
constexpr std::uint32_t kBottomPushTimeoutMs = 800;
constexpr std::uint32_t kBottomLoopMs = 10;

void bottom_loop() {
    std::uint32_t push_start = 0;
    std::uint32_t window_start = 0;
    float window_pos = 0.0f;
    std::uint32_t now = pros::millis();
    while (true) {
        const Bottom state = bottom.load();
        const float pos = motor.getRotation();
        const float goal = motor.getTarget();
        if (state == Bottom::Approach && std::isfinite(pos) && std::fabs(goal) <= kBottomTargetDeg &&
            pos - goal < kBottomHandoffDeg) {
            Bottom expected = Bottom::Approach;
            if (bottom.compare_exchange_strong(expected, Bottom::Push)) {
                motor.setManual(kBottomPushPower);
                push_start = window_start = now;
                window_pos = pos;
            }
        } else if (state == Bottom::Push && std::isfinite(pos)) {
            motor.setManual(kBottomPushPower);
            if (now - push_start >= kBottomPushMinMs && now - window_start >= kBottomStallWindowMs) {
                const bool stalled = std::fabs(pos - window_pos) < kBottomStallDeg;
                if (stalled || now - push_start >= kBottomPushTimeoutMs) {
                    Bottom expected = Bottom::Push;
                    if (bottom.compare_exchange_strong(expected, Bottom::Idle)) {
                        motor.holdCurrent(); // brake where it stopped; the startup zero stays
                    }
                }
                window_start = now;
                window_pos = pos;
            }
        }
        pros::Task::delay_until(&now, kBottomLoopMs);
    }
}

// set_high_slow(): above kHighSlowAboveCm (L5's lift) the power is capped at kHighSlowFraction of full, the cap easing
// down from full over the kHighSlowRampCm below it, so the lift slows gradually instead of stopping hard. Only for
// moves to a target (the stage macros: a stage, the score's lift-up, home); the driver's manual lift (set_manual) is
// never capped.
std::atomic<bool> high_slow{false};
std::atomic<bool> manual_now{false}; // the last command was set_manual()
constexpr double kHighSlowAboveCm = 33.8; // L5's lift before the driver presets moved into the base (2026-12-03)
constexpr double kHighSlowRampCm = 6.0;
constexpr float kHighSlowFraction = 0.75f;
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
    const float cap = 127.0f * static_cast<float>(1.0 - t * (1.0 - kHighSlowFraction));
    return std::clamp(output, -cap, cap);
}

}

void init() {
    extension_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motor.setSettleTime(kSettleTimeMs);
    motor.setSettleHold(kHoldRange, kHoldTimeMs);
    motor.setOutputFilter(high_slow_filter);
    // The position counter is 0 after a power-up, and it stays at the old total if the brain was already on (that
    // total was 1 rotation, then an earlier reset wrote it to 0). Call the current count 0 cm without set_position,
    // so the PID does not turn the shaft and the number on the brain does not change.
    for (int attempt = 0; attempt < 20; ++attempt) {
        if (extension_rotation.get_position() != PROS_ERR) {
            motor.reset();
            break;
        }
        pros::delay(10);
    }
    motor.setMaxReversePower(constants::kExtensionDownPower); // coming down at 70% at most
    motor.start();
    pros::Task bottom_task(bottom_loop, "Lift bottom");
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
    if (std::isfinite(height) && std::fabs(height) <= kBottomTargetDeg) {
        if (bottom.load() != Bottom::Push) {
            bottom = Bottom::Approach;
        }
    } else {
        bottom = Bottom::Idle;
    }
}

// No software limits on purpose: if the encoder skips, the driver still has full manual control.
void set_manual(int power) {
    manual_now = true;
    bottom = Bottom::Idle;
    motor.setManual(power);
}

double height() {
    return motor.getRotation();
}

double target() {
    return motor.getTarget();
}

bool is_settled() {
    return bottom.load() == Bottom::Idle && motor.isSettled();
}

}
