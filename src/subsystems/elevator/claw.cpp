#include "subsystems/elevator/claw.hpp"
#include "config/controls.hpp"
#include "pros/rtos.hpp"
#include "robotconfig.hpp"
#include "subsystems/elevator/constants.hpp"
#include "subsystems/elevator/extension.hpp"
#include <cmath>

namespace subsystems::elevator::claw {

namespace {

bool lift_pending = false; // clamped, waiting kClampLiftDelayMs before lifting
std::uint32_t clamped_at_ms = 0;
// The clamp lifted the lift (lift_off_floor): from where, and to where (motor deg), so unclamping can put it back.
bool raised = false;
double raised_from_deg = 0.0;
double raised_to_deg = 0.0;
constexpr double kStillThereDeg = 30.0; // ~1 cm: the lift target is still where the clamp put it

// Lifts to kClampLiftCm if the lift is headed anywhere lower, so the clamped cup clears the
// floor. A lift already above that stays where it is.
void lift_off_floor() {
    const double clear_deg = constants::extension_cm_to_motor_deg(constants::kClampLiftCm);
    const double before = extension::target();
    if (!(before >= clear_deg)) { // also catches a NaN target
        extension::set_target(clear_deg);
        raised = true;
        raised_from_deg = std::isfinite(before) ? before : 0.0;
        raised_to_deg = clear_deg;
    }
}

// Unclamping undoes the clamp's lift: back down to where it was before, but only if nothing else has moved the lift
// since (a stage, a score, Up/Down by hand); then the lift belongs to that.
void lower_after_unclamp() {
    if (raised && std::fabs(extension::target() - raised_to_deg) < kStillThereDeg) {
        extension::set_target(raised_from_deg);
    }
    raised = false;
}

}

void update() {
    if (controller.get_digital_new_press(controls::kClawPiston) ||
        controller.get_digital_new_press(controls::kOuttake)) {
        toggle();
        lift_pending = claw_piston.is_extended(); // just clamped; opening cancels a pending lift
        clamped_at_ms = pros::millis();
        if (lift_pending) {
            raised = false; // a fresh clamp: its own lift (if any) is what an unclamp undoes
        } else {
            lower_after_unclamp();
        }
    }
    if (lift_pending && pros::millis() - clamped_at_ms >= static_cast<std::uint32_t>(constants::kClampLiftDelayMs)) {
        lift_pending = false;
        lift_off_floor();
    }
}

void toggle() {
    claw_piston.toggle();
}

// Measured on the robot: the piston retracted is the open claw, extended is closed.
void open() {
    claw_piston.retract();
}

void close() {
    claw_piston.extend();
}

void grab() {
    close();
}

bool is_closed() {
    return claw_piston.is_extended();
}

void prime() {
    open();
}

void release() {
    open();
}

}
