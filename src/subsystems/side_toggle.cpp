#include "subsystems/side_toggle.hpp"
#include "config/controls.hpp"
#include "robotconfig.hpp"

namespace subsystems::side_toggle {

namespace {

bool manual_active = false;

}

void init() {
    side_toggle_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
}

void update() {
    if (controller.get_digital(controls::kSideToggleForward)) {
        manual_active = true;
        side_toggle_motors.move(kReversePower); // Y spins them the other way (2026-12-04, was kForwardPower)
        return;
    }
    if (manual_active) {
        stop();
    }
}

void stop() {
    manual_active = false;
    side_toggle_motors.brake();
}

void spin(int power) {
    manual_active = false;
    side_toggle_motors.move(power);
}

}
