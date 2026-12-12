#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/angle.hpp"
#include "util/units.hpp"
#include <cmath>

namespace autons::match::astraea {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

struct Target {
    float x;
    float y;
};

/**
 * (x, y) moved left_in to the left of the robot's line to it and deeper_in further along that line, from where the
 * robot is now.
 */
Target left_of(float x, float y, float left_in, float deeper_in = 0.0f) {
    const lemlib::Pose at = chassis.getPose();
    const float dx = x - at.x;
    const float dy = y - at.y;
    const float length = std::hypot(dx, dy);
    if (length < 1e-3f) {
        return {x, y};
    }
    const float ux = dx / length;
    const float uy = dy / length;
    return {x + deeper_in * ux - left_in * uy, y + deeper_in * uy + left_in * ux}; // (-uy, ux) is to the left
}

/** Drives straight back `in` inches along the robot's heading (field frame: facing h points along (cos h, -sin h)). */
void back_off(float in, int timeout) {
    const lemlib::Pose at = chassis.getPose();
    const float h = static_cast<float>(util::deg_to_rad(at.theta));
    chassis.moveToPoint(at.x - in * std::cos(h), at.y + in * std::sin(h), timeout, {.forwards = false});
    chassis.waitUntilDone();
}

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

void run() {
    telemetry::route("astraea");
    chassis.setPose(135.4, 73.5, 180); // the default's x, 1.5 in up the wall, facing blue; red goal 2 ahead-right
    grab_now();
    telemetry::mark(2001);
    subsystems::side_toggle::spin_staggered(-127, 200, 400); // left now, right 200 ms later, 400 ms in all
    telemetry::mark(2002);

    // Preload from the front onto red goal 2: chainbar 48 deg, lift 3 in up to hover; the claw over the goal 1.5 cm
    // short and 1 in left (its edge scrapes it), then the lift down and the claw opens.
    elevator::aim({util::in_to_cm(3.0), 48.0});
    const Target goal = left_of(120, 96, 1.0);
    chassis.moveClawTo(goal.x, goal.y, [] { return claw_reach_at_arm() + util::cm_to_in(1.5f); }, 2000,
                       {.earlyExitRange = 0.5});
    chassis.waitUntilDone();
    telemetry::mark(2003);
    lift_to(0.0);
    release_when_arrived();
    telemetry::mark(2004);
    pros::delay(350);
    back_off(5.0, 600); // the arm left up (no home)
    telemetry::mark(2005);

    // Wall pin beside red goal 2: arm 50 deg with the lift down, the claw onto it 3 in left and 2 in deeper, clamp
    // once the claw is within 2.5 in.
    elevator::aim({0.0, 50.0});
    const Target pin = left_of(141.8, 96, 3.0, 2.0); // 3 in left, 2 in deeper along the line in
    chassis.moveClawTo(pin.x, pin.y, claw_reach_at_arm, 2000, {.earlyExitRange = 0.5});
    grab_claw_near(pin.x, pin.y, claw_reach_at_arm, 2.5); // closes once the claw is within 2.5 in of the target
    chassis.waitUntilDone();
    telemetry::mark(2006);
    // Clamped; stops here for now (2026-12-12).
}

}
