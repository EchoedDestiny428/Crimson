#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/units.hpp"
#include <cmath>

namespace autons::match::astraea {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

void run() {
    telemetry::route("astraea");
    chassis.setPose(135.4, 73.5, 180); // the default's x, 1.5 in up the wall, facing blue
    grab_now();
    telemetry::mark(2001);
    subsystems::side_toggle::spin_staggered(-127, 200, 400); // left now, right 200 ms later, 400 ms in all
    telemetry::mark(2002);

    // Preload from the front onto red goal 2, square to it: to (120, 80), turn to face +Y (-90), straight in to
    // (120, 87), where the claw (chainbar 48 deg, lift 3 in up to hover) is over the goal; then the lift down and the
    // claw opens.
    elevator::aim({util::in_to_cm(3.0), 48.0});
    chassis.moveToPoint(120, 80, 1000, {.minSpeed = 30}); // ~17 in, turning ~23 deg; carries on as it passes the point
    chassis.turnToHeading(-90, 600);                                           // ~67 deg
    chassis.moveToPoint(120, 87, 700);                                          // 7 in straight in
    chassis.waitUntilDone();
    telemetry::mark(2003);
    lift_to(0.0);
    release_when_arrived();
    telemetry::mark(2004);
    pros::delay(350);
    chassis.moveToPoint(120, 80, 500, {.forwards = false, .minSpeed = 40}); // 7 in back; carries on as it passes the point
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Wall pin: on the line from (120, 80) through (132, 92) (heading 315), to 1 in past (132, 92), arm 51 deg with the
    // lift down; turn onto the line first, then straight along it, clamp within 0.5 in.
    elevator::aim({0.0, 51.0});
    chassis.turnToPoint(132.71, 92.71, 500);                    // ~45 deg
    chassis.moveToPoint(132.71, 92.71, 1100, {.minSpeed = 50}); // 18 in, at least 50/127 all the way in
    grab_near(132.71, 92.71, 0.5);
    chassis.waitUntilDone();
    telemetry::mark(2006);

    // Back straight up the same line to (120, 80), and stop.
    chassis.moveToPoint(120, 80, 1100, {.forwards = false}); // 18 in back
    chassis.waitUntilDone();
    telemetry::mark(2007);
    // Stops here for now (2026-12-13).
}

}
