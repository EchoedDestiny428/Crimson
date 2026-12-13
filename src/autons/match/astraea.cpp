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

    // Preload from the front onto red goal 2, square to it on the x = 118.5 line: to (118.5, 80), turn to face +Y (-90), straight in
    // to (118.5, 88), where the claw (chainbar 48 deg, lift 3 in up to hover) is over the goal; then the lift down and the
    // claw opens.
    elevator::aim({util::in_to_cm(3.0), 48.0});
    chassis.moveToPoint(118.5, 80, 1000); // ~17 in, turning ~23 deg; stops there
    chassis.turnToHeading(-90, 600);                                           // ~67 deg
    chassis.moveToPoint(118.5, 88, 700);                                        // 8 in straight in
    chassis.waitUntilDone();
    telemetry::mark(2003);
    lift_to(0.0);
    elevator::park_arm(45.0); // the chainbar 3 deg further down (48 -> 45, toward straight down in front) as the lift drops
    release_when_arrived();
    telemetry::mark(2004);
    pros::delay(350);
    // Back to (117.8, 81.63), not the line start (118.5, 80): the robot pivots off-centre, so the turn to 320 slides it
    // (+0.70, -1.63) on average (runs 83-85: 1.4-1.9 in to the right of the line), landing it on (118.5, 80).
    chassis.moveToPoint(117.8, 81.63, 500, {.forwards = false}); // ~6.4 in back; stops there
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Wall pin, swung in: from (118.5, 80) straight along heading 320 (it drives along (cos 40, sin 40) = (0.766, 0.643))
    // for 16.2 in, stopping short at (130.91, 90.41) (arm 50.2 deg, lift down; 2 in further back than the 18.2 in
    // worked out from the arc, 2026-12-13); then a swing with the right side locked
    // (pivot on the right wheels, 5.61 in to its right, at (135.54, 87.39)) and the left side driving forward, clockwise
    // to 340. The claw (9.04 in ahead at 50.2 deg) sweeps an arc 10.6 in around the pivot that passes through the wall
    // pin (141.8, 96) at about 338, so it clamps once the claw is within 1 in of the pin. Back to (118.5, 80) after.
    elevator::aim({0.0, 50.2});
    chassis.turnToHeading(320, 500);          // ~50 deg, sliding onto the line
    chassis.moveToPoint(130.91, 90.41, 900); // 16.2 in at full speed for the first 11.2
    chassis.waitUntil(11.2);
    chassis.cancelMotion();
    chassis.moveToPoint(130.91, 90.41, 600, {.maxSpeed = 50}); // the last 5 in at max speed 50
    chassis.waitUntilDone();
    chassis.swingToHeading(340, lemlib::DriveSide::RIGHT, 500); // ~20 deg clockwise, the left side swinging in
    grab_claw_near(141.8, 96, claw_reach_at_arm, 1.0);
    chassis.waitUntilDone();
    telemetry::mark(2006);

    // Back to (118.5, 80), and stop.
    chassis.moveToPoint(118.5, 80, 1150, {.forwards = false}); // ~19 in back
    chassis.waitUntilDone();
    telemetry::mark(2007);
    // Stops here for now (2026-12-13).
}

}
