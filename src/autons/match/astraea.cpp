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
    elevator::set_arm_min_power(30); // a gentler minimum push than 45
    elevator::set_arm_active_hold(true); // gravity feedforward and a stiff spring at the target instead of braking
    telemetry::mark(2001);
    subsystems::side_toggle::spin_staggered(-127, 200, 400); // left now, right 200 ms later, 400 ms in all
    telemetry::mark(2002);

    // Preload from the front onto red goal 2, square to it on the x = 119 line: to (119, 80), turn to face +Y (-90), straight in
    // to (119, 88), where the claw (chainbar 48 deg, lift 3 in up to hover) is over the goal; then the lift down and the
    // claw opens.
    elevator::aim({util::in_to_cm(3.0), 48.0});
    chassis.moveToPoint(119, 80, 1000); // ~17 in, turning ~23 deg; stops there
    chassis.turnToHeading(-90, 600);                                           // ~67 deg
    chassis.moveToPoint(119, 88, 700);                                          // 8 in straight in
    chassis.waitUntilDone();
    telemetry::mark(2003);
    lift_to(0.0);
    elevator::park_arm(45.0); // the chainbar 3 deg further down (48 -> 45, toward straight down in front) as the lift drops
    release_when_arrived();
    telemetry::mark(2004);
    pros::delay(350);
    // Back to (118.1, 83.1): the driver line (run 188, 2026-12-13) starts at (120.8, 82.2), and the turn slides the
    // robot off-centre: from (118.3, 81.63) runs 113/115 started the line at (120.7-120.8, 80.8), (+2.45, -0.82) for
    // the 50 deg turn to 320; the 55 deg turn to 325 about 10% more.
    chassis.moveToPoint(118.1, 83.1, 500, {.forwards = false}); // ~5 in back; stops there
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Wall pin on the driver line (run 188): from (120.8, 82.2) straight along heading 325 (-35) to (134.2, 91.6),
    // 16.4 in at full speed (the driver hit it at ~45 in/s and stopped dead); the line meets the pin's x 0.9 in left of
    // it. Arm 61.2 with the lift down.
    elevator::aim({0.0, 61.2});
    chassis.turnToHeading(325, 500);        // ~55 deg, sliding onto the line
    chassis.moveToPoint(134.2, 91.6, 1000); // full speed, straight
    grab_near_or_stopped(134.2, 91.6, 1.5); // grab within 1.5 in, once it stops, or when the drive ends
    chassis.waitUntilDone();
    telemetry::mark(2006);
    pros::delay(100); // let the claw grip before backing out

    // Back 15 in straight up the same line, to (121.9, 83.0); turn its back to red goal 2,
    // back onto it (slow last part, then the goal reset holding it on), and score the wall pin on alliance L2 with the lift 1.25 in higher, as before
    // (285f236). From the goal it can line up the same drive for the wall pin at (141.8, 48).
    chassis.moveToPoint(121.9, 83.0, 950, {.forwards = false}); // 15 in back
    chassis.waitUntilDone();
    telemetry::mark(2007);
    chassis.turnToPoint(120, 96, 700, {.forwards = false}); // ~115 deg, 325 -> ~80
    const elevator::Pose l2 = elevator::preset(2, elevator::Goal::Alliance);
    elevator::aim({l2.lift_cm + util::in_to_cm(1.25), l2.arm_deg}); // alliance L2, lift 1.25 in higher
    chassis.waitUntilDone();
    chassis.moveToPoint(120, 96, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // ~5 in at 40
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2008);
    score(Score{});
    telemetry::mark(2009);

    // Wall pin 2, at (141.8, 48): the driver line mirrored across y = 72. Off the goal ahead to (120.8, 61.8), turn to
    // 35, then straight at full speed to (134.2, 52.4); same three-way grab.
    chassis.moveToPoint(120.8, 61.8, 1000); // ~27 in ahead off the goal, facing ~80 already
    chassis.waitUntilDone();
    telemetry::mark(2010);
    elevator::aim({0.0, 61.2});
    chassis.turnToHeading(35, 500); // ~45 deg
    chassis.moveToPoint(134.2, 52.4, 1000); // full speed, straight
    grab_near_or_stopped(134.2, 52.4, 1.5); // grab within 1.5 in, once it stops, or when the drive ends
    chassis.waitUntilDone();
    telemetry::mark(2011);
    pros::delay(100); // let the claw grip
    elevator::set_arm_min_power(-1); // back to the usual minimum push
    elevator::set_arm_active_hold(false);
    // Stops here for now (2026-12-13).
}

}
