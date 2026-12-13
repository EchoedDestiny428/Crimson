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
    // Back to (118.3, 81.63), not the line start (119, 80): the robot pivots off-centre, so the turn to 320 slides it
    // (+0.70, -1.63) on average (runs 83-85: 1.4-1.9 in to the right of the line), landing it on (119, 80).
    chassis.moveToPoint(118.3, 81.63, 500, {.forwards = false}); // ~6.4 in back; stops there
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Wall pin: from (119, 80) straight along heading 320 (it drives along (cos 40, sin 40) = (0.766, 0.643)) for 20
    // in, to (134.32, 92.86) with the arm at 50.2 deg; now arm 61.2 and stopping 1.11 in short at (133.47, 92.15) for the
    // extra reach, lift down; turn to 320 first.
    elevator::aim({0.0, 61.2}); // 11 deg higher than 50.2: the claw reaches ~1.11 in further
    chassis.turnToHeading(320, 500);          // ~50 deg, sliding onto the line
    chassis.moveToPoint(133.47, 92.15, 900); // 20 in at full speed for the first 4
    chassis.waitUntil(4);
    chassis.cancelMotion();
    // The slow part on our own point drive (moveClawTo with no offset): LemLib's moveToPoint raises maxSpeed to 60
    // once it is within 7.5 in, so it sped back up over the last stretch (run 115: 2.4 V, then 5.4 V near the end).
    chassis.moveClawTo(133.47, 91.65, [] { return 0.0f; }, 1150, {.maxSpeed = 25}); // the last 16 in at max speed 25, 0.5 in lower y: a slight curve
    grab_near_or_stopped(133.47, 92.15, 1.5); // grab within 1.5 in, once it stops, or when the drive ends
    chassis.waitUntilDone();
    telemetry::mark(2006);
    pros::delay(100); // let the claw grip before backing out

    // Back 15 in straight up the same line (not all 20 to (119, 80)), to (122.33, 82.80); turn its back to red goal 2,
    // back onto it (slow last part, then the goal reset holding it on), and score the wall pin on alliance L2 with the lift 1.25 in higher, as before
    // (285f236). From the goal it can line up the same drive for the wall pin at (141.8, 48).
    chassis.moveToPoint(122.33, 82.80, 950, {.forwards = false}); // 15 in back
    chassis.waitUntilDone();
    telemetry::mark(2007);
    chassis.turnToPoint(120, 96, 700, {.forwards = false}); // ~120 deg, 320 -> ~80
    const elevator::Pose l2 = elevator::preset(2, elevator::Goal::Alliance);
    elevator::aim({l2.lift_cm + util::in_to_cm(1.25), l2.arm_deg}); // alliance L2, lift 1.25 in higher
    chassis.waitUntilDone();
    chassis.moveToPoint(120, 96, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // ~5 in at 40
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2008);
    score(Score{});
    telemetry::mark(2009);

    // Wall pin 2, at (141.8, 48): the first wall pin's approach mirrored across y = 72 (its pin at (141.8, 96)). Off the
    // goal ahead to (119, 64) (mirrors (119, 80)), turn to 40 (mirrors 320; drives along (0.766, -0.643)), full speed
    // for 4 in, then the last 16 in at max speed 25 to (133.47, 51.85) (mirrors (133.47, 92.15)), curving 0.5 in toward
    // +y (mirrors the first's 0.5 in lower y); same three-way grab.
    chassis.moveToPoint(119, 64, 1000); // ~25 in ahead off the goal, facing ~80 already
    chassis.waitUntilDone();
    telemetry::mark(2010);
    elevator::aim({0.0, 61.2});
    chassis.turnToHeading(40, 500); // ~40 deg
    chassis.moveToPoint(133.47, 51.85, 900); // 20 in at full speed for the first 4
    chassis.waitUntil(4);
    chassis.cancelMotion();
    chassis.moveClawTo(133.47, 52.35, [] { return 0.0f; }, 1150, {.maxSpeed = 25}); // the last 16 in at max speed 25 (no LemLib speed-up), 0.5 in higher y: a slight curve
    grab_near_or_stopped(133.47, 51.85, 1.5); // grab within 1.5 in, once it stops, or when the drive ends
    chassis.waitUntilDone();
    telemetry::mark(2011);
    pros::delay(100); // let the claw grip
    elevator::set_arm_min_power(-1); // back to the usual minimum push
    elevator::set_arm_active_hold(false);
    // Stops here for now (2026-12-13).
}

}
