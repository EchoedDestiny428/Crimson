#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "util/units.hpp"
#include <cmath>

namespace autons::match::astraea {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

/**
 * Red side, from the old 15 s start. The preload goes onto red goal 2 exactly as the 15 s auton scores it; then one
 * donut to face wall pin 5 and a straight drive onto it with the arm at 61.2 deg; then the two yellow pins, each a
 * short straight drive off the goal and a moveClawTo onto the pin, back onto red goal 2 for every score.
 */
void run() {
    telemetry::route("astraea");
    chassis.setPose(135.4, 72, 90); // the 15 s start
    grab_now();
    elevator::set_arm_min_power(30);     // a gentler minimum push than 45
    elevator::set_arm_active_hold(true); // gravity feedforward and a stiff spring at the target instead of braking
    flick_side_toggles();
    pros::delay(800);
    telemetry::mark(2001);

    // Preload onto red goal 2, as the 15 s auton: back straight up x = 120, slow for the last part, goal reset, slam.
    chassis.moveToPoint(120.5, 95.5, 550, {.forwards = false});
    swing_preload(7.5 + util::in_to_cm(0.75));
    chassis.waitUntil(7.13);
    chassis.cancelMotion();
    chassis.moveToPoint(120.5, 95.5, 1150, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2002);
    wait_until(preload_ready, 800);
    slam_preload();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(2003);

    // One donut, 90 -> 0, to face wall pin 5 (141.8, 96) across the goal; the preload scores once it ends.
    chassis.donut(0, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 0.5, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(2004);
    score({.drop_ms = 350, .lower_below_arm_deg = 0.0, .park_arm_deg = 30.0}); // the preload score, parking at 30 instead of homing
    wait_claw_low();

    // Wall pin 5: arm to 61.2 deg (the claw reaches ~10 in) and wait until it's there, then straight ahead until the
    // claw is 1.5 in past it (~6 in).
    raise_for_wall_pin(61.2);
    wait_until([] { return std::fabs(elevator::pose().arm_deg - 61.2) < 1.5; }, 1200);
    // The claw 1.5 in past the pin's point, so it drives further onto it.
    chassis.moveClawTo(141.8, 96, [] { return claw_reach_at_arm() - 1.5f; }, 700);
    grab_claw_near(141.8, 96, [] { return claw_reach_at_arm() - 1.5f; }, 1.0); // within 1 in, or when the drive ends
    chassis.waitUntilDone();
    telemetry::mark(2005);
    pros::delay(100); // let the claw grip

    // Back onto red goal 2 (~4.5 in, slow), score the wall pin second.
    chassis.moveToPoint(120, 96, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    elevator::aim({19.0, 308.5});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2006);
    score({.drop_ms = 75, .park_arm_deg = 30.0}); // cup pin 1's score, parking at 30 instead of homing
    wait_claw_low();

    // Yellow pin (120, 120): 4 in straight off the goal toward the wall (flowing on), then moveClawTo turns onto it.
    chassis.moveToPoint(131.2, 96, 600, {.minSpeed = 60, .earlyExitRange = 2});
    chassis.moveClawTo(120, 120, claw_reach, 1500, {.minSpeed = 1, .earlyExitRange = 0.5});
    grab_claw_near(120, 120);
    chassis.waitUntilDone();
    telemetry::mark(2007);
    pros::delay(100);

    // Back onto red goal 2 from the +Y side, slow for the last part; score it third.
    chassis.moveToPoint(120, 96, 550, {.forwards = false});
    elevator::aim({34.0, 308.5});
    chassis.waitUntil(5.31);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 400, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2008);
    score({.drop_ms = 100, .lower_below_arm_deg = 260.0, .park_arm_deg = 30.0}); // cup pin 2's score, parking at 30
    wait_claw_low();

    // Yellow pin (96, 96): 4 in straight off the goal along +Y (flowing on), then moveClawTo turns onto it.
    chassis.moveToPoint(120, 107.2, 600, {.minSpeed = 60, .earlyExitRange = 2});
    chassis.moveClawTo(96, 96, claw_reach, 1500, {.minSpeed = 1, .earlyExitRange = 0.5});
    grab_claw_near(96, 96);
    chassis.waitUntilDone();
    telemetry::mark(2009);
    pros::delay(100);

    // Back onto red goal 2 from the -X side, slow for the last part; score it fourth, at L4.
    chassis.moveToPoint(120, 96, 700, {.forwards = false});
    elevator::aim({15.8, 220.5});
    chassis.waitUntil(7.08);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2010);
    score({.park_arm_deg = 30.0}); // parking at 30 instead of homing
    telemetry::mark(2011);
    elevator::set_arm_min_power(-1); // back to the usual minimum push
    elevator::set_arm_active_hold(false);
}

}
