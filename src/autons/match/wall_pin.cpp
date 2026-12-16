#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "util/units.hpp"

namespace autons::match::wall_pin {

using namespace mech;

// The 5 pin mirror without the free pins (2026-12-16): the preload onto red goal 3 (96, 120) and one donut to face wall
// pin 1 (96, 141.8), wall pin 1 onto goal 3, then wall pin 2 (48, 141.8) onto the neutral goal (48, 120).
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

constexpr double kMatchPreloadLiftCm = kPreloadLiftCm + util::in_to_cm(0.75);

void setup_mirror() {
    start_at({72, 135.4, 180});
}

void run_mirror() {
    telemetry::route("wall pin mirror");
    drop_at_deadline(15000);
    grab_now();
    flick_side_toggles();
    pros::delay(800);

    // Preload onto red goal 3, then one donut to face wall pin 1 (96, 141.8), scoring during it.
    telemetry::mark(1001);
    chassis.moveToPoint(95.5, 120.5, 550, {.forwards = false}); // red goal 3
    swing_preload(kMatchPreloadLiftCm);
    chassis.waitUntil(7.13);
    chassis.cancelMotion();
    chassis.moveToPoint(95.5, 120.5, 1150, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    wait_until(preload_ready, 800);
    slam_preload(50);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1002);
    chassis.donut(270, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    score(kPreloadScore);

    // Wall pin 1 (96, 141.8) onto goal 3 at L2.
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(97, 135.5, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on wall pin 1 (96, 141.8)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    grab_wait();
    telemetry::mark(1003);
    chassis.moveToPoint(96, 120, 400, {.forwards = false}); // red goal 3
    elevator::aim(elevator::preset(2, Goal::Alliance));
    chassis.waitUntil(2.17);
    chassis.cancelMotion();
    chassis.moveToPoint(96, 120, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    score(kCupPin1Score);

    // Wall pin 2 (48, 141.8) onto goal (48, 120) at L2: along the y = 132 lane, square to the wall at x 48, in and push.
    chassis.moveToPoint(84, 132, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveToPoint(48, 132, 1400);
    chassis.waitUntilDone();
    wait_claw_low();
    chassis.turnToHeading(270, 700, {.minSpeed = 1, .earlyExitRange = 3});
    raise_for_wall_pin();
    chassis.moveToPoint(48, 135.5, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on wall pin 2 (48, 141.8)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    grab_wait();
    telemetry::mark(1004);
    chassis.moveToPoint(48, 120, 500, {.forwards = false}); // goal (48, 120)
    elevator::aim(elevator::preset(2, Goal::Neutral));
    chassis.waitUntil(2.17);
    chassis.cancelMotion();
    chassis.moveToPoint(48, 120, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(48, 120, {.distance = 7.17, .holdPower = 40});
    score(Score{.push_down_cm = 5.0});
}

}
