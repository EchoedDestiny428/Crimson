#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "util/units.hpp"
#include <cmath>

namespace autons::match::five_pin {

using namespace mech;

// The 5-pin 15 s auton from opt-15s (2026-12-16), reordered: the preload onto red goal 2 and one donut to face wall pin 1,
// wall pin 1 onto goal 2, the free pins (96, 96) and (120, 121) onto goal 2 driven to like skills (stop with the claw
// 5 in short, then the last 5 in at 30), then wall pin 2 onto goal 1.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

constexpr double kMatchPreloadLiftCm = kPreloadLiftCm + util::in_to_cm(0.75);

void setup() {
    start_at({135.4, 72, 90});
}

void run() {
    telemetry::route("five pin");
    drop_at_deadline(15000);
    grab_now();
    flick_side_toggles();
    pros::delay(800);

    // Preload onto red goal 2, then one donut to face wall pin 1 (141.8, 96), scoring during it.
    telemetry::mark(1001);
    chassis.moveToPoint(120.5, 95.5, 550, {.forwards = false}); // red goal 2
    swing_preload(kMatchPreloadLiftCm);
    chassis.waitUntil(7.13);
    chassis.cancelMotion();
    chassis.moveToPoint(120.5, 95.5, 1150, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    wait_until(preload_ready, 800);
    slam_preload(50);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1002);
    chassis.donut(0, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    score(kPreloadScore);

    // Wall pin 1 (141.8, 96) onto goal 2 at L2.
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 97, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on wall pin 1 (141.8, 96)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    grab_wait();
    telemetry::mark(1003);
    chassis.moveToPoint(120, 96, 400, {.forwards = false}); // red goal 2
    elevator::aim(elevator::preset(2, Goal::Alliance));
    chassis.waitUntil(2.17);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    score(kCupPin1Score);

    // Free pin (96, 96) onto goal 2 at L3: off the goal to x = 132, round by (120, 82), the claw stopped 5 in short, then
    // the last 5 in at 30.
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        const float along = (132.0f - at.x) / std::cos(h);
        chassis.moveToPoint(132, at.y - along * std::sin(h), 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(1.0);
    chassis.turnToPoint(120, 82, 700);
    chassis.moveToPoint(120, 82, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveClawTo(96, 96, [] { return claw_reach() + 5.0f; }, 1500); // claw 5 in short of free pin (96, 96)
    chassis.moveClawTo(96, 96, claw_reach, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); });
    telemetry::mark(1004);
    pros::delay(300);
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 700, {.forwards = false}); // red goal 2
    elevator::aim(elevator::preset(3, Goal::Alliance));
    chassis.waitUntil(7.08);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(3, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    score(kCupPin2Score);

    // Free pin (120, 121) onto goal 2 at L4: 9 in off the goal, by (108, 112), the claw stopped 5 in short, then 30.
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        chassis.moveToPoint(at.x + 9.0f * std::cos(h), at.y - 9.0f * std::sin(h), 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(1.0);
    chassis.turnToPoint(108, 112, 700);
    chassis.moveToPoint(108, 112, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(120, 121, 600);
    chassis.moveClawTo(120, 121, [] { return claw_reach() + 0.5f + 5.0f; }, 1500); // claw 5 in short of free pin (120, 121)
    chassis.moveClawTo(120, 121, [] { return claw_reach() + 0.5f; }, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); });
    telemetry::mark(1005);
    pros::delay(300);
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 550, {.forwards = false}); // red goal 2
    elevator::aim(elevator::preset(4, Goal::Alliance));
    chassis.waitUntil(5.31);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(4, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    score(Score{});

    // Wall pin 2 (141.8, 48) onto goal 1 at L2: down the x = 132 lane, square to the wall at y 48, in and push.
    chassis.moveToPoint(132, 84, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveToPoint(132, 48, 1400);
    chassis.waitUntilDone();
    wait_claw_low();
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 48, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on wall pin 2 (141.8, 48)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    grab_wait();
    telemetry::mark(1006);
    chassis.moveToPoint(120, 48, 500, {.forwards = false}); // goal 1
    elevator::aim(elevator::preset(2, Goal::Neutral));
    chassis.waitUntil(2.17);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 48, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    score(Score{.push_down_cm = 5.0});
}

// The same auton reflected across the y = x diagonal, onto red goal 3 (96, 120) and goal (48, 120): (x, y) -> (y, x),
// heading h -> 270 - h.
void setup_mirror() {
    start_at({72, 135.4, 180});
}

void run_mirror() {
    telemetry::route("five pin mirror");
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

    // Free pin (96, 96) onto goal 3 at L3: off the goal to y = 132, round by (82, 120), the claw stopped 5 in short, then
    // the last 5 in at 30.
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        const float along = (at.y - 132.0f) / std::sin(h);
        chassis.moveToPoint(at.x + along * std::cos(h), 132, 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(1.0);
    chassis.turnToPoint(82, 120, 700);
    chassis.moveToPoint(82, 120, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveClawTo(96, 96, [] { return claw_reach() + 5.0f; }, 1500); // claw 5 in short of free pin (96, 96)
    chassis.moveClawTo(96, 96, claw_reach, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); });
    telemetry::mark(1004);
    pros::delay(300);
    chassis.turnToPoint(96, 120, 700, {.forwards = false});
    chassis.moveToPoint(96, 120, 700, {.forwards = false}); // red goal 3
    elevator::aim(elevator::preset(3, Goal::Alliance));
    chassis.waitUntil(7.08);
    chassis.cancelMotion();
    chassis.moveToPoint(96, 120, 550, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(3, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17});
    score(kCupPin2Score);

    // Free pin (121, 120) onto goal 3 at L4: 9 in off the goal, by (112, 108), the claw stopped 5 in short, then 30.
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        chassis.moveToPoint(at.x + 9.0f * std::cos(h), at.y - 9.0f * std::sin(h), 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(1.0);
    chassis.turnToPoint(112, 108, 700);
    chassis.moveToPoint(112, 108, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(121, 120, 600);
    chassis.moveClawTo(121, 120, [] { return claw_reach() + 0.5f + 5.0f; }, 1500); // claw 5 in short of free pin (121, 120)
    chassis.moveClawTo(121, 120, [] { return claw_reach() + 0.5f; }, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); });
    telemetry::mark(1005);
    pros::delay(300);
    chassis.turnToPoint(96, 120, 700, {.forwards = false});
    chassis.moveToPoint(96, 120, 550, {.forwards = false}); // red goal 3
    elevator::aim(elevator::preset(4, Goal::Alliance));
    chassis.waitUntil(5.31);
    chassis.cancelMotion();
    chassis.moveToPoint(96, 120, 550, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(4, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17});
    score(Score{});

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
    telemetry::mark(1006);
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
