#include "autons/skills/skills_steps.hpp"

namespace autons::skills::cosmos {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/** Where it starts: its back to neutral goal 1, facing the red wall. */
lemlib::Pose start_pose() {
    return {133.25f, 48.0f, 0.0f};
}

void setup() {
    start_at(start_pose());
}

/**
 * The new skills (the user, 2026-12-28), so far two pins on goal 1. The preload: clamps it, backs straight onto the goal
 * and resets there, then the lift to 18 cm and the arm over to 316 deg, a slam down onto the post, the score and home.
 * Then wall pin 4, straight ahead: the match autons' ram (match_steps' ram_wall_pin, whose arm and claw are off for
 * route testing), the grab, straight back onto goal 1 and scored at L2 as Secondary does. Then a
 * swing off the goal to face the y = 0 wall, forward, a
 * turn to put its back to the flower at (120, 24), back through it, and straight at the near loader. Marks 1001-1013.
 */
void run() {
    telemetry::route("skills cosmos");
    grab_wait();
    telemetry::mark(1001);
    chassis.moveToPoint(120, 48, 1200, {.forwards = false, .maxSpeed = 60, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 1, straight back
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1002);
    elevator::aim({18.0, 316.0}, kPreloadSwing); // note: inertia pushes the arm back out, so it aims past where it should rest (the user, 2026-12-28; was 314)
    wait_until(preload_ready, 2500);
    telemetry::mark(1003);
    slam_preload();
    score({.drop_ms = 200, .wait_ready = false});
    telemetry::mark(1004);
    wait_claw_low();
    telemetry::mark(1005);

    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 48, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on wall pin 4 (141.8, 48)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    grab_wait();
    telemetry::mark(1006);
    aim_score(2, Goal::Neutral, true);
    chassis.moveToPoint(120, 48, 900, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(2, Goal::Neutral).lift_cm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 1, straight back
    finish_held_aim(2, Goal::Neutral);
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1007);
    score({.drop_ms = 200});
    telemetry::mark(1008);
    wait_claw_low();
    telemetry::mark(1009);

    chassis.swingToHeading(90, lemlib::DriveSide::RIGHT, 1200, {.direction = lemlib::AngularDirection::CW_CLOCKWISE}); // right side pinned, only the left drives: ends ~(132.8, 42.4) facing the y = 0 wall; its corner passes ~1.7 in off the red wall
    chassis.waitUntilDone();
    telemetry::mark(1010);
    chassis.moveToPoint(131.5, 36, 800, {.minSpeed = 1, .earlyExitRange = 1}); // forward, clear of goal 1
    chassis.waitUntilDone();
    chassis.turnToPoint(120, 24, 1000, {.forwards = false, .direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .minSpeed = 1, .earlyExitRange = 3}); // its back to the flower at (120, 24)
    telemetry::mark(1011);
    chassis.moveToPoint(118.5, 15, 1250, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // back through the flower, shoving it out of the way, as skills with donuts does
    chassis.waitUntilDone();
    pros::delay(150);
    telemetry::mark(1012);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.moveToPose(135.3, 13.75, 0, 950); // straight at the red left loader (141.6, 13.75); stops here for now, no push or grab
    chassis.waitUntilDone();
    telemetry::mark(1013);
}

}
