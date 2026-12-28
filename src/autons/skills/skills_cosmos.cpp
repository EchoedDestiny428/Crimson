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
 * The new skills (the user, 2026-12-28), so far only the preload: clamps it, backs straight onto goal 1 and resets
 * there, then the lift to 18 cm and the arm over to 314 deg, a slam down onto the post, the score and home.
 * Marks 1001-1005.
 */
void run() {
    telemetry::route("skills cosmos");
    grab_wait();
    telemetry::mark(1001);
    chassis.moveToPoint(120, 48, 1200, {.forwards = false, .maxSpeed = 60, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 1, straight back
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1002);
    elevator::aim({18.0, 314.0}, kPreloadSwing);
    wait_until(preload_ready, 2500);
    telemetry::mark(1003);
    slam_preload();
    score({.drop_ms = 200, .wait_ready = false});
    telemetry::mark(1004);
    wait_claw_low();
    chassis.tank(0, 0); // stops the hold against goal 1
    telemetry::mark(1005);
}

}
