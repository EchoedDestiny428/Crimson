#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"

namespace autons::match::secondary {

using namespace mech;

void setup() {
    start_at(start_pose());
}

void setup_mirror() {
    start_at(start_pose_mirror());
}

// secondary, made in PointWeaver (2026-12-17).
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * The second 15 s match auton (the user, 2026-12-17: "basically just default match but it doesn't take the pins at
 * 120,120 and 96,96"; PointWeaver's route): the preload and wall pin 5 on red goal 2 (score_preload,
 * wall_pin_5_onto_goal_2), then a donut clockwise to 90 (its front toward goal 1, which goal 2 sits in front of), out
 * to (120, 72), the one clear spot to turn in place (24 in from goals 1 and 2 and the (96, 72) pin; a turn in place
 * needs 13.1 in), a 180 deg turn, and an empty back-in to goal 1 at 40. Then a donut on goal 1 to 0 to face wall pin
 * 4 at (141.8, 48), its ram, and back onto goal 1 at L2 neutral (its first added pin), with skills' hold on the 315
 * deg aim. 3 pins, 30 points; PointWeaver's ghost 9.84 s, robot ~13.1 s. Mirrored (on_side()) onto red goal 3, goal
 * 4b at (48, 120) and wall pin 3 at (48, 141.8); the wall-pin robot spots keep the aim on the robot's side. Marks:
 * 1001-1009 the shared steps, then 1020 on.
 */
void two_goals(bool mirror) {
    const lemlib::Pose goal1 = on_side({120.0f, 48.0f, 0.0f}, mirror);
    const lemlib::Pose goal2 = on_side({120.0f, 96.0f, 0.0f}, mirror);
    const lemlib::Pose turn_spot = on_side({120.0f, 72.0f, 0.0f}, mirror);
    const lemlib::Pose wall4_spot = mirror ? lemlib::Pose(47.0f, 135.5f) : lemlib::Pose(135.5f, 49.0f);
    const double goal1_lift_cm = elevator::preset(2, Goal::Neutral).lift_cm;
    score_preload(mirror);
    wall_pin_5_onto_goal_2(mirror);
    donut_on_goal(goal2, heading_on_side(90.0f, mirror), 1400); // note: 90 deg clockwise, its front toward goal 1
    wait_claw_low();
    chassis.moveToPoint(turn_spot.x, turn_spot.y, 1150, {.minSpeed = 1, .earlyExitRange = 1}); // note: (120, 72), 24 in from goal 2, goal 1 and the (96, 72) pin: room to turn in place
    telemetry::mark(1020);
    chassis.turnToHeading(heading_on_side(-90.0f, mirror), 1000, {.minSpeed = 1, .earlyExitRange = 3}); // note: 180 deg, its back to goal 1
    chassis.moveToPoint(goal1.x, goal1.y, 600, {.forwards = false, .minSpeed = 1, .earlyExitRange = 19.2}); // goal 1
    chassis.moveToPoint(goal1.x, goal1.y, 900, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // goal 1, note: the claw is empty: 40, as the old donut seats
    chassis.waitUntilDone();
    telemetry::mark(1021);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1022);
    donut_on_goal(goal1, heading_on_side(0.0f, mirror), 1400, 80.0f); // note: 90 deg clockwise to face wall pin 4; exit hold as before wall pin 5's ram
    ram_wall_pin(wall4_spot); // claw on wall pin 4 (141.8, 48), note: aim right -1, as wall pin 5
    telemetry::mark(1023);
    skills::aim_score(2, Goal::Neutral, true);
    chassis.moveToPoint(goal1.x, goal1.y, 900, {.forwards = false, .maxSpeed = entry_speed(goal1_lift_cm), .minSpeed = 1, .earlyExitRange = 8}); // goal 1, note: ~8.3 in, all of it slow (~45)
    skills::finish_held_aim(2, Goal::Neutral);
    chassis.waitUntilDone();
    telemetry::mark(1024);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17, .holdPower = 40});
    score(kCupPin1Score);
    telemetry::mark(1025);
}

/** Where it starts: the same as Preload and Default. */
lemlib::Pose start_pose() {
    return preload::start_pose();
}

/** Where the mirror starts, on red goal 3's side. */
lemlib::Pose start_pose_mirror() {
    return preload::start_pose_mirror();
}

void run() {
    telemetry::route("secondary");
    two_goals(false);
}

void run_mirror() {
    telemetry::route("secondary mirror");
    two_goals(true);
}

}
