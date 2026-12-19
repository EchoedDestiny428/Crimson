#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"

namespace autons::match::default_match {

using namespace mech;

void setup() {
    start_at(start_pose());
}

void setup_mirror() {
    start_at(start_pose_mirror());
}

// default, made in PointWeaver (wall pin first, 4 pins, 2026-12-17).
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * The 15 s match auton (the user, 2026-12-17; PointWeaver's route): the preload and wall pin 5 on red goal 2
 * (score_preload, wall_pin_5_onto_goal_2), a donut counterclockwise to -90, (120, 120) onto goal 2 at L3, a donut on
 * to 180, then (96, 96) straight back onto goal 2 at L4 (~17.7 in, all of it slow, as the old 4-pin route's L4: aimed
 * in one move, Score{}). All 4 pins on red goal 2, as the old 4-pin route, but with 226 deg of donuts against its 405:
 * PointWeaver's model has the 4th score at 13.4 s (ghost 9.41 s). The user chose this over carrying (96, 96) to goal 1
 * at L2 neutral, which the model put at 14.7 s, on the edge of 15. The (120, 120) back-in carries a 315 deg score
 * (lift 39 cm), so its aim holds at kLowAimHoldDeg and finishes in the slow part (skills' hold; run 550 tipped without
 * it). Mirrored (on_side()) onto red goal 3; the free pins' robot spots are the old Default mirror's (aim right kept on
 * the robot's side). Marks: 1001-1009 the shared steps, then 1010 on.
 */
void four_pin(bool mirror) {
    const lemlib::Pose goal2 = on_side({120.0f, 96.0f, 0.0f}, mirror);
    const lemlib::Pose cup4_spot = mirror ? lemlib::Pose(113.7f, 120.85f) : lemlib::Pose(119.15f, 113.7f);
    const lemlib::Pose cup3_spot = mirror ? lemlib::Pose(96.5f, 102.3f) : lemlib::Pose(102.3f, 95.5f);
    const double l3_lift_cm = elevator::preset(3, Goal::Alliance).lift_cm;
    const Pose l4 = elevator::preset(4, Goal::Alliance);
    score_preload(mirror);
    wall_pin_5_onto_goal_2(mirror);
    donut_on_goal(goal2, heading_on_side(-90.0f, mirror), 1400); // note: 90 deg counterclockwise, to face (120, 120)
    wait_claw_low();
    claw_onto_pin(cup4_spot); // claw on yellow pin (120, 120), note: aim right -0.85, as the old default
    telemetry::mark(1010);
    pros::delay(100);
    skills::aim_score(3, Goal::Alliance, true);
    chassis.moveToPoint(goal2.x, goal2.y, 1150, {.forwards = false, .maxSpeed = entry_speed(l3_lift_cm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // red goal 2, note: starts 17.7 in from the centre, inside the 19.2 in fast exit, so all of it slow (40). The old default ran 30% fast here, then slowed it after it rode onto the goal (runs 207-213)
    skills::finish_held_aim(3, Goal::Alliance);
    chassis.waitUntilDone();
    telemetry::mark(1011);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});
    score(kCupPin2Score);
    telemetry::mark(1012);
    donut_on_goal(goal2, heading_on_side(180.0f, mirror), 1400); // note: another 90 deg counterclockwise, to face (96, 96)
    wait_claw_low();
    claw_onto_pin(cup3_spot); // claw on yellow pin (96, 96), note: aim right -0.5, as the old default
    telemetry::mark(1013);
    pros::delay(150);
    elevator::aim(l4);
    chassis.moveToPoint(goal2.x, goal2.y, 1150, {.forwards = false, .maxSpeed = entry_speed(l4.lift_cm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // red goal 2, note: straight back from (96, 96), ~17.7 in, inside the 19.2 in fast exit, so all of it slow, at L4's entry speed
    chassis.waitUntilDone();
    telemetry::mark(1014);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});
    score(Score{});
    telemetry::mark(1015);
}

lemlib::Pose start_pose() {
    return preload::start_pose();
}

void run() {
    telemetry::route("default four pin");
    four_pin(false);
}

lemlib::Pose start_pose_mirror() {
    return preload::start_pose_mirror();
}

void run_mirror() {
    telemetry::route("default four pin mirror");
    four_pin(true);
}

}
