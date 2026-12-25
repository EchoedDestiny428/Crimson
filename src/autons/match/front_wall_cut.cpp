#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"

namespace autons::match::front_wall {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * Front-scoring 15 s match auton, from the PointWeaver sim (2026-12-24, 15.56 s with waits): the preload front onto
 * red goal 2, (120, 120) around goal 2's wall side and front onto goal 2 from the north, (96, 96) front onto neutral
 * goal 1 from the north-west, then wall pin 4 and back onto goal 1. 4 pins.
 *
 * Starts at (135, 72) facing -90, the front (chainbar claw) toward goal 2: the opposite way from the back-scoring
 * match autons, which start at heading 90.
 *
 * Front scoring stops the robot's centre 9.02 in from the goal's centre (the back seat 7.17 + 1.85 between the back
 * and front aligners), and backs off to ~16-17 in before turning. Neither is tuned on the robot. A front score
 * doesn't reset the pose on the goal: the robot stops short of the goal instead of seating on it, so
 * setPoseFromGoal, which assumes the robot is pressed against the goal at a known distance, would write a wrong pose.
 */
void run() {
    telemetry::route("front wall cut");
    const lemlib::Pose goal2{120.0f, 96.0f};
    const lemlib::Pose goal1{120.0f, 48.0f};

    // 1. Preload, front onto red goal 2 from the south.
    toggle_start(-100.0f, kMatchStillMs); // the 10 deg toggle turn, -90 to -100
    telemetry::mark(1030);
    chassis.moveToPoint(134.37f, 75.62f, 1000, {.minSpeed = 30, .earlyExitRange = 1.5}); // 3.6 in straight ahead
    chassis.waitUntilDone();
    chassis.moveToPoint(120.0f, 79.0f, 1500); // south of goal 2
    chassis.waitUntilDone();
    chassis.turnToPoint(goal2.x, goal2.y, 1000); // front to goal 2
    elevator::aim(elevator::preset(1, Goal::Alliance, true)); // front L1; the back swing_preload() aims behind
    chassis.moveToPoint(120.0f, 86.98f, 1500,
                        {.maxSpeed = entry_speed(preload_lift_cm(Goal::Alliance)), .minSpeed = 1}); // front standoff
    chassis.waitUntilDone();
    chassis.turnToPoint(goal2.x, goal2.y, 800); // square the front on goal 2
    telemetry::mark(1031);
    wait_until(arrived, 800);
    slam_preload();
    Score preload = skills::kSkillsSlammedScore;
    preload.drop_ms = 200; // as score_preload()
    score(preload);
    telemetry::mark(1032);

    // 2. (120, 120), around goal 2's wall side, front onto goal 2 from the north.
    chassis.moveToPoint(120.0f, 80.0f, 1200, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2}); // back off
    chassis.waitUntilDone();
    chassis.moveToPose(130.5f, 80.0f, -90.0f, 2000); // east of goal 2, facing north
    chassis.waitUntilDone();
    chassis.moveToPoint(132.0f, 124.0f, 1500); // up the wall side of goal 2
    chassis.waitUntilDone();
    chassis.moveToPose(124.98f, 121.66f, 161.57f, 2000); // claw on yellow pin (120, 120)
    grab_near(120.0f, 120.0f);
    chassis.waitUntilDone();
    telemetry::mark(1033);
    pros::delay(100);
    chassis.moveToPose(120.0f, 115.0f, 90.0f, 1500); // line up north of goal 2, facing south
    chassis.waitUntilDone();
    elevator::aim(elevator::preset(2, Goal::Alliance, true)); // front L2
    chassis.moveToPoint(120.0f, 105.02f, 2000,
                        {.maxSpeed = entry_speed(elevator::preset(2, Goal::Alliance).lift_cm), .minSpeed = 1});
    chassis.waitUntilDone();
    chassis.turnToHeading(90.0f, 600); // square the front on goal 2
    telemetry::mark(1034);
    score(kCupPin1Score);
    telemetry::mark(1035);

    // 3. (96, 96), front onto neutral goal 1 from the north-west.
    chassis.moveToPoint(120.0f, 113.0f, 1200, {.forwards = false, .minSpeed = 1}); // back off goal 2
    chassis.waitUntilDone();
    chassis.moveToPoint(100.0f, 106.0f, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.moveToPose(97.95f, 100.88f, 111.80f, 2000); // claw on yellow pin (96, 96)
    grab_near(96.0f, 96.0f);
    chassis.waitUntilDone();
    telemetry::mark(1036);
    pros::delay(150);
    elevator::aim(elevator::preset(2, Goal::Neutral, true)); // front L2: goal 1's starting pin is L1
    chassis.moveToPoint(109.0f, 80.0f, 1500, {.minSpeed = 40, .earlyExitRange = 4}); // east of the cup at (96, 72)
    chassis.waitUntilDone();
    chassis.moveToPoint(116.27f, 56.21f, 2500, {.minSpeed = 1}); // front standoff, north-west of goal 1
    chassis.waitUntilDone();
    chassis.turnToPoint(goal1.x, goal1.y, 600); // square the front on goal 1
    telemetry::mark(1037);
    score(kCupPin1Score);
    telemetry::mark(1038);

    // 4. Wall pin 4, back onto neutral goal 1.
    chassis.moveToPoint(113.32f, 62.54f, 1200, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2}); // back off goal 1
    chassis.waitUntilDone();
    chassis.moveToPoint(128.0f, 64.0f, 1500, {.forwards = false, .minSpeed = 40, .earlyExitRange = 6});
    chassis.waitUntilDone();
    chassis.moveToPoint(131.0f, 48.0f, 1500, {.forwards = false}); // east of goal 1, back toward the wall
    chassis.waitUntilDone();
    chassis.turnToPoint(141.8f, 48.0f, 1000); // front to wall pin 4
    ram_wall_pin({135.5f, 48.0f});
    telemetry::mark(1039);
    skills::aim_score(3, Goal::Neutral, true); // back L3, one level over (96, 96)
    chassis.moveToPoint(goal1.x, goal1.y, 1200,
                        {.forwards = false,
                         .maxSpeed = entry_speed(elevator::preset(2, Goal::Neutral).lift_cm), // ~45, as the sim
                         .minSpeed = 1,
                         .earlyExitRange = kGoalBackInExitIn});
    skills::finish_held_aim(3, Goal::Neutral);
    chassis.waitUntilDone();
    telemetry::mark(1040);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17f, .holdPower = 40});
    score(kCupPin2Score);
    telemetry::mark(1041);
}

/** Where it starts: the side toggle spot, front toward red goal 2. */
lemlib::Pose start_pose() {
    return {135.0f, 72.0f, -90.0f};
}

void setup() {
    start_at(start_pose());
}

} // namespace autons::match::front_wall
