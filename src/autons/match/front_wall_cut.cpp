#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"

namespace autons::match::front_wall {

using namespace mech;

// A front score at L1-L3 backs off this far before the arm goes home, as the pin still leans on the open claw (the user,
// 2026-12-31: about 1.5 in).
constexpr double kFrontBackOffIn = 2.0;
constexpr Score kFrontLowScore{.drop_ms = kCupPin1Score.drop_ms, .back_off_in = kFrontBackOffIn};

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * Front-scoring 15 s match auton: the preload front onto red goal 2, (96, 96) dropped from the midpoint (108, 108)
 * at L2, (120, 120) grabbed, then front scored from the north at L3, then wall pin 5 from the north, the astraea
 * knock mirrored across y = 96, and front onto goal 2 at L4. Drives are moveToPoint.
 *
 * Starts at (135, 72) facing -90, the front (chainbar claw) toward goal 2.
 *
 * A front score stops the robot's centre 9.02 in from the goal's centre (the back seat 7.17 + 1.85 between the back
 * and front aligners), and backs off before turning. Neither is tuned on the robot. A front score doesn't reset the
 * pose on the goal: the robot stops short of the goal instead of seating on it, so setPoseFromGoal would write a
 * wrong pose.
 */
/** Default's tuned grab distance: the claw sits 6.3 in ahead of the chassis centre at those pickup spots. */
float tuned_claw_reach() {
    return 6.3f;
}

void run() {
    telemetry::route("front wall cut");
    const lemlib::Pose goal2{120.0f, 96.0f};

    // 1. Preload, front onto red goal 2 from the south.
    toggle_start(-100.0f, kMatchStillMs); // the 10 deg toggle turn, -90 to -100
    telemetry::mark(1030);
    chassis.moveToPoint(134.37f, 75.62f, 1000, {.minSpeed = 30, .earlyExitRange = 1.5}); // 3.6 in straight ahead
    chassis.waitUntilDone();
    chassis.moveToPoint(120.0f, 79.0f, 1500); // south of goal 2
    chassis.waitUntilDone();
    chassis.turnToPoint(goal2.x, goal2.y, 1000); // front to goal 2
    elevator::aim(elevator::preset(1, Goal::Alliance, true)); // front L1
    chassis.moveToPoint(120.0f, 86.98f, 1500,
                        {.maxSpeed = entry_speed(preload_lift_cm(Goal::Alliance)), .minSpeed = 1}); // front standoff
    chassis.waitUntilDone();
    chassis.turnToPoint(goal2.x, goal2.y, 800); // square the front on goal 2
    telemetry::mark(1031);
    wait_until(arrived, 800);
    slam_preload();
    Score preload = skills::kSkillsSlammedScore;
    preload.drop_ms = 200;
    preload.back_off_in = kFrontBackOffIn;
    score(preload);
    telemetry::mark(1032);

    // 2. (96, 96), the way astraea on new-new-robot goes in: back off the goal, curve toward the pin, then run in
    // so the claw grabs with momentum instead of creeping in and knocking the pin over. Then curve to (108, 108),
    // the midpoint of (96, 96) and (120, 120), turn to 45 so the front faces goal 2, and drop it, L2.
    chassis.moveToPoint(120.0f, 84.0f, 800, {.forwards = false, .minSpeed = 60, .earlyExitRange = 2}); // back off
    chassis.waitUntilDone();
    chassis.moveToPoint(96.0f, 90.0f, 1200, {.minSpeed = 60, .earlyExitRange = 15}); // curve in, south of the pin
    chassis.waitUntilDone();
    chassis.moveClawTo(96.0f, 96.0f, tuned_claw_reach, 1500, {.minSpeed = 60}); // run in, claw onto (96, 96), tuned 6.3 in reach
    grab_near(96.0f, 96.0f, tuned_claw_reach);
    chassis.waitUntilDone();
    telemetry::mark(1033);
    elevator::aim(elevator::preset(2, Goal::Alliance, true)); // front L2, no pause: the momentum grab already closed the claw
    chassis.moveToPoint(108.0f, 108.0f, 1200, {.minSpeed = 80}); // curve to the midpoint
    chassis.waitUntilDone();
    chassis.turnToHeading(45.0f, 600); // front toward goal 2
    chassis.waitUntilDone();
    telemetry::mark(1034);
    score(kFrontLowScore);
    telemetry::mark(1035);

    // 3. (120, 120). Turn toward it, grab it, then front onto goal 2 from the north, L3.
    chassis.turnToPoint(119.15f, 106.5f, 600); // south of the pickup
    chassis.moveToPoint(119.15f, 106.5f, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.turnToHeading(-90.0f, 600); // front north
    chassis.moveClawTo(119.15f, 120.0f, tuned_claw_reach, 1200, {.minSpeed = 60}); // claw onto Default's tuned grab, chassis (119.15, 113.7)
    grab_near(120.0f, 120.0f, tuned_claw_reach);
    chassis.waitUntilDone();
    telemetry::mark(1036);
    pros::delay(100);
    elevator::aim(elevator::preset(3, Goal::Alliance, true)); // front L3
    chassis.turnToPoint(goal2.x, goal2.y, 800); // front to goal 2
    chassis.waitUntilDone();
    chassis.moveToPoint(120.0f, 105.02f, 2000,
                        {.maxSpeed = entry_speed(elevator::preset(3, Goal::Alliance).lift_cm), .minSpeed = 1}); // front standoff, north of goal 2
    chassis.waitUntilDone();
    chassis.turnToHeading(90.0f, 600); // square the front on goal 2
    telemetry::mark(1037);
    score(kFrontLowScore);
    telemetry::mark(1038);

    // 4. Wall pin 5 from the north, the astraea knock mirrored across y = 96. Shortest way from the (120, 120)
    // pickup is east, toward the wall. Knock the neighbouring cup, grab the middle pin, then front onto goal 2
    // from the north, L4.
    elevator::park_arm(49.7); // astraea's wall-pin arm
    chassis.moveToPoint(128.3f, 104.9f, 1500, {.minSpeed = 30, .earlyExitRange = 3}); // north of goal 2, mirrored back-off
    chassis.waitUntilDone();
    chassis.turnToPoint(132.7f, 100.0f, 600);
    chassis.waitUntilDone();
    telemetry::mark(1039);
    chassis.moveToPoint(131.5f, 101.0f, 1500, {.minSpeed = 40});
    chassis.waitUntilDone();
    chassis.turnToHeading(30.0f, 500); // angled so the claw hits the neighbouring cup
    chassis.moveToPoint(140.0f, 99.0f, 800, {.minSpeed = 110}); // knock that cup, claw onto the middle pin
    chassis.waitUntilDone();
    telemetry::mark(1040);
    grab_now();
    pros::delay(150);
    chassis.turnToPoint(125.0f, 109.0f, 800, {.forwards = false, .earlyExitRange = 10});
    chassis.waitUntilDone();
    elevator::aim(elevator::preset(4, Goal::Alliance, true)); // front L4
    chassis.moveToPoint(120.0f, 109.0f, 800, {.forwards = false}); // north of goal 2
    chassis.waitUntilDone();
    chassis.turnToHeading(90.0f, 700); // front south, toward goal 2
    chassis.moveToPoint(120.0f, 106.5f, 1100, {.minSpeed = 1}); // mirrored astraea front score spot
    chassis.waitUntilDone();
    telemetry::mark(1041);
    score(kCupPin2Score);
    telemetry::mark(1042);
}

/** Where it starts: the side toggle spot, front toward red goal 2. */
lemlib::Pose start_pose() {
    return {135.0f, 72.0f, -90.0f};
}

void setup() {
    start_at(start_pose());
}

} // namespace autons::match::front_wall
