#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"

namespace autons::match::vert_first {

using namespace mech;

// vertical pins first, made in PointWeaver (2026-12-24).
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * The 15 s match auton with both vertical pins before any wall pin (PointWeaver sim, 2026-12-24: 5 pins, 14.54 s
 * with waits): the preload back onto red goal 2 (score_preload), (96, 96) from the west and back onto goal 2 at L2,
 * (120, 120) from the south and back onto goal 2 at L3, a donut on goal 2 to face wall pin 5, its ram, wall pin 5
 * carried south and back onto neutral goal 1 at L2, then a donut on goal 1 to face wall pin 4, its ram, and back
 * onto goal 1 at L3. If a wall pin fails, the preload and both vertical pins are already scored. Every score is a
 * back score. Starts at (135, 72) heading 90, as Preload, Default and Secondary. Marks: 1001-1005 the preload, then
 * 1050 on.
 */
void run() {
    telemetry::route("vertical pins first");
    const lemlib::Pose goal2{120.0f, 96.0f};
    const lemlib::Pose goal1{120.0f, 48.0f};
    const lemlib::Pose pin96_spot{99.5f, 96.0f}; // claw on yellow pin (96, 96), from the west
    const lemlib::Pose pin120_spot{119.15f, 113.7f}; // claw on yellow pin (120, 120), from the south; Default's spot

    // 1. Preload, back onto red goal 2, the arm swinging up on the way.
    score_preload(false);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});

    // 2. (96, 96), back onto red goal 2 from the west, L2.
    // wait_claw_low();
    chassis.moveToPoint(127.0f, 88.0f, 1500, {.minSpeed = 30, .earlyExitRange = 2}); // forward off goal 2, south-east
    chassis.waitUntilDone();
    chassis.moveToPoint(106.0f, 88.0f, 1500, {.minSpeed = 30, .earlyExitRange = 3}); // west, along goal 2's south side
    chassis.waitUntilDone();
    chassis.moveToPose(pin96_spot.x, pin96_spot.y, 180.0f, 2000); // front west, claw on (96, 96)
    // grab_near(96.0f, 96.0f);
    chassis.waitUntilDone();
    telemetry::mark(1050);
    pros::delay(150);
    // elevator::aim(elevator::preset(2, Goal::Alliance));
    chassis.moveToPoint(goal2.x, goal2.y, 900,
                        {.forwards = false,
                         .maxSpeed = entry_speed(elevator::preset(2, Goal::Alliance).lift_cm),
                         .minSpeed = 1,
                         .earlyExitRange = kGoalBackInExitIn});
    chassis.waitUntilDone();
    telemetry::mark(1051);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});
    // score(kCupPin1Score);
    telemetry::mark(1052);

    // 3. (120, 120), back onto red goal 2 from the north, L3.
    // wait_claw_low();
    chassis.moveToPoint(104.0f, 97.0f, 1500, {.minSpeed = 30, .earlyExitRange = 3}); // forward off goal 2, west
    chassis.waitUntilDone();
    chassis.moveToPoint(108.0f, 110.0f, 1500, {.minSpeed = 30, .earlyExitRange = 3}); // north-west, past (96, 96)
    chassis.waitUntilDone();
    chassis.moveToPose(pin120_spot.x, pin120_spot.y, -90.0f, 2000); // front north, claw on (120, 120)
    // grab_near(120.0f, 120.0f);
    chassis.waitUntilDone();
    telemetry::mark(1053);
    pros::delay(100);
    // skills::aim_score(3, Goal::Alliance, true);
    chassis.moveToPoint(goal2.x, goal2.y, 900,
                        {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn});
    // skills::finish_held_aim(3, Goal::Alliance);
    chassis.waitUntilDone();
    telemetry::mark(1054);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});
    // score(kCupPin2Score);
    telemetry::mark(1055);

    // 4. Wall pin 5, carried south and back onto neutral goal 1, L2.
    // wait_claw_low();
    donut_on_goal(goal2, 0.0f, 1800, 80.0f); // clockwise to face wall pin 5
    telemetry::mark(1056);
    ram_wall_pin({135.5f, 97.0f}); // claw on wall pin 5 (141.8, 96)
    telemetry::mark(1057);
    chassis.moveToPoint(133.5f, 96.0f, 1500, {.forwards = false, .minSpeed = 1}); // back off the wall a little
    chassis.waitUntilDone();
    chassis.moveToPose(132.0f, 88.0f, -85.0f, 2000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.waitUntilDone();
    // skills::aim_score(2, Goal::Neutral, true);
    chassis.moveToPoint(goal1.x, goal1.y, 900, {.forwards = false, .minSpeed = 1, .earlyExitRange = 19.2});
    chassis.moveToPoint(goal1.x, goal1.y, 1400,
                        {.forwards = false,
                         .maxSpeed = entry_speed(elevator::preset(2, Goal::Neutral).lift_cm),
                         .minSpeed = 1,
                         .earlyExitRange = kGoalBackInExitIn});
    // skills::finish_held_aim(2, Goal::Neutral);
    chassis.waitUntilDone();
    telemetry::mark(1058);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17, .holdPower = 40});
    // score(kCupPin1Score);
    telemetry::mark(1059);

    // 5. Wall pin 4, back onto neutral goal 1, L3.
    // wait_claw_low();
    donut_on_goal(goal1, 0.0f, 1400, 80.0f); // to face wall pin 4
    telemetry::mark(1060);
    ram_wall_pin({135.5f, 48.0f}); // claw on wall pin 4 (141.8, 48)
    telemetry::mark(1061);
    // skills::aim_score(3, Goal::Neutral, true);
    chassis.moveToPoint(goal1.x, goal1.y, 900,
                        {.forwards = false,
                         .maxSpeed = entry_speed(elevator::preset(3, Goal::Neutral).lift_cm),
                         .minSpeed = 1,
                         .earlyExitRange = kGoalBackInExitIn});
    // skills::finish_held_aim(3, Goal::Neutral);
    chassis.waitUntilDone();
    telemetry::mark(1062);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17, .holdPower = 40});
    // score(kCupPin2Score);
    telemetry::mark(1063);
}

/** Where it starts: the same as Preload, Default and Secondary, its back toward red goal 2. */
lemlib::Pose start_pose() {
    return preload::start_pose();
}

void setup() {
    start_at(start_pose());
}

} // namespace autons::match::vert_first
