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
 * One left cycle, as skills no donut's left loop: from the red left loader with a pin back onto goal 1, scored at `level`
 * with the arm and lift at `pose`, then to the loader for the next pin. The last 12 in into the goal at 35. L3 slams down
 * until the lift stalls and L4 8 cm; L5 waits for the robot to stop rocking. Marks 2001-2004.
 */
void left_cycle(int level, Pose pose) {
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = kLoaderExitSpeed, .minSpeed = 1, .earlyExitRange = 19.2}); // goal 1
    telemetry::mark(2001);
    after(loop_aim_ms(level, Goal::Neutral), [pose] {
        Aim aim = kTwoMoveSwing;
        aim.via_hang_ms = 0;
        elevator::aim(pose, aim);
    });
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = 35, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(2002);
    if (level == 3) {
        wait_until(arrived, 1500);
        slam_preload();
        score(kSkillsLoopScore);
    } else if (level == 4) {
        wait_until(arrived, 1500);
        lift_to(elevator::target().lift_cm - 8.0);
        wait_until(lift_arrived, 400);
        Score slammed = kSkillsLoopScore;
        slammed.raise_cm += 8.0;
        slammed.raise_wait_ms = 250;
        score(slammed);
    } else {
        score(kSkillsL5Score);
    }
    telemetry::mark(2003);
    chassis.moveToPoint(125.9, 14.25, 1400, {.minSpeed = 1, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    pros::delay(150);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPose(135.3, 12.75, 0, 650); // claw on the red left loader
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(2004);
}

/**
 * The new skills (the user, 2026-12-28), so far goal 1: the preload, wall pin 4 and three left cycles. The preload: clamps it, backs straight onto the goal
 * and resets there, then the lift to 18 cm and the arm over to 316 deg, a slam down onto the post, the score and home.
 * Then wall pin 4, straight ahead: the match autons' ram (match_steps' ram_wall_pin, whose arm and claw are off for
 * route testing), the grab, straight back onto goal 1 and scored at L2 as Secondary does. Then a
 * swing off the goal to face the y = 0 wall, forward, a
 * turn to put its back to the flower at (120, 24), back through it, and straight into the near loader for a pin. Then left cycles
 * at L3, L4 and L5; it ends holding the next pin at the loader. Marks 1001-1013, the cycles 2001-2004.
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
    chassis.moveToPoint(134, 36, 800, {.minSpeed = 1, .earlyExitRange = 2.5}); // skills with donuts' spot before the flower at (120, 24)
    chassis.waitUntilDone();
    pros::delay(150);
    chassis.turnToHeading(-40.6, 850, {.minSpeed = 1, .earlyExitRange = 3}); // its back to the flower
    telemetry::mark(1011);
    chassis.moveToPoint(118.5, 15, 1250, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // back through the flower, shoving it out of the way, as skills with donuts does
    chassis.waitUntilDone();
    pros::delay(150);
    telemetry::mark(1012);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.moveToPose(135.3, 13.75, 0, 950); // straight at the red left loader (141.6, 13.75)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(1013);

    left_cycle(3, {4.89, 222.0}); // note: the L3 preset is 46.95 cm at 315: this is the same claw height with the arm high, as Zach's was, so the lift stays low
    left_cycle(4, elevator::preset(4, Goal::Neutral));
    left_cycle(5, elevator::preset(5, Goal::Neutral));
}

}
