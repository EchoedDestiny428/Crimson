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

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches. Written for
// red goals 2 and 1; mirrored (on_side()) onto red goal 3 and goal 4b at (48, 120), with wall pins 2 and 3.
//
// The robot swings onto each goal with one side held, as refactor's "Skills alt" opening does, and ends facing the
// goal's wall pin. Donuts alone (46-90 deg) left run 99 11 and 15 deg crooked and out of time; only the last ~25 deg are
// one now.

// The left toggle's strokes from the start of the auton, for the side that flicks it.
constexpr std::uint32_t kLeftFlickMs = 1150;
// The preload comes in this much over Skills' height, as the robot swings it onto the goal sideways here.
constexpr double kPreloadRaiseCm = 2.0;
// The lift reads this much high after the preload's slam skips teeth: 0.7-0.9 in runs 99-106, so it's added to the next
// heights instead of re-zeroing there, which cost 0.4 s.
constexpr double kPreloadSkipCm = 0.8;
// A swing onto a goal stops this far short of straight, where the goal catches the robot's back, and a donut turns the
// rest around the goal. Swung all the way with a side held, the front comes within 1-3 in of the wall and hits the cups
// and the wall pin (the user, 2027-01-01, runs 106-108): this way it stays ~6 in off.
constexpr float kCatchDeg = 25.0f;
// The donut's exit hold (donut_on_goal), ms: it keeps turning onto the heading this long once it is within 10 deg.
constexpr float kSquareHoldMs = 160.0f;

/**
 * Clamps the preload and waits out the start: kMatchStillMs, or with the left toggle on the wall, its flick. The mirror
 * has the right one there, which is broken (the user, 2027-01-01), so it leaves it alone. Mark 1001.
 */
void start_on_wall(bool mirror) {
    grab_now();
    if (!mirror) {
        flick_side_toggles();
    }
    const std::uint32_t leave_ms = mirror ? kMatchStillMs : kLeftFlickMs;
    wait_until([leave_ms] { return pros::millis() - autons::auton_start_ms() >= leave_ms; }, leave_ms);
    telemetry::mark(1001);
}

/**
 * The preload onto red goal 2: back up until the back right corner is by the goal, a swing with the right side held
 * until the goal catches the robot, and the score; then the donut onto 0, facing wall pin 5, while the arm comes down.
 * The arm swings over on the way in. Marks 1002-1005.
 */
void preload_facing_wall(bool mirror) {
    const lemlib::Pose beside = on_side({126.9f, 87.1f, 0.0f}, mirror);
    const lemlib::Pose goal2 = on_side({120.0f, 96.0f, 0.0f}, mirror);
    elevator::aim({kPreloadPose.lift_cm + kPreloadRaiseCm, kPreloadPose.arm_deg}, kPreloadSwing);
    chassis.moveToPoint(beside.x, beside.y, 850, {.forwards = false, .maxSpeed = 90}); // straight back, and stops with its back right corner by the goal, note: 3 in nearer the goal (was x 130.2), so the front stays clear of the wall pin (the user, 2027-01-01)
    chassis.waitUntilDone();
    telemetry::mark(1002);
    swing_on_side(0.0f, lemlib::DriveSide::RIGHT, lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, 650, {.maxSpeed = 90, .minSpeed = 60, .earlyExitRange = kCatchDeg}, mirror);
    telemetry::mark(1003);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .pushPower = 50, .holdPower = 40}); // pushes straight back into the goal
    telemetry::mark(1004);
    wait_until(preload_ready, 800);
    slam_preload(kPreloadSlamCm + kPreloadRaiseCm);
    score({.drop_ms = 200, .lower_below_arm_deg = 0.0, .wait_ready = false});
    telemetry::mark(1005);
    donut_on_goal(goal2, heading_on_side(0.0f, mirror), 900, kSquareHoldMs); // the rest of the turn, around the goal, as the arm comes down
    wait_until([] { return elevator::pose().arm_deg < 80.0; }, 1200); // the arm nearly down, as it takes 0.35 s more to reach the pin
}

/**
 * From red goal 2 to goal 1: off goal 2 with Skills' full-speed swing, the left side held, back along the red wall
 * until the back left corner is by goal 1, a swing with the left side held until the goal catches the robot, and the
 * donut onto 0, facing wall pin 4. Marks 1020-1022.
 */
void over_to_goal_1(bool mirror) {
    const lemlib::Pose clear = on_side({130.5f, 82.0f, 0.0f}, mirror);
    const lemlib::Pose beside = on_side({130.3f, 57.1f, 0.0f}, mirror);
    const lemlib::Pose goal1 = on_side({120.0f, 48.0f, 0.0f}, mirror);
    wait_arm_forward();
    swing_on_side(-90.0f, lemlib::DriveSide::LEFT, lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, 1200, {.minSpeed = 1, .earlyExitRange = 3}, mirror); // as Skills leaves goal 1 after its wall pin, at full speed (the user, 2027-01-01)
    telemetry::mark(1020);
    chassis.moveToPoint(clear.x, clear.y, 1200, {.forwards = false, .minSpeed = 90, .earlyExitRange = 6}); // past goal 2, clear of the wall cups
    chassis.moveToPoint(beside.x, beside.y, 1300, {.forwards = false, .maxSpeed = 90}); // on back beside goal 1, and stops, note: as run 105, whose front stayed 5.9 in off the wall; 2.4 in nearer it, it hit the cups (runs 106-108); it has to stop first, as rolling at 28 in/s it slid (runs 101, 102)
    chassis.waitUntilDone();
    telemetry::mark(1021);
    swing_on_side(0.0f, lemlib::DriveSide::LEFT, lemlib::AngularDirection::CW_CLOCKWISE, 650, {.maxSpeed = 90, .minSpeed = 60, .earlyExitRange = kCatchDeg}, mirror);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17, .pushPower = 50, .holdPower = 40}); // pushes straight back into the goal
    donut_on_goal(goal1, heading_on_side(0.0f, mirror), 900, kSquareHoldMs); // the rest of the turn, around the goal
    chassis.waitUntilDone();
    telemetry::mark(1022);
}

/**
 * Wall pin 4, straight ahead, and back onto goal 1 at L2 neutral (its first added pin), as Skills' wall_pin(). Marks
 * 1023-1025.
 */
void wall_pin_4(bool mirror) {
    const lemlib::Pose spot = on_side({135.5f, 48.0f, 0.0f}, mirror);
    const lemlib::Pose goal1 = on_side({120.0f, 48.0f, 0.0f}, mirror);
    wait_ready_for_wall_pin();
    ram_wall_pin(spot); // claw on wall pin 4 (141.8, 48)
    telemetry::mark(1023);
    skills::aim_score(2, Goal::Neutral, true);
    chassis.moveToPoint(goal1.x, goal1.y, 900, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(2, Goal::Neutral).lift_cm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 1, straight back
    skills::finish_held_aim(2, Goal::Neutral);
    chassis.waitUntilDone();
    telemetry::mark(1024);
    chassis.setPoseFromGoal(goal1.x, goal1.y, {.distance = 7.17, .holdPower = 40});
    slam_wall_pin(12.5); // as Skills' wall pin on this kind of goal
    telemetry::mark(1025);
}

/**
 * The second 15 s match auton: the preload and wall pin 5 on red goal 2, then wall pin 4 on goal 1. 3 pins, 30 points.
 * Every part starts where the one before it ends.
 */
void two_goals(bool mirror) {
    start_on_wall(mirror);
    preload_facing_wall(mirror);
    wall_pin_5_straight(on_side({135.5f, 96.0f, 0.0f}, mirror), mirror, kPreloadSkipCm); // claw on wall pin 5 (141.8, 96), dead on
    over_to_goal_1(mirror);
    wall_pin_4(mirror);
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
