#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"
#include "subsystems/side_toggle.hpp"

namespace autons::match::preload {

using namespace mech;

namespace {

// After the claw opens, the arm and lift wait this long before heading home (the user, 2026-12-17; skills waits 100 on
// goal 1's preload and 200 on goal 2's).
constexpr std::uint32_t kPreloadDropMs = 200;

/**
 * A pose on red goal 2's side as the route runs: as given, or mirrored onto red goal 3's side, reflected across the
 * y = x diagonal as "Default mirror" is: (x, y) -> (y, x), heading h -> 270 - h.
 */
lemlib::Pose on_side(lemlib::Pose pose, bool mirror) {
    if (!mirror) {
        return pose;
    }
    return {pose.y, pose.x, 270.0f - pose.theta};
}

/**
 * Skills' start onto an alliance goal (the user, 2026-12-17): skills no donut's start reflected across y = 72 from
 * goal 1 onto red goal 2, then mirrored onto red goal 3 if asked. toggle_start() turns 10 deg while the toggles finish
 * (skills turns -90 to -100; here 90 to 100), not before kMatchStillMs. Then it backs in with the preload swung over at
 * the skills height, fast for 5.66 in and slow the rest, resets on the goal, slams the preload down onto its post and
 * scores it, as skills does red goal 2's preload, but with kPreloadDropMs from the claw opening to the arm and lift
 * heading home. Nothing after the score.
 */
void score_preload(bool mirror) {
    const lemlib::Pose turn = on_side({0.0f, 0.0f, 100.0f}, mirror);
    const lemlib::Pose aim = on_side({120.5f, 95.2f, 0.0f}, mirror);
    const lemlib::Pose goal = on_side({120.0f, 96.0f, 0.0f}, mirror);
    const double lift_cm = preload_lift_cm(Goal::Alliance) + skills::kSkillsPreloadRaiseCm;
    toggle_start(turn.theta, kMatchStillMs);
    telemetry::mark(1001);
    swing_preload(lift_cm);
    chassis.moveToPoint(aim.x, aim.y, 550, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(5.66);
    chassis.cancelMotion();
    telemetry::mark(1002);
    chassis.moveToPoint(aim.x, aim.y, 1300,
                        {.forwards = false, .maxSpeed = entry_speed(lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    telemetry::mark(1003);
    chassis.setPoseFromGoal(goal.x, goal.y, {.distance = 7.17});
    telemetry::mark(1004);
    wait_until(preload_ready, 800);
    slam_preload();
    Score how = skills::kSkillsSlammedScore;
    how.drop_ms = kPreloadDropMs;
    score(how);
    telemetry::mark(1005);
}

}

/** Where the route starts: skills' start facing the other way, its back toward red goal 2. */
lemlib::Pose start_pose() {
    return {135.0f, 72.0f, 90.0f};
}

/** Where the mirror starts, on red goal 3's side. */
lemlib::Pose start_pose_mirror() {
    return on_side(start_pose(), true);
}

void setup() {
    start_at(start_pose());
}

void setup_mirror() {
    start_at(start_pose_mirror());
}

void run() {
    telemetry::route("preload");
    score_preload(false);
}

void run_mirror() {
    telemetry::route("preload mirror");
    score_preload(true);
}

}
