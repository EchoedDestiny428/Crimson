#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"
#include "autons/skills/skills_steps.hpp"
#include "util/angle.hpp"
#include "util/units.hpp"

namespace autons::match {

using namespace mech;

namespace {

// After the claw opens on the preload, the arm and lift wait this long before heading home (the user, 2026-12-17;
// skills waits 100 on goal 1's preload and 200 on goal 2's).
constexpr std::uint32_t kPreloadDropMs = 200;

}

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
 * chassis.swingToHeading on the route's side (on_side()), as written for red goal 2's: mirrored, the other side of the
 * robot is held and it swings the other way round. Waits for it to end.
 */
void swing_on_side(float deg, lemlib::DriveSide held, lemlib::AngularDirection way, int timeout_ms,
                   lemlib::SwingToHeadingParams params, bool mirror) {
    using lemlib::AngularDirection;
    using lemlib::DriveSide;
    params.direction = way;
    if (mirror) {
        held = held == DriveSide::LEFT ? DriveSide::RIGHT : DriveSide::LEFT;
        params.direction = way == AngularDirection::CW_CLOCKWISE ? AngularDirection::CCW_COUNTERCLOCKWISE
                                                                 : AngularDirection::CW_CLOCKWISE;
    }
    chassis.swingToHeading(heading_on_side(deg, mirror), held, timeout_ms, params);
    chassis.waitUntilDone();
}

/** A heading on the route's side (on_side()), wrapped to (-180, 180] for the donuts and turns. */
float heading_on_side(float deg, bool mirror) {
    return static_cast<float>(util::wrap_degrees(on_side({0.0f, 0.0f, deg}, mirror).theta));
}

/**
 * Skills' start onto an alliance goal (the user, 2026-12-17), for every match auton: skills no donut's start
 * reflected across y = 72 from goal 1 onto red goal 2, then mirrored onto red goal 3 if asked. toggle_start() turns
 * 10 deg while the toggles finish (skills turns -90 to -100; here 90 to 100), not before kMatchStillMs. Then it backs
 * in with the preload swung over to kPreloadPose, fast for 5.66 in and slow the rest, resets on the goal, slams the
 * preload down onto its post and scores it, with kPreloadDropMs from the claw opening to the arm and lift heading home,
 * then re-zeroes the lift in the background. Returns once the arm starts home. Marks 1001-1005.
 */
void score_preload(bool mirror) {
    const lemlib::Pose turn = on_side({0.0f, 0.0f, 100.0f}, mirror);
    const lemlib::Pose aim = on_side({120.5f, 95.2f, 0.0f}, mirror);
    const lemlib::Pose goal = on_side({120.0f, 96.0f, 0.0f}, mirror);
    toggle_start(turn.theta, kMatchStillMs); // closes the claw and flicks the side toggles
    telemetry::mark(1001);
    elevator::aim(kPreloadPose, kPreloadSwing);
    chassis.moveToPoint(aim.x, aim.y, 550, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(5.66);
    chassis.cancelMotion();
    telemetry::mark(1002);
    chassis.moveToPoint(aim.x, aim.y, 1300,
                        {.forwards = false,
                         .maxSpeed = entry_speed(kPreloadPose.lift_cm),
                         .minSpeed = 1,
                         .earlyExitRange = kGoalBackInExitIn});
    chassis.waitUntilDone();
    telemetry::mark(1003);
    chassis.setPoseFromGoal(goal.x, goal.y, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1004);
    wait_until(preload_ready, 800);
    slam_preload(kPreloadSlamCm);
    score({.drop_ms = kPreloadDropMs, .lower_below_arm_deg = 0.0, .wait_ready = false});
    elevator::zero_lift_after_home(kWallPinGrabCm);
    telemetry::mark(1005);
}

/**
 * On a goal (field pose, already on_side()): re-seats on it without pushing (the arm's swing may have rocked the
 * robot), keeping 40/127 into it, then donuts to heading_deg (already on_side()) at the match donuts' settings:
 * 127/27, exit 10, stall rescue 100, PD 40/240, and exit_hold_ms (> 0: keeps turning into the goal until it slows,
 * so it stops square for a wall-pin ram). Returns once the donut starts, so the arm can home while it turns; the next
 * drive waits for it to end.
 */
void donut_on_goal(lemlib::Pose goal, float heading_deg, int timeout_ms, float exit_hold_ms) {
    chassis.setPoseFromGoal(goal.x, goal.y, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40});
    chassis.donut(heading_deg, timeout_ms,
                  {.forwards = false,
                   .slowSpeed = 27,
                   .earlyExitRange = 10,
                   .stallInner = 100,
                   .kP = 40,
                   .kD = 240,
                   .exitHold = exit_hold_ms});
}

/**
 * After a score and zero_lift_after_home(kWallPinGrabCm): waits for the arm to be down and the lift back up from its
 * re-zero, 1.2 s at most, as Skills does before its wall pin.
 */
void wait_ready_for_wall_pin() {
    wait_until([] { return elevator::pose().arm_deg < 50.0 && elevator::target().lift_cm > kWallPinGrabCm - 0.5; },
               1200);
}

/**
 * Takes a wall pin: the arm and lift up so the claw clears its holder, drives the robot to spot (the claw on the pin;
 * the old default's aim right -1) at 80/127 or more, rams on into the wall at 80 for up to 350 ms (the claw only seats
 * when the robot rams the wall, run 126), and grabs, waiting kWallPinGripMs for the grip as Skills does.
 */
void ram_wall_pin(lemlib::Pose spot, double lift_cm) {
    raise_for_wall_pin(kWallPinGrabArmDeg, lift_cm);
    chassis.moveToPoint(spot.x, spot.y, 650, {.minSpeed = 80, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    elevator::close_claw();
    pros::delay(kWallPinGripMs);
}

/** Scores a wall pin at L2 on the goal the robot is on: once the arm is there, a slam drop_cm down, then the claw. */
void slam_wall_pin(double drop_cm) {
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 1500);
    slam_preload(drop_cm);
    score({.drop_ms = 200, .wait_ready = false});
}

/**
 * From seated on red goal 2 facing wall pin 5 at (141.8, 96), after the preload: the ram onto it at spot (already
 * on_side()), then straight back onto goal 2 (~8.3 in, all of it at L2's entry speed) with the arm held short of L2
 * until the back-in, a reset, a slam and the score, as Skills' wall_pin(), then the lift re-zeroed in the background.
 * The lift reads reads_high_cm more than it is, if it wasn't re-zeroed after the preload. Mirrored: wall pin 2 at
 * (96, 141.8) onto red goal 3. Marks 1006-1009.
 */
void wall_pin_5_straight(lemlib::Pose spot, bool mirror, double reads_high_cm) {
    const lemlib::Pose goal2 = on_side({120.0f, 96.0f, 0.0f}, mirror);
    const Pose l2{kWallPinL2Pose.lift_cm + reads_high_cm, kWallPinL2Pose.arm_deg};
    telemetry::mark(1006);
    ram_wall_pin(spot, kWallPinGrabCm + reads_high_cm);
    telemetry::mark(1007);
    elevator::aim({l2.lift_cm, l2.arm_deg - skills::kLowAimHoldShortDeg});
    chassis.moveToPoint(goal2.x, goal2.y, 900,
                        {.forwards = false,
                         .maxSpeed = entry_speed(kWallPinL2Pose.lift_cm),
                         .minSpeed = 1,
                         .earlyExitRange = kGoalBackInExitIn});
    after(skills::kLowAimFinishMs, [l2] { elevator::aim(l2); });
    chassis.waitUntilDone();
    telemetry::mark(1008);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});
    slam_wall_pin(kWallPinL2SlamCm);
    elevator::zero_lift_after_home(kWallPinGrabCm);
    telemetry::mark(1009);
}

/**
 * wall_pin_5_straight() from wherever the preload left the robot on red goal 2: first a donut counterclockwise to 0
 * (~46 deg) with an 80 ms exit hold (without it the ghost meets the pin 10.6 deg off square). Mirrored, the robot spot
 * is the old Default mirror's, keeping the aim on the robot's side.
 */
void wall_pin_5_onto_goal_2(bool mirror) {
    donut_on_goal(on_side({120.0f, 96.0f, 0.0f}, mirror), heading_on_side(0.0f, mirror), 1100, 80.0f);
    wait_ready_for_wall_pin();
    wall_pin_5_straight(mirror ? lemlib::Pose(95.0f, 135.5f) : lemlib::Pose(135.5f, 97.0f), mirror);
}

/** Drives the claw onto a free pin from spot (the robot's centre there), grabs it within reach, and waits to stop. */
void claw_onto_pin(lemlib::Pose spot) {
    chassis.moveToPoint(spot.x, spot.y, 900, {.minSpeed = 1, .earlyExitRange = 0.5});
    grab_near(spot.x, spot.y);
    chassis.waitUntilDone();
}

/**
 * turnToPoint's direction for turning the long way round (the user, 2026-12-18): the opposite of the shorter turn
 * from the robot's heading now to facing (x, y), or to backing onto it with forwards false. Heading rises clockwise,
 * so a shorter turn that raises it is clockwise. Read from the live pose, so it holds mirrored too.
 */
lemlib::AngularDirection long_way_to(float x, float y, bool forwards) {
    const lemlib::Pose at = chassis.getPose();
    const double facing = lemlib::radToDeg(std::atan2(-(y - at.y), x - at.x)) + (forwards ? 0.0 : 180.0);
    const double short_turn = util::wrap_signed_degrees(facing - at.theta);
    return short_turn > 0.0 ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE : lemlib::AngularDirection::CW_CLOCKWISE;
}

}
