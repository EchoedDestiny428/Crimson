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

// ram_wall_pin(): the slow part's speed (out of 127), how far short of the spot it goes to full power, and how far past
// the spot both drives aim.
constexpr float kRamSlowSpeed = 45.0f;
constexpr float kRamFromIn = 5.5f; // was 4: too slow (the user, 2027-01-01)
constexpr float kRamPastIn = 6.0f;

// wall_pin_5_straight()'s way back onto the goal: it waits this far from the goal's centre (3.3 in off its seat, clear
// of the wall for the arm) until the arm is past kL2ArmOverDeg, then goes in at kL2BackInSpeed, as Skills' free pins.
constexpr float kL2WaitIn = 10.5f;
constexpr double kL2ArmOverDeg = 260.0;
constexpr float kL2BackInSpeed = 37.0f;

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
 * Takes a wall pin, the robot facing its wall: the lift up to lift_cm, the arm left down on its stop (the user,
 * 2027-01-01; it was lifted to 34.5 deg first, as Skills does, which has the claw 2.4 cm higher), slowly toward spot
 * (the robot's centre with the claw on the pin) until kRamFromIn short of it, just before the cups, then at full power
 * on into the wall for up to 350 ms (the user, 2027-01-01; it was 80/127 or more all the way; the claw only seats when
 * the robot rams the wall, run 126), and grabs, waiting kWallPinGripMs for the grip as Skills does. Both drives aim
 * kRamPastIn past spot: within 7.5 in of its target LemLib lifts a speed cap to 60.
 */
void ram_wall_pin(lemlib::Pose spot, double lift_cm) {
    lift_to(lift_cm);
    const float wall = lemlib::degToRad(std::round(chassis.getPose().theta / 90.0f) * 90.0f);
    const float x = spot.x + kRamPastIn * std::cos(wall);
    const float y = spot.y - kRamPastIn * std::sin(wall);
    chassis.moveToPoint(x, y, 900,
                        {.maxSpeed = kRamSlowSpeed, .minSpeed = 20, .earlyExitRange = kRamPastIn + kRamFromIn});
    chassis.moveToPoint(x, y, 400, {.minSpeed = 127, .earlyExitRange = kRamPastIn + 0.5f});
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 127, 350);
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
 * on_side()), then back off the wall, the arm swung over to L2 in one go, and slowly the last 3 in onto goal 2, so the
 * arm is there before the robot is, as Skills' first free pin (the user, 2027-01-01: it landed with the arm at 130 deg
 * and rocked), a reset, a slam and the score, then the lift re-zeroed in the background.
 * The lift reads reads_high_cm more than it is, if it wasn't re-zeroed after the preload. Mirrored: wall pin 2 at
 * (96, 141.8) onto red goal 3. Marks 1006-1009.
 */
void wall_pin_5_straight(lemlib::Pose spot, bool mirror, double reads_high_cm) {
    const lemlib::Pose goal2 = on_side({120.0f, 96.0f, 0.0f}, mirror);
    const lemlib::Pose off_wall = on_side({120.0f + kL2WaitIn, 96.0f, 0.0f}, mirror);
    const Pose l2{kWallPinL2Pose.lift_cm + kWallPinL2OverCm + reads_high_cm, kWallPinL2Pose.arm_deg};
    telemetry::mark(1006);
    ram_wall_pin(spot, kWallPinGrabCm + reads_high_cm);
    telemetry::mark(1007);
    elevator::aim(l2);
    chassis.moveToPoint(off_wall.x, off_wall.y, 500, {.forwards = false, .maxSpeed = 60});
    chassis.waitUntilDone();
    wait_until([] { return elevator::pose().arm_deg > kL2ArmOverDeg; }, 800);
    chassis.moveToPoint(goal2.x, goal2.y, 900,
                        {.forwards = false, .maxSpeed = kL2BackInSpeed, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    telemetry::mark(1008);
    chassis.setPoseFromGoal(goal2.x, goal2.y, {.distance = 7.17, .holdPower = 40});
    slam_wall_pin(kWallPinL2SlamCm + kWallPinL2OverCm);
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
