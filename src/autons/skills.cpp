#include "autons/mechanism.hpp"
#include "autons/routine.hpp"

namespace autons::skills {

using namespace mech;

namespace {

namespace constants = subsystems::elevator::constants;

constexpr std::uint32_t kSlamSwingDelayMs = 350;
// Back this far out of a loader before the scoring preset swings, so the chain bar clears the loader ceiling.
constexpr float kLoaderClearIn = 10.0f;
constexpr std::uint32_t kLoaderGripMs = 150;
constexpr std::uint32_t kSkillsDropMs = 200;
constexpr double kHighArmBelowDeg = 270.0;
constexpr double kParkArmDeg = 135.0;
constexpr float kHomeBelowY = 30.0f;
constexpr double kSkillsPreloadRaiseCm = 1.27;
constexpr std::uint32_t kWallPinAimDelayMs = 500;
constexpr double kSkillsWallPinArmDeg = 34.0;
constexpr double kSkillsLoaderLiftCm = 2.54;
constexpr double kSkillsL4ArmDeg = -3.0;
constexpr double kSkillsL5ArmDeg = -2.0;
// Red snacky's match-only lifts. L2 is 2 cm above its stage. The alliance cup pin is cup L3 plus 3 cm.
constexpr double kSkillsMatchL2RaiseCm = 2.0;
constexpr double kSkillsMatchL3RaiseCm = 3.0;
// Skills only. Neutral L1 sits 2 cm above its stage. Driver control and the match auton do not.
constexpr double kSkillsNeutralL1RaiseCm = 2.0;
constexpr std::uint32_t kSkillsSettleMs = 100;
constexpr std::uint32_t kSkillsL3SettleMs = 200;
constexpr Score kSkillsScore{.drop_ms = kSkillsDropMs, .raise_cm = constants::kOuttakeRaiseCm, .lower_below_arm_deg = 0.0,
                             .settle_ms = kSkillsSettleMs};
constexpr Score kSkillsL3Score{.drop_ms = kSkillsDropMs, .raise_cm = constants::kOuttakeRaiseCm, .lower_below_arm_deg = 0.0,
                               .settle_ms = kSkillsL3SettleMs};
constexpr Score kSkillsL5Score{.drop_ms = kSkillsDropMs, .raise_cm = constants::kOuttakeRaiseCm, .lower_below_arm_deg = 0.0,
                               .wait_rocking = true, .settle_ms = kSkillsSettleMs};
constexpr Score kSkillsParkScore{.drop_ms = kSkillsDropMs, .raise_cm = constants::kOuttakeRaiseCm, .park_arm_deg = kParkArmDeg,
                                 .settle_ms = kSkillsSettleMs};
constexpr Score kSkillsCupPin2Score{.drop_ms = kSkillsDropMs, .lower_below_arm_deg = 260.0, .wait_rocking = true,
                                    .settle_ms = kSkillsL3SettleMs};
constexpr Score kSkillsPreloadScore{.drop_ms = kPreloadScore.drop_ms, .push_down_cm = kPreloadLiftCm,
                                    .lower_below_arm_deg = 0.0, .settle_ms = kSkillsSettleMs};
int goal1a_level = 0;
int goal2_level = 0;
int goal0_level = 0;

macros::Pose skills_stage(int level, int tier) {
    // Alliance L3 is the red snacky third pin: cup L3 plus 3 cm, at the low chain bar.
    if (level == 3 && tier == kAlliance) {
        macros::Pose pose = cup_pin_2_pose();
        pose.lift_cm += kSkillsMatchL3RaiseCm;
        return pose;
    }
    macros::Pose pose = macros::stage(level, tier);
    if (level == 1 && tier == kNeutral) {
        pose.lift_cm += kSkillsNeutralL1RaiseCm;
    } else if (level == 2) {
        pose.lift_cm += kSkillsMatchL2RaiseCm;
    } else if (level == 4) {
        pose.arm_deg += kSkillsL4ArmDeg;
    } else if (level == 5) {
        pose.arm_deg += kSkillsL5ArmDeg;
    }
    return pose;
}

const Score& goal1a_score() {
    if (goal1a_level == 3) {
        return kSkillsL3Score;
    }
    return goal1a_level >= 5 ? kSkillsL5Score : kSkillsScore;
}

void aim_score(int level, int tier) {
    const macros::Pose pose = skills_stage(level, tier);
    if (level >= 3 && pose.arm_deg < kHighArmBelowDeg) {
        aim_two_move(pose);
    } else {
        macros::aim(pose);
    }
}

void aim_score_after(int level, int tier, std::uint32_t delay_ms) {
    after(delay_ms, [level, tier] { aim_score(level, tier); });
}

void swing_slam_after(std::uint32_t delay_ms) {
    after(delay_ms, [] { swing_onto_back_stop(preload_lift_cm(kCenter), kPreloadSwingDegPerS); });
}

}

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

// skills-full, made in PointWeaver.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

// skills-loop-test/start
void skills_loop_test_start() {
    chassis.setPose(135, 72, -90);
    goal1a_level = 0;
    goal2_level = 0;
    goal0_level = 0;
    grab_now();
    flick_side_toggles();
    pros::delay(800);
    telemetry::mark(1001);
    goal1a_level = 1;
    swing_preload(preload_lift_cm(kNeutral) + kSkillsPreloadRaiseCm, kPreloadSwingDegPerS);
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to its exit: run 110 with no floor ran to its timeout parked ~7 deg out. Donut 1200 ms (was 900): with the arm scoring during it, run 148 turned only 49 deg/s and timed out 11 deg short, so the re-anchor was skipped (runs 117/146/147 exited in 0.63-0.88 s). Exit 10 (was 6, 2026-12-04, run 170): it exited at -5.4 deg and coasted on to +5.0, so the wall-pin drive started 0.7 in right at +4.5 deg; exiting 10 out lets the coast end near 0. Donut PD kP 40 / kD 300 (was 240), exit 2, hold 80 (2026-12-04, the user: "both wall donuts are overshooting"), replacing the exit 10 that let it coast in; it runs during the preload score.
    telemetry::mark(1002);
    chassis.waitUntil(5.66);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(120, 48, 1300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 80%
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1007);
    wait_until(preload_ready, 800);
    chassis.donut(0, 1200, {.forwards = false, .slowSpeed = 24, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 200, .exitHold = 100});
    telemetry::mark(1008);
    score(kSkillsPreloadScore);
    wait_claw_low();
    raise_for_wall_pin(kSkillsWallPinArmDeg);
    chassis.moveToPoint(135.5, 49, 700, {.minSpeed = 100, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 48), note: Into the wall at 80/127 (the user, for skills; the match uses 100): min speed 80 so the drive doesn't slow toward the pin, then push on at 80/127 until it stops against the wall (up to 400 ms), so the claw seats on the wall pin (match run 126). No slowdown (was 0.3) so it rams at speed. Aim right 0 (was -1, 2026-12-04): the -1 made up for the first donut overshooting (the drive started ~0.6 in right at +4-5 deg; run 170 still reached the wall right of the pin, twisted to 8.3 deg). With that donut exiting at 10 deg it should start straight, and on this ~8 in drive -1 would put the claw ~1.7 in left. If it still lands right, try -0.5. Ram 90/127 (min speed and push, was 80; 2026-12-04, run 174, the user: "go in a bit harder (+10)"). Back to 80/127 (2026-12-04, the user: "go in slower 80 instead"). Ram 90/127 again (2026-12-04, the user: "push wall pin ram back to 90/127"). Aim right -2 (2026-12-04, the user: "offset the wall pin 2 inches to the left"): in runs 194-196 the drive in stayed straight and the robot twisted to -10...-16 deg only as the claw met the pin (x ~134), so the pin was catching the claw's left side. Ram 100/127 (2026-12-04, the user). Aim right -1 (2026-12-04, run 200, the user: "move the left wall pin right by 1 inch").
    telemetry::mark(1009);
    chassis.waitUntilDone();
    telemetry::mark(1010);
    chassis.pushUntilStopped(true, 100, 400);
    telemetry::mark(1011);
    grab_wait(false);
    chassis.moveToPoint(120, 48, 250, {.forwards = false}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to the 6 deg exit: run 110 with no floor ran to its timeout parked ~7 deg out. Donut 1200 ms (was 800): with the arm scoring during it, run 148 turned only 30 deg/s and timed out 34 deg short, so the re-anchor was skipped (runs 117/146/147 exited in 0.63-0.88 s).
    telemetry::mark(1012);
    aim_score_after(++goal1a_level, kNeutral, kWallPinAimDelayMs);
    chassis.waitUntil(0.78);
    telemetry::mark(1013);
    chassis.cancelMotion();
    telemetry::mark(1014);
    chassis.moveToPoint(120, 48, 750, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 95%
    telemetry::mark(1015);
    chassis.waitUntilDone();
    telemetry::mark(1016);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1017);
    chassis.donut(55, 1200, {.forwards = false, .slowSpeed = 24, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 200, .exitHold = 100});
    telemetry::mark(1018);
    score(kSkillsParkScore);
    chassis.moveToPoint(134, 36, 800, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Back shove of the flower at (120, 24) (the user, 2026-11-30: the forward shove on the way to (118.5, 13) didn't push it away enough): stop here, turn to -40.6 so the back faces the flower, then back through it to the next point.
    telemetry::mark(1019);
    chassis.waitUntilDone();
    telemetry::mark(1020);
    pros::delay(150);
    telemetry::mark(1021);
    chassis.turnToHeading(-40.6, 850, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1022);
    chassis.moveToPoint(118.5, 15, 1250, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots. Reached backwards from (134, 36), shoving the flower with the back on the way. y 15 (was 13, 2026-12-04): it ended 2.0-2.3 in past (y 10.7) in run 170.
    telemetry::mark(1023);
    home_when_below_y(kHomeBelowY);
    chassis.waitUntilDone();
    telemetry::mark(1024);
    pros::delay(150);
    telemetry::mark(1025);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1026);
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    chassis.moveToPose(135.3, 13.75, 0, 950); // claw on red left loader (141.6, 13.8), note: Loader drive cut at 800 ms, about 5 in out (runs 31/34: 5 in out at 0.74-0.77 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. The 0.2 slowdown is gone: the push makes the gentle contact now. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01). Timeout 950 (was 800, 2026-12-04): in run 170 it timed out ~8 in out and the claw ended 1.7 in short. Not a min speed: that ends moveToPose within 7.5 in, so the push would start further out.
    telemetry::mark(1027);
    chassis.waitUntilDone();
    telemetry::mark(1028);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(1029);
    grab_now();
    pros::delay(kLoaderGripMs);
    telemetry::mark(1030);
}

// skills-loop-test/left loop
void skills_loop_test_left_loop() {
    chassis.moveToPoint(120, 48, 1600, {.forwards = false}); // goal 1, note: Slowdown 0.5 at 30/127 (was 0.4 at 40): in runs 149/150 the robot reached goal 1a ~1.3 s after leaving the loader at 13-19 in/s with the arm still swinging, and wobbled (the user: "we hit the goal a bit too fast"); this arrives ~0.4 s later and gentler, after the arm has settled. Timeout 1600 (was 1200) so the slower slow part (~1.2 s) isn't cut short. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(2001);
    ++goal1a_level;
    chassis.waitUntil(kLoaderClearIn);
    aim_score(goal1a_level, kNeutral);
    chassis.waitUntil(18.76);
    telemetry::mark(2002);
    chassis.cancelMotion();
    telemetry::mark(2003);
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 8}); // last 50%
    telemetry::mark(2004);
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(2006);
    score(goal1a_score());
    chassis.moveToPoint(125.9, 14, 1150, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle; turn timeout 350 (it always stopped ~2 deg short and ran to its timeout; the loader drive squares it). y 14 (was 13, 2026-12-04): it settled 0.6-0.7 in past in run 170.
    telemetry::mark(2007);
    chassis.waitUntilDone();
    telemetry::mark(2008);
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    pros::delay(150);
    telemetry::mark(2009);
    chassis.turnToHeading(0, 350, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(2010);
    chassis.moveToPose(135.3, 13.75, 0, 650); // claw on red left loader (141.6, 13.8), note: Loader drive cut at 650 ms, about 5 in out (runs 31/34: 5 in out at 0.59-0.60 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
    telemetry::mark(2011);
    chassis.waitUntilDone();
    telemetry::mark(2012);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(2013);
    grab_now();
    pros::delay(kLoaderGripMs);
    telemetry::mark(2014);
}

// skills-loop-test/transition
void skills_loop_test_transition() {
    chassis.moveToPoint(128.5, 13, 900, {.forwards = false});
    telemetry::mark(3001);
    chassis.turnToHeading(65, 800, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3002);
    chassis.moveToPoint(130.5, 28, 750, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // note: (130.5, 28), was (131, 28) (2026-12-01, run 155: the robot passed the y 40 wall cup 0.01 in away at x 131.7, angled 4 deg, with goal 1a 1.10 in on the other side; a full inch here would leave ~0.1 in to goal 1a). (131, 28), as in runs 28-34, which never touched goal 1a. At (129.5, 28) the robot, running ~1.2 in west of the ghost, struck goal 1a at 44 in/s in run 110 (2.7 g, turned 15 deg) and brushed it in run 35.
    telemetry::mark(3003);
    chassis.moveToPoint(129.5, 77, 1550, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2}); // note: (129.5, 77), another 1 in from the wall (the user, after run 155: its swing into red goal 2 hit the y 88 wall cup at 2.6 g, knocked odometry ~3 in off, and the goal-2 reset was skipped). Was (131.5, 77), then 1 in toward the goals (2026-12-01; the user: it was hitting the wall-pin cups). In the ghost the pass then clears goal 1a by 0.76 in (was 1.09) and the cups at y 40 / 56 / 88 by 0.99 / 0.99 / 2.18 in (were 0.84 / 0.49 / 1.08). The robot has run 0.3-1.2 in toward goal 1a of the ghost (runs 117, 110), so watch for a jolt there. Was (130, 71). Odd spot on purpose: it makes the swing into red goal 2 steeper (line 58.8 deg, was 68.2; in the ghost the robot backs in at ~45 deg instead of ~61). Odometry reads ~3 in low in x by here (goal-2 resets moved x +2.2 to +3.1 in, runs 28-34), so the old line backed in 10-16 deg under-turned and ~2.5 in off-centre, leaning on the back aligner. Put it back if that x drift gets fixed.
    telemetry::mark(3004);
    goal2_level = 1;
    swing_preload(kPreloadLiftCm + kSkillsPreloadRaiseCm, kPreloadSwingDegPerS);
    chassis.moveToPoint(115, 96, 350, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11.5}); // red goal 2, note: Aim -5 in x (5 in away from the wall; the user, after run 155): drive at (115, 96) while the reset, re-seat and donut stay on the goal. The ghost has goal 2 meeting the robot ~2.5 in off its centreline with it (0.5 without) so watch the seat. Exit 11.5 (not the goal exit 8): with the aim 5 in past the goal the robot touches it ~10.9 in from the aim point, so at 8 the slow part would push on its 2 s timeout (~1.4 s lost); at 11.5 it ends ~0.5 in before the touch and the reset's push seats it, as the match does at goal 1a. Donut timeout 850 as a backstop (it stalled against the goal to 1.2 s when odometry had drifted); the 6 deg donut exit should end it before that. Min inner 25 = the slow speed (run 110: it crept from 8.4 to 7 deg and ran to its timeout). Donut PD kP 40 / kD 300 (was 240), exit 2, hold 80, 1200 ms (was 850 with exit 6; 2026-12-04, the user: "both wall donuts are overshooting"); it runs during the preload score.
    telemetry::mark(3005);
    chassis.waitUntil(5.26);
    telemetry::mark(3006);
    chassis.cancelMotion();
    telemetry::mark(3007);
    chassis.moveToPoint(115, 96, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 11.5}); // last 78%
    telemetry::mark(3008);
    chassis.waitUntilDone();
    telemetry::mark(3009);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3010);
    wait_until(preload_ready, 800);
    chassis.donut(0, 1200, {.forwards = false, .slowSpeed = 24, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 200, .exitHold = 100});
    telemetry::mark(3011);
    score(kSkillsPreloadScore);
    wait_claw_low();
    raise_for_wall_pin(kSkillsWallPinArmDeg);
    chassis.moveToPoint(135.5, 97.5, 700, {.minSpeed = 100, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 96), note: Into the wall at 80/127 (the user, for skills; the match uses 100): min speed 80 so the drive doesn't slow toward the pin, then push on at 80/127 until it stops against the wall (up to 400 ms), so the claw seats on the wall pin (match run 126). Aim right -1.5 (1.5 in to the robot’s left; the user, 2026-12-04). Ram 90/127 (min speed and push, was 80; 2026-12-04, run 174, the user: "go in a bit harder (+10)"). Back to 80/127 (2026-12-04, the user: "go in slower 80 instead"). Ram 90/127 again (2026-12-04, the user: "push wall pin ram back to 90/127"). Ram 100/127 (2026-12-04, the user).
    telemetry::mark(3012);
    chassis.waitUntilDone();
    telemetry::mark(3013);
    chassis.pushUntilStopped(true, 100, 400);
    telemetry::mark(3014);
    grab_wait(false);
    chassis.moveToPoint(120, 96, 400, {.forwards = false}); // red goal 2, note: Min inner 25 = the slow speed, so it holds the full split to the 6 deg exit (run 110: all six skills donuts ran to their timeouts, parked 6.6-7 deg out). Donut 1450 ms (was 1200: at 127/25 it needs ~1.35 s to reach 6 deg; run 110 ended 14 deg short and skipped its re-anchor). Donut PD kP 40 / kD 300 (was 240), exit 2, hold 80 (2026-12-04): before the cup pin it ended at -85.6 / -96.1 / -92.6 in runs 182 / 184 / 185 (target -90), as the goal-0 donut did before its PD. It runs during the score.
    telemetry::mark(3015);
    aim_score_after(++goal2_level, kAlliance, kWallPinAimDelayMs);
    chassis.waitUntil(2.17);
    telemetry::mark(3016);
    chassis.cancelMotion();
    telemetry::mark(3017);
    chassis.moveToPoint(120, 96, 650, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 86%
    telemetry::mark(3018);
    chassis.waitUntilDone();
    telemetry::mark(3019);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3020);
    chassis.donut(-90, 1450, {.forwards = false, .slowSpeed = 24, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 200, .exitHold = 100});
    telemetry::mark(3021);
    score(kSkillsScore);
    wait_arm_forward();
    chassis.moveToPoint(119.5, 113.7, 1000, {.maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (120, 120), note: Exit 0.5 in with min speed 1, as the match's pin drives: done within half an inch instead of LemLib's 1 in / 200 ms settle (run 110: 0.17-0.21 s tails). Aim right -1.5 in (1.5 in to the robot's left as it drives in; the user, 2026-12-01: "we miss it (too right, offset it left by 1.5 inches)"). On a ~10 in drive the claw has moved ~1.6-2x the aim (match runs 120-121), so if it lands left next time, come back toward -1. Aim right -1.5 again (2026-12-04, the user: at aim 0 it missed ~1.5 in right). Aim right 0 again (2026-12-04, run 182, the user: now ~1.5 in too far left). Max speed 40 (2026-12-04, run 184, the user: "too fast. go in slower"): the 10 in drive peaked at 28 in/s and swung -96 to -83 deg; 40 caps it near 20 in/s. Aim right -0.5 (2026-12-04, run 185, the user: "add 0.5 left just in case").
    telemetry::mark(3022);
    grab_near(119.5, 113.7);
    chassis.moveToPoint(120, 96, 700, {.forwards = false, .maxSpeed = 65}); // red goal 2, note: No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(3023);
    aim_score(++goal2_level, kAlliance);
    chassis.waitUntil(4.6);
    telemetry::mark(3024);
    chassis.cancelMotion();
    telemetry::mark(3025);
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 74%
    telemetry::mark(3026);
    chassis.waitUntilDone();
    telemetry::mark(3027);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3028);
    score(kSkillsCupPin2Score);
    chassis.moveToPoint(124, 131.5, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots. y 131.5 (was 131, 2026-12-04): moved with the bottom loader (offset -0.5, y 132.5), so the drive in stays square.
    telemetry::mark(3029);
    chassis.waitUntilDone();
    telemetry::mark(3030);
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    pros::delay(150);
    telemetry::mark(3031);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3032);
    chassis.moveToPose(135.3, 132.5, 0, 750); // claw on red right loader (141.6, 132.5), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
    telemetry::mark(3033);
    chassis.waitUntilDone();
    telemetry::mark(3034);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(3035);
    grab_now();
    pros::delay(kLoaderGripMs);
    telemetry::mark(3036);
}

// skills-loop-test/right loop
void skills_loop_test_right_loop() {
    chassis.moveToPoint(120, 96, 1600, {.forwards = false}); // red goal 2, note: Slowdown 0.5 at 30/127 (was 0.4 at 40), timeout 1600, as the left loops (run 152): in run 159 the robot reached goal 2 ~1.1-1.3 s after leaving the loader with the arm still swinging (56 rpm), and the claw opened 810 / 470 ms after the reset (the user: "large delay on the first right-loop pin"); this arrives ~0.4 s later, after the arm has settled. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(4001);
    ++goal2_level;
    chassis.waitUntil(kLoaderClearIn);
    aim_score(goal2_level, kAlliance);
    chassis.waitUntil(19.79);
    telemetry::mark(4002);
    chassis.cancelMotion();
    telemetry::mark(4003);
    chassis.moveToPoint(120, 96, 1600, {.forwards = false, .maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 8}); // last 50%
    telemetry::mark(4004);
    chassis.waitUntilDone();
    telemetry::mark(4005);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(4006);
    score(kSkillsScore);
    chassis.moveToPoint(124, 131.5, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle. y 131.5 (was 131, 2026-12-04): moved with the bottom loader (offset -0.5, y 132.5), so the drive in stays square.
    telemetry::mark(4007);
    chassis.waitUntilDone();
    telemetry::mark(4008);
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    pros::delay(150);
    telemetry::mark(4009);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(4010);
    chassis.moveToPose(135.3, 132.5, 0, 750); // claw on red right loader (141.6, 132.5), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70-0.71 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
    telemetry::mark(4011);
    chassis.waitUntilDone();
    telemetry::mark(4012);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(4013);
    grab_now();
    pros::delay(kLoaderGripMs);
    telemetry::mark(4014);
}

// skills-loop-test/ending
void skills_loop_test_ending() {
    chassis.moveToPoint(128.5, 131, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 0.5});
    telemetry::mark(5001);
    chassis.moveToPoint(109, 101, 1700, {.forwards = false, .maxSpeed = 58, .minSpeed = 50, .earlyExitRange = 7});
    telemetry::mark(5002);
    chassis.moveToPoint(105.71, 88.66, 1300, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(5003);
    chassis.waitUntilDone();
    telemetry::mark(5004);
    pros::delay(150);
    telemetry::mark(5005);
    chassis.turnToHeading(-26.3, 650, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(5006);
    goal0_level = 1;
    swing_slam_after(kSlamSwingDelayMs);
    chassis.moveToPoint(72, 69, 850, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 10}); // goal 0, note: Donut timeout 300: it ran to 500 when the slow part hit the goal early; the 6 deg donut exit ends it sooner when it's on time. Min inner 25, donut 350 ms. Exit 10 (not the robot-wide 8): goal 0 is touched 1.5-2.8 in early (runs 32/34/35/110; run 110 sat at 8.0-8.3 in for 0.25 s), so the slow part ends before the touch and the reset's push seats it, as the match does at goal 1a. Aim -5 in Y (2026-12-04, the user: "Y was way too high. decrease by 5 inches"): in runs 170 and 171 the robot met goal 0 off-centre and turned 12-16 deg CCW on the reset push (the goal on its right); run 170 reset by (-1.92, +2.59), so the real robot was ~2.6 in higher in Y (3.2 in to its left) than odometry. If it now lands low, try -3. Donut 800 ms, exit 3 (were 350 and 6; 2026-12-04): it runs during the score, and in run 173 it timed out still turning at ~50 deg/s, 6.5 deg short of -45. Aim -3 in Y (was -5; 2026-12-04, run 182, the user: "up 2 inches"; the reset push turned the robot ~10 deg CW, so it met the goal low). Donut PD kP 40 / kD 300 (was 240), exit 2, hold 80, 1000 ms (2026-12-04): with exit 3 it reached its exit at ~80 deg/s and coasted to -48.5 (run 182); in run 175 it crawled at ~18 deg/s and timed out at -24. The PD (bench setting E) ends within ~0.6 deg; it runs during the score, so the time is free.
    telemetry::mark(5007);
    chassis.waitUntil(13.66);
    telemetry::mark(5008);
    chassis.cancelMotion();
    telemetry::mark(5009);
    chassis.moveToPoint(72, 69, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 10}); // last 65%
    telemetry::mark(5010);
    chassis.waitUntilDone();
    telemetry::mark(5011);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5012);
    wait_until(preload_ready, 800);
    chassis.donut(-45, 1000, {.forwards = false, .slowSpeed = 24, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 200, .exitHold = 100}); // facing point 5
    telemetry::mark(5013);
    score(kSkillsPreloadScore);
    wait_arm_forward();
    chassis.moveToPoint(91.01, 92.08, 1150); // claw on yellow pin (96, 96), note: Aim right -1.5 (1.5 in to the robot’s left; the user, 2026-12-04: it missed ~1.5 in right). Aim right -2.5 (2026-12-04, run 173, the user: still too right, "another 1 inch to the left"). By odometry the claw passed 2.8 in left of the pin, so the miss is pose error from the goal-0 reset before it (the robot met goal 0 a little right of centre and turned 4.9 deg CW on the push; the reset assumes a centred goal), and the donut stopping at -38.5 made the drive curve to -60 deg. Aim right -2 (was -2.5; 2026-12-04, run 182: ~1.5 in too far left, but the goal-0 donut ended 3.5 deg past -45, ~1.2 in of that over the ~20 in drive; the donut now brakes, so only 0.5 in here). Aim right 0 again (2026-12-04, run 184, the user: "move it back to the original pose. it was lined up and it drifted left"): with the braking PD donut it lines up, and -2 pushed it left. Aim right -0.5 (2026-12-04, run 185, the user: "0.5 left"). Aim right -0.75 (2026-12-04, the user: "for the last pin left 0.25 inches").
    telemetry::mark(5014);
    grab_near(91.01, 92.08);
    chassis.turnToPoint(72, 72, 150, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3}); // facing point 6
    telemetry::mark(5015);
    chassis.moveToPoint(72, 72, 650, {.forwards = false, .maxSpeed = 80}); // goal 0, note: Min inner 25 = the slow speed (run 110: parked 6.6 deg out from 2.34 s and ran to its 2400 ms timeout).
    telemetry::mark(5016);
    aim_score(++goal0_level, kCenter);
    chassis.waitUntil(8.29);
    telemetry::mark(5017);
    chassis.cancelMotion();
    telemetry::mark(5018);
    chassis.moveToPoint(72, 72, 1050, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 70%
    telemetry::mark(5019);
    chassis.waitUntilDone();
    telemetry::mark(5020);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5021);
    score(kSkillsPreloadScore);
}

void run() {
    telemetry::route("skills-full #b3e5b8fb");
    drop_at_deadline(kSkillsRunMs);
    skills_loop_test_start();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_transition();
    skills_loop_test_right_loop();
    skills_loop_test_right_loop();
    skills_loop_test_ending();
}

}
