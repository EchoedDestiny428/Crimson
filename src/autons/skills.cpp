#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/side_toggle.hpp"
#include <algorithm>
#include <cmath>

namespace autons::skills {

using namespace mech;

namespace {

constexpr int kNeutral = 1;
constexpr std::uint32_t kLeaveLoaderMs = 500;
// Skills' own waits (2026-12-03): claw closed on a loader pin -> the robot backs out, and claw open -> home on every
// score (200 so the pin drops clear before the lift goes up; Zach's was 150, the 15 s auton's kDropMs is 100).
constexpr std::uint32_t kLoaderGripMs = 150;
constexpr std::uint32_t kSkillsDropMs = 200; // was 220 (2026-12-04)
// Skills scores like the driver (2026-12-03): after the drop the lift goes up kSkillsRaiseCm (the driver's 11 cm),
// then the arm and lift home together.
constexpr double kSkillsRaiseCm = subsystems::elevator::constants::kOuttakeRaiseCm;
constexpr double kLowerScoreCm = 2.54; // every skills scoring lift 1 in under the stage's (not the preload)
constexpr double kParkArmDeg = 135.0;
constexpr float kHomeBelowY = 30.0f;
constexpr std::uint32_t kHomeBelowYMaxMs = 2000;
constexpr double kPreload1aLiftCm = kPreloadLiftCm + kNeutralGoalExtraCm;
int goal1a_level = 0;
int goal2_level = 0;
int goal0_level = 0;
// Goal 0 in the center (tier 2, alliance + 14 cm of lift on the stages). The ending's first pin, the loader pin it
// carries, goes on as a slam (2026-12-04): the chain bar pressed into its back hard stop like the preload before
// 2026-12-01, with the lift kCenterGoalExtraCm over the preload's alliance-goal heights. The 14 cm is the stages'
// center offset, not measured on the center goal.
constexpr int kCenter = 2;
constexpr double kCenterGoalExtraCm = 2 * subsystems::elevator::constants::kGoalTierStepCm;
constexpr double kCenterSlamLiftCm = kPreloadLiftCm + kCenterGoalExtraCm;
constexpr std::uint32_t kSlamDropMs = 350; // as the preload's

// Skills-only stage tweaks (2026-12-03), the chain bar moved closer to vertical to take up the slack: L4's
// kSkillsL4ArmDeg (3 deg) and L5's kSkillsL5ArmDeg (2 deg). Both lifts kSkillsL45LowerCm (1 in) lower.
constexpr double kSkillsL4ArmDeg = -3.0;
constexpr double kSkillsL5ArmDeg = -2.0;
constexpr double kSkillsL45LowerCm = 2.54;
// Goal 1a's L5 (neutral) set outright (2026-12-04): 35.8 cm at 227 (was 28.7 at 226 from the tweaks above).
constexpr macros::Pose kSkillsL5Neutral{35.8, 227.0};

macros::Pose lowered(macros::Pose pose) {
    pose.lift_cm = std::max(0.0, pose.lift_cm - kLowerScoreCm);
    return pose;
}

// Every skills score at a high angle (chain bar between vertical and horizontal behind, 180-270) gets
// kSkillsHighAngleExtraSlackDeg more slack adjustment toward vertical (2026-12-04), on top of the 3.5 every auton
// angle gets: the driver's kDriverHighAngleExtraSlackDeg idea.
constexpr double kSkillsHighAngleExtraSlackDeg = 1.0;

macros::Pose high_angle_slack(macros::Pose pose) {
    if (pose.arm_deg > subsystems::elevator::constants::kArmVerticalDeg && pose.arm_deg < 270.0) {
        pose.arm_deg -= kSkillsHighAngleExtraSlackDeg;
    }
    return pose;
}

macros::Pose skills_stage(int level, int tier) {
    if (level == 5 && tier == kNeutral) {
        return high_angle_slack(kSkillsL5Neutral);
    }
    macros::Pose pose = lowered(macros::stage(level, tier));
    if (level == 4) {
        pose.arm_deg += kSkillsL4ArmDeg;
    } else if (level == 5) {
        pose.arm_deg += kSkillsL5ArmDeg;
    }
    if (level == 4 || level == 5) {
        pose.lift_cm = std::max(0.0, pose.lift_cm - kSkillsL45LowerCm);
    }
    return high_angle_slack(pose);
}

// Aims at a goal's next stage. L4 and L5 go slow, in two moves (2026-12-03): the lift up and the chain bar to vertical,
// held there until the lift is at kArmAfterLiftFraction (75%) of its target, kHangMs more, then one steady swing to
// the score at kFinalSwingDegPerS, so it doesn't overshoot.
constexpr double kArmAfterLiftFraction = 0.75;
constexpr std::uint32_t kHangMs = 100;
constexpr float kFinalSwingDegPerS = 120.0f;
constexpr std::uint32_t kSlowAimMaxMs = 3000;

void aim_score(int level, int tier) {
    const macros::Pose pose = skills_stage(level, tier);
    if (level == 4 || level == 5) {
        macros::aim_via_slow(pose, subsystems::elevator::constants::kArmVerticalDeg, kArmAfterLiftFraction, kHangMs,
                             kFinalSwingDegPerS, kSlowAimMaxMs);
    } else {
        macros::aim(pose);
    }
}

void aim_score_after(int level, int tier, std::uint32_t delay_ms) {
    pros::Task task([level, tier, delay_ms] {
        pros::delay(delay_ms);
        aim_score(level, tier);
    });
}

// Before a score: the arm has been sent on to the goal (not home in front, not hanging at vertical), so the claw
// doesn't open early.
void wait_arm_sent() {
    wait_until(
        [] {
            const double arm = macros::target_now().arm_deg;
            return arm > 90.0 && std::fabs(arm - subsystems::elevator::constants::kArmVerticalDeg) > 5.0;
        },
        kSlowAimMaxMs);
}

// Goal 2's cup pin 1 (the transition's L2), the 15 s auton's: alliance L2 kCupPin1LowerCm lower, kCupPin1DropMs drop.
constexpr double kCupPin1LowerCm = 1.0;
constexpr std::uint32_t kCupPin1DropMs = 75;
macros::Pose cup_pin_1_stage() {
    macros::Pose pose = macros::stage(2);
    pose.lift_cm -= kCupPin1LowerCm;
    return pose;
}

// Goal 2's cup pin 2 (the transition's alliance L3), the 15 s auton's score: the arm still, open, kCupPin2DropMs, and
// the home with the lift held at 34.0 cm until the arm is back past kCupPin2LowerBelowArmDeg.
constexpr macros::Pose kOpt15sAllianceL3{37.0 - subsystems::elevator::constants::kAllianceL3LowerCm,
                                         subsystems::elevator::constants::kArmScoreLowDeg}; // 34.0 cm at 312
constexpr double kCupPin2LowerBelowArmDeg = 260.0;
constexpr std::uint32_t kCupPin2LowerMaxWaitMs = 1500;
constexpr std::uint32_t kCupPin2DropMs = 100;
void score_cup_pin_2() {
    wait_until(arrived_still, 1500);
    claw::release();
    pros::delay(kCupPin2DropMs);
    const double held = macros::target_now().lift_cm;
    macros::home_async();
    lift_to(held); // the lift stays up while the arm swings back
    pros::Task task([held] {
        const std::uint32_t start = pros::millis();
        while (macros::pose_now().arm_deg >= kCupPin2LowerBelowArmDeg && pros::millis() - start < kCupPin2LowerMaxWaitMs) {
            pros::delay(10);
        }
        if (std::fabs(macros::target_now().lift_cm - held) < 0.01) {
            lift_to(0.0);
        }
    });
}

// The slam: the lift arrived and the chain bar pressing into its back hard stop.
bool slam_ready() {
    return lift_arrived() && subsystems::elevator::arm_pivot::on_back_stop();
}

// The lift down to push_to_cm onto the post, then (pressed into the stop) open, kSlamDropMs, home.
void score_slam(double push_to_cm) {
    lift_to(push_to_cm);
    wait_until(slam_ready, 1500);
    claw::release();
    pros::delay(kSlamDropMs);
    macros::home_async();
}

// The 60 s cutoff, as the 15 s auton's drop_at_deadline() (2026-12-04): at kHoldAtMs the lift and chain bar stop where
// they are and hold (macros::stop(), which also cancels any wait or swing still running), and at kDropAtMs the claw
// opens, so the last pin drops wherever the run has got to.
constexpr std::uint32_t kHoldAtMs = 59900;
constexpr std::uint32_t kDropAtMs = 59980;
void drop_at_deadline() {
    pros::Task task([] {
        std::uint32_t wake = autons::auton_start_ms();
        if (wake == 0) {
            wake = pros::millis(); // run without run_selected(): time from now instead
        }
        pros::Task::delay_until(&wake, kHoldAtMs);
        macros::stop();
        pros::Task::delay_until(&wake, kDropAtMs - kHoldAtMs);
        claw::release();
    });
}

void home_when_below_y(float y) {
    pros::Task task([y] {
        const std::uint32_t start = pros::millis();
        while (chassis.getPose().y > y && pros::millis() - start < kHomeBelowYMaxMs) {
            pros::delay(10);
        }
        home_then_lower();
    });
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
    pros::delay(800); // was 1000; 800 like the 15 s auton's start (2026-12-04)
    telemetry::mark(1001);
    goal1a_level = 1;
    macros::aim(preload_hover(kPreload1aLiftCm));
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to the 6 deg exit: run 110 with no floor ran to its timeout parked ~7 deg out. Donut 1200 ms (was 900): with the arm scoring during it, run 148 turned only 49 deg/s and timed out 11 deg short, so the re-anchor was skipped (runs 117/146/147 exited in 0.63-0.88 s).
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
    swing_preload(kPreload1aLiftCm);
    wait_until(preload_ready, 800);
    chassis.donut(0, 1200, {.forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(1008);
    score_preload(kNeutralGoalExtraCm);
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 49, 700, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 48), note: Into the wall at 80/127 (the user, for skills; the match uses 100): min speed 80 so the drive doesn't slow toward the pin, then push on at 80/127 until it stops against the wall (up to 400 ms), so the claw seats on the wall pin (match run 126). No slowdown (was 0.3) so it rams at speed. Aim right -1 in (1 in to the robot's left as it drives in; the user: "more left. by like a solid 1 inch"): in run 147 the drive started 0.6 in right of the pin line (y 47.4) and reached the wall 1 in right, so the pin caught the claw and twisted the robot 6.7 deg. On this ~8 in drive LemLib barely steers, so tune it from the log.
    telemetry::mark(1009);
    chassis.waitUntilDone();
    telemetry::mark(1010);
    chassis.pushUntilStopped(true, 80, 400);
    telemetry::mark(1011);
    grab_wait();
    chassis.moveToPoint(120, 48, 300, {.forwards = false}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to the 6 deg exit: run 110 with no floor ran to its timeout parked ~7 deg out. Donut 1200 ms (was 800): with the arm scoring during it, run 148 turned only 30 deg/s and timed out 34 deg short, so the re-anchor was skipped (runs 117/146/147 exited in 0.63-0.88 s).
    telemetry::mark(1012);
    aim_score(++goal1a_level, kNeutral);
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
    chassis.donut(55, 1200, {.forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(1018);
    wait_arm_sent();
    score_and_park(kParkArmDeg, 0.0, kSkillsDropMs, kSkillsRaiseCm);
    chassis.moveToPoint(134, 36, 750, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Back shove of the flower at (120, 24) (the user, 2026-11-30: the forward shove on the way to (118.5, 13) didn't push it away enough): stop here, turn to -40.6 so the back faces the flower, then back through it to the next point.
    telemetry::mark(1019);
    chassis.waitUntilDone();
    telemetry::mark(1020);
    pros::delay(150);
    telemetry::mark(1021);
    chassis.turnToHeading(-40.6, 850, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1022);
    chassis.moveToPoint(118.5, 16, 1300, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // note: y 16, 3 in to the robot's left of the original 13 (2026-12-04: 1 in, then 1.5, then 0.5 more). Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots. Reached backwards from (134, 36), shoving the flower with the back on the way.
    telemetry::mark(1023);
    home_when_below_y(kHomeBelowY);
    chassis.waitUntilDone();
    telemetry::mark(1024);
    pros::delay(150);
    telemetry::mark(1025);
    chassis.turnToHeading(0, 750, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1026);
    wait_claw_low();
    chassis.moveToPose(135.3, 14.25, 0, 800); // claw on red left loader (141.6, 14.3), note: The same target as the left loops' (2026-12-04; 0.5 in left and 0.75 in deeper were tried and reverted). Loader drive cut at 800 ms, about 5 in out (runs 31/34: 5 in out at 0.74-0.77 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. The 0.2 slowdown is gone: the push makes the gentle contact now. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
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
    aim_score_after(++goal1a_level, kNeutral, kLeaveLoaderMs);
    chassis.waitUntil(18.53);
    telemetry::mark(2002);
    chassis.cancelMotion();
    telemetry::mark(2003);
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 8}); // last 50%
    telemetry::mark(2004);
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(2006);
    wait_arm_sent();
    score_raise_home(kSkillsDropMs, kSkillsRaiseCm);
    chassis.moveToPoint(125.9, 14, 1150, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: y 14, 1 in left of the loader line as the loader drive (2026-12-04, was 13). Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle; turn timeout 350 (it always stopped ~2 deg short and ran to its timeout; the loader drive squares it).
    telemetry::mark(2007);
    chassis.waitUntilDone();
    telemetry::mark(2008);
    wait_claw_low();
    pros::delay(150);
    telemetry::mark(2009);
    chassis.turnToHeading(0, 350, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(2010);
    chassis.moveToPose(135.3, 14.25, 0, 650); // claw on red left loader (141.6, 14.3), note: Loader drive cut at 650 ms, about 5 in out (runs 31/34: 5 in out at 0.59-0.60 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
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
    swing_preload(kPreloadLiftCm, kPreloadSwingDegPerS); // the 15 s auton's one steady swing on the back-in, no hover (2026-12-04)
    chassis.moveToPoint(115, 96, 350, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11.5}); // red goal 2, note: Aim -5 in x (5 in away from the wall; the user, after run 155): drive at (115, 96) while the reset, re-seat and donut stay on the goal. The ghost has goal 2 meeting the robot ~2.5 in off its centreline with it (0.5 without) so watch the seat. Exit 11.5 (not the goal exit 8): with the aim 5 in past the goal the robot touches it ~10.9 in from the aim point, so at 8 the slow part would push on its 2 s timeout (~1.4 s lost); at 11.5 it ends ~0.5 in before the touch and the reset's push seats it, as the match does at goal 1a. Donut timeout 850 as a backstop (it stalled against the goal to 1.2 s when odometry had drifted); the 6 deg donut exit should end it before that. Min inner 25 = the slow speed (run 110: it crept from 8.4 to 7 deg and ran to its timeout).
    telemetry::mark(3005);
    chassis.waitUntil(5.26);
    telemetry::mark(3006);
    chassis.cancelMotion();
    telemetry::mark(3007);
    chassis.moveToPoint(115, 96, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 11.5}); // last 78%
    telemetry::mark(3008);
    chassis.waitUntilDone();
    telemetry::mark(3009);
    // From here the 15 s auton's red goal 2 route (2026-12-04), with its donut and reset settings: the loader pin as
    // the preload, cup pins (96, 96) and (120, 120), then the wall pin (141.8, 96) on goal 2 too (the auton takes it to
    // goal 1a), and a donut to -90 so the robot faces the right loader's turn spot.
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(3010);
    wait_until(preload_ready, 800);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(3011);
    chassis.donut(180, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(3012);
    score_preload(0.0);
    wait_claw_low();
    chassis.moveToPoint(102.3, 95.0, 900, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (96, 96), aimed 1 in to the robot's left (skills, 2026-12-04; the auton's is 0.5)
    telemetry::mark(3013);
    grab_near(102.3, 95.0);
    chassis.moveToPoint(120, 96, 700, {.forwards = false}); // red goal 2, cup pin 1 (L2)
    telemetry::mark(3014);
    // Cup pin 1 as the 15 s auton scores it (2026-12-04): alliance L2 kCupPin1LowerCm (1 cm) lower (19.0 cm at 312, not
    // skills' 1 in), and score(): open, kCupPin1DropMs, then the arm home with the lift held until it's past 180.
    // Aimed in two moves (2026-12-04), as skills' L4 / L5: the fast swing straight to 312 jerked the robot back as it
    // rammed goal 2 and it rode up. The chain bar goes to vertical and hangs while the lift rises (75% of it, then
    // kHangMs), then one steady kFinalSwingDegPerS swing to the score, which can finish during the donut.
    ++goal2_level;
    macros::aim_via_slow(cup_pin_1_stage(), subsystems::elevator::constants::kArmVerticalDeg, kArmAfterLiftFraction, kHangMs,
                         kFinalSwingDegPerS, kSlowAimMaxMs);
    chassis.waitUntil(7.08);
    telemetry::mark(3015);
    chassis.cancelMotion();
    telemetry::mark(3016);
    chassis.moveToPoint(120, 96, 300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 60%
    telemetry::mark(3017);
    chassis.waitUntilDone();
    telemetry::mark(3018);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(3019);
    chassis.donut(-90, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 12, .stallInner = 100, .kP = 40, .kD = 240}); // exit 12 (2026-12-04; the auton's is 10)
    telemetry::mark(3020);
    wait_arm_sent(); // not while it hangs at vertical
    score(kCupPin1DropMs);
    wait_claw_low();
    chassis.moveToPoint(119.0, 113.7, 900, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (120, 120), aimed 1 in to the robot's left (skills, 2026-12-04; the auton's is 0.85)
    telemetry::mark(3021);
    grab_near(119.0, 113.7);
    chassis.waitUntilDone();
    telemetry::mark(3022);
    pros::delay(100);
    telemetry::mark(3023);
    chassis.moveToPoint(120, 96, 550, {.forwards = false}); // red goal 2, cup pin 2 (L3)
    telemetry::mark(3024);
    // Cup pin 2 as the 15 s auton (opt-15s) scores it (2026-12-04): its alliance L3, 34.0 cm at 312 (the shared base's is
    // 36.5 since the driver's L3 went up 1 in), and score_cup_pin_2().
    ++goal2_level;
    macros::aim(kOpt15sAllianceL3);
    chassis.waitUntil(5.31);
    telemetry::mark(3025);
    chassis.cancelMotion();
    telemetry::mark(3026);
    chassis.moveToPoint(120, 96, 400, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 70%
    telemetry::mark(3027);
    chassis.waitUntilDone();
    telemetry::mark(3028);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(3029);
    chassis.donut(0, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(3030);
    score_cup_pin_2(); // the lift starts down once the arm is back past 260
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 97, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 96), as the auton's wall pin 5
    telemetry::mark(3031);
    chassis.waitUntilDone();
    telemetry::mark(3032);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(3033);
    grab_wait();
    chassis.moveToPoint(120, 96, 400, {.forwards = false}); // red goal 2, the wall pin (L4), straight back from the wall
    telemetry::mark(3034);
    aim_score(++goal2_level, 0);
    chassis.waitUntil(2.17);
    telemetry::mark(3035);
    chassis.cancelMotion();
    telemetry::mark(3036);
    chassis.moveToPoint(120, 96, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 86%
    telemetry::mark(3037);
    chassis.waitUntilDone();
    telemetry::mark(3038);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(3039);
    chassis.donut(-90, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240}); // faces (124, 131)
    telemetry::mark(3040);
    wait_arm_sent();
    score_raise_home(kSkillsDropMs, kSkillsRaiseCm);
    chassis.moveToPoint(124, 131, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(3041);
    chassis.waitUntilDone();
    telemetry::mark(3042);
    wait_claw_low();
    pros::delay(150);
    telemetry::mark(3043);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3044);
    chassis.moveToPose(135.3, 132.5, 0, 750); // claw on red right loader (141.6, 132), note: Aimed 0.5 in to the robot's left (2026-12-04, was 132). Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
    telemetry::mark(3045);
    chassis.waitUntilDone();
    telemetry::mark(3046);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(3047);
    grab_now();
    pros::delay(kLoaderGripMs);
    telemetry::mark(3048);
}

// skills-loop-test/right loop
void skills_loop_test_right_loop() {
    chassis.moveToPoint(120, 96, 1600, {.forwards = false}); // red goal 2, note: Slowdown 0.5 at 30/127 (was 0.4 at 40), timeout 1600, as the left loops (run 152): in run 159 the robot reached goal 2 ~1.1-1.3 s after leaving the loader with the arm still swinging (56 rpm), and the claw opened 810 / 470 ms after the reset (the user: "large delay on the first right-loop pin"); this arrives ~0.4 s later, after the arm has settled. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(4001);
    aim_score_after(++goal2_level, 0, kLeaveLoaderMs);
    chassis.waitUntil(18.56); // slows 1 in sooner (2026-12-04, was 19.56)
    telemetry::mark(4002);
    chassis.cancelMotion();
    telemetry::mark(4003);
    chassis.moveToPoint(120, 96, 1600, {.forwards = false, .maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 8}); // last 50%
    telemetry::mark(4004);
    chassis.waitUntilDone();
    telemetry::mark(4005);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(4006);
    wait_arm_sent();
    score_raise_home(kSkillsDropMs, kSkillsRaiseCm);
    chassis.moveToPoint(124, 131, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle.
    telemetry::mark(4007);
    chassis.waitUntilDone();
    telemetry::mark(4008);
    wait_claw_low();
    pros::delay(150);
    telemetry::mark(4009);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(4010);
    chassis.moveToPose(135.3, 132.5, 0, 750); // claw on red right loader (141.6, 132), note: Aimed 0.5 in to the robot's left (2026-12-04, was 132). Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70-0.71 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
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
    chassis.moveToPoint(128.5, 131, 800, {.forwards = false, .maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 0.5});
    telemetry::mark(5001);
    // Straight to goal 0 from here (2026-12-04): the (96, 96) pin is the transition's now, so no waypoints and no turn
    // to face it. Back toward the goal, then the 15 s auton's long drive to goal 1a: fast at 103 (floor 35) until
    // 20.35 in short of the goal (that drive's 50.7 in less its 30.35), the rest at 55. Exit 10, goal 0's own.
    chassis.turnToPoint(72, 72, 750, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(5002);
    goal0_level = 1;
    macros::aim(preload_hover(kCenterSlamLiftCm));
    // Aimed 2 in to the side of goal 0 (+x, -y, square to the drive), as the auton's long drive aims 2.5 in off goal 1a
    // (2026-12-04); the turn and the reset use the goal itself.
    chassis.moveToPoint(73.44, 70.62, 1800, {.forwards = false, .maxSpeed = 103, .minSpeed = 35, .earlyExitRange = 10}); // goal 0, 81.7 in
    telemetry::mark(5003);
    chassis.waitUntil(61.35);
    telemetry::mark(5004);
    chassis.cancelMotion();
    telemetry::mark(5005);
    chassis.moveToPoint(73.44, 70.62, 1000, {.forwards = false, .maxSpeed = 55, .minSpeed = 1, .earlyExitRange = 10}); // last 25%
    telemetry::mark(5006);
    chassis.waitUntilDone();
    telemetry::mark(5007);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5008);
    // The carried loader pin slammed onto goal 0 during the donut, which turns the robot to face (48, 48) (the
    // (96, 96) trip is gone: the transition scores that pin on goal 2).
    macros::aim_back_stop(kCenterSlamLiftCm);
    wait_until(slam_ready, 800);
    chassis.donut(135, 2400, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .forwards = false, .earlyExitRange = 6, .minInner = 25}); // faces (48, 48): ~180 deg from the ~-46 it arrives at, counter-clockwise as Zach's
    telemetry::mark(5009);
    score_slam(kCenterGoalExtraCm);
    wait_claw_low();
    chassis.moveToPoint(54.57, 50.33, 1500); // claw on yellow pin (48, 48): the claw's 6.3 in reach short of the pin, aimed 3 in to the robot's left (+x, -y; 2026-12-04, was (52.45, 52.45))
    telemetry::mark(5010);
    grab_near(54.57, 50.33);
    chassis.moveToPoint(72, 72, 700, {.forwards = false, .maxSpeed = 80}); // goal 0, note: No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(5011);
    aim_score(++goal0_level, kCenter); // L2
    chassis.waitUntil(9.95);
    telemetry::mark(5012);
    chassis.cancelMotion();
    telemetry::mark(5013);
    chassis.moveToPoint(72, 72, 900, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 64%
    telemetry::mark(5014);
    chassis.waitUntilDone();
    telemetry::mark(5015);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5016);
    wait_arm_sent();
    score_raise_home(kSkillsDropMs, kSkillsRaiseCm);
    wait_claw_low();
    chassis.moveToPoint(30.57, 26.33, 1600); // claw on yellow pin (24, 24), note: The claw's 6.3 in reach short of the pin, aimed 3 in to the robot's left (+x, -y; 2026-12-04, was (28.45, 28.45)). Timeout 1600 (was 2400): it gets here at 1.3-1.4 s, overshoots ~1.6 in and creeps back; run 110 crept to within LemLib's 1 in at 1.89 s, run 116 stalled at 1.06 in and sat out the 2400 ms.
    telemetry::mark(5017);
    grab_near(30.57, 26.33);
    chassis.moveToPoint(72, 72, 1500, {.forwards = false}); // goal 0, note: Last stop: coasts 100 ms before the goal reset's push (the other goals push straight from the exit). No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(5018);
    aim_score(++goal0_level, kCenter); // L3; drop_at_deadline() opens the claw at 59.98 s if it isn't here yet
    chassis.waitUntil(43.11);
    telemetry::mark(5019);
    chassis.cancelMotion();
    telemetry::mark(5020);
    chassis.moveToPoint(72, 72, 950, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 30%
    telemetry::mark(5021);
    chassis.waitUntilDone();
    telemetry::mark(5022);
    pros::delay(100);
    telemetry::mark(5023);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5024);
    wait_arm_sent();
    score_raise_home(kSkillsDropMs, kSkillsRaiseCm);
}

void run() {
    telemetry::route("skills-full #37339040");
    drop_at_deadline();
    skills_loop_test_start();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_transition();
    skills_loop_test_right_loop(); // goal 2's L5, ending holding the right loader's pin
    // Stops before goal 0 for now (2026-12-04, testing up to the right loop): the ending's slam and two pins.
    // skills_loop_test_ending();
}

}
