#include "autons/routine.hpp"
#include "pros/rtos.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/elevator/extension.hpp"
#include "subsystems/side_toggle.hpp"
#include <cmath>
#include <cstdint>

namespace autons::skills {

// Mechanisms in the match auton's style (src/autons/match/default_match.cpp, Zach's): aim while backing onto a goal,
// score during the donut (wait until the arm is still, drop, home with the lift held up until the arm is in front),
// wait only until the claw is low before the next pickup, lower and grab while driving onto free pins, grab and carry
// at wall pins and loaders. Stacks: neutral goal (120, 48) L1-L5, red goal 2 (120, 96) L1-L5, centre goal L1-L4.
namespace {

constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;
constexpr std::uint32_t kDropMs = 150;
constexpr double kLowerLiftBelowArmDeg = 180.0;
constexpr std::uint32_t kLowerLiftMaxMs = 1500;
constexpr float kGrabWithinIn = 1.0f;
constexpr int kNeutral = 1;
constexpr int kCenter = 2;
constexpr double kWallPinArmDeg = 29.0;
constexpr double kStillRpm = 10.0;
constexpr double kClawLowDeg = 45.0;
constexpr float kLowerWithinIn = 6.0f;
constexpr std::uint32_t kGripMs = 150;
// Loader loads: where the claw goes (the old robot targets (135.3, y) plus the claw's 6.3 in at home).
constexpr float kLoaderClawX = 141.6f;
constexpr float kLeftLoaderY = 15.75f;
constexpr float kRightLoaderY = 135.0f;
// Zach's preload (default_match.cpp), raised one goal tier: the first pin goes on the neutral goal, not an alliance one.
constexpr std::uint32_t kPreloadDropMs = 400;
constexpr double kPreloadHoverDeg = 25.0;
constexpr double kPreloadArmDeg = 315.0 + subsystems::elevator::constants::kArmSlackAdjustmentDeg;
constexpr double kPreloadLiftCm = 7.5 + kNeutral * subsystems::elevator::constants::kGoalTierStepCm; // 14.5
constexpr double kPreloadSlamCm = kNeutral * subsystems::elevator::constants::kGoalTierStepCm; // 0 + 7 on a neutral goal
constexpr double kArmLowDeg = 60.0;
constexpr std::uint32_t kClawLowMaxMs = 1200;
constexpr double kLiftStillCm = 0.1;
constexpr std::uint32_t kLiftStillMs = 100;

bool lift_arrived() {
    return std::fabs(macros::pose_now().lift_cm - macros::target_now().lift_cm) < kArriveLiftCm;
}

bool arrived() {
    return lift_arrived() && std::fabs(macros::pose_now().arm_deg - macros::target_now().arm_deg) < kArriveArmDeg;
}

bool arrived_still() {
    const double rpm = arm_pivot_motor.get_actual_velocity();
    return arrived() && (!std::isfinite(rpm) || std::fabs(rpm) < kStillRpm);
}

template <typename Done> void wait_until(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    while (!done() && pros::millis() - start < timeout_ms) {
        pros::delay(10);
    }
}

void lift_to(double cm) {
    subsystems::elevator::extension::set_target(subsystems::elevator::constants::extension_cm_to_motor_deg(cm));
}

void carry_after_grip() {
    pros::Task task([] {
        pros::delay(kGripMs);
        const double carry = subsystems::elevator::constants::kAutonCarryLiftCm;
        if (claw::is_closed() && macros::pose_now().arm_deg < kArmLowDeg && macros::target_now().lift_cm < carry) {
            lift_to(carry);
        }
    });
}

void grab_now() {
    claw::grab();
    carry_after_grip();
}

// The claw's release point ahead of the robot's centre right now (in), from the arm's actual angle, for moveClawTo.
float claw_offset() {
    return static_cast<float>(macros::claw_offset_in(macros::pose_now()));
}

bool preload_ready() {
    const double rpm = arm_pivot_motor.get_actual_velocity();
    return lift_arrived() && subsystems::elevator::arm_pivot::on_back_stop() &&
           (!std::isfinite(rpm) || std::fabs(rpm) < kStillRpm);
}

macros::Pose preload_hover() {
    return {kPreloadLiftCm, kPreloadArmDeg - kPreloadHoverDeg};
}

// Zach's score_preload: the lift slams down (to the neutral tier here, his 0 on an alliance goal) with the chain bar on
// its back stop, then the drop.
void score_preload() {
    lift_to(kPreloadSlamCm);
    wait_until(preload_ready, 1500);
    claw::release();
    pros::delay(kPreloadDropMs);
    macros::home_async();
}

void wait_arrived(std::uint32_t timeout_ms) {
    wait_until(arrived, timeout_ms);
}

void wait_claw_low() {
    const std::uint32_t start = pros::millis();
    double still_lift = macros::pose_now().lift_cm;
    std::uint32_t still_since = start;
    while (true) {
        const std::uint32_t now = pros::millis();
        const macros::Pose pose = macros::pose_now();
        if (std::fabs(pose.lift_cm - still_lift) >= kLiftStillCm) {
            still_lift = pose.lift_cm;
            still_since = now;
        }
        const bool lift_done = lift_arrived() || now - still_since >= kLiftStillMs;
        if ((pose.arm_deg < kClawLowDeg && lift_done) || now - start >= kClawLowMaxMs) {
            return;
        }
        pros::delay(10);
    }
}

void home_then_lower() {
    const double held = macros::target_now().lift_cm;
    macros::home_async();
    lift_to(held);
    pros::Task task([held] {
        const std::uint32_t start = pros::millis();
        while (macros::pose_now().arm_deg >= kLowerLiftBelowArmDeg && pros::millis() - start < kLowerLiftMaxMs) {
            pros::delay(10);
        }
        if (std::fabs(macros::target_now().lift_cm - held) < 0.01) {
            lift_to(0.0);
        }
    });
}

void score(std::uint32_t drop_ms = kDropMs) {
    wait_until(arrived_still, 1500);
    claw::release();
    pros::delay(drop_ms);
    home_then_lower();
}

void grab_near(float x, float y) {
    bool lowered = false;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float distance = std::hypot(pose.x - x, pose.y - y);
        if (!lowered && distance <= kLowerWithinIn) {
            lift_to(0.0);
            lowered = true;
        }
        if (distance <= kGrabWithinIn) {
            break;
        }
        pros::delay(10);
    }
    if (!lowered) {
        lift_to(0.0);
        wait_until(lift_arrived, 300);
    }
    grab_now();
}

void raise_for_wall_pin() {
    namespace constants = subsystems::elevator::constants;
    subsystems::elevator::arm_pivot::move_to(
        constants::arm_deg_to_motor_deg(kWallPinArmDeg + constants::kArmSlackAdjustmentDeg));
}

void grab_wait() {
    claw::grab();
    pros::delay(kGripMs);
    const double carry = subsystems::elevator::constants::kAutonCarryLiftCm;
    if (macros::target_now().lift_cm < carry) {
        lift_to(carry);
    }
}

void release_when_arrived() {
    wait_until(arrived_still, 1500);
    claw::release();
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
    grab_now(); // the preload
    pros::delay(1000);
    telemetry::mark(1001);
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 115}); // preload: 15 faster than 100 // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to the 6 deg exit: run 110 with no floor ran to its timeout parked ~7 deg out.
    macros::aim(preload_hover()); // Zach's preload hover, at neutral height
    telemetry::mark(1002);
    chassis.waitUntil(5.66);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(120, 48, 1300, {.forwards = false, .maxSpeed = 55, .minSpeed = 1, .earlyExitRange = 8}); // 15 faster than 40 // last 80%
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    macros::aim_back_stop(kPreloadLiftCm);
    wait_until(preload_ready, 800);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1007);
    chassis.donut(0, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    score_preload();
    wait_claw_low();
    raise_for_wall_pin();
    telemetry::mark(1008);
    chassis.moveToPoint(135.5, 49, 700, {.minSpeed = 100, .earlyExitRange = 0.5}); // claw on wall pin (141.8, 48): into the wall at 100, aimed 1 in left like Zach's
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 100, 400); // Zach's: push on at 100 until it stops against the wall
    grab_wait(); // wall pin (141.8, 48)
    telemetry::mark(1012);
    chassis.moveToPoint(120, 48, 400, {.forwards = false, .maxSpeed = 100});
    macros::aim(macros::stage(2, kNeutral));
    telemetry::mark(1013);
    chassis.waitUntil(0.78);
    telemetry::mark(1014);
    chassis.cancelMotion();
    telemetry::mark(1015);
    chassis.moveToPoint(120, 48, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 95%
    telemetry::mark(1016);
    chassis.waitUntilDone();
    telemetry::mark(1017);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    wait_arrived(800);
    telemetry::mark(1018);
    chassis.donut(55, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    score();
    wait_claw_low();
    telemetry::mark(1019);
    chassis.moveToPoint(120, 24, 1450, {.minSpeed = 1, .earlyExitRange = 2.5}); // out of the donut to (120, 24), then square up for the left loader // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(1020);
    chassis.waitUntilDone();
    telemetry::mark(1021);
    pros::delay(150);
    telemetry::mark(1022);
    chassis.turnToHeading(0, 1050, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1023);
    chassis.moveClawTo(kLoaderClawX, kLeftLoaderY, claw_offset, 800); // claw onto the left loader // claw on red left loader (141.6, 12.8), note: Loader drive cut at 800 ms, about 5 in out (runs 31/34: 5 in out at 0.74-0.77 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. The 0.2 slowdown is gone: the push makes the gentle contact now.
    telemetry::mark(1024);
    chassis.waitUntilDone();
    telemetry::mark(1025);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(1026);
    grab_wait(); // left loader
    telemetry::mark(1027);
}

// skills-loop-test/left loop
void skills_loop_test_left_loop(int pass) {
    chassis.moveToPoint(120, 48, 1200, {.forwards = false, .maxSpeed = 100}); // max 100 onto the neutral goal like Zach's (tips back with the lift up)
    pros::delay(200); // off the loader before the claw moves, so it doesn't hit the loader
    macros::aim(macros::stage(3 + pass, kNeutral));
    telemetry::mark(2001);
    chassis.waitUntil(23.06);
    telemetry::mark(2002);
    chassis.cancelMotion();
    telemetry::mark(2003);
    chassis.moveToPoint(120, 48, 1200, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 40%
    telemetry::mark(2004);
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(2006);
    score();
    wait_claw_low();
    telemetry::mark(2007);
    chassis.moveToPoint(125.9, 13, 1150, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle; turn timeout 350 (it always stopped ~2 deg short and ran to its timeout; the loader drive squares it).
    telemetry::mark(2008);
    chassis.waitUntilDone();
    telemetry::mark(2009);
    pros::delay(150);
    telemetry::mark(2010);
    chassis.turnToHeading(0, 350, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(2011);
    chassis.moveClawTo(kLoaderClawX, kLeftLoaderY, claw_offset, 650); // claw onto the left loader // claw on red left loader (141.6, 12.8), note: Loader drive cut at 650 ms, about 5 in out (runs 31/34: 5 in out at 0.59-0.60 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout.
    telemetry::mark(2012);
    chassis.waitUntilDone();
    telemetry::mark(2013);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(2014);
    grab_wait(); // left loader
    telemetry::mark(2015);
}

// skills-loop-test/transition
void skills_loop_test_transition() {
    chassis.moveToPoint(128.5, 13, 900, {.forwards = false});
    telemetry::mark(3001);
    chassis.turnToHeading(65, 800, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3002);
    chassis.moveToPoint(131, 28, 800, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // note: (131, 28), as in runs 28-34, which never touched goal 1a. At (129.5, 28) the robot, running ~1.2 in west of the ghost, struck goal 1a at 44 in/s in run 110 (2.7 g, turned 15 deg) and brushed it in run 35.
    telemetry::mark(3003);
    chassis.moveToPoint(131.5, 77, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2}); // note: Was (130, 71). Odd spot on purpose: it makes the swing into red goal 2 steeper (line 58.8 deg, was 68.2; in the ghost the robot backs in at ~45 deg instead of ~61). Odometry reads ~3 in low in x by here (goal-2 resets moved x +2.2 to +3.1 in, runs 28-34), so the old line backed in 10-16 deg under-turned and ~2.5 in off-centre, leaning on the back aligner. Put it back if that x drift gets fixed.
    telemetry::mark(3004);
    chassis.moveToPoint(120, 96, 300, {.forwards = false, .maxSpeed = 100}); // red goal 2, note: Donut timeout 850 as a backstop (it stalled against the goal to 1.2 s when odometry had drifted); the 6 deg donut exit should end it before that. Min inner 25 = the slow speed (run 110: it crept from 8.4 to 7 deg and ran to its timeout).
    macros::aim(macros::stage(1));
    telemetry::mark(3005);
    chassis.waitUntil(4.89);
    telemetry::mark(3006);
    chassis.cancelMotion();
    telemetry::mark(3007);
    chassis.moveToPoint(120, 96, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 78%
    telemetry::mark(3008);
    chassis.waitUntilDone();
    telemetry::mark(3009);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    wait_arrived(800);
    telemetry::mark(3010);
    chassis.donut(0, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    score();
    wait_claw_low();
    raise_for_wall_pin();
    telemetry::mark(3011);
    chassis.moveToPoint(135.5, 97, 700, {.minSpeed = 100, .earlyExitRange = 0.5}); // claw on wall pin (141.8, 96): into the wall at 100, aimed 1 in left like Zach's
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 100, 400); // Zach's: push on at 100 until it stops against the wall
    grab_wait(); // wall pin (141.8, 96)
    telemetry::mark(3012);
    chassis.moveToPoint(120, 96, 550, {.forwards = false}); // red goal 2, note: Min inner 25 = the slow speed, so it holds the full split to the 6 deg exit (run 110: all six skills donuts ran to their timeouts, parked 6.6-7 deg out). Donut 1450 ms (was 1200: at 127/25 it needs ~1.35 s to reach 6 deg; run 110 ended 14 deg short and skipped its re-anchor).
    macros::aim(macros::stage(2));
    telemetry::mark(3013);
    chassis.waitUntil(2.17);
    telemetry::mark(3014);
    chassis.cancelMotion();
    telemetry::mark(3015);
    chassis.moveToPoint(120, 96, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 86%
    telemetry::mark(3016);
    chassis.waitUntilDone();
    telemetry::mark(3017);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    wait_arrived(800);
    telemetry::mark(3018);
    chassis.donut(-90, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    score();
    wait_claw_low();
    telemetry::mark(3019);
    chassis.moveToPoint(119, 113.7, 950, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on cup pin (120, 120), aimed 1 in to the robot's left like Zach's
    grab_near(119, 113.7); // cup pin (120, 120)
    chassis.waitUntilDone();
    pros::delay(100); // Zach's: let the claw bite before the arm whips back
    telemetry::mark(3020);
    chassis.moveToPoint(120, 96, 700, {.forwards = false}); // full speed like Zach's third-pin back-in
    macros::aim(macros::stage(3));
    telemetry::mark(3021);
    chassis.waitUntil(4.6);
    telemetry::mark(3022);
    chassis.cancelMotion();
    telemetry::mark(3023);
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 74%
    telemetry::mark(3024);
    chassis.waitUntilDone();
    telemetry::mark(3025);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(3026);
    score();
    wait_claw_low();
    telemetry::mark(3027);
    chassis.moveToPoint(124, 131, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(3028);
    chassis.waitUntilDone();
    telemetry::mark(3029);
    pros::delay(150);
    telemetry::mark(3030);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3031);
    chassis.moveClawTo(kLoaderClawX, kRightLoaderY, claw_offset, 750); // claw onto the right loader // claw on red right loader (141.6, 132), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout.
    telemetry::mark(3032);
    chassis.waitUntilDone();
    telemetry::mark(3033);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(3034);
    grab_wait(); // right loader
    telemetry::mark(3035);
}

// skills-loop-test/right loop
void skills_loop_test_right_loop(int pass) {
    chassis.moveToPoint(120, 96, 1050, {.forwards = false}); // red goal 2
    pros::delay(200); // off the loader before the claw moves, so it doesn't hit the loader
    macros::aim(macros::stage(4 + pass));
    telemetry::mark(4001);
    chassis.waitUntil(23.47);
    telemetry::mark(4002);
    chassis.cancelMotion();
    telemetry::mark(4003);
    chassis.moveToPoint(120, 96, 750, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 40%
    telemetry::mark(4004);
    chassis.waitUntilDone();
    telemetry::mark(4005);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(4006);
    score();
    wait_claw_low();
    telemetry::mark(4007);
    chassis.moveToPoint(124, 131, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle.
    telemetry::mark(4008);
    chassis.waitUntilDone();
    telemetry::mark(4009);
    pros::delay(150);
    telemetry::mark(4010);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(4011);
    chassis.moveClawTo(kLoaderClawX, kRightLoaderY, claw_offset, 750); // claw onto the right loader // claw on red right loader (141.6, 132), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70-0.71 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout.
    telemetry::mark(4012);
    chassis.waitUntilDone();
    telemetry::mark(4013);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(4014);
    grab_wait(); // right loader
    telemetry::mark(4015);
}

// skills-loop-test/ending
void skills_loop_test_ending() {
    chassis.moveToPoint(128.5, 131, 800, {.forwards = false, .maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 0.5});
    telemetry::mark(5001);
    chassis.moveToPoint(109, 101, 1700, {.forwards = false, .maxSpeed = 58, .minSpeed = 50, .earlyExitRange = 7});
    telemetry::mark(5002);
    chassis.moveToPoint(105.71, 88.66, 1300, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(5003);
    chassis.waitUntilDone();
    telemetry::mark(5004);
    pros::delay(150);
    telemetry::mark(5005);
    chassis.turnToHeading(-26.3, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(5006);
    chassis.moveToPoint(72, 72, 850, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 10}); // goal 0, note: Donut timeout 300: it ran to 500 when the slow part hit the goal early; the 6 deg donut exit ends it sooner when it's on time. Min inner 25, donut 350 ms. Exit 10 (not the robot-wide 8): goal 0 is touched 1.5-2.8 in early (runs 32/34/35/110; run 110 sat at 8.0-8.3 in for 0.25 s), so the slow part ends before the touch and the reset's push seats it, as the match does at goal 1a.
    macros::aim(macros::stage(1, kCenter));
    telemetry::mark(5007);
    chassis.waitUntil(13.16);
    telemetry::mark(5008);
    chassis.cancelMotion();
    telemetry::mark(5009);
    chassis.moveToPoint(72, 72, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 10}); // last 65%
    telemetry::mark(5010);
    chassis.waitUntilDone();
    telemetry::mark(5011);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17, .holdPower = 40});
    wait_arrived(800);
    telemetry::mark(5012);
    chassis.donut(-45, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    score();
    wait_claw_low();
    telemetry::mark(5013);
    chassis.moveToPoint(90.84, 92.26, 1150, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on pin (96, 96), aimed 1 in to the robot's left
    grab_near(90.84, 92.26); // pin (96, 96)
    chassis.waitUntilDone();
    telemetry::mark(5014);
    chassis.turnToPoint(72, 72, 150, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3}); // facing point 6
    telemetry::mark(5015);
    chassis.moveToPoint(72, 72, 650, {.forwards = false, .maxSpeed = 80}); // goal 0, note: Min inner 25 = the slow speed (run 110: parked 6.6 deg out from 2.34 s and ran to its 2400 ms timeout).
    macros::aim(macros::stage(2, kCenter));
    telemetry::mark(5016);
    chassis.waitUntil(8.29);
    telemetry::mark(5017);
    chassis.cancelMotion();
    telemetry::mark(5018);
    chassis.moveToPoint(72, 72, 1050, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 70%
    telemetry::mark(5019);
    chassis.waitUntilDone();
    telemetry::mark(5020);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17, .holdPower = 40});
    wait_arrived(800);
    telemetry::mark(5021);
    chassis.donut(135, 2400, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    score();
    wait_claw_low();
    telemetry::mark(5022);
    chassis.moveToPoint(53.16, 51.74, 1500, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on pin (48, 48), aimed 1 in to the robot's left
    grab_near(53.16, 51.74); // pin (48, 48)
    chassis.waitUntilDone();
    telemetry::mark(5023);
    chassis.moveToPoint(72, 72, 700, {.forwards = false, .maxSpeed = 80}); // goal 0
    macros::aim(macros::stage(3, kCenter));
    telemetry::mark(5024);
    chassis.waitUntil(9.95);
    telemetry::mark(5025);
    chassis.cancelMotion();
    telemetry::mark(5026);
    chassis.moveToPoint(72, 72, 900, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 64%
    telemetry::mark(5027);
    chassis.waitUntilDone();
    telemetry::mark(5028);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17, .holdPower = 40});
    score();
    wait_claw_low();
    telemetry::mark(5029);
    telemetry::mark(5030);
    chassis.moveToPoint(29.16, 27.74, 1600, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on pin (24, 24), aimed 1 in to the robot's left like Zach's pins
    grab_near(29.16, 27.74); // pin (24, 24)
    chassis.waitUntilDone();
    telemetry::mark(5031);
    chassis.moveToPoint(72, 72, 1550, {.forwards = false}); // goal 0, note: Last stop: coasts 100 ms before the goal reset's push (the other goals push straight from the exit).
    macros::aim(macros::stage(4, kCenter));
    telemetry::mark(5032);
    chassis.waitUntil(43.11);
    telemetry::mark(5033);
    chassis.cancelMotion();
    telemetry::mark(5034);
    chassis.moveToPoint(72, 72, 950, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 30%
    telemetry::mark(5035);
    chassis.waitUntilDone();
    telemetry::mark(5036);
    pros::delay(100);
    telemetry::mark(5037);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5038);
    release_when_arrived();
    pros::delay(250);
    telemetry::mark(5039);
}

void run() {
    telemetry::route("skills-full #e34d1fa9");
    skills_loop_test_start();
    skills_loop_test_left_loop(0);
    skills_loop_test_left_loop(1);
    skills_loop_test_left_loop(2);
    skills_loop_test_transition();
    skills_loop_test_right_loop(0);
    skills_loop_test_right_loop(1);
    skills_loop_test_ending();
}

}
