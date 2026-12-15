#include "autons/skills_steps.hpp"
#include "config/elevator.hpp"
#include "util/angle.hpp"
#include <cmath>

namespace autons::skills {

using namespace mech;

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
    swing_preload(preload_lift_cm(Goal::Neutral) + kSkillsPreloadRaiseCm);
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to its exit: run 110 with no floor ran to its timeout parked ~7 deg out. Donut 1200 ms (was 900): with the arm scoring during it, run 148 turned only 49 deg/s and timed out 11 deg short, so the re-anchor was skipped (runs 117/146/147 exited in 0.63-0.88 s). Exit 10 (was 6, 2026-12-04, run 170): it exited at -5.4 deg and coasted on to +5.0, so the wall-pin drive started 0.7 in right at +4.5 deg; exiting 10 out lets the coast end near 0. Donut PD kP 40 / kD 240, exit 2, hold 80 (2026-12-04, the user: "both wall donuts are overshooting"), replacing the exit 10 that let it coast in; it runs during the preload score.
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
    telemetry::mark(1008);
    slam_preload(); // forced down onto the post at the lift's down power until it stalls
    score(kSkillsPreloadScore); // on goal 1 where it backed in, no donut (2026-12-13)
    // No wall pin for now (2026-12-15): straight off the goal along the heading it backed in on, no turn, until it is
    // on the x = 132 line; turn its back to (132, 24), the start of the flower line, and back there; then (below) turn
    // its back to the flower and back through it.
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = static_cast<float>(util::deg_to_rad(at.theta)); // facing h points along (cos h, -sin h)
        const float along = (132.0f - at.x) / std::cos(h);
        chassis.moveToPoint(132, at.y - along * std::sin(h), 900); // ~12 in forward off the goal
    }
    chassis.waitUntilDone();
    telemetry::mark(1019);
    chassis.turnToPoint(132, 36, 700, {.forwards = false});
    chassis.moveToPoint(132, 36, 1300, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // ~40 in back
    chassis.waitUntilDone();
    telemetry::mark(1020);
    pros::delay(150);
    telemetry::mark(1021);
    chassis.turnToPoint(110, 15, 850, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1022);
    chassis.moveToPoint(110, 15, 1500, {.forwards = false, .minSpeed = 40}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots. Reached backwards from (134, 36), shoving the flower with the back on the way. y 15 (was 13, 2026-12-04): it ended 2.0-2.3 in past (y 10.7) in run 170.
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
    elevator::close_claw(); // nothing else moves until kLeaveLoaderMs (800 ms) after it starts to leave
    pros::delay(kLoaderGripMs);
    telemetry::mark(1030);
}

// skills-loop-test/left loop
void skills_loop_test_left_loop() {
    chassis.moveToPoint(120, 48, 1600, {.forwards = false}); // goal 1, note: Slowdown 0.5 at 30/127 (was 0.4 at 40): in runs 149/150 the robot reached goal 1a ~1.3 s after leaving the loader at 13-19 in/s with the arm still swinging, and wobbled (the user: "we hit the goal a bit too fast"); this arrives ~0.4 s later and gentler, after the arm has settled. Timeout 1600 (was 1200) so the slower slow part (~1.2 s) isn't cut short. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(2001);
    aim_score_after(++goal1a_level, Goal::Neutral, kLeaveLoaderMs);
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
    elevator::close_claw(); // nothing else moves until kLeaveLoaderMs (800 ms) after it starts to leave
    pros::delay(kLoaderGripMs);
    telemetry::mark(2014);
}

// skills-loop-test/transition
void skills_loop_test_transition() {
    after(kLeaveLoaderMs, [] { lift_to(config::elevator::kSwingCarryLiftCm); }); // the loader pin up to carry once it has left
    chassis.moveToPoint(128.5, 13, 900, {.forwards = false});
    telemetry::mark(3001);
    chassis.turnToHeading(65, 800, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3002);
    chassis.moveToPoint(130.5, 28, 750, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // note: (130.5, 28), was (131, 28) (2026-12-01, run 155: the robot passed the y 40 wall cup 0.01 in away at x 131.7, angled 4 deg, with goal 1a 1.10 in on the other side; a full inch here would leave ~0.1 in to goal 1a). (131, 28), as in runs 28-34, which never touched goal 1a. At (129.5, 28) the robot, running ~1.2 in west of the ghost, struck goal 1a at 44 in/s in run 110 (2.7 g, turned 15 deg) and brushed it in run 35.
    telemetry::mark(3003);
    chassis.moveToPoint(129.5, 77, 1550, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2}); // note: (129.5, 77), another 1 in from the wall (the user, after run 155: its swing into red goal 2 hit the y 88 wall cup at 2.6 g, knocked odometry ~3 in off, and the goal-2 reset was skipped). Was (131.5, 77), then 1 in toward the goals (2026-12-01; the user: it was hitting the wall-pin cups). In the ghost the pass then clears goal 1a by 0.76 in (was 1.09) and the cups at y 40 / 56 / 88 by 0.99 / 0.99 / 2.18 in (were 0.84 / 0.49 / 1.08). The robot has run 0.3-1.2 in toward goal 1a of the ghost (runs 117, 110), so watch for a jolt there. Was (130, 71). Odd spot on purpose: it makes the swing into red goal 2 steeper (line 58.8 deg, was 68.2; in the ghost the robot backs in at ~45 deg instead of ~61). Odometry reads ~3 in low in x by here (goal-2 resets moved x +2.2 to +3.1 in, runs 28-34), so the old line backed in 10-16 deg under-turned and ~2.5 in off-centre, leaning on the back aligner. Put it back if that x drift gets fixed.
    telemetry::mark(3004);
    goal2_level = 1;
    swing_preload(kPreloadLiftCm + kSkillsPreloadRaiseCm);
    chassis.moveToPoint(115, 96, 350, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11.5}); // red goal 2, note: Aim -5 in x (5 in away from the wall; the user, after run 155): drive at (115, 96) while the reset, re-seat and donut stay on the goal. The ghost has goal 2 meeting the robot ~2.5 in off its centreline with it (0.5 without) so watch the seat. Exit 11.5 (not the goal exit 8): with the aim 5 in past the goal the robot touches it ~10.9 in from the aim point, so at 8 the slow part would push on its 2 s timeout (~1.4 s lost); at 11.5 it ends ~0.5 in before the touch and the reset's push seats it, as the match does at goal 1a. Donut timeout 850 as a backstop (it stalled against the goal to 1.2 s when odometry had drifted); the 6 deg donut exit should end it before that. Min inner 25 = the slow speed (run 110: it crept from 8.4 to 7 deg and ran to its timeout). Donut PD kP 40 / kD 240, exit 2, hold 80, 1200 ms (was 850 with exit 6; 2026-12-04, the user: "both wall donuts are overshooting"); it runs during the preload score.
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
    telemetry::mark(3011);
    slam_preload(); // forced down onto the post at the lift's down power until it stalls
    score(kSkillsPreloadScore); // on red goal 2 where it backed in, no donut (2026-12-13)
    // Then (2026-12-15) straight off the goal along the heading it backed in on, no turn, onto the x = 132 line; turn
    // and drive to (120, 82), below goal 2 and closer to the free pin; then the claw onto the yellow pin at (96, 96)
    // (moveClawTo, slowing to 30 within 10 in) with the lift all the way down, grab it, then back onto red goal 2 and score it; the yellow pin at (120, 120) the
    // same way, scored at L3; then the right loader's pin, and the run stops there for now.
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = static_cast<float>(util::deg_to_rad(at.theta)); // facing h points along (cos h, -sin h)
        const float along = (132.0f - at.x) / std::cos(h);
        chassis.moveToPoint(132, at.y - along * std::sin(h), 800); // ~12 in forward off the goal
    }
    chassis.waitUntilDone();
    wait_claw_low();
    elevator::set_lift_power(-127); // forced all the way down for the free pin, until the 5 cm lift after the grab
    chassis.turnToPoint(120, 82, 700);
    chassis.moveToPoint(120, 82, 900, {.minSpeed = 30, .earlyExitRange = 2}); // ~10 in
    chassis.moveClawTo(96, 96, claw_reach, 1500, {.minSpeed = 30, .earlyExitRange = 10.0}); // full speed until the claw is within 10 in
    chassis.moveClawTo(96, 96, claw_reach, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5}); // the rest at 30
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); }); // 5 cm up 175 ms after the grab
    telemetry::mark(3018);
    pros::delay(375); // held at the free pin through the grab (2026-12-15; was 100)

    // Turn its back to red goal 2, back on (slow for the last part), score the free pin, and stop (2026-12-15).
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 700, {.forwards = false});
    aim_score(++goal2_level, Goal::Alliance);
    chassis.waitUntil(7.08);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3019);
    score(goal2_level == 3 ? kSkillsL3Score : kSkillsScore);

    // Yellow pin (120, 120) the same way (2026-12-15): 6 in straight off the goal along the heading it backed in on,
    // the arm home and the lift all the way down, up to (108, 112) clear of the goal, turn to the pin, the claw onto it (full speed until within 10 in, then 30), grab;
    // turn its back to red goal 2, back on and score it at L3.
    {
        const lemlib::Pose at = chassis.getPose();
        chassis.moveToPoint(at.x + 6.0f * std::cos(util::deg_to_rad(at.theta)),
                            at.y - 6.0f * std::sin(util::deg_to_rad(at.theta)), 600);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    elevator::set_lift_power(-127); // forced all the way down for the free pin, until the 5 cm lift after the grab
    // Up the goal's -X side to (108, 112), clear of the goal, before turning onto the pin (straight at it from the goal
    // the robot's side passed ~1.6 in from the goal).
    chassis.turnToPoint(108, 112, 700);
    chassis.moveToPoint(108, 112, 900, {.minSpeed = 30, .earlyExitRange = 2}); // ~16 in
    chassis.turnToPoint(120, 120, 600);
    chassis.moveClawTo(120, 120, claw_reach, 1500, {.minSpeed = 30, .earlyExitRange = 10.0}); // full speed until the claw is within 10 in
    chassis.moveClawTo(120, 120, claw_reach, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5}); // the rest at 30
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); }); // 5 cm up 175 ms after the grab
    telemetry::mark(3020);
    pros::delay(375); // held at the free pin through the grab (2026-12-15; was 100)
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 550, {.forwards = false});
    aim_score(++goal2_level, Goal::Alliance);
    chassis.waitUntil(5.31);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3021);
    score(goal2_level == 3 ? kSkillsL3Score : kSkillsScore); // the third pin on goal 2: L3

    // In front of the red right loader, as the right loops end: to (124, 131.5), lift to the loader height, face the
    // wall, in to the loader, push, grab; the run stops there for now, ready to cycle.
    chassis.moveToPoint(124, 131.5, 1350, {.minSpeed = 1, .earlyExitRange = 2.5});
    telemetry::mark(3029);
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    pros::delay(150);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPose(135.3, 132.5, 0, 750); // claw on red right loader (141.6, 132.5)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 350);
    elevator::close_claw(); // nothing else moves until kLeaveLoaderMs (800 ms) after it starts to leave
    pros::delay(kLoaderGripMs);
    telemetry::mark(3036);
}

// skills-loop-test/right loop
void skills_loop_test_right_loop() {
    chassis.moveToPoint(120, 96, 1600, {.forwards = false}); // red goal 2, note: Slowdown 0.5 at 30/127 (was 0.4 at 40), timeout 1600, as the left loops (run 152): in run 159 the robot reached goal 2 ~1.1-1.3 s after leaving the loader with the arm still swinging (56 rpm), and the claw opened 810 / 470 ms after the reset (the user: "large delay on the first right-loop pin"); this arrives ~0.4 s later, after the arm has settled. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(4001);
    aim_score_after(++goal2_level, Goal::Alliance, kLeaveLoaderMs);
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
    elevator::close_claw(); // nothing else moves until kLeaveLoaderMs (800 ms) after it starts to leave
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
    chassis.moveToPoint(72, 69, 850, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 10}); // goal 0, note: Donut timeout 300: it ran to 500 when the slow part hit the goal early; the 6 deg donut exit ends it sooner when it's on time. Min inner 25, donut 350 ms. Exit 10 (not the robot-wide 8): goal 0 is touched 1.5-2.8 in early (runs 32/34/35/110; run 110 sat at 8.0-8.3 in for 0.25 s), so the slow part ends before the touch and the reset's push seats it, as the match does at goal 1a. Aim -5 in Y (2026-12-04, the user: "Y was way too high. decrease by 5 inches"): in runs 170 and 171 the robot met goal 0 off-centre and turned 12-16 deg CCW on the reset push (the goal on its right); run 170 reset by (-1.92, +2.59), so the real robot was ~2.6 in higher in Y (3.2 in to its left) than odometry. If it now lands low, try -3. Donut 800 ms, exit 3 (were 350 and 6; 2026-12-04): it runs during the score, and in run 173 it timed out still turning at ~50 deg/s, 6.5 deg short of -45. Aim -3 in Y (was -5; 2026-12-04, run 182, the user: "up 2 inches"; the reset push turned the robot ~10 deg CW, so it met the goal low). Donut PD kP 40 / kD 240, exit 2, hold 80, 1000 ms (2026-12-04): with exit 3 it reached its exit at ~80 deg/s and coasted to -48.5 (run 182); in run 175 it crawled at ~18 deg/s and timed out at -24. The PD (bench setting E) ends within ~0.6 deg; it runs during the score, so the time is free.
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
    chassis.donut(-45, 1000, {.forwards = false, .earlyExitRange = 2, .kP = 40, .kD = 240, .exitHold = 80}); // facing point 5
    telemetry::mark(5013);
    slam_preload(); // forced down onto the post at the lift's down power until it stalls
    score(kSkillsPreloadScore);
    // Done (2026-12-13): the pin at (96, 96) now scores on red goal 2 in the transition, so the ending stops at the
    // preload on goal 0.
}

void run() {
    telemetry::route("skills-full #b3e5b8fb");
    drop_at_deadline(kSkillsRunMs);
    skills_loop_test_start();
    // Test (2026-12-15): the start without the wall pin, the three left loops (each a loader pin onto goal 1, back to the
    // left loader for another), then straight into the transition: the preload onto red goal 2, off the goal
    // to x = 132, to (120, 82), the claw onto the yellow pin at (96, 96), and stop there.
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_transition();
    // skills_loop_test_right_loop(); // red goal 2's 6th pin: skills_pose() has levels up to 5, so this one aims at L5's pose
    // skills_loop_test_ending();     // the loader pin onto goal 0 (the center), and done
}


// Lift test (2026-12-15): Up / Down on the controller spin the lift motor open-loop at 20% (25/127), nothing held
// stops it; the controller shows the lift motor's degrees from its zero. Runs until the program stops.
void run_lift_test() {
    telemetry::route("lifttest");
    std::uint32_t next_print = 0;
    while (true) {
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            elevator::set_lift_power(25);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            elevator::set_lift_power(-25);
        } else {
            elevator::set_lift_power(0);
        }
        if (pros::millis() >= next_print) {
            next_print = pros::millis() + 100;
            controller.print(0, 0, "LIFT %7.1f deg   ", elevator::pose().lift_cm * 360.0 * config::elevator::kLiftMotorTurnsPerCm);
        }
        pros::delay(10);
    }
}
}
