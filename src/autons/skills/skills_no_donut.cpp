#include "autons/skills/skills_steps.hpp"
#include "subsystems/side_toggle.hpp"
#include <algorithm>
#include <cmath>

namespace autons::skills::no_donut {

using namespace mech;

void setup() {
    start_at(start_pose());
}

// skills-no-donut, made in PointWeaver.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

// where the auton starts: Crimson's setup() calls start_at(start_pose()) (BRAKE and the pose), so run() doesn't set it
lemlib::Pose start_pose() { return {135, 72, -90}; }

// skills-no-donut/start
void skills_no_donut_start() {
    toggle_start(-100);
    telemetry::mark(1001);
    swing_preload(preload_lift_cm(Goal::Neutral) + kSkillsPreloadRaiseCm);
    chassis.moveToPoint(120.5, 48.8, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: skills-no-donut (2026-12-15): back into goal 1a and score the preload seated: no donut. Aimed 1 in short of the goal's centre along the approach from the start (2026-12-17, the user: it overshot the goal)
    telemetry::mark(1002);
    chassis.waitUntil(5.66);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(120.5, 48.8, 1300, {.forwards = false, .maxSpeed = entry_speed(preload_lift_cm(Goal::Neutral) + kSkillsPreloadRaiseCm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // last 80%
    telemetry::mark(1005);
    slam_preload_after(kNeutralSlamAtMs, kNeutralSlamCm);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1007);
    score(kSkillsSlammedScore);
    chassis.moveToPoint(132, 63.4, 1200); // note: skills-no-donut (2026-12-15): straight off the goal along the heading it backed in on, onto the x = 132 line (the robot can compute this from its live pose); then its back down the line, turning in place as new-new-robot does (backing off while steering clipped goal 1a)
    telemetry::mark(1008);
    chassis.turnToHeading(-90, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1009);
    chassis.moveToPoint(132, 36, 1050, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // note: skills-no-donut (2026-12-15): back down the x = 132 line, steering as it goes (no turn in place)
    telemetry::mark(1010);
    chassis.moveToPoint(110, 18, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 1, .earlyExitRange = 1}); // note: skills-no-donut (2026-12-15): back through the flower at (120, 24) without stopping at (132, 36); ends within 1 in (2026-12-17: it ran its 1.5 s timeout every run)
    telemetry::mark(1011);
    home_when_below_y(kHomeBelowY);
    chassis.turnToHeading(0, 650, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1012);
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.moveToPose(135.3, 14.5, 0, 950); // claw on red left loader (141.6, 13.75; every left-loader spot 1 in lower, the user 2026-12-17: it was 14.75), biased 1.75 in +y to enter it (the user, 2026-12-17; 15.75, then 16.5, now 1 in lower with the loader), note: skills-no-donut (2026-12-15): into the left loader, square, after turning to face it at (110, 17)
    telemetry::mark(1013);
    chassis.waitUntilDone();
    telemetry::mark(1014);
    chassis.pushUntilStopped(true, 45, 550);
    telemetry::mark(1015);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(1016);
}

// skills-no-donut/left loop
void skills_no_donut_left_loop(int level, std::uint32_t lift_delay_ms,
                               double grab_lift_cm = config::elevator::kRestLiftCm) {
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = kLoaderExitSpeed, .minSpeed = 1, .earlyExitRange = 19.2}); // goal 1, exits 12 in short of the stack (seated 7.17 in from the centre; was 10) into the slow move (the user, 2026-12-17). Note: Slowdown 0.5 at 30/127 (was 0.4 at 40): in runs 149/150 the robot reached goal 1a ~1.3 s after leaving the loader at 13-19 in/s with the arm still swinging, and wobbled (the user: "we hit the goal a bit too fast"); this arrives ~0.4 s later and gentler, after the arm has settled. Timeout 1600 (was 1200) so the slower slow part (~1.2 s) isn't cut short. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(2001);
    aim_score_after(level, Goal::Neutral, loop_aim_ms(level, Goal::Neutral), true);
    telemetry::mark(2002);
    telemetry::mark(2003);
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = 35, .minSpeed = 1, .earlyExitRange = level == 2 ? kGoal1L2ExitIn : kGoalBackInExitIn}); // the last 12 in into the stack at 35 (the user, 2026-12-17; was 10 in at 45; was min(kLoaderExitSpeed, entry_speed) from 18.76 in in)
    telemetry::mark(2004);
    finish_held_aim(level, Goal::Neutral);
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(2006);
    if (level == 3) {
        // Goal 1's L3 (lift 1.91 cm, arm 222) slams down onto the stack once the arm is there, then scores (the user,
        // 2026-12-17). The arm first, so its two-move swing isn't left waiting at vertical for the lift.
        wait_until(arrived, 1000);
        slam_preload();
    }
    if (level == 4) {
        // Goal 1's L4 slams 8 cm down onto the stack once the arm is there, then scores: the 200 ms drop, then the lift
        // up to its usual raise (11 cm over the score height) with 250 ms for it before the arm heads home (the user,
        // 2026-12-17).
        wait_until(arrived, 1000);
        lift_to(elevator::target().lift_cm - 8.0);
        wait_until(lift_arrived, 400);
        Score slammed = kSkillsLoopScore;
        slammed.raise_cm += 8.0;
        slammed.raise_wait_ms = 250;
        score(slammed);
    } else {
        score(kSkillsLoopScore);
    }
    chassis.moveToPoint(125.9, 14.25, 1400, {.minSpeed = 1, .earlyExitRange = 1.5}); // note: aimed at y 15.25, 1 in lower with the left loader (the user, 2026-12-17; was 16.25). Aimed at y 16.25 (2026-12-17, the user: it overshot leaving goal 1; it came to rest at y 13.5-14.1 aiming at 15, runs 543-548), so it rests near 15. Ends within 1.5 in, then the 150 ms settle so it is at rest before the turn (2026-12-17: stopping fully, it coasted ~1.2 in past, never met LemLib's exit and sat ~0.35 s to the 1.4 s timeout every loop, run 547; ending 2.5 in early before, loop 3 of run 541 rolled into the turn and hit the loader at 6 deg); turn timeout 700 (was 350: in run 540 it cut a slow-starting turn at 13 deg while still spinning, and the grab came in at 8.6 deg). y 14 (was 13, 2026-12-04): it settled 0.6-0.7 in past in run 170.
    telemetry::mark(2007);
    chassis.waitUntilDone();
    telemetry::mark(2008);
    wait_claw_low();
    lift_to(grab_lift_cm);
    pros::delay(150);
    telemetry::mark(2009);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(2010);
    chassis.moveToPose(135.3, 12.75, 0, 650); // claw on red left loader (141.6, 13.75; 1 in lower, the user 2026-12-17: it was 14.75), note: Loader drive cut at 650 ms, about 5 in out (runs 31/34: 5 in out at 0.59-0.60 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
    telemetry::mark(2011);
    chassis.waitUntilDone();
    telemetry::mark(2012);
    chassis.pushUntilStopped(true, 45, 550);
    telemetry::mark(2013);
    pull_off_loader(lift_delay_ms);
    telemetry::mark(2014);
}

// skills-no-donut/transition
void skills_no_donut_transition() {
    chassis.moveToPoint(128.5, 13, 900, {.forwards = false});
    telemetry::mark(3001);
    chassis.turnToHeading(65, 800, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3002);
    chassis.moveToPoint(131.25, 28, 750, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // note: x 131.25 (was 130.5; the user, 2026-12-17: its back corner clipped goal 1 at ~2.8 g in run 552, passing at x 130.2). In the ghost this splits the gap between goal 1 (~0.7 in) and wall pin 4 and its cups at x 141.8 (~0.8 in); 131.75 left them 0.3-0.5 in
    telemetry::mark(3003);
    chassis.moveToPoint(129.5, 77, 1550, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    telemetry::mark(3004);
    swing_preload(kPreloadLiftCm + kSkillsPreloadRaiseCm);
    chassis.moveToPoint(115, 96, 350, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11.5}); // red goal 2, note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: back into red goal 2 (aimed 5 in off the wall) and score the loader pin seated: no donut
    telemetry::mark(3005);
    chassis.waitUntil(5.26);
    telemetry::mark(3006);
    chassis.cancelMotion();
    telemetry::mark(3007);
    chassis.moveToPoint(115, 96, 700, {.forwards = false, .maxSpeed = entry_speed(kPreloadLiftCm + kSkillsPreloadRaiseCm), .minSpeed = 1, .earlyExitRange = 11.5}); // last 78%
    telemetry::mark(3008);
    chassis.waitUntilDone();
    telemetry::mark(3009);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3010);
    wait_until(preload_ready, 800);
    telemetry::mark(3011);
    slam_preload();
    score(Score{.drop_ms = 500, .lower_below_arm_deg = 0.0, .settle_ms = 100, .wait_ready = false}); // note: as kSkillsSlammedScore, but 500 ms after the release before the arm homes and the robot leaves (the user, 2026-12-17: the single pin on the alliance goal waits 0.5 s before leaving; was 200). as kSkillsSlammedScore, but 200 ms after the release before the arm and lift move (the user, 2026-12-17)
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        const float along = (132.0f - at.x) / std::cos(h);
        chassis.moveToPoint(132, at.y - along * std::sin(h), 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.turnToPoint(120, 82, 1000);
    chassis.moveToPoint(120, 82, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveClawTo(95.37, 94.92, [] { return claw_reach() + 3.45f + 5.0f; }, 1500); // note: (96, 96) aimed 1.25 in to the robot's left as it drives in from (120, 82) (the user, 2026-12-17: 0.5 in left, then 0.75 in more). stops with the claw 5 in short, then the slow move (new-new-robot's, the user 2026-12-17); reach +3.45 in, it went 3.45 in too far (the user, 2026-12-17)
    chassis.moveClawTo(95.37, 94.92, [] { return claw_reach() + 3.45f; }, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(config::elevator::kCarryLiftCm); });
    telemetry::mark(3018);
    pros::delay(375);
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 700, {.forwards = false, .minSpeed = 1, .earlyExitRange = 19.2}); // red goal 2, exits 12 in short of the stack into the slow move, as the loops (the user, 2026-12-17)
    aim_score(2, Goal::Alliance, true);
    chassis.moveToPoint(120, 96, 750, {.forwards = false, .maxSpeed = 35, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // note: timeout 750 (the user, 2026-12-17; was 1000). the last 12 in into the stack at 35
    finish_held_aim(2, Goal::Alliance);
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3019);
    score(kSkillsLoopScore); // as goal 1's L2 in the left loop (the user, 2026-12-17; was kSkillsScore)
    drive_straight(9.0f, 800);
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.turnToPoint(105, 108, 1000);
    chassis.moveToPoint(105, 108, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(119.66, 122.37, 600); // note: the second free pin at (120, 122), aimed 0.5 in to the robot's left as it drives in from (105, 108) (the user, 2026-12-17: 0.5 left, 0.75 back right, then 0.75 left again)
    chassis.moveClawTo(119.66, 122.37, [] { return claw_reach() + 4.95f + 5.0f; }, 1500); // note: stops with the claw 5 in short, then the slow move (new-new-robot's, the user 2026-12-17); reach +4.95 in, it went 4.95 in too far (the user, 2026-12-17)
    chassis.moveClawTo(119.66, 122.37, [] { return claw_reach() + 4.95f; }, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(config::elevator::kCarryLiftCm); });
    telemetry::mark(3020);
    pros::delay(375);
    chassis.turnToPoint(120, 96, 700, {.forwards = false}); // note: back at (120, 96) (the user, 2026-12-17). Was aimed at (123, 96), 3 in +x of red goal 2 (the user, 2026-12-17: x too small going back into the goal): after the (120, 120) trip odometry reads ~2.9 in high in x, so backing in at ~240 deg the robot met the goal 2.5-2.8 in to the -x side (runs 549-552). The goal reset still uses (120, 96).
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .minSpeed = 1, .earlyExitRange = 19.2}); // exits 12 in short of the stack into the slow move, as the loops (the user, 2026-12-17)
    aim_score(3, Goal::Alliance);
    chassis.moveToPoint(120, 96, 1000, {.forwards = false, .maxSpeed = 35, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // the last 12 in into the stack at 35
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3021);
    // The gentle approach only, no slam, and 200 ms before the release (the user, 2026-12-17; was kSkillsL3Score). The
    // arm stays at goal 2's low-angle L3 (315).
    Score free_pin_2 = kSkillsLoopScore;
    free_pin_2.settle_ms = 200;
    score(free_pin_2);
    wait_arm_forward();
    drive_straight(4.0f, 600);
    chassis.moveToPoint(118.3, 128.9, 1500, {.minSpeed = 1, .earlyExitRange = 1.5}); // note: y 128.9, 0.5 in lower with the right loader (the user, 2026-12-17; was 129.4)
    telemetry::mark(3029);
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    pros::delay(150);
    chassis.turnToHeading(-20, 900, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPose(135.3, 133, 0, 880); // claw on red right loader (141.6, 133), note: every right-loader spot 0.5 in lower (the user, 2026-12-17; was 133.5)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(3036);
}

// skills-no-donut/right loop
void skills_no_donut_right_loop(int level, double grab_lift_cm = config::elevator::kRestLiftCm) {
    chassis.moveToPoint(120, 96, 1600, {.forwards = false, .maxSpeed = kLoaderExitSpeed, .minSpeed = 1, .earlyExitRange = 19.2}); // red goal 2, exits 12 in short of the stack (was 10) into the slow move, as the left loop (the user, 2026-12-17). Note: Slowdown 0.5 at 30/127 (was 0.4 at 40), timeout 1600, as the left loops (run 152): in run 159 the robot reached goal 2 ~1.1-1.3 s after leaving the loader with the arm still swinging (56 rpm), and the claw opened 810 / 470 ms after the reset (the user: "large delay on the first right-loop pin"); this arrives ~0.4 s later, after the arm has settled. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(4001);
    aim_score_after(level, Goal::Alliance, loop_aim_ms(level, Goal::Alliance), true);
    telemetry::mark(4002);
    telemetry::mark(4003);
    chassis.moveToPoint(120, 96, 1600, {.forwards = false, .maxSpeed = level == 5 ? kL5AllianceSlowSpeed : 35.0f, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // the last 12 in into the stack at 35, as the left loop
    telemetry::mark(4004);
    finish_held_aim(level, Goal::Alliance);
    chassis.waitUntilDone();
    telemetry::mark(4005);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(4006);
    if (level == 4) {
        score(kSkillsSettledScore);
    } else {
        // Slammed 8 cm down once the arm is there, as goal 1's L4 in the left loop (the user, 2026-12-17).
        wait_until(arrived, 1000);
        lift_to(elevator::target().lift_cm - 8.0);
        wait_until(lift_arrived, 400);
        Score slammed = kSkillsLoopScore;
        slammed.raise_cm += 8.0;
        slammed.raise_wait_ms = 250;
        if (level == 6) {
            // The last loop: the lift 20 cm over the score height (28 cm up from the slam) before the arm homes and the
            // robot moves off, about 0.8 s at the lift's ~35 cm/s (the user, 2026-12-17).
            slammed.raise_cm = 8.0 + 20.0;
            slammed.raise_wait_ms = 800;
        }
        score(slammed);
    }
    drive_straight(5.0f, 700, {.minSpeed = 60, .earlyExitRange = 2});
    if (level == 6) {
        return; // the last loop: no reload, run() goes straight to mid from here (the user, 2026-12-17)
    }
    chassis.moveToPoint(118.3, 128.9, 1500, {.minSpeed = 1, .earlyExitRange = 1.5}); // note: y 128.9, 0.5 in lower with the right loader (the user, 2026-12-17; was 129.4). Ends within 1.5 in, then the 150 ms settle before the turn (2026-12-17: stopping fully it sat ~0.3 s at rest each visit, run 547). Aimed at y 129.4 because it coasts ~1 in toward the wall and lands near 130.4, keeping the turn ~3 in off the wall (run 443: 1.8 in past, the corner on the wall)
    telemetry::mark(4007);
    chassis.waitUntilDone();
    telemetry::mark(4008);
    wait_claw_low();
    lift_to(grab_lift_cm);
    telemetry::mark(4009);
    pros::delay(150);
    chassis.turnToHeading(-20, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(4010);
    chassis.moveToPose(135.3, 133, 0, 880); // claw on red right loader (141.6, 133), note: every right-loader spot 0.5 in lower (the user, 2026-12-17; was 133.5)
    telemetry::mark(4011);
    chassis.waitUntilDone();
    telemetry::mark(4012);
    chassis.pushUntilStopped(true, 45, 550);
    telemetry::mark(4013);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(4014);
}

// skills-no-donut/ending
void skills_no_donut_ending() {
    chassis.moveToPoint(128.5, 131, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 0.5});
    telemetry::mark(5001);
    chassis.moveToPoint(108.5, 101, 1900, {.forwards = false, .maxSpeed = 70, .minSpeed = 50, .earlyExitRange = 4});
    telemetry::mark(5002);
    chassis.moveToPoint(108.5, 60.5, 1950, {.forwards = false}); // note: skills-no-donut (2026-12-15): down the x = 108.5 lane; then face west
    telemetry::mark(5003);
    chassis.turnToHeading(180, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(5004);
    chassis.moveToPoint(60, 60, 2250); // note: skills-no-donut (2026-12-15): along the y = 60.5 lane under goal 0, to its lower-left side, on the diagonal (so it backs in square and leaves straight for cup 2)
    telemetry::mark(5005);
    chassis.waitUntilDone();
    swing_slam_after(kSlamSwingDelayMs);
    chassis.moveToPoint(72, 72, 300, {.forwards = false, .maxSpeed = 80}); // goal 0, note: skills-no-donut (2026-12-15): the bottom loader pin onto goal 0 (its bare pin), backed in from the lower-left: no donut
    telemetry::mark(5006);
    chassis.waitUntil(0.85);
    telemetry::mark(5007);
    chassis.cancelMotion();
    telemetry::mark(5008);
    chassis.moveToPoint(72, 72, 900, {.forwards = false, .maxSpeed = entry_speed(preload_lift_cm(Goal::Center)), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // last 95%
    telemetry::mark(5009);
    chassis.waitUntilDone();
    telemetry::mark(5010);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5011);
    wait_until(preload_ready, 800);
    score(kSkillsPreloadScore);
    wait_arm_forward();
    chassis.moveClawTo(48, 48, claw_reach, 1550); // claw on yellow pin (48, 48), note: skills-no-donut (2026-12-15): the claw onto cup 2 (moveClawTo), straight ahead
    telemetry::mark(5012);
    grab_near(48, 48, claw_reach);
    chassis.moveToPoint(72, 72, 750, {.forwards = false, .maxSpeed = 80}); // goal 0
    telemetry::mark(5013);
    aim_score(2, Goal::Center);
    chassis.waitUntil(10.33);
    telemetry::mark(5014);
    chassis.cancelMotion();
    telemetry::mark(5015);
    chassis.moveToPoint(72, 72, 950, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(2, Goal::Center).lift_cm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // last 64%
    telemetry::mark(5016);
    chassis.waitUntilDone();
    telemetry::mark(5017);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5018);
    score(kSkillsPreloadScore);
    wait_arm_forward();
    chassis.moveClawTo(24, 24, claw_reach, 2400); // claw on yellow pin (24, 24), note: skills-no-donut (2026-12-15): the claw onto cup 1 (moveClawTo); its timeout from the ghost (the 148 had 1600 ms for its moveToPoint)
    telemetry::mark(5019);
    grab_near(24, 24, claw_reach);
    chassis.moveToPoint(72, 72, 1550, {.forwards = false}); // goal 0, note: skills-no-donut (2026-12-15): back in, and parked on goal 0
    telemetry::mark(5020);
    aim_score(3, Goal::Center);
    chassis.waitUntil(43.84);
    telemetry::mark(5021);
    chassis.cancelMotion();
    telemetry::mark(5022);
    chassis.moveToPoint(72, 72, 1000, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(3, Goal::Center).lift_cm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // last 30%
    telemetry::mark(5023);
    chassis.waitUntilDone();
    telemetry::mark(5024);
    pros::delay(100);
    telemetry::mark(5025);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5026);
    score(kSkillsCupPin2Score);
}

// skills-no-donut/mid
// The last leg (the user, 2026-12-17): the red right loader's pin onto goal 0 in place of red goal 2's L6 (a goal holds
// 5 in skills, so a 6th pin there would not count), in one back-in from the loader between red goals 2 and 3 (the free
// pins took the (96, 96) and (120, 120) cups). Backed onto goal 0 it is parked, even if the score misses. Route from
// PointWeaver: ~2.5 s of driving and ~0.8 s to the claw opening, so it lands before 60 s if right loop 2 ends by
// ~56.5 s. The pin rides kMidPinRaiseCm (2 in) over the center preload height and is slammed onto the post before the
// claw opens (kSkillsSlammedScore), as red goal 2's preload (the user, 2026-12-17; it scored with kSkillsPreloadScore).
// No goal reset at the end (the user, 2026-12-18): the slow drive ends at kMidSlowMs, the robot backs on at
// kMidPushPower until it stops against goal 0 (kMidPushMaxMs at most), and then keeps driving back at that power to
// the end of the run, through the slam and the score. The slam drops the lift kMidSlamCm, about half way down, not
// to the bottom, and the claw then just lets go, the arm and lift staying put (kSkillsLastPinScore; the user,
// 2026-12-18).
void skills_no_donut_mid() {
    swing_slam_after(kSlamSwingDelayMs, kMidPinRaiseCm);
    chassis.moveToPoint(107.5, 106.5, 1500, {.forwards = false, .maxSpeed = 100, .minSpeed = 60, .earlyExitRange = 4}); // note: midway between red goals 2 and 3: aimed straight at goal 0 from the pull-off pose, the turn off the loader swings it ~2.9 in from goal 3; through here the gaps are 6.3 in each side, for 0.05 s
    telemetry::mark(6001);
    chassis.moveToPoint(68.61, 62.32, 1500, {.forwards = false, .maxSpeed = 100, .minSpeed = 1, .earlyExitRange = 25}); // goal 0, note: aimed at (68.61, 64.32): 4 in below its centre (the user, 2026-12-17: at (72, 72) it came in too high), then 5 in further along the approach (the user, 2026-12-17: it stopped ~2 in short of the goal at 2 in, so 3 more); the reset still uses (72, 72). fast until 25 in from its centre (~18 in short of the seat): braking from 100 to the centre preload's entry speed needs more room than the loops' 70 to 35 in 12 in. 100 as the start's and transition's preload back-ins
    telemetry::mark(6002);
    chassis.moveToPoint(68.61, 62.32, kMidSlowMs, {.forwards = false, .maxSpeed = entry_speed(preload_lift_cm(Goal::Center) + kMidPinRaiseCm), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 0, note: the last ~18 in at the centre preload's entry speed (~55)
    telemetry::mark(6003);
    chassis.pushUntilStopped(false, kMidPushPower, kMidPushMaxMs);
    telemetry::mark(6004);
    chassis.tank(-kMidPushPower, -kMidPushPower, true);
    telemetry::mark(6005);
    wait_until(preload_ready, 800);
    slam_preload(kMidSlamCm);
    score(kSkillsLastPinScore);
}

// The route. Kept uncalled: skills_no_donut_ending() (goal 0 then the (48, 48) and (24, 24) cups onto it) and
// skills_no_donut_right_loop(6) (red goal 2's L6, from Azraelix316's 2026-12-17 commits, in place of mid scoring until
// the user moved that pin to goal 0, skills_no_donut_mid).
void run() {
    telemetry::route("skills-no-donut #577c61b0");
    drop_at_deadline(kSkillsRunMs);
    skills_no_donut_start();
    skills_no_donut_left_loop(2, kLoaderLiftDelayMs);
    skills_no_donut_left_loop(3, kLoaderLiftDelayMs);
    skills_no_donut_left_loop(4, kGoal2PinLiftDelayMs, kLastLoopGrabLiftCm);
    skills_no_donut_transition();
    skills_no_donut_right_loop(4, kLastLoopGrabLiftCm);
    // skills_no_donut_right_loop(5, kLastLoopGrabLiftCm);
    skills_no_donut_mid();
}

}
