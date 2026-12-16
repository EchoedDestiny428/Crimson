#include "autons/skills/skills_steps.hpp"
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
    grab_now();
    flick_side_toggles();
    pros::delay(800);
    telemetry::mark(1001);
    swing_preload(preload_lift_cm(Goal::Neutral) + kSkillsPreloadRaiseCm); // hover back up 3 cm (2026-12-16; was 3 cm lower)
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: skills-no-donut (2026-12-15): back into goal 1a and score the preload seated: no donut
    telemetry::mark(1002);
    chassis.waitUntil(5.66);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(120, 48, 1300, {.forwards = false, .maxSpeed = entry_speed(preload_lift_cm(Goal::Neutral) + kSkillsPreloadRaiseCm), .minSpeed = 1, .earlyExitRange = 8}); // last 80%
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1007);
    wait_until(preload_ready, 800);
    slam_preload(50); // counts as down after 50 ms still (2026-12-16; was 100)
    score(kSkillsSlammedScore);
    chassis.moveToPoint(132, 63.4, 1200); // note: skills-no-donut (2026-12-15): straight off the goal along the heading it backed in on, onto the x = 132 line (the robot can compute this from its live pose); then its back down the line, turning in place as new-new-robot does (backing off while steering clipped goal 1a)
    telemetry::mark(1008);
    chassis.turnToHeading(-90, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1009);
    chassis.moveToPoint(132, 36, 1050, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // note: skills-no-donut (2026-12-15): back down the x = 132 line, steering as it goes (no turn in place)
    telemetry::mark(1010);
    chassis.moveToPoint(110, 14.5, 1500, {.forwards = false, .maxSpeed = 80}); // y 14.5 (2026-12-16; was 17), note: skills-no-donut (2026-12-15): back through the flower at (120, 24) without stopping at (132, 36)
    telemetry::mark(1011);
    home_when_below_y(kHomeBelowY);
    chassis.turnToHeading(0, 650, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1012);
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    chassis.moveToPose(135.5, 14.5, 0, 950); // claw on red left loader (141.6, 14.75), x 135.5 like the loops (2026-12-16; was 134.5), y 14.5 (2026-12-16; was 14.75), note: skills-no-donut (2026-12-15): into the left loader, square, after turning to face it at (110, 17)
    telemetry::mark(1013);
    chassis.waitUntilDone();
    telemetry::mark(1014);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(1015);
    elevator::close_claw();
    pros::delay(kLoaderLiftDelayMs);
    lift_to(kLoaderCarryLiftCm);
    pros::delay(kLoaderLiftWaitMs);
    telemetry::mark(1016);
}

// skills-no-donut/left loop
void skills_no_donut_left_loop(int level, std::uint32_t lift_delay_ms, bool last_pin = false) {
    chassis.moveToPoint(120, 48, 1600, {.forwards = false}); // goal 1, note: Slowdown 0.5 at 30/127 (was 0.4 at 40): in runs 149/150 the robot reached goal 1a ~1.3 s after leaving the loader at 13-19 in/s with the arm still swinging, and wobbled (the user: "we hit the goal a bit too fast"); this arrives ~0.4 s later and gentler, after the arm has settled. Timeout 1600 (was 1200) so the slower slow part (~1.2 s) isn't cut short. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(2001);
    aim_score_after(level, Goal::Neutral, kLeaveLoaderMs);
    chassis.waitUntil(18.76);
    telemetry::mark(2002);
    chassis.cancelMotion();
    telemetry::mark(2003);
    chassis.moveToPoint(120, 48, 1600, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(level, Goal::Neutral).lift_cm), .minSpeed = 1, .earlyExitRange = 8}); // last 50%
    telemetry::mark(2004);
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(2006);
    score(goal1_score(level));
    chassis.moveToPoint(125.9, 15, 1150, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle; turn timeout 350 (it always stopped ~2 deg short and ran to its timeout; the loader drive squares it). y 14 (was 13, 2026-12-04): it settled 0.6-0.7 in past in run 170.
    telemetry::mark(2007);
    chassis.waitUntilDone();
    telemetry::mark(2008);
    wait_claw_low();
    lift_to(last_pin ? 0.0 : kSkillsLoaderLiftCm); // the loader's last, single pin: all the way down
    pros::delay(150);
    telemetry::mark(2009);
    chassis.turnToHeading(0, 350, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(2010);
    chassis.moveToPose(135.5, level == 2 ? 13.5 : 14.5, 0, 650); // claw on red left loader (141.6, 14.75), the first loop (level 2, right after the start) at y 13.5: only that one lands biased (2026-12-16), Zach's entry (2026-12-16) at x 135.5, y 14.5 (his 135.3, 14.75), note: Loader drive cut at 650 ms, about 5 in out (runs 31/34: 5 in out at 0.59-0.60 s), then chassis.pushUntilStopped at 45/127 finishes it.
    telemetry::mark(2011);
    chassis.waitUntilDone();
    telemetry::mark(2012);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(2013);
    elevator::close_claw();
    pros::delay(lift_delay_ms);
    lift_to(kLoaderCarryLiftCm);
    pros::delay(kLoaderLiftWaitMs);
    telemetry::mark(2014);
}

// skills-no-donut/transition
void skills_no_donut_transition() {
    chassis.moveToPoint(128.5, 13, 900, {.forwards = false});
    telemetry::mark(3001);
    chassis.turnToHeading(65, 800, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3002);
    chassis.moveToPoint(130.5, 28, 750, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4});
    telemetry::mark(3003);
    chassis.moveToPoint(129.5, 77, 1550, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    telemetry::mark(3004);
    swing_preload(kPreloadLiftCm + kSkillsPreloadRaiseCm + 3.0); // hover 3 cm higher (2026-12-16)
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
    slam_preload(50); // counts as down after 50 ms still (2026-12-16; was 100)
    score(kSkillsSlammedScore);
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        const float along = (132.0f - at.x) / std::cos(h);
        chassis.moveToPoint(132, at.y - along * std::sin(h), 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(1.0); // 1 cm up for the free pin (2026-12-16; lift_to adds the slack)
    chassis.turnToPoint(120, 82, 700);
    chassis.moveToPoint(120, 82, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveClawTo(96, 96, [] { return claw_reach() + 5.0f; }, 1500); // stops with the claw 5 in short, then the slow move (2026-12-16; was chained, slow from 12 in out)
    chassis.moveClawTo(96, 96, claw_reach, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); });
    telemetry::mark(3018);
    pros::delay(300); // held at the free pin through the grab (2026-12-16; was 375)
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 700, {.forwards = false});
    aim_score(2, Goal::Alliance);
    chassis.waitUntil(7.08);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(2, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3019);
    score(kSkillsScore);
    {
        const lemlib::Pose at = chassis.getPose();
        const float h = lemlib::degToRad(at.theta);
        chassis.moveToPoint(at.x + 9.0f * std::cos(h), at.y - 9.0f * std::sin(h), 800);
    }
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(1.0); // 1 cm up for the free pin (2026-12-16; lift_to adds the slack)
    chassis.turnToPoint(108, 112, 700);
    chassis.moveToPoint(108, 112, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(120, 121, 600); // the second free pin at (120, 121) (2026-12-16; was 120)
    chassis.moveClawTo(120, 121, [] { return claw_reach() + 0.5f + 5.0f; }, 1500); // stops with the claw 5 in short, then the slow move (2026-12-16; was chained, slow from 10 in out)
    chassis.moveClawTo(120, 121, [] { return claw_reach() + 0.5f; }, 800, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(5.0); });
    telemetry::mark(3020);
    pros::delay(300); // held at the free pin through the grab (2026-12-16; was 375)
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 550, {.forwards = false});
    aim_score(3, Goal::Alliance);
    chassis.waitUntil(5.31);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(3, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3021);
    score(kSkillsL3Score);
    chassis.moveToPoint(120, 130.5, 1350); // y 130.5 with the loader drive (2026-12-16; was 131.5, then 130)
    telemetry::mark(3029);
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPose(135.3, 130.5, 0, 750); // claw on red right loader (141.6, 133.5), y 130.5 (was 130), the first right grab (2026-12-16; was 131.5)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 350);
    elevator::close_claw();
    pros::delay(kLoaderLiftDelayMs);
    lift_to(kLoaderCarryLiftCm);
    pros::delay(kLoaderLiftWaitMs);
    telemetry::mark(3036);
}

// skills-no-donut/right loop
void skills_no_donut_right_loop(int level, bool last_pin = false) {
    chassis.moveToPoint(120, 96, 1600, {.forwards = false}); // red goal 2, note: Slowdown 0.5 at 30/127 (was 0.4 at 40), timeout 1600, as the left loops (run 152): in run 159 the robot reached goal 2 ~1.1-1.3 s after leaving the loader with the arm still swinging (56 rpm), and the claw opened 810 / 470 ms after the reset (the user: "large delay on the first right-loop pin"); this arrives ~0.4 s later, after the arm has settled. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(4001);
    aim_score_after(level, Goal::Alliance, kLeaveLoaderMs);
    chassis.waitUntil(19.79);
    telemetry::mark(4002);
    chassis.cancelMotion();
    telemetry::mark(4003);
    chassis.moveToPoint(120, 96, 1600, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(level, Goal::Alliance).lift_cm), .minSpeed = 1, .earlyExitRange = 8}); // last 50%
    telemetry::mark(4004);
    chassis.waitUntilDone();
    telemetry::mark(4005);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(4006);
    score(kSkillsScore);
    chassis.moveToPoint(120, 130.5, 1350); // y 130.5 with the loader drive (2026-12-16; was 131.5, then 130) // note: settles on the spot (no early exit), so it doesn't coast past before the turn (run 443: 1.8 in past, the corner on the wall)
    telemetry::mark(4007);
    chassis.waitUntilDone();
    telemetry::mark(4008);
    wait_claw_low();
    lift_to(last_pin ? 0.0 : kSkillsLoaderLiftCm); // the loader's last, single pin: all the way down
    telemetry::mark(4009);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(4010);
    chassis.moveToPose(135.3, 130.5, 0, 750); // claw on red right loader (141.6, 133.5), y 130.5 (was 130) like the transition's grab (2026-12-16; was 131.5, 133.5 before), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70-0.71 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. Wait 100 ms for the claw grab (was 250; the user, 2026-12-01).
    telemetry::mark(4011);
    chassis.waitUntilDone();
    telemetry::mark(4012);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(4013);
    elevator::close_claw();
    pros::delay(kLoaderLiftDelayMs);
    lift_to(kLoaderCarryLiftCm);
    pros::delay(kLoaderLiftWaitMs);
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
    chassis.moveToPoint(72, 72, 900, {.forwards = false, .maxSpeed = entry_speed(preload_lift_cm(Goal::Center)), .minSpeed = 1, .earlyExitRange = 8}); // last 95%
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
    return; // stops here for now, with the free pin at (48, 48) in the claw (2026-12-16)
    chassis.moveToPoint(72, 72, 750, {.forwards = false, .maxSpeed = 80}); // goal 0
    telemetry::mark(5013);
    aim_score(2, Goal::Center);
    chassis.waitUntil(10.33);
    telemetry::mark(5014);
    chassis.cancelMotion();
    telemetry::mark(5015);
    chassis.moveToPoint(72, 72, 950, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(2, Goal::Center).lift_cm), .minSpeed = 1, .earlyExitRange = 8}); // last 64%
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
    chassis.moveToPoint(72, 72, 1000, {.forwards = false, .maxSpeed = entry_speed(elevator::preset(3, Goal::Center).lift_cm), .minSpeed = 1, .earlyExitRange = 8}); // last 30%
    telemetry::mark(5023);
    chassis.waitUntilDone();
    telemetry::mark(5024);
    pros::delay(100);
    telemetry::mark(5025);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5026);
    score(kSkillsCupPin2Score);
}

void run() {
    telemetry::route("skills-no-donut #577c61b0");
    drop_at_deadline(kSkillsRunMs);
    skills_no_donut_start();
    skills_no_donut_left_loop(2, kLoaderLiftDelayMs);
    skills_no_donut_left_loop(3, kLoaderLiftDelayMs);
    skills_no_donut_left_loop(4, kGoal2PinLiftDelayMs, true); // the left loader's last pin
    skills_no_donut_transition();
    skills_no_donut_right_loop(4);
    skills_no_donut_right_loop(5, true); // the right loader's last pin
    skills_no_donut_ending();
}

}
