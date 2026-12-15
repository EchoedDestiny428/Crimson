#include "autons/skills/skills_steps.hpp"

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
    swing_preload(preload_lift_cm(Goal::Neutral) + kSkillsPreloadRaiseCm);
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: back into goal 1a and score seated: no donut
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
    score(kSkillsPreloadScore);
    chassis.moveToPoint(132, 63.4, 1200); // note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: straight off the goal along the heading it backed in on, onto the x = 132 line (the robot computes this from its live pose); then its back to (132, 36)
    telemetry::mark(1008);
    chassis.turnToHeading(-90, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1009);
    chassis.moveToPoint(132, 36, 1350, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: back down the x = 132 line; then its back to (110, 15)
    telemetry::mark(1010);
    chassis.waitUntilDone();
    telemetry::mark(1011);
    pros::delay(150);
    telemetry::mark(1012);
    chassis.turnToHeading(-43.7, 850, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1013);
    chassis.moveToPoint(110, 15, 1500, {.forwards = false, .minSpeed = 40}); // note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: back through the flower at (120, 24), 1500 ms at min speed 40; then face the loader
    telemetry::mark(1014);
    home_when_below_y(kHomeBelowY);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1015);
    wait_claw_low();
    lift_to(kSkillsLoaderLiftCm);
    chassis.moveToPose(135.3, 13.75, 0, 950); // claw on red left loader (141.6, 13.8)
    telemetry::mark(1016);
    chassis.waitUntilDone();
    telemetry::mark(1017);
    chassis.pushUntilStopped(true, 45, 350);
    telemetry::mark(1018);
    grab_now();
    pros::delay(kLoaderGripMs);
    telemetry::mark(1019);
}

// skills-no-donut/left loop
void skills_no_donut_left_loop() {
    chassis.moveToPoint(120, 48, 1600, {.forwards = false}); // goal 1, note: Slowdown 0.5 at 30/127 (was 0.4 at 40): in runs 149/150 the robot reached goal 1a ~1.3 s after leaving the loader at 13-19 in/s with the arm still swinging, and wobbled (the user: "we hit the goal a bit too fast"); this arrives ~0.4 s later and gentler, after the arm has settled. Timeout 1600 (was 1200) so the slower slow part (~1.2 s) isn't cut short. No 250 ms wait after the score (2026-12-01, the user): the arm's score() already waits for a steady arm and drops the pin.
    telemetry::mark(2001);
    aim_score_after(2, Goal::Neutral, kLeaveLoaderMs);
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
    score(goal1_score(2));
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

// skills-no-donut/transition
void skills_no_donut_transition() {
    chassis.moveToPoint(128.5, 13, 900, {.forwards = false});
    telemetry::mark(3001);
    chassis.turnToHeading(65, 800, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3002);
    chassis.moveToPoint(130.5, 28, 750, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4});
    telemetry::mark(3003);
    chassis.moveToPoint(129.5, 77, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    telemetry::mark(3004);
    swing_preload(kPreloadLiftCm + kSkillsPreloadRaiseCm);
    chassis.moveToPoint(115, 96, 350, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11.5}); // red goal 2, note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: back into red goal 2 (aimed 5 in off the wall) and score the loader pin seated: no donut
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
    score(kSkillsPreloadScore);
    chassis.moveToPoint(132, 85.1, 1050); // note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: straight off the goal onto the x = 132 line (live pose on the robot); then face (120, 82)
    telemetry::mark(3011);
    chassis.waitUntilDone();
    wait_claw_low();
    chassis.turnToHeading(165.5, 1100, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3012);
    chassis.moveToPoint(120, 82, 900, {.minSpeed = 30, .earlyExitRange = 2});
    telemetry::mark(3013);
    chassis.moveClawTo(96, 96, claw_reach, 1500, {.earlyExitRange = 0.5}); // claw on yellow pin (96, 96), note: skills-no-donut (2026-12-15), from new-new-robot's skills.cpp: moveClawTo: full speed, the last 5 in at 30; the grab is hand-placed. The route stops here for now
    telemetry::mark(3014);
    chassis.waitUntil(17.35);
    telemetry::mark(3015);
    chassis.cancelMotion();
    telemetry::mark(3016);
    chassis.moveClawTo(96, 96, claw_reach, 1500, {.maxSpeed = 30, .minSpeed = 1, .earlyExitRange = 0.5}); // last 23%
    telemetry::mark(3017);
    grab_near(96, 96, claw_reach);
    chassis.waitUntilDone();
}

void run() {
    telemetry::route("skills-no-donut #3771b9aa");
    drop_at_deadline(kSkillsRunMs);
    skills_no_donut_start();
    skills_no_donut_left_loop();
    skills_no_donut_transition();
}

}
