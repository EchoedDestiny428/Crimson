#include "autons/skills/skills_steps.hpp"
#include "config/ports.hpp"
#include "pros/motors.hpp"
#include <cmath>

namespace autons::skills::cosmos {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * Testing from the last left loader pin on (the user, 2026-12-30): the robot starts pressed on the red left loader,
 * facing the red wall, claw open round the single pin, and skips everything up to it. False for the real run.
 */
constexpr bool kStartAtLoader = false;

/** Where it starts: its back to neutral goal 1, facing the red wall. */
lemlib::Pose start_pose() {
    if (kStartAtLoader) {
        return {135.1f, 13.9f, 0.0f}; // where it grabbed the pin in runs 399-409
    }
    return {133.25f, 48.0f, 0.0f};
}

void setup() {
    start_at(start_pose());
}

/**
 * Within 1 in of where the robot rests with its back on goal 1: the preload's arm swings over only from there (the
 * user, 2026-12-29).
 */
bool nearly_on_goal_1() {
    const lemlib::Pose at = chassis.getPose();
    return std::hypot(at.x - 120.0f, at.y - 48.0f) <= 7.17f + 1.0f;
}

/**
 * The preload on goal 1: clamps it, backs straight onto the goal and resets there, then the lift to 18 cm and the arm
 * over to 316 deg, a slam down onto the post, the score and home. Marks 1001-1005.
 */
void preload() {
    grab_wait();
    telemetry::mark(1001);
    lift_to(18.0); // up on the way back; the arm waits for the goal
    chassis.moveToPoint(120, 48, 1200, {.forwards = false, .maxSpeed = 60, .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 1, straight back
    wait_until(nearly_on_goal_1, 1200);
    elevator::aim({18.0, 316.0}, kPreloadSwing); // note: inertia pushes the arm back out, so it aims past where it should rest (the user, 2026-12-28; was 314)
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1002);
    wait_until(preload_ready, 2500);
    telemetry::mark(1003);
    slam_preload(11.0); // 11 cm down (was 7, and 5 before; the user, 2026-12-30), not until it stalls
    score({.drop_ms = 200, .wait_ready = false});
    telemetry::mark(1004);
    wait_until([] { return elevator::pose().arm_deg < 50.0; }, 1200); // not all the way home, note: 50, not straight up: leaving then, the arm came down on the wall pin (the user, 2026-12-30)
    telemetry::mark(1005);
}

/**
 * Wall pin 4, straight ahead: the match autons' ram (match_steps' ram_wall_pin, whose arm and claw are off for route
 * testing), the grab, straight back onto goal 1 and scored at L2 as Secondary does. Marks 1006-1009.
 */
void wall_pin() {
    raise_for_wall_pin(34.5, 4.5); // note: the arm 2 deg over kWallPinArmDeg and the lift at 4.5 cm, not the 3 cm home (was 33.5 and 6; the user, 2026-12-29)
    chassis.moveToPoint(135.5, 48, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on wall pin 4 (141.8, 48)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 80, 350);
    elevator::close_claw();
    pros::delay(350); // note: the lift and the drive both wait it out (was 300, and grab_wait's 150 before; the user, 2026-12-29)
    telemetry::mark(1006);
    elevator::aim({26.56, 293.0}); // L2, held 20 deg short until the back-in, note: 313 on the goal (was 314; the user, 2026-12-29)
    chassis.moveToPoint(120, 48, 900, {.forwards = false, .maxSpeed = entry_speed(26.56), .minSpeed = 1, .earlyExitRange = kGoalBackInExitIn}); // goal 1, straight back
    after(kLowAimFinishMs, [] { elevator::aim({26.56, 313.0}); });
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1007);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 1500);
    slam_preload(11.0); // 11 cm down as the preload (was 7), instead of 100 ms for the arm to settle (the user, 2026-12-30), note: a set depth: until it stalls, it goes to the bottom (runs 349-355)
    score({.drop_ms = 200, .wait_ready = false});
    telemetry::mark(1008);
    wait_arm_forward(); // not all the way home: the arm comes down on the swing (the user, 2026-12-30)
    telemetry::mark(1009);
}

/**
 * Off goal 1 to the red left loader for a pin: a swing off the goal with the left side pinned, and backwards all the
 * way, down between goal 1 and the red wall, through the flower at (120, 24) and to the near loader's line, then
 * straight into the loader. Marks 1010-1013.
 */
void left_loader() {
    chassis.swingToHeading(-90, lemlib::DriveSide::LEFT, 1200, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .minSpeed = 1, .earlyExitRange = 3}); // off goal 1 with the left side pinned, so the front sweeps the empty wall pins out of the way (the user, 2026-12-29)
    telemetry::mark(1010);
    chassis.moveToPoint(130.5, 47, 900, {.forwards = false, .minSpeed = 40, .earlyExitRange = 7}); // back down the channel between goal 1 and the red wall (its middle is 133.25), without stopping, note: x 130.5, nearer goal 1 (was 131.25; the user, 2026-12-30)
    chassis.moveToPoint(130.5, 33.5, 900, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // clear of goal 1, note: y 33.5, so the flower is cleared further to -y (was 37.5, then 35; Victor, 2026-12-30); 37.5 was 5.5 in +y (was 32; the user, 2026-12-29): it only clipped the flower's right side
    telemetry::mark(1011);
    chassis.moveToPoint(108.1, 13.4, 1700, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // on back through the flower at (120, 24), shoving it out of the way, note: y 13.4 (was 14.4; Victor, 2026-12-30); was (118.5, 15) (the user's point, 2026-12-29)
    chassis.waitUntilDone();
    pros::delay(150);
    telemetry::mark(1012);
    chassis.turnToHeading(10, 700, {.minSpeed = 1, .earlyExitRange = 3});
    wait_claw_low();
    lift_to(5.0); // note: 5 cm at the loader, as the left loops (was the 3 cm home; the user, 2026-12-29)
    chassis.moveToPose(135.3, 14.25, 0, 1450); // straight at the red left loader (141.6, 13.75), note: every left loading point 1 in further +y (the user, 2026-12-30)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(1013);
}

/**
 * One left cycle, front scored (PointWeaver's "Skills front loops", 2026-12-28): from the red left loader with a pin,
 * back off it, swerve round onto x = 120 and straight up it, front onto goal 1 at -90, square, so the goal reset holds
 * (the user, 2026-12-28), with the arm and lift at `pose`, the last ~12 in at ram_speed; slams it down, opens the claw
 * and backs away, homing once 10 in clear, then into the loader for the next pin, the lift at grab_lift_cm and the claw
 * aimed at loader_y, from back_y (both 0.5 in further +y, but not on the last loop; the user, 2026-12-30). Marks
 * 2001-2004.
 */
void left_cycle(Pose pose, double grab_lift_cm = 5.0, float ram_speed = 37, float loader_y = 14.75f,
                float back_y = 20.5f) {
    pose.arm_deg -= pose.arm_deg > 90.0 ? 1.5 : 1.0; // L4 and L5 1.5 deg nearer 90, level: the slam brings the arm nearer vertical, note: L3 at 40, 1 deg under its preset (the user, 2026-12-30)
    chassis.moveToPoint(116, 17, 900, {.forwards = false, .minSpeed = 90, .earlyExitRange = 4}); // back off the loader, note: 2 in further (was 118; the user, 2026-12-28: the turn moves it to the right)
    after(300, [pose] { elevator::aim(pose); });
    chassis.moveToPoint(120, 31, 1200, {.minSpeed = 100, .earlyExitRange = 3.25}); // swerves round onto the x = 120 line, so it meets goal 1 square, note: exits 3.25 in out (was 4; the user, 2026-12-29: slow down 0.75 in later)
    telemetry::mark(2001);
    chassis.moveToPoint(120, 48, 1200, {.maxSpeed = ram_speed, .minSpeed = 1, .earlyExitRange = 8}); // straight up x = 120, a slow ram (37, was 32; the user, 2026-12-30), note: aimed at the goal's centre, not just past contact: within 7.5 in of its target LemLib lifts the speed cap to 60; 1200 was 1900: stopped early, it sat out the rest (run 262)
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.forwards = true, .distance = 7.5, .maxCorrection = 3}); // note: 7.5 worked out from the aligners (8.25 in ahead of the arm pivot, the back one 6.4 behind it and 7.17 from the centre), not measured
    telemetry::mark(2002);
    wait_until(arrived, 1500);
    slam_preload(9.0); // 9 cm down (was 5) at full power, as the driver's on the neutral goal (the user, 2026-12-30; it only opened the claw)
    score({.drop_ms = 200, .wait_ready = false, .stay = true});
    telemetry::mark(2003);
    chassis.moveToPoint(121, back_y, 1200, {.forwards = false, .minSpeed = 70, .earlyExitRange = 4}); // note: y 20 before the 0.5 in (was 17 to 19; the user, 2026-12-29): the turn to the loader swings it toward -y
    chassis.waitUntil(10);
    elevator::home();
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(grab_lift_cm);
    chassis.moveToPoint(135.3, loader_y, 650); // claw on the red left loader, note: 0.5 in +y (was 12.75; the user, 2026-12-29)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(2004);
}

/** The three left cycles, front scored on goal 1 at L3, L4 and L5. Marks 2001-2004 each. */
void left_cycles() {
    left_cycle(elevator::preset(3, Goal::Neutral, true), 5.0, 45); // L3, note: rams at 45, its lift and arm are ready 1 s before the goal (runs 328-348); the driver's front preset, the arm low (the user, 2026-12-29; was the arm high, 0.5 cm at 158.5)
    left_cycle(elevator::preset(4, Goal::Neutral, true));
    left_cycle(elevator::preset(5, Goal::Neutral, true), 1.0, 37, 15.25f, 20.0f); // note: the lift at 1 cm (was 0) for the single pin it takes to red goal 2 (the user, 2026-12-29), aimed 1 in further left, +y (the user, 2026-12-30)
}

/** The test start (kStartAtLoader): grabs the last left loader pin from where the robot starts. Mark 2004. */
void start_on_left_loader() {
    lift_to(1.0); // the single pin's grab height, as the last left cycle
    wait_until(lift_arrived, 500);
    pros::delay(150);
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(2004);
}

/**
 * After the left loops, the single pin still in the claw (the user, 2026-12-30: the toggle first): backwards off the
 * loader and diagonally between goals 4 and 1, a turn square to the red wall, back into it and one turn of the left
 * toggle. Marks 3001-3002.
 * It pushes until it has stopped on the wall, then flicks (the user, 2026-12-29): under 3 in/s for 60 ms, note: 700 at
 * most (was 250, which could flick while it was still moving); 3 in/s, not 1, so jitter can't hold it there.
 * The left toggle only, one full turn the way driver's Y spins it (the user, 2026-12-30): 1.5 motor turns, geared 3:2.
 * Its position is in encoder ticks, 900 a turn, not degrees (nothing sets its units; the 2026-12-29 logs show it).
 */
void left_toggle() {
    chassis.moveToPoint(125.4, 16.6, 900, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}); // back off the loader and on round into the diagonal without stopping (Victor, 2026-12-30)
    chassis.moveToPoint(105.5, 40, 1500, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}); // between goals 4 and 1
    chassis.moveToPoint(112, 77, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3}); // level with the toggle
    chassis.turnToHeading(180, 900, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPoint(140, 78.5, 1300, {.forwards = false, .minSpeed = 60}); // straight back into the wall at y 78.5, so the left toggle is on the bar (y 59-85)
    chassis.waitUntilDone();
    telemetry::mark(3001);
    chassis.pushUntilStopped(false, 80, 700, 3.0f); // note: no x reset here any more (the user, 2026-12-30): it sat on the wall anywhere from 172 to 187 deg, so the x it set (135.9) was off by a different amount each run (runs 395-420)
    pros::Motor toggle(config::ports::kSideToggleLeft);
    const double turned = toggle.get_position() - 1350.0;
    toggle.move_absolute(turned, 200);
    wait_until([&] { return std::fabs(toggle.get_position() - turned) < 40.0; }, 900);
    telemetry::mark(3002);
}

/**
 * The last left loader pin, the single one, back scored on red goal 2 at L1 with a slam: from the toggle to just below
 * the gap between the first free pin and red goal 2, backwards up into it, then a turn to put its back to the goal,
 * note: there's no room to turn in the gap (~19 in, the robot is ~20 corner to corner), so it turns just below. Marks
 * 3003-3005.
 * It slams harder than slam_preload(), which let go 0.1 s after the lift hit the bottom (runs 395-398): full power down
 * all the way, then 0.25 s more of it pressing the pin on before the claw opens (Victor, 2026-12-30).
 */
void last_left_pin() {
    chassis.moveToPoint(102, 84.5, 1400, {.maxSpeed = 90});
    chassis.turnToPoint(108.5, 90.5, 600, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2}); // left, its back to the gap
    chassis.moveToPoint(108.5, 90.5, 900, {.forwards = false, .maxSpeed = 70});
    after(300, [] { aim_score(1, Goal::Alliance, true); }); // held 20 deg short until the goal
    chassis.turnToPoint(120, 96, 600, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2}); // straight, its back to the goal
    chassis.waitUntilDone();
    telemetry::mark(3003);
    after(kLowAimFinishMs, [] { elevator::aim({7.49, 322.0}); }); // L1, note: the arm 7 deg further down than its back preset, 315 (Victor, 2026-12-30)
    chassis.moveToPoint(120, 96, 1500, {.forwards = false, .maxSpeed = 50, .minSpeed = 1, .earlyExitRange = 9}); // red goal 2
    chassis.waitUntilDone();
    chassis.tank(-60, -60, true); // pinned on the goal 250 ms before the reset reads it, and held at 40 after it, so it can't bounce away (the user, 2026-12-30)
    pros::delay(250);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 12, .pushPower = 60, .pushTimeout = 900, .holdPower = 40}); // note: up to 12 in (was 10), it almost always aligns here (the user, 2026-12-30); 900 ms (was 500), as it was still sliding round into the aligner at 500 and the reset was skipped (runs 374-382), it ends as soon as the robot stops
    telemetry::mark(3004);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 1500);
    elevator::set_lift_power(-config::elevator::lift::kDownPower);
    wait_until([] { return elevator::pose().lift_cm < 0.3; }, 500);
    pros::delay(250);
    elevator::hold_lift();
    score({.drop_ms = 200, .lower_below_arm_deg = 0.0, .wait_ready = false});
    telemetry::mark(3005);
}

/**
 * The first free pin, (96, 96), back scored on red goal 2 at L2, as the PAS skills did (skills_no_donut_transition; the
 * user, 2026-12-29): off the goal, a turn to face it, and one drive in. Marks 3006-3008.
 * With 9.75 in of claw reach, aimed 3 in to -x of the pin's spot (it stops 1.75 in short of where (94, 96) with 7 in
 * did), then 1 in to the robot's left at the claw (the user, 2026-12-30).
 */
void first_free_pin() {
    drive_straight(6.0f, 700); // off the goal, so its back corners clear it as it turns, note: straight from the goal now, no wall or toggle in between (the user, 2026-12-30)
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.turnToPoint(92.7, 94.8, 500, {.minSpeed = 1, .earlyExitRange = 2});
    chassis.moveClawTo(92.7, 94.8, [] { return claw_reach() + 4.5f; }, 1000, {.maxSpeed = 50}); // ~6 in, all but stopped before the claw closes
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(config::elevator::kCarryLiftCm); });
    telemetry::mark(3006);
    pros::delay(375);
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 1300, {.forwards = false, .maxSpeed = 50, .minSpeed = 1, .earlyExitRange = 9}); // one steady drive back in, the push seats it, note: PAS's fast move then slow one jerked, the pin is only ~19 in out (the user, 2026-12-30)
    aim_score(2, Goal::Alliance, true);
    chassis.waitUntil(5);
    finish_held_aim(2, Goal::Alliance);
    chassis.waitUntilDone();
    chassis.tank(-60, -60, true); // pinned before, during and after the reset, as the single pin's
    pros::delay(250);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .pushPower = 60, .holdPower = 40}); // note: 60, not the usual 40 (stronger, not longer; the user, 2026-12-30): when it misses the aligner it slides round into it, and only then is it seated; at 40 it was still sliding at the timeout and the reset was skipped (runs 349-355)
    telemetry::mark(3007);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 1500);
    slam_preload(9.0); // 9 cm down (was 5) at full power (the user, 2026-12-30)
    Score how = kSkillsLoopScore;
    how.wait_ready = false;
    score(how);
    telemetry::mark(3008);
}

/**
 * The second free pin, (120, 120), back scored on red goal 2 at L3: lined up from (105, 108). Marks 3009-3011.
 * With 9.25 in of claw reach (10.5 stopped 1.25 in short; 2026-12-30), aimed 1.5 in +y of its own spot (the user,
 * 2026-12-30).
 */
void second_free_pin() {
    drive_straight(9.0f, 800);
    wait_claw_low();
    lift_to(config::elevator::kRestLiftCm);
    chassis.turnToPoint(105, 108, 1000);
    chassis.moveToPoint(105, 108, 900, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(120, 121.5, 600);
    chassis.moveClawTo(120, 121.5, [] { return claw_reach() + 4.0f; }, 1800, {.maxSpeed = 60, .minSpeed = 1, .earlyExitRange = 0.5}); // one drive, as the first
    chassis.waitUntilDone();
    elevator::close_claw();
    after(175, [] { lift_to(config::elevator::kCarryLiftCm); });
    telemetry::mark(3009);
    pros::delay(375);
    chassis.turnToPoint(120, 96, 700, {.forwards = false});
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .minSpeed = 1, .earlyExitRange = 19.2});
    elevator::aim({33.95, 313.0}, kLiftFirstSwing); // L3, note: 5 cm lower and 2 deg nearer vertical than its back preset, 38.95 at 315 (the user, 2026-12-30)
    chassis.moveToPoint(120, 96, 1300, {.forwards = false, .maxSpeed = 35, .minSpeed = 1, .earlyExitRange = 9});
    chassis.waitUntilDone();
    chassis.tank(-60, -60, true); // pinned before, during and after the reset, as the single pin's
    pros::delay(250);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .pushPower = 60, .holdPower = 40}); // note: 60, not the usual 40 (stronger, not longer; the user, 2026-12-30): when it misses the aligner it slides round into it, and only then is it seated; at 40 it was still sliding at the timeout and the reset was skipped (runs 349-355)
    telemetry::mark(3010);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 2500); // note: over 300, as the arm also counts as arrived while it waits at vertical
    slam_preload(9.0); // 9 cm down (was 5) at full power, instead of 200 ms for the arm to settle (the user, 2026-12-30; was 3, too little to see)
    Score how = kSkillsLoopScore;
    how.wait_ready = false;
    score(how);
    telemetry::mark(3011);
}

/** From the back score of the second free pin into the red right loader for a pin, as the PAS skills did. Mark 3012. */
void right_loader() {
    wait_arm_forward();
    drive_straight(4.0f, 600);
    chassis.moveToPoint(118.3, 128.9, 1500, {.minSpeed = 1, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(5.0); // note: as the left loops (was 3; the user, 2026-12-30)
    pros::delay(150);
    chassis.turnToHeading(-20, 900, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPose(135.3, 133, 0, 880); // claw on the red right loader (141.6, 133)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(3012);
}

/**
 * One right cycle, front scored (the user, 2026-12-29): left_cycle() on the other side, from the red right loader with a
 * pin round onto x = 120 and down it, front onto red goal 2 at 90 with the arm and lift at `pose`. Then back into the
 * loader for the next pin, or with `last` it grabs the pin and stays there on the loader, where the run ends
 * (the user, 2026-12-30). Arm, ram and slam as the left cycles'. Marks 4001-4004.
 */
void right_cycle(Pose pose, bool last = false) {
    pose.arm_deg -= 1.5; // as the left loops' L4 and L5
    chassis.moveToPoint(116, 129.75, 900, {.forwards = false, .minSpeed = 90, .earlyExitRange = 4}); // back off the loader
    after(300, [pose] { elevator::aim(pose); });
    chassis.moveToPoint(120, 113, 1200, {.minSpeed = 100, .earlyExitRange = 3.25}); // swerves round onto the x = 120 line, note: 2.2 in off the wall in PointWeaver
    telemetry::mark(4001);
    chassis.moveToPoint(120, 96, 1200, {.maxSpeed = 37, .minSpeed = 1, .earlyExitRange = 8}); // straight down x = 120, a slow ram as the left loops
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.forwards = true, .distance = 7.5, .maxCorrection = 3});
    telemetry::mark(4002);
    wait_until(arrived, 1500);
    slam_preload(9.0); // as the left loops
    score({.drop_ms = 200, .wait_ready = false, .stay = true});
    telemetry::mark(4003);
    chassis.moveToPoint(121, 127, 1200, {.forwards = false, .minSpeed = 70, .earlyExitRange = 4}); // note: 127, not 128: the turn to the loader swings it toward the wall, as the left loops' does
    chassis.waitUntil(10);
    elevator::home();
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(last ? 1.0 : 5.0); // note: as the left loops, 1 cm on the last (was 3; the user, 2026-12-30)
    chassis.moveToPoint(135.3, last ? 132.5 : 133.0, 650); // claw on the red right loader (141.6, 133), note: the very last entry 0.5 in lower (was 1) (the user, 2026-12-30)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    if (last) {
        elevator::close_claw(); // grabs the single pin and stays on the loader
    } else {
        pull_off_loader(kLoaderLiftDelayMs);
    }
    telemetry::mark(4004);
}

/**
 * The two right cycles, front scored on red goal 2 at L4 and L5, ending on the right loader (the user, 2026-12-30).
 * Marks 4001-4004 each.
 */
void right_cycles() {
    right_cycle(elevator::preset(4, Goal::Alliance, true));
    right_cycle(elevator::preset(5, Goal::Alliance, true), true);
}

/**
 * The new skills (the user, 2026-12-28), one function per part of the route, in order. Every part starts where the one
 * before it ends.
 */
void run() {
    telemetry::route("skills cosmos");
    if (kStartAtLoader) {
        start_on_left_loader();
    } else {
        preload();
        wall_pin();
        left_loader();
        left_cycles();
    }
    left_toggle();
    last_left_pin();
    first_free_pin();
    second_free_pin();
    right_loader();
    right_cycles();
}

}
