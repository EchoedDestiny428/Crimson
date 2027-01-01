#include "autons/skills/skills_steps.hpp"
#include "config/ports.hpp"
#include "pros/motors.hpp"
#include <algorithm>
#include <cmath>

namespace autons::skills::cosmos {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

/**
 * Testing from the last left loader pin on (the user, 2026-12-30): the robot starts pressed on the red left loader,
 * facing the red wall, claw open round the single pin, and skips everything up to it. False for the real run.
 */
constexpr bool kStartAtLoader = false;

// The lift's height for a grab: every pin is 0.5 cm higher (the user, 2027-01-01; it was 1.5 on 2026-12-31, as the grabs
// were too low, and the pin slides down to the right height after), except the single ones, the last from each loader, for
// red goal 2 and the middle.
constexpr double kGrabRaiseCm = 0.5;
constexpr double kLoaderGrabCm = 5.0 + kGrabRaiseCm;
constexpr double kFreePinGrabCm = config::elevator::kRestLiftCm + kGrabRaiseCm;
constexpr double kSinglePinGrabCm = 1.0;
constexpr double kWallPinGrabCm = 4.5;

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
    elevator::zero_lift_after_home(kWallPinGrabCm); // note: the preload's slam and lift skip teeth, and the lift was 2-3 cm low for the wall pin (the user, 2026-12-31)
    telemetry::mark(1004);
    wait_until([] { return elevator::pose().arm_deg < 50.0 && elevator::target().lift_cm > kWallPinGrabCm - 0.5; }, 1200); // the lift re-zeroed and the arm down, not all the way home, note: 50, not straight up: leaving then, the arm came down on the wall pin (the user, 2026-12-30)
    telemetry::mark(1005);
}

/**
 * Wall pin 4, straight ahead: the match autons' ram (match_steps' ram_wall_pin, whose arm and claw are off for route
 * testing), the grab, straight back onto goal 1 and scored at L2 as Secondary does. Marks 1006-1009.
 */
void wall_pin() {
    raise_for_wall_pin(34.5, kWallPinGrabCm); // note: the arm 2 deg over kWallPinArmDeg and the lift at 4.5 cm, not the 3 cm home (was 33.5 and 6; the user, 2026-12-29)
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
    slam_preload(12.5); // 12.5 cm down (was 11, a true height now the lift is re-zeroed), instead of 100 ms for the arm to settle (the user, 2026-12-30), note: a set depth: until it stalls, it goes to the bottom (runs 349-355)
    score({.drop_ms = 200, .wait_ready = false});
    elevator::zero_lift_after_home(config::elevator::kRestLiftCm);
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
    chassis.swingToHeading(-90, lemlib::DriveSide::LEFT, 2000, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .maxSpeed = 64, .minSpeed = 1, .earlyExitRange = 3}); // off goal 1 with the left side pinned, so the front sweeps the empty wall pins out of the way (the user, 2026-12-29), note: at 50% (was full speed, then 40%; the user, 2027-01-01)
    telemetry::mark(1010);
    chassis.moveToPoint(130.5, 47, 900, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // back down the channel between goal 1 and the red wall (its middle is 133.25), without stopping, note: x 130.5, nearer goal 1 (was 131.25; the user, 2026-12-30); exits 4 out (was 7): the slower swing ends within 7 of it, and it then stopped there for 0.8 s (simulated)
    chassis.moveToPoint(130.5, 33.5, 900, {.forwards = false, .minSpeed = 40, .earlyExitRange = 4}); // clear of goal 1, note: y 33.5, so the flower is cleared further to -y (was 37.5, then 35; Victor, 2026-12-30); 37.5 was 5.5 in +y (was 32; the user, 2026-12-29): it only clipped the flower's right side
    telemetry::mark(1011);
    chassis.moveToPoint(108.1, 13.4, 1700, {.forwards = false, .minSpeed = 1, .earlyExitRange = 2.5}); // on back through the flower at (120, 24), shoving it out of the way, note: y 13.4 (was 14.4; Victor, 2026-12-30); was (118.5, 15) (the user's point, 2026-12-29)
    chassis.waitUntilDone();
    pros::delay(150);
    telemetry::mark(1012);
    chassis.turnToHeading(10, 700, {.minSpeed = 1, .earlyExitRange = 3});
    wait_claw_low();
    lift_to(kLoaderGrabCm); // note: 5 cm at the loader, as the left loops (was the 3 cm home; the user, 2026-12-29)
    chassis.moveToPose(135.3, 14.25, 0, 1450); // straight at the red left loader (141.6, 13.75), note: every left loading point 1 in further +y (the user, 2026-12-30)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(1013);
}

/**
 * Waits for the arm to stop bouncing from a front landing: within 2 deg of its aim for 80 ms, 300 ms at most. The landing
 * knocks it back 4-5 deg, and the slam used to start before it was back, so neutral L4 missed (the user, 2026-12-31).
 */
void wait_arm_settled() {
    const std::uint32_t start = pros::millis();
    std::uint32_t since = start;
    while (pros::millis() - start < 300) {
        if (std::fabs(elevator::pose().arm_deg - elevator::target().arm_deg) > 2.0) {
            since = pros::millis();
        } else if (pros::millis() - since >= 80) {
            return;
        }
        pros::delay(10);
    }
}

/**
 * One left cycle, front scored (PointWeaver's "Skills front loops", 2026-12-28): from the red left loader with a pin,
 * back off it, swerve round onto x = 120 and straight up it, front onto goal 1 at -90, square, so the goal reset holds
 * (the user, 2026-12-28), with the arm and lift at `pose`, the last ~12 in at ram_speed; settle_ms more once the arm
 * is still, slams it down, opens the claw and backs away, homing once 10 in clear, then into the loader
 * for the next pin, the lift at grab_lift_cm and the claw aimed at loader_y, from back_y. The swerve aims at swerve_x.
 * Marks 2001-2004.
 */
void left_cycle(Pose pose, double grab_lift_cm = kLoaderGrabCm, float ram_speed = 37, std::uint32_t settle_ms = 0,
                float swerve_x = 120.0f, float loader_y = 14.5f, float back_y = 20.5f) {
    pose.arm_deg -= pose.arm_deg > 90.0 ? 1.5 : 1.0; // L4 and L5 1.5 deg nearer 90, level: the slam brings the arm nearer vertical, note: L3 at 40, 1 deg under its preset (the user, 2026-12-30)
    chassis.moveToPoint(116, 17, 900, {.forwards = false, .minSpeed = 90, .earlyExitRange = 4}); // back off the loader, note: 2 in further (was 118; the user, 2026-12-28: the turn moves it to the right)
    after(300, [pose] { elevator::aim(pose); });
    chassis.moveToPoint(swerve_x, 31, 1200, {.minSpeed = 100, .earlyExitRange = 3.25}); // swerves round onto the x = 120 line, so it meets goal 1 square, note: exits 3.25 in out (was 4; the user, 2026-12-29: slow down 0.75 in later)
    telemetry::mark(2001);
    chassis.moveToPoint(120, 48, 1200, {.maxSpeed = ram_speed, .minSpeed = 1, .earlyExitRange = 8.75}); // straight up x = 120, a slow ram (37, was 32; the user, 2026-12-30), note: aimed at the goal's centre, not just past contact: within 7.5 in of its target LemLib lifts the speed cap to 60; 1200 was 1900: stopped early, it sat out the rest (run 262); exits 8.75 out (was 8; 2026-12-31): it still sat 0.7-0.9 s at 8.1-8.6 in 4 of 21 cycles, the reset's push seats it
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.forwards = true, .distance = 7.5, .maxCorrection = 3, .pushPower = std::min(40, static_cast<int>(ram_speed))}); // note: 7.5 worked out from the aligners (8.25 in ahead of the arm pivot, the back one 6.4 behind it and 7.17 from the centre), not measured
    telemetry::mark(2002);
    wait_until(arrived, 400); // note: 400 at most (was 1500; the user, 2027-01-01): L3 sat ~2 s on the goal and L4 ~1.5, and only the first part helped
    wait_arm_settled();
    pros::delay(settle_ms);
    slam_preload(10.0); // 10 cm down (was 9, a true height now the lift is re-zeroed) at full power, as the driver's on the neutral goal (the user, 2026-12-30; it only opened the claw)
    score({.drop_ms = 200, .wait_ready = false, .stay = true});
    telemetry::mark(2003);
    chassis.moveToPoint(121, back_y, 1200, {.forwards = false, .minSpeed = 70, .earlyExitRange = 4}); // note: y 20 before the 0.5 in (was 17 to 19; the user, 2026-12-29): the turn to the loader swings it toward -y
    chassis.waitUntil(10);
    elevator::home();
    elevator::zero_lift_after_home(grab_lift_cm);
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.waitUntilDone();
    wait_claw_low();
    chassis.moveToPoint(135.3, loader_y, 650); // claw on the red left loader, note: 0.5 in +y (was 12.75; the user, 2026-12-29)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(2004);
}

/** The three left cycles, front scored on goal 1 at L3, L4 and L5. Marks 2001-2004 each. */
void left_cycles() {
    Pose l3 = elevator::preset(3, Goal::Neutral, true);
    l3.arm_deg += 5.0; // 5 deg further out from the robot: under 90, more is further (the user, 2027-01-01)
    left_cycle(l3, kLoaderGrabCm, 40, 0, 118); // L3, note: swerves at x 118, as it slides 2-3 in wide with the lift this high and met the goal 9-17 deg crooked (runs 60-87; 2027-01-01); rams at 40 (was 45), its lift and arm are ready 1 s before the goal (runs 328-348); the driver's front preset, the arm low (the user, 2026-12-29; was the arm high, 0.5 cm at 158.5)
    Pose l4 = elevator::preset(4, Goal::Neutral, true);
    l4.arm_deg -= 5.0; // 5 deg further out from the robot, as L5 (the user, 2027-01-01)
    left_cycle(l4, kLoaderGrabCm, 25, 150); // L4, note: rams at 25 and lets the pin settle 150 ms (was 37 and none; the user, 2026-12-31): it wobbled and missed twice on real pins
    Pose l5 = elevator::preset(5, Goal::Neutral, true);
    l5.arm_deg -= 5.0; // the last one, 5 deg further out from the robot (the user, 2027-01-01, on real pins)
    left_cycle(l5, kSinglePinGrabCm); // note: the lift at 1 cm (was 0) for the single pin it takes to red goal 2 (the user, 2026-12-29), aimed as the others (was 0.75 in further +y, which the old inertial's drift needed)
}

/** The test start (kStartAtLoader): grabs the last left loader pin from where the robot starts. Mark 2004. */
void start_on_left_loader() {
    lift_to(kSinglePinGrabCm); // the single pin's grab height, as the last left cycle
    wait_until(lift_arrived, 500);
    pros::delay(150);
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(2004);
}

// What the robot reads pushed flat on the left toggle's wall: x from 19 test runs from the loader, the heading from the
// new inertial, 179.6 there and 178.8 on the wall after the run (run 58, 2026-12-31).
constexpr float kToggleWallX = 137.5f;
constexpr float kToggleWallHeadingDeg = 179.0f;

/**
 * Against the left toggle's wall: pushes 150 ms more to square up, and sets x and the heading to what they read there
 * early in a run, as the heading drifts through it. Left alone if it never stopped, or is over 25 deg or 10 in off
 * (were 8 and 4: run 56 was 9.5 deg and 6 in off, so it was skipped).
 */
void reset_on_toggle_wall(bool stopped) {
    chassis.tank(-80, -80, true);
    pros::delay(150);
    const lemlib::Pose at = chassis.getPose();
    const float turn = std::remainder(kToggleWallHeadingDeg - at.theta, 360.0f);
    if (stopped && std::fabs(turn) < 25.0f && std::fabs(kToggleWallX - at.x) < 10.0f) {
        chassis.setPose(kToggleWallX, at.y, at.theta + turn);
    }
    chassis.tank(0, 0, true);
}

/**
 * After the left loops, the single pin still in the claw (the user, 2026-12-30: the toggle first): backwards off the
 * loader and in one curve between goals 4 and 1 and back into the red wall, then one turn of the left
 * toggle. Marks 3001-3002.
 * It pushes until it has stopped on the wall, then flicks (the user, 2026-12-29): under 3 in/s for 60 ms, note: 700 at
 * most (was 250, which could flick while it was still moving); 3 in/s, not 1, so jitter can't hold it there.
 * The left toggle only, one full turn the way driver's Y spins it (the user, 2026-12-30): 1.5 motor turns, geared 3:2.
 * Its position is in encoder ticks, 900 a turn, not degrees (nothing sets its units; the 2026-12-29 logs show it).
 */
void left_toggle() {
    chassis.moveToPoint(125.4, 16.6, 900, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}); // back off the loader and on round into the diagonal without stopping (Victor, 2026-12-30)
    chassis.moveToPoint(113, 34, 1500, {.forwards = false, .minSpeed = 50, .earlyExitRange = 6}); // between goals 4 and 1
    chassis.moveToPoint(110.3, 44, 1500, {.forwards = false, .minSpeed = 50, .earlyExitRange = 5}); // up to the flower at (96, 48) at full speed
    chassis.moveToPoint(110, 60, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 50, .earlyExitRange = 4}); // past the flower at 60 (was 40; the user, 2027-01-01), between it and goal 1, note: 6 in closer to the goal than the 118 runs, which ran over the flower (the user, 2027-01-01)
    chassis.moveToPose(138, 78.5, 180, 1600, {.forwards = false, .lead = 0.5, .minSpeed = 50}); // curves back into the wall at y 78.5, so the left toggle is on the bar (y 59-85), note: one curve all the way, no turn on the spot (the user, 2026-12-31)
    chassis.waitUntilDone();
    telemetry::mark(3001);
    const bool stopped = chassis.pushUntilStopped(false, 80, 700, 3.0f);
    pros::Motor toggle(config::ports::kSideToggleLeft);
    const double turned = toggle.get_position() - 1350.0;
    toggle.move_absolute(turned, 200); // note: it starts while the robot squares up, 150 ms sooner (the user, 2027-01-01)
    reset_on_toggle_wall(stopped);
    wait_until([&] { return std::fabs(toggle.get_position() - turned) < 40.0; }, 900);
    telemetry::mark(3002);
}

/**
 * The last left loader pin, the single one, back scored on red goal 2 at L1 with a slam: from the toggle to just below
 * the gap between the first free pin and red goal 2, one turn, and backwards up through it onto the goal, note:
 * there's no room to turn in the gap (~19 in, the robot is ~20 corner to corner), so it turns once just below. Marks
 * 3003-3005. It slams harder than slam_preload(), which let go 0.1 s after the lift hit the bottom (runs 395-398):
 * full power down all the way, then 0.25 s more of it pressing the pin on before the claw opens (Victor, 2026-12-30).
 */
void last_left_pin() {
    after(150, [] { aim_score(1, Goal::Alliance, true); }); // held 20 deg short until the goal, note: on the way off the wall (the user, 2026-12-31), so nothing waits for the arm
    chassis.moveToPoint(105.5, 84, 1400, {.maxSpeed = 90, .minSpeed = 20, .earlyExitRange = 3}); // just below the gap, note: was (102, 84.5), then a stop in the gap at (108.5, 90.5)
    chassis.turnToPoint(120, 96, 700, {.forwards = false, .minSpeed = 1, .earlyExitRange = 5}); // its back straight at the goal, one turn
    chassis.waitUntilDone();
    telemetry::mark(3003);
    after(kLowAimFinishMs, [] { elevator::aim({7.49, 322.0}); }); // L1, note: the arm 7 deg further down than its back preset, 315 (Victor, 2026-12-30)
    chassis.moveToPoint(120, 96, 800, {.forwards = false, .maxSpeed = 60, .minSpeed = 1, .earlyExitRange = 9.5}); // red goal 2, note: 800 and 9.5 (were 1500 and 9; 2026-12-31): run 54 stopped 9.2 in out and sat there 1.1 s
    chassis.waitUntilDone();
    chassis.tank(-60, -60, true); // pinned on the goal 250 ms before the reset reads it, and held at 40 after it, so it can't bounce away (the user, 2026-12-30)
    pros::delay(250);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 12, .pushPower = 60, .pushTimeout = 900, .holdPower = 40}); // note: up to 12 in (was 10), it almost always aligns here (the user, 2026-12-30); 900 ms (was 500), as it was still sliding round into the aligner at 500 and the reset was skipped (runs 374-382), it ends as soon as the robot stops
    telemetry::mark(3004);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 1500);
    elevator::set_lift_power(-config::elevator::lift::kDownPower);
    wait_until([] { return elevator::pose().lift_cm < 0.8; }, 500); // note: was 0.3 (2026-12-31): a skipped tooth reads 0.5 at the bottom, so it waited out the 500
    pros::delay(250);
    elevator::hold_lift();
    score({.drop_ms = 200, .lower_below_arm_deg = 0.0, .wait_ready = false});
    elevator::zero_lift_after_home(kFreePinGrabCm);
    telemetry::mark(3005);
}

/**
 * The first free pin, (96, 96), back scored on red goal 2 at L2, as the PAS skills did (skills_no_donut_transition; the
 * user, 2026-12-29): off the goal, a turn to face it, and one drive in. Marks 3006-3008. The claw stops 2.05 in short
 * of its middle (1.55 was 0.5 too far in; the user, 2027-01-01, on real pins).
 */
void first_free_pin() {
    drive_straight(7.5f, 700, {.minSpeed = 40, .earlyExitRange = 1.5}); // off the goal, so its back corners clear it as it turns, note: 7.5, rolling (was 6 and a stop; 2026-12-31): it turned with ~0.5 in to spare; straight from the goal now, no wall or toggle in between (the user, 2026-12-30)
    wait_claw_low();
    chassis.turnToPoint(94.9, 95.2, 500, {.minSpeed = 1, .earlyExitRange = 2});
    chassis.moveClawTo(94.9, 95.2, [] { return claw_reach() + 2.05f; }, 1000, {.maxSpeed = 50}); // all but stopped before the claw closes, note: aimed at the pin itself, (96, 96) less the ~1.2 in the goal's reset is off by, so where it starts from doesn't matter (was past it, at (92.7, 94.8))
    chassis.waitUntilDone();
    elevator::close_claw();
    telemetry::mark(3006);
    pros::delay(300);
    lift_to(config::elevator::kCarryLiftCm);
    pros::delay(100); // note: 400 ms after the grab (was 225; the user, 2027-01-01): the claw only clamped after the turn
    Pose l2 = elevator::preset(2, Goal::Alliance);
    l2.lift_cm += 2.0; // 2 cm over its preset until the slam, as the arm swings 6 deg past on the way in
    after(250, [l2] { elevator::aim(l2); }); // the arm swings during the turn, so it's still before the goal, note: it was still swinging as it landed and rocked the robot (run 87; the user, 2027-01-01)
    chassis.turnToPoint(120, 96, 700, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPoint(120, 96, 1300, {.forwards = false, .maxSpeed = 37, .minSpeed = 1, .earlyExitRange = 8}); // one steady drive back in, the push seats it, note: 37 as the second's (was 50; the user, 2027-01-01); PAS's fast move then slow one jerked, the pin is only ~19 in out (the user, 2026-12-30)
    chassis.waitUntilDone();
    chassis.tank(-60, -60, true); // pinned before, during and after the reset, as the single pin's
    pros::delay(250);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .pushPower = 60, .holdPower = 40}); // note: 60, not the usual 40 (stronger, not longer; the user, 2026-12-30): when it misses the aligner it slides round into it, and only then is it seated; at 40 it was still sliding at the timeout and the reset was skipped (runs 349-355)
    telemetry::mark(3007);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 1500);
    slam_preload(12.0); // 12 cm down at full power, to the depth of 10 from its preset
    Score how = kSkillsLoopScore;
    how.wait_ready = false;
    score(how);
    elevator::zero_lift_after_home(kFreePinGrabCm);
    telemetry::mark(3008);
}

/**
 * The second free pin, (120, 120), back scored on red goal 2 at L3: off the goal, one turn and one drive in. Marks
 * 3009-3011. The claw stops 2.05 in short of its middle (the user, 2027-01-01) and 0.5 in to the robot's
 * left of where it did, tuned on real pins.
 */
void second_free_pin() {
    drive_straight(9.0f, 800, {.minSpeed = 40, .earlyExitRange = 1.5});
    wait_claw_low();
    chassis.turnToPoint(118.25, 120.0, 1000, {.minSpeed = 1, .earlyExitRange = 3}); // note: one turn and one drive, past red goal 2 by ~2 in (the user, 2026-12-31; it went by (105, 108))
    chassis.moveClawTo(118.25, 120.0, [] { return claw_reach() + 8.8f; }, 1500, {.maxSpeed = 85, .minSpeed = 40, .earlyExitRange = 1});
    chassis.moveClawTo(118.25, 120.0, [] { return claw_reach() + 2.05f; }, 900, {.maxSpeed = 40}); // the last 7 in slow, to a stop, note: run 58 came in at 29 in/s and rolled past; aimed at the pin itself, as the first
    chassis.waitUntilDone();
    elevator::close_claw();
    telemetry::mark(3009);
    pros::delay(150);
    lift_to(config::elevator::kCarryLiftCm);
    pros::delay(75); // note: as the first
    elevator::aim({40.0, 313.0}, kLiftFirstSwing); // L3, 4 cm over the first pin, then straight down onto it, note: in place before it lands (the user, 2026-12-31). Run 65 held it 20 deg short at 33.95, it swung 19 deg past that on the way in and knocked the first pin out
    chassis.turnToPoint(120, 96, 700, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPoint(120, 96, 1100, {.forwards = false, .maxSpeed = 37, .minSpeed = 1, .earlyExitRange = 6.5}); // one drive back in, note: 37 as the front cycles, which land without rocking (was 50; 2026-12-31); it lands ~5.3 out by odometry here
    chassis.waitUntilDone();
    chassis.tank(-60, -60, true); // pinned before, during and after the reset, as the single pin's
    pros::delay(250);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .pushPower = 60, .holdPower = 40}); // note: 60, not the usual 40 (stronger, not longer; the user, 2026-12-30): when it misses the aligner it slides round into it, and only then is it seated; at 40 it was still sliding at the timeout and the reset was skipped (runs 349-355)
    telemetry::mark(3010);
    wait_until([] { return elevator::target().arm_deg > 300.0 && arrived(); }, 2500); // note: over 300, as the arm also counts as arrived while it waits at vertical
    slam_preload(16.0); // 16 cm down at full power, to about the depth of 9 from 33.95 (the user, 2026-12-30)
    Score how = kSkillsLoopScore;
    how.wait_ready = false;
    score(how);
    elevator::zero_lift_after_home(config::elevator::kRestLiftCm);
    telemetry::mark(3011);
}

/** From the back score of the second free pin into the red right loader for a pin, as the PAS skills did. Mark 3012. */
void right_loader() {
    wait_arm_forward();
    drive_straight(4.0f, 600, {.minSpeed = 40, .earlyExitRange = 1.5}); // note: rolls on into the next drive (2026-12-31), it stopped here for 0.35 s
    chassis.moveToPoint(118.3, 128.9, 1500, {.minSpeed = 1, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    wait_claw_low();
    lift_to(kLoaderGrabCm); // note: as the left loops (was 3; the user, 2026-12-30)
    pros::delay(150);
    chassis.turnToHeading(-7, 900, {.minSpeed = 1, .earlyExitRange = 3}); // note: was -20, for the curve
    chassis.moveToPoint(135.3, 132.5, 650); // claw on the red right loader (141.6, 133), note: y 132.5 on the new inertial (was 133), straight in, as the cycles (was a moveToPose of 880; 2026-12-31): it crept in at 15 in/s and twice twisted 21-25 deg (runs 410, 412)
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    pull_off_loader(kLoaderLiftDelayMs);
    telemetry::mark(3012);
}

/**
 * One right cycle, front scored (the user, 2026-12-29): left_cycle() on the other side, from the red right loader with a
 * pin round onto x = 120 and down it, front onto red goal 2 at 90 with the arm and lift at `pose`. Then back into the
 * loader for the next pin, or with `last` it grabs the pin and stays there on the loader, for middle_goal()
 * (the user, 2026-12-30). Arm, ram and slam as the left cycles'. Marks 4001-4004.
 */
void right_cycle(Pose pose, bool last = false) {
    pose.arm_deg -= 1.5; // as the left loops' L4 and L5
    chassis.moveToPoint(116, 128.25, 900, {.forwards = false, .minSpeed = 90, .earlyExitRange = 4}); // back off the loader
    after(300, [pose] { elevator::aim(pose); });
    chassis.moveToPoint(120, 113, 1200, {.minSpeed = 100, .earlyExitRange = 3.25}); // swerves round onto the x = 120 line, note: 2.2 in off the wall in PointWeaver
    telemetry::mark(4001);
    chassis.moveToPoint(120, 96, 1200, {.maxSpeed = 37, .minSpeed = 1, .earlyExitRange = last ? 8.75f : 9.75f}); // straight down x = 120, a slow ram as the left loops, note: the first exits 1 in sooner (both were 8; 2026-12-31): odometry reads 1.5-2 in far there, so it sat at 9-9.6 for 0.7 s every run
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.forwards = true, .distance = 7.5, .maxCorrection = 6}); // note: up to 6 in (was 3; the user, 2026-12-31), it needed 2.5 in run 56
    telemetry::mark(4002);
    wait_until(arrived, 1500);
    wait_arm_settled();
    slam_preload(10.0); // as the left loops
    score({.drop_ms = 200, .wait_ready = false, .stay = true});
    telemetry::mark(4003);
    chassis.moveToPoint(121, 125.25, 1200, {.forwards = false, .minSpeed = 70, .earlyExitRange = 4}); // note: 125.25 (was 127), the turn to the loader swings it ~6 in toward the wall, as the left loops' does
    chassis.waitUntil(10);
    elevator::home();
    elevator::zero_lift_after_home(last ? kSinglePinGrabCm : kLoaderGrabCm); // note: as the left loops, 1 cm on the last (was 3; the user, 2026-12-30)
    chassis.turnToHeading(0, 700, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.waitUntilDone();
    wait_claw_low();
    chassis.moveToPoint(135.3, 131, 550); // claw on the red right loader, note: 131 (was 133, 132.5 on the last): where all three grabs of run 58 really were by the new inertial
    chassis.waitUntilDone();
    chassis.pushUntilStopped(true, 45, 550);
    if (last) {
        elevator::close_claw(); // grabs the single pin and stays on the loader, for middle_goal()
    } else {
        pull_off_loader(kLoaderLiftDelayMs);
    }
    telemetry::mark(4004);
}

/**
 * The two right cycles, front scored on red goal 2 at L4 and L5, ending on the right loader with the last pin (the user,
 * 2026-12-30). Marks 4001-4004 each.
 */
void right_cycles() {
    right_cycle(elevator::preset(4, Goal::Alliance, true));
    right_cycle(elevator::preset(5, Goal::Alliance, true), true);
}

/**
 * The last right loader pin onto the middle goal, where the run ends (the user, 2026-12-31): 10 for the pin and 8 for
 * ending there, and the pin only counts if the robot does. Backs off the loader, between red goals 2 and 3 and onto the
 * goal, as skills_no_donut_mid, then pushes on until it stops and keeps pushing as it lets go, without a slam. Marks
 * 5001-5004.
 */
void middle_goal() {
    pull_off_loader(kLoaderLiftDelayMs);
    after(kSlamSwingDelayMs, [] { elevator::aim({22.5, 319.0}, kPreloadSwing); }); // note: 8 deg further down (was 311; the user, 2027-01-01); the user's 23.9 (2026-12-31, on real pins, from 25.4 and 316), less the ~1.5 the lift read high before it was re-zeroed on the way
    chassis.moveToPoint(107.5, 106.5, 1500, {.forwards = false, .minSpeed = 60, .earlyExitRange = 4}); // midway between red goals 2 and 3
    telemetry::mark(5001);
    chassis.moveToPoint(64.9, 64.15, 1500, {.forwards = false, .minSpeed = 60, .earlyExitRange = 30}); // the middle goal at full speed until ~13 in before it (was 100; the user, 2027-01-01), note: 10 in past its centre, on the line through it (was (68.61, 62.32), which the old inertial's drift needed)
    chassis.moveToPoint(64.9, 64.15, 450, {.forwards = false, .maxSpeed = 40, .minSpeed = 20, .earlyExitRange = 18.5}); // brakes the rest of the way, note: ends ~2 in before the goal, and the push seats it; it hit at ~48 in/s, then sat out its 400 ms (runs 83-87)
    chassis.waitUntilDone();
    telemetry::mark(5002);
    chassis.pushUntilStopped(false, kMidPushPower, kMidPushMaxMs);
    chassis.tank(-kMidPushPower, -kMidPushPower, true);
    telemetry::mark(5003);
    wait_until(preload_ready, 800);
    score(kSkillsLastPinScore);
    telemetry::mark(5004);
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
    middle_goal();
}

}
