#include "autons/mechanism.hpp"
#include "autons/routine.hpp"

namespace autons::match::default_match {

using namespace mech;

constexpr double kMatchPreloadLiftCm = kPreloadLiftCm + 0.75 * 2.54;

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

// default, made in PointWeaver.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

// red-snacky/main
// Wall pin 1 on goal 1a at kWallPin1LiftCm (17 cm) at the low angle (2026-12-05, was neutral L2's 25.1), still pushed
// down 5 cm before the claw opens.
constexpr double kWallPin1LiftCm = 17.0;
constexpr macros::Pose kWallPin1Pose{kWallPin1LiftCm, subsystems::elevator::constants::kArmScoreLowDeg};

// The last score, wall pin 1 on red goal 2: alliance L4 with the chain bar kFinalL4ArmDeg closer to vertical
// (2026-12-05): 225, was 227.
constexpr double kFinalL4ArmDeg = -2.0; // 225 (2026-12-05: 1 deg, then another)

macros::Pose final_l4_pose() {
    macros::Pose pose = macros::stage(4, kAlliance);
    pose.arm_deg += kFinalL4ArmDeg;
    return pose;
}

void red_snacky_main() {
    pros::delay(800);
    telemetry::mark(1001);
    chassis.moveToPoint(120.5, 95.5, 550, {.forwards = false}); // red goal 2, note: Red goal 2, backing straight up x = 120. Slowdown 0.75 (was 0.5, 0.4 before): it still hit goal 2 at ~25 in/s with the arm already swung back over the goal and tipped back ~20 deg, wheels off the ground for 0.4 s (runs 101-105, video), costing ~0.9 s (the slow part and the reset push ran out). The back-ins that touch at 3-15 in/s never tip. Crimson swings the chain bar to a hover during this back-in, finishes the swing on the goal after the reset, and drops the preload during the donut. Re-seat before the donut: the swing on the goal rocks the robot (run 39: 1.4 in of false odometry travel), so the donut would orbit the wrong goal. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). Donut 1800 ms (the ghost estimate at 127/25: ~1.55 s for ~110 deg); the timeout only matters if it hangs. Donut to 180 faces pin (96, 96). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading. Donut exit: the robot-wide 6 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1002);
    swing_preload(kMatchPreloadLiftCm, kPreloadSwingDegPerS);
    chassis.waitUntil(7.13);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(120.5, 95.5, 1150, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 75%
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1007);
    wait_until(preload_ready, 800);
    slam_preload();
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1008);
    chassis.donut(180, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1009);
    score(kPreloadScore);
    wait_claw_low();
    chassis.moveToPoint(102.3, 95.5, 900, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (96, 96), note: Claw on yellow pin (96, 96). Snapped (robot at 102.3); RedSnacky stopped 0.75 in short, at 103.05, if the grab suffers. Exit 0.5 in: done within half an inch instead of LemLib's settle. Mechanism: wait_homed() before this drive; claw::grab() when within 1 in (clamp in the last inch); then aim(stage(2)) while backing onto the goal. Aim right -1 in (1 in to the robot's left as it drives in; -0.5 still landed a little right, run 126): at +1 the claw closed 1.5-2 in right of the pin (run 121; LemLib turns the robot toward the shifted spot, so the claw moves ~1.6-2x the aim), and the user saw it well right. Tune it on the field. Aim right 0 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1010);
    grab_near(102.3, 95.5);
    chassis.moveToPoint(120, 96, 700, {.forwards = false}); // red goal 2, note: Red goal 2 again. Mechanism: wait until the chain bar arrives before the donut so it doesn't lever the goal off; score during the donut. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). This one walked off goal 2 at 127/35 (run 53: 7.2 -> 11 in from its centre). Run 39 hung here after a crooked seat (p2 arrived 24 deg off). Faces pin (120, 120). Donut 1450 ms (was 1300: run 107 took 1.13 s, and the PD may wait on LemLib 3 deg / 150 ms exit). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading. Donut exit: the robot-wide 6 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1011);
    macros::aim(cup_pin_1_pose());
    chassis.waitUntil(7.08);
    telemetry::mark(1012);
    chassis.cancelMotion();
    telemetry::mark(1013);
    chassis.moveToPoint(120, 96, 300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 60%
    telemetry::mark(1014);
    chassis.waitUntilDone();
    telemetry::mark(1015);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1016);
    chassis.donut(-90, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1017);
    score(kCupPin1Score);
    wait_claw_low();
    chassis.moveToPoint(119.15, 113.7, 900, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (120, 120), note: Claw on yellow pin (120, 120). Snapped (robot at 113.7); RedSnacky stopped 0.75 in short, at 112.95, if the grab suffers. Mechanism: wait_homed() before the drive; claw::grab() within the last inch; the 100 ms lets the pneumatics bite before the arm whips back; then aim(stage(3)) while backing. Aim right -1 in (1 in to the robot's left as it drives in; -0.5 still landed a little right, run 126): at +1 the claw closed 1.5-2 in right of the pin (run 121; LemLib turns the robot toward the shifted spot, so the claw moves ~1.6-2x the aim), and the user saw it well right. Tune it on the field. Aim right 0 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1018);
    grab_near(119.15, 113.7);
    chassis.waitUntilDone();
    telemetry::mark(1019);
    pros::delay(100);
    telemetry::mark(1020);
    chassis.moveToPoint(120, 96, 550, {.forwards = false}); // red goal 2, note: Red goal 2, third pin. Slowdown 0.7 (was 0.6: run 99 hit the goal at 24 in/s with the L3 swing landing in the push, which rocked it so the reset never saw it still and was skipped). Re-seat before the donut: puts the pose back on goal 2 even when the reset was skipped (run 99: 1.1 in off, so the wall-pin-5 drive came in too close, got no heading correction and ended 4 in low, 18 deg off). Mechanism: score during the donut, then wait until the claw is low before driving at the wall. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). Donut 1450 ms (was 1300: run 107 took 1.15 s, and the PD may wait on LemLib 3 deg / 150 ms exit), so a start 10-15 deg late still finishes. Donut to 0 faces the wall pin. Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit hold 80 ms: keeps the donut PID and its push into the goal running past the exit until under 20 deg/s, so it stops on the post instead of sliding 0.5-0.7 in off it (run 118), which put the claw off the wall pin on the short wall-pin drive. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading. Donut exit: the robot-wide 6 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1021);
    macros::aim(cup_pin_2_pose());
    chassis.waitUntil(5.31);
    telemetry::mark(1022);
    chassis.cancelMotion();
    telemetry::mark(1023);
    chassis.moveToPoint(120, 96, 400, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 70%
    telemetry::mark(1024);
    chassis.waitUntilDone();
    telemetry::mark(1025);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1026);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1027);
    chassis.donut(0, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1028);
    score(kCupPin2Score);
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 97, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 96), note: Claw on wall pin 5. Turns toward goal 1a right away: with its nose ~1 in from the wall, the turn runs a corner into the wall and the wall cups (on purpose: it levers the pin out of its holder). Mechanism: aim_lift({6 cm, 30 deg}) before the drive; claw grab on arrival; aim(stage(2, neutral)) during the turn and the drive to goal 1a. Into the wall at 100/127 (the user, after trying 127): min speed 100 so the drive doesn't slow toward the pin, then push on at 100/127 until it stops against the wall (up to 400 ms); the claw only seats on the wall pin when the robot rams the wall (run 126). Aim right -1 in, as the cup-pins (the user); on this ~8 in drive LemLib barely steers (it stops steering inside 7.5 in), so tune it from the log. Ram 80/127 (min speed 80, push 80) (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1029);
    chassis.waitUntilDone();
    telemetry::mark(1030);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(1031);
    grab_wait();
    // The route ends here (2026-12-05): wall pin 1 goes on red goal 2 (alliance) at L4, the level above cup pin 2, then
    // the score homes and nothing else runs. (Goal 1a and wall pin 2 are cut.) Straight back from the wall, as skills.
    chassis.moveToPoint(120, 96, 400, {.forwards = false}); // red goal 2
    telemetry::mark(1032);
    macros::aim(final_l4_pose());
    chassis.waitUntil(2.17);
    telemetry::mark(1033);
    chassis.cancelMotion();
    telemetry::mark(1034);
    chassis.moveToPoint(120, 96, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 86%
    telemetry::mark(1035);
    chassis.waitUntilDone();
    telemetry::mark(1036);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1037);
    score(Score{}); // open, then home with the lift held until the arm is past 180
    telemetry::mark(1038);
    // Then (2026-12-05): forward off the goal to x = 130, turn to face the wall at heading 90, and drive
    // forward along it to be level with the loader (no turn at the end).
    chassis.moveToPoint(130, 96, 800, {.minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    chassis.turnToHeading(90, 800, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPoint(130, 14.25, 2500, {.minSpeed = 1, .earlyExitRange = 0.5}); // level with the loader
}

void red_snacky_mirror_main() {
    pros::delay(800);
    telemetry::mark(1001);
    chassis.moveToPoint(95.5, 120.5, 550, {.forwards = false});
    telemetry::mark(1002);
    swing_preload(kMatchPreloadLiftCm, kPreloadSwingDegPerS);
    chassis.waitUntil(7.13);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(95.5, 120.5, 1150, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1007);
    wait_until(preload_ready, 800);
    slam_preload();
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40});
    telemetry::mark(1008);
    chassis.donut(90, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1009);
    score(kPreloadScore);
    wait_claw_low();
    chassis.moveToPoint(96.5, 102.3, 900, {.minSpeed = 1, .earlyExitRange = 0.5});
    telemetry::mark(1010);
    grab_near(96.5, 102.3);
    chassis.moveToPoint(96, 120, 700, {.forwards = false});
    telemetry::mark(1011);
    macros::aim(cup_pin_1_pose());
    chassis.waitUntil(7.08);
    telemetry::mark(1012);
    chassis.cancelMotion();
    telemetry::mark(1013);
    chassis.moveToPoint(96, 120, 300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1014);
    chassis.waitUntilDone();
    telemetry::mark(1015);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1016);
    chassis.donut(0, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1017);
    score(kCupPin1Score);
    wait_claw_low();
    chassis.moveToPoint(113.7, 120.85, 900, {.minSpeed = 1, .earlyExitRange = 0.5});
    telemetry::mark(1018);
    grab_near(113.7, 120.85);
    chassis.waitUntilDone();
    telemetry::mark(1019);
    pros::delay(100);
    telemetry::mark(1020);
    chassis.moveToPoint(96, 120, 550, {.forwards = false});
    telemetry::mark(1021);
    macros::aim(cup_pin_2_pose());
    chassis.waitUntil(5.31);
    telemetry::mark(1022);
    chassis.cancelMotion();
    telemetry::mark(1023);
    chassis.moveToPoint(96, 120, 400, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1024);
    chassis.waitUntilDone();
    telemetry::mark(1025);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1026);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40});
    telemetry::mark(1027);
    chassis.donut(-90, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1028);
    score(kCupPin2Score);
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(95, 135.5, 650, {.minSpeed = 80, .earlyExitRange = 0.5});
    telemetry::mark(1029);
    chassis.waitUntilDone();
    telemetry::mark(1030);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(1031);
    grab_wait();
    // The route ends here (2026-12-05): wall pin 1 goes on red goal 2 (alliance) at L4, the level above cup pin 2, then
    // the score homes and nothing else runs. (Goal 1a and wall pin 2 are cut.) Straight back from the wall, as skills.
    chassis.moveToPoint(96, 120, 400, {.forwards = false}); // red goal 2
    telemetry::mark(1032);
    macros::aim(final_l4_pose());
    chassis.waitUntil(2.17);
    telemetry::mark(1033);
    chassis.cancelMotion();
    telemetry::mark(1034);
    chassis.moveToPoint(96, 120, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 86%
    telemetry::mark(1035);
    chassis.waitUntilDone();
    telemetry::mark(1036);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1037);
    score(Score{}); // open, then home with the lift held until the arm is past 180
    telemetry::mark(1038);
    // Then (2026-12-05): forward off the goal to y = 130, turn to face the wall at heading 180, and drive
    // forward along it to be level with the loader (no turn at the end).
    chassis.moveToPoint(96, 130, 800, {.minSpeed = 1, .earlyExitRange = 0.5});
    chassis.waitUntilDone();
    chassis.turnToHeading(180, 800, {.minSpeed = 1, .earlyExitRange = 3});
    chassis.moveToPoint(14.25, 130, 2500, {.minSpeed = 1, .earlyExitRange = 0.5}); // level with the loader
}

void run() {
    telemetry::route("default #760e43da");
    chassis.setPose(135.4, 72, 90);
    // No drop_at_deadline (2026-12-05): the last wall pin stays clamped at the end.
    grab_now();
    flick_side_toggles();
    red_snacky_main();
}

void run_mirror() {
    telemetry::route("default mirror");
    chassis.setPose(72, 135.4, 180);
    // No drop_at_deadline (2026-12-05): the last wall pin stays clamped at the end.
    grab_now();
    flick_side_toggles();
    red_snacky_mirror_main();
}

}
