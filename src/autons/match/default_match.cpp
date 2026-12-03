#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include <cmath>
#include <cstdint>

namespace autons::match::default_match {

using namespace mech;

namespace {

constexpr int kNeutral = 1;

void score_preload() {
    mech::score_preload(0.0);
}

}

// Wall pin 2: the chain bar 1.5 deg higher than raise_for_wall_pin()'s 29.
void raise_for_wall_pin_2() {
    namespace constants = subsystems::elevator::constants;
    subsystems::elevator::arm_pivot::move_to(constants::arm_deg_to_motor_deg(29.0 + 1.5 + constants::kArmSlackAdjustmentDeg));
}

// The 15 s cutoff, from the auton's start (autons::auton_start_ms(), before its setup and log file), whatever the route
// is doing: at kHoldAtMs the lift and chain bar stop where they are and hold (macros::stop(), which also cancels any
// wait or swing still running), so the arm is still when, at kDropAtMs, the claw opens and the last pin drops (20 ms
// before 15 s; the solenoid takes ~15-20 ms to switch). delay_until wakes on the exact 1 ms tick.
constexpr std::uint32_t kHoldAtMs = 14900;
constexpr std::uint32_t kDropAtMs = 14980;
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

// A stage on the neutral goal, with the neutral goal's lift offset constants::kNeutralLiftTrimCm lower than the usual
// 7 cm (0.75 in less, 2026-12-02).
macros::Pose neutral_stage(int level) {
    macros::Pose pose = macros::stage(level, kNeutral);
    pose.lift_cm -= subsystems::elevator::constants::kNeutralLiftTrimCm;
    return pose;
}

// The final wall pin's L3 on the neutral goal: the neutral lift, kNeutralL3LowerCm (2 cm) lower, and the chain bar at
// kNeutralL3ArmDeg (221) instead of 228 (the fast swing overshoots).
macros::Pose final_wall_pin_l3() {
    namespace constants = subsystems::elevator::constants;
    macros::Pose pose = neutral_stage(3);
    pose.lift_cm -= constants::kNeutralL3LowerCm;
    pose.arm_deg = constants::kNeutralL3ArmDeg;
    return pose;
}

// Cup pin 1's score: alliance L2, kCupPin1LowerCm lower (2026-12-03).
constexpr double kCupPin1LowerCm = 1.0;
macros::Pose cup_pin_1_stage() {
    macros::Pose pose = macros::stage(2);
    pose.lift_cm -= kCupPin1LowerCm;
    return pose;
}

// Cup pin 2's score: as score() (arm still, open, kDropMs), but its home lowers the lift once the arm has swung back
// past kCupPin2LowerBelowArmDeg instead of home_then_lower()'s 180: the lift is high (alliance L3, 34 cm at 312), so it
// starts down sooner.
constexpr double kCupPin2LowerBelowArmDeg = 260.0;
constexpr std::uint32_t kCupPin2LowerMaxWaitMs = 1500;
// Drop times (claw open -> home) for the two cup pins. Cup pin 2 sits higher (alliance L3, 34 cm at 312), which is
// less stable, so it gets slightly longer for the pin to fall clear.
constexpr std::uint32_t kCupPin1DropMs = 75;
constexpr std::uint32_t kCupPin2DropMs = 100;
// Cup pin 2's swing to alliance L3 goes in two moves (2026-12-03): the chain bar to vertical (180) first, hangs there
// kCupPin2HangMs once it's within 5 deg, then swings on to 312 (macros::aim_via).
constexpr std::uint32_t kCupPin2HangMs = 100;
void score_cup_pin_2() {
    wait_until([] { return macros::target_now().arm_deg > 200.0; }, 1500); // past the hang at vertical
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

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

// default, made in PointWeaver.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

// red-snacky/main
void red_snacky_main() {
    pros::delay(800);
    telemetry::mark(1001);
    chassis.moveToPoint(120.5, 95.5, 550, {.forwards = false}); // red goal 2, note: Red goal 2, backing straight up x = 120. Slowdown 0.75 (was 0.5, 0.4 before): it still hit goal 2 at ~25 in/s with the arm already swung back over the goal and tipped back ~20 deg, wheels off the ground for 0.4 s (runs 101-105, video), costing ~0.9 s (the slow part and the reset push ran out). The back-ins that touch at 3-15 in/s never tip. Crimson swings the chain bar to a hover during this back-in, finishes the swing on the goal after the reset, and drops the preload during the donut. Re-seat before the donut: the swing on the goal rocks the robot (run 39: 1.4 in of false odometry travel), so the donut would orbit the wrong goal. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). Donut 1800 ms (the ghost estimate at 127/25: ~1.55 s for ~110 deg); the timeout only matters if it hangs. Donut to 180 faces pin (96, 96). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading. Donut exit: the robot-wide 6 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1002);
    swing_preload(kPreloadLiftCm, kPreloadSwingDegPerS);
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
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1008);
    chassis.donut(180, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1009);
    score_preload();
    wait_claw_low();
    chassis.moveToPoint(102.3, 95.5, 900, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (96, 96), note: Claw on yellow pin (96, 96). Snapped (robot at 102.3); RedSnacky stopped 0.75 in short, at 103.05, if the grab suffers. Exit 0.5 in: done within half an inch instead of LemLib's settle. Mechanism: wait_homed() before this drive; claw::grab() when within 1 in (clamp in the last inch); then aim(stage(2)) while backing onto the goal. Aim right -1 in (1 in to the robot's left as it drives in; -0.5 still landed a little right, run 126): at +1 the claw closed 1.5-2 in right of the pin (run 121; LemLib turns the robot toward the shifted spot, so the claw moves ~1.6-2x the aim), and the user saw it well right. Tune it on the field. Aim right 0 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1010);
    grab_near(102.3, 95.5);
    chassis.moveToPoint(120, 96, 700, {.forwards = false}); // red goal 2, note: Red goal 2 again. Mechanism: wait until the chain bar arrives before the donut so it doesn't lever the goal off; score during the donut. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). This one walked off goal 2 at 127/35 (run 53: 7.2 -> 11 in from its centre). Run 39 hung here after a crooked seat (p2 arrived 24 deg off). Faces pin (120, 120). Donut 1450 ms (was 1300: run 107 took 1.13 s, and the PD may wait on LemLib 3 deg / 150 ms exit). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading. Donut exit: the robot-wide 6 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1011);
    macros::aim(cup_pin_1_stage());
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
    score(kCupPin1DropMs);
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
    macros::aim_via(macros::stage(3), subsystems::elevator::constants::kArmVerticalDeg, kCupPin2HangMs); // alliance L3 (34 at 312), via vertical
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
    score_cup_pin_2(); // the lift starts down once the arm is back past 260
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 97, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 96), note: Claw on wall pin 5. Turns toward goal 1a right away: with its nose ~1 in from the wall, the turn runs a corner into the wall and the wall cups (on purpose: it levers the pin out of its holder). Mechanism: aim_lift({6 cm, 30 deg}) before the drive; claw grab on arrival; aim(stage(2, neutral)) during the turn and the drive to goal 1a. Into the wall at 100/127 (the user, after trying 127): min speed 100 so the drive doesn't slow toward the pin, then push on at 100/127 until it stops against the wall (up to 400 ms); the claw only seats on the wall pin when the robot rams the wall (run 126). Aim right -1 in, as the cup-pins (the user); on this ~8 in drive LemLib barely steers (it stops steering inside 7.5 in), so tune it from the log. Ram 80/127 (min speed 80, push 80) (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1029);
    chassis.waitUntilDone();
    telemetry::mark(1030);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(1031);
    grab_wait();
    chassis.turnToPoint(120, 48, 750, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3}); // facing point 7
    telemetry::mark(1032);
    macros::aim(neutral_stage(2));
    chassis.moveToPoint(122.5, 48, 1200, {.forwards = false, .maxSpeed = 103, .minSpeed = 35, .earlyExitRange = 11}); // goal 1, note: Neutral goal 1a. Max 100: run 39 tipped back 13 deg braking from ~61 in/s with the lift at 27 cm (run 37 hit the goal at ~60 in/s and tipped 32 deg). Slowed for the last ~22 in (0.45). Exit 11 (not 8): goal 1a is touched ~2.5 in early, so the slow part ends before the touch and the reset's 40/127 push seats it. Crimson keeps the lift at L2 height on the fast part and raises it after the slow part starts. Donut 127/25, the robot default (127/25 at every goal, 2026-11-29; it was 127/35 here: goal 1a's seat twists the robot 7-18 deg and the outer side can jam on the post, and the one 127/25 donut here jammed in run 99, before the aim offset centred the seat). Check it on the goal 1a bench. Min inner 25 (only if the PD is taken off). Donut to face wall pin 4: 84-91 deg after the twist, 1600 ms (at 1250 runs 51 and 53 were still 6 deg short). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Aim +2.5 in x (drive at (122.5, 48); the reset and donut stay on the goal): every run the post met the robot ~2.5 in right of the notch although odometry aimed straight (runs 39-105), so the donut walked off (pivot ~2 in right) or jammed (~4 in right). Tune it from the p7 reset: once centred, its x correction reads the real miss. Exit hold 80 ms: keeps the donut PID and its push into the goal running past the exit until under 20 deg/s, so it stops on the post instead of sliding 0.5-0.7 in off it (run 118), which put the claw off the wall pin on the short wall-pin drive. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading. Donut exit: the robot-wide 6 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(1033);
    chassis.waitUntil(30.35); // 3 in more at up to 100 before the slow part (was 27.35)
    telemetry::mark(1034);
    chassis.cancelMotion();
    telemetry::mark(1035);
    chassis.moveToPoint(122.5, 48, 1000, {.forwards = false, .maxSpeed = 55, .minSpeed = 1, .earlyExitRange = 11}); // last 45%
    telemetry::mark(1036);
    chassis.waitUntilDone();
    telemetry::mark(1037);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1038);
    chassis.donut(0, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1039);
    score(kDropMs, 5.0); // wall pin 1: lift 5 cm down onto the post, then the drop
    wait_claw_low();
    raise_for_wall_pin_2();
    chassis.moveToPoint(135.5, 48, 650, {.minSpeed = 80, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 48), note: Claw on wall pin 4 (141.8, 48). Mechanism: wait for the home before the drive (the claw can't come down on the wall); claw grab on arrival; aim(stage(3, neutral)) while backing. Into the wall at 100/127 (the user, after trying 127): min speed 100 so the drive doesn't slow toward the pin, then push on at 100/127 until it stops against the wall (up to 400 ms); the claw only seats on the wall pin when the robot rams the wall (run 126). Straight along +X on y = 48, the donut(0) line (2026-12-03): the old y = 49 made LemLib yaw on the way in. Ram 80/127 (min speed 80, push 80).
    telemetry::mark(1040);
    chassis.waitUntilDone();
    telemetry::mark(1041);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(1042);
    grab_wait();
    chassis.moveToPoint(120, 48, 500, {.forwards = false}); // goal 1, note: Neutral goal 1a again, 15 in back from the wall pin: most of it slowed (the slow part has to start 2 in before its exit line). Mechanism: score (wait arrived, drop). The 250 ms is the scoring dwell; the auton ends here.
    telemetry::mark(1043);
    macros::aim(final_wall_pin_l3()); // neutral L3, chain bar 221 like alliance L3
    chassis.waitUntil(5.43);
    telemetry::mark(1044);
    chassis.cancelMotion();
    telemetry::mark(1045);
    chassis.moveToPoint(120, 48, 250, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 65%
    telemetry::mark(1046);
    chassis.waitUntilDone();
    telemetry::mark(1047);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1048);
    release_when_arrived();
    pros::delay(250);
    telemetry::mark(1049);
}

// red_snacky_main mirrored across y = x for the other red quadrant: red goal 3 (96, 120), neutral goal (48, 120),
// wall pins (96, 141.8) and (48, 141.8). (x, y) -> (y, x), heading -> -90 - heading. The robot-relative aim offsets
// (the first wall pin 1 in to the robot's left, the last wall pin straight along the donut line, the neutral goal 2.5 in right) stay on the same side of the
// robot instead of flipping with the mirror. Telemetry marks are the original's.
void red_snacky_mirror_main() {
    pros::delay(800);
    telemetry::mark(1001);
    chassis.moveToPoint(95.5, 120.5, 550, {.forwards = false});
    telemetry::mark(1002);
    swing_preload(kPreloadLiftCm, kPreloadSwingDegPerS);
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
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40});
    telemetry::mark(1008);
    chassis.donut(90, 1650, {.forwards = false, .slowSpeed = 29, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1009);
    score_preload();
    wait_claw_low();
    chassis.moveToPoint(96.5, 102.3, 900, {.minSpeed = 1, .earlyExitRange = 0.5});
    telemetry::mark(1010);
    grab_near(96.5, 102.3);
    chassis.moveToPoint(96, 120, 700, {.forwards = false});
    telemetry::mark(1011);
    macros::aim(cup_pin_1_stage());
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
    score(kCupPin1DropMs);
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
    macros::aim_via(macros::stage(3), subsystems::elevator::constants::kArmVerticalDeg, kCupPin2HangMs); // alliance L3 (34 at 312), via vertical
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
    score_cup_pin_2(); // the lift starts down once the arm is back past 260
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(95, 135.5, 650, {.minSpeed = 80, .earlyExitRange = 0.5});
    telemetry::mark(1029);
    chassis.waitUntilDone();
    telemetry::mark(1030);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(1031);
    grab_wait();
    chassis.turnToPoint(48, 120, 750, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1032);
    macros::aim(neutral_stage(2));
    chassis.moveToPoint(48, 122.5, 1200, {.forwards = false, .maxSpeed = 103, .minSpeed = 35, .earlyExitRange = 11});
    telemetry::mark(1033);
    chassis.waitUntil(30.35); // 3 in more at up to 100 before the slow part (was 27.35)
    telemetry::mark(1034);
    chassis.cancelMotion();
    telemetry::mark(1035);
    chassis.moveToPoint(48, 122.5, 1000, {.forwards = false, .maxSpeed = 55, .minSpeed = 1, .earlyExitRange = 11});
    telemetry::mark(1036);
    chassis.waitUntilDone();
    telemetry::mark(1037);
    chassis.setPoseFromGoal(48, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1038);
    chassis.donut(-90, 1400, {.forwards = false, .slowSpeed = 27, .earlyExitRange = 10, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1039);
    score(kDropMs, 5.0); // wall pin 1: lift 5 cm down onto the post, then the drop
    wait_claw_low();
    raise_for_wall_pin_2();
    chassis.moveToPoint(48, 135.5, 650, {.minSpeed = 80, .earlyExitRange = 0.5});
    telemetry::mark(1040);
    chassis.waitUntilDone();
    telemetry::mark(1041);
    chassis.pushUntilStopped(true, 80, 350);
    telemetry::mark(1042);
    grab_wait();
    chassis.moveToPoint(48, 120, 500, {.forwards = false});
    telemetry::mark(1043);
    macros::aim(final_wall_pin_l3()); // neutral L3, chain bar 221 like alliance L3
    chassis.waitUntil(5.43);
    telemetry::mark(1044);
    chassis.cancelMotion();
    telemetry::mark(1045);
    chassis.moveToPoint(48, 120, 250, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1046);
    chassis.waitUntilDone();
    telemetry::mark(1047);
    chassis.setPoseFromGoal(48, 120, {.distance = 7.17});
    telemetry::mark(1048);
    release_when_arrived();
    pros::delay(250);
    telemetry::mark(1049);
}

void run() {
    telemetry::route("default #760e43da");
    chassis.setPose(135.4, 72, 90);
    drop_at_deadline();
    grab_now();
    flick_side_toggles();
    red_snacky_main();
}

void run_mirror() {
    telemetry::route("default mirror");
    chassis.setPose(72, 135.4, 180); // (135.4, 72, 90) mirrored
    drop_at_deadline();
    grab_now();
    flick_side_toggles();
    red_snacky_mirror_main();
}

}
