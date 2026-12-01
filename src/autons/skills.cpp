#include "autons/routine.hpp"
#include "subsystems/side_toggle.hpp"

namespace autons::skills {

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

// skills-full, made in PointWeaver.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

// skills-loop-test/start
void skills_loop_test_start() {
    chassis.setPose(135, 72, -90);
    pros::delay(1000);
    telemetry::mark(1001);
    chassis.moveToPoint(120, 48, 550, {.forwards = false, .maxSpeed = 100}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to the 6 deg exit: run 110 with no floor ran to its timeout parked ~7 deg out.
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
    chassis.donut(0, 900, {.forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(1008);
    chassis.moveToPoint(135.5, 48, 600, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 48), note: Exit 0.5 in with min speed 1, as the match's pin drives: done within half an inch instead of LemLib's 1 in / 200 ms settle (run 110: 0.17-0.21 s tails).
    telemetry::mark(1009);
    chassis.waitUntil(5.83);
    telemetry::mark(1010);
    chassis.cancelMotion();
    telemetry::mark(1011);
    chassis.moveToPoint(135.5, 48, 400, {.maxSpeed = 50, .minSpeed = 1, .earlyExitRange = 0.5}); // last 30%
    telemetry::mark(1012);
    chassis.moveToPoint(120, 48, 400, {.forwards = false}); // goal 1, note: Donut 127/25 (the robot default) with min inner 25 = the slow speed, so it holds the full split to the 6 deg exit: run 110 with no floor ran to its timeout parked ~7 deg out.
    telemetry::mark(1013);
    chassis.waitUntil(0.78);
    telemetry::mark(1014);
    chassis.cancelMotion();
    telemetry::mark(1015);
    chassis.moveToPoint(120, 48, 700, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 95%
    telemetry::mark(1016);
    chassis.waitUntilDone();
    telemetry::mark(1017);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1018);
    chassis.donut(55, 800, {.forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(1019);
    chassis.moveToPoint(118.5, 13, 1450, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(1020);
    chassis.waitUntilDone();
    telemetry::mark(1021);
    pros::delay(150);
    telemetry::mark(1022);
    chassis.turnToHeading(0, 1050, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1023);
    chassis.moveToPose(135.3, 12.75, 0, 800); // claw on red left loader (141.6, 12.8), note: Loader drive cut at 800 ms, about 5 in out (runs 31/34: 5 in out at 0.74-0.77 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout. The 0.2 slowdown is gone: the push makes the gentle contact now.
    telemetry::mark(1024);
    chassis.waitUntilDone();
    telemetry::mark(1025);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(1026);
    pros::delay(250);
    telemetry::mark(1027);
}

// skills-loop-test/left loop
void skills_loop_test_left_loop() {
    chassis.moveToPoint(120, 48, 1200, {.forwards = false}); // goal 1
    telemetry::mark(2001);
    chassis.waitUntil(23.06);
    telemetry::mark(2002);
    chassis.cancelMotion();
    telemetry::mark(2003);
    chassis.moveToPoint(120, 48, 1200, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 40%
    telemetry::mark(2004);
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(2006);
    pros::delay(250);
    telemetry::mark(2007);
    chassis.moveToPoint(125.9, 13, 1150, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle; turn timeout 350 (it always stopped ~2 deg short and ran to its timeout; the loader drive squares it).
    telemetry::mark(2008);
    chassis.waitUntilDone();
    telemetry::mark(2009);
    pros::delay(150);
    telemetry::mark(2010);
    chassis.turnToHeading(0, 350, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(2011);
    chassis.moveToPose(135.3, 12.75, 0, 650); // claw on red left loader (141.6, 12.8), note: Loader drive cut at 650 ms, about 5 in out (runs 31/34: 5 in out at 0.59-0.60 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout.
    telemetry::mark(2012);
    chassis.waitUntilDone();
    telemetry::mark(2013);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(2014);
    pros::delay(250);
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
    telemetry::mark(3005);
    chassis.waitUntil(4.89);
    telemetry::mark(3006);
    chassis.cancelMotion();
    telemetry::mark(3007);
    chassis.moveToPoint(120, 96, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 78%
    telemetry::mark(3008);
    chassis.waitUntilDone();
    telemetry::mark(3009);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3010);
    chassis.donut(0, 850, {.forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(3011);
    chassis.moveToPoint(135.5, 96, 850, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 96), note: Exit 0.5 in with min speed 1, as the match's pin drives: done within half an inch instead of LemLib's 1 in / 200 ms settle (run 110: 0.17-0.21 s tails).
    telemetry::mark(3012);
    chassis.moveToPoint(120, 96, 550, {.forwards = false}); // red goal 2, note: Min inner 25 = the slow speed, so it holds the full split to the 6 deg exit (run 110: all six skills donuts ran to their timeouts, parked 6.6-7 deg out). Donut 1450 ms (was 1200: at 127/25 it needs ~1.35 s to reach 6 deg; run 110 ended 14 deg short and skipped its re-anchor).
    telemetry::mark(3013);
    chassis.waitUntil(2.17);
    telemetry::mark(3014);
    chassis.cancelMotion();
    telemetry::mark(3015);
    chassis.moveToPoint(120, 96, 600, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 86%
    telemetry::mark(3016);
    chassis.waitUntilDone();
    telemetry::mark(3017);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3018);
    chassis.donut(-90, 1450, {.forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(3019);
    chassis.moveToPoint(120, 113.7, 950, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (120, 120), note: Exit 0.5 in with min speed 1, as the match's pin drives: done within half an inch instead of LemLib's 1 in / 200 ms settle (run 110: 0.17-0.21 s tails).
    telemetry::mark(3020);
    chassis.moveToPoint(120, 96, 700, {.forwards = false, .maxSpeed = 65}); // red goal 2
    telemetry::mark(3021);
    chassis.waitUntil(4.6);
    telemetry::mark(3022);
    chassis.cancelMotion();
    telemetry::mark(3023);
    chassis.moveToPoint(120, 96, 550, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 74%
    telemetry::mark(3024);
    chassis.waitUntilDone();
    telemetry::mark(3025);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(3026);
    pros::delay(250);
    telemetry::mark(3027);
    chassis.moveToPoint(124, 131, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle, like the loops' turn spots.
    telemetry::mark(3028);
    chassis.waitUntilDone();
    telemetry::mark(3029);
    pros::delay(150);
    telemetry::mark(3030);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(3031);
    chassis.moveToPose(135.3, 132, 0, 750); // claw on red right loader (141.6, 132), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout.
    telemetry::mark(3032);
    chassis.waitUntilDone();
    telemetry::mark(3033);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(3034);
    pros::delay(250);
    telemetry::mark(3035);
}

// skills-loop-test/right loop
void skills_loop_test_right_loop() {
    chassis.moveToPoint(120, 96, 1050, {.forwards = false}); // red goal 2
    telemetry::mark(4001);
    chassis.waitUntil(23.47);
    telemetry::mark(4002);
    chassis.cancelMotion();
    telemetry::mark(4003);
    chassis.moveToPoint(120, 96, 750, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 40%
    telemetry::mark(4004);
    chassis.waitUntilDone();
    telemetry::mark(4005);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17});
    telemetry::mark(4006);
    pros::delay(250);
    telemetry::mark(4007);
    chassis.moveToPoint(124, 131, 1350, {.minSpeed = 1, .earlyExitRange = 2.5}); // note: Ends 2.5 in early (then the 150 ms settle) instead of waiting for LemLib's settle.
    telemetry::mark(4008);
    chassis.waitUntilDone();
    telemetry::mark(4009);
    pros::delay(150);
    telemetry::mark(4010);
    chassis.turnToHeading(0, 900, {.minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(4011);
    chassis.moveToPose(135.3, 132, 0, 750); // claw on red right loader (141.6, 132), note: Loader drive cut at 750 ms, about 5 in out (runs 31/34: 5 in out at 0.70-0.71 s), then chassis.pushUntilStopped at 45/127 finishes it. Before, LemLib crept the last inches to the timeout.
    telemetry::mark(4012);
    chassis.waitUntilDone();
    telemetry::mark(4013);
    chassis.pushUntilStopped(true, 45, 450);
    telemetry::mark(4014);
    pros::delay(250);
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
    telemetry::mark(5007);
    chassis.waitUntil(13.16);
    telemetry::mark(5008);
    chassis.cancelMotion();
    telemetry::mark(5009);
    chassis.moveToPoint(72, 72, 850, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 10}); // last 65%
    telemetry::mark(5010);
    chassis.waitUntilDone();
    telemetry::mark(5011);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5012);
    chassis.donut(-45, 350, {.forwards = false, .earlyExitRange = 6, .minInner = 25}); // facing point 5
    telemetry::mark(5013);
    chassis.moveToPoint(91.55, 91.55, 1150); // claw on yellow pin (96, 96)
    telemetry::mark(5014);
    chassis.turnToPoint(72, 72, 150, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3}); // facing point 6
    telemetry::mark(5015);
    chassis.moveToPoint(72, 72, 650, {.forwards = false, .maxSpeed = 80}); // goal 0, note: Min inner 25 = the slow speed (run 110: parked 6.6 deg out from 2.34 s and ran to its 2400 ms timeout).
    telemetry::mark(5016);
    chassis.waitUntil(8.29);
    telemetry::mark(5017);
    chassis.cancelMotion();
    telemetry::mark(5018);
    chassis.moveToPoint(72, 72, 1050, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 70%
    telemetry::mark(5019);
    chassis.waitUntilDone();
    telemetry::mark(5020);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5021);
    chassis.donut(135, 2400, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .forwards = false, .earlyExitRange = 6, .minInner = 25});
    telemetry::mark(5022);
    chassis.moveToPoint(52.45, 52.45, 1500); // claw on yellow pin (48, 48)
    telemetry::mark(5023);
    chassis.moveToPoint(72, 72, 700, {.forwards = false, .maxSpeed = 80}); // goal 0
    telemetry::mark(5024);
    chassis.waitUntil(9.95);
    telemetry::mark(5025);
    chassis.cancelMotion();
    telemetry::mark(5026);
    chassis.moveToPoint(72, 72, 900, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 64%
    telemetry::mark(5027);
    chassis.waitUntilDone();
    telemetry::mark(5028);
    chassis.setPoseFromGoal(72, 72, {.distance = 7.17});
    telemetry::mark(5029);
    pros::delay(250);
    telemetry::mark(5030);
    chassis.moveToPoint(28.45, 28.45, 1600); // claw on yellow pin (24, 24), note: Timeout 1600 (was 2400): it gets here at 1.3-1.4 s, overshoots ~1.6 in and creeps back; run 110 crept to within LemLib's 1 in at 1.89 s, run 116 stalled at 1.06 in and sat out the 2400 ms.
    telemetry::mark(5031);
    chassis.moveToPoint(72, 72, 1550, {.forwards = false}); // goal 0, note: Last stop: coasts 100 ms before the goal reset's push (the other goals push straight from the exit).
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
    pros::delay(250);
    telemetry::mark(5039);
}

void run() {
    telemetry::route("skills-full #e34d1fa9");
    skills_loop_test_start();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_left_loop();
    skills_loop_test_transition();
    skills_loop_test_right_loop();
    skills_loop_test_right_loop();
    skills_loop_test_ending();
}

}
