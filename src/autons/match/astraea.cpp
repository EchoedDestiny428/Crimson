#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/units.hpp"
#include <cmath>

namespace autons::match::astraea {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

void run() {
    telemetry::route("astraea");
    chassis.setPose(135.4, 73.5, 180); // the default's x, 1.5 in up the wall, facing blue
    grab_now();
    elevator::set_arm_min_power(30); // a gentler minimum push than 45
    elevator::set_arm_active_hold(true); // gravity feedforward and a stiff spring at the target instead of braking
    telemetry::mark(2001);
    subsystems::side_toggle::spin_staggered(-127, 200, 400); // left now, right 200 ms later, 400 ms in all
    telemetry::mark(2002);

    // Preload from the front onto red goal 2, square to it on the x = 119 line: to (119, 80), turn to face +Y (-90), straight in
    // to (119, 88), where the claw (chainbar 48 deg, lift 3 in up to hover) is over the goal; then the lift down and the
    // claw opens.
    elevator::aim({util::in_to_cm(6.5), 48.0}); // hover 6.5 in up (2026-12-14; was 3)
    chassis.moveToPoint(119, 80, 800); // ~17 in, turning ~23 deg; stops there (timeouts trimmed 2026-12-14)
    chassis.turnToHeading(-90, 450);                                           // ~67 deg
    // 9 in straight in to (119, 89) (2026-12-14). At least 20 power to within 0.3 in, then a brake: LemLib's own exit
    // (inside 1 in for 200 ms, where its push is ~9) stopped it up to an inch short, so 88 and 88.5 ended the same.
    chassis.moveToPoint(119, 89, 600, {.minSpeed = 20, .earlyExitRange = 0.3});
    chassis.waitUntilDone();
    left_motors.brake();
    right_motors.brake();
    telemetry::mark(2003);
    elevator::park_arm(43.0); // the chainbar down with the slam, 48 -> 43 (2 deg more than 45, 2026-12-14)
    slam_preload(); // forced down at the lift's down power until it stalls on the post (2026-12-14), not just dropped
    release_when_arrived(); // only once the slam is down
    telemetry::mark(2004);
    pros::delay(200);
    // Back to (119.82, 78.91) (2026-12-14): (119, 79.65) shifted 1.1 in right of the 312 line, where the turn to 312
    // left the robot every run (1.10-1.20 in left of it, runs 249-251); 17 in from the goal, clear of it (the turn
    // clipped it from 13.6 in). Before: the driver line (run 188, 2026-12-13) starts at (120.8, 82.2), and the turn slides the
    // robot off-centre: from (118.3, 81.63) runs 113/115 started the line at (120.7-120.8, 80.8), (+2.45, -0.82) for
    // the 50 deg turn to 320; the 55 deg turn to 325 about 10% more.
    chassis.moveToPoint(119.82, 78.91, 700, {.forwards = false}); // ~10 in back; stops there
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Wall pin, the centre one of three, the claw's right side just missing the nearest and catching the centre one's
    // right side. The claw only pokes past the drivetrain at an angle, and the window is narrow: too deep (head-on) and
    // the right front sticks on the nearest pin at low speed; too shallow and it knocks the centre pin over at speed.
    // So (2026-12-14): 5 deg shallower, heading 320 (the old 320 line grabbed with the claw 2.2 in left), the last part
    // slow, and the heading held, not steered at a point (near the end a point drive turns a sideways miss into an
    // angle: 0.5 in off at 7 in out is 4 deg). The claw ends where the 325 line had it, (142.29, 98.48) (reach 9.57 in
    // at arm 55): the robot's centre to (134.96, 92.33) along 320. Arm 49 with the lift forced down.
    // 0.5 deg shallower again (2026-12-14), 319.5, the claw end kept: the centre to (135.01, 92.26). After the brake it
    // turns forcefully to face the claw's end point (so the claw runs straight at it from wherever it stopped), then
    // pushes holding that heading.
    elevator::aim({0.0, 49.0}); // 49 (2026-12-14; was 45), the lift at 0: it lifts only after the grab
    elevator::set_lift_power(-127); // forced down open-loop through the drive (2026-12-14), until the carry lift after the grip
    // One moveToPose from the back-off all the way in, at most 60, the claw open, arriving facing 315 (2026-12-14; no
    // stop, open, realign or push). Deep: the claw aimed at (142.29, 98.48), ~2 in past where it grabbed in runs
    // 249-251 (~(140.8, 97.1)), so the robot's centre at (136.08, 92.27) (reach 8.78 in at arm 48; 8.39 at 45, so it ends 0.4 in less deep);
    // 2 in deeper along 315 again (2026-12-14), (137.49, 93.68); then 2 in more Y only, (137.49, 95.68), so the swing
    // starts deep enough to work. Chained (2026-12-14) into a swing on the left side
    // (right side locked) to 350 (was 330), pushing the left side into the wall, then the grab, then the same swing back to 315.
    chassis.moveToPose(137.49, 95.68, 315, 1400, {.maxSpeed = 60, .minSpeed = 20, .earlyExitRange = 1}); // ~21 in, curving from facing +Y onto 315
    chassis.swingToHeading(350, lemlib::DriveSide::RIGHT, 600, {.direction = lemlib::AngularDirection::CW_CLOCKWISE}); // 350 (2026-12-14; was 330)
    chassis.waitUntilDone();
    grab_now(); // the lift still forced down at 127 until the carry lift after the grip
    telemetry::mark(2006);
    pros::delay(100); // let the claw grip before swinging back
    chassis.swingToHeading(315, lemlib::DriveSide::RIGHT, 600, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE}); // the left side back
    chassis.waitUntilDone();

    // Pull back straight down the same line to where it crosses x = 119, (119, 78.59); turn to face +Y (-90) and score
    // the wall pin from the front on top of the preload (2026-12-14): the arm straight out at 90, the claw 6 in above
    // where L1 puts it (the wall pin is grabbed low). L1 (lift 9.50 cm, arm 315, real 320) has the claw 30 cos 40 =
    // 22.98 cm below the pivot, so 13.48 cm below its height at lift 0; +6 in is 1.76 cm above. At 90 (real 95) the
    // claw is 2.61 cm above the pivot, so lift 0 already has it 0.85 cm high; the lift 1 in up on top of that
    // (2026-12-14). The claw reaches 2.33 in further at
    // 90 than at the preload's 48, so it stops that much short of (119, 88): (119, 85.67). Then the claw opens.
    chassis.moveToPoint(119, 78.59, 800, {.forwards = false}); // ~18.6 in back along the line
    elevator::aim({util::in_to_cm(1.0), 90.0});
    chassis.waitUntilDone();
    telemetry::mark(2007);
    chassis.turnToHeading(-90, 450); // ~50 deg
    chassis.moveToPoint(119, 85.67, 550); // ~7 in straight in
    chassis.waitUntilDone();
    telemetry::mark(2008);
    release_when_arrived();
    telemetry::mark(2009);
    pros::delay(200);

    // Wall pin 2, at (141.8, 48): the driver line mirrored across y = 72. Back from the front score to (120.8, 61.8), turn to
    // 35, then straight at full speed to (134.2, 52.4); same three-way grab.
    chassis.moveToPoint(123.01, 64.74, 900, {.forwards = false}); // ~21 in back from the front score, facing +Y (off the 40.5 line as wall pin 1)
    chassis.waitUntilDone();
    telemetry::mark(2010);
    elevator::aim({0.0, 49.0}); // 49 (2026-12-14; was 45), the lift at 0: it lifts only after the grab
    elevator::set_lift_power(-127); // forced down open-loop through the drive (2026-12-14), until the carry lift after the grip
    // As wall pin 1, 5.5 deg shallower at 40.5 with the claw where the 35 line had it, (143.43, 47.16): the centre to
    // (136.15, 53.38).
    chassis.turnToHeading(40.5, 500);
    claw_to_slowing(136.15, 53.38, [] { return 0.0f; }, 900, 11.0, 0, 0, 80); // full speed to 11 in short, hard brake
    const double pin2_heading = face_point(143.43, 47.16, 350, -1.0); // facing the claw's end point, 1 deg left of it as wall pin 1
    push_straight(pin2_heading, 20, 1200); // at 20 holding that heading until it's all the way in
    grab_now();
    telemetry::mark(2011);
    pros::delay(100); // let the claw grip
    elevator::set_arm_min_power(-1); // back to the usual minimum push
    elevator::set_arm_active_hold(false);
    // Stops here for now (2026-12-13).
}

// Wall pin 1 grab test (2026-12-14), slot 1: from (120, 72) facing +Y straight to the grab, near head-on so the rails
// pass outside the neighbouring pins. The drivetrain is two 2.5 in rails 8 in apart with the 4 in claw between them,
// its grip centre 2.5 in past the rail fronts at arm 49 (reach 8.9 in). Modelled clearances: at 356 the rails and jaws
// pass both neighbours by ~0.6 in, and the robot's back clears red goal 2 by ~1 in; red goal 2 sits on a head-on line,
// so the curve stays low (staging at (130.5, 86) facing 330, well below the goal) and turns onto 356 only in the last
// ~10 in. The claw ends on the centre pin at ~(140.8, 97.0) (the logged grabs, runs 247-251): the centre at
// (131.94, 96.08). Then the grab, and it stops.
void run_pin_test() {
    telemetry::route("pintest");
    chassis.setPose(120, 72, -90);
    elevator::open_claw();
    elevator::set_arm_min_power(30);
    elevator::set_arm_active_hold(true);
    elevator::aim({0.0, 49.0});
    elevator::set_lift_power(-127); // forced down open-loop until the carry lift after the grip
    telemetry::mark(3001);
    // Turn to face the staging point first, then straight there: a moveToPose from facing +Y drove at its carrot,
    // nearly straight up, and the claw (2.5 in past the rails) ran into red goal 2 before the curve (2026-12-14).
    chassis.turnToPoint(130.5, 86, 500); // ~37 deg right, to ~307
    chassis.moveToPoint(130.5, 86, 900, {.minSpeed = 30, .earlyExitRange = 2}); // ~17.5 in diagonally, claw away from the goal
    chassis.moveToPose(131.94, 96.08, 356, 1400, {.lead = 0.3, .maxSpeed = 40}); // ~10 in onto the pin, slow
    chassis.waitUntilDone();
    telemetry::mark(3002);
    grab_now();
    pros::delay(300);
    telemetry::mark(3003);
    elevator::set_arm_min_power(-1);
    elevator::set_arm_active_hold(false);
}

}
