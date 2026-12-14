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
    // The whole path redone (2026-12-14) from the user's measurements, taken in a frame with (72, 72) at (135.4, 72) and
    // heading 0 facing blue (our 180): field (x, y, h) = (207.4 - x, 144 - y, h + 180).
    chassis.setPose(135.4, 78, 180); // the default's x, 6 in up the wall (was 2.75), facing blue
    grab_now();
    elevator::set_arm_min_power(30); // a gentler minimum push than 45
    elevator::set_arm_active_hold(true); // gravity feedforward and a stiff spring at the target instead of braking
    telemetry::mark(2001);
    subsystems::side_toggle::spin_staggered(-127, 200, 400); // left now, right 200 ms later, 400 ms in all
    telemetry::mark(2002);

    // Preload onto red goal 2 from (124.5, 91) facing 226.5 (2026-12-14; (123.5, 98) drove into the goal and timed out
    // every run, 275-278). Hovering 6.5 in up at arm 45, then the lift slams it down and the claw opens.
    elevator::aim({util::in_to_cm(6.5), 45.0});
    chassis.swingToPoint(122.5,92,lemlib::DriveSide::RIGHT,600);
    chassis.moveToPoint(122.5, 92, 900); // ~16 in, curving from facing blue
    chassis.waitUntilDone();
    telemetry::mark(2003);
    slam_preload(); // the lift forced down until it stalls on the post
    release_when_arrived(); // only once the slam is down
    telemetry::mark(2004);
    pros::delay(200);

    // // Straight back along 226.5 to (128.3, 87.1), turn to 310.7, in to (132.2, 91.2), then turn to 327 with the claw at
    // // the wall pin, the arm at 45 the whole way.
    elevator::park_arm(49.7);
    chassis.moveToPoint(128.3, 87.1, 600, {.forwards = false}); // ~5.4 in straight back
    chassis.turnToPoint(132.7,92, 600); // ~84 deg
    chassis.waitUntilDone();
    telemetry::mark(2005);
    chassis.moveToPoint(131.5, 91, 1500,{.minSpeed=40}); // ~5.7 in
    chassis.turnToHeading(330, 500); // ~16 deg
    chassis.moveToPoint(140, 93, 800,{.minSpeed=110}); // ~5.7 in
    chassis.waitUntilDone();
    telemetry::mark(2006);
    grab_now();
    pros::delay(150);
    //elevator::set_lift_cm(35);
    chassis.turnToPoint(125,83,800, {.forwards=false,.earlyExitRange=10});
    chassis.waitUntilDone();
    elevator::park_arm(95);
    chassis.moveToPoint(120, 83, 800, {.forwards=false}); // ~16 deg
    chassis.turnToHeading(270,700);
    chassis.moveToPoint(120,85.5,1100);
    chassis.waitUntilDone();
    elevator::open_claw();
    pros::delay(200);
    // End of second pin scoring
    elevator::home();
    chassis.moveToPoint(120,84,500,{.forwards=false,.minSpeed=60,.earlyExitRange=2}); //really 1.5in back
    chassis.moveToPoint(96,90,800,{.minSpeed=60,.earlyExitRange=15});
    chassis.moveClawTo(96, 96, claw_reach, 1500, {.minSpeed = 1, .earlyExitRange = 0.5}); // moveClawTo (2026-12-12): claw straight onto pin (120, 120), no aim offset // claw on yellow pin (120, 120), note: Claw on yellow pin (120, 120). Snapped (robot at 113.7); RedSnacky stopped 0.75 in short, at 112.95, if the grab suffers. Mechanism: wait_homed() before the drive; claw::grab() within the last inch; the 100 ms lets the pneumatics bite before the arm whips back; then aim(stage(3)) while backing. Aim right -1 in (1 in to the robot's left as it drives in; -0.5 still landed a little right, run 126): at +1 the claw closed 1.5-2 in right of the pin (run 121; LemLib turns the robot toward the shifted spot, so the claw moves ~1.6-2x the aim), and the user saw it well right. Tune it on the field. Aim right 0 (2026-12-01, the user: cup-pins 0, wall pins -1, ram 80/127, every donut exit 6.)
    telemetry::mark(2006);
    grab_claw_near(103, 99.5);
    chassis.waitUntilDone();
    telemetry::mark(2007);
    pros::delay(100);
    elevator::park_arm(120);
    chassis.moveToPoint(104, 104, 1200, {.minSpeed = 80});
    chassis.turnToHeading(45, 500);
    chassis.waitUntilDone();

    /*
        elevator::set_lift_cm(45.5);
    chassis.moveToPoint(120, 104, 700, {.minSpeed = 25, .earlyExitRange = 1});
    chassis.waitUntilDone();
    pros::delay(150);
    elevator::open_claw();
    /*
    elevator::home();
    chassis.moveToPoint(112, 112, 600, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    chassis.turnToPoint(120, 120, 600);
    chassis.moveClawTo(120, 120, claw_reach, 1200, {.earlyExitRange = 0.5});
    grab_claw_near(120, 120);
    chassis.waitUntilDone();
    pros::delay(150);
    elevator::home();
    */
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
