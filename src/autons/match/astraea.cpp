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

    // Preload onto red goal 2 at (120, 96): measured (82, 54.5), to (125.4, 89.5) facing the goal, 230.3 (8.45 in from
    // its centre, the claw's reach at arm 45 is 8.39 in). Hovering 6.5 in up at arm 45, then the lift slams it down and the
    // claw opens; the arm stays at 45.
    elevator::aim({util::in_to_cm(6.5), 45.0});
    chassis.moveToPose(123.5, 98, 237.3, 1800); // ~18 in, curving from facing blue (PointWeaver: 1.65 s)
    chassis.waitUntilDone();
    telemetry::mark(2003);
    slam_preload(); // the lift forced down until it stalls on the post
    release_when_arrived(); // only once the slam is down
    telemetry::mark(2004);
    pros::delay(200);

    // Measured (79.5, 59.5) at 123.5: back to (127.9, 84.5), then turn to 303.5 (facing the next point).
    chassis.moveToPoint(126, 86, 800, {.forwards = false}); // ~5.6 in back (PointWeaver: 0.67 s)
    chassis.turnToHeading(319, 600); // ~73 deg (PointWeaver: 0.52 s)
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Straight to (133, 92.3), then turn to 327, the claw at the wall pin. A moveToPose from under 9 in out turned to 327
    // at once (LemLib's 7.5 in settle range) and stalled ~6 in short in PointWeaver.
    chassis.moveToPoint(133, 92.3, 900); // PointWeaver: ~0.7 s
    chassis.turnToHeading(327, 500); // PointWeaver: ~0.4 s
    chassis.waitUntilDone();
    telemetry::mark(2006);
    elevator::set_arm_min_power(-1); // back to the usual minimum push
    elevator::set_arm_active_hold(false);
    // Stops here for now (2026-12-14).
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
