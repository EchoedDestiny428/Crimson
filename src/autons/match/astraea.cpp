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
    elevator::aim({util::in_to_cm(5.0), 48.0}); // hover 5 in up (2026-12-14; was 3)
    chassis.moveToPoint(119, 80, 1000); // ~17 in, turning ~23 deg; stops there
    chassis.turnToHeading(-90, 600);                                           // ~67 deg
    chassis.moveToPoint(119, 87.5, 700);                                        // 7.5 in straight in (87.5, 2026-12-14; was 88)
    chassis.waitUntilDone();
    telemetry::mark(2003);
    elevator::park_arm(45.0); // the chainbar 3 deg further down (48 -> 45, toward straight down in front) as the lift drops
    slam_preload(); // forced down at the lift's down power until it stalls on the post (2026-12-14), not just dropped
    release_when_arrived(); // only once the slam is down
    telemetry::mark(2004);
    pros::delay(350);
    // Back to (115.89, 82.77): 2 in further down the line than (118.1, 83.1) (2026-12-14: the turn clipped the goal) and 1 in
    // left of it, as the line below: the driver line (run 188, 2026-12-13) starts at (120.8, 82.2), and the turn slides the
    // robot off-centre: from (118.3, 81.63) runs 113/115 started the line at (120.7-120.8, 80.8), (+2.45, -0.82) for
    // the 50 deg turn to 320; the 55 deg turn to 325 about 10% more.
    chassis.moveToPoint(115.89, 82.77, 600, {.forwards = false}); // ~6.5 in back; stops there
    chassis.waitUntilDone();
    telemetry::mark(2005);

    // Wall pin on the driver line (run 188) shifted 1 in left (2026-12-14: of the three pins there it wants the centre
    // one, the claw's right side just missing the nearest and catching the centre one's right side): straight along
    // heading 325 (-35) to (134.45, 92.99) (1 in deeper, 2026-12-14); unshifted, (120.8, 82.2) to (134.2, 91.6), 16.4 in (the turn now starts it
    // ~2 in further back); the driver went at full speed (the driver hit it at ~45 in/s and stopped dead); the line meets the pin's x 0.9 in left of
    // it. Arm 55 with the lift down.
    elevator::aim({0.0, 55.0}); // 55 (2026-12-13; was 61.2), the lift at 0: it lifts only after the grab
    elevator::set_lift_power(-127); // forced down open-loop through the drive (2026-12-14), until the carry lift after the grip
    chassis.turnToHeading(325, 500);        // ~55 deg, sliding onto the line
    // Full speed on our own point drive (moveClawTo with no offset) until 7 in short, a hard brake (HOLD, 80 ms), then
    // the last of it at 20 into the pin (2026-12-14)
    claw_to_slowing(134.45, 92.99, [] { return 0.0f; }, 1300, 7.0, 20, 1000, 80);
    grab_near_or_stopped(134.45, 92.99, 1.5, true, 127); // grab within 1.5 in, once it stops, or when the drive ends; lift forced down at 127
    chassis.waitUntilDone();
    telemetry::mark(2006);
    pros::delay(100); // let the claw grip before backing out

    // Pull back straight down the same line to where it crosses x = 119, (119, 82.17); turn to face +Y (-90) and score
    // the wall pin from the front on top of the preload (2026-12-14): the arm straight out at 90, the claw 6 in above
    // where L1 puts it (the wall pin is grabbed low). L1 (lift 9.50 cm, arm 315, real 320) has the claw 30 cos 40 =
    // 22.98 cm below the pivot, so 13.48 cm below its height at lift 0; +6 in is 1.76 cm above. At 90 (real 95) the
    // claw is 2.61 cm above the pivot, so the lift stays at 0 (0.85 cm high). The claw reaches 2.33 in further at
    // 90 than at the preload's 48, so it stops that much short of (119, 88): (119, 85.67). Then the claw opens.
    chassis.moveToPoint(119, 82.17, 950, {.forwards = false}); // ~18.6 in back along the line
    elevator::aim({0.0, 90.0});
    chassis.waitUntilDone();
    telemetry::mark(2007);
    chassis.turnToHeading(-90, 700); // ~55 deg
    chassis.moveToPoint(119, 85.67, 700); // ~3.5 in straight in
    chassis.waitUntilDone();
    telemetry::mark(2008);
    release_when_arrived();
    telemetry::mark(2009);
    pros::delay(350);

    // Wall pin 2, at (141.8, 48): the driver line mirrored across y = 72. Back from the front score to (120.8, 61.8), turn to
    // 35, then straight at full speed to (134.2, 52.4); same three-way grab.
    chassis.moveToPoint(121.37, 62.62, 1100, {.forwards = false}); // ~25 in back from the front score, facing +Y (1 in left of the driver line)
    chassis.waitUntilDone();
    telemetry::mark(2010);
    elevator::aim({0.0, 55.0}); // 55 (2026-12-13; was 61.2), the lift at 0: it lifts only after the grab
    elevator::set_lift_power(-127); // forced down open-loop through the drive (2026-12-14), until the carry lift after the grip
    chassis.turnToHeading(35, 500); // ~45 deg
    claw_to_slowing(135.59, 52.65, [] { return 0.0f; }, 1300, 7.0, 20, 1000, 80); // as wall pin 1 (1 in deeper): fast, hard brake, last 7 in at 20
    grab_near_or_stopped(135.59, 52.65, 1.5, true, 127); // grab within 1.5 in, once it stops, or when the drive ends; lift forced down at 127
    chassis.waitUntilDone();
    telemetry::mark(2011);
    pros::delay(100); // let the claw grip
    elevator::set_arm_min_power(-1); // back to the usual minimum push
    elevator::set_arm_active_hold(false);
    // Stops here for now (2026-12-13).
}

}
