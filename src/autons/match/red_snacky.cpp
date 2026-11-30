#include "autons/routine.hpp"
#include "config/ports.hpp"
#include "pros/rtos.hpp"
#include "subsystems/side_toggle.hpp"
#include "subsystems/elevator/claw.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/elevator/macros.hpp"
#include <cmath>

namespace autons::match::red_snacky {

// Red snacky: starts on the red wall facing blue, drives out to x = 120 (one tile in), turns to 90 and backs straight
// up x = 120 into red goal 2 (120, 96), so the first alignment with the goal is square, not from the corner. Then the
// three pins: (96, 96) and (120, 120) onto red goal 2, and the wall pin (141.8, 96) onto the neutral goal (120, 48).
// Mechanism: everything runs alongside the driving. Right after each pickup the lift and chain bar both head for the
// scoring pose while the robot backs onto the goal; once there, the donut starts straight away and the score runs
// during it (the donut orbits the goal behind the robot, so the claw stays over it): wait for the lift and chain bar,
// drop, and start homing at once; the drive to each pin waits until the home has finished. On the two free-standing pins the claw clamps
// during the last inch of the drive. The preload goes up to L1 only once the robot is out in the x = 120 lane, clear
// of the wall. Before the wall pin the home has to finish (the claw can't come down on the wall): it runs
// during the donut, and the drive to the wall waits for it.

namespace claw = subsystems::elevator::claw;
namespace macros = subsystems::elevator::macros;
using subsystems::elevator::constants::Goal;

// Driver stage setpoint (1-7), raised kGoalTierStepCm per goal tier like the Right button. Same as skills.
macros::Pose stage(int level, Goal goal = Goal::Alliance) {
    const macros::Pose setpoint = macros::preset_of(level);
    return {setpoint.lift_cm + static_cast<int>(goal) * subsystems::elevator::constants::kGoalTierStepCm,
            setpoint.arm_deg};
}

constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;

// Robot center to goal center when the aligner is seated. The aligner is narrower than the old 7.5 in touch.
constexpr float kGoalTouchIn = 7.0f;

// The lift and chain bar are within kArrive* of their targets. macros::settled() also waits for both controllers to
// report settled, which hangs a few hundred ms after they're already there.
bool lift_arrived() {
    return std::fabs(macros::pose_now().lift_cm - macros::target_now().lift_cm) < kArriveLiftCm;
}

bool arrived() {
    return lift_arrived() && std::fabs(macros::pose_now().arm_deg - macros::target_now().arm_deg) < kArriveArmDeg;
}

// Block until `done` or timeout_ms.
template <typename Done> void wait_until(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    while (!done() && pros::millis() - start < timeout_ms) {
        pros::delay(10);
    }
}

// The arm is on its hardstop (the home's push has finished; it rests there, not on its 30 deg target) and the lift is
// back down.
void wait_homed() {
    wait_until([] { return !subsystems::elevator::arm_pivot::homing() && lift_arrived(); }, 2000);
}

// At the goal after aim(): drop as soon as the lift and chain bar reach the scoring pose, then start homing straight
// away. The drive to the next pin waits for the home to finish (wait_homed).
void score() {
    wait_until(arrived, 1500);
    macros::drop();
    macros::home_async(); // home after every score
}

// Pin drives use earlyExitRange 0.5: done within half an inch, instead of sitting in the drive's settle window (within
// 1 in for 500 ms) before the pickup.

// Block until the robot is within `within` in of (x, y) or the current motions end; for clamping while still driving in.
void wait_near(float x, float y, float within) {
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        if (std::hypot(pose.x - x, pose.y - y) <= within) {
            return;
        }
        pros::delay(10);
    }
}

void setup() {}

void run() {
    chassis.setPose(135.5, 72, 180); // the old start, turned to face blue
    claw::grab(); // hold the preload; the claw boots open

    // Side toggles one turn each (~0.3 s at 200 rpm), the right one 150 ms behind the left.
    pros::Motor toggle_left(ports::kSideToggleLeft);
    pros::Motor toggle_right(ports::kSideToggleRight);
    toggle_left.move_relative(-360.0, 200);
    pros::delay(150);
    toggle_right.move_relative(-360.0, 200);
    pros::delay(300);
    side_toggle_motors.brake();

    // Out to x = 120, in line with red goal 2, then square up and back straight into it.
    chassis.moveToPoint(120, 72, 800); // 15.5 in
    chassis.waitUntilDone();
    // Only now, clear of the wall: home, then the lift stays at the approach height and the chain bar swings to 25 deg
    // above the slam during the fast part of the back-in, so the pin stays clear of the goal. The slam happens
    // during the slow seat, once the robot is already square.
    macros::home_async();
    // Press this pin onto the goal instead of dropping it. Lift all the way down and the chain bar to the 315 deg
    // stop, which is as far toward -Y as it can swing before the crossbar. The back-in stops seated (not the extra
    // inch past it): that inch put the claw past the goal in +Y. Later scores stay on the normal stages.
    macros::Pose slam = stage(1);
    slam.lift_cm = 0.0;
    slam.arm_deg = 315.0 + subsystems::elevator::constants::kArmSlackAdjustmentDeg;
    macros::Pose hover = slam;
    hover.lift_cm = stage(1).lift_cm - 1.75;
    hover.arm_deg -= 25.0;
    macros::aim_staged(hover, [] { return !subsystems::elevator::arm_pivot::homing(); });
    chassis.turnToHeading(90, 700);
    chassis.waitUntilDone();
    // 17 in back to seated (centre 7 in from the goal). Full speed for the first 11 in, then the rest at 45.
    // Seated, not 1 in past: with the chain bar on its stop the claw was past the goal toward +Y.
    chassis.moveToPoint(120, 89.0, 800, {.forwards = false});
    chassis.waitUntil(11);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 89.0, 500, {.forwards = false, .maxSpeed = 45});
    macros::aim(slam); // pin it down onto the goal while the robot creeps in, still held
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = kGoalTouchIn});
    wait_until(arrived, 800); // placed on the goal before the donut; the claw stays shut
    // Donut while holding, then release. Letting go before the orbit left the pin free to miss.
    chassis.donut(180, 2100, {.forwards = false, .slowSpeed = 35}); // facing pin (96, 96)
    claw::release();
    pros::delay(250); // pin has to stay on the goal before the chain bar moves
    macros::home_async();
    wait_homed(); // homed before the claw reaches the pin
    // Stay at 80 so the claw carries into the pin instead of creeping up and tipping it. Grab while still 2 in out,
    // so the claw is closing as it arrives.
    chassis.moveToPoint(103.05, 96, 600, {.minSpeed = 80, .earlyExitRange = 1.5}); // claw on yellow pin (96, 96)
    wait_near(103.05, 96, 2);
    claw::grab();
    chassis.waitUntilDone();
    macros::aim(stage(2)); // lift and chain bar together while backing onto the goal
    // 10 in back. Full speed, then the last 5 in at 45 so the aligner is seated before the donut.
    chassis.moveToPoint(113.0, 96, 900, {.forwards = false});
    chassis.waitUntil(5);
    chassis.cancelMotion();
    chassis.moveToPoint(113.0, 96, 500, {.forwards = false, .maxSpeed = 45});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = kGoalTouchIn});
    wait_until(arrived, 800); // chain bar done moving before the pivot, so it doesn't lever the goal off

    // 30, between the stall at 20 and the walk-off at 35. The slow seat above is what keeps the aligner on.
    chassis.donut(-90, 2100, {.forwards = false, .slowSpeed = 30}); // facing pin (120, 120)
    score(); // during the donut
    wait_homed(); // homed before the claw reaches the pin
    chassis.moveToPoint(120, 112.95, 600, {.minSpeed = 80, .earlyExitRange = 1.5}); // claw on yellow pin (120, 120)
    wait_near(120, 112.95, 2);
    claw::grab();
    chassis.waitUntilDone();
    pros::delay(100); // allow pneumatics to fully bite before whipping arm backward
    macros::aim(stage(3)); // lift and chain bar together while backing onto the goal
    // Same seat as the previous goal: the last 5 in at 45, then the reset. A full-speed hit stops in a different
    // place each run, and setPoseFromGoal would lock that in.
    chassis.moveToPoint(120, 103.0, 900, {.forwards = false});
    chassis.waitUntil(5);
    chassis.cancelMotion();
    chassis.moveToPoint(120, 103.0, 500, {.forwards = false, .maxSpeed = 45});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 96, {.distance = kGoalTouchIn});
    wait_until(arrived, 800);

    // skills transition: donut(0, 950) + moveToPoint(135.5, 96, 700)
    chassis.donut(0, 2100, {.forwards = false, .slowSpeed = 35}); // facing the wall pin; a 90 deg turn like the others
    score(); // during the donut
    chassis.waitUntilDone();
    wait_homed(); // fully home before driving at the wall, or the claw comes down on it
    macros::aim_lift({4.0, 30.0}); // 6 cm caught the cup and dropped it; lower so the claw closes on the pin
    // Same as the second pin: stay at 80 and exit early, and grab while still 2 in out. The drive never settles
    // against the wall, so the claw doesn't stop and rebound; the back-off below starts as soon as this move ends.
    chassis.moveToPoint(138.2, 96, 600, {.minSpeed = 80, .earlyExitRange = 1.5}); // into the wall pin (141.8, 96)
    wait_near(138.2, 96, 2);
    claw::grab();
    chassis.waitUntilDone();
    macros::aim(stage(2, Goal::Neutral)); // L2 on the neutral goal; lift and chain bar move during the turn and drive
    chassis.turnToPoint(120, 48, 800, {.forwards = false});
    chassis.waitUntilDone();
    // Fast until 5 in out, then seat at 45 before the reset. The heading of that seat is what setPoseFromGoal keeps.
    chassis.moveToPoint(122.3, 54.6, 1400, {.forwards = false, .earlyExitRange = 5});
    chassis.waitUntilDone();
    chassis.moveToPoint(122.3, 54.6, 600, {.forwards = false, .maxSpeed = 45});
    chassis.waitUntilDone();
    chassis.setPoseFromGoal(120, 48, {.distance = kGoalTouchIn});
    score();
}

}
