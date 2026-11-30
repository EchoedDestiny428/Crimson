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
    const auto& setpoint = subsystems::elevator::constants::kStageSetpoints[level];
    return {setpoint.lift_cm + static_cast<int>(goal) * subsystems::elevator::constants::kGoalTierStepCm,
            setpoint.arm_deg};
}

constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;

// Robot center to goal center when the robot's back is against the goal: where every back-in aims, and the distance
// for setPoseFromGoal and the donut re-anchor.
constexpr float kGoalTouchIn = 7.5f;
// Every back-in aims this far out, 1 in past touching, so it keeps pushing until the goal stops it (wait_stopped).
// The pose reset and donut re-anchor use kGoalTouchIn.
constexpr float kGoalStopIn = 6.5f;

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

// Low enough to go for the next pin: the chain bar is at or below kHomedEnoughDeg and the lift is back down. The home
// keeps going in the background (the push onto the hardstop and the encoder reset there) while the robot drives.
constexpr double kHomedEnoughDeg = 35.0;

void wait_homed() {
    wait_until([] {
        const bool arm_down =
            !subsystems::elevator::arm_pivot::homing() || macros::pose_now().arm_deg <= kHomedEnoughDeg;
        return arm_down && lift_arrived();
    }, 2000);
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

// The claw's release point ahead of the robot's centre right now (in), from the arm's actual angle, so it follows the
// arm as it finishes homing on the way to a pin.
// 1 in less than the geometry gives, so the robot drives that much further in onto the pin.
float claw_offset() {
    return static_cast<float>(macros::claw_offset_in(macros::pose_now())) - 1.0f;
}

// Block until the claw is within `within` in of (x, y) or the current motions end; for clamping while still driving in.
void wait_claw_near(float x, float y, float within) {
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float h = lemlib::degToRad(pose.theta); // facing h points along (cos h, -sin h)
        const float offset = claw_offset();
        if (std::hypot(pose.x + offset * std::cos(h) - x, pose.y - offset * std::sin(h) - y) <= within) {
            return;
        }
        pros::delay(10);
    }
}

// End a goal back-in as soon as the robot stops against the goal, instead of waiting out the drive's timeout: it
// rests past the drive's target there, so the drive never counts as done. Stopped: the tracking wheels moved under
// 0.01 in per 10 ms (1 in/s) for 60 ms, ignoring the first 100 ms. timeout_ms is the backstop.
void wait_stopped(std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    lemlib::Pose last = chassis.getPose();
    std::uint32_t still_since = 0;
    while (pros::millis() - start < timeout_ms) {
        pros::delay(10);
        const lemlib::Pose pose = chassis.getPose();
        const bool still = std::hypot(pose.x - last.x, pose.y - last.y) < 0.01f;
        last = pose;
        if (!still || pros::millis() - start < 100) {
            still_since = 0;
            continue;
        }
        if (still_since == 0) {
            still_since = pros::millis();
        }
        if (pros::millis() - still_since >= 60) {
            break;
        }
    }
    chassis.cancelMotion();
}

// wait_stopped for driving forwards into the wall: also ends the moment the robot starts rebounding off it (the
// tracking wheels moved backwards along its heading, over 0.005 in per 10 ms), so the claw clamps before the robot
// pulls away from the pin.
void wait_hit_wall(std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    lemlib::Pose last = chassis.getPose();
    std::uint32_t still_since = 0;
    while (pros::millis() - start < timeout_ms) {
        pros::delay(10);
        const lemlib::Pose pose = chassis.getPose();
        const float h = lemlib::degToRad(pose.theta); // facing h points along (cos h, -sin h)
        const float forward = (pose.x - last.x) * std::cos(h) - (pose.y - last.y) * std::sin(h);
        const bool still = std::hypot(pose.x - last.x, pose.y - last.y) < 0.01f;
        last = pose;
        if (pros::millis() - start < 100) {
            continue;
        }
        if (forward < -0.005f) {
            break; // rebounding
        }
        if (!still) {
            still_since = 0;
            continue;
        }
        if (still_since == 0) {
            still_since = pros::millis();
        }
        if (pros::millis() - still_since >= 60) {
            break;
        }
    }
    chassis.cancelMotion();
}

void setup() {}

void run() {
    chassis.setPose(135.5, 73.5, 180); // the old start, turned to face blue, 2 in to the robot's right (+Y)
    claw::grab(); // hold the preload; the claw boots open

    // Side toggles one turn each (~0.3 s at 200 rpm), the right one 150 ms behind the left.
    pros::Motor toggle_left(ports::kSideToggleLeft);
    pros::Motor toggle_right(ports::kSideToggleRight);
    toggle_left.move_relative(-360.0, 200);
    pros::delay(150);
    toggle_right.move_relative(-360.0, 200);
    pros::delay(50);
    // 200 ms after the grab, once the claw has bitten: chain bar a little up off the hardstop (25 -> 40 deg, the claw
    // ~4 cm higher, in front) so the preload doesn't drag on the tiles during the toggles and the drive out; the home
    // after the drive brings it back down.
    macros::aim({0.0, 40.0});
    pros::delay(250);
    side_toggle_motors.brake();

    // Out to x = 120, in line with red goal 2, then square up and back straight into it.
    chassis.moveToPoint(120, 73.5, 800); // 15.5 in
    chassis.waitUntilDone();
    // Only now, clear of the wall: home, then the chain bar swings all the way to L1 during the turn and the back-in,
    // with the lift 5 cm above the preload height so the pin stays clear of the goal. Once the robot is on the goal
    // the lift slams down to 0.
    macros::home_async();
    // This first pin releases 1.75 cm below L1; later scores stay on the normal stages.
    macros::Pose preload = stage(1);
    preload.lift_cm -= 1.75;
    macros::Pose hover = preload;
    hover.lift_cm += 5.0;
    macros::aim_staged(hover, [] { return !subsystems::elevator::arm_pivot::homing(); });
    chassis.turnToHeading(90, 700);
    chassis.waitUntilDone();
    // Back-ins (Roy's): full speed, then the last 6 in before contact at 50 so it seats without bouncing. Each is
    // moveBackTo the goal itself: it steers the back onto the goal and aims the back point (4.5 in behind the centre)
    // at the goal's edge (3 in out), and ends once the goal stops it.
    chassis.moveBackTo(120, 96, 800); // red goal 2, 15 in to contact
    chassis.waitUntil(9.0); // 6 in before contact
    chassis.cancelMotion();
    chassis.moveBackTo(120, 96, 600, {.maxSpeed = 50});
    wait_stopped(600);
    chassis.setPoseFromGoal(120, 96, {.distance = kGoalTouchIn});
    // On red goal 2: slam (the lift all the way down to 0 cm, chain bar 4 deg past L1 to 316), score, then home
    // during the donut.
    macros::Pose slam = preload;
    slam.lift_cm = 0.0;
    slam.arm_deg = 316.0;
    macros::aim(slam);
    score();

    // skills right_start: donut(180, 1750) + moveToPoint(102.3, 96, 750)
    chassis.donut(180, 1650, {.forwards = false, .slowSpeed = 35, .reanchor = true, .goalDistance = kGoalTouchIn}); // facing pin (96, 96)
    wait_homed(); // homed before the claw reaches the pin
    chassis.moveClawTo(96, 96, claw_offset, 750, {.earlyExitRange = 0.5}); // claw onto yellow pin (96, 96)
    wait_claw_near(96, 96, 0.5);
    claw::grab(); // clamp within the last half inch, still driving in
    chassis.waitUntilDone();
    pros::delay(200); // let the claw pinch before backing away
    // Hover: the lift goes to L2 but the chain bar stops at 270 on the way in, so it isn't still swinging back when the
    // robot hits the goal (that rode it up onto the goal). The last ~40 deg to L2 (312) is after contact; at 180 that
    // was ~130 deg and held up the drop.
    macros::Pose hover_l2 = stage(2);
    hover_l2.arm_deg = 270.0;
    macros::aim(hover_l2);
    // Stops at contact (centre kGoalTouchIn from the goal's) instead of pushing 1 in past it into the goal.
    chassis.moveBackTo(120, 96, 900); // red goal 2, 9.45 in to contact
    chassis.waitUntil(3.45); // 6 in before contact
    chassis.cancelMotion();
    chassis.moveBackTo(120, 96, 600, {.maxSpeed = 50});
    wait_stopped(600); // still ends on a stall too, in case odometry is off and it reaches the goal early
    chassis.setPoseFromGoal(120, 96, {.distance = kGoalTouchIn});
    macros::aim(stage(2)); // finish the swing to L2 now that the robot is on the goal; it finishes in the donut

    // Roy: at 35 the inner wheel drives forward hard enough to walk the aligner off the stake.
    chassis.donut(-90, 1650, {.forwards = false, .slowSpeed = 35, .reanchor = true, .goalDistance = kGoalTouchIn}); // facing pin (120, 120)
    score(); // during the donut
    wait_homed(); // homed before the claw reaches the pin
    chassis.moveClawTo(120, 120, claw_offset, 750, {.earlyExitRange = 0.5}); // claw onto yellow pin (120, 120)
    wait_claw_near(120, 120, 0.5);
    claw::grab(); // clamp within the last half inch, still driving in
    chassis.waitUntilDone();
    pros::delay(200); // let the claw pinch before backing away
    macros::aim(stage(3)); // lift and chain bar together while backing onto the goal
    chassis.moveBackTo(120, 96, 900); // red goal 2, 9.45 in to contact
    chassis.waitUntil(3.45); // 6 in before contact
    chassis.cancelMotion();
    chassis.moveBackTo(120, 96, 600, {.maxSpeed = 50});
    wait_stopped(600);
    chassis.setPoseFromGoal(120, 96, {.distance = kGoalTouchIn});

    // skills transition: donut(0, 950) + moveToPoint(135.5, 96, 700)
    chassis.donut(0, 1650, {.forwards = false, .slowSpeed = 35, .reanchor = true, .goalDistance = kGoalTouchIn}); // facing the wall pin; a 90 deg turn like the others
    score(); // during the donut
    chassis.waitUntilDone();
    wait_homed(); // down to 35 deg before driving at the wall; the home finishes on the way
    macros::aim_lift({6.0, 30.0}); // higher than the old 4 cm so the claw bites the wall pin instead of catching it loose
    // claw on wall pin (141.8, 96): at 30 deg the claw is 7.09 in ahead of centre, so this puts it 0.5 in past the pin
    chassis.moveToPoint(135.21, 96, 500, {.minSpeed = 70}); // never under 70: rams into the pin and wall
    wait_hit_wall(500); // ends once stopped, or the moment it rebounds off the wall
    macros::pickup();
    // Two steps instead of a 250 ms wait for the bite: straight after the grip, the lift goes to L2-neutral and the
    // chain bar only a little way up (90 deg), a gentle move that doesn't fling the pin. The full swing to L2 starts
    // once the turn is done, during the drive to the neutral goal.
    macros::Pose lift_off = stage(2, Goal::Neutral);
    lift_off.arm_deg = 90.0;
    macros::aim(lift_off);
    // Neutral goal (120, 48), precalculated: the goal's 45 deg point toward +X/+Y, 7 in out (back point on the goal's
    // edge), so the robot lands further +X than straight at the centre; the aligner squares it up on the goal.
    constexpr float kNeutralX = 124.95f; // 120 + 7 cos 45
    constexpr float kNeutralY = 52.95f;  // 48 + 7 sin 45
    chassis.turnToPoint(kNeutralX, kNeutralY, 500, {.forwards = false});
    chassis.waitUntilDone();
    macros::aim(stage(2, Goal::Neutral)); // L2 on the neutral goal, during the drive
    chassis.moveToPoint(kNeutralX, kNeutralY, 1300, {.forwards = false}); // ~44 in from the wall pin
    chassis.waitUntil(30.3); // ~13 in before contact
    chassis.cancelMotion();
    chassis.moveToPoint(kNeutralX, kNeutralY, 1000, {.forwards = false, .maxSpeed = 50}); // the rest at 50
    wait_stopped(1000); // matches the slow drive's 1000
    chassis.setPoseFromGoal(120, 48, {.distance = kGoalTouchIn});
    score(); // the wall pin, on the neutral goal (no donut for now)
    // Cut for now (add back later): the last donut to 0 and the final wall pin (141.8, 48).
//     // Donut to 0 while scoring the wall pin, facing the next wall pin (141.8, 48).
//     chassis.donut(0, 1650, {.forwards = false, .slowSpeed = 35, .reanchor = true, .goalDistance = kGoalTouchIn}); // facing wall pin (141.8, 48)
//     score(); // during the donut
//     chassis.waitUntilDone();
//     // Final wall pin (141.8, 48), the same pickup as the first wall pin, then straight back onto the neutral goal as
//     // its L3. The robot ends the donut on the goal at (127.5, 48), facing the pin, 7.7 in from the pickup point.
//     wait_homed(); // down to 35 deg before driving at the wall; the home finishes on the way
//     macros::aim_lift({6.0, 30.0});
//     chassis.moveToPoint(135.21, 48, 900, {.minSpeed = 70, .earlyExitRange = 0.5}); // claw 0.5 in past the pin at 30 deg
//     wait_hit_wall(900); // ends once stopped, or the moment it rebounds off the wall
//     macros::pickup();
//     // Gentle lift-off as at the first wall pin; the swing to L3 waits for contact, too short a drive to finish it.
//     macros::Pose lift_off_l3 = stage(3, Goal::Neutral);
//     lift_off_l3.arm_deg = 90.0;
//     macros::aim(lift_off_l3);
//     chassis.moveBackTo(120, 48, 800, {.maxSpeed = 50}); // neutral goal, 7.7 in to contact
//     wait_stopped(900);
//     chassis.setPoseFromGoal(120, 48, {.distance = kGoalTouchIn});
//     macros::aim(stage(3, Goal::Neutral)); // L3 on the neutral goal
//     score();
}

}
