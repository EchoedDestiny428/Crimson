#include "autons/mechanism.hpp"
#include "config/ports.hpp"
#include "pros/motors.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/elevator/extension.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <utility>

namespace autons::mech {

namespace {

namespace constants = subsystems::elevator::constants;
namespace arm_pivot = subsystems::elevator::arm_pivot;

constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;
constexpr std::uint32_t kStillHoldMs = 80;
constexpr double kSteadyBandDeg = 2.0;
constexpr std::uint32_t kScoreReadyMaxMs = 1500;
constexpr std::uint32_t kReleaseReadyMaxMs = 1200;
constexpr double kArmSentAboveDeg = 90.0;
constexpr double kArmVerticalBandDeg = 5.0;
constexpr std::uint32_t kArmSentMaxMs = 3000;
constexpr std::uint32_t kRaiseMaxMs = 450;
constexpr double kLowAngleAboveDeg = 270.0;
constexpr double kHomeLowerBelowArmDeg = 180.0;
constexpr std::uint32_t kLowerLiftMaxMs = 1500;
constexpr float kLowerWithinIn = 6.0f;
constexpr float kGrabWithinIn = 1.0f;
constexpr double kClawLowDeg = 55.0;
constexpr double kArmLowDeg = 60.0;
constexpr std::uint32_t kClawLowMaxMs = 1200;
constexpr double kLiftStillCm = 0.1;
constexpr std::uint32_t kLiftStillMs = 100;
constexpr std::uint32_t kHomeBelowYMaxMs = 2000;
constexpr std::uint32_t kHoldBeforeEndMs = 100;
constexpr std::uint32_t kDropBeforeEndMs = 20;
constexpr double kCupPin1LowerCm = 1.0;
constexpr double kTwoMoveLiftFraction = 0.75;
constexpr std::uint32_t kTwoMoveHangMs = 100;
constexpr float kTwoMoveSwingDegPerS = 120.0f;
constexpr std::uint32_t kTwoMoveMaxMs = 3000;
constexpr std::uint32_t kSlamMaxMs = 1000;
constexpr double kSlamStillCm = 0.1;
constexpr std::uint32_t kSlamStallMs = 100;
std::atomic<bool> slamming{false};
constexpr double kToggleFirstUpDeg = 480.0;
constexpr double kToggleStrokeDeg = 540.0;
constexpr double kToggleStrokeDoneDeg = 30.0;
constexpr std::int32_t kToggleStrokeRpm = 200;
constexpr std::uint32_t kToggleStrokeMaxMs = 500;
constexpr std::uint32_t kToggleMaxMs = 1600;
constexpr double kPreloadArmDeg = 314.0 + constants::kArmSlackAdjustmentDeg; // commanded 314 (2026-12-05, was 311)

/** In the background: kGripMs after a grab, the lift up to the auton carry height if the arm is still low. */
void carry_after_grip() {
    pros::Task task([] {
        pros::delay(kGripMs);
        const double carry = constants::kAutonCarryLiftCm;
        if (claw::is_closed() && macros::pose_now().arm_deg < kArmLowDeg && macros::target_now().lift_cm < carry) {
            lift_to(carry);
        }
    });
}

/** Whether the arm is headed to a scoring pose: behind the front, and not waiting at vertical mid two-move aim. */
bool arm_sent() {
    const double arm = macros::target_now().arm_deg;
    return arm > kArmSentAboveDeg && std::fabs(arm - constants::kArmVerticalDeg) > kArmVerticalBandDeg;
}

/** Whether the arm is aimed at a low scoring angle (past horizontal behind), where a score skips the lift-up. */
bool at_low_angle() {
    return macros::target_now().arm_deg > kLowAngleAboveDeg;
}

/**
 * Blocks until the claw can open: the lift arrived and the arm pressed on its back stop, or everything arrived with the
 * arm inside a kSteadyBandDeg band for kStillHoldMs. Gives up after timeout_ms.
 */
void wait_ready(std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    std::uint32_t since = 0;
    double low = 0.0;
    double high = 0.0;
    while (pros::millis() - start < timeout_ms) {
        const std::uint32_t now = pros::millis();
        const double arm = macros::pose_now().arm_deg;
        if (arm_pivot::on_back_stop()) {
            if (lift_arrived()) {
                return;
            }
            since = 0;
        } else if (!arrived()) {
            since = 0;
        } else if (since == 0 || std::max(high, arm) - std::min(low, arm) > kSteadyBandDeg) {
            since = now == 0 ? 1 : now;
            low = high = arm;
        } else {
            low = std::min(low, arm);
            high = std::max(high, arm);
            if (now - since >= kStillHoldMs) {
                return;
            }
        }
        pros::delay(10);
    }
}

/** Holds the lift at held_cm, then drops it to 0 once the arm swings back past arm_deg (unless retargeted meanwhile). */
void lower_lift_once_arm_below(double held_cm, double arm_deg) {
    lift_to(held_cm);
    pros::Task task([held_cm, arm_deg] {
        const std::uint32_t start = pros::millis();
        while (macros::pose_now().arm_deg >= arm_deg && pros::millis() - start < kLowerLiftMaxMs) {
            pros::delay(10);
        }
        if (std::fabs(macros::target_now().lift_cm - held_cm) < 0.01) {
            lift_to(0.0);
        }
    });
}

/** Homes the arm while the lift holds its height until the arm is past straight up, then lowers the lift to 0. */
void home_then_lower() {
    const double held = macros::target_now().lift_cm;
    macros::home_async();
    lower_lift_once_arm_below(held, kHomeLowerBelowArmDeg);
}

/** One side toggle's three strokes (up, down, up), stepped by update() from a shared loop. */
struct ToggleStrokes {
    pros::Motor motor;
    std::uint32_t start_after_ms;
    std::array<double, 3> targets{};
    std::size_t step = 0;
    bool started = false;
    std::uint32_t step_at = 0;

    /** Whether all three strokes have finished. */
    bool done() const {
        return step >= targets.size();
    }

    /** Starts the strokes once start_after_ms has passed, then moves to the next stroke when one arrives or times out. */
    void update(std::uint32_t elapsed_ms) {
        if (!started) {
            if (elapsed_ms < start_after_ms) {
                return;
            }
            const double rest = motor.get_position();
            const double up = rest - kToggleFirstUpDeg;
            targets = {up, up + kToggleStrokeDeg, up};
            started = true;
            step_at = elapsed_ms;
            motor.move_absolute(targets[0], kToggleStrokeRpm);
            return;
        }
        if (done()) {
            return;
        }
        const bool there = std::fabs(motor.get_position() - targets[step]) < kToggleStrokeDoneDeg;
        if (there || elapsed_ms - step_at >= kToggleStrokeMaxMs) {
            ++step;
            step_at = elapsed_ms;
            if (!done()) {
                motor.move_absolute(targets[step], kToggleStrokeRpm);
            }
        }
    }
};

}

/** Whether the lift is within kArriveLiftCm of its target. */
bool lift_arrived() {
    return std::fabs(macros::pose_now().lift_cm - macros::target_now().lift_cm) < kArriveLiftCm;
}

/** Whether the lift has arrived and the arm is within kArriveArmDeg of its target. */
bool arrived() {
    return lift_arrived() && std::fabs(macros::pose_now().arm_deg - macros::target_now().arm_deg) < kArriveArmDeg;
}

/** Sends the lift to cm (above its start). */
void lift_to(double cm) {
    subsystems::elevator::extension::set_target(constants::extension_cm_to_motor_deg(cm));
}

/** Runs fn in the background delay_ms from now. */
void after(std::uint32_t delay_ms, std::function<void()> fn) {
    pros::Task task([delay_ms, fn = std::move(fn)] {
        pros::delay(delay_ms);
        fn();
    });
}

/** Closes the claw and returns; kGripMs later the lift goes to the carry height if the arm is still low. */
void grab_now() {
    claw::grab();
    carry_after_grip();
}

/**
 * Closes the claw and waits kGripMs for the grip; with carry, then raises the lift to the carry height if it's below
 * it (without, the lift stays put, e.g. for a wall pin still in its holder).
 */
void grab_wait(bool carry) {
    claw::grab();
    pros::delay(kGripMs);
    const double carry_cm = constants::kAutonCarryLiftCm;
    if (carry && macros::target_now().lift_cm < carry_cm) {
        lift_to(carry_cm);
    }
}

/**
 * Runs alongside the drive to a free-standing pin at (x, y): the lift to 0 within kLowerWithinIn, then grab_now() within
 * kGrabWithinIn or when the drive ends.
 */
void grab_near(float x, float y) {
    bool lowered = false;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float distance = std::hypot(pose.x - x, pose.y - y);
        if (!lowered && distance <= kLowerWithinIn) {
            lift_to(0.0);
            lowered = true;
        }
        if (distance <= kGrabWithinIn) {
            break;
        }
        pros::delay(10);
    }
    if (!lowered) {
        lift_to(0.0);
        wait_until(lift_arrived, 300);
    }
    grab_now();
}

/**
 * Blocks until the claw is low enough to drive at the next pin: the arm under kClawLowDeg and the lift arrived (or
 * still for kLiftStillMs), kClawLowMaxMs at most.
 */
void wait_claw_low() {
    const std::uint32_t start = pros::millis();
    double still_lift = macros::pose_now().lift_cm;
    std::uint32_t still_since = start;
    while (true) {
        const std::uint32_t now = pros::millis();
        const macros::Pose pose = macros::pose_now();
        if (std::fabs(pose.lift_cm - still_lift) >= kLiftStillCm) {
            still_lift = pose.lift_cm;
            still_since = now;
        }
        const bool lift_done = lift_arrived() || now - still_since >= kLiftStillMs;
        if ((pose.arm_deg < kClawLowDeg && lift_done) || now - start >= kClawLowMaxMs) {
            return;
        }
        pros::delay(10);
    }
}

/**
 * Blocks until the arm, swinging home, is forward of vertical (or kClawLowMaxMs passes). From there it falls below
 * kClawLowDeg within about 0.26 s, before the robot has driven 2 in, so the next drive can start without
 * wait_claw_low().
 */
void wait_arm_forward() {
    wait_until([] { return macros::pose_now().arm_deg < constants::kArmVerticalDeg; }, kClawLowMaxMs);
}

/** In the background: once the robot's y drops below y (or kHomeBelowYMaxMs passes), home_then_lower(). */
void home_when_below_y(float y) {
    pros::Task task([y] {
        const std::uint32_t start = pros::millis();
        while (chassis.getPose().y > y && pros::millis() - start < kHomeBelowYMaxMs) {
            pros::delay(10);
        }
        home_then_lower();
    });
}

/**
 * Scores the held pin as `how` says: waits for the arm to be sent to its pose and for any slam_preload() to finish,
 * pushes the lift down push_down_cm, waits until ready (wait_ready) and, with wait_rocking, for the robot to stop
 * rocking, waits settle_ms, opens the claw, waits drop_ms, raises the lift (not at the low angle), then homes or parks
 * the arm with the lift held until the arm is back past lower_below_arm_deg. Returns once the arm starts back.
 */
void score(const Score& how) {
    wait_until(arm_sent, kArmSentMaxMs);
    wait_until([] { return !slamming.load(); }, kSlamMaxMs);
    if (how.push_down_cm > 0.0) {
        lift_to(std::max(0.0, macros::target_now().lift_cm - how.push_down_cm));
    }
    wait_ready(kScoreReadyMaxMs);
    if (how.wait_rocking) {
        macros::wait_rocking_stopped();
    }
    pros::delay(how.settle_ms);
    claw::release();
    pros::delay(how.drop_ms);
    if (how.raise_cm > 0.0 && !at_low_angle()) {
        lift_to(macros::target_now().lift_cm + how.raise_cm);
        wait_until(lift_arrived, kRaiseMaxMs);
    }
    const double held = macros::target_now().lift_cm;
    if (how.park_arm_deg > 0.0) {
        arm_pivot::move_to(constants::arm_deg_to_motor_deg(how.park_arm_deg));
    } else {
        macros::home_async();
    }
    if (how.lower_below_arm_deg > 0.0) {
        lower_lift_once_arm_below(held, how.lower_below_arm_deg);
    }
}

/** Opens the claw once ready (wait_ready), leaving the arm and lift where they are: the last pin of a run. */
void release_when_arrived() {
    wait_ready(kReleaseReadyMaxMs);
    claw::release();
}

/** The first cup pin's pose on an alliance goal: alliance L2, kCupPin1LowerCm lower. */
macros::Pose cup_pin_1_pose() {
    macros::Pose pose = macros::stage(2, kAlliance);
    pose.lift_cm -= kCupPin1LowerCm;
    return pose;
}

/** The second cup pin's pose on an alliance goal: the low arm angle with the lift up (34 cm at 312). */
macros::Pose cup_pin_2_pose() {
    return {37.0 - constants::kAllianceL3LowerCm, constants::kArmScoreLowDeg};
}

/**
 * Aims at pose in two moves so a high swing doesn't overshoot or jerk the robot: the lift starts up and the arm goes to
 * vertical, waits there until the lift is kTwoMoveLiftFraction of the way up plus kTwoMoveHangMs, then swings on at a
 * steady kTwoMoveSwingDegPerS. Returns at once.
 */
void aim_two_move(macros::Pose pose) {
    macros::aim_via_slow(pose, constants::kArmVerticalDeg, kTwoMoveLiftFraction, kTwoMoveHangMs, kTwoMoveSwingDegPerS,
                         kTwoMoveMaxMs);
}

/**
 * Lifts the arm off its front hardstop to arm_deg so the claw clears a wall pin's holder on the way in, and (lift_cm >
 * 0) the lift to lift_cm so the claw grabs that much higher. If the arm is still swinging home, the arm waits in the
 * background until it is below kClawLowDeg (kClawLowMaxMs at most) so the home's fast swing isn't cut short.
 */
void raise_for_wall_pin(double arm_deg, double lift_cm) {
    if (lift_cm > 0.0) {
        lift_to(lift_cm);
    }
    const double motor_deg = constants::arm_deg_to_motor_deg(arm_deg + constants::kArmSlackAdjustmentDeg);
    if (macros::pose_now().arm_deg < kClawLowDeg) {
        arm_pivot::move_to(motor_deg);
        return;
    }
    pros::Task task([motor_deg] {
        wait_until([] { return macros::pose_now().arm_deg < kClawLowDeg; }, kClawLowMaxMs);
        arm_pivot::move_to(motor_deg);
    });
}

/** In the background: both side toggles stroke up, down, up together, then brake. */
void flick_side_toggles() {
    pros::Task task([] {
        ToggleStrokes left{pros::Motor(ports::kSideToggleLeft), 0};
        ToggleStrokes right{pros::Motor(ports::kSideToggleRight), 0};
        const std::uint32_t start = pros::millis();
        while (!(left.done() && right.done()) && pros::millis() - start < kToggleMaxMs) {
            const std::uint32_t elapsed = pros::millis() - start;
            left.update(elapsed);
            right.update(elapsed);
            pros::delay(5);
        }
        side_toggle_motors.brake();
    });
}

/**
 * In the background, timed from the auton's start: kHoldBeforeEndMs before end_ms the lift and arm stop and hold
 * (cancelling any wait or swing), and kDropBeforeEndMs before it the claw opens, so the last pin drops wherever the run
 * has got to.
 */
void drop_at_deadline(std::uint32_t end_ms) {
    pros::Task task([end_ms] {
        std::uint32_t wake = autons::auton_start_ms();
        if (wake == 0) {
            wake = pros::millis();
        }
        pros::Task::delay_until(&wake, end_ms - kHoldBeforeEndMs);
        macros::stop();
        pros::Task::delay_until(&wake, kHoldBeforeEndMs - kDropBeforeEndMs);
        claw::release();
    });
}

/** The preload's lift height over a goal of `tier`: kPreloadLiftCm plus that goal's extra height. */
double preload_lift_cm(int tier) {
    if (tier == kNeutral) {
        return kPreloadLiftCm + kNeutralGoalExtraCm;
    }
    if (tier == kCenter) {
        return kPreloadLiftCm + kCenterGoalExtraCm;
    }
    return kPreloadLiftCm;
}

/**
 * Swings the preload to its scoring pose (about 312 deg) with the lift to lift_cm: one steady swing at max_speed_deg_s,
 * or the fast swing when it's 0. Returns at once.
 */
void swing_preload(double lift_cm, float max_speed_deg_s) {
    macros::aim_steady({lift_cm, kPreloadArmDeg}, max_speed_deg_s);
}

/**
 * Swings the arm onto its back hard stop and holds it pressed there, with the lift to lift_cm: one steady swing at
 * max_speed_deg_s, or the fast swing when it's 0. Returns at once.
 */
void swing_onto_back_stop(double lift_cm, float max_speed_deg_s) {
    macros::aim_back_stop(lift_cm, max_speed_deg_s);
}

/** Whether a preload swing has landed: the lift arrived, and the arm arrived or pressed on its back stop. */
bool preload_ready() {
    return arm_pivot::on_back_stop() ? lift_arrived() : arrived();
}

/**
 * Starts the preload slam in the background and returns at once: the lift driven down at its down power until it
 * stalls (moving under kSlamStillCm for kSlamStallMs, kSlamMaxMs at most), which with this stringing forces it down
 * onto the post, then held there. score() waits for it to finish before the claw opens.
 */
void slam_preload() {
    slamming = true;
    subsystems::elevator::extension::set_manual(-constants::kExtensionDownPower);
    pros::Task task([] {
        const std::uint32_t start = pros::millis();
        double still_cm = macros::pose_now().lift_cm;
        std::uint32_t still_since = start;
        while (pros::millis() - start < kSlamMaxMs) {
            pros::delay(10);
            const std::uint32_t now = pros::millis();
            const double lift_cm = macros::pose_now().lift_cm;
            if (std::fabs(lift_cm - still_cm) >= kSlamStillCm) {
                still_cm = lift_cm;
                still_since = now;
            } else if (now - still_since >= kSlamStallMs) {
                break;
            }
        }
        subsystems::elevator::extension::hold();
        slamming = false;
    });
}

}
