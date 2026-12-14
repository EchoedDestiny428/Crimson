#include "autons/mechanism.hpp"
#include "config/elevator.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/angle.hpp"
#include "util/units.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

namespace autons::mech {

namespace {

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
constexpr std::uint32_t kLowerFirstMaxMs = 300;
constexpr double kClawLowDeg = 55.0;
constexpr double kArmLowDeg = 60.0;
constexpr std::uint32_t kClawLowMaxMs = 1200;
constexpr double kLiftStillCm = 0.1;
constexpr std::uint32_t kLiftStillMs = 100;
constexpr std::uint32_t kHomeBelowYMaxMs = 2000;
constexpr std::uint32_t kHoldBeforeEndMs = 100;
constexpr std::uint32_t kDropBeforeEndMs = 20;
constexpr std::uint32_t kSlamMaxMs = 1000;
constexpr double kSlamStillCm = 0.1;
constexpr std::uint32_t kSlamStallMs = 100;
constexpr std::uint32_t kPollMs = 10;

std::atomic<bool> slamming{false};

/** kGripMs after a grab: the lift up to the swing carry height if the arm is still low and the lift is under it. */
void carry_after_grip() {
    elevator::when(
        nullptr,
        [] {
            const double carry = config::elevator::kSwingCarryLiftCm;
            if (elevator::claw_closed() && elevator::pose().arm_deg < kArmLowDeg &&
                elevator::target().lift_cm < carry) {
                lift_to(carry);
            }
        },
        kGripMs, false);
}

/** Whether the arm is headed to a scoring pose: behind the front, and not waiting at vertical mid two-move aim. */
bool arm_sent() {
    const double arm = elevator::target().arm_deg;
    return arm > kArmSentAboveDeg && std::fabs(arm - config::elevator::kArmVerticalDeg) > kArmVerticalBandDeg;
}

/** Whether the arm is aimed at a low scoring angle (past horizontal behind), where a score skips the lift-up. */
bool at_low_angle() {
    return elevator::target().arm_deg > kLowAngleAboveDeg;
}

/**
 * Blocks until the claw can open: the lift arrived and the arm pressed on its back stop, or everything arrived with
 * the arm inside a kSteadyBandDeg band for kStillHoldMs. Gives up after timeout_ms.
 */
void wait_ready(std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    std::uint32_t since = 0;
    double low = 0.0;
    double high = 0.0;
    while (pros::millis() - start < timeout_ms) {
        const std::uint32_t now = pros::millis();
        const double arm = elevator::pose().arm_deg;
        if (elevator::on_back_stop()) {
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
        pros::delay(kPollMs);
    }
}

/** Holds the lift at held_cm, then drops it to 0 once the arm swings back past arm_deg (unless retargeted meanwhile).
 */
void lower_lift_once_arm_below(double held_cm, double arm_deg) {
    lift_to(held_cm);
    elevator::when([arm_deg] { return !(elevator::pose().arm_deg >= arm_deg); },
                   [held_cm] {
                       if (std::fabs(elevator::target().lift_cm - held_cm) < 0.01) {
                           lift_to(0.0);
                       }
                   },
                   kLowerLiftMaxMs, false);
}

/** Homes the arm while the lift holds its height until the arm is past straight up, then lowers the lift to 0. */
void home_then_lower() {
    const double held = elevator::target().lift_cm;
    elevator::home();
    lower_lift_once_arm_below(held, kHomeLowerBelowArmDeg);
}

}

/** Whether the lift is within kArriveLiftCm of its target. */
bool lift_arrived() {
    return std::fabs(elevator::pose().lift_cm - elevator::target().lift_cm) < kArriveLiftCm;
}

/** Whether the lift has arrived and the arm is within kArriveArmDeg of its target. */
bool arrived() {
    return lift_arrived() && std::fabs(elevator::pose().arm_deg - elevator::target().arm_deg) < kArriveArmDeg;
}

/** Sends the lift to cm (above its start). */
void lift_to(double cm) {
    elevator::set_lift_cm(cm);
}

/** Runs fn on the elevator task delay_ms from now. */
void after(std::uint32_t delay_ms, std::function<void()> fn) {
    elevator::when(nullptr, std::move(fn), delay_ms, false);
}

/** Closes the claw and returns; kGripMs later the lift goes to the carry height if the arm is still low. */
void grab_now() {
    elevator::close_claw();
    carry_after_grip();
}

/**
 * Closes the claw and waits kGripMs for the grip; with carry, then raises the lift to the carry height if it's below
 * it (without, the lift stays put, e.g. for a wall pin still in its holder).
 */
void grab_wait(bool carry) {
    elevator::close_claw();
    pros::delay(kGripMs);
    const double carry_cm = config::elevator::kSwingCarryLiftCm;
    if (carry && elevator::target().lift_cm < carry_cm) {
        lift_to(carry_cm);
    }
}

/**
 * Runs alongside a drive at a pin and grabs on the first of three: the robot's centre within within_in of (x, y), the
 * robot stopped (under 0.1 in over 150 ms, after its first 200 ms), or the drive ending (its timeout or settle). The
 * lift goes to 0 first, as grab_near() does; with lift_down_power, it is pushed down open-loop at that power instead
 * (until the carry lift after the grip). carry false: just close the claw, without grab_now()'s lift to the carry
 * height.
 */
void grab_near_or_stopped(float x, float y, float within_in, bool carry, int lift_down_power) {
    if (lift_down_power > 0) {
        elevator::set_lift_power(-lift_down_power);
    } else {
        lift_to(0.0);
    }
    const std::uint32_t start = pros::millis();
    lemlib::Pose window = chassis.getPose();
    std::uint32_t window_ms = start;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        if (std::hypot(pose.x - x, pose.y - y) <= within_in) {
            break;
        }
        const std::uint32_t now = pros::millis();
        if (now - window_ms >= 150) {
            const bool stopped = std::hypot(pose.x - window.x, pose.y - window.y) < 0.1f;
            if (stopped && now - start >= 200) {
                break;
            }
            window = pose;
            window_ms = now;
        }
        pros::delay(kPollMs);
    }
    if (carry) {
        grab_now();
    } else {
        elevator::close_claw();
    }
}

/** The claw's reach ahead of the robot's centre (in), for chassis.moveClawTo. */
float claw_reach() {
    return static_cast<float>(config::elevator::kClawReachIn);
}

/**
 * The claw's reach (in) with the arm where it is now: kClawReachIn (measured on the hard stop) plus how much further the
 * arm's end is out, kArmLengthCm * (sin(now) - sin(on the stop)). For moveClawTo with the arm off the stop, e.g. a
 * front score.
 */
float claw_reach_at_arm() {
    namespace cfg = config::elevator;
    const double on_stop = util::deg_to_rad(cfg::kArmAtHardstopDeg);
    const double now = util::deg_to_rad(elevator::pose().arm_deg - cfg::kArmHardstopDeg + cfg::kArmAtHardstopDeg);
    return static_cast<float>(cfg::kClawReachIn + util::cm_to_in(static_cast<float>(
                                                       cfg::kArmLengthCm * (std::sin(now) - std::sin(on_stop)))));
}

/** How far the claw (reach() ahead of the robot's centre along its facing) is from (x, y), in. */
float claw_distance(float x, float y, float (*reach)()) {
    const lemlib::Pose pose = chassis.getPose();
    const float h = static_cast<float>(util::deg_to_rad(pose.theta)); // facing h in the field frame points along (cos h, -sin h)
    const float claw_in = reach();
    return std::hypot(pose.x + claw_in * std::cos(h) - x, pose.y - claw_in * std::sin(h) - y);
}

/**
 * moveClawTo (x, y) at full speed until the claw is within slow_within_in of it, then the rest at slow_speed (done
 * within 0.5 in, as the pin drives). brake_ms > 0: in between, both sides brake in HOLD for that long (back to BRAKE
 * after), a hard stop before the slow part; slow_speed 0 stops there instead. Returns as soon as the slow part starts,
 * so grab_claw_near() can follow.
 */
void claw_to_slowing(float x, float y, float (*reach)(), int timeout, float slow_within_in, int slow_speed,
                     int slow_timeout, int brake_ms) {
    chassis.moveClawTo(x, y, reach, timeout);
    wait_until([x, y, reach, slow_within_in] { return !chassis.isInMotion() || claw_distance(x, y, reach) < slow_within_in; },
               static_cast<std::uint32_t>(timeout));
    chassis.cancelMotion();
    if (brake_ms > 0) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        left_motors.brake();
        right_motors.brake();
        pros::delay(brake_ms);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    }
    if (slow_speed <= 0) {
        return;
    }
    chassis.moveClawTo(x, y, reach, slow_timeout, {.maxSpeed = slow_speed, .minSpeed = 1, .earlyExitRange = 0.5});
}

/**
 * Drives straight along `heading` at `power` (out of 127), holding the heading (2 power per degree off, no steering at
 * a point), until it can't go further (under 0.1 in in 150 ms, after the first 300 ms) or timeout_ms. Then stops.
 */
void push_straight(double heading, int power, int timeout_ms) {
    chassis.cancelMotion();
    const std::uint32_t start = pros::millis();
    lemlib::Pose window = chassis.getPose();
    std::uint32_t window_ms = start;
    while (pros::millis() - start < static_cast<std::uint32_t>(timeout_ms)) {
        const lemlib::Pose pose = chassis.getPose();
        const double off = util::wrap_signed_degrees(heading - pose.theta); // > 0: turn clockwise, the left side faster
        const int turn = static_cast<int>(std::clamp(2.0 * off, -20.0, 20.0));
        left_motors.move(power + turn);
        right_motors.move(power - turn);
        const std::uint32_t now = pros::millis();
        if (now - window_ms >= 150) {
            if (now - start >= 300 && std::hypot(pose.x - window.x, pose.y - window.y) < 0.1f) {
                break;
            }
            window = pose;
            window_ms = now;
        }
        pros::delay(kPollMs);
    }
    left_motors.move(0);
    right_motors.move(0);
}

/**
 * Turns in place to face (x, y), forcefully: at least 25 power (3 per degree off, at most 60), not LemLib's turn,
 * whose exit lets it stop short of a small correction. Done within 0.5 deg for 80 ms, or at timeout_ms; it brakes in
 * HOLD inside that band (back to BRAKE after). offset_deg turns that much past facing it (< 0: left, counterclockwise).
 * Returns the heading it aimed at.
 */
double face_point(float x, float y, int timeout_ms, double offset_deg) {
    chassis.cancelMotion();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    const auto heading_to = [x, y, offset_deg] {
        const lemlib::Pose pose = chassis.getPose(); // facing h points along (cos h, -sin h)
        return util::wrap_degrees(util::rad_to_deg(std::atan2(-(y - pose.y), x - pose.x)) + offset_deg);
    };
    const std::uint32_t start = pros::millis();
    std::uint32_t within_since = 0;
    double target = heading_to();
    while (pros::millis() - start < static_cast<std::uint32_t>(timeout_ms)) {
        target = heading_to();
        const double off = util::wrap_signed_degrees(target - chassis.getPose().theta); // > 0: clockwise
        const std::uint32_t now = pros::millis();
        if (std::fabs(off) < 0.5) {
            left_motors.brake();
            right_motors.brake();
            if (within_since == 0) {
                within_since = now;
            } else if (now - within_since >= 80) {
                break;
            }
        } else {
            within_since = 0;
            const int power = static_cast<int>(std::copysign(std::clamp(3.0 * std::fabs(off), 25.0, 60.0), off));
            left_motors.move(power);
            right_motors.move(-power);
        }
        pros::delay(kPollMs);
    }
    left_motors.brake();
    right_motors.brake();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    return target;
}

/**
 * grab_near() for a moveClawTo drive: the same, but measured from the claw (reach() ahead of the robot's centre along
 * its facing; claw_reach() by default, claw_reach_at_arm() with the arm off its stop) to the pin at (x, y), grabbing
 * within within_in (1 in by default) of it. carry false: just close the claw, without grab_now()'s lift to the carry
 * height.
 */
void grab_claw_near(float x, float y, float (*reach)(), float within_in, bool carry) {
    bool lowered = false;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float h = static_cast<float>(util::deg_to_rad(pose.theta)); // facing h in the field frame points along (cos h, -sin h)
        const float claw_in = reach();
        const float distance = std::hypot(pose.x + claw_in * std::cos(h) - x, pose.y - claw_in * std::sin(h) - y);
        if (!lowered && distance <= kLowerWithinIn) {
            lift_to(0.0);
            lowered = true;
        }
        if (distance <= within_in) {
            break;
        }
        pros::delay(kPollMs);
    }
    if (!lowered) {
        lift_to(0.0);
        wait_until(lift_arrived, kLowerFirstMaxMs);
    }
    if (carry) {
        grab_now();
    } else {
        elevator::close_claw();
    }
}

/**
 * Runs alongside the drive to a free-standing pin at (x, y): the lift to 0 within kLowerWithinIn, then grab_now()
 * within within_in (1 in by default) or when the drive ends.
 */
void grab_near(float x, float y, float within_in) {
    bool lowered = false;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float distance = std::hypot(pose.x - x, pose.y - y);
        if (!lowered && distance <= kLowerWithinIn) {
            lift_to(0.0);
            lowered = true;
        }
        if (distance <= within_in) {
            break;
        }
        pros::delay(kPollMs);
    }
    if (!lowered) {
        lift_to(0.0);
        wait_until(lift_arrived, kLowerFirstMaxMs);
    }
    grab_now();
}

/**
 * Blocks until the claw is low enough to drive at the next pin: the arm under kClawLowDeg and the lift arrived (or
 * still for kLiftStillMs), kClawLowMaxMs at most.
 */
void wait_claw_low() {
    const std::uint32_t start = pros::millis();
    double still_lift = elevator::pose().lift_cm;
    std::uint32_t still_since = start;
    while (true) {
        const std::uint32_t now = pros::millis();
        const Pose pose = elevator::pose();
        if (std::fabs(pose.lift_cm - still_lift) >= kLiftStillCm) {
            still_lift = pose.lift_cm;
            still_since = now;
        }
        const bool lift_done = lift_arrived() || now - still_since >= kLiftStillMs;
        if ((pose.arm_deg < kClawLowDeg && lift_done) || now - start >= kClawLowMaxMs) {
            return;
        }
        pros::delay(kPollMs);
    }
}

/**
 * Blocks until the arm, swinging home, is forward of vertical (or kClawLowMaxMs passes). From there it falls below
 * kClawLowDeg within about 0.26 s, before the robot has driven 2 in, so the next drive can start without
 * wait_claw_low().
 */
void wait_arm_forward() {
    wait_until([] { return elevator::pose().arm_deg < config::elevator::kArmVerticalDeg; }, kClawLowMaxMs);
}

/** In the background: once the robot's y drops below y (or kHomeBelowYMaxMs passes), home_then_lower(). */
void home_when_below_y(float y) {
    elevator::when([y] { return !(chassis.getPose().y > y); }, home_then_lower, kHomeBelowYMaxMs, false);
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
        lift_to(std::max(0.0, elevator::target().lift_cm - how.push_down_cm));
    }
    wait_ready(kScoreReadyMaxMs);
    if (how.wait_rocking) {
        elevator::wait_steady();
    }
    pros::delay(how.settle_ms);
    elevator::open_claw();
    pros::delay(how.drop_ms);
    if (how.raise_cm > 0.0 && !at_low_angle()) {
        lift_to(elevator::target().lift_cm + how.raise_cm);
        wait_until(lift_arrived, kRaiseMaxMs);
    }
    const double held = elevator::target().lift_cm;
    if (how.park_arm_deg > 0.0) {
        elevator::park_arm(how.park_arm_deg);
    } else {
        elevator::home();
    }
    if (how.lower_below_arm_deg > 0.0) {
        lower_lift_once_arm_below(held, how.lower_below_arm_deg);
    }
}

/** Opens the claw once any slam is down and ready (wait_ready), leaving the arm and lift where they are: the last pin of a run. */
void release_when_arrived() {
    wait_until([] { return !slamming.load(); }, kSlamMaxMs); // a slam first finishes forcing the lift down
    wait_ready(kReleaseReadyMaxMs);
    elevator::open_claw();
}

/**
 * Lifts the arm off its front hard stop to arm_deg so the claw clears a wall pin's holder on the way in, and (lift_cm >
 * 0) the lift to lift_cm so the claw grabs that much higher. If the arm is still swinging home, it waits until the arm
 * is below kClawLowDeg (kClawLowMaxMs at most) so the home's fast swing isn't cut short.
 */
void raise_for_wall_pin(double arm_deg, double lift_cm) {
    if (lift_cm > 0.0) {
        lift_to(lift_cm);
    }
    if (elevator::pose().arm_deg < kClawLowDeg) {
        elevator::park_arm(arm_deg);
        return;
    }
    elevator::when([] { return elevator::pose().arm_deg < kClawLowDeg; }, [arm_deg] { elevator::park_arm(arm_deg); },
                   kClawLowMaxMs, false);
}

/** In the background: both side toggles stroke up, down, up together, then brake. */
void flick_side_toggles() {
    subsystems::side_toggle::flick();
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
        elevator::stop();
        pros::Task::delay_until(&wake, kHoldBeforeEndMs - kDropBeforeEndMs);
        elevator::open_claw();
    });
}

/** The preload's lift height over a goal: kPreloadLiftCm plus that goal's extra height. */
double preload_lift_cm(Goal goal) {
    if (goal == Goal::Neutral) {
        return kPreloadLiftCm + kNeutralGoalExtraCm;
    }
    if (goal == Goal::Center) {
        return kPreloadLiftCm + kCenterGoalExtraCm;
    }
    return kPreloadLiftCm;
}

/** Swings the preload to its scoring angle with the lift to lift_cm, in one steady swing. Returns at once. */
void swing_preload(double lift_cm) {
    elevator::aim({lift_cm, kPreloadArmDeg}, kPreloadSwing);
}

/** Whether a preload swing has landed: the lift arrived, and the arm arrived or pressed on its back stop. */
bool preload_ready() {
    return elevator::on_back_stop() ? lift_arrived() : arrived();
}

/**
 * Starts the preload slam in the background and returns at once: the lift driven down at its down power until it
 * stalls (moving under kSlamStillCm for kSlamStallMs, kSlamMaxMs at most), which with this stringing forces it down
 * onto the post, then held there. score() waits for it to finish before the claw opens.
 */
void slam_preload() {
    slamming = true;
    elevator::set_lift_power(-config::elevator::lift::kDownPower);
    elevator::when(
        [still_cm = elevator::pose().lift_cm, still_since = pros::millis()]() mutable {
            const std::uint32_t now = pros::millis();
            const double lift_cm = elevator::pose().lift_cm;
            if (std::fabs(lift_cm - still_cm) >= kSlamStillCm) {
                still_cm = lift_cm;
                still_since = now;
                return false;
            }
            return now - still_since >= kSlamStallMs;
        },
        [] {
            elevator::hold_lift();
            slamming = false;
        },
        kSlamMaxMs, false);
}

}
