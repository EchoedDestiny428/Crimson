#include "autons/mechanism.hpp"
#include "config/elevator.hpp"
#include "pros/rtos.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/units.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

namespace autons::mech {

namespace {

constexpr std::uint32_t kFlickWaitMaxMs = 1600;
constexpr std::uint32_t kStartTurnMs = 500;
constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;
constexpr std::uint32_t kStillHoldMs = 80;
constexpr double kSteadyBandDeg = 2.0;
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
constexpr int kBackOffMaxMs = 500;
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
// Counts stop_auton() calls, so background steps started before one (the deadline, a delayed slam) do nothing.
std::atomic<std::uint32_t> auton_stops{0};

/** kGripMs after a grab: the lift up to the swing carry height if the arm is still low and the lift is under it. */
void carry_after_grip() {
    elevator::when(
        nullptr,
        [] {
            const double carry = config::elevator::kCarryLiftCm;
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
 * the arm inside a kSteadyBandDeg band for kStillHoldMs (without `steady`, as soon as everything arrived). Gives up
 * after timeout_ms.
 */
void wait_ready(std::uint32_t timeout_ms, bool steady = true) {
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
        } else if (!steady) {
            return;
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

/**
 * Holds the lift at held_cm, then drops it to the rest height once the arm swings back past arm_deg (unless retargeted
 * meanwhile).
 */
void lower_lift_once_arm_below(double held_cm, double arm_deg) {
    lift_to(held_cm);
    elevator::when([arm_deg] { return !(elevator::pose().arm_deg >= arm_deg); },
                   [held_cm] {
                       if (std::fabs(elevator::target().lift_cm - held_cm) < 0.01) {
                           lift_to(config::elevator::kRestLiftCm);
                       }
                   },
                   kLowerLiftMaxMs, false);
}

/**
 * Homes the arm while the lift holds its height until the arm is past straight up, then lowers the lift to 0 and, in the
 * background, re-zeroes it there (elevator::zero_lift_after_home()).
 */
void home_then_lower() {
    const double held = elevator::target().lift_cm;
    elevator::home();
    lower_lift_once_arm_below(held, kHomeLowerBelowArmDeg);
    elevator::zero_lift_after_home(config::elevator::lift::kAutonRezeroWaitMs);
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
    const double carry_cm = config::elevator::kCarryLiftCm;
    if (carry && elevator::target().lift_cm < carry_cm) {
        lift_to(carry_cm);
    }
}

/**
 * Runs alongside the drive to a free-standing pin at (x, y): the lift to 0 within kLowerWithinIn, then grab_now()
 * within kGrabWithinIn or when the drive ends. Distances are from the robot's centre, or with `reach` (claw_reach for a
 * moveClawTo drive) from the claw, reach() ahead of it along its facing (facing h points along (cos h, -sin h)).
 */
void grab_near(float x, float y, float (*reach)()) {
    bool lowered = false;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float ahead = reach != nullptr ? reach() : 0.0f;
        const float h = lemlib::degToRad(pose.theta);
        const float distance = std::hypot(pose.x + ahead * std::cos(h) - x, pose.y - ahead * std::sin(h) - y);
        if (!lowered && distance <= kLowerWithinIn) {
            lift_to(config::elevator::kRestLiftCm);
            lowered = true;
        }
        if (distance <= kGrabWithinIn) {
            break;
        }
        pros::delay(kPollMs);
    }
    if (!lowered) {
        lift_to(config::elevator::kRestLiftCm);
        wait_until(lift_arrived, kLowerFirstMaxMs);
    }
    grab_now();
}

/**
 * Drives straight `in` along the robot's live heading (backwards when `in` is negative, which sets params.forwards),
 * blocking until it gets there, exits early (params.minSpeed / earlyExitRange, to chain into the next move) or
 * timeout_ms passes. Facing h points along (cos h, -sin h).
 */
void drive_straight(float in, int timeout_ms, lemlib::MoveToPointParams params) {
    const lemlib::Pose at = chassis.getPose();
    const float h = lemlib::degToRad(at.theta);
    params.forwards = in >= 0;
    chassis.moveToPoint(at.x + in * std::cos(h), at.y - in * std::sin(h), timeout_ms, params);
    chassis.waitUntilDone();
}

/** The claw's reach ahead of the robot's centre (in), for chassis.moveClawTo. */
float claw_reach() {
    return static_cast<float>(config::elevator::kClawReachIn);
}

/**
 * The claw's reach (in) with the arm where it is now: kClawReachIn (measured on the hard stop) plus how much further
 * the arm's end is out, kArmLengthCm * (sin(now) - sin(on the stop)). For moveClawTo with the arm off the stop, e.g. a
 * front score.
 */
float claw_reach_at_arm() {
    namespace cfg = config::elevator;
    const float on_stop = lemlib::degToRad(static_cast<float>(cfg::kArmAtHardstopDeg));
    const float now = lemlib::degToRad(
        static_cast<float>(elevator::pose().arm_deg - cfg::kArmHardstopDeg + cfg::kArmAtHardstopDeg));
    const float out_cm = static_cast<float>(cfg::kArmLengthCm) * (std::sin(now) - std::sin(on_stop));
    return static_cast<float>(cfg::kClawReachIn) + util::cm_to_in(out_cm);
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
 * pushes the lift down push_down_cm, waits until ready (unless how.wait_ready is off; ready_max_ms at most, steady only
 * with hold_steady) and, with wait_rocking, for the robot to stop rocking, waits settle_ms, opens the claw, waits
 * drop_ms, backs off back_off_in, raises the lift (not at the low angle; on once it is raise_wait_fraction of the way
 * up), then homes or parks the arm with the lift held until the arm is back past lower_below_arm_deg (raise_wait_ms
 * instead of the fraction, if set). A homed lift is then re-zeroed at the bottom in the background, as its chain can
 * skip on the way up. Returns once the arm starts back; with how.stay, right after the drop, the arm and lift left
 * where they are.
 */
void score(const Score& how) {
    wait_until(arm_sent, kArmSentMaxMs);
    wait_until([] { return !slamming.load(); }, kSlamMaxMs);
    if (how.push_down_cm > 0.0) {
        lift_to(std::max(0.0, elevator::target().lift_cm - how.push_down_cm));
    }
    if (how.wait_ready) {
        wait_ready(how.ready_max_ms, how.hold_steady);
    }
    if (how.wait_rocking) {
        elevator::wait_steady();
    }
    pros::delay(how.settle_ms);
    elevator::open_claw();
    pros::delay(how.drop_ms);
    if (how.stay) {
        return;
    }
    if (how.back_off_in > 0.0) {
        drive_straight(-static_cast<float>(how.back_off_in), kBackOffMaxMs, {.minSpeed = 40});
    }
    if (how.raise_cm > 0.0 && !at_low_angle()) {
        const double from = elevator::target().lift_cm;
        lift_to(from + how.raise_cm);
        if (how.raise_wait_ms > 0) {
            pros::delay(how.raise_wait_ms);
        } else if (how.raise_wait_fraction >= 1.0) {
            wait_until(lift_arrived, kRaiseMaxMs);
        } else {
            const double enough = from + how.raise_cm * how.raise_wait_fraction;
            wait_until([enough] { return elevator::pose().lift_cm >= enough; }, kRaiseMaxMs);
        }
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
    if (how.park_arm_deg <= 0.0) {
        elevator::zero_lift_after_home(config::elevator::lift::kAutonRezeroWaitMs);
    }
}

/** Opens the claw once ready (wait_ready), leaving the arm and lift where they are: the last pin of a run. */
void release_when_arrived() {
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
 * The start the autons share (skills, the preload autons, default): grabs the preload and flicks both side toggles.
 * Once they are down (and not before still_ms into the auton), it turns to turn_deg while the last stroke goes up,
 * then returns as soon as the flick is done (kFlickWaitMaxMs at most for each). The user, 2026-12-17: up and down
 * first, then the turn with the last up; the turn is only for the toggles, so the drive goes once they finish (was a
 * 1 s wait). The turn starts ~0.86 s in and the drive ~1.08 s (runs 577-581).
 */
void toggle_start(float turn_deg, std::uint32_t still_ms) {
    grab_now();
    flick_side_toggles();
    wait_until(subsystems::side_toggle::flick_down_done, kFlickWaitMaxMs);
    wait_until([still_ms] { return pros::millis() - autons::auton_start_ms() >= still_ms; }, still_ms);
    chassis.turnToHeading(turn_deg, kStartTurnMs);
    wait_until(subsystems::side_toggle::flick_done, kFlickWaitMaxMs);
}

/**
 * In the background, timed from the auton's start: kHoldBeforeEndMs before end_ms the lift and arm stop and hold
 * (cancelling any wait or swing), and kDropBeforeEndMs before it the claw opens, so the last pin drops wherever the run
 * has got to. Neither happens after a stop_auton().
 */
void drop_at_deadline(std::uint32_t end_ms) {
    const std::uint32_t stops = auton_stops;
    pros::Task task([end_ms, stops] {
        std::uint32_t wake = autons::auton_start_ms();
        if (wake == 0) {
            wake = pros::millis();
        }
        pros::Task::delay_until(&wake, end_ms - kHoldBeforeEndMs);
        if (auton_stops != stops) {
            return;
        }
        elevator::stop();
        pros::Task::delay_until(&wake, kHoldBeforeEndMs - kDropBeforeEndMs);
        if (auton_stops != stops) {
            return;
        }
        elevator::open_claw();
    });
}

/** The preload's lift height over a goal: kPreloadLiftCm plus that goal's extra height. */
double preload_lift_cm(Goal goal) {
    if (goal == Goal::Neutral) {
        return kPreloadLiftCm + subsystems::elevator::neutral_extra_cm();
    }
    if (goal == Goal::Center) {
        return kPreloadLiftCm + kCenterGoalExtraCm;
    }
    return kPreloadLiftCm;
}

/**
 * A goal back-in's slow speed (out of 127) with the piece carried at lift_cm: 1 / speed^2 linear in the height through
 * (kEntryLowLiftCm, kEntryLowSpeed) and (kEntryHighLiftCm, kEntryHighSpeed), clamped to [kEntryHighSpeed,
 * kEntryLowSpeed].
 */
float entry_speed(double lift_cm) {
    const double low = 1.0 / (static_cast<double>(kEntryLowSpeed) * kEntryLowSpeed);
    const double high = 1.0 / (static_cast<double>(kEntryHighSpeed) * kEntryHighSpeed);
    const double t = (lift_cm - kEntryLowLiftCm) / (kEntryHighLiftCm - kEntryLowLiftCm);
    const double inverse_square = low + t * (high - low);
    if (inverse_square <= low) {
        return kEntryLowSpeed;
    }
    return std::clamp(static_cast<float>(1.0 / std::sqrt(inverse_square)), kEntryHighSpeed, kEntryLowSpeed);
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
 * Starts the preload slam in the background and returns at once: the lift driven down at its down power
 * (config::elevator::lift::kDownPower) until it stalls (moving under kSlamStillCm for kSlamStallMs, kSlamMaxMs at
 * most), which with this stringing forces it down onto the post, then held there. With drop_cm, a set depth instead:
 * the lift sent drop_cm below its target, done once it arrives (kSlamMaxMs at most); a stall slam meeting nothing
 * goes to the bottom (the user, 2026-12-18). score() waits for it to finish before the claw opens.
 */
void slam_preload(double drop_cm) {
    slamming = true;
    if (drop_cm > 0.0) {
        lift_to(elevator::target().lift_cm - drop_cm);
        elevator::when(lift_arrived, [] { slamming = false; }, kSlamMaxMs, false);
        return;
    }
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

/**
 * slam_preload(drop_cm) delay_ms from now, in the background. It counts as slamming from the call, so a score() that
 * starts before the slam does still waits for it before the claw opens. Not after a stop_auton().
 */
void slam_preload_after(std::uint32_t delay_ms, double drop_cm) {
    slamming = true;
    const std::uint32_t stops = auton_stops;
    pros::Task task([delay_ms, stops, drop_cm] {
        pros::delay(delay_ms);
        if (auton_stops == stops) {
            slam_preload(drop_cm);
        }
    });
}

/**
 * Stops an auton part-way (driver skills' takeover, after its task is removed): cancels the drive's motions, keeps
 * any drop_at_deadline() or slam_preload_after() still waiting from acting, clears the elevator's pending steps (a
 * slam's end too), and stops the lift and arm where they are.
 */
void stop_auton() {
    ++auton_stops;
    chassis.cancelAllMotions();
    elevator::clear_pending();
    slamming = false;
    elevator::stop();
}

}
