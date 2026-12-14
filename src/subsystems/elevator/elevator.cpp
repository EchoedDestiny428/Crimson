#include "subsystems/elevator/elevator.hpp"
#include "config/driver.hpp"
#include "config/elevator.hpp"
#include "config/presets.hpp"
#include "control/smart_motor.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "subsystems/elevator/arm.hpp"
#include "subsystems/elevator/lift.hpp"
#include "util/angle.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <utility>
#include <vector>

namespace subsystems::elevator {

namespace {

namespace cfg = config::elevator;
using config::presets::kStages;

constexpr std::uint32_t kPollMs = 10;
constexpr int kNoStage = -1;

// A pending step: once ready() is true, or timeout_ms after it was made, the elevator task runs action().
struct Step {
    std::function<bool()> ready;
    std::function<void()> action;
    std::uint32_t start_ms;
    std::uint32_t timeout_ms;
    bool cancel_on_command;
};

pros::RecursiveMutex mutex;
std::vector<Step> steps;
std::atomic<std::uint32_t> commands{0};
std::atomic<std::uint32_t> stops{0};
std::atomic<int> stage_now{kNoStage};

/** Runs every step that is ready or out of time, after taking them all out of the list. */
void run_steps(std::uint32_t now) {
    std::vector<Step> due;
    for (auto it = steps.begin(); it != steps.end();) {
        if ((it->ready && it->ready()) || now - it->start_ms >= it->timeout_ms) {
            due.push_back(std::move(*it));
            it = steps.erase(it);
        } else {
            ++it;
        }
    }
    for (Step& step : due) {
        step.action();
    }
}

/** The elevator task: every control tick, both motors, then the pending steps. */
void run() {
    std::uint32_t now = pros::millis();
    while (true) {
        {
            const std::lock_guard lock(mutex);
            lift::tick();
            arm::tick();
            run_steps(pros::millis());
        }
        pros::Task::delay_until(&now, control::SmartMotor::kTickMs);
    }
}

/**
 * Starts the lift toward lift_cm for a swing that has just been commanded. With a piece in the claw and the arm low,
 * a lift under cfg::kSwingCarryLiftCm would set the piece on the floor, so the lift holds that height until the arm
 * passes cfg::kFloorClearDeg (cfg::kFloorClearMaxMs at most).
 */
void lift_for_swing(double lift_cm) {
    const bool held_low = claw_closed() && lift_cm < cfg::kSwingCarryLiftCm && arm::angle_deg() < cfg::kFloorClearDeg;
    if (!held_low) {
        lift::set_target_cm(lift_cm);
        return;
    }
    lift::set_target_cm(cfg::kSwingCarryLiftCm);
    when([] { return !(arm::angle_deg() < cfg::kFloorClearDeg); }, [lift_cm] { lift::set_target_cm(lift_cm); },
         cfg::kFloorClearMaxMs, true);
}

/** Whether the lift is within cfg::kLiftArrivedCm of its target. */
bool lift_arrived() {
    return std::fabs(lift::target_cm() - lift::height_cm()) < cfg::kLiftArrivedCm;
}

}

/** Starts the lift and arm, and the elevator task that runs them. */
void init() {
    lift::init();
    arm::init();
    pros::Task task(run, "Elevator");
}

/**
 * Zeroes the lift, blocking for up to cfg::lift::kZeroTimeoutMs: forced down until it stalls, it reads
 * cfg::lift::kZeroForcedDeg, so 0 is where its string relaxes; then it holds at 0. While the robot is disabled the lift
 * can't move, so this zeroes it where it rests.
 */
void zero_lift() {
    const double cm_per_deg = 1.0 / (360.0 * cfg::kLiftMotorTurnsPerCm);
    lift::set_manual(-cfg::lift::kZeroPower);
    const std::uint32_t start_ms = pros::millis();
    std::uint32_t window_ms = start_ms;
    double window_cm = lift::height_cm();
    while (pros::millis() - start_ms < cfg::lift::kZeroTimeoutMs) {
        pros::delay(kPollMs);
        if (pros::millis() - window_ms < cfg::lift::kZeroStallMs) {
            continue;
        }
        const double now_cm = lift::height_cm();
        if (std::fabs(now_cm - window_cm) < cfg::lift::kZeroStallDeg * cm_per_deg) {
            break;
        }
        window_cm = now_cm;
        window_ms = pros::millis();
    }
    lift::set_height_cm(cfg::lift::kZeroForcedDeg * cm_per_deg);
    lift::set_target_cm(0.0);
}

/**
 * Zeroes the arm, blocking for up to cfg::arm::kHomePushTimeoutMs: pushed down onto its front hard stop until it
 * stalls, it reads cfg::kArmHardstopDeg there, and stays pressed down onto the stop (the counterbanding lifts it off
 * otherwise). While the robot is disabled the arm can't move, so this zeroes it where it rests.
 */
void zero_arm() {
    arm::zero();
}

/**
 * Auton and driver control: the arm holds its position, with its usual minimum push. An arm meant to be home (its
 * target at or below cfg::kHomeArmDeg) is homed again instead, back down onto its hard stop and pressed there: it coasts
 * while disabled, and the counterbanding lifts it off the stop.
 */
void enable() {
    const bool home_arm = arm::target_deg() <= cfg::kHomeArmDeg;
    arm::set_hold(true);
    arm::set_min_power(-1.0f);
    arm::set_active_hold(false);
    if (home_arm) {
        arm::home(cfg::kHomeArmDeg);
    }
}

/** Disabled: the arm coasts and the lift holds where it is. */
void disable() {
    arm::set_hold(false);
    lift::hold();
}

/**
 * Starts the lift and arm toward `pose` as `how` says, and returns. A pose below the swing carry height holds that
 * height while a held piece is low (lift_for_swing). Swings ease in and out, gentler the higher the lift.
 */
void aim(Pose pose, const Aim& how) {
    const std::lock_guard lock(mutex);
    begin_command(std::nullopt);
    if (how.onto_back_stop) {
        arm::push_to_back_stop(how.steady_deg_per_s);
        lift_for_swing(pose.lift_cm);
    } else if (how.via_arm_deg > 0.0) {
        arm::move_to(how.via_arm_deg);
        lift_for_swing(pose.lift_cm);
        const double via = how.via_arm_deg;
        const double lift_go_cm = how.via_lift_fraction * pose.lift_cm;
        const double final_deg = pose.arm_deg;
        const float speed = how.via_swing_deg_per_s;
        const std::uint32_t hang_ms = how.via_hang_ms;
        when(
            [via, lift_go_cm] {
                return std::fabs(arm::angle_deg() - via) < cfg::kViaArrivedDeg &&
                       lift::height_cm() >= lift_go_cm - cfg::kViaLiftToleranceCm;
            },
            [final_deg, speed, hang_ms] {
                when(nullptr, [final_deg, speed] { arm::move_steady(final_deg, speed); }, hang_ms, true);
            },
            how.via_timeout_ms, true);
    } else if (how.steady_deg_per_s > 0.0f) {
        arm::move_steady(pose.arm_deg, how.steady_deg_per_s);
        lift_for_swing(pose.lift_cm);
    } else {
        arm::move_to(pose.arm_deg);
        lift_for_swing(pose.lift_cm);
    }
}

/**
 * Home, the intake pose: the arm swings to cfg::kHomeArmDeg and is pushed onto its hard stop (re-zeroing it), and the
 * lift goes to home_lift_cm(). Returns at once.
 */
void home(float lift_power_fraction) {
    const std::lock_guard lock(mutex);
    begin_command(0);
    lift::set_target_cm(home_lift_cm(), lift_power_fraction);
    arm::home(cfg::kHomeArmDeg);
}

/**
 * Driver control's stage move: the lift to the stage's preset on `goal` first, and once it is there (or
 * config::presets::kLiftFirstMaxMs passes) the arm on a paced swing (arm::move_paced).
 */
void to_stage(int stage, Goal goal, float lift_power_fraction) {
    const std::lock_guard lock(mutex);
    if (stage <= 0) {
        home(lift_power_fraction);
        return;
    }
    stage = std::min(stage, config::presets::kTopStage);
    begin_command(stage);
    const Pose pose = preset(stage, goal);
    lift::set_target_cm(pose.lift_cm, lift_power_fraction);
    const double arm_deg = pose.arm_deg;
    when(lift_arrived, [arm_deg] { arm::move_paced(arm_deg); }, config::presets::kLiftFirstMaxMs, true);
}

/** Swings the arm alone to `deg` on a paced swing (arm::move_paced), without taking over from the current command. */
void swing_arm_paced(double deg) {
    arm::move_paced(deg);
}

/** Stops the lift and arm where they are, and cancels any pending move and any wait_steady() in progress. */
void stop() {
    const std::lock_guard lock(mutex);
    ++stops;
    begin_command(std::nullopt);
    lift::hold();
    arm::stop();
}

/**
 * Marks a new lift and arm command: counts it, records which stage it goes to (none for an auton pose), and cancels
 * the pending steps that a new command overrides.
 */
void begin_command(std::optional<int> stage) {
    const std::lock_guard lock(mutex);
    ++commands;
    stage_now = stage.value_or(kNoStage);
    cancel_pending();
}

/** Cancels the pending steps that a new command overrides (the floor clear, a two-move's second swing, L6's wait). */
void cancel_pending() {
    const std::lock_guard lock(mutex);
    std::erase_if(steps, [](const Step& step) { return step.cancel_on_command; });
}

/**
 * Runs `action` on the elevator task once `ready` returns true (checked now, then every control tick) or timeout_ms
 * passes. With cancel_on_command, a later lift and arm command (begin_command) cancels it.
 */
void when(std::function<bool()> ready, std::function<void()> action, std::uint32_t timeout_ms, bool cancel_on_command) {
    const std::lock_guard lock(mutex);
    if ((ready && ready()) || timeout_ms == 0) {
        action();
        return;
    }
    steps.push_back({std::move(ready), std::move(action), pros::millis(), timeout_ms, cancel_on_command});
}

/** Whether the lift and arm have both settled (a home counts once it is on the hard stop). */
bool settled() {
    return lift::is_settled() && arm::is_settled();
}

/**
 * With the lift above cfg::kSteadyLiftCm, blocks until the robot has stopped rocking (see config). False only if
 * stop() cancelled it; a timeout, or no IMU reading, returns true so the score still happens.
 */
bool wait_steady() {
    if (!(pose().lift_cm >= cfg::kSteadyLiftCm)) {
        return true;
    }
    const std::uint32_t mine = stops;
    const std::uint32_t start = pros::millis();
    std::uint32_t calm_since = 0;
    while (stops == mine) {
        const std::uint32_t now = pros::millis();
        const pros::imu_gyro_s_t rate = imu.get_gyro_rate();
        const double tilt_rate = std::hypot(rate.x, rate.y);
        if (!std::isfinite(tilt_rate) || now - start >= cfg::kSteadyTimeoutMs) {
            return true;
        }
        if (tilt_rate < cfg::kSteadyDegPerS) {
            if (calm_since == 0) {
                calm_since = now == 0 ? 1 : now;
            }
            if (now - calm_since >= cfg::kSteadyHoldMs) {
                return true;
            }
        } else {
            calm_since = 0;
        }
        pros::delay(kPollMs);
    }
    return false;
}

/** Home's lift height: the carry height while the claw holds a piece, so it stays off the floor; else 0. */
double home_lift_cm() {
    return claw_closed() ? config::driver::kCarryLiftCm : 0.0;
}

/** Sends the lift to `cm` without taking over from the elevator's current command (autons' lift-only moves). */
void set_lift_cm(double cm) {
    lift::set_target_cm(cm);
}

/** Open-loop lift power (the preload slam), until the next lift move or hold_lift(). */
void set_lift_power(int power) {
    lift::set_manual(power);
}

/** Holds the lift where it is now. */
void hold_lift() {
    lift::hold();
}

/** Open-loop arm power (bench tuning), until the next arm move or hold_arm(). */
void set_arm_power(int power) {
    arm::set_manual(power);
}

/** Holds the arm where it is now. */
void hold_arm() {
    arm::stop();
}

/** Swings the arm alone to `deg` as one steady swing at max_speed_deg_s (bench tuning's slow swings). */
void swing_arm(double deg, float max_speed_deg_s) {
    arm::move_steady(deg, max_speed_deg_s);
}

/** Declares the lift to be at `cm` now, re-zeroing it (bench tuning's auto-zero). */
void rezero_lift(double cm) {
    lift::set_height_cm(cm);
}

/** Declares the arm to be at `deg` now, re-zeroing it (bench tuning's auto-zero). */
void rezero_arm(double deg) {
    arm::set_angle_deg(deg);
}

/** Swings the arm to `deg` without taking over from the elevator's current command (a park, a wall-pin raise). */
void park_arm(double deg) {
    arm::move_to(deg);
}

/** The arm's minimum push toward its target for now (an auton's own); negative puts cfg::arm::kMinPower back. */
void set_arm_min_power(float power) {
    arm::set_min_power(power);
}

/** The arm held actively (gravity feedforward, a stiff spring near the target, never braked) instead of braked. */
void set_arm_active_hold(bool on) {
    arm::set_active_hold(on);
}

/** Whether the arm is pressing on its back hard stop. */
bool on_back_stop() {
    return arm::on_back_stop();
}

/** Opens the claw: the piston retracted is the open claw. */
void open_claw() {
    claw_piston.retract();
}

/** Closes the claw. */
void close_claw() {
    claw_piston.extend();
}

/** Toggles the claw. */
void toggle_claw() {
    claw_piston.toggle();
}

/** Whether the claw is closed. */
bool claw_closed() {
    return claw_piston.is_extended();
}

/** A stage's preset on a goal (config/presets.hpp). */
Pose preset(int stage, Goal goal) {
    const auto row = static_cast<std::size_t>(std::clamp(stage, 1, config::presets::kTopStage) - 1);
    return kStages[row].on[static_cast<std::size_t>(goal)];
}

/** Lift height and arm angle now. */
Pose pose() {
    return {lift::height_cm(), arm::angle_deg()};
}

/** Lift and arm targets now. */
Pose target() {
    return {lift::target_cm(), arm::target_deg()};
}

/** Height of the claw tip above the tiles, from the lift and arm now. */
double tip_cm() {
    const Pose now = pose();
    return cfg::kPivotHeightCm + now.lift_cm - cfg::kArmLengthCm * std::cos(util::deg_to_rad(now.arm_deg));
}

/** The stage the last command went to (0 home), or none after an auton pose, stop() or before the first command. */
std::optional<int> target_stage() {
    const int stage = stage_now;
    return stage == kNoStage ? std::nullopt : std::optional<int>(stage);
}

/** How many lift and arm commands have started; a change means something has taken over. */
std::uint32_t command_count() {
    return commands;
}

}
