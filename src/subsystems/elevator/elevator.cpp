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
constexpr std::array<const char*, kGoalCount> kGoalNames{"Alliance", "Neutral", "Center"};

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
std::atomic<double> rest_lift_cm{0.0};

double tuned_neutral_extra_cm = config::presets::kNeutralGoalExtraCm;

/** L1-L6 Neutral lift is the alliance lift plus the live extra. The Neutral arm stays as stored. */
void set_neutral_from_alliance(std::array<Pose, kGoalCount>& on) {
    Pose& alliance = on[static_cast<std::size_t>(Goal::Alliance)];
    Pose& neutral = on[static_cast<std::size_t>(Goal::Neutral)];
    neutral.lift_cm = alliance.lift_cm + tuned_neutral_extra_cm;
}

constexpr std::size_t kL1Row = 0;
constexpr std::size_t kL3Row = 2;
constexpr std::size_t kL7Row = kStages.size() - 1;

/**
 * Back L1 and L3 (its arm is high on Neutral, low on alliance) and L7 keep their stored Neutral poses. Every other
 * Neutral lift is alliance plus the extra.
 */
bool neutral_uses_extra(std::size_t row, bool front) {
    if (row == kL7Row) {
        return false;
    }
    return front || (row != kL1Row && row != kL3Row);
}

std::array<std::array<Pose, kGoalCount>, kStages.size()> tuned = [] {
    std::array<std::array<Pose, kGoalCount>, kStages.size()> table{};
    for (std::size_t i = 0; i < kStages.size(); ++i) {
        table[i] = kStages[i].on;
        if (neutral_uses_extra(i, false)) {
            set_neutral_from_alliance(table[i]);
        }
    }
    return table;
}();
auto tuned_front = [] {
    auto table = config::presets::kFrontStages;
    for (std::size_t i = 0; i < table.size(); ++i) {
        if (neutral_uses_extra(i, true)) {
            set_neutral_from_alliance(table[i]);
        }
    }
    return table;
}();

void sync_all_neutrals() {
    for (std::size_t i = 0; i < tuned.size(); ++i) {
        if (neutral_uses_extra(i, false)) {
            set_neutral_from_alliance(tuned[i]);
        }
        if (neutral_uses_extra(i, true)) {
            set_neutral_from_alliance(tuned_front[i]);
        }
    }
}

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
 * a lift under cfg::kCarryLiftCm would set the piece on the floor, so the lift holds that height until the arm
 * passes cfg::kFloorClearDeg (cfg::kFloorClearMaxMs at most). power_fraction as lift::set_target_cm().
 */
void lift_for_swing(double lift_cm, float power_fraction = 1.0f) {
    const bool held_low = claw_closed() && lift_cm < cfg::kCarryLiftCm && arm::angle_deg() < cfg::kFloorClearDeg;
    if (!held_low) {
        lift::set_target_cm(lift_cm, power_fraction);
        return;
    }
    lift::set_target_cm(cfg::kCarryLiftCm, power_fraction);
    when([] { return !(arm::angle_deg() < cfg::kFloorClearDeg); },
         [lift_cm, power_fraction] { lift::set_target_cm(lift_cm, power_fraction); }, cfg::kFloorClearMaxMs, true);
}

/** Whether the lift has no more than `cm` left to climb to its target. */
bool lift_within(double cm) {
    return lift::target_cm() - lift::height_cm() <= cm;
}

/**
 * A low-arm swing to arm_deg while the lift climbs, in one move. If the lift is late when the arm passes
 * config::presets::kLateCheckDeg, the arm holds at kLateHoldDeg until the lift has nearly caught up.
 */
void swing_low_with_lift(double arm_deg) {
    namespace presets = config::presets;
    arm::move_to(arm_deg);
    when([] { return arm::angle_deg() > presets::kLateCheckDeg; },
         [arm_deg] {
             if (lift_within(presets::kLateLiftCm)) {
                 return;
             }
             arm::move_to(presets::kLateHoldDeg);
             when([] { return lift_within(presets::kLateGoCm); }, [arm_deg] { arm::move_to(arm_deg); },
                  presets::kViaVerticalMaxMs, true);
         },
         presets::kViaVerticalMaxMs, true);
}

/** Whether the lift is within cfg::kLiftArrivedCm of its target. */
bool lift_arrived() {
    return std::fabs(lift::target_cm() - lift::height_cm()) < cfg::kLiftArrivedCm;
}

/**
 * The zero's stall check, made as the lift starts down: true once the lift motors have moved less than
 * cfg::lift::kZeroStallDeg over a cfg::lift::kZeroStallMs window.
 */
std::function<bool()> lift_stalled() {
    return [window_ms = pros::millis(), window_deg = lift::motor_deg()]() mutable {
        const std::uint32_t now = pros::millis();
        if (now - window_ms < cfg::lift::kZeroStallMs) {
            return false;
        }
        const double now_deg = lift::motor_deg();
        const bool still = std::fabs(now_deg - window_deg) < cfg::lift::kZeroStallDeg;
        window_deg = now_deg;
        window_ms = now;
        return still;
    };
}

/** Where the lift is now is its bottom, 0, and it holds there. */
void set_lift_zero() {
    lift::set_height_cm(0.0);
    lift::set_target_cm(0.0);
}

}

/** Starts the lift and arm, and the elevator task that runs them. */
void init() {
    lift::init();
    arm::init();
    pros::Task task(run, "Elevator");
}

/**
 * Zeroes the lift at the bottom, blocking for up to cfg::lift::kZeroTimeoutMs: forced down at cfg::lift::kDownPower
 * until it moves less than cfg::lift::kZeroStallDeg in cfg::lift::kZeroStallMs, then that is 0 and it holds there.
 * While the robot is disabled the lift can't move, so this zeroes it where it rests.
 */
void zero_lift() {
    lift::set_manual(-cfg::lift::kDownPower);
    const std::function<bool()> stalled = lift_stalled();
    const std::uint32_t start_ms = pros::millis();
    do {
        pros::delay(kPollMs);
    } while (pros::millis() - start_ms < cfg::lift::kZeroTimeoutMs && !stalled());
    set_lift_zero();
}

/**
 * The re-zero after a home (the user, 2026-12-18; after every score too, 2026-12-31, since the chain skips): once the
 * arm is on its stop (the claw in front, over the floor) and the lift is down at its rest height, the lift is pushed
 * down at cfg::lift::kRezeroPower as zero_lift() does, in the background on the elevator task, and where it stalls is 0;
 * then it goes back up to home_lift_cm(). Returns at once. Skipped if the arm and lift aren't there within wait_ms. A
 * new lift and arm command cancels it, and so does any other lift command before the stall (the driver taking the lift
 * by hand) or the claw closing on a piece, so a stop that isn't the bottom is never taken as 0. Nor is one above
 * cfg::lift::kRezeroMaxCm.
 */
void zero_lift_after_home(std::uint32_t wait_ms) {
    const std::lock_guard lock(mutex);
    when([] { return !arm::homing() && lift_arrived(); },
         [] {
             if (arm::homing() || !lift_arrived() || claw_closed()) {
                 return;
             }
             lift::set_manual(-cfg::lift::kRezeroPower);
             const std::uint32_t mine = lift::commands();
             when([stalled = lift_stalled(),
                   mine]() mutable { return lift::commands() != mine || claw_closed() || stalled(); },
                  [mine] {
                      if (lift::commands() != mine) {
                          return;
                      }
                      if (!claw_closed() && lift::height_cm() < cfg::lift::kRezeroMaxCm) {
                          set_lift_zero();
                      }
                      lift::set_target_cm(home_lift_cm());
                  },
                  cfg::lift::kZeroTimeoutMs, true);
         },
         wait_ms, true);
}

/** Auton and driver control: the arm holds its position. */
void enable() {
    arm::set_hold(true);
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
 * lift goes to home_lift_cm(). With lower_below_arm_deg, the lift holds where it is until the arm is back under that
 * angle (lower_max_ms at most), so the claw can't come down on a stack the arm is still over. Returns at once.
 */
void home(float lift_power_fraction, double lower_below_arm_deg, std::uint32_t lower_max_ms) {
    const std::lock_guard lock(mutex);
    begin_command(0);
    arm::home(cfg::kHomeArmDeg);
    const auto lower = [lift_power_fraction] { lift::set_target_cm(home_lift_cm(), lift_power_fraction); };
    if (lower_below_arm_deg > 0.0) {
        when([lower_below_arm_deg] { return !(pose().arm_deg >= lower_below_arm_deg); }, lower, lower_max_ms, true);
        return;
    }
    lower();
}

/**
 * Driver control's stage move: the lift and arm to the stage's (live-tuned) preset on `goal`. L6's arm waits at vertical
 * until the lift is up; L3's low arm swings straight there, holding only for a late lift (swing_low_with_lift). A pose
 * under the carry height waits for the arm to clear the floor (lift_for_swing). With front, its front preset instead, in
 * one move; its target_stage() is then the stage plus config::presets::kFrontStageOffset.
 * Back L1's arm lands slowly on the back stop and pushes into it, not at its preset angle, on every goal (the user,
 * 2026-12-31; alliance was at full power).
 */
void to_stage(int stage, Goal goal, float lift_power_fraction, bool front) {
    const std::lock_guard lock(mutex);
    if (stage <= 0) {
        home(lift_power_fraction);
        return;
    }
    stage = std::min(stage, config::presets::kTopStage);
    if (front) {
        begin_command(config::presets::kFrontStageOffset + stage);
        const Pose pose = preset(stage, goal, true);
        lift::set_target_cm(pose.lift_cm, lift_power_fraction);
        arm::move_to(pose.arm_deg);
        return;
    }
    begin_command(stage);
    const config::presets::Stage& row = kStages[static_cast<std::size_t>(stage - 1)];
    const Pose pose = preset(stage, goal);
    lift_for_swing(pose.lift_cm, lift_power_fraction);
    const arm::Trial* const trial = arm::trial();
    if (stage == 1) {
        arm::land_on_back_stop();
        return;
    }
    if (!row.via_vertical || (trial != nullptr && trial->direct)) {
        arm::move_to(pose.arm_deg, arm::Swing::Normal, row.slow_finish);
        return;
    }
    if (pose.arm_deg > config::presets::kLateCheckDeg) {
        swing_low_with_lift(pose.arm_deg);
        return;
    }
    arm::move_to(cfg::kArmVerticalDeg);
    const double arm_deg = pose.arm_deg;
    when(lift_arrived, [arm_deg] { arm::move_to(arm_deg); }, config::presets::kViaVerticalMaxMs, true);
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

/** Cancels every pending step, the ones a new command keeps too: an auton stopped part-way (driver skills). */
void clear_pending() {
    const std::lock_guard lock(mutex);
    steps.clear();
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

/**
 * Home's lift height: the carry height while the claw holds a piece, so it stays off the floor; else the rest height
 * (set_rest_lift_cm(): cfg::kRestLiftCm in driver control and the autons).
 */
double home_lift_cm() {
    return claw_closed() ? cfg::kCarryLiftCm : rest_lift_cm.load();
}

/** Where home leaves the lift with the claw open (0 is the bottom). */
void set_rest_lift_cm(double cm) {
    rest_lift_cm = cm;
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

/** Swings the arm to `deg` without taking over from the elevator's current command (a park, a wall-pin raise). */
void park_arm(double deg) {
    arm::move_to(deg);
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

/** A stage's preset on a goal, as live tuning has left it: its back preset, or with front its front one. */
Pose preset(int stage, Goal goal, bool front) {
    const int clamped = std::clamp(stage, 1, config::presets::kTopStage);
    const auto row = static_cast<std::size_t>(clamped - 1);
    const std::array<Pose, kGoalCount>& on = front ? tuned_front[row] : tuned[row];
    if (goal == Goal::Neutral && neutral_uses_extra(row, front)) {
        Pose pose = on[static_cast<std::size_t>(Goal::Neutral)];
        pose.lift_cm = on[static_cast<std::size_t>(Goal::Alliance)].lift_cm + tuned_neutral_extra_cm;
        return pose;
    }
    return on[static_cast<std::size_t>(goal)];
}

/**
 * Steps a stage's preset on a goal (until reboot) and prints the stage's row for pasting into config/presets.hpp:
 * its back preset, or with front its front one. The lift is unclamped. The back arm is unclamped. The front arm stays
 * in config::driver's front tune range.
 */
void tune(int stage, Goal goal, double lift_step_cm, double arm_step_deg, bool front) {
    namespace drv = config::driver;
    const int clamped = std::clamp(stage, 1, config::presets::kTopStage);
    const auto row = static_cast<std::size_t>(clamped - 1);
    std::array<Pose, kGoalCount>& on = front ? tuned_front[row] : tuned[row];
    if (goal == Goal::Neutral && neutral_uses_extra(row, front)) {
        tuned_neutral_extra_cm += lift_step_cm;
        Pose& neutral = on[static_cast<std::size_t>(Goal::Neutral)];
        if (front) {
            neutral.arm_deg =
                std::clamp(neutral.arm_deg + arm_step_deg, drv::kTuneFrontArmMinDeg, drv::kTuneFrontArmMaxDeg);
        } else {
            neutral.arm_deg += arm_step_deg;
        }
        sync_all_neutrals();
        std::printf("NEUTRAL EXTRA: %.2f\n", tuned_neutral_extra_cm);
    } else {
        Pose& cell = on[static_cast<std::size_t>(goal)];
        cell.lift_cm += lift_step_cm;
        if (front) {
            cell.arm_deg = std::clamp(cell.arm_deg + arm_step_deg, drv::kTuneFrontArmMinDeg, drv::kTuneFrontArmMaxDeg);
        } else {
            cell.arm_deg += arm_step_deg;
        }
        if (neutral_uses_extra(row, front)) {
            set_neutral_from_alliance(on);
        }
    }
    if (front) {
        std::printf("FRONT L%d %s: {{{%.3f, %.1f}, {%.3f, %.1f}, {%.3f, %.1f}}},\n", static_cast<int>(row) + 1,
                    kGoalNames[static_cast<std::size_t>(goal)], on[0].lift_cm, on[0].arm_deg, on[1].lift_cm,
                    on[1].arm_deg, on[2].lift_cm, on[2].arm_deg);
        return;
    }
    std::printf("PRESET L%d %s: .on = {{{%.3f, %.1f}, {%.3f, %.1f}, {%.3f, %.1f}}},\n", static_cast<int>(row) + 1,
                kGoalNames[static_cast<std::size_t>(goal)], on[0].lift_cm, on[0].arm_deg, on[1].lift_cm, on[1].arm_deg,
                on[2].lift_cm, on[2].arm_deg);
}

double neutral_extra_cm() {
    return tuned_neutral_extra_cm;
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
