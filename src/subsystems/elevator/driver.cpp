#include "subsystems/elevator/driver.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/elevator.hpp"
#include "config/presets.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "subsystems/elevator/arm.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "subsystems/elevator/lift.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace subsystems::elevator::driver {

namespace {

namespace controls = config::controls;
namespace cfg = config::driver;
using config::presets::kStages;
using config::presets::kTopStage;

// An arm target under this is on the home side, in front.
constexpr double kFrontSideMaxDeg = 90.0;

enum class ScorePhase { Idle, Opened, Raising, FrontOpened };

int selected = 1;
Goal goal_now = Goal::Alliance;
bool score_held = false;
bool l1_overridden = false;
bool lift_manual = false;
ScorePhase score_phase = ScorePhase::Idle;
std::uint32_t score_at_ms = 0;
std::uint32_t l1_down_ms = 0;
bool release_at_home = false;
std::uint32_t home_at_ms = 0;
int claw_seen = -1;
std::uint32_t carry_at_ms = 0;
std::uint32_t carry_command = 0;
bool clamp_pending = false;
std::uint32_t clamped_at_ms = 0;
bool clamp_raised = false;
double clamp_from_cm = 0.0;
double clamp_to_cm = 0.0;
float lift_cap = config::presets::kStageLiftPowerFraction;
std::uint32_t next_tune_ms = 0;
std::uint32_t right_down_ms = 0;
bool right_was_down = false;
std::atomic<bool> jog_on{false};
bool lift_jogged = false;
bool arm_jogged = false;

/** Whether a button is held. */
bool held(controls::Button button) {
    return controller.get_digital(button);
}

/** Whether a button was pressed since the last check. */
bool pressed(controls::Button button) {
    return controller.get_digital_new_press(button);
}

/** The stage the elevator was last sent to, -1 for none. */
int stage_now() {
    return target_stage().value_or(-1);
}

/** The stage row for a stage number, or nullptr off the stages (home, none). */
const config::presets::Stage* stage_row(int stage) {
    return stage >= 1 && stage <= kTopStage ? &kStages[static_cast<std::size_t>(stage - 1)] : nullptr;
}

/** Whether the lift is within config::elevator::kLiftArrivedCm of its target. */
bool lift_arrived() {
    return std::fabs(lift::target_cm() - lift::height_cm()) < config::elevator::kLiftArrivedCm;
}

/**
 * The lift and arm to a stage on the current goal (0: home), at the stage moves' power cap; with front, to its front
 * preset.
 */
void go_to_stage(int stage, bool front = false) {
    carry_at_ms = 0;
    lift_cap = config::presets::kStageLiftPowerFraction;
    to_stage(std::clamp(stage, 0, kTopStage), goal_now, lift_cap, front);
}

/** The stage whose front preset the elevator was last sent to, or 0 for none. */
int front_stage() {
    const int stage = stage_now();
    return stage > config::presets::kFrontStageOffset ? stage - config::presets::kFrontStageOffset : 0;
}

/** Home after a score's raise: as go_to_stage(0), but the lift holds up until the arm is back past vertical. */
void home_after_score() {
    carry_at_ms = 0;
    lift_cap = config::presets::kStageLiftPowerFraction;
    home(lift_cap, config::elevator::kArmVerticalDeg, cfg::kScoreLowerMaxMs);
}

/** After a clamp: lifts to the carry height if the lift is headed lower, remembering where it was headed. */
void lift_off_floor() {
    const double before = lift::target_cm();
    if (!(before >= config::elevator::kCarryLiftCm)) {
        lift::set_target_cm(config::elevator::kCarryLiftCm, lift_cap);
        clamp_raised = true;
        clamp_from_cm = std::isfinite(before) ? before : 0.0;
        clamp_to_cm = config::elevator::kCarryLiftCm;
    }
}

/** After an unclamp: undoes the clamp's lift, unless something else has moved the lift since. */
void lower_after_unclamp() {
    if (clamp_raised && std::fabs(lift::target_cm() - clamp_to_cm) < cfg::kClampStillThereCm) {
        lift::set_target_cm(clamp_from_cm, lift_cap);
    }
    clamp_raised = false;
}

/** L2 and X toggle the claw; a clamp lifts the cup off the floor cfg::kClampLiftDelayMs later. */
void claw_buttons() {
    if (pressed(controls::kClawToggle) || pressed(controls::kClawToggleAlt)) {
        toggle_claw();
        clamp_pending = claw_closed();
        clamped_at_ms = pros::millis();
        if (clamp_pending) {
            clamp_raised = false;
        } else {
            lower_after_unclamp();
        }
    }
    if (clamp_pending && pros::millis() - clamped_at_ms >= cfg::kClampLiftDelayMs) {
        clamp_pending = false;
        lift_off_floor();
    }
}

/**
 * R1 and R2 step the selected stage, unless both are held (tuning). At a front preset the elevator follows to the new
 * stage's front preset.
 */
void select_stage(bool tuning_presets) {
    int next = selected;
    if (!tuning_presets && pressed(controls::kStageUp) && !held(controls::kStageDown)) {
        next = std::min(next + 1, kTopStage);
    }
    if (!tuning_presets && pressed(controls::kStageDown) && !held(controls::kStageUp)) {
        next = std::max(next - 1, 1);
    }
    if (next == selected) {
        return;
    }
    selected = next;
    if (front_stage() > 0 && score_phase == ScorePhase::Idle) {
        go_to_stage(next, true);
    }
}

/**
 * With R1 and R2 held: Up / Down step the selected stage's preset on the current goal (its front preset while the
 * elevator is at it), the right stick steps its arm, and the elevator follows.
 */
void live_tune() {
    const std::uint32_t now = pros::millis();
    if (now < next_tune_ms) {
        return;
    }
    const int lift_steps = held(controls::kLiftUp) ? 1 : held(controls::kLiftDown) ? -1 : 0;
    const int stick = controller.get_analog(controls::kTuneArm);
    const int arm_steps = stick > cfg::kTuneStickThreshold ? -1 : stick < -cfg::kTuneStickThreshold ? 1 : 0;
    if (lift_steps == 0 && arm_steps == 0) {
        return;
    }
    const bool front = front_stage() == selected;
    tune(selected, goal_now, lift_steps * cfg::kTuneLiftStepCm, arm_steps * cfg::kTuneArmStepDeg, front);
    next_tune_ms = now + cfg::kTuneRepeatMs;
    score_phase = ScorePhase::Idle;
    go_to_stage(selected, front);
}

/**
 * Home as go_to_stage(0); with the claw empty the lift is then re-zeroed at the bottom once the arm is home
 * (zero_lift_after_home; the user, 2026-12-18). Holding a piece, forcing the lift down would push it into the floor
 * and take that as the bottom, so it only homes.
 */
void rehome() {
    go_to_stage(0);
    if (!claw_closed()) {
        zero_lift_after_home();
    }
}

/** A homes now with the claw left as it is (rehome), and makes a held L1 do nothing until it is let go. */
void home_keep_claw_button() {
    if (pressed(controls::kHomeKeepClaw)) {
        score_phase = ScorePhase::Idle;
        release_at_home = false;
        rehome();
        l1_overridden = true;
        score_held = false;
    }
}

/**
 * L1. Held: goes to the selected stage (and follows it if it changes); letting go opens the claw to score. Tapped
 * (let go within cfg::kTapMaxMs; the user, 2026-12-17, L7 too from 2026-12-18): goes to the selected stage's front
 * preset, and a tap there opens the claw to score it in front. A held move starts at the press (home is in front, so
 * it passes the front preset on its way back and a tap only stops it short), except from a front preset, where it
 * waits until the press counts as a hold, so a scoring tap doesn't move the arm.
 */
void score_button(bool tuning_presets, std::uint32_t now) {
    bool go = held(controls::kScore);
    if (l1_overridden) {
        l1_overridden = go;
        go = false;
    }
    if (go && !score_held) {
        l1_down_ms = now;
    }
    const bool tap = now - l1_down_ms < cfg::kTapMaxMs;
    if (tuning_presets) {
        score_held = false;
    } else if (go) {
        score_phase = ScorePhase::Idle;
        release_at_home = false;
        if (stage_now() != selected && !(tap && front_stage() > 0)) {
            go_to_stage(selected);
        }
    } else if (score_held && tap && front_stage() != selected) {
        go_to_stage(selected, true);
    } else if (score_held) {
        open_claw();
        score_phase = tap ? ScorePhase::FrontOpened : ScorePhase::Opened;
        score_at_ms = now;
        cancel_pending();
    }
    score_held = go;
}

/**
 * After the claw opens: config::presets::kRaiseDelayMs later the lift goes up the stage's raise, then the elevator
 * homes once the lift is up or the raise times out, the lift staying up until the arm is back past vertical
 * (home_after_score). A front stage (L7) instead goes vertical with the lift coming down, and stays there until the
 * driver homes. A front preset's score, kRaiseDelayMs after the claw opens, homes the elevator from just off the front
 * stop (L1-L3), but from up on the chainbar only drops the lift, the arm staying where it is until the driver homes
 * (the user, 2026-12-17).
 */
void advance_score(std::uint32_t now) {
    const config::presets::Stage* row = stage_row(stage_now());
    const config::presets::Raise& raise = row != nullptr ? row->raise : config::presets::kRaise;
    if (score_phase == ScorePhase::Opened && now - score_at_ms >= config::presets::kRaiseDelayMs) {
        if (row != nullptr && row->front) {
            begin_command(std::nullopt);
            arm::move_to(config::elevator::kArmVerticalDeg);
            lift::set_target_cm(home_lift_cm(), lift_cap);
            score_phase = ScorePhase::Idle;
        } else {
            lift_cap = raise.power_fraction;
            const double extra_cm = goal_now == Goal::Neutral ? raise.neutral_extra_cm : 0.0;
            lift::set_target_cm(lift::target_cm() + raise.cm + extra_cm, lift_cap);
            score_phase = ScorePhase::Raising;
            score_at_ms = now;
        }
    } else if (score_phase == ScorePhase::Raising && (lift_arrived() || now - score_at_ms >= raise.timeout_ms)) {
        score_phase = ScorePhase::Idle;
        home_after_score();
    } else if (score_phase == ScorePhase::FrontOpened && now - score_at_ms >= config::presets::kRaiseDelayMs) {
        score_phase = ScorePhase::Idle;
        if (arm::target_deg() < kFrontSideMaxDeg) {
            go_to_stage(0);
        } else {
            begin_command(std::nullopt);
            lift::set_target_cm(home_lift_cm(), lift_cap);
        }
    }
}

/**
 * B homes, then opens the claw once the arm is on the hard stop and the lift is home (or the release times out), then
 * re-zeroes the lift (zero_lift_after_home; the user, 2026-12-18). The open is marked seen (claw_seen) so follow_claw
 * doesn't send the lift to the rest height and cancel the re-zero; the re-zero ends there itself.
 */
void home_open_claw_button(std::uint32_t now) {
    if (pressed(controls::kHomeOpenClaw)) {
        score_phase = ScorePhase::Idle;
        go_to_stage(0);
        release_at_home = true;
        home_at_ms = now;
    }
    if (release_at_home && ((!arm::homing() && lift_arrived()) || now - home_at_ms >= cfg::kHomeReleaseTimeoutMs)) {
        release_at_home = false;
        open_claw();
        claw_seen = 0;
        carry_at_ms = 0;
        zero_lift_after_home();
    }
}

/** Up / Down drive the lift by hand (full up, capped down); it holds where it is let go. Not during a jog. */
void manual_lift(bool tuning_presets) {
    if (jog_on) {
        return;
    }
    const bool up = !tuning_presets && held(controls::kLiftUp);
    const bool down = !tuning_presets && held(controls::kLiftDown) && !up;
    if (up || down) {
        score_phase = ScorePhase::Idle;
        lift_manual = true;
        lift::set_manual(up ? cfg::kLiftUpPower : -config::elevator::lift::kDownPower);
    } else if (lift_manual) {
        lift_manual = false;
        lift::hold(lift_cap);
    }
}

/** Whether the elevator is low and idle: not at a stage or front preset, no score or release going, arm in front. */
bool resting() {
    return stage_now() <= 0 && score_phase == ScorePhase::Idle && !release_at_home &&
           arm::target_deg() < kFrontSideMaxDeg;
}

/**
 * Cycles the goal (a tap of Right). At a stage (or its front preset), the elevator goes to that stage on the new goal.
 * Landing on alliance at rest re-homes it, re-zeroing the lift with the claw empty (rehome; the user, 2026-12-18), so
 * a lift that has drifted low comes back. Elsewhere only the lift shifts.
 */
void cycle_goal() {
    const int old_index = static_cast<int>(goal_now);
    const int new_index = (old_index + 1) % static_cast<int>(kGoalCount);
    goal_now = static_cast<Goal>(new_index);
    if (lift_manual) {
        return;
    }
    if (goal_now == Goal::Alliance && resting()) {
        rehome();
    } else if (front_stage() > 0) {
        go_to_stage(front_stage(), true);
    } else if (stage_now() > 0) {
        go_to_stage(stage_now());
    } else {
        lift::set_target_cm(pose().lift_cm + (new_index - old_index) * cfg::kGoalShiftCm, lift_cap);
    }
}

/** A stick's jog power: past cfg::kJogDeadband, scaled so a full stick is max_power; 0 inside it. */
int jog_power(int stick, int max_power) {
    return std::abs(stick) > cfg::kJogDeadband ? stick * max_power / 127 : 0;
}

/** One jog tick: the lift and the arm each run at their stick's power, and hold where they are once it is let go. */
void jog() {
    const int lift_power = jog_power(controller.get_analog(controls::kThrottle), cfg::kJogLiftMaxPower);
    const int arm_power = jog_power(controller.get_analog(controls::kTuneArm), cfg::kJogArmMaxPower);
    if (lift_power != 0) {
        lift::set_manual(lift_power);
        lift_jogged = true;
    } else if (lift_jogged) {
        lift::hold(lift_cap);
        lift_jogged = false;
    }
    if (arm_power != 0) {
        arm::set_manual(arm_power);
        arm_jogged = true;
    } else if (arm_jogged) {
        arm::stop();
        arm_jogged = false;
    }
}

/** Starts a jog: a score, release or carry under way is dropped, pending elevator steps cancelled, and both hold. */
void start_jog() {
    jog_on = true;
    score_phase = ScorePhase::Idle;
    release_at_home = false;
    carry_at_ms = 0;
    lift_manual = true;
    lift_jogged = false;
    arm_jogged = false;
    begin_command(std::nullopt);
    lift::hold(lift_cap);
    arm::stop();
}

/** Ends a jog: both hold where they are, and the pose goes to the terminal as a {lift, arm} pair to paste. */
void end_jog() {
    jog_on = false;
    lift_manual = false;
    lift::hold(lift_cap);
    arm::stop();
    const Pose now = pose();
    std::printf("JOG lift %.2f cm, arm %.1f deg, tip %.1f cm: {%.2f, %.1f}\n", now.lift_cm, now.arm_deg, tip_cm(),
                now.lift_cm, now.arm_deg);
}

/**
 * Right (arm-tuning, the user 2026-12-19): a tap (let go within cfg::kTapMaxMs) cycles the goal on its release
 * (cycle_goal); held longer, the sticks jog the elevator (jog) until it is let go, and the drive stops (jogging()).
 */
void right_button(std::uint32_t now) {
    const bool down = held(controls::kGoalCycle);
    if (down && !right_was_down) {
        right_down_ms = now;
    }
    if (down && !jog_on && now - right_down_ms >= cfg::kTapMaxMs) {
        start_jog();
    }
    if (!down && right_was_down) {
        if (jog_on) {
            end_jog();
        } else {
            cycle_goal();
        }
    }
    right_was_down = down;
    if (jog_on) {
        jog();
    }
}

/**
 * The claw opened or closed outside a score. At home, closing raises the lift to the carry height cfg::kCarryDelayMs
 * later; opening brings it straight back to the driver rest height (home_lift_cm(), as at driver start).
 */
void claw_changed(bool at_home) {
    carry_at_ms = 0;
    if (!at_home) {
        return;
    }
    if (claw_closed()) {
        const std::uint32_t at = pros::millis() + cfg::kCarryDelayMs;
        carry_at_ms = at == 0 ? 1 : at;
        carry_command = command_count();
    } else {
        lift::set_target_cm(home_lift_cm(), lift_cap);
    }
}

/**
 * Follows the claw: the lift carries a held piece at home. Not during a score or while the driver has the lift.
 * Closing counts as home before the first stage too (holding a preload at the start); opening only after a real home.
 */
void follow_claw() {
    const int closed = claw_closed() ? 1 : 0;
    if (closed == claw_seen) {
        return;
    }
    const bool first = claw_seen < 0;
    claw_seen = closed;
    if (score_phase == ScorePhase::Idle && !lift_manual && (!first || closed == 1)) {
        claw_changed(closed == 1 ? stage_now() <= 0 : stage_now() == 0);
    }
}

/** Sends a waiting carry raise once its delay is up, if nothing has taken over and the claw still holds a piece at
 * home. */
void update_carry() {
    if (carry_at_ms == 0 || static_cast<std::int32_t>(pros::millis() - carry_at_ms) < 0) {
        return;
    }
    carry_at_ms = 0;
    const bool at_home = arm::target_deg() < kFrontSideMaxDeg;
    if (carry_command != command_count() || !claw_closed() || !at_home) {
        return;
    }
    if (!(lift::target_cm() >= config::elevator::kCarryLiftCm)) {
        lift::set_target_cm(config::elevator::kCarryLiftCm, lift_cap);
    }
}

}

/** One driver-control tick of the elevator. */
void update() {
    claw_buttons();
    const bool tuning_presets = tuning();
    select_stage(tuning_presets);
    if (tuning_presets) {
        live_tune();
    }
    const std::uint32_t now = pros::millis();
    home_keep_claw_button();
    score_button(tuning_presets, now);
    advance_score(now);
    home_open_claw_button(now);
    manual_lift(tuning_presets);
    right_button(now);
    follow_claw();
    if (lift_manual) {
        carry_at_ms = 0;
    }
    update_carry();
}

/** Ends driver control: clears the score, release, carry and any jog, and stops the elevator where it is. */
void stop() {
    carry_at_ms = 0;
    score_phase = ScorePhase::Idle;
    release_at_home = false;
    score_held = false;
    lift_manual = false;
    jog_on = false;
    right_was_down = false;
    elevator::stop();
}

/** The stage R1 / R2 have selected, 1-7. */
int selected_stage() {
    return selected;
}

/** The goal Right has selected. */
Goal goal() {
    return goal_now;
}

/** Whether R1 and R2 are both held: tuning the selected preset. */
bool tuning() {
    return held(controls::kStageUp) && held(controls::kStageDown);
}

/** Whether Right is held as a jog (arm-tuning): the sticks drive the elevator, so the drive stays still. */
bool jogging() {
    return jog_on;
}

}
