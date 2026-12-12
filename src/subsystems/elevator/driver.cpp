#include "subsystems/elevator/driver.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/elevator.hpp"
#include "devices.hpp"
#include "pros/rtos.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "subsystems/elevator/lift.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace subsystems::elevator::driver {

namespace {

namespace controls = config::controls;
namespace cfg = config::driver;

// A score: to the level while R1 is held, then (once it's let go and the elevator is there) L1's slam, the claw
// letting go, and the arm home with the lift held. ResetLower and Rezero are B's home and reset (home_reset_button).
enum class Step { Idle, ToLevel, Slam, Release, ArmHome, ResetLower, Rezero };

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kCmPerLiftDeg = 1.0 / (360.0 * config::elevator::kLiftMotorTurnsPerCm);

int selected = 1;
int scoring_level = 1;
Step step = Step::Idle;
bool drop_asked = false;
std::uint32_t step_ms = 0;
std::uint32_t drop_asked_ms = 0;
double slam_to_cm = 0.0;
double stall_window_cm = kNaN;
std::uint32_t stall_window_ms = 0;
std::uint32_t carry_at_ms = 0;

/** Whether a button was pressed since the last check. */
bool pressed(controls::Button button) {
    return controller.get_digital_new_press(button);
}

/** Whether a button is held. */
bool held(controls::Button button) {
    return controller.get_digital(button);
}

/** Moves the score on to `next`, restarting its clock and the slam's stall window. */
void go(Step next) {
    step = next;
    step_ms = pros::millis();
    stall_window_cm = kNaN;
}

/** Whether the lift and arm are settled on the scoring level's preset (the arm only swings once the lift is up). */
bool at_level() {
    const Pose want = preset(scoring_level, Goal::Alliance);
    return settled() && std::fabs(target().arm_deg - want.arm_deg) < cfg::kScoreArmMatchDeg;
}

/** Whether the lift moved less than `cm` over the last `window_ms`. */
bool lift_stalled_by(double cm, std::uint32_t window_ms) {
    const std::uint32_t now = pros::millis();
    const double height = lift::height_cm();
    if (std::isnan(stall_window_cm)) {
        stall_window_cm = height;
        stall_window_ms = now;
        return false;
    }
    if (now - stall_window_ms < window_ms) {
        return false;
    }
    const bool still = std::fabs(height - stall_window_cm) < cm;
    stall_window_cm = height;
    stall_window_ms = now;
    return still;
}

/** Whether the lift moved less than cfg::kSlamStallCm over the last cfg::kSlamStallMs. */
bool lift_stalled() {
    return lift_stalled_by(cfg::kSlamStallCm, cfg::kSlamStallMs);
}

/**
 * A toggles the claw. Closing grabs, and once the claw has hold (cfg::kCarryDelayMs) the lift carries the piece;
 * opening drops whatever it holds where it is.
 */
void claw_button() {
    if (!pressed(controls::kClaw)) {
        return;
    }
    if (claw_closed()) {
        open_claw();
        carry_at_ms = 0;
        return;
    }
    close_claw();
    const std::uint32_t at = pros::millis() + cfg::kCarryDelayMs;
    carry_at_ms = at == 0 ? 1 : at;
}

/** Raises a grabbed piece to cfg::kCarryLiftCm once its delay is up, unless the claw opened or a score started. */
void update_carry() {
    if (carry_at_ms == 0 || static_cast<std::int32_t>(pros::millis() - carry_at_ms) < 0) {
        return;
    }
    carry_at_ms = 0;
    if (step == Step::Idle && claw_closed() && !(lift::target_cm() >= cfg::kCarryLiftCm)) {
        set_lift_cm(cfg::kCarryLiftCm);
    }
}

/**
 * B: home and reset. Cancels any score or carry, homes the arm (arm::home re-zeros it on the hard stop) and brings the
 * lift down to 0 on its normal move; advance_score's ResetLower step forces the last cfg::kResetForceWithinCm at full
 * power, and Rezero re-zeros the lift once it stalls, as elevator::zero_lift() does at power-on.
 */
void home_reset_button() {
    if (!pressed(controls::kHomeReset)) {
        return;
    }
    drop_asked = false;
    carry_at_ms = 0;
    home(1.0f);
    set_lift_cm(0.0); // to the bottom even with the claw closed; Rezero puts it at home_lift_cm() after
    go(Step::ResetLower);
}

/**
 * R1: pressing sends the elevator to the picked level (the lift first, then the arm), and while it is held a new pick
 * goes there instead; letting go asks for the drop, which happens once the elevator is there.
 */
void score_button() {
    const bool holding = held(controls::kScore);
    if (step == Step::Idle && holding) {
        carry_at_ms = 0;
        drop_asked = false;
        scoring_level = selected;
        to_stage(scoring_level, Goal::Alliance, 1.0f);
        go(Step::ToLevel);
        return;
    }
    if (step != Step::ToLevel || drop_asked) {
        return;
    }
    if (!holding) {
        drop_asked = true;
        drop_asked_ms = pros::millis();
    } else if (selected != scoring_level) {
        scoring_level = selected;
        to_stage(scoring_level, Goal::Alliance, 1.0f);
        go(Step::ToLevel);
    }
}

/** The drop, at the level: L1 slams down cfg::kL1SlamFraction of the way to the lift's hard stop; the rest let go. */
void drop() {
    if (scoring_level != 1) {
        open_claw();
        go(Step::Release);
        return;
    }
    const double hover_cm = lift::height_cm();
    const double stop_cm = config::elevator::lift::kZeroForcedDeg * kCmPerLiftDeg;
    slam_to_cm = hover_cm - cfg::kL1SlamFraction * (hover_cm - stop_cm);
    set_lift_power(-config::elevator::lift::kDownPower);
    go(Step::Slam);
}

/** One step of a score. */
void advance_score() {
    const std::uint32_t elapsed = pros::millis() - step_ms;
    switch (step) {
    case Step::Idle:
        break;
    case Step::ToLevel:
        if (drop_asked && (at_level() || pros::millis() - drop_asked_ms > cfg::kScoreMoveTimeoutMs)) {
            drop();
        }
        break;
    case Step::Slam:
        if (lift::height_cm() <= slam_to_cm || lift_stalled() || elapsed > cfg::kSlamTimeoutMs) {
            set_lift_power(0);
            open_claw();
            go(Step::Release);
        }
        break;
    case Step::Release:
        if (elapsed >= cfg::kReleaseMs) {
            swing_arm_paced(config::elevator::kHomeArmDeg);
            go(Step::ArmHome);
        }
        break;
    case Step::ResetLower:
        if (lift::height_cm() <= cfg::kResetForceWithinCm || elapsed > cfg::kResetLowerTimeoutMs) {
            set_lift_power(-config::elevator::lift::kZeroPower);
            go(Step::Rezero);
        }
        break;
    case Step::Rezero: {
        // Stalled: moved less than the power-on zero's step over its window (lift_stalled's window, in cm).
        const bool stalled = elapsed >= config::elevator::lift::kZeroStallMs && lift_stalled_by(
            config::elevator::lift::kZeroStallDeg * kCmPerLiftDeg, config::elevator::lift::kZeroStallMs);
        if (stalled || elapsed > config::elevator::lift::kZeroTimeoutMs) {
            rezero_lift(config::elevator::lift::kZeroForcedDeg * kCmPerLiftDeg);
            set_lift_cm(home_lift_cm());
            go(Step::Idle);
        }
        break;
    }
    case Step::ArmHome:
        if (std::fabs(pose().arm_deg - config::elevator::kHomeArmDeg) < cfg::kHomeArriveDeg ||
            elapsed > cfg::kScoreMoveTimeoutMs) {
            home(1.0f);
            go(Step::Idle);
        }
        break;
    }
}

}

/** One driver-control tick of the elevator: L1 / L2 pick the level, A toggles the claw, R1 scores. */
void update() {
    if (pressed(controls::kStageUp)) {
        selected = std::min(selected + 1, cfg::kTopStage);
    }
    if (pressed(controls::kStageDown)) {
        selected = std::max(selected - 1, 1);
    }
    if (step == Step::Idle) {
        claw_button();
    }
    home_reset_button();
    score_button();
    advance_score();
    update_carry();
}

/** Ends driver control: drops any score in progress and the carry, and stops the elevator where it is. */
void stop() {
    step = Step::Idle;
    drop_asked = false;
    carry_at_ms = 0;
    elevator::stop();
}

/** The level L1 / L2 have picked, 1 to config::driver::kTopStage. */
int selected_stage() {
    return selected;
}

/** The goal the presets are for: alliance, for now. */
Goal goal() {
    return Goal::Alliance;
}

/** Whether a score is in progress. */
bool scoring() {
    return step != Step::Idle;
}

}
