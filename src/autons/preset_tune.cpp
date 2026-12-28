#include "autons/preset_tune.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "config/preset_tune.hpp"
#include "config/controls.hpp"
#include "config/presets.hpp"
#include "devices.hpp"
#include "display/screen.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>

// Front and back preset tuning, in driver control (pick "Preset tune" on the selector, then start driver control). R1
// and R2 only pick the stage, and Right cycles the goal, without moving the elevator. L1 sends the elevator to that
// stage's front preset, A to its back preset, and leaves it there, with the claw left as it is. Once it has arrived,
// Up / Down and the right stick microadjust it. Left prints the tuned row and stays on that preset. R1+R2 shows every
// current preset on the brain. X and L2 toggle the claw. B homes.
namespace autons::preset_tune {

namespace {

namespace cfg = config::preset_tune;

namespace elevator = subsystems::elevator;
using elevator::Goal;
using elevator::Pose;

enum class Phase { Waiting, Moving, Adjusting, Showing };

constexpr std::array<const char*, 3> kGoalNames{"AL", "NE", "CE"};
constexpr std::array<const char*, 3> kGoalWords{"alliance", "neutral", "center"};

Phase phase = Phase::Waiting;
int selected_stage = 1;
int selected_goal = 0;
bool tuning_front = true;
bool showing_saved = false;
std::uint32_t phase_started_ms = 0;
std::uint32_t next_step_ms = 0;
std::uint32_t shown_ms = 0;

int stage() {
    return selected_stage;
}

Goal goal() {
    return static_cast<Goal>(selected_goal);
}

/** True on the press that first holds R1 and R2 together. Leaves a lone R1 / R2 press for select(). */
bool dump_combo() {
    const bool up = controller.get_digital(config::controls::kStageUp);
    const bool down = controller.get_digital(config::controls::kStageDown);
    if (!up || !down) {
        return false;
    }
    const bool up_new = controller.get_digital_new_press(config::controls::kStageUp);
    const bool down_new = controller.get_digital_new_press(config::controls::kStageDown);
    return up_new || down_new;
}

/** Draws every current front and back preset on the brain. */
void draw_saved(bool clear) {
    display::screen::hold(true);
    pros::screen::set_eraser(0x000000);
    pros::screen::set_pen(0xFFFFFF);
    if (clear) {
        pros::screen::erase();
    }
    pros::screen::print(pros::E_TEXT_SMALL, 8, 2, "SAVED PRESETS   extra %.2f   R1+R2 hide",
                        elevator::neutral_extra_cm());
    pros::screen::print(pros::E_TEXT_SMALL, 8, 16, "     AL lift/arm     NE lift/arm     CE lift/arm");
    int y = 30;
    for (int front = 1; front >= 0; --front) {
        for (int s = 1; s <= config::presets::kTopStage; ++s) {
            const Pose al = elevator::preset(s, Goal::Alliance, front == 1);
            const Pose ne = elevator::preset(s, Goal::Neutral, front == 1);
            const Pose ce = elevator::preset(s, Goal::Center, front == 1);
            const char side = front == 1 ? 'F' : 'B';
            pros::screen::print(pros::E_TEXT_SMALL, 8, y, "%c%d  %5.2f/%5.1f   %5.2f/%5.1f   %5.2f/%5.1f", side, s,
                                al.lift_cm, al.arm_deg, ne.lift_cm, ne.arm_deg, ce.lift_cm, ce.arm_deg);
            y += 14;
        }
    }
}

/** Prints every current front and back preset row to the terminal. */
void print_saved() {
    std::printf("NEUTRAL EXTRA: %.2f\n", elevator::neutral_extra_cm());
    for (int s = 1; s <= config::presets::kTopStage; ++s) {
        const Pose al = elevator::preset(s, Goal::Alliance, true);
        const Pose ne = elevator::preset(s, Goal::Neutral, true);
        const Pose ce = elevator::preset(s, Goal::Center, true);
        std::printf("FRONT L%d: {{{%.2f, %.1f}, {%.2f, %.1f}, {%.2f, %.1f}}},\n", s, al.lift_cm, al.arm_deg, ne.lift_cm,
                    ne.arm_deg, ce.lift_cm, ce.arm_deg);
    }
    for (int s = 1; s <= config::presets::kTopStage; ++s) {
        const Pose al = elevator::preset(s, Goal::Alliance, false);
        const Pose ne = elevator::preset(s, Goal::Neutral, false);
        const Pose ce = elevator::preset(s, Goal::Center, false);
        std::printf("PRESET L%d: .on = {{{%.2f, %.1f}, {%.2f, %.1f}, {%.2f, %.1f}}},\n", s, al.lift_cm, al.arm_deg,
                    ne.lift_cm, ne.arm_deg, ce.lift_cm, ce.arm_deg);
    }
}

void hide_saved() {
    showing_saved = false;
    display::screen::hold(false);
}

/** R1 steps the stage up, R2 steps it down, and Right cycles the goal. None of them moves the elevator. */
bool select() {
    const int before_stage = selected_stage;
    const int before_goal = selected_goal;
    if (controller.get_digital_new_press(config::controls::kStageUp) &&
        !controller.get_digital(config::controls::kStageDown)) {
        selected_stage = std::min(selected_stage + 1, config::presets::kTopStage);
    }
    if (controller.get_digital_new_press(config::controls::kStageDown) &&
        !controller.get_digital(config::controls::kStageUp)) {
        selected_stage = std::max(selected_stage - 1, 1);
    }
    if (controller.get_digital_new_press(config::controls::kGoalCycle)) {
        selected_goal = (selected_goal + 1) % 3;
    }
    return selected_stage != before_stage || selected_goal != before_goal;
}

/** Sends the elevator to the selected preset, front or back. The claw is left as it is. */
void go_to_preset(bool front) {
    tuning_front = front;
    elevator::aim(elevator::preset(stage(), goal(), tuning_front));
    phase = Phase::Moving;
    phase_started_ms = pros::millis();
}

/**
 * One adjustment tick, with nothing held: Up / Down step the lift, the right stick steps the arm (up raises the pin,
 * a smaller angle), at most once per kRepeatMs.
 */
void adjust() {
    if (pros::millis() < next_step_ms) {
        return;
    }
    const int lift_steps = controller.get_digital(cfg::kLiftUp) ? 1 : controller.get_digital(cfg::kLiftDown) ? -1 : 0;
    const int stick = controller.get_analog(cfg::kTuneArm);
    const int arm_steps = stick > cfg::kStickThreshold ? -1 : stick < -cfg::kStickThreshold ? 1 : 0;
    if (lift_steps == 0 && arm_steps == 0) {
        return;
    }
    elevator::tune(stage(), goal(), lift_steps * cfg::kLiftStepCm, arm_steps * cfg::kArmStepDeg, tuning_front);
    next_step_ms = pros::millis() + cfg::kRepeatMs;
    elevator::aim(elevator::preset(stage(), goal(), tuning_front));
}

/** Shows the live lift height and arm angle, the preset being edited, and which preset it is. */
void show() {
    const Pose now = elevator::pose();
    const Pose set = elevator::preset(stage(), goal(), tuning_front);
    const char side = tuning_front ? 'F' : 'B';
    controller.print(0, 0, "%c%d %s L%4.1f A%4.0f", side, stage(), kGoalNames[static_cast<std::size_t>(goal())],
                     now.lift_cm, now.arm_deg);
    if (config::presets::kNeutralFollowsAlliance && goal() == Goal::Neutral) {
        controller.print(1, 0, "EX %4.2f L%5.2f", elevator::neutral_extra_cm(), set.lift_cm);
    } else {
        controller.print(1, 0, "SET L%5.2f A%5.1f", set.lift_cm, set.arm_deg);
    }
    const char* state = phase == Phase::Waiting ? "L1/A go " : phase == Phase::Moving ? "moving  " : "adj LEFT";
    controller.print(2, 0, "%c%d %s %s", side, stage(), kGoalNames[static_cast<std::size_t>(goal())], state);
}

/** Prints a confirmed preset's row on the controller and the terminal, as config/presets.hpp writes it. */
void print_result() {
    const std::array<Pose, 3> on{elevator::preset(stage(), Goal::Alliance, tuning_front),
                                 elevator::preset(stage(), Goal::Neutral, tuning_front),
                                 elevator::preset(stage(), Goal::Center, tuning_front)};
    if (tuning_front) {
        std::printf("FRONT L%d %s: {{{%.2f, %.1f}, {%.2f, %.1f}, {%.2f, %.1f}}},\n", stage(),
                    kGoalWords[static_cast<std::size_t>(goal())], on[0].lift_cm, on[0].arm_deg, on[1].lift_cm,
                    on[1].arm_deg, on[2].lift_cm, on[2].arm_deg);
    } else {
        std::printf("PRESET L%d %s: .on = {{{%.2f, %.1f}, {%.2f, %.1f}, {%.2f, %.1f}}},\n", stage(),
                    kGoalWords[static_cast<std::size_t>(goal())], on[0].lift_cm, on[0].arm_deg, on[1].lift_cm,
                    on[1].arm_deg, on[2].lift_cm, on[2].arm_deg);
    }
    const Pose set = on[static_cast<std::size_t>(goal())];
    if (config::presets::kNeutralFollowsAlliance && goal() == Goal::Neutral) {
        std::printf("NEUTRAL EXTRA: %.2f\n", elevator::neutral_extra_cm());
        controller.print(0, 0, "SAVED NE EXTRA  ");
        controller.print(1, 0, "EXTRA %5.2f cm  ", elevator::neutral_extra_cm());
        controller.print(2, 0, "LIFT  %6.2f cm  ", set.lift_cm);
        return;
    }
    controller.print(0, 0, "SAVED %c%d %s   ", tuning_front ? 'F' : 'B', stage(),
                     kGoalNames[static_cast<std::size_t>(goal())]);
    controller.print(1, 0, "LIFT %6.2f cm  ", set.lift_cm);
    controller.print(2, 0, "ARM  %6.1f deg ", set.arm_deg);
}

}

/** The selector's setup for "Preset tune": nothing to place, the robot stays where it is. */
void setup() {}

/** Starts on front L1 of the alliance goal, without moving the elevator until L1 or A is pressed. */
void start() {
    selected_stage = 1;
    selected_goal = 0;
    tuning_front = true;
    showing_saved = false;
    display::screen::hold(false);
    shown_ms = 0;
    next_step_ms = 0;
    phase = Phase::Waiting;
    controller.get_digital_new_press(cfg::kConfirm);
    controller.get_digital_new_press(config::controls::kScore);
    controller.get_digital_new_press(config::controls::kStageUp);
    controller.get_digital_new_press(config::controls::kStageDown);
    controller.get_digital_new_press(config::controls::kGoalCycle);
    controller.get_digital_new_press(config::controls::kClawToggle);
    controller.get_digital_new_press(config::controls::kClawToggleAlt);
    controller.get_digital_new_press(config::controls::kHomeOpenClaw);
    controller.get_digital_new_press(config::controls::kHomeKeepClaw);
}

/** One driver-control tick of the tuning. */
void update() {
    const std::uint32_t now = pros::millis();
    if (dump_combo()) {
        if (showing_saved) {
            hide_saved();
        } else {
            showing_saved = true;
            draw_saved(true);
            print_saved();
        }
    }
    if (select() && phase != Phase::Waiting) {
        phase = Phase::Waiting;
    }
    if (controller.get_digital_new_press(config::controls::kClawToggle)) {
        elevator::toggle_claw();
    }
    if (controller.get_digital_new_press(config::controls::kClawToggleAlt)) {
        elevator::toggle_claw();
    }
    if (controller.get_digital_new_press(config::controls::kScore)) {
        go_to_preset(true);
    }
    if (controller.get_digital_new_press(config::controls::kHomeKeepClaw)) {
        go_to_preset(false);
    }
    if (controller.get_digital_new_press(config::controls::kHomeOpenClaw)) {
        elevator::home();
        phase = Phase::Waiting;
    }

    switch (phase) {
    case Phase::Waiting:
        controller.get_digital_new_press(cfg::kConfirm);
        break;
    case Phase::Moving: {
        controller.get_digital_new_press(cfg::kConfirm);
        const std::uint32_t waited_ms = now - phase_started_ms;
        if ((waited_ms >= cfg::kArriveMinMs && elevator::settled()) || waited_ms >= cfg::kArriveTimeoutMs) {
            phase = Phase::Adjusting;
        }
        break;
    }
    case Phase::Adjusting:
        adjust();
        if (controller.get_digital_new_press(cfg::kConfirm)) {
            print_result();
            phase = Phase::Showing;
            phase_started_ms = now;
            return;
        }
        break;
    case Phase::Showing:
        if (now - phase_started_ms >= cfg::kShowResultMs) {
            phase = Phase::Adjusting;
        }
        return;
    }
    if (now - shown_ms >= cfg::kShowEveryMs) {
        shown_ms = now;
        show();
        if (showing_saved) {
            draw_saved(false);
        }
    }
}

}
