#include "display/controller_hud.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/presets.hpp"
#include "devices.hpp"
#include "display/motor_temps.hpp"
#include "subsystems/elevator/driver.hpp"
#include "subsystems/elevator/elevator.hpp"
#include <array>
#include <cstdint>

namespace display::controller_hud {

namespace {

namespace elevator = subsystems::elevator;

// The controller drops text sent faster than ~50 ms, and takes one message (text or rumble) per slot.
constexpr std::uint32_t kPrintMs = 60;
constexpr std::array<char, elevator::kGoalCount> kGoalLetters{'A', 'N', 'C'};

static_assert(config::driver::kGoalRumbles.size() == elevator::kGoalCount);

std::uint32_t last_print_ms = 0;
int line = 0;
int last_selected = -1;
int last_goal = -1;
const char* rumble_pending = nullptr;
std::uint32_t last_rumble_ms = 0;

/** Queues `pattern` (nullptr: none) for the next print slot when `value` has changed since the last look, not on the
 * first look. */
void rumble_on_change(int value, int& last, const char* pattern) {
    if (value != last && last != -1 && pattern != nullptr) {
        rumble_pending = pattern;
    }
    last = value;
}

/** What landing on goal `goal` from goal `before` (-1: none) buzzes: its pattern, or config::driver::kRumbleStop when
 * it has none and `before` kept buzzing. */
const char* goal_rumble(int goal, int before) {
    const char* pattern = config::driver::kGoalRumbles[static_cast<std::size_t>(goal)];
    const bool before_repeats =
        before >= 0 && config::driver::kGoalRumbleRepeatMs[static_cast<std::size_t>(before)] > 0;
    return pattern == nullptr && before_repeats ? config::driver::kRumbleStop : pattern;
}

}

/**
 * The controller readout, one line per print slot. Line 1: lift cm and arm deg. Line 2: the claw tip height, the goal
 * and the selected stage, or while tuning the preset being tuned (SETF at a front preset). Line 3: the stage being
 * driven to (T, or F for a front preset) and its targets, JOG and the claw tip height while Right jogs the elevator
 * (arm-tuning), or the hottest motor while one overheats. Selecting
 * config::driver::kBuzzStage, or changing the goal (config::driver::kGoalRumbles), buzzes in the next slot; the center
 * goal keeps buzzing while it stays selected (config::driver::kGoalRumbleRepeatMs), and leaving it sends
 * config::driver::kRumbleStop. The log-dump button (printing every log over the terminal) is commented out: Left is
 * driver skills' takeover now (the user, 2026-12-17).
 */
void update() {
    // if (controller.get_digital_new_press(config::controls::kLogDump)) {
    //     logger.dump();
    // }

    const int selected = elevator::driver::selected_stage();
    rumble_on_change(selected, last_selected,
                     selected == config::driver::kBuzzStage ? config::driver::kStageRumble : nullptr);
    const int goal_index = static_cast<int>(elevator::driver::goal());
    const auto goal_slot = static_cast<std::size_t>(goal_index);
    rumble_on_change(goal_index, last_goal, goal_rumble(goal_index, last_goal));

    const std::uint32_t now = pros::millis();
    if (now - last_print_ms < kPrintMs) {
        return;
    }
    last_print_ms = now;
    const std::uint32_t repeat_ms = config::driver::kGoalRumbleRepeatMs[goal_slot];
    if (rumble_pending == nullptr && repeat_ms > 0 && now - last_rumble_ms >= repeat_ms) {
        rumble_pending = config::driver::kGoalRumbles[goal_slot];
    }
    if (rumble_pending != nullptr) {
        controller.rumble(rumble_pending);
        rumble_pending = nullptr;
        last_rumble_ms = now;
        return;
    }
    if (line == 0) {
        const elevator::Pose pose = elevator::pose();
        controller.print(0, 0, "L%5.1f A%6.1f   ", pose.lift_cm, pose.arm_deg);
    } else if (line == 1) {
        const elevator::Goal goal = elevator::driver::goal();
        if (elevator::driver::tuning()) {
            const bool front = elevator::target_stage() == config::presets::kFrontStageOffset + selected;
            const elevator::Pose preset = elevator::preset(selected, goal, front);
            controller.print(1, 0, "SET%s%d L%4.1f A%5.1f", front ? "F" : "", selected, preset.lift_cm,
                             preset.arm_deg);
        } else {
            controller.print(1, 0, "tip%5.1f %c SEL%d  ", elevator::tip_cm(),
                             kGoalLetters[static_cast<std::size_t>(goal)], selected);
        }
    } else if (elevator::driver::jogging()) {
        controller.print(2, 0, "JOG tip%5.1f        ", elevator::tip_cm());
    } else if (!motor_temps::print_warning(2)) {
        const elevator::Pose target = elevator::target();
        const int stage = elevator::target_stage().value_or(-1);
        const bool front = stage > config::presets::kFrontStageOffset;
        controller.print(2, 0, "%c%d L%4.1f A%5.1f  ", front ? 'F' : 'T',
                         front ? stage - config::presets::kFrontStageOffset : stage, target.lift_cm, target.arm_deg);
    }
    line = (line + 1) % 3;
}

}
