#include "display/controller_hud.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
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

std::uint32_t last_print_ms = 0;
int line = 0;
int last_selected = -1;
bool buzz_pending = false;

}

/**
 * The controller readout, one line per print slot. Line 1: lift cm and arm deg. Line 2: the claw tip height, the goal
 * and the selected stage, or while tuning the preset being tuned. Line 3: the stage being driven to and its targets,
 * or the hottest motor while one overheats. Selecting config::driver::kBuzzStage buzzes twice in the next slot (unless
 * the selection moves on first). The log-dump button (printing every log over the terminal) is commented out: Left is
 * driver skills' takeover now (the user, 2026-12-17).
 */
void update() {
    // if (controller.get_digital_new_press(config::controls::kLogDump)) {
    //     logger.dump();
    // }

    const int selected = elevator::driver::selected_stage();
    if (selected != last_selected) {
        buzz_pending = selected == config::driver::kBuzzStage && last_selected != -1;
        last_selected = selected;
    }

    const std::uint32_t now = pros::millis();
    if (now - last_print_ms < kPrintMs) {
        return;
    }
    last_print_ms = now;
    if (buzz_pending) {
        buzz_pending = false;
        controller.rumble("..");
        return;
    }
    if (line == 0) {
        const elevator::Pose pose = elevator::pose();
        controller.print(0, 0, "L%5.1f A%6.1f   ", pose.lift_cm, pose.arm_deg);
    } else if (line == 1) {
        const elevator::Goal goal = elevator::driver::goal();
        if (elevator::driver::tuning()) {
            const elevator::Pose preset = elevator::preset(selected, goal);
            controller.print(1, 0, "SET%d L%4.1f A%5.1f", selected, preset.lift_cm, preset.arm_deg);
        } else {
            controller.print(1, 0, "tip%5.1f %c SEL%d  ", elevator::tip_cm(),
                             kGoalLetters[static_cast<std::size_t>(goal)], selected);
        }
    } else if (!motor_temps::print_warning(2)) {
        const elevator::Pose target = elevator::target();
        controller.print(2, 0, "T%d L%4.1f A%5.1f  ", elevator::target_stage().value_or(-1), target.lift_cm,
                         target.arm_deg);
    }
    line = (line + 1) % 3;
}

}
