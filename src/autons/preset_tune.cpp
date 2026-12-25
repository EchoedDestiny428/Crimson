#include "autons/preset_tune.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "config/preset_tune.hpp"
#include "config/presets.hpp"
#include "devices.hpp"
#include <array>
#include <cstdint>
#include <cstdio>

// Front preset tuning, in driver control (pick "Preset tune" on the selector, then start driver control). For each
// front preset (L1-L7, alliance, neutral, center) it goes to the placeholder, shows the lift height and arm angle live
// on the controller, and once the elevator has reached the preset lets Up / Down and the right stick microadjust it
// with nothing held. It only moves on once Left confirms, which prints the tuned row.
namespace autons::preset_tune {

namespace {

namespace cfg = config::preset_tune;

namespace elevator = subsystems::elevator;
using elevator::Goal;
using elevator::Pose;

enum class Phase { Moving, Adjusting, Showing, Done };

constexpr std::array<const char*, 3> kGoalNames{"AL", "NE", "CE"};
constexpr std::array<const char*, 3> kGoalWords{"alliance", "neutral", "center"};
constexpr int kCount = config::presets::kTopStage * 3;

Phase phase = Phase::Moving;
int index = 0;
std::uint32_t phase_started_ms = 0;
std::uint32_t next_step_ms = 0;
std::uint32_t shown_ms = 0;

int stage() {
    return index / 3 + 1;
}

Goal goal() {
    return static_cast<Goal>(index % 3);
}

/** Sends the elevator to the current front preset and waits for it to arrive. */
void go_to_preset() {
    elevator::aim(elevator::preset(stage(), goal(), true));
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
    elevator::tune(stage(), goal(), lift_steps * cfg::kLiftStepCm, arm_steps * cfg::kArmStepDeg, true);
    next_step_ms = pros::millis() + cfg::kRepeatMs;
    elevator::aim(elevator::preset(stage(), goal(), true));
}

/** Shows the live lift height and arm angle, the preset being edited, and which front preset it is. */
void show() {
    const Pose now = elevator::pose();
    const Pose set = elevator::preset(stage(), goal(), true);
    controller.print(0, 0, "L%5.2f A%6.1f  ", now.lift_cm, now.arm_deg);
    controller.print(1, 0, "SET L%5.2f A%5.1f", set.lift_cm, set.arm_deg);
    controller.print(2, 0, "F%d %s %s", stage(), kGoalNames[static_cast<std::size_t>(goal())],
                     phase == Phase::Moving ? "moving  " : "adj LEFT");
}

/** Prints a confirmed front preset's row on the controller and the terminal, as config/presets.hpp writes it. */
void print_result() {
    const std::array<Pose, 3> on{elevator::preset(stage(), Goal::Alliance, true),
                                 elevator::preset(stage(), Goal::Neutral, true),
                                 elevator::preset(stage(), Goal::Center, true)};
    std::printf("FRONT L%d %s: {{{%.2f, %.1f}, {%.2f, %.1f}, {%.2f, %.1f}}},\n", stage(),
                kGoalWords[static_cast<std::size_t>(goal())], on[0].lift_cm, on[0].arm_deg, on[1].lift_cm, on[1].arm_deg,
                on[2].lift_cm, on[2].arm_deg);
    const Pose set = on[static_cast<std::size_t>(goal())];
    controller.print(0, 0, "SAVED F%d %s    ", stage(), kGoalNames[static_cast<std::size_t>(goal())]);
    controller.print(1, 0, "LIFT %6.2f cm  ", set.lift_cm);
    controller.print(2, 0, "ARM  %6.1f deg ", set.arm_deg);
}

}

/** The selector's setup for "Preset tune": nothing to place, the robot stays where it is. */
void setup() {}

/** Starts at front L1 on the alliance goal. */
void start() {
    index = 0;
    shown_ms = 0;
    next_step_ms = 0;
    controller.get_digital_new_press(cfg::kConfirm);
    go_to_preset();
}

/** One driver-control tick of the tuning. */
void update() {
    const std::uint32_t now = pros::millis();
    switch (phase) {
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
            ++index;
            if (index >= kCount) {
                phase = Phase::Done;
                elevator::home();
                controller.print(0, 0, "TUNING DONE     ");
                controller.print(1, 0, "see terminal    ");
                controller.print(2, 0, "                ");
            } else {
                go_to_preset();
            }
        }
        return;
    case Phase::Done:
        return;
    }
    if (now - shown_ms >= cfg::kShowEveryMs) {
        shown_ms = now;
        show();
    }
}

}
