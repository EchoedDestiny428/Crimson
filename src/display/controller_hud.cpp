#include "display/controller_hud.hpp"
#include "display/motor_temps.hpp"
#include "robotconfig.hpp"
#include "subsystems/elevator/macros.hpp"

namespace display::controller_hud {

namespace {

constexpr std::uint32_t kPrintMs = 60; // the controller drops text sent faster than ~50 ms
std::uint32_t last_print = 0;
int line = 0;
// Two short buzzes when R1/R2 select stage 3, so the driver feels it without looking. Sent in the next print slot (the
// controller takes one message per ~50 ms); cancelled if the selection moves on first.
constexpr int kBuzzStage = 3;
int last_selected = -1;
bool buzz_pending = false;

}

// Line 1: lift cm and arm deg. Line 2: lift rotation-sensor angle (deg, 0–360) and absolute position
// (rotations), the goal and the selected stage. Line 3: the setpoints
// being driven to (stage, lift cm, arm deg), or the hottest motor while one overheats.
void update() {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP) &&
        controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
        logger.dump();
    }

    namespace macros = subsystems::elevator::macros;
    const int selected = macros::selected_stage_now();
    if (selected != last_selected) {
        buzz_pending = selected == kBuzzStage && last_selected != -1;
        last_selected = selected;
    }

    const std::uint32_t now = pros::millis();
    if (now - last_print < kPrintMs) {
        return;
    }
    last_print = now;
    if (buzz_pending) {
        buzz_pending = false;
        controller.rumble(".."); // uses this print slot; the text carries on next time round
        return;
    }
    if (line == 0) {
        const macros::Pose pose = macros::pose_now();
        controller.print(0, 0, "L%5.1f A%6.1f   ", pose.lift_cm, pose.arm_deg);
    } else if (line == 1) {
        static constexpr char kGoal[] = {'A', 'N', 'C'};
        if (macros::tuning_now()) {
            const macros::Pose preset = macros::preset_now();
            controller.print(1, 0, "SET%d L%4.1f A%5.1f", macros::selected_stage_now(), preset.lift_cm, preset.arm_deg);
        } else {
            const std::int32_t angle_ticks = extension_rotation.get_angle();
            const std::int32_t position_ticks = extension_rotation.get_position();
            const double angle_deg = angle_ticks == PROS_ERR ? 0.0 : angle_ticks / 100.0;
            const double rotations = position_ticks == PROS_ERR ? 0.0 : position_ticks / 36000.0;
            controller.print(1, 0, "a%5.1f r%5.2f %c%d", angle_deg, rotations, kGoal[macros::goal_tier_now()],
                             macros::selected_stage_now());
        }
    } else if (!display::motor_temps::print_warning(2)) {
        const macros::Pose target = macros::target_now();
        controller.print(2, 0, "T%d L%4.1f A%5.1f  ", macros::target_stage(), target.lift_cm, target.arm_deg);
    }
    line = (line + 1) % 3;
}

}
