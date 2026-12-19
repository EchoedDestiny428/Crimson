#include "display/motor_temps.hpp"
#include "config/driver.hpp"
#include "devices.hpp"
#include <cmath>
#include <vector>

namespace display::motor_temps {

namespace {

struct Group {
    pros::MotorGroup& motors;
    // Short, for the controller: DL2 = left drive motor 2.
    const char* name;
};

Group groups[] = {
    {left_motors, "DL"}, {right_motors, "DR"}, {lift_motors, "LIFT"}, {arm_motor, "ARM"}, {side_toggle_motors, "TOG"},
};

bool was_hot = false;

}

/**
 * Controller line `line`: while any motor is at or over config::driver::kMotorWarnC (an unplugged one reads NaN),
 * shows the hottest one ("HOT DL2 60C") instead of the line's usual text, rumbling once in this slot when it first
 * gets hot. True if it used the line, so the caller skips its own print this time.
 */
bool print_warning(int line) {
    const char* hot_name = nullptr;
    int hot_index = 0;
    double hot_c = 0.0;
    for (Group& group : groups) {
        const std::vector<double> temps = group.motors.get_temperature_all();
        for (std::size_t i = 0; i < temps.size(); ++i) {
            if (std::isfinite(temps[i]) && temps[i] >= config::driver::kMotorWarnC && temps[i] > hot_c) {
                hot_name = group.name;
                hot_index = static_cast<int>(i) + 1;
                hot_c = temps[i];
            }
        }
    }

    if (hot_name == nullptr) {
        was_hot = false;
        return false;
    }
    if (!was_hot) {
        was_hot = true;
        controller.rumble("---");
        return true;
    }
    controller.print(line, 0, "HOT %s%d %2.0fC       ", hot_name, hot_index, hot_c);
    return true;
}

}
