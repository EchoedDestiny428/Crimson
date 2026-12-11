#include "util/driver_task.hpp"
#include "config/driver.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"

namespace util {

/** Whether the robot is in driver control (enabled and not autonomous). */
bool driver_control_active() {
    return !pros::competition::is_disabled() && !pros::competition::is_autonomous();
}

/**
 * Runs update every config::driver::kLoopMs for as long as driver control lasts, then stop (if given), in a task of
 * its own.
 */
void start_driver_task(const char* name, void (*update)(), void (*stop)()) {
    pros::Task task(
        [update, stop] {
            std::uint32_t now = pros::millis();
            while (driver_control_active()) {
                update();
                pros::Task::delay_until(&now, config::driver::kLoopMs);
            }
            if (stop != nullptr) {
                stop();
            }
        },
        name);
}

}
