#include "display/screen.hpp"
#include "autons/autons.hpp"
#include "devices.hpp"
// #include "vision/localizer.hpp"
#include <atomic>
#include <cstdint>

namespace display::screen {

namespace {

constexpr std::uint32_t kPeriodMs = 20;
constexpr std::uint32_t kDashboardEveryTicks = 5;

std::atomic<bool> held{false};
std::atomic<bool> resume_dashboard{false};

/** The screen task: the auton selector while disabled, otherwise the pose dashboard every kDashboardEveryTicks. */
void run() {
    std::uint32_t now = pros::millis();
    std::uint32_t tick = 0;

    while (true) {
        if (pros::competition::is_disabled()) {
            autons::draw_selector();
        } else if (held.load()) {
            // Preset dump owns the screen until hold(false).
        } else {
            if (resume_dashboard.exchange(false)) {
                dashboard.initialize();
            }
            if (++tick % kDashboardEveryTicks == 0) {
                dashboard.update(chassis.getPose(), {});
                // dashboard.update(chassis.getPose(), vision::localizer::snapshot());
            }
        }

        pros::Task::delay_until(&now, kPeriodMs);
    }
}

}

/** Starts the screen task. */
void start() {
    pros::Task task(run, "Screen");
}

/** Pause the dashboard so another screen can stay up. Resume redraws the dashboard. */
void hold(bool held_now) {
    if (held_now) {
        held.store(true);
        return;
    }
    if (held.exchange(false)) {
        resume_dashboard.store(true);
    }
}

}
