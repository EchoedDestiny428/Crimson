#include "subsystems/screen.hpp"
#include "autons/autons.hpp"
#include "robotconfig.hpp"
#include "vision/localizer.hpp"
#include <atomic>
#include <cstdint>

namespace subsystems::screen {

namespace {

constexpr std::uint32_t kPeriodMs = 20;
constexpr std::uint32_t kDashboardEveryTicks = 5;
std::atomic<bool> paused{false};

void run() {
    std::uint32_t now = pros::millis();
    std::uint32_t tick = 0;

    while (true) {
        if (paused) {
            // nothing: the screen belongs to someone else
        } else if (pros::competition::is_disabled()) {
            autons::draw_selector();
        } else if (++tick % kDashboardEveryTicks == 0) {
            dashboard.update(chassis.getPose(), vision::localizer::snapshot());
        }

        pros::Task::delay_until(&now, kPeriodMs);
    }
}

}

void set_paused(bool on) {
    paused = on;
}

void start() {
    pros::Task task(run, "Screen");
}

}
