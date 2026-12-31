#include "display/screen.hpp"
#include "autons/autons.hpp"
#include "devices.hpp"
#include "display/canvas.hpp"
#include "display/fireworks.hpp"
// #include "vision/localizer.hpp"
#include <atomic>
#include <cstdint>

namespace display::screen {

namespace {

constexpr std::uint32_t kPeriodMs = 20;
constexpr std::uint32_t kDashboardEveryTicks = 5;

std::atomic<bool> held{false};
std::atomic<bool> resume_dashboard{false};

/** Draws the dashboard into the fireworks' backdrop, from scratch the first time. */
void draw_backdrop(bool first) {
    canvas::set_target(fireworks::backdrop());
    if (first) {
        dashboard.initialize();
    }
    dashboard.update(chassis.getPose(), {});
    canvas::set_target(nullptr);
}

/**
 * The screen task: the auton selector while disabled, otherwise the pose dashboard every kDashboardEveryTicks, or in
 * driver control the fireworks over it (the dashboard's button), at a low priority so the robot's own tasks go first.
 */
void run() {
    std::uint32_t now = pros::millis();
    std::uint32_t tick = 0;
    bool fireworks_on = false;

    while (true) {
        const bool driving = !pros::competition::is_disabled() && !pros::competition::is_autonomous() && !held.load();
        if (!driving) {
            fireworks::stop();
        }
        const bool show = driving && fireworks::update();
        if (show != fireworks_on) {
            fireworks_on = show;
            pros::Task::current().set_priority(show ? TASK_PRIORITY_MIN + 1 : TASK_PRIORITY_DEFAULT);
            if (show) {
                draw_backdrop(true);
            } else {
                resume_dashboard.store(true);
            }
        }

        if (show) {
            if (++tick % kDashboardEveryTicks == 0) {
                draw_backdrop(false);
            }
            fireworks::draw();
            pros::Task::delay_until(&now, kPeriodMs);
            continue;
        }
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
