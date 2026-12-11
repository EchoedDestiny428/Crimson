#include "autons/autons.hpp"
#include "pros/screen.hpp"
#include "robotconfig.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace autons {

namespace {

constexpr std::string_view kDefaultRoutine = "Default";

struct Routine {
    const char* name;
    void (*setup)();
    void (*run)();
};

// Add the new robot's routines here.
constexpr std::array kRoutines{
    Routine{"Skills", skills::setup, skills::run},
    Routine{"Default", match::default_match::setup, match::default_match::run}, // PointWeaver's 15 s match auton
    Routine{"Default mirror", match::default_match::setup, match::default_match::run_mirror}, // red goal 3 side
    Routine{"Donut bench", donut_bench::setup, donut_bench::run},       // red goal 2, settings A-E
    Routine{"Donut bench 1a", donut_bench::setup, donut_bench::run_1a}, // goal 1a, settings A, C, E
    Routine{"None", nullptr, nullptr},
};

constexpr std::size_t index_of(std::string_view name) {
    for (std::size_t i = 0; i < kRoutines.size(); ++i) {
        if (kRoutines[i].name == name) {
            return i;
        }
    }
    return kRoutines.size();
}

constexpr std::size_t kDefaultIndex = index_of(kDefaultRoutine);
static_assert(kDefaultIndex < kRoutines.size(), "kDefaultRoutine must match a name in kRoutines");

constexpr auto kNames = [] {
    std::array<const char*, kRoutines.size()> names{};
    for (std::size_t i = 0; i < kRoutines.size(); ++i) {
        names[i] = kRoutines[i].name;
    }
    return names;
}();

constexpr std::uint32_t kPollMs = 20;

std::atomic<std::size_t> selected{kDefaultIndex};
bool prepared = false;
bool auton_ran = false;
std::uint32_t auton_started_ms = 0;

void prepare() {
    if (kRoutines[selected].setup != nullptr) {
        kRoutines[selected].setup();
    }
    prepared = true;
}

void change_selection(std::size_t index) {
    selected = index;
    prepare();
}

}

void select() {
    if (!prepared && !auton_ran) {
        prepare();
    }

    std::int32_t presses = pros::screen::touch_status().press_count;
    while (pros::competition::is_disabled()) {
        const auto touch = pros::screen::touch_status();
        if (touch.press_count != presses) {
            presses = touch.press_count;
            const auto tapped = display::Dashboard::auton_at(touch.x, touch.y, kRoutines.size());
            if (tapped && *tapped != selected) {
                change_selection(*tapped);
            }
        }
        pros::delay(kPollMs);
    }
}

std::uint32_t auton_start_ms() {
    return auton_started_ms;
}

void draw_selector() {
    const lemlib::Pose pose = chassis.getPose();
    dashboard.show_autons(kNames, selected, {pose.x, pose.y, pose.theta});
}

void run_selected() {
    auton_started_ms = pros::millis(); // before setup and the log file, which take a few ms
    prepare();
    prepared = false;
    auton_ran = true;

    // A new log file named after the auton (its "# run" and "# run_start_ms" lines say which and when).
    logger.begin_run(kRoutines[selected].name, true);

    if (kRoutines[selected].run != nullptr) {
        kRoutines[selected].run();
    }
}

}
