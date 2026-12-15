#include "autons/autons.hpp"
#include "devices.hpp"
#include "pros/screen.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace autons {

namespace {

constexpr std::string_view kDefaultRoutine = "Skills";

struct Routine {
    const char* name;
    void (*setup)();
    void (*run)();
};

// Every routine on the selector, in screen order: skills, PointWeaver's 15 s match auton and its mirror (red goal 3's
// side), the donut bench on red goal 2 (settings A-E) and on goal 1a (settings A, C, E), and none.
constexpr std::array kRoutines{
    Routine{"Skills", skills::setup, skills::run},
    Routine{"Lift test", skills::setup, skills::run_lift_test},
    Routine{"Default", match::default_match::setup, match::default_match::run},
    Routine{"Default mirror", match::default_match::setup, match::default_match::run_mirror},
    Routine{"Astraea", match::astraea::setup, match::astraea::run},
    Routine{"Pin test", match::astraea::setup, match::astraea::run_pin_test},
    Routine{"Donut bench", donut_bench::setup, donut_bench::run},
    Routine{"Donut bench 1a", donut_bench::setup, donut_bench::run_1a},
    Routine{"None", nullptr, nullptr},
};

/** The index of the routine called name, or kRoutines.size() if there is none. */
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

/** Runs the selected routine's setup. */
void prepare() {
    if (kRoutines[selected].setup != nullptr) {
        kRoutines[selected].setup();
    }
    prepared = true;
}

/** Selects a routine and runs its setup. */
void change_selection(std::size_t index) {
    selected = index;
    prepare();
}

}

/** While disabled: prepares the selected routine, then lets a tap on the brain screen pick another. */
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

/** pros::millis() when run_selected() started the auton, before its setup and log file. */
std::uint32_t auton_start_ms() {
    return auton_started_ms;
}

/** Draws the routine buttons and the pose on the brain screen. */
void draw_selector() {
    const lemlib::Pose pose = chassis.getPose();
    dashboard.show_autons(kNames, selected, {pose.x, pose.y, pose.theta});
}

/**
 * Runs the selected routine: notes the start time (before setup and the log file, which take a few ms), runs its
 * setup, starts a log file named after it, then runs it.
 */
void run_selected() {
    auton_started_ms = pros::millis();
    prepare();
    prepared = false;
    auton_ran = true;

    logger.begin_run(kRoutines[selected].name, true);

    if (kRoutines[selected].run != nullptr) {
        kRoutines[selected].run();
    }
}

}
