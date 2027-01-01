#include "autons/autons.hpp"
#include "config/drivetrain.hpp"
#include "devices.hpp"
#include "pros/screen.hpp"
#include "subsystems/elevator/elevator.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace autons {

namespace {

constexpr std::string_view kDefaultRoutine = "Secondary mirror";

struct Routine {
    const char* name;
    void (*setup)();
    void (*run)();
};

// Every routine on the selector, in screen order: skills and skills with no donuts, PointWeaver's 15 s match auton and
// its mirror (red goal 3's side), the preload-only match auton and its mirror, the secondary match auton (red goal 2
// and goal 1) and its mirror, the donut bench on red goal 2 (settings A-E) and on goal 1 (settings A, C, E), and none.
constexpr std::array kRoutines{
    Routine{"Skills", skills::cosmos::setup, skills::cosmos::run},
    // Routine{"Skills old", skills::setup, skills::run},
    Routine{"Skills no donut", skills::no_donut::setup, skills::no_donut::run},
    Routine{"Default", match::default_match::setup, match::default_match::run},
    Routine{"Default mirror", match::default_match::setup_mirror, match::default_match::run_mirror},
    Routine{"Preload", match::preload::setup, match::preload::run},
    Routine{"Preload mirror", match::preload::setup_mirror, match::preload::run_mirror},
    Routine{"Secondary", match::secondary::setup, match::secondary::run},
    Routine{"Secondary mirror", match::secondary::setup_mirror, match::secondary::run_mirror},
    // Routine{"Donut bench", donut_bench::setup, donut_bench::run},
    // Routine{"Donut bench 1", donut_bench::setup_1, donut_bench::run_1},
    Routine{"Front wall", match::front_wall::setup, match::front_wall::run},
    Routine{"Vertical first", match::vert_first::setup, match::vert_first::run},
    Routine{"Preset tune", preset_tune::setup, nullptr},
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

// The routine driver skills runs (run_skills()).
constexpr std::size_t kSkillsIndex = index_of("Skills");
static_assert(kSkillsIndex < kRoutines.size(), "run_skills() needs \"Skills\" in kRoutines");
constexpr std::size_t kSkillsNoDonutIndex = index_of("Skills no donut");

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

/** Runs the selected routine's setup (place_at_start()). */
void prepare() {
    place_at_start();
    prepared = true;
}

/** Selects a routine and runs its setup, which puts odometry where it starts. */
void change_selection(std::size_t index) {
    selected = index;
    prepare();
}

/**
 * Runs a routine, selecting it first: notes the start time (before setup, the log file and the lift's zero, so a
 * deadline counts from the real start), runs its setup (odometry at its start), starts a log file named after it,
 * zeroes the lift at the bottom (at power-on the robot is often disabled, so that zero lands wherever the lift rests:
 * runs 465-524 had it 110-416 deg up), then runs it. Skills clamps its preload before all of that, 0.3 s sooner than its
 * first step would (the user, 2026-12-31: it was still open as the arm went up).
 */
void run_routine(std::size_t index) {
    auton_started_ms = pros::millis();
    if (index == kSkillsIndex) {
        subsystems::elevator::close_claw();
    }
    selected = index;
    prepare();
    prepared = false;
    auton_ran = true;

    logger.begin_run(kRoutines[index].name, true);
    subsystems::elevator::zero_lift();

    if (kRoutines[index].run != nullptr) {
        kRoutines[index].run();
    }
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

/** An auton's setup: the drive brakes between motions, and odometry is at `pose`, the auton's start_pose(). */
void start_at(const lemlib::Pose& pose) {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.setPose(pose);
}

/**
 * Runs the selected routine's setup, which puts odometry at its start_pose() (start_at()), or for one with none puts
 * odometry at config::drivetrain's kStart pose: at power-on, on picking a routine, as its auton starts, and as driver
 * control starts (its start, not where its auton ended).
 */
void place_at_start() {
    if (kRoutines[selected].setup != nullptr) {
        kRoutines[selected].setup();
        return;
    }
    chassis.setPose(config::drivetrain::kStartXIn, config::drivetrain::kStartYIn, config::drivetrain::kStartHeadingDeg);
}

/** Draws the routine buttons and the pose on the brain screen. */
void draw_selector() {
    const lemlib::Pose pose = chassis.getPose();
    dashboard.show_autons(kNames, selected, {pose.x, pose.y, pose.theta});
}

/** Runs the selected routine (run_routine()). */
void run_selected() {
    run_routine(selected);
}

/** Runs skills whatever is selected (run_routine()): driver skills, config::driver::kDriverRunsSkills. */
void run_skills() {
    run_routine(kSkillsIndex);
}

/** Whether either skills is selected: driver control is then for skills. */
bool skills_selected() {
    return selected == kSkillsIndex || selected == kSkillsNoDonutIndex;
}

/** Whether "Preset tune" is selected: driver control then tunes the presets instead of driving the elevator. */
bool preset_tune_selected() {
    return std::string_view(kRoutines[selected].name) == "Preset tune";
}

}
