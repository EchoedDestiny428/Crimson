#include "subsystems/elevator/swing_test.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/elevator.hpp"
#include "config/presets.hpp"
#include "devices.hpp"
#include "display/screen.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include "subsystems/elevator/arm.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "subsystems/elevator/lift.hpp"
#include "telemetry/logger.hpp"
#include "util/angle.hpp"
#include "util/driver_task.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace subsystems::elevator::swing_test {

namespace {

struct Setting {
    const char* name;
    const arm::Trial* trial;
};

constexpr arm::Trial kSofter{1.0f, 600.0f, 45.0f, 190.0f};
constexpr arm::Trial kDirect{1.0f, 800.0f, 45.0f, 190.0f, true};

// "now" is what driver control does, and "softer" slows down sooner still. "direct" is "now" without waiting for the
// lift, so it runs only where the arm might (L6 and L3's low arm). Gentlest first, so a setting that
// tips the robot ends the test before a harder one runs.
constexpr std::array<Setting, 3> kSettings{{{"softer", &kSofter}, {"now", nullptr}, {"direct", &kDirect}}};
constexpr int kRepeats = 3;
constexpr std::array<const char*, kGoalCount> kGoalNames{"AL", "NE", "CE"};

constexpr std::uint32_t kSampleMs = 10;
constexpr std::size_t kMaxSamples = 400;
constexpr std::size_t kMinSamples = 100;
// The robot counts as still under kStillDps of tilt rate, and a run ends once it has been still and settled this long.
constexpr double kStillDps = 3.0;
constexpr std::size_t kStillSamples = 40;
// Where a run ended up: the average of its last kEndSamples. The arm and lift are there within these of it.
constexpr std::size_t kEndSamples = 30;
constexpr double kThereDeg = 3.0;
constexpr double kThereCm = 1.0;
// A run that tips the robot more than this from where it started ends the test.
constexpr double kTipStopDeg = 8.0;
constexpr std::uint32_t kHomeMaxMs = 5000;
constexpr int kAbortStick = 30;
constexpr std::uint32_t kPrintGapMs = 60;

struct Sample {
    double arm_deg;
    double lift_cm;
    double pitch_deg;
    double roll_deg;
    double tilt_dps;
};

struct Result {
    double there_s = 0.0;
    double steady_s = 0.0;
    double wobble_cm = 0.0;
    double over_deg = 0.0;
    double tip_deg = 0.0;
    double drop_dps = 0.0;
    int runs = 0;
};

std::array<Sample, kMaxSamples> samples{};
std::size_t sample_count = 0;
std::array<Result, kSettings.size()> results{};
std::atomic<bool> running_now{false};

/** Whether the driver has stopped the test: A, a stick, or driver control ending. */
bool aborted() {
    return controller.get_digital(config::controls::kHomeKeepClaw) ||
           std::abs(controller.get_analog(config::controls::kThrottle)) > kAbortStick ||
           std::abs(controller.get_analog(config::controls::kTurn)) > kAbortStick || !util::driver_control_active();
}

/** The elevator and the robot's tilt now. */
Sample take_sample() {
    const Pose now = pose();
    const pros::imu_gyro_s_t rate = imu.get_gyro_rate();
    return {now.arm_deg, now.lift_cm, imu.get_pitch(), imu.get_roll(), std::hypot(rate.x, rate.y)};
}

/** Homes with the usual swing and waits until the robot is still there. False if the driver stopped the test. */
bool go_home() {
    arm::set_trial(nullptr);
    home(config::presets::kStageLiftPowerFraction, config::elevator::kArmVerticalDeg, config::driver::kScoreLowerMaxMs);
    std::size_t still = 0;
    const std::uint32_t start = pros::millis();
    std::uint32_t now = start;
    while (still < kStillSamples && pros::millis() - start < kHomeMaxMs) {
        if (aborted()) {
            return false;
        }
        still = !arm::homing() && lift::is_settled() && take_sample().tilt_dps < kStillDps ? still + 1 : 0;
        pros::Task::delay_until(&now, kSampleMs);
    }
    return true;
}

/** Runs the stage move from home and records it until the robot is still. False if the driver stopped the test. */
bool record(int stage, Goal goal, const arm::Trial* trial) {
    arm::set_trial(trial);
    to_stage(stage, goal, config::presets::kStageLiftPowerFraction);
    std::size_t still = 0;
    std::uint32_t now = pros::millis();
    for (sample_count = 0; sample_count < kMaxSamples;) {
        if (aborted()) {
            return false;
        }
        const Sample sample = take_sample();
        samples[sample_count++] = sample;
        still = settled() && sample.tilt_dps < kStillDps ? still + 1 : 0;
        if (sample_count >= kMinSamples && still >= kStillSamples) {
            break;
        }
        pros::Task::delay_until(&now, kSampleMs);
    }
    return true;
}

/** What the recorded run did, against where it ended up. */
Result measure() {
    Sample end{};
    for (std::size_t i = sample_count - kEndSamples; i < sample_count; ++i) {
        end.arm_deg += samples[i].arm_deg / kEndSamples;
        end.lift_cm += samples[i].lift_cm / kEndSamples;
        end.pitch_deg += samples[i].pitch_deg / kEndSamples;
        end.roll_deg += samples[i].roll_deg / kEndSamples;
    }
    Result result;
    std::size_t there = 0;
    std::size_t steady = 0;
    for (std::size_t i = 0; i < sample_count; ++i) {
        const Sample& s = samples[i];
        if (std::fabs(s.arm_deg - end.arm_deg) > kThereDeg || std::fabs(s.lift_cm - end.lift_cm) > kThereCm) {
            there = i + 1;
        }
        if (s.tilt_dps > kStillDps) {
            steady = i + 1;
        }
        result.over_deg = std::max(result.over_deg, s.arm_deg - end.arm_deg);
        result.drop_dps = std::max(result.drop_dps, s.tilt_dps);
        result.tip_deg = std::max(
            result.tip_deg, std::hypot(s.pitch_deg - samples[0].pitch_deg, s.roll_deg - samples[0].roll_deg));
    }
    double sway_deg = 0.0;
    for (std::size_t i = there; i < sample_count; ++i) {
        sway_deg = std::max(sway_deg, std::hypot(samples[i].pitch_deg - end.pitch_deg,
                                                 samples[i].roll_deg - end.roll_deg));
    }
    result.there_s = there * kSampleMs / 1000.0;
    result.steady_s = std::max(there, steady) * kSampleMs / 1000.0;
    result.wobble_cm = util::deg_to_rad(sway_deg) * tip_cm();
    result.runs = 1;
    return result;
}

/** Adds one run to a setting's result: times averaged, everything else the worst. */
void add(Result& total, const Result& run) {
    total.there_s = (total.there_s * total.runs + run.there_s) / (total.runs + 1);
    total.steady_s = (total.steady_s * total.runs + run.steady_s) / (total.runs + 1);
    total.wobble_cm = std::max(total.wobble_cm, run.wobble_cm);
    total.over_deg = std::max(total.over_deg, run.over_deg);
    total.tip_deg = std::max(total.tip_deg, run.tip_deg);
    total.drop_dps = std::max(total.drop_dps, run.drop_dps);
    ++total.runs;
}

/** Puts one run in the log and the terminal. */
void log_run(int stage, Goal goal, const Setting& setting, const Result& run) {
    char text[64];
    std::snprintf(text, sizeof(text), "L%d %s;%s;%.2f;%.2f;%.1f;%.1f;%.1f;%.0f", stage,
                  kGoalNames[static_cast<std::size_t>(goal)], setting.name, run.there_s, run.steady_s, run.wobble_cm,
                  run.over_deg, run.tip_deg, run.drop_dps);
    logger.note("arm_test", text);
    std::printf("ARM_TEST;%s\n", text);
}

/** The table on the brain, the quickest to be steady marked with >. It stays until the next test. */
void draw_table(int stage, Goal goal, const char* state) {
    display::screen::hold(true);
    pros::screen::set_eraser(0x000000);
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_MEDIUM, 8, 4, "ARM TEST L%d %s   %s", stage,
                        kGoalNames[static_cast<std::size_t>(goal)], state);
    pros::screen::print(pros::E_TEXT_MEDIUM, 8, 28, "  setting     there steady  wob over drop");
    std::size_t best = kSettings.size();
    for (std::size_t i = 0; i < results.size(); ++i) {
        if (results[i].runs > 0 && (best == kSettings.size() || results[i].steady_s < results[best].steady_s)) {
            best = i;
        }
    }
    int y = 50;
    for (std::size_t i = 0; i < results.size(); ++i) {
        const Result& r = results[i];
        if (r.runs == 0) {
            continue;
        }
        pros::screen::print(pros::E_TEXT_MEDIUM, 8, y, "%c %-11s %5.2f %6.2f %4.1f %4.0f %4.0f", i == best ? '>' : ' ',
                            kSettings[i].name, r.there_s, r.steady_s, r.wobble_cm, r.over_deg, r.drop_dps);
        y += 22;
    }
}

/** Shows which run is next on the controller, with the last run's times under it. */
void show_progress(int stage, const Setting& setting, int repeat, const Result& last) {
    controller.print(0, 0, "L%d %-11s%d/%d", stage, setting.name, repeat + 1, kRepeats);
    pros::delay(kPrintGapMs);
    if (last.runs > 0) {
        controller.print(1, 0, "ok%5.2f wob%4.1f  ", last.steady_s, last.wobble_cm);
        pros::delay(kPrintGapMs);
    }
}

/** Whether a setting is for this stage on this goal: a direct one only where the arm waits at vertical for the lift. */
bool applies(const Setting& setting, int stage, Goal goal) {
    if (setting.trial == nullptr || !setting.trial->direct) {
        return true;
    }
    return config::presets::kStages[static_cast<std::size_t>(stage - 1)].via_vertical &&
           preset(stage, goal).lift_cm > config::elevator::kCarryLiftCm;
}

/** Every setting for the stage. Returns how it ended. */
const char* sweep(int stage, Goal goal) {
    Result last;
    for (std::size_t i = 0; i < kSettings.size(); ++i) {
        const Setting& setting = kSettings[i];
        if (!applies(setting, stage, goal)) {
            continue;
        }
        for (int repeat = 0; repeat < kRepeats; ++repeat) {
            if (!go_home()) {
                return "stopped";
            }
            show_progress(stage, setting, repeat, last);
            telemetry::mark(stage * 100 + static_cast<int>(i) * 10 + repeat);
            if (!record(stage, goal, setting.trial)) {
                return "stopped";
            }
            last = measure();
            add(results[i], last);
            log_run(stage, goal, setting, last);
            draw_table(stage, goal, "running");
            if (last.tip_deg > kTipStopDeg) {
                return "tipped too far";
            }
        }
    }
    return "done";
}

}

/** Runs the test on a stage and goal, then homes. Blocks until it is over: about a minute, or until the driver stops
 * it. */
void run(int stage, Goal goal) {
    stage = std::clamp(stage, 1, config::presets::kTopStage);
    running_now = true;
    results = {};
    const char* const ended = sweep(stage, goal);
    arm::set_trial(nullptr);
    if (util::driver_control_active()) {
        home(config::presets::kStageLiftPowerFraction, config::elevator::kArmVerticalDeg,
             config::driver::kScoreLowerMaxMs);
    }
    draw_table(stage, goal, ended);
    controller.rumble("-");
    pros::delay(kPrintGapMs);
    running_now = false;
}

/** Whether a test is running, and so has the elevator and the controller's screen. */
bool running() {
    return running_now;
}

}
