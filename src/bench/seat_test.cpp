#include "bench/seat_test.hpp"
#include "config/bench.hpp"
#include "config/controls.hpp"
#include "config/elevator.hpp"
#include "config/ports.hpp"
#include "devices.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "telemetry/logger.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

namespace bench::seat_test {

namespace {

namespace cfg = config::bench;
namespace elevator = subsystems::elevator;

enum class Phase {
    Idle,
    ZeroArm,
    ZeroLift,
    ToZero,
    WaitPin,
    Grip,
    LiftUp,
    Swing,
    Settle,
    Lower,
    TakeUpSlack,
    Release,
    Raise,
    SwingHome,
    PreloadUp,
    PreloadHover,
    PreloadSlam,
};

constexpr std::array kPhaseNames{"idle",          "zero arm", "zero lift",  "lift to 0",   "give pin, A",
                                 "grip",          "lift up",  "swing out",  "settle",      "lower",
                                 "take up slack", "release",  "raise",      "swing home",  "lift + swing",
                                 "L1 hover? A",   "slam"};

// How a move up ends: holding on the PID (the lift carrying itself) or braked (in the slack, where the PID bounces).
enum class Hold { Pid, Brake };

struct Sample {
    std::uint32_t ms;
    float lift_deg;
    float speed;
    float current_ma;
};

// What one level found, for the summary at the end.
struct LevelResult {
    bool done;
    double start_deg;
    double expected_deg;
    double contact_deg;
    double slam_deg;
};

// Telemetry marks: kMarkBase plus the phase number, so the SD-card log lines up with the run.
constexpr int kMarkBase = 2000;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kLiftDegPerCm = 360.0 * config::elevator::kLiftMotorTurnsPerCm;
constexpr std::size_t kSpeedWindow = 3;

Phase phase = Phase::Idle;
int level = 1;
bool finishing = false;
bool run_zeroed = false;
std::uint32_t phase_start_ms = 0;
std::uint32_t window_start_ms = 0;
double window_pos = kNaN;
double start_pitch = 0.0;
double start_roll = 0.0;
double peak_tilt = 0.0;
double prev_arm_deg = kNaN;
std::array<double, 4> arm_sample{};
int frozen_ticks = 0;
double lift_target_deg = 0.0;
double arm_target_past_deg = 0.0;
double arm_target_code_deg = 0.0;
bool arm_clamped = false;
std::array<LevelResult, cfg::kTopLevel + 1> results{};
std::array<char, 24> prompt{};

bool nudging = false;
double hover_deg = kNaN;
bool lifting_up = false;
double lift_up_target_deg = 0.0;
Hold lift_up_hold = Hold::Pid;
double swing_end_code_deg = 0.0;
std::uint32_t swing_start_ms = 0;
bool swing_done = false;
std::uint32_t stuck_window_ms = 0;
double stuck_window_deg = kNaN;

double prev_lift = 0.0;
std::uint32_t prev_ms = 0;
std::array<double, kSpeedWindow> speeds{};
std::size_t speed_count = 0;
double base_speed = 0.0;
double base_current = 0.0;
int base_count = 0;
bool baseline_done = false;
std::uint32_t contact_run_ms = 0;
double contact_run_deg = 0.0;
double contact_deg = kNaN;
std::uint32_t stall_run_ms = 0;
double stall_run_deg = 0.0;
double stall_deg = kNaN;
double stop_deg = kNaN;
const char* stop_reason = "";
double slam_target_deg = 0.0;
std::vector<Sample> trace;
std::uint32_t next_trace_ms = 0;

/** Lift height in lift motor degrees above the lift's zero. */
double lift_deg() {
    return elevator::pose().lift_cm * kLiftDegPerCm;
}

/** Lift motor degrees as the lift's cm. */
double lift_cm(double deg) {
    return deg / kLiftDegPerCm;
}

/** Arm angle in arm motor degrees past the front hard stop. */
double arm_past_stop() {
    return (elevator::pose().arm_deg - config::elevator::kArmHardstopDeg) * config::elevator::kArmMotorTurnsPerArmTurn;
}

/** The code's arm angle for arm motor degrees past the front hard stop. */
double arm_code_deg(double past_stop_deg) {
    return config::elevator::kArmHardstopDeg + past_stop_deg / config::elevator::kArmMotorTurnsPerArmTurn;
}

/** Whether a level is the preload. */
bool preload_level() {
    return level == 1;
}

/** Whether a level scores with the arm at top scoring. */
bool top_level(int lvl) {
    return lvl >= cfg::kFirstTopLevel;
}

/** A cup-pin level's measured drop height (config::bench's kL2LiftDeg to kL6LiftDeg). */
double expected_preset_deg(int lvl) {
    constexpr std::array kDropDeg{cfg::kL2LiftDeg, cfg::kL3LiftDeg, cfg::kL4LiftDeg, cfg::kL5LiftDeg, cfg::kL6LiftDeg};
    return kDropDeg[static_cast<std::size_t>(std::clamp(lvl, 2, cfg::kTopLevel) - 2)];
}

/** Where a cup-pin level starts lowering from: its measured drop height plus the start margin. */
double start_lift_deg(int lvl) {
    return expected_preset_deg(lvl) + cfg::kStartMarginIn * cfg::kLiftDegPerIn;
}

/** How far a level's drop height is over where it was stacked: a cup-pin over a pin, the clearance, and the slack. */
double drop_over_stacked_deg() {
    return (cfg::kCupPinIn - cfg::kPinIn + cfg::kClearanceIn) * cfg::kLiftDegPerIn + cfg::kLiftSlackDeg;
}

/** The lift where a cup-pin level should hold the cup, from where it was stacked (drop_over_stacked_deg() over it). */
double preset_from_contact(double contact) {
    return contact + drop_over_stacked_deg();
}

/** The higher of the lift motors' current draws, in mA: the first to show the load coming off. */
double lift_max_current_ma() {
    double highest = kNaN;
    for (const std::int32_t current : lift_motors.get_current_draw_all()) {
        if (current != PROS_ERR && !(highest >= current)) {
            highest = current;
        }
    }
    return highest;
}

/** The lift motors' average current draw, in mA. */
double lift_current_ma() {
    const std::vector<std::int32_t> currents = lift_motors.get_current_draw_all();
    double sum = 0.0;
    int count = 0;
    for (const std::int32_t current : currents) {
        if (current != PROS_ERR) {
            sum += current;
            ++count;
        }
    }
    return count > 0 ? sum / count : kNaN;
}

/** How far the robot has pitched or rolled from where it started the run, in degrees (0 if the IMU can't say). */
double tilt() {
    const double pitch = imu.get_pitch();
    const double roll = imu.get_roll();
    const double pitched = std::isfinite(pitch) ? std::fabs(pitch - start_pitch) : 0.0;
    const double rolled = std::isfinite(roll) ? std::fabs(roll - start_roll) : 0.0;
    return std::max(pitched, rolled);
}

/**
 * Whether the arm motor's readings are frozen: position, speed, voltage and current all unchanged for
 * cfg::kArmFrozenTicks ticks while it is driven over cfg::kArmFrozenMinMv (a live motor's current always moves).
 */
bool arm_frozen() {
    const std::array<double, 4> sample{arm_motor.get_position(), arm_motor.get_actual_velocity(),
                                       static_cast<double>(arm_motor.get_voltage()),
                                       static_cast<double>(arm_motor.get_current_draw())};
    const bool unchanged = sample == arm_sample;
    arm_sample = sample;
    frozen_ticks = unchanged && std::fabs(sample[2]) > cfg::kArmFrozenMinMv ? frozen_ticks + 1 : 0;
    return frozen_ticks >= cfg::kArmFrozenTicks;
}

/** One status line on the terminal. */
void print_status(const char* what) {
    const double lift = lift_deg();
    std::printf("[seat] %7u ms  %-14s arm %6.1f  lift %7.1f deg (%5.2f in)  %5.0f mA  tilt %4.1f\n",
                static_cast<unsigned>(pros::millis()), what, arm_past_stop(), lift, lift / cfg::kLiftDegPerIn,
                lift_current_ma(), tilt());
}

/** Moves to `next`, restarting the phase clock and the stall window, and marks the log. */
void enter(Phase next) {
    phase = next;
    phase_start_ms = window_start_ms = pros::millis();
    window_pos = kNaN;
    telemetry::mark(kMarkBase + static_cast<int>(next));
    print_status(phase_name());
}

/** Whether `pos` moved less than `step` over the last cfg::kStallWindowMs. */
bool stalled(double pos, double step) {
    const std::uint32_t now = pros::millis();
    if (std::isnan(window_pos)) {
        window_pos = pos;
        window_start_ms = now;
        return false;
    }
    if (now - window_start_ms < cfg::kStallWindowMs) {
        return false;
    }
    const bool still = std::fabs(pos - window_pos) < step;
    window_pos = pos;
    window_start_ms = now;
    return still;
}

/** Sets this level's lift and arm targets, says what the level is, and where the arm stops at the back limit. */
void set_targets() {
    lift_target_deg = preload_level() ? cfg::kPreloadLiftDeg : start_lift_deg(level);
    arm_target_past_deg = top_level(level) ? cfg::kArmTopScoreDeg : cfg::kArmBottomScoreDeg;
    arm_target_code_deg = arm_code_deg(arm_target_past_deg);
    arm_clamped = arm_target_code_deg > config::elevator::kArmMaxDeg;
    std::printf("[seat] ---- L%d: %s, arm %s, lift %.1f deg (%.2f in) ----\n", level,
                preload_level() ? "preload" : "cup-pin", top_level(level) ? "top" : "bottom", lift_target_deg,
                lift_target_deg / cfg::kLiftDegPerIn);
    if (arm_clamped) {
        arm_target_code_deg = config::elevator::kArmMaxDeg;
        std::printf("[seat] arm %.1f is past the back limit (%.1f past the stop): it stops there\n",
                    arm_target_past_deg,
                    (config::elevator::kArmMaxDeg - config::elevator::kArmHardstopDeg) *
                        config::elevator::kArmMotorTurnsPerArmTurn);
    }
}

/** Waits in `next` for a fresh A: an A pressed before it is dropped, so pressing A again and again can't skip it. */
void wait_for_a(Phase next) {
    controller.get_digital_new_press(config::controls::kBenchClaw);
    enter(next);
}

/**
 * Starts a move up to `deg` at cfg::kLiftUpPower, ending as `hold` says (lift_up_step() runs it). Already there (for a
 * braked move, within its early cut), it holds or brakes at once; a move down goes on the PID.
 */
void begin_lift_up(double deg, Hold hold) {
    lift_up_target_deg = deg;
    lift_up_hold = hold;
    const double stop_at = hold == Hold::Pid ? deg : deg - cfg::kLiftBrakeEarlyDeg;
    lifting_up = lift_deg() < stop_at;
    if (lifting_up) {
        elevator::set_lift_power(cfg::kLiftUpPower);
    } else if (hold == Hold::Pid) {
        elevator::set_lift_cm(lift_cm(deg));
    } else {
        elevator::set_lift_power(0);
    }
}

/**
 * One step of a move up, always at cfg::kLiftUpPower: one that holds on the PID pushes to its height; one that brakes
 * cuts the push cfg::kLiftBrakeEarlyDeg short and coasts the rest. Done then, or after cfg::kMoveTimeoutMs.
 */
bool lift_up_step(double lift, std::uint32_t elapsed) {
    if (!lifting_up) {
        return true;
    }
    const bool pid = lift_up_hold == Hold::Pid;
    const double stop_at = pid ? lift_up_target_deg : lift_up_target_deg - cfg::kLiftBrakeEarlyDeg;
    if (lift < stop_at && elapsed <= cfg::kMoveTimeoutMs) {
        return false;
    }
    if (pid) {
        elevator::set_lift_cm(lift_cm(lift_up_target_deg));
    } else {
        elevator::set_lift_power(0);
    }
    lifting_up = false;
    return true;
}

/** Starts a paced swing to `code_deg` (elevator::swing_arm_paced, the same as driver control's), and says so. */
void plan_swing(double code_deg) {
    swing_end_code_deg = code_deg;
    swing_start_ms = pros::millis();
    stuck_window_ms = swing_start_ms;
    stuck_window_deg = elevator::pose().arm_deg;
    swing_done = false;
    elevator::swing_arm_paced(code_deg);
    std::printf("[seat] paced swing toward %.1f\n",
                (code_deg - config::elevator::kArmHardstopDeg) * config::elevator::kArmMotorTurnsPerArmTurn);
}

/** Whether the swing is done: within cfg::kArmArriveDeg of its end, or past cfg::kMoveTimeoutMs. */
bool swing_step() {
    if (!swing_done) {
        swing_done = std::fabs(elevator::pose().arm_deg - swing_end_code_deg) < cfg::kArmArriveDeg ||
                     pros::millis() - swing_start_ms > cfg::kMoveTimeoutMs;
    }
    return swing_done;
}

/** Whether a swing in progress has moved the arm less than cfg::kArmStuckDeg over the last cfg::kArmStuckMs. */
bool arm_stuck() {
    const bool swinging = phase == Phase::Swing || phase == Phase::SwingHome || phase == Phase::PreloadUp;
    if (!swinging || swing_done) {
        return false;
    }
    const std::uint32_t now = pros::millis();
    if (now - stuck_window_ms < cfg::kArmStuckMs) {
        return false;
    }
    const double arm = elevator::pose().arm_deg;
    const bool stuck = std::fabs(arm - stuck_window_deg) < cfg::kArmStuckDeg;
    stuck_window_ms = now;
    stuck_window_deg = arm;
    return stuck;
}

/** Whether a motor is plugged into the arm's port. */
bool arm_motor_present() {
    return pros::Device::get_plugged_type(static_cast<std::uint8_t>(std::abs(config::ports::kArm))) ==
           pros::DeviceType::motor;
}

/** Starts the auto-zero: the arm pushed onto its front stop, then the lift down past its zero and back up to it. */
void start_zero() {
    lifting_up = false;
    elevator::set_arm_power(-cfg::kZeroArmPower);
    enter(Phase::ZeroArm);
}

/** Opens the claw with the lift braked, so nothing moves while it lets go (cfg::kReleaseMs). */
void let_go() {
    elevator::set_lift_power(0);
    elevator::open_claw();
    enter(Phase::Release);
}

/** Starts lowering onto the stack at cfg::kLowerPower, clearing the detection and the trace. */
void start_lowering() {
    speeds.fill(0.0);
    speed_count = 0;
    base_speed = base_current = 0.0;
    base_count = 0;
    baseline_done = false;
    contact_run_ms = stall_run_ms = 0;
    contact_deg = stall_deg = stop_deg = kNaN;
    stop_reason = "";
    trace.clear();
    prev_lift = lift_deg();
    prev_ms = next_trace_ms = pros::millis();
    elevator::set_lift_power(-cfg::kLowerPower);
    enter(Phase::Lower);
}

/** The arm's line of a result: where it ended up against where it was asked to go. */
void print_arm_result() {
    std::printf("[seat] arm %.1f motor deg past the front stop (asked %.1f%s)\n", arm_past_stop(), arm_target_past_deg,
                arm_clamped ? ", stopped at the back limit" : "");
}

/** A cup-pin level's findings and its lowering trace, on the terminal. */
void print_result() {
    std::printf("[seat] ---- L%d result ----\n", level);
    print_arm_result();
    std::printf("[seat] lowering at -%d: loaded speed %.0f deg/s, current %.0f mA\n", cfg::kLowerPower, base_speed,
                base_current);
    if (std::isfinite(contact_deg)) {
        std::printf("[seat] contact: lift %.1f deg = %.2f in above zero\n", contact_deg,
                    contact_deg / cfg::kLiftDegPerIn);
        std::printf("[seat] preset (contact + %.1f deg): %.1f deg; expected %.1f\n", drop_over_stacked_deg(),
                    preset_from_contact(contact_deg), expected_preset_deg(level));
    } else {
        std::printf("[seat] contact: not found (check the trace)\n");
    }
    std::printf("[seat] braked at %s: lift %.1f deg\n", stop_reason, stop_deg);
    std::printf("[seat] peak tilt %.1f deg\n", peak_tilt);
    std::printf("[seat] trace: ms, lift deg, deg/s, mA (the higher motor)\n");
    const std::uint32_t t0 = trace.empty() ? 0 : trace.front().ms;
    for (const Sample& sample : trace) {
        std::printf("[seat] %5u, %7.1f, %7.1f, %5.0f\n", static_cast<unsigned>(sample.ms - t0), sample.lift_deg,
                    sample.speed, sample.current_ma);
    }
}

/** The preload's findings: where it hovered, where the slam took the lift (and aimed to), and how long it took. */
void print_preload_result(std::uint32_t slam_ms) {
    const double lift = lift_deg();
    std::printf("[seat] ---- L1 (preload) result ----\n");
    print_arm_result();
    std::printf("[seat] hover: lift %.1f deg (%.2f in); kPreloadLiftDeg is %.1f\n", hover_deg,
                hover_deg / cfg::kLiftDegPerIn, cfg::kPreloadLiftDeg);
    std::printf("[seat] slam: lift down to %.1f deg (aimed at %.1f, %.0f%% of the way to the stop), %.0f mA, %u ms\n",
                lift, slam_target_deg, cfg::kPreloadSlamFraction * 100.0, lift_current_ma(),
                static_cast<unsigned>(slam_ms));
    std::printf("[seat] peak tilt %.1f deg\n", peak_tilt);
}

/** The run's summary, one line per level done, with each cup-pin level's preset from its contact. */
void print_summary() {
    std::printf("[seat] ==== stack run, alliance goal (preset = contact + %.1f deg) ====\n", drop_over_stacked_deg());
    std::printf("[seat] level  arm     start    contact   preset   expected\n");
    for (int lvl = 1; lvl <= cfg::kTopLevel; ++lvl) {
        const LevelResult& result = results[static_cast<std::size_t>(lvl)];
        if (!result.done) {
            continue;
        }
        const char* arm = top_level(lvl) ? "top" : "bottom";
        if (lvl == 1) {
            std::printf("[seat] L1     %-6s  %7.1f  slam to %.1f\n", arm, result.start_deg, result.slam_deg);
        } else if (std::isfinite(result.contact_deg)) {
            std::printf("[seat] L%d     %-6s  %7.1f  %7.1f  %7.1f  %7.1f\n", lvl, arm, result.start_deg,
                        result.contact_deg, preset_from_contact(result.contact_deg), result.expected_deg);
        } else {
            std::printf("[seat] L%d     %-6s  %7.1f  no contact found          %7.1f\n", lvl, arm, result.start_deg,
                        result.expected_deg);
        }
    }
}

/**
 * Brakes the lowering for `reason` and records the level; then takes up the slack it lowered into (back to
 * cfg::kSlackMarginDeg under contact, or a full slack over the stall) before the claw opens, if there is any.
 */
void stop_lowering(const char* reason, double lift) {
    elevator::set_lift_power(0);
    stop_reason = reason;
    stop_deg = lift;
    print_result();
    results[static_cast<std::size_t>(level)] = {true, lift_target_deg, expected_preset_deg(level), contact_deg, kNaN};
    const double carries_itself = std::isfinite(contact_deg) ? contact_deg - cfg::kSlackMarginDeg
                                  : std::isfinite(stall_deg) ? stall_deg + cfg::kLiftSlackDeg - cfg::kSlackMarginDeg
                                                             : lift;
    if (carries_itself > lift) {
        enter(Phase::TakeUpSlack);
        begin_lift_up(carries_itself, Hold::Brake);
    } else {
        let_go();
    }
}

/**
 * One lowering step: learns the loaded speed and the higher motor current, then brakes at contact (that current
 * cfg::kContactRiseMa over the loaded one for cfg::kContactHoldMs), or at the stall (under cfg::kStallDegPerS) if
 * contact isn't found, recording the trace.
 */
void update_lowering(std::uint32_t now, double lift) {
    const double dt = (now - prev_ms) / 1000.0;
    if (dt <= 0.0) {
        return;
    }
    speeds[speed_count % kSpeedWindow] = (lift - prev_lift) / dt;
    ++speed_count;
    prev_lift = lift;
    prev_ms = now;
    const std::size_t n = std::min(speed_count, kSpeedWindow);
    double speed = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        speed += speeds[i];
    }
    speed /= static_cast<double>(n);
    const double current = lift_max_current_ma();
    if (now >= next_trace_ms) {
        trace.push_back({now, static_cast<float>(lift), static_cast<float>(speed), static_cast<float>(current)});
        next_trace_ms = now + cfg::kTraceEveryMs;
    }
    const std::uint32_t elapsed = now - phase_start_ms;
    if (elapsed > cfg::kLowerTimeoutMs) {
        stop_lowering("the timeout", lift);
        return;
    }
    if (elapsed < cfg::kBaselineSkipMs) {
        return;
    }
    if (elapsed < cfg::kBaselineSkipMs + cfg::kBaselineMs) {
        base_speed += speed;
        base_current += std::isfinite(current) ? current : 0.0;
        ++base_count;
        return;
    }
    if (!baseline_done) {
        baseline_done = true;
        base_speed /= std::max(1, base_count);
        base_current /= std::max(1, base_count);
        std::printf("[seat] loaded: %.0f deg/s, %.0f mA\n", base_speed, base_current);
        if (std::fabs(base_speed) < cfg::kStallDegPerS) {
            std::printf("[seat] the lift barely moves at -%d: raise kLowerPower\n", cfg::kLowerPower);
        }
    }
    if (std::isnan(contact_deg)) {
        const bool changed = std::isfinite(current) && current >= base_current + cfg::kContactRiseMa;
        if (!changed) {
            contact_run_ms = 0;
        } else if (contact_run_ms == 0) {
            contact_run_ms = now;
            contact_run_deg = lift;
        } else if (now - contact_run_ms >= cfg::kContactHoldMs) {
            contact_deg = contact_run_deg;
            print_status("contact");
            stop_lowering("contact", lift);
            return;
        }
    }
    if (std::fabs(speed) >= cfg::kStallDegPerS) {
        stall_run_ms = 0;
    } else if (stall_run_ms == 0) {
        stall_run_ms = now;
        stall_run_deg = lift;
    } else if (now - stall_run_ms >= cfg::kStallHoldMs) {
        stall_deg = stall_run_deg;
        stop_lowering("the stall", lift);
    }
}

/** Puts the robot's own lift zero back (the run's sits cfg::kRiseAboveZeroDeg over it), without moving the lift. */
void restore_robot_zero() {
    if (!run_zeroed) {
        return;
    }
    elevator::rezero_lift(lift_cm(lift_deg() + cfg::kRiseAboveZeroDeg));
    run_zeroed = false;
}

/** After a zero: waits for the first piece, moves on a level, or finishes with the summary. */
void after_zero() {
    if (!finishing) {
        wait_for_a(Phase::WaitPin);
        return;
    }
    finishing = false;
    if (level < cfg::kTopLevel) {
        ++level;
        set_targets();
        wait_for_a(Phase::WaitPin);
        return;
    }
    print_summary();
    print_status("done");
    restore_robot_zero();
    phase = Phase::Idle;
}

/** Whether the arm's reading vanished or jumped (its motor dropped out or rebooted). Keeps the last reading. */
bool arm_dropped_out() {
    const double arm = elevator::pose().arm_deg;
    const bool lost = !std::isfinite(arm) ||
                      (std::isfinite(prev_arm_deg) && std::fabs(arm - prev_arm_deg) > cfg::kArmJumpDeg);
    prev_arm_deg = arm;
    return lost;
}

}

/** Starts the stack run from L1: the auto-zero first. */
void start() {
    if (running()) {
        return;
    }
    if (!arm_motor_present()) {
        std::printf("[seat] not starting: no arm motor on port %d (check its cable)\n", std::abs(config::ports::kArm));
        return;
    }
    level = 1;
    swing_done = true;
    finishing = false;
    hover_deg = kNaN;
    peak_tilt = 0.0;
    prev_arm_deg = kNaN;
    arm_sample = {};
    frozen_ticks = 0;
    results = {};
    const double pitch = imu.get_pitch();
    const double roll = imu.get_roll();
    start_pitch = std::isfinite(pitch) ? pitch : 0.0;
    start_roll = std::isfinite(roll) ? roll : 0.0;
    std::printf("[seat] ==== stack run, alliance goal ====\n");
    set_targets();
    start_zero();
}

/** One step of the running stack run; main.cpp's bench loop calls it every tick. */
void tick() {
    if (phase == Phase::Idle) {
        return;
    }
    if (!arm_motor_present()) {
        abort("the arm motor isn't detected on its port: check its cable");
        return;
    }
    if (arm_frozen()) {
        abort("the arm motor's readings froze (it stopped reporting): check its cable and port");
        return;
    }
    if (arm_dropped_out()) {
        abort("the arm motor dropped out (no reading, or it jumped): check its cable and port");
        return;
    }
    if (arm_stuck()) {
        abort("the arm stopped moving mid-swing (its motor froze, or something is in the way)");
        return;
    }
    const std::uint32_t now = pros::millis();
    const double tilted = tilt();
    peak_tilt = std::max(peak_tilt, tilted);
    if (tilted > cfg::kMaxTiltDeg) {
        abort("pitched or rolled past kMaxTiltDeg");
        return;
    }
    const double lift = lift_deg();
    const std::uint32_t elapsed = now - phase_start_ms;
    switch (phase) {
    case Phase::Idle:
        break;
    case Phase::ZeroArm:
        if (stalled(arm_past_stop(), cfg::kArmStallDeg) || elapsed > cfg::kZeroTimeoutMs) {
            elevator::rezero_arm(config::elevator::kArmHardstopDeg);
            prev_arm_deg = kNaN;
            elevator::set_lift_power(-config::elevator::lift::kDownPower);
            enter(Phase::ZeroLift);
        }
        break;
    case Phase::ZeroLift:
        if (stalled(lift, cfg::kLiftStallDeg) || elapsed > cfg::kZeroTimeoutMs) {
            elevator::rezero_lift(lift_cm(-cfg::kLiftSlackDeg));
            run_zeroed = true;
            enter(Phase::ToZero);
            begin_lift_up(0.0, Hold::Brake);
        }
        break;
    case Phase::ToZero:
        if (lift_up_step(lift, elapsed)) {
            after_zero();
        }
        break;
    case Phase::WaitPin:
        if (controller.get_digital_new_press(config::controls::kBenchClaw)) {
            elevator::close_claw();
            enter(Phase::Grip);
        }
        break;
    case Phase::Grip:
        if (elapsed < cfg::kGripMs) {
            break;
        }
        if (preload_level()) {
            enter(Phase::PreloadUp);
            begin_lift_up(lift_target_deg, Hold::Pid);
            plan_swing(arm_target_code_deg);
        } else {
            enter(Phase::LiftUp);
            begin_lift_up(lift_target_deg, Hold::Pid);
        }
        break;
    case Phase::LiftUp:
        if (lift_up_step(lift, elapsed)) {
            enter(Phase::Swing);
            plan_swing(arm_target_code_deg);
        }
        break;
    case Phase::Swing:
        if (swing_step()) {
            enter(Phase::Settle);
        }
        break;
    case Phase::Settle:
        if (elapsed >= cfg::kSettleMs) {
            start_lowering();
        }
        break;
    case Phase::Lower:
        update_lowering(now, lift);
        break;
    case Phase::TakeUpSlack:
        if (lift_up_step(lift, elapsed)) {
            let_go();
        }
        break;
    case Phase::Release:
        if (elapsed < cfg::kReleaseMs) {
            break;
        }
        if (preload_level()) {
            enter(Phase::SwingHome);
            plan_swing(config::elevator::kHomeArmDeg);
        } else {
            const double clear_deg = std::isfinite(contact_deg) ? preset_from_contact(contact_deg)
                                                                : lift + cfg::kRaiseClearIn * cfg::kLiftDegPerIn;
            enter(Phase::Raise);
            begin_lift_up(clear_deg, Hold::Pid);
        }
        break;
    case Phase::Raise:
        if (lift_up_step(lift, elapsed)) {
            enter(Phase::SwingHome);
            plan_swing(config::elevator::kHomeArmDeg);
        }
        break;
    case Phase::SwingHome:
        if (swing_step()) {
            finishing = true;
            start_zero();
        }
        break;
    case Phase::PreloadUp: {
        const bool lift_ready = lift_up_step(lift, elapsed);
        if (swing_step() && lift_ready) {
            nudging = false;
            wait_for_a(Phase::PreloadHover);
        }
        break;
    }
    case Phase::PreloadHover:
        if (controller.get_digital_new_press(config::controls::kBenchClaw)) {
            hover_deg = lift;
            slam_target_deg = lift - cfg::kPreloadSlamFraction * (lift + cfg::kLiftSlackDeg);
            nudging = false;
            elevator::set_lift_power(-config::elevator::lift::kDownPower);
            enter(Phase::PreloadSlam);
        }
        break;
    case Phase::PreloadSlam:
        if (lift <= slam_target_deg || stalled(lift, cfg::kLiftStallDeg) || elapsed > cfg::kZeroTimeoutMs) {
            elevator::set_lift_power(0);
            print_preload_result(elapsed);
            results[1] = {true, hover_deg, kNaN, kNaN, lift};
            let_go();
        }
        break;
    }
}

/** Whether the run wants the right stick: at L1's hover, where it nudges the lift instead of stopping the run. */
bool takes_lift_stick() {
    return phase == Phase::PreloadHover;
}

/** At L1's hover, the right stick's power nudges the lift open-loop; let go, it holds where it is. */
void lift_stick(int power) {
    if (phase != Phase::PreloadHover) {
        return;
    }
    if (power != 0) {
        elevator::set_lift_power(power);
        nudging = true;
    } else if (nudging) {
        elevator::hold_lift();
        nudging = false;
    }
}

/**
 * Stops the run where it is: the arm motor is let go (power 0, braked on its own encoder, since its reading may be
 * wrong), the lift holds, the claw stays as it is, the robot's lift zero comes back, and the summary prints what it
 * has.
 */
void abort(const char* reason) {
    if (phase == Phase::Idle) {
        return;
    }
    lifting_up = false;
    elevator::set_arm_power(0);
    elevator::hold_lift();
    restore_robot_zero();
    std::printf("[seat] stopped during %s: %s\n", phase_name(), reason);
    print_summary();
    phase = Phase::Idle;
    finishing = false;
}

/** Whether the run is going. */
bool running() {
    return phase != Phase::Idle;
}

/** The current phase for the controller; while it waits for a piece, which level and piece. */
const char* phase_name() {
    if (phase == Phase::WaitPin) {
        std::snprintf(prompt.data(), prompt.size(), "L%d %s, A", level, preload_level() ? "pin" : "cup-pin");
        return prompt.data();
    }
    return kPhaseNames[static_cast<std::size_t>(phase)];
}

}
