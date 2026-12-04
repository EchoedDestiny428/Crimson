#include "subsystems/elevator/macros.hpp"
#include "config/controls.hpp"
#include "pros/rtos.hpp"
#include "robotconfig.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/elevator/claw.hpp"
#include "subsystems/elevator/constants.hpp"
#include "subsystems/elevator/extension.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>

namespace subsystems::elevator::macros {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kFullPower = 127;

int current_stage = -1;   // stage last commanded: 0 home, 1-7 scoring, -1 none yet
int claw_seen = -1;       // claw state on the last tick: 1 closed, 0 open, -1 not looked yet
std::uint32_t carry_at_ms = 0; // a carry raise waiting for its delay: when to send it (0: none)
int goal_tier = 0;        // 0 alliance, 1 neutral, 2 center
bool lift_manual = false; // R1/R2 driving the lift by hand
int selected = 1;         // stage Up/Down have selected (1-7); L1 goes there
bool score_held = false;  // L1 was held on the last tick
bool l1_overridden = false; // A homed while L1 was held: L1 is ignored until it's let go
// Driver-tunable copy of the header presets (Roy's). Holds until the brain reboots; copy the numbers
// off the controller back into constants::kStageSetpoints to keep them.
std::array<constants::Setpoint, 8> tuned = constants::kStageSetpoints;

// Scoring after L1 is released: the claw opens, kOuttakeRaiseDelayMs later the lift goes up
// kOuttakeRaiseCm, and once it is up (or kRaiseTimeoutMs passes) everything goes home. L5 and L6
// L6 first goes to at least kHighScoreReturnLiftCm and L5 climbs a third of that gap. The chain bar waits for that before it swings
// at full speed only as far as kHighReturnParkDeg. The lift stays up until the bar passes vertical.
// L7 (in front) goes vertical with the lift coming down, and stays there until B.
enum class Score { Idle, Opened, Raising, Parked };
constexpr double kRaiseDoneCm = 1.5;
// B: go home, then open the claw once the arm is on the hardstop and the lift is within
// kRaiseDoneCm of home (or kHomeReleaseTimeoutMs passes). L1 cancels it.
constexpr std::uint32_t kHomeReleaseTimeoutMs = 2000;
bool release_at_home = false;
std::uint32_t home_at_ms = 0;
constexpr std::uint32_t kRaiseTimeoutMs = 200; // the lift-up's longest wait before the home (was 1000, 2026-12-04)
// L5/L6: the bar waits for the higher lift, then a full-speed swing stops here on the way home.
constexpr double kHighReturnParkDeg = 60.0;
constexpr std::uint32_t kHighReturnRaiseMs = 800;   // longest wait for that lift before the bar moves anyway
constexpr std::uint32_t kHighReturnParkMs = 300;    // how long it holds at kHighReturnParkDeg
constexpr std::uint32_t kHighReturnParkMaxMs = 1500; // finish home anyway if it never settles there
Score score = Score::Idle;
std::uint32_t score_at_ms = 0;
std::uint32_t park_at_ms = 0; // when the L5/L6 bar settled at kHighReturnParkDeg; 0 until then
double return_lift_cm = 0.0;  // the height L5/L6 hold until the bar passes vertical

// Bumped by every lift/arm command, so an aim_swing_first() still running in its task gives up once something else
// takes over.
std::atomic<std::uint32_t> command_id{0};
// Each blocking auton motion takes a generation; stop() bumps it, which ends every wait.
std::atomic<std::uint32_t> generation{0};

double pending_arm_motor_deg = 0.0; // the arm half of the last aim_lift(), for swing_arm()
double pending_lift_cm = 0.0;       // the lift the last aim_lift() was for (it may be holding the carry height)

double offset_cm() {
    return goal_tier * constants::kGoalTierStepCm;
}

// Where a scoring stage goes on a goal (tier 0 alliance, 1 neutral, 2 center), for the driver and the autons alike
// (2026-12-03): tuned[] plus the goal offset, with the 15 s auton's tuned setpoints: alliance L3 is kAllianceL3Setpoint
// (36.5 cm at the low angle), neutral goals sit kNeutralLiftTrimCm lower, and neutral L3 another kNeutralL3LowerCm lower
// at kNeutralL3ArmDeg. Once L3 is tuned live (R1+R2), the tuned numbers win over its special cases.
constants::Setpoint setpoint_on(int stage, int tier) {
    constants::Setpoint setpoint = tuned[stage];
    const bool auton_l3 = stage == 3 && tuned[3].lift_cm == constants::kStageSetpoints[3].lift_cm &&
                          tuned[3].arm_deg == constants::kStageSetpoints[3].arm_deg;
    if (auton_l3 && tier == 0) {
        setpoint = constants::kAllianceL3Setpoint;
    }
    setpoint.lift_cm += tier * constants::kGoalTierStepCm;
    if (tier == 1) {
        setpoint.lift_cm -= constants::kNeutralLiftTrimCm;
        if (auton_l3) {
            setpoint.lift_cm -= constants::kNeutralL3LowerCm;
            setpoint.arm_deg = constants::kNeutralL3ArmDeg;
        }
    }
    return setpoint;
}

// Where a driver scoring stage goes on the current goal.
constants::Setpoint driver_setpoint(int stage) {
    return setpoint_on(stage, goal_tier);
}

// Going to L6, the arm's real target waits here while it holds vertical (arm_wait_id: the command it belongs to,
// 0 for none); update_arm_wait() sends it once the lift has arrived.
std::uint32_t arm_wait_id = 0;
double arm_wait_motor_deg = 0.0;
std::uint32_t arm_wait_at_ms = 0;

Pose current_pose() {
    return {constants::extension_motor_deg_to_cm(extension::height()),
            constants::arm_motor_deg_to_deg(arm_pivot::get_pos())};
}

// Lift and arm to a stage's setpoint. Scoring stages get the goal offset on the lift and
// the slack adjustment on the arm (toward 180 deg); home gets neither, and its lift is
// home_lift_cm() (up a bit while holding a piece). Going to L1, the arm's last 30 deg runs
// at 35%; home runs near full speed onto the padded hardstop.
void go_to_stage(int next) {
    ++command_id;
    current_stage = std::clamp(next, 0, constants::kTopStage);
    carry_at_ms = 0; // this sets the lift itself
    const bool scoring = current_stage > 0;
    const constants::Setpoint setpoint = scoring ? driver_setpoint(current_stage) : tuned[current_stage];
    arm_pivot::set_slow_zone(current_stage == 1); // L1 only: homes run fast onto the padded hardstop (arm_pivot.cpp)
    extension::set_target(constants::extension_cm_to_motor_deg(scoring ? setpoint.lift_cm : home_lift_cm()));
    const bool high_angle = setpoint.arm_deg > constants::kArmVerticalDeg && setpoint.arm_deg < 270.0;
    const double slack_deg =
        constants::kArmSlackAdjustmentDeg + (high_angle ? constants::kDriverHighAngleExtraSlackDeg : 0.0);
    const double arm_motor_deg = constants::arm_deg_to_motor_deg(setpoint.arm_deg - slack_deg);
    arm_wait_id = 0;
    if (current_stage == 6) {
        // L6: the arm holds vertical until the lift is up, then swings back (update_arm_wait()).
        arm_pivot::move_to(constants::arm_deg_to_motor_deg(constants::kArmVerticalDeg));
        arm_wait_id = command_id;
        arm_wait_motor_deg = arm_motor_deg;
        arm_wait_at_ms = pros::millis();
    } else if (scoring) {
        arm_pivot::move_to(arm_motor_deg);
    } else {
        arm_pivot::home(constants::arm_deg_to_motor_deg(setpoint.arm_deg)); // then into the hardstop
    }
}

// Sends L6's waiting arm target once the lift is within kRaiseDoneCm of its target (or kL6ArmWaitMs passes), unless
// another command has taken over since.
void update_arm_wait() {
    if (arm_wait_id == 0) {
        return;
    }
    if (arm_wait_id != command_id) {
        arm_wait_id = 0;
        return;
    }
    const double gap_cm = std::fabs(constants::extension_motor_deg_to_cm(extension::target() - extension::height()));
    if (gap_cm < kRaiseDoneCm || pros::millis() - arm_wait_at_ms >= static_cast<std::uint32_t>(constants::kL6ArmWaitMs)) {
        arm_wait_id = 0;
        arm_pivot::move_to(arm_wait_motor_deg);
    }
}

// The claw opened or closed outside a score: closing at home raises the lift to the carry height
// constants::kCarryDelayMs later (never lowers it), opening at home brings it straight back to 0. at_home: the arm is
// home (or homing).
void claw_changed(bool at_home) {
    carry_at_ms = 0;
    if (!at_home) {
        return;
    }
    if (claw::is_closed()) {
        const std::uint32_t at = pros::millis() + static_cast<std::uint32_t>(constants::kCarryDelayMs);
        carry_at_ms = at == 0 ? 1 : at; // grab first; update_carry lifts once the delay is up
    } else {
        extension::set_target(constants::extension_cm_to_motor_deg(0.0));
    }
}

// Sends a waiting carry raise once its delay is up, if the claw is still closed and the arm still home.
void update_carry() {
    if (carry_at_ms == 0 || static_cast<std::int32_t>(pros::millis() - carry_at_ms) < 0) {
        return;
    }
    carry_at_ms = 0;
    const bool home = constants::arm_motor_deg_to_deg(arm_pivot::target()) < 90.0; // home is in front
    if (!claw::is_closed() || !home) {
        return;
    }
    const double lift_cm = constants::extension_motor_deg_to_cm(extension::target());
    if (!(lift_cm >= constants::kCarryLiftCm)) { // also catches a NaN target
        extension::set_target(constants::extension_cm_to_motor_deg(constants::kCarryLiftCm));
    }
}

}

bool tuning() {
    return controller.get_digital(controls::kStageSelectUp) && controller.get_digital(controls::kStageSelectDown);
}

// Hold R1 and R2 together (Roy's). Up/Down step the selected preset's lift by 0.5 cm, and the right
// stick's Y steps its chain bar by 1 deg. The robot follows. Left stick still drives.
void tune_selected() {
    static std::uint32_t next_ms = 0;
    const std::uint32_t now = pros::millis();
    if (now < next_ms) {
        return;
    }
    int lift_steps = 0;
    if (controller.get_digital(controls::kLiftManualUp)) {
        lift_steps = 1;
    } else if (controller.get_digital(controls::kLiftManualDown)) {
        lift_steps = -1;
    }
    const int arm_stick = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
    // Stick up raises the pin, which is a smaller arm angle. Stick down lowers it.
    const int arm_steps = arm_stick > 40 ? -1 : arm_stick < -40 ? 1 : 0;
    if (lift_steps == 0 && arm_steps == 0) {
        return;
    }
    constants::Setpoint& setpoint = tuned[selected];
    setpoint.lift_cm = std::clamp(setpoint.lift_cm + lift_steps * 0.5, 0.0, 80.0);
    setpoint.arm_deg = std::clamp(setpoint.arm_deg + arm_steps * 1.0, 90.0, 320.0); // 90: L7 scores in front
    next_ms = now + 200;
    score = Score::Idle;
    go_to_stage(selected);
}

double home_lift_cm() {
    return claw::is_closed() ? constants::kCarryLiftCm : 0.0;
}

Pose stage(int level, int tier) {
    level = std::clamp(level, 1, constants::kTopStage);
    tier = std::clamp(tier, 0, 2);
    const constants::Setpoint setpoint = setpoint_on(level, tier); // the same as the driver's stages
    return {setpoint.lift_cm, setpoint.arm_deg};
}

// Fastest-pose solver, kept for autons (the driver stages don't use it: they are hard
// setpoints). tip height = pivot height + lift - arm length * cos(arm). Tries every arm
// angle in [arm_min_deg, arm_max_deg], solves the lift that reaches tip_cm, and keeps the
// pose both reach soonest from `from` (lift at kExtensionMaxRpm, arm at 100 rpm); a coarse
// 0.5 deg sweep, then a 0.01 deg one around the best. Behind with the release point behind
// the pivot is arm 194.0 deg up to the 315 deg soft limit.
double move_seconds(const Pose& from, const Pose& to) {
    constexpr double kLiftCmPerS = constants::kExtensionMaxRpm / 60.0 / constants::kExtensionMotorRotationsPerCm;
    constexpr double kArmDegPerS = 100 * 360.0 / 60.0 / constants::kArmPivotMotorRotationsPerArmRotation;
    return std::max(std::fabs(to.lift_cm - from.lift_cm) / kLiftCmPerS,
                    std::fabs(to.arm_deg - from.arm_deg) / kArmDegPerS);
}

bool solve_from(const Pose& from, double tip_cm, Pose& out, double arm_min_deg, double arm_max_deg) {
    constexpr double kSolveStepDeg = 0.5;
    constexpr double kSolveFineStepDeg = 0.01;
    bool found = false;
    double best_s = 0.0;
    const auto consider = [&](double arm) {
        const double lift =
            tip_cm - constants::kPivotStartHeightCm + constants::kArmLengthCm * std::cos(arm * kPi / 180.0);
        if (lift < 0.0) {
            return;
        }
        const Pose pose{lift, arm};
        const double s = move_seconds(from, pose);
        if (!found || s < best_s) {
            out = pose;
            best_s = s;
            found = true;
        }
    };
    for (double arm = arm_min_deg; arm <= arm_max_deg; arm += kSolveStepDeg) {
        consider(arm);
    }
    if (found) {
        const double center = out.arm_deg;
        const double lo = std::max(arm_min_deg, center - kSolveStepDeg);
        const double hi = std::min(arm_max_deg, center + kSolveStepDeg);
        for (double arm = lo; arm <= hi; arm += kSolveFineStepDeg) {
            consider(arm);
        }
    }
    return found;
}

void update() {
    const bool tuning_presets = tuning();
    // R1/R2 pick the stage (shown on the controller); nothing moves until L1. Holding both edits
    // the preset instead, so a press only counts while the other bumper is up.
    if (!tuning_presets && controller.get_digital_new_press(controls::kStageSelectUp) &&
        !controller.get_digital(controls::kStageSelectDown)) {
        selected = std::min(selected + 1, constants::kTopStage);
    }
    if (!tuning_presets && controller.get_digital_new_press(controls::kStageSelectDown) &&
        !controller.get_digital(controls::kStageSelectUp)) {
        selected = std::max(selected - 1, 1);
    }
    if (tuning_presets) {
        tune_selected();
    }

    const std::uint32_t now = pros::millis();
    // A: home with the claw left as it is, overriding L1: a held L1 is ignored (no stage, and letting go doesn't score)
    // until it's let go.
    if (controller.get_digital_new_press(controls::kHomeKeepClaw)) {
        score = Score::Idle;
        release_at_home = false;
        go_to_stage(0);
        l1_overridden = true;
        score_held = false;
    }
    bool go = controller.get_digital(controls::kScore);
    if (l1_overridden) {
        l1_overridden = go;
        go = false;
    }
    if (tuning_presets) {
        score_held = false; // letting go of L1 while tuning must not start a score
    } else if (go) {
        // Held: go to the selected stage (and follow it if it changes), cancelling any score.
        score = Score::Idle;
        release_at_home = false;
        if (current_stage != selected) {
            go_to_stage(selected);
        }
    } else if (score_held) {
        // Released: score. Hard-set the claw open (an outtake, not a toggle), then the
        // sequence below raises the lift and homes.
        claw::open();
        score = Score::Opened;
        score_at_ms = now;
        arm_wait_id = 0; // let go before L6's arm swung back: it stays where it is
    }
    score_held = go;

    if (score == Score::Opened && now - score_at_ms >= static_cast<std::uint32_t>(constants::kOuttakeRaiseDelayMs) &&
        current_stage == 7) {
        // L7: vertical with the lift coming down, and it stays there; B homes once the robot has driven out.
        // current_stage -1 so holding L1 again goes back to the selected stage, even L7.
        ++command_id;
        arm_pivot::move_to(constants::arm_deg_to_motor_deg(constants::kArmVerticalDeg));
        extension::set_target(constants::extension_cm_to_motor_deg(home_lift_cm()));
        score = Score::Idle;
        current_stage = -1;
    } else if (score == Score::Opened &&
               now - score_at_ms >= static_cast<std::uint32_t>(constants::kOuttakeRaiseDelayMs)) {
        const double now_cm = constants::extension_motor_deg_to_cm(extension::target());
        const bool high = current_stage == 5 || current_stage == 6;
        // L6 climbs all the way to L7's lift. L5 climbs only a third of that same gap.
        const double full_cm = std::max(now_cm, constants::kHighScoreReturnLiftCm);
        const double raise_cm = current_stage == 5 ? now_cm + (full_cm - now_cm) / 3.0
                                : high             ? full_cm
                                                   : now_cm + constants::kOuttakeRaiseCm;
        return_lift_cm = raise_cm;
        extension::set_target(constants::extension_cm_to_motor_deg(raise_cm));
        score = Score::Raising;
        score_at_ms = now;
    } else if (score == Score::Raising) {
        const double gap_cm = std::fabs(constants::extension_motor_deg_to_cm(extension::target() - extension::height()));
        const bool high = current_stage == 5 || current_stage == 6;
        const std::uint32_t wait_ms = high ? kHighReturnRaiseMs : kRaiseTimeoutMs;
        if (gap_cm < kRaiseDoneCm || now - score_at_ms >= wait_ms) {
            if (high) {
                // Bar to 60 deg only after the lift is up. The lift stays there until the bar passes vertical.
                ++command_id;
                carry_at_ms = 0;
                arm_wait_id = 0;
                current_stage = -1;
                arm_pivot::set_slow_zone(false);
                arm_pivot::move_to(constants::arm_deg_to_motor_deg(kHighReturnParkDeg));
                park_at_ms = 0;
                score = Score::Parked;
                score_at_ms = now;
            } else {
                score = Score::Idle;
                go_to_stage(0);
            }
        }
    } else if (score == Score::Parked) {
        const double arm_deg = constants::arm_motor_deg_to_deg(arm_pivot::get_pos());
        if (std::isfinite(arm_deg) && arm_deg < constants::kArmVerticalDeg) {
            const double held_cm = constants::extension_motor_deg_to_cm(extension::target());
            if (std::fabs(held_cm - return_lift_cm) < 0.5) {
                extension::set_target(constants::extension_cm_to_motor_deg(home_lift_cm()));
            }
        }
        const double target_deg = constants::arm_motor_deg_to_deg(arm_pivot::target());
        if (park_at_ms == 0 && arm_pivot::is_settled() && std::fabs(target_deg - kHighReturnParkDeg) < 1.0) {
            park_at_ms = now == 0 ? 1 : now;
        }
        const bool held = park_at_ms != 0 && now - park_at_ms >= kHighReturnParkMs;
        if (held || now - score_at_ms >= kHighReturnParkMaxMs) {
            score = Score::Idle;
            go_to_stage(0); // the rest of the swing, still at full home speed
        }
    }

    if (controller.get_digital_new_press(controls::kHome)) {
        score = Score::Idle;
        go_to_stage(0);
        release_at_home = true;
        home_at_ms = now;
    }
    if (release_at_home) {
        const double gap_cm = std::fabs(constants::extension_motor_deg_to_cm(extension::target() - extension::height()));
        if ((!arm_pivot::homing() && gap_cm < kRaiseDoneCm) || now - home_at_ms >= kHomeReleaseTimeoutMs) {
            release_at_home = false;
            claw::open();
        }
    }

    // R1/R2: the lift by hand; it holds where it is let go.
    const bool lift_up = !tuning_presets && controller.get_digital(controls::kLiftManualUp);
    const bool lift_down = !tuning_presets && controller.get_digital(controls::kLiftManualDown) && !lift_up;
    if (lift_up || lift_down) {
        score = Score::Idle; // the driver has the lift
        lift_manual = true;
        extension::set_manual(lift_up ? kFullPower : -constants::kExtensionDownPower);
    } else if (lift_manual) {
        lift_manual = false;
        extension::hold();
    }

    // Right cycles the goal (alliance -> neutral -> center), right away. At a scoring stage it goes to that stage's
    // setpoint on the new goal (at L3 the arm moves too: alliance 312, neutral 221, center 228); anywhere else only the
    // lift shifts, by the change in offset.
    if (controller.get_digital_new_press(controls::kGoalOffset)) {
        const double old_offset = offset_cm();
        goal_tier = (goal_tier + 1) % 3;
        if (!lift_manual) {
            if (current_stage > 0) {
                go_to_stage(current_stage);
            } else {
                extension::set_target(
                    constants::extension_cm_to_motor_deg(current_pose().lift_cm + offset_cm() - old_offset));
            }
        }
    }

    // The claw (A / X, its own task) opened or closed: at home, the lift follows it up to the carry height or back
    // down. Not during a score (that opens the claw itself) or while the driver has the lift. Closing counts as home
    // before the first stage press too (holding a preload at the start); opening only after a real home.
    const int closed = claw::is_closed() ? 1 : 0;
    if (closed != claw_seen) {
        const bool first = claw_seen < 0;
        claw_seen = closed;
        if (score == Score::Idle && !lift_manual && (!first || closed == 1)) {
            claw_changed(closed == 1 ? current_stage <= 0 : current_stage == 0);
        }
    }
    if (lift_manual) {
        carry_at_ms = 0; // the driver has the lift
    }
    update_carry();
    update_arm_wait();
}

namespace {

constexpr std::uint32_t kPollMs = 10;
constexpr std::uint32_t kGripMs = 250; // new-robot's, tuned in its autons
constexpr std::uint32_t kHomeTimeoutMs = 2000;
// drop(): with the lift above kSteadyLiftCm, wait for the robot to stop rocking first: its tilt rate (the IMU's x and
// y, not yaw) under kSteadyDegPerS for kSteadyHoldMs straight, at most kSteadyTimeoutMs. At L7 the rock is about once a
// second; at the top of each sway the rate is near 0 only briefly (a 2.3 deg sway stays under 2 deg/s for about 40 ms),
// so holding 100 ms only passes once the sway is about 1 deg or less (~2 cm at an L7 claw). With the lift down it
// barely rocks, so the check is skipped there.
constexpr double kSteadyLiftCm = 15.0;
constexpr double kSteadyDegPerS = 2.0;
constexpr std::uint32_t kSteadyHoldMs = 100;
constexpr std::uint32_t kSteadyTimeoutMs = 1000;

template <typename Done>
bool wait_for(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t mine = generation;
    const std::uint32_t start = pros::millis();
    while (generation == mine && !done()) {
        if (pros::millis() - start >= timeout_ms) {
            return false;
        }
        pros::delay(kPollMs);
    }
    return generation == mine;
}

// Waits ms; false only if stop() cancelled it.
bool pause(std::uint32_t ms) {
    const std::uint32_t mine = generation;
    const std::uint32_t start = pros::millis();
    while (generation == mine && pros::millis() - start < ms) {
        pros::delay(kPollMs);
    }
    return generation == mine;
}

// Blocks until the robot has stopped rocking (see kSteadyLiftCm). False only if stop() cancelled it; a timeout, or no
// IMU reading, returns true so the score still happens.
bool wait_steady() {
    if (!(current_pose().lift_cm >= kSteadyLiftCm)) {
        return true;
    }
    const std::uint32_t mine = generation;
    const std::uint32_t start = pros::millis();
    std::uint32_t calm_since = 0;
    while (generation == mine) {
        const std::uint32_t now = pros::millis();
        const pros::imu_gyro_s_t rate = imu.get_gyro_rate();
        const double tilt_rate = std::hypot(rate.x, rate.y);
        if (!std::isfinite(tilt_rate) || now - start >= kSteadyTimeoutMs) {
            return true;
        }
        if (tilt_rate < kSteadyDegPerS) {
            if (calm_since == 0) {
                calm_since = now == 0 ? 1 : now;
            }
            if (now - calm_since >= kSteadyHoldMs) {
                return true;
            }
        } else {
            calm_since = 0;
        }
        pros::delay(kPollMs);
    }
    return false;
}

// Same slack adjustment as the driver stages, toward straight up (180) on either side.
double slack_adjusted(double arm_deg) {
    if (arm_deg > 180.0) {
        return arm_deg - constants::kArmSlackAdjustmentDeg;
    }
    if (arm_deg < 180.0) {
        return arm_deg + constants::kArmSlackAdjustmentDeg;
    }
    return arm_deg;
}

// Off the driver stages, for an auton motion.
void start_auton_command() {
    ++command_id;
    current_stage = -1;
    carry_at_ms = 0;
    arm_pivot::set_slow_zone(false);
}

}

namespace {

// A held piece hangs below the claw: a swing to a pose whose lift is under the carry height (L1 1.25 cm, L3 0) would set
// it on the floor while the arm is still low in front. So with the claw closed and the arm under kFloorClearDeg, the
// lift holds (or goes up to) the carry height, and only comes down to the pose's lift once the arm has swung past it,
// while the arm carries on. At kFloorClearDeg the claw is already as high as it is at home with the lift at the carry
// height (claw height = pivot - 29 cm x cos(arm): 25 cm at 60 deg vs 15 cm at home), so lowering from there can't put
// the piece on the floor.
constexpr double kFloorClearDeg = 60.0;
constexpr std::uint32_t kFloorClearMaxMs = 2000;

bool held_low(double lift_cm) {
    return claw::is_closed() && lift_cm < constants::kAutonCarryLiftCm && current_pose().arm_deg < kFloorClearDeg;
}

// The lift for a swing that has just started (the arm already commanded): lift_cm, or the carry height until the arm
// clears kFloorClearDeg (see held_low). The lowering runs in its own task; a later lift/arm command cancels it.
void lift_for_swing(double lift_cm) {
    const double target = constants::extension_cm_to_motor_deg(lift_cm);
    if (!held_low(lift_cm)) {
        extension::set_target(target);
        return;
    }
    extension::set_target(constants::extension_cm_to_motor_deg(constants::kAutonCarryLiftCm));
    const std::uint32_t mine = command_id;
    pros::Task task([mine, target] {
        const std::uint32_t start = pros::millis();
        while (command_id == mine && current_pose().arm_deg < kFloorClearDeg && pros::millis() - start < kFloorClearMaxMs) {
            pros::delay(kPollMs);
        }
        if (command_id == mine) {
            extension::set_target(target);
        }
    });
}

}

bool wait_rocking_stopped() {
    return wait_steady();
}

void aim(Pose pose) {
    start_auton_command();
    arm_pivot::move_to(constants::arm_deg_to_motor_deg(slack_adjusted(pose.arm_deg)));
    lift_for_swing(pose.lift_cm);
}

void aim_via_slow(Pose pose, double via_arm_deg, double lift_fraction, std::uint32_t hang_ms, float final_speed_deg_s,
                  std::uint32_t timeout_ms) {
    constexpr double kViaArriveDeg = 5.0;
    constexpr double kLiftGoToleranceCm = 1.0; // the lift reads a little under 0 at the bottom (-0.2 in skills run 199)
    start_auton_command();
    const std::uint32_t mine = command_id;
    arm_pivot::move_to(constants::arm_deg_to_motor_deg(slack_adjusted(via_arm_deg)));
    lift_for_swing(pose.lift_cm);
    const double arm_target = constants::arm_deg_to_motor_deg(slack_adjusted(pose.arm_deg));
    const double lift_go_cm = lift_fraction * pose.lift_cm;
    pros::Task task([=] {
        const std::uint32_t start = pros::millis();
        while (command_id == mine && pros::millis() - start < timeout_ms) {
            const Pose now = current_pose();
            if (std::fabs(now.arm_deg - via_arm_deg) < kViaArriveDeg && now.lift_cm >= lift_go_cm - kLiftGoToleranceCm) {
                break;
            }
            pros::delay(kPollMs);
        }
        const std::uint32_t hang_start = pros::millis();
        while (command_id == mine && pros::millis() - hang_start < hang_ms) {
            pros::delay(kPollMs);
        }
        if (command_id == mine) {
            arm_pivot::move_steady(arm_target, final_speed_deg_s);
        }
    });
}

void aim_fast(Pose pose) {
    start_auton_command();
    arm_pivot::move_to(constants::arm_deg_to_motor_deg(slack_adjusted(pose.arm_deg)), true);
    lift_for_swing(pose.lift_cm);
}

void aim_steady(Pose pose, float max_speed_deg_s) {
    start_auton_command();
    arm_pivot::move_steady(constants::arm_deg_to_motor_deg(slack_adjusted(pose.arm_deg)), max_speed_deg_s);
    lift_for_swing(pose.lift_cm);
}

void aim_back_stop(double lift_cm, float max_speed_deg_s) {
    start_auton_command();
    arm_pivot::push_to_back_stop(max_speed_deg_s);
    lift_for_swing(lift_cm);
}

void aim_lift(Pose pose) {
    start_auton_command();
    pending_lift_cm = pose.lift_cm;
    // Holding a piece with the arm low: no lower than the carry height until swing_arm() swings it clear.
    const double lift_cm = held_low(pose.lift_cm) ? constants::kAutonCarryLiftCm : pose.lift_cm;
    extension::set_target(constants::extension_cm_to_motor_deg(lift_cm));
    pending_arm_motor_deg = constants::arm_deg_to_motor_deg(slack_adjusted(pose.arm_deg));
}

bool swing_arm(std::uint32_t timeout_ms) {
    ++command_id;
    arm_pivot::move_to(pending_arm_motor_deg);
    lift_for_swing(pending_lift_cm);
    return wait_for(settled, timeout_ms);
}

void aim_swing_first(Pose pose, std::function<bool()> clear, std::uint32_t timeout_ms) {
    start_auton_command();
    const std::uint32_t mine = command_id;
    const double lift_target = constants::extension_cm_to_motor_deg(pose.lift_cm);
    const double arm_target = constants::arm_deg_to_motor_deg(slack_adjusted(pose.arm_deg));
    if (!(extension::target() <= lift_target)) {
        extension::set_target(lift_target); // never up before the swing; down right away
    }

    pros::Task task([=] {
        // False only once another lift/arm command has taken over; a timeout just moves on to the next step.
        const auto wait = [mine, timeout_ms](const auto& done) {
            const std::uint32_t start = pros::millis();
            while (command_id == mine && !done() && pros::millis() - start < timeout_ms) {
                pros::delay(kPollMs);
            }
            return command_id == mine;
        };
        if (clear && !wait(clear)) {
            return;
        }
        arm_pivot::move_to(arm_target);
        if (!wait([] { return arm_pivot::is_settled(); })) {
            return;
        }
        extension::set_target(lift_target);
    });
}

bool settled() {
    return extension::is_settled() && arm_pivot::is_settled();
}

bool wait_settled(std::uint32_t timeout_ms) {
    return wait_for(settled, timeout_ms);
}

bool drop() {
    if (!wait_steady()) {
        return false;
    }
    claw::release();
    return pause(kGripMs);
}

void home_async() {
    go_to_stage(0);
}

void home_clear_async() {
    go_to_stage(0);
    extension::set_target(constants::extension_cm_to_motor_deg(constants::kAutonCarryLiftCm));
}

bool home() {
    home_async();
    return wait_for(settled, kHomeTimeoutMs);
}

bool pickup() {
    claw::grab();
    return pause(kGripMs);
}

void stop() {
    ++generation;
    ++command_id;
    carry_at_ms = 0;
    score = Score::Idle;
    release_at_home = false;
    score_held = false;
    current_stage = -1;
    lift_manual = false;
    extension::hold();
    arm_pivot::stop();
}

bool tuning_now() {
    return tuning();
}

Pose preset_now() {
    return preset_of(selected);
}

Pose preset_of(int level) {
    const constants::Setpoint& setpoint = tuned[std::clamp(level, 0, constants::kTopStage)];
    return {setpoint.lift_cm, setpoint.arm_deg};
}

Pose pose_now() {
    return current_pose();
}

double tip_now() {
    const Pose pose = current_pose();
    return constants::kPivotStartHeightCm + pose.lift_cm -
           constants::kArmLengthCm * std::cos(pose.arm_deg * kPi / 180.0);
}

int selected_stage_now() {
    return selected;
}

int goal_tier_now() {
    return goal_tier;
}

Pose target_now() {
    return {constants::extension_motor_deg_to_cm(extension::target()), constants::arm_motor_deg_to_deg(arm_pivot::target())};
}

int target_stage() {
    return current_stage;
}

}
