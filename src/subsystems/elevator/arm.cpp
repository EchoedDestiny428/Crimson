#include "subsystems/elevator/arm.hpp"
#include "config/elevator.hpp"
#include "control/smart_motor.hpp"
#include "devices.hpp"
#include "subsystems/elevator/lift.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace subsystems::elevator::arm {

namespace {

namespace cfg = config::elevator::arm;
using config::elevator::kArmHardstopDeg;
using config::elevator::kArmMaxDeg;

// After a home's push the motor lets go this long, so the arm springs back off the stop's damper before it holds.
constexpr std::uint32_t kHomeRelaxMs = 150;
// A model-based swing's slow finish is at most this much of it, for the short ones.
constexpr float kMaxFinishFraction = 0.6f;

enum class Home { Idle, Approach, Push, Relax };
enum class BackPush { Idle, Approach, Push };

std::atomic<float> swing_accel_now{static_cast<float>(cfg::kSwingAccelLiftDownDegPerS2)};
std::atomic<Home> home_state{Home::Idle};
std::atomic<BackPush> back_push{BackPush::Idle};
std::atomic<bool> fast_swing{false};
std::atomic<bool> model_swing{false};
std::atomic<float> swing_speed_override{0.0f};
std::atomic<const Trial*> trial_now{nullptr};
std::uint32_t push_start_ms = 0;
std::uint32_t window_start_ms = 0;
float window_pos = 0.0f;

/** Motor degrees for an arm angle: the motor is tared on the hard stop. */
double to_motor_deg(double arm_deg) {
    return (arm_deg - kArmHardstopDeg) * config::elevator::kArmMotorTurnsPerArmTurn;
}

/** Arm angle for a motor position in degrees. */
double to_arm_deg(double motor_deg) {
    return motor_deg / config::elevator::kArmMotorTurnsPerArmTurn + kArmHardstopDeg;
}

/** A motor target clamped between the hard stop and the back soft limit. */
float clamped_target(double arm_deg) {
    return static_cast<float>(
        std::clamp(to_motor_deg(arm_deg), to_motor_deg(kArmHardstopDeg), to_motor_deg(kArmMaxDeg)));
}

/**
 * Last say on every output: anything driving toward the back limit within its slow range (shorter on a fast swing),
 * or toward the front hard stop within cfg::kLimitSlowRangeDeg, is capped at cfg::kLimitSlowPower; below
 * cfg::kFrontSlowBelowDeg, anything driving toward the front is capped at cfg::kFrontSlowPower. A model-based swing's
 * cap toward the back is cfg::kSwingLimitPower.
 */
float limit_filter(float motor_deg, float output) {
    const double arm_deg = to_arm_deg(motor_deg);
    const double back_range = fast_swing.load() ? cfg::kFastLimitSlowRangeDeg : cfg::kLimitSlowRangeDeg;
    if (output > 0.0f && arm_deg >= kArmMaxDeg - back_range) {
        return std::min(output, model_swing.load() ? cfg::kSwingLimitPower : cfg::kLimitSlowPower);
    }
    if (output < 0.0f && arm_deg <= kArmHardstopDeg + cfg::kLimitSlowRangeDeg) {
        return std::max(output, -cfg::kLimitSlowPower);
    }
    if (output < 0.0f && arm_deg <= cfg::kFrontSlowBelowDeg) {
        return std::max(output, -cfg::kFrontSlowPower);
    }
    return output;
}

/** Power that holds the arm still at a motor position, against gravity and the bands (cfg::kLoadOpen, kLoadPin). */
float load_power(float motor_deg) {
    const auto& table = claw_piston.is_extended() ? cfg::kLoadPin : cfg::kLoadOpen;
    const double last = static_cast<double>(table.size() - 1);
    const double at = std::clamp((to_arm_deg(motor_deg) - cfg::kLoadFromDeg) / cfg::kLoadStepDeg, 0.0, last);
    const auto below = static_cast<std::size_t>(std::min(at, last - 1.0));
    const float part = static_cast<float>(at - static_cast<double>(below));
    return table[below] + part * (table[below + 1] - table[below]);
}

constexpr control::SmartMotor::Feedforward kSwingModel{.load = load_power,
                                                       .kv = cfg::kSwingFfKV,
                                                       .ka = cfg::kSwingFfKA,
                                                       .friction = cfg::kSwingFfFriction,
                                                       .kp = cfg::kSwingFfKP,
                                                       .kd = cfg::kSwingFfKD,
                                                       .ki = cfg::kSwingFfKI,
                                                       .max_trim = cfg::kSwingFfMaxTrim,
                                                       .trim_below = cfg::kSwingFfTrimBelowDegPerS,
                                                       .trim_fade = cfg::kSwingFfTrimFade};

control::SmartMotor motor(arm_motor,
                          {.kp = cfg::kP,
                           .kd = cfg::kD,
                           .settle_range = cfg::kSettleRangeDeg,
                           .settle_time_ms = cfg::kSettleTimeMs,
                           .hold_range = cfg::kHoldRangeDeg,
                           .hold_time_ms = cfg::kHoldTimeMs,
                           .min_power = cfg::kMinPower,
                           .degrees_per_count = cfg::kDegreesPerCount},
                          limit_filter);

/** Swing acceleration for a lift height: inversely proportional to the pivot's height, within its limits. */
double swing_accel_for(double lift_cm) {
    const double pivot_cm = config::elevator::kPivotHeightCm + std::max(0.0, lift_cm);
    return std::clamp(cfg::kSwingAccelLiftDownDegPerS2 * config::elevator::kPivotHeightCm / pivot_cm,
                      cfg::kSwingAccelMinDegPerS2, cfg::kSwingAccelLiftDownDegPerS2);
}

/**
 * Sets the swing profile for the lift's height now (the higher of where it is and where it is going) and the move in
 * progress: a fast swing's top speed, an override speed, and no ahead brake while homing (gravity carries the arm down
 * the front ahead of its setpoint, and the brake only slowed the home). A trial (set_trial) changes
 * everything but homes.
 */
void update_profile() {
    const double lift_cm = std::max(lift::height_cm(), lift::target_cm());
    const Trial* const trying = home_state.load() == Home::Idle ? trial_now.load() : nullptr;
    const double usual = std::isfinite(lift_cm) ? swing_accel_for(lift_cm) : cfg::kSwingAccelMinDegPerS2;
    const double accel = trying != nullptr ? usual * trying->accel_scale : usual;
    swing_accel_now = static_cast<float>(accel);
    const float brake = home_state.load() == Home::Idle ? cfg::kSwingAheadBrake : 0.0f;
    const float speed_override = swing_speed_override.load();
    const float top_speed = speed_override > 0.0f
                                ? speed_override
                                : (fast_swing.load() ? cfg::kFastSwingSpeedDegPerS : cfg::kSwingMaxSpeedDegPerS);
    motor.set_profile(static_cast<float>(accel), top_speed, cfg::kSwingKV, cfg::kSwingMaxLagDeg,
                      cfg::kSwingAheadFadeDeg, brake);
}

/**
 * The home's push onto the front hard stop: once the arm is within cfg::kHomeHandoffDeg of the home angle, push down
 * until it stalls (or times out), re-zeroing the encoder on the hard stop if it stalled near it, or anywhere past it:
 * the arm can't really be past the stop, so its zero was wrong. Then the motor lets go for kHomeRelaxMs and holds where
 * the arm comes to rest, so it doesn't keep pushing forward into the damper.
 */
void update_home(float pos, std::uint32_t now) {
    const Home state = home_state.load();
    if (state == Home::Approach && std::isfinite(pos) && pos - motor.target() < cfg::kHomeHandoffDeg) {
        Home expected = Home::Approach;
        if (home_state.compare_exchange_strong(expected, Home::Push)) {
            motor.set_manual(cfg::kHomePushPower);
            push_start_ms = window_start_ms = now;
            window_pos = pos;
        }
    } else if (state == Home::Push && std::isfinite(pos) && now - window_start_ms >= cfg::kHomeStallWindowMs) {
        const bool stalled = std::fabs(pos - window_pos) < cfg::kHomeStallDeg;
        if (stalled || now - push_start_ms >= cfg::kHomePushTimeoutMs) {
            Home expected = Home::Push;
            if (home_state.compare_exchange_strong(expected, Home::Relax)) {
                const double hardstop = to_motor_deg(kArmHardstopDeg);
                if (stalled && pos - hardstop < cfg::kRezeroWindowDeg) {
                    motor.set_position(static_cast<float>(hardstop));
                }
                motor.set_manual(0);
                push_start_ms = now;
            }
        }
        window_start_ms = now;
        window_pos = pos;
    } else if (state == Home::Relax && now - push_start_ms >= kHomeRelaxMs) {
        Home expected = Home::Relax;
        if (home_state.compare_exchange_strong(expected, Home::Idle)) {
            motor.hold_current();
        }
    }
}

/** The back push: once within cfg::kBackPushHandoffDeg of the back limit, a steady push into the stop. */
void update_back_push(float pos) {
    if (back_push.load() == BackPush::Approach && std::isfinite(pos) &&
        motor.target() - pos < cfg::kBackPushHandoffDeg) {
        BackPush expected = BackPush::Approach;
        if (back_push.compare_exchange_strong(expected, BackPush::Push)) {
            motor.set_manual(cfg::kBackPushPower);
        }
    }
}

/** Turns the model-based swing (kSwingModel, slowing by at most `decel`) on or off for the next move. */
void use_model(bool on, float decel) {
    model_swing = on;
    motor.set_feedforward(on ? &kSwingModel : nullptr);
    motor.set_profile_deceleration(on ? decel : 0.0f);
}

/** Ends any home, back push or speed override, so a new command starts clean. */
void clear_modes() {
    swing_speed_override = 0.0f;
    home_state = Home::Idle;
    back_push = BackPush::Idle;
}

}

/** Coasts (it starts disabled) and zeroes the encoder on the hard stop, where the arm rests at power-on. */
void init() {
    arm_motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    motor.reset();
    update_profile();
}

/** One control step; the elevator task calls it. */
void tick() {
    update_profile();
    const float pos = motor.position();
    const std::uint32_t now = pros::millis();
    update_home(pos, now);
    update_back_push(pos);
    motor.tick();
}

/**
 * Brake mode: coast while disabled, BRAKE (not HOLD: the PID holds the angle, the user 2026-12-16) in auton and driver
 * control. Turning hold on also retargets the PID to where the arm is now, so a coasted arm isn't yanked back on
 * enable.
 */
void set_hold(bool hold) {
    clear_modes();
    arm_motor.set_brake_mode_all(hold ? pros::E_MOTOR_BRAKE_BRAKE : pros::E_MOTOR_BRAKE_COAST);
    if (hold) {
        motor.hold_current();
    }
}

/** Holds where the arm is now. */
void stop() {
    clear_modes();
    motor.hold_current();
}

/**
 * Swings to `deg`. Normal swings are model-based (kSwingModel), their last cfg::kSwingFinishDeg slow; fast swings (the
 * preload) are the plain PID at cfg::kFastSwingSpeedDegPerS with a shorter finish. slow_finish caps a plain swing's
 * last cfg::kSlowRangeDeg at cfg::kSlowPower. The arm test's trial (set_trial) changes normal swings.
 */
void move_to(double deg, Swing swing, bool slow_finish) {
    clear_modes();
    const bool fast = swing == Swing::Fast;
    fast_swing = fast;
    motor.set_slow_zone(slow_finish ? cfg::kSlowRangeDeg : 0.0f, cfg::kSlowPower);
    const Trial* const trying = trial_now.load();
    const bool model = !fast && (trying == nullptr || !trying->old_control);
    use_model(model, trying != nullptr ? trying->decel_deg_per_s2 : cfg::kSwingDecelDegPerS2);
    if (fast) {
        motor.set_profile_finish(cfg::kFastFinishFraction, cfg::kFastFinishSpeedDegPerS);
    } else if (!model) {
        motor.set_profile_finish(cfg::kOutFinishFraction, cfg::kOutFinishSpeedDegPerS);
    } else {
        const float finish = trying != nullptr ? trying->finish_deg : cfg::kSwingFinishDeg;
        const float speed = trying != nullptr ? trying->finish_speed_deg_per_s : cfg::kSwingFinishSpeedDegPerS;
        const float span = std::fabs(clamped_target(deg) - motor.position());
        motor.set_profile_finish(span > finish / kMaxFinishFraction ? finish / span : kMaxFinishFraction, speed);
    }
    update_profile();
    motor.set_target(clamped_target(deg));
}

/** A fast swing to `deg` as one steady swing at max_speed_deg_s, with no slow finish; 0 keeps the fast swing's own. */
void move_steady(double deg, float max_speed_deg_s) {
    move_to(deg, Swing::Fast);
    if (max_speed_deg_s > 0.0f) {
        swing_speed_override = max_speed_deg_s;
        motor.set_profile_finish(0.0f, 0.0f);
        update_profile();
    }
}

/**
 * A steady swing to the back soft limit, where the arm meets a hard stop, then a push into the stop, held until the
 * next arm command so it can't bounce back off it. Only with a light claw: with a cup-pin the claw hits something
 * there.
 */
void push_to_back_stop(float max_speed_deg_s) {
    move_steady(kArmMaxDeg, max_speed_deg_s);
    back_push = BackPush::Approach;
}

/** A normal swing onto the back hard stop, reaching it slowly, then push_to_back_stop()'s steady push into it. */
void land_on_back_stop() {
    move_to(kArmMaxDeg);
    back_push = BackPush::Approach;
}

/** Swings to `deg` near full speed (the home finish, no brake, no slow zone), then pushes onto the front hard stop. */
void home(double deg) {
    swing_speed_override = 0.0f;
    fast_swing = false;
    back_push = BackPush::Idle;
    use_model(false, 0.0f);
    motor.set_slow_zone(0.0f, cfg::kSlowPower);
    motor.set_profile_finish(cfg::kHomeFinishFraction, cfg::kHomeFinishSpeedDegPerS);
    motor.set_target(clamped_target(deg));
    home_state = Home::Approach;
}

/** The swing settings every normal swing out uses from here (the arm test's), or nullptr for the tuned ones. */
void set_trial(const Trial* trial) {
    trial_now = trial;
}

/** The arm test's swing settings in use, or nullptr. */
const Trial* trial() {
    return trial_now;
}

/** Whether a home is still on its way to, or pushing onto, the hard stop. */
bool homing() {
    return home_state != Home::Idle;
}

/** Whether a back push has reached the stop and is pressing into it. */
bool on_back_stop() {
    return back_push == BackPush::Push;
}

/** Settled on its target and not mid-home, or pressing on the back stop. */
bool is_settled() {
    return back_push == BackPush::Push || (home_state == Home::Idle && motor.is_settled());
}

/** Arm angle now. */
double angle_deg() {
    return to_arm_deg(motor.position());
}

/** Arm target angle. */
double target_deg() {
    return to_arm_deg(motor.target());
}

/** How hard swings may speed up and slow down right now (deg/s^2). */
double swing_accel() {
    return swing_accel_now;
}

}
