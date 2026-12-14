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

enum class Home { Idle, Approach, Push };
enum class BackPush { Idle, Approach, Push };

std::atomic<float> swing_accel_now{static_cast<float>(cfg::kSwingAccelLiftDownDegPerS2)};
std::atomic<Home> home_state{Home::Idle};
std::atomic<BackPush> back_push{BackPush::Idle};
std::atomic<bool> resting{false};
std::atomic<bool> fast_swing{false};
std::atomic<float> swing_speed_override{0.0f};
std::atomic<bool> paced{false};
std::atomic<float> paced_target_deg{0.0f};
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
 * cfg::kFrontSlowBelowDeg, anything driving toward the front is capped at cfg::kFrontSlowPower. Not while resting on
 * the front stop after a home or zero.
 */
float limit_filter(float motor_deg, float output) {
    if (resting.load()) {
        return output; // pressed onto the front stop at cfg::kHomeRestPower, uncapped
    }
    const double arm_deg = to_arm_deg(motor_deg);
    const double back_range = fast_swing.load() ? cfg::kFastLimitSlowRangeDeg : cfg::kLimitSlowRangeDeg;
    if (output > 0.0f && arm_deg >= kArmMaxDeg - back_range) {
        return std::min(output, cfg::kLimitSlowPower);
    }
    if (output < 0.0f && arm_deg <= kArmHardstopDeg + cfg::kLimitSlowRangeDeg) {
        return std::max(output, -cfg::kLimitSlowPower);
    }
    if (output < 0.0f && arm_deg <= cfg::kFrontSlowBelowDeg) {
        return std::max(output, -cfg::kFrontSlowPower);
    }
    return output;
}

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
 * the front ahead of its setpoint, and the brake only slowed the home).
 */
void update_profile() {
    const double lift_cm = std::max(lift::height_cm(), lift::target_cm());
    const double accel = std::isfinite(lift_cm) ? swing_accel_for(lift_cm) : cfg::kSwingAccelMinDegPerS2;
    swing_accel_now = static_cast<float>(accel);
    const float brake = home_state.load() == Home::Idle ? cfg::kSwingAheadBrake : 0.0f;
    const float speed_override = swing_speed_override.load();
    const float top_speed = speed_override > 0.0f
                                ? speed_override
                                : (fast_swing.load() ? cfg::kFastSwingSpeedDegPerS : cfg::kSwingMaxSpeedDegPerS);
    motor.set_profile(static_cast<float>(accel), top_speed, cfg::kSwingKV, cfg::kSwingMaxLagDeg,
                      cfg::kSwingAheadFadeDeg, brake);
}

/** Presses the arm down onto the front hard stop at cfg::kHomeRestPower until the next arm command. */
void rest_on_hard_stop() {
    motor.set_manual(cfg::kHomeRestPower);
    resting = true;
}

/**
 * The home's push onto the front hard stop: once the arm is within cfg::kHomeHandoffDeg of the home angle, push down
 * until it stalls (or times out), then keep it pressed down, re-zeroing the encoder on the hard stop if it stalled near
 * it.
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
            if (home_state.compare_exchange_strong(expected, Home::Idle)) {
                const double hardstop = to_motor_deg(kArmHardstopDeg);
                if (stalled && std::fabs(pos - hardstop) < cfg::kRezeroWindowDeg) {
                    motor.set_position(static_cast<float>(hardstop));
                }
                rest_on_hard_stop();
            }
        }
        window_start_ms = now;
        window_pos = pos;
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

/** Ends any home, rest on the hard stop, back push or speed override, so a new command starts clean. */
void clear_modes() {
    swing_speed_override = 0.0f;
    paced = false;
    home_state = Home::Idle;
    back_push = BackPush::Idle;
    resting = false;
}

/**
 * A paced swing's speed cap at `arm_deg` heading for `target_deg`: climbing toward vertical, cfg::kPaceFastDegPerS
 * beyond cfg::kPaceFastBeyondDeg of it and cfg::kPaceClimbDegPerS closer; within cfg::kPaceHandoffDeg of it, or moving
 * away from it, cfg::kPaceOverDegPerS.
 */
float pace_speed(double arm_deg, double target_deg) {
    const double from = arm_deg - cfg::kPaceVerticalDeg;
    const bool toward_vertical = from * (target_deg - arm_deg) < 0.0;
    if (!toward_vertical || std::fabs(from) < cfg::kPaceHandoffDeg) {
        return cfg::kPaceOverDegPerS;
    }
    return std::fabs(from) > cfg::kPaceFastBeyondDeg ? cfg::kPaceFastDegPerS : cfg::kPaceClimbDegPerS;
}

}

/** Holds (HOLD brake) from power-on and zeroes the encoder on the hard stop, where the arm rests. disable() coasts. */
void init() {
    arm_motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motor.reset();
    update_profile();
}

/** One control step; the elevator task calls it. */
void tick() {
    const float pos = motor.position();
    if (paced && std::isfinite(pos)) {
        swing_speed_override = pace_speed(to_arm_deg(pos), paced_target_deg);
    }
    update_profile();
    const std::uint32_t now = pros::millis();
    update_home(pos, now);
    update_back_push(pos);
    motor.tick();
}

/**
 * Brake mode: coast while disabled, hold in auton and driver control. Turning hold on also retargets the PID to where
 * the arm is now, so a coasted arm isn't yanked back on enable.
 */
void set_hold(bool hold) {
    clear_modes();
    arm_motor.set_brake_mode_all(hold ? pros::E_MOTOR_BRAKE_HOLD : pros::E_MOTOR_BRAKE_COAST);
    if (hold) {
        motor.hold_current();
    }
}

/** Holds where the arm is now. */
void stop() {
    clear_modes();
    motor.hold_current();
}

/** Open-loop power (-127..127) until the next move or stop(); limit_filter still slows it near either stop. */
void set_manual(int power) {
    clear_modes();
    motor.set_manual(power);
}

/** Declares the arm to be at `deg` now (re-zeroing its encoder), and holds there. */
void set_angle_deg(double deg) {
    clear_modes();
    motor.set_position(static_cast<float>(to_motor_deg(deg)));
}

/**
 * Swings to `deg`. Normal swings run their last cfg::kOutFinishFraction slowly; fast swings (the preload) run at
 * cfg::kFastSwingSpeedDegPerS with a shorter finish. slow_finish (L1) caps the last cfg::kSlowRangeDeg at
 * cfg::kSlowPower.
 */
void move_to(double deg, Swing swing, bool slow_finish) {
    clear_modes();
    const bool fast = swing == Swing::Fast;
    fast_swing = fast;
    motor.set_slow_zone(slow_finish ? cfg::kSlowRangeDeg : 0.0f, cfg::kSlowPower);
    if (fast) {
        motor.set_profile_finish(cfg::kFastFinishFraction, cfg::kFastFinishSpeedDegPerS);
    } else {
        motor.set_profile_finish(cfg::kOutFinishFraction, cfg::kOutFinishSpeedDegPerS);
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

/** A paced swing to `deg`: aimed straight there, its speed cap following where the arm is (pace_speed()). */
void move_paced(double deg) {
    move_steady(deg, pace_speed(angle_deg(), deg));
    paced_target_deg = static_cast<float>(deg);
    paced = true;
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

/** Swings to `deg` near full speed (the home finish, no brake, no slow zone), then pushes onto the front hard stop. */
void home(double deg) {
    swing_speed_override = 0.0f;
    fast_swing = false;
    back_push = BackPush::Idle;
    resting = false;
    motor.set_slow_zone(0.0f, cfg::kSlowPower);
    motor.set_profile_finish(cfg::kHomeFinishFraction, cfg::kHomeFinishSpeedDegPerS);
    motor.set_target(clamped_target(deg));
    home_state = Home::Approach;
}

/**
 * Zeroes the arm, blocking for up to cfg::kHomePushTimeoutMs: pushed down at cfg::kHomePushPower until it moves less
 * than cfg::kHomeStallDeg over cfg::kHomeStallWindowMs, it reads the hard stop there, and stays pressed down onto it.
 * While the robot is disabled the arm can't move, so this zeroes it where it rests.
 */
void zero() {
    clear_modes();
    motor.set_manual(cfg::kHomePushPower);
    const std::uint32_t start_ms = pros::millis();
    std::uint32_t stall_ms = start_ms;
    float stall_pos = motor.position();
    while (pros::millis() - start_ms < cfg::kHomePushTimeoutMs) {
        pros::delay(10);
        if (pros::millis() - stall_ms < cfg::kHomeStallWindowMs) {
            continue;
        }
        const float pos = motor.position();
        if (std::fabs(pos - stall_pos) < cfg::kHomeStallDeg) {
            break;
        }
        stall_pos = pos;
        stall_ms = pros::millis();
    }
    motor.set_position(static_cast<float>(to_motor_deg(kArmHardstopDeg)));
    rest_on_hard_stop();
}

/** The arm's minimum push toward its target (cfg::kMinPower by default); negative puts the default back. */
void set_min_power(float power) {
    motor.set_min_power(power);
}

/** The SmartMotor's active hold with the arm's gains (cfg::kHold*), or off. */
void set_active_hold(bool on) {
    if (on) {
        motor.set_active_hold(cfg::kHoldNearRangeDeg, cfg::kHoldNearKp, cfg::kHoldNearKd, cfg::kHoldGravityPower,
                              static_cast<float>(config::elevator::kArmAtHardstopDeg - config::elevator::kArmHardstopDeg));
    } else {
        motor.set_active_hold(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}

/** Whether a home is still on its way to, or pushing onto, the hard stop. */
bool homing() {
    return home_state != Home::Idle;
}

/** Whether a back push has reached the stop and is pressing into it. */
bool on_back_stop() {
    return back_push == BackPush::Push;
}

/** Settled on its target and not mid-home, or pressing on either stop. */
bool is_settled() {
    return back_push == BackPush::Push || resting || (home_state == Home::Idle && motor.is_settled());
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
