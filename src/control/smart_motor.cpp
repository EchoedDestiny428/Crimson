#include "control/smart_motor.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>

namespace control {

namespace {

constexpr float kMaxPower = 127.0f;
constexpr float kInvalid = std::numeric_limits<float>::quiet_NaN();
constexpr float kTickS = static_cast<float>(SmartMotor::kTickMs) / 1000.0f;

}

/** Stores the motors and settings; nothing moves until reset() and the first tick(). */
SmartMotor::SmartMotor(pros::MotorGroup& motors, const Config& config, OutputFilter filter)
    : motors_(motors),
      config_(config),
      filter_(filter),
      pid_(config.kp, config.ki, config.kd) {}

/** Zeroes the position where the motors are now and holds there. */
void SmartMotor::reset() {
    set_position(0.0f);
}

/** Tares the motors so they read `position` from here, then holds there. */
void SmartMotor::set_position(float position) {
    manual_power_ = 0;
    manual_ = true;
    motors_.tare_position_all();
    skipped_ = false;
    if (config_.degrees_per_count > 0.0f) {
        raw_zero_ = average_raw_counts();
    }
    encoder_offset_ = position;
    set_target(position);
}

/** The motors' average position (the lowest one's after a chain skip, Config::skip_apart), NaN if none reads. */
float SmartMotor::position() const {
    if (config_.degrees_per_count > 0.0f) {
        const float raw = average_raw_counts();
        return std::isfinite(raw) ? (raw - raw_zero_) * config_.degrees_per_count + encoder_offset_ : kInvalid;
    }
    float sum = 0.0f;
    float lowest = std::numeric_limits<float>::max();
    int count = 0;
    for (const double position : motors_.get_position_all()) {
        if (std::isfinite(position)) {
            sum += static_cast<float>(position);
            lowest = std::min(lowest, static_cast<float>(position));
            ++count;
        }
    }
    if (count == 0) {
        return kInvalid;
    }
    return (skipped_ ? lowest : sum / static_cast<float>(count)) + encoder_offset_;
}

/** The position the PID is driving to. */
float SmartMotor::target() const {
    return target_;
}

/**
 * Whether the motor is within settle_range of its target now, or the PID has braked on this target (it also brakes
 * inside the wider hold_range, which the distance alone would never call settled). Never while under manual power.
 */
bool SmartMotor::is_settled() const {
    if (manual_) {
        return false;
    }
    const float goal = target_;
    return braked_at_.load() == goal || std::fabs(goal - position()) < config_.settle_range;
}

/** Drives to `target` from the next tick; a non-finite target is ignored. */
void SmartMotor::set_target(float target) {
    if (!std::isfinite(target)) {
        return;
    }
    target_ = target;
    target_changed_ = true;
    manual_ = false;
}

/** Open-loop power (-127..127) until the next set_target(), still through the output filter. */
void SmartMotor::set_manual(int power) {
    manual_power_ = power;
    manual_ = true;
    braked_at_ = kInvalid;
}

/** Holds where the motor is now (or, if it can't read, keeps the old target). */
void SmartMotor::hold_current() {
    const float now = position();
    if (std::isfinite(now)) {
        set_target(now);
    } else {
        manual_ = false;
    }
}

/** Once a move is within `range` of its target, caps its output at `power` either way. Range 0 turns it off. */
void SmartMotor::set_slow_zone(float range, float power) {
    slow_zone_range_ = std::max(0.0f, range);
    slow_zone_power_ = std::clamp(power, 0.0f, kMaxPower);
}

/**
 * Eases into and out of every move: the PID chases a setpoint that speeds up and slows down by at most
 * max_acceleration (units / s^2), up to max_velocity (0: no cap), plus kv times the setpoint's speed so it doesn't fall
 * behind. The setpoint never gets more than max_lag (0: no limit) ahead of the motor. Settling and the minimum power
 * wait for the setpoint to reach the target. ahead_fade fades the kv push out as the motor gets that far ahead of the
 * setpoint; ahead_brake pushes back per unit / s the motor is faster than the setpoint while ahead of it.
 * max_acceleration 0 turns the profile off.
 */
void SmartMotor::set_profile(float max_acceleration, float max_velocity, float kv, float max_lag, float ahead_fade,
                             float ahead_brake) {
    profile_max_velocity_ = std::max(0.0f, max_velocity);
    profile_kv_ = kv;
    profile_max_lag_ = std::max(0.0f, max_lag);
    profile_ahead_fade_ = std::max(0.0f, ahead_fade);
    profile_ahead_brake_ = std::max(0.0f, ahead_brake);
    profile_acceleration_ = std::max(0.0f, max_acceleration);
}

/** With a profile: the last `fraction` (0..1) of every move runs at most `velocity`. Fraction 0 turns it off. */
void SmartMotor::set_profile_finish(float fraction, float velocity) {
    profile_finish_velocity_ = std::max(0.0f, velocity);
    profile_finish_fraction_ = std::clamp(fraction, 0.0f, 1.0f);
}

/** With a profile: slows down by at most this (units / s^2) instead of the acceleration. 0: the same as it. */
void SmartMotor::set_profile_deceleration(float max_deceleration) {
    profile_deceleration_ = std::max(0.0f, max_deceleration);
}

/** Model-based control for profiled moves from here (it must outlive them), or nullptr for the plain PID. */
void SmartMotor::set_feedforward(const Feedforward* feedforward) {
    feedforward_ = feedforward;
}

/** The motors' average raw encoder count, NaN if none reads. */
float SmartMotor::average_raw_counts() const {
    std::uint32_t timestamp = 0;
    double sum = 0.0;
    int count = 0;
    for (const std::int32_t raw : motors_.get_raw_position_all(&timestamp)) {
        if (raw != PROS_ERR) {
            sum += raw;
            ++count;
        }
    }
    return count > 0 ? static_cast<float>(sum / count) : kInvalid;
}

/** Notes a chain skip once the motors read more than skip_apart apart, until they are within skip_clear again. */
void SmartMotor::watch_for_skip() {
    if (config_.skip_apart <= 0.0f) {
        return;
    }
    float lowest = std::numeric_limits<float>::max();
    float highest = std::numeric_limits<float>::lowest();
    int count = 0;
    for (const double position : motors_.get_position_all()) {
        if (std::isfinite(position)) {
            lowest = std::min(lowest, static_cast<float>(position));
            highest = std::max(highest, static_cast<float>(position));
            ++count;
        }
    }
    const float apart = count > 1 ? highest - lowest : 0.0f;
    skipped_ = apart > (skipped_ ? config_.skip_clear : config_.skip_apart);
}

/** One control step: manual power through the filter, or the PID toward the target. */
void SmartMotor::tick() {
    watch_for_skip();
    const float goal = target_;
    const float now = position();
    const bool new_target = target_changed_.exchange(false);
    if (manual_) {
        stopped_ = false;
        profile_active_ = false;
        last_pid_position_valid_ = false;
        last_error_valid_ = false;
        float output = std::clamp(static_cast<float>(manual_power_.load()), -kMaxPower, kMaxPower);
        if (filter_ != nullptr) {
            output = filter_(now, output);
        }
        motors_.move(static_cast<std::int32_t>(output));
        return;
    }
    run_pid(goal, now, new_target);
}

/**
 * Moves the profile's setpoint one tick toward the goal: speeding up by at most the acceleration, slowing down by at
 * most the deceleration,
 * never faster than it can still stop at the goal (or slow to the finish speed before the finish stretch), and never
 * faster than the maximum velocity. It may brake harder than the limit, just enough to still stop at the goal, because
 * set_profile can lower the limit mid-move (the arm's follows the lift height).
 */
void SmartMotor::advance_profile(float goal, float position) {
    const float acceleration = profile_acceleration_;
    const float slowing = profile_deceleration_;
    const float deceleration = slowing > 0.0f ? std::min(slowing, acceleration) : acceleration;
    const float remaining = goal - profile_position_;
    const float direction = remaining >= 0.0f ? 1.0f : -1.0f;
    const float toward = profile_velocity_ * direction;
    float wanted = std::sqrt(2.0f * deceleration * std::fabs(remaining));
    const float cap = profile_max_velocity_;
    if (cap > 0.0f) {
        wanted = std::min(wanted, cap);
    }
    const float finish_fraction = profile_finish_fraction_;
    const float finish_velocity = profile_finish_velocity_;
    if (finish_fraction > 0.0f && finish_velocity > 0.0f) {
        const float beyond = std::fabs(remaining) - finish_fraction * profile_span_;
        wanted = std::min(wanted, beyond <= 0.0f
                                      ? finish_velocity
                                      : std::sqrt(finish_velocity * finish_velocity + 2.0f * deceleration * beyond));
    }
    float brake = deceleration;
    if (toward > 0.0f && std::fabs(remaining) > 0.0f) {
        brake = std::max(brake, toward * toward / (2.0f * std::fabs(remaining)));
    }
    const float next = toward + std::clamp(wanted - toward, -brake * kTickS, acceleration * kTickS);
    if (next >= 0.0f && next * kTickS >= std::fabs(remaining)) {
        profile_acceleration_now_ = -profile_velocity_ / kTickS;
        profile_position_ = goal;
        profile_velocity_ = 0.0f;
    } else {
        profile_acceleration_now_ = (next * direction - profile_velocity_) / kTickS;
        profile_position_ += next * kTickS * direction;
        profile_velocity_ = next * direction;
    }
    const float lag = profile_max_lag_;
    if (lag > 0.0f) {
        profile_position_ = std::clamp(profile_position_, position - lag, position + lag);
    }
}

/**
 * Model-based output toward the profile's setpoint: the power that holds the load here, plus what the setpoint's speed,
 * acceleration and friction need, plus a PD on the error, plus a trim that builds up once the setpoint has arrived and
 * the motor has all but stopped, and makes up what the model gets wrong. The trim fades once it is what pushes the motor
 * away from the target.
 */
float SmartMotor::feedforward_output(const Feedforward& model, float position, float speed, float error,
                                     bool arrived) {
    const float change = last_error_valid_ ? error - last_error_ : 0.0f;
    last_error_ = error;
    last_error_valid_ = true;
    if (arrived && std::fabs(error) > config_.settle_range && std::fabs(speed) < model.trim_below) {
        trim_ = std::clamp(trim_ + model.ki * error, -model.max_trim, model.max_trim);
    } else if (arrived && trim_ * error < 0.0f) {
        trim_ *= 1.0f - model.trim_fade;
    }
    const float moving = profile_velocity_ > 0.0f ? 1.0f : profile_velocity_ < 0.0f ? -1.0f : 0.0f;
    const float load = model.load != nullptr ? model.load(position) : 0.0f;
    return load + model.kv * profile_velocity_ + model.ka * profile_acceleration_now_ + model.friction * moving +
           model.kp * error + model.kd * change + trim_;
}

/**
 * One PID step. With a profile the PID chases the eased setpoint; a move that starts from rest starts the setpoint
 * where the motor is, and a new target mid-move carries on from the setpoint. Inside settle_range for settle_time_ms,
 * or inside hold_range for hold_time_ms, it brakes (once the setpoint has reached the goal); with stop_after_hold the
 * second brake stays on until the next command. Otherwise the output is the PID plus the profile's speed push (faded
 * while ahead of the setpoint), plus the nudge that finishes a move friction would stop short (Config::nudge_gain),
 * raised to min_power toward the target outside settle_range, capped by the slow zone, the reverse cap and the filter,
 * and then the ahead brake, which is added after the filter so a cap toward a limit can't swallow it. With a
 * feedforward (set_feedforward), its output is used instead of all that, only through the filter, and it keeps holding
 * the load instead of braking once settled.
 */
void SmartMotor::run_pid(float goal, float position, bool new_target) {
    if (new_target) {
        pid_.reset();
        trim_ = 0.0f;
        in_range_since_ = 0;
        hold_in_range_since_ = 0;
        stopped_ = false;
    }
    if (stopped_) {
        motors_.brake();
        return;
    }
    if (!std::isfinite(goal - position)) {
        pid_.reset();
        profile_active_ = false;
        last_pid_position_valid_ = false;
        last_error_valid_ = false;
        braked_at_ = kInvalid;
        motors_.brake();
        return;
    }
    const bool have_speed = last_pid_position_valid_;
    const float measured_speed =
        have_speed ? (position - last_pid_position_) * 1000.0f / static_cast<float>(kTickMs) : 0.0f;
    last_pid_position_ = position;
    last_pid_position_valid_ = true;

    float setpoint = goal;
    float setpoint_velocity = 0.0f;
    if (profile_acceleration_ > 0.0f) {
        if (!profile_active_ || (new_target && profile_velocity_ == 0.0f)) {
            profile_position_ = position;
            profile_velocity_ = 0.0f;
        }
        if (new_target || !profile_active_) {
            profile_span_ = std::fabs(goal - profile_position_);
        }
        profile_active_ = true;
        advance_profile(goal, position);
        setpoint = profile_position_;
        setpoint_velocity = profile_velocity_;
    } else {
        profile_active_ = false;
    }
    const bool arrived = setpoint == goal && setpoint_velocity == 0.0f;
    const float error = setpoint - position;

    const std::uint32_t now = pros::millis();
    const std::uint32_t stamp = now == 0 ? 1 : now;
    bool settled = false;
    if (arrived && std::fabs(error) < config_.settle_range) {
        if (in_range_since_ == 0) {
            in_range_since_ = stamp;
        }
        settled = now - in_range_since_ >= config_.settle_time_ms;
    } else {
        in_range_since_ = 0;
    }
    if (arrived && config_.hold_range > 0.0f && std::fabs(error) < config_.hold_range) {
        if (hold_in_range_since_ == 0) {
            hold_in_range_since_ = stamp;
        }
        const bool held = now - hold_in_range_since_ >= config_.hold_time_ms;
        settled = settled || held;
        stopped_ = held && config_.stop_after_hold;
    } else {
        hold_in_range_since_ = 0;
    }
    const Feedforward* const model = feedforward_;
    if (model != nullptr && profile_active_) {
        braked_at_ = settled ? goal : kInvalid;
        const float wanted =
            std::clamp(feedforward_output(*model, position, measured_speed, error, arrived), -kMaxPower, kMaxPower);
        motors_.move(static_cast<std::int32_t>(filter_ != nullptr ? filter_(position, wanted) : wanted));
        return;
    }
    last_error_valid_ = false;
    if (settled) {
        pid_.reset();
        braked_at_ = goal;
        motors_.brake();
        return;
    }
    braked_at_ = kInvalid;

    float speed_push = profile_kv_ * setpoint_velocity;
    const float fade = profile_ahead_fade_;
    if (fade > 0.0f && setpoint_velocity != 0.0f) {
        const float ahead = setpoint_velocity > 0.0f ? position - setpoint : setpoint - position;
        if (ahead > 0.0f) {
            speed_push *= std::max(0.0f, 1.0f - ahead / fade);
        }
    }
    if (trim_ * error < 0.0f) {
        trim_ = 0.0f;
    }
    if (config_.nudge_gain > 0.0f && arrived && have_speed && std::fabs(error) < config_.hold_range &&
        std::fabs(error) >= config_.settle_range && std::fabs(measured_speed) < config_.nudge_below) {
        trim_ = std::clamp(trim_ + config_.nudge_gain * error, -config_.nudge_max, config_.nudge_max);
    }
    float output = pid_.update(error) + speed_push + trim_;
    float ahead_brake = 0.0f;
    const float brake_gain = profile_ahead_brake_;
    if (brake_gain > 0.0f && have_speed && setpoint_velocity != 0.0f) {
        const float direction = setpoint_velocity > 0.0f ? 1.0f : -1.0f;
        const float ahead = (position - setpoint) * direction;
        const float faster = (measured_speed - setpoint_velocity) * direction;
        if (ahead > 0.0f && faster > 0.0f) {
            ahead_brake = -direction * brake_gain * faster;
        }
    }
    const float floor_power = config_.min_power;
    if (arrived && floor_power > 0.0f && std::fabs(error) >= config_.settle_range && output * error >= 0.0f &&
        std::fabs(output) < floor_power) {
        output = std::copysign(floor_power, error);
    }
    if (std::fabs(goal - position) < slow_zone_range_) {
        const float slow = slow_zone_power_;
        output = std::clamp(output, -slow, slow);
    }
    const float reverse_cap = std::min(kMaxPower, config_.max_reverse_power);
    output = std::clamp(output, -reverse_cap, kMaxPower);
    if (filter_ != nullptr) {
        output = filter_(position, output);
    }
    if (ahead_brake != 0.0f) {
        output = std::clamp(output + ahead_brake, -reverse_cap, kMaxPower);
    }
    motors_.move(static_cast<std::int32_t>(output));
}

}
