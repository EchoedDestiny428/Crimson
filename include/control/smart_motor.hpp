#pragma once

#include "lemlib/pid.hpp"
#include "pros/motor_group.hpp"
#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>

namespace control {

// A motor group driven to a target position by a PID, with an optional eased setpoint (the profile), a minimum push,
// and a filter that has the last say on every output. Its owner calls tick() every kTickMs.
class SmartMotor {
public:
    static constexpr std::uint32_t kTickMs = 10;

    struct Config {
        float kp = 0.0f;
        float ki = 0.0f;
        float kd = 0.0f;
        // Brakes (HOLD) once the error has stayed inside settle_range for settle_time_ms, or inside the wider
        // hold_range for hold_time_ms (0: off). Once braked it holds until the error leaves the wider range.
        float settle_range = 5.0f;
        std::uint32_t settle_time_ms = 0;
        float hold_range = 0.0f;
        std::uint32_t hold_time_ms = 0;
        // Once hold_range has braked it, it stays braked until the next command, however far it sags.
        bool stop_after_hold = false;
        // Outside settle_range, a push toward the target is raised to at least this power (0..127).
        float min_power = 0.0f;
        // > 0: motors reading further apart than this mean one has skipped its chain, and the position is the lowest one
        // until they are back within skip_clear or tared. A chain skips while its motor pushes up against the load, so
        // the motor that is ahead is the wrong one.
        float skip_apart = 0.0f;
        float skip_clear = 0.0f;
        // Inside hold_range but outside settle_range, with the motor slower than nudge_below (units per s), a push that
        // grows by nudge_gain per unit of error per tick, up to nudge_max: gets it over the friction that would stop it
        // short. It is dropped once the target is passed. 0: off.
        float nudge_gain = 0.0f;
        float nudge_max = 0.0f;
        float nudge_below = 0.0f;
        // Cap on output going negative, such as a lift coming down (0..127).
        float max_reverse_power = 127.0f;
        // > 0: position comes from the motors' raw encoder counts times this, so it doesn't depend on the gearset
        // setting (a red cartridge is 1800 counts per output turn).
        float degrees_per_count = 0.0f;
    };

    using OutputFilter = float (*)(float position, float output);

    // Model-based control of a profiled move (set_feedforward): the power each part of the motion needs, worked out
    // ahead, so the PID only corrects what is left. Powers are 0..127.
    struct Feedforward {
        // Holds the mechanism still at a position: gravity, bands and whatever else pulls on it there.
        float (*load)(float position) = nullptr;
        // Per unit/s and per unit/s^2 of the setpoint, and against friction while it moves.
        float kv = 0.0f;
        float ka = 0.0f;
        float friction = 0.0f;
        // On the error from the setpoint, and on its change per tick.
        float kp = 0.0f;
        float kd = 0.0f;
        // Added per tick per unit of error once the setpoint has arrived and the motor is slower than trim_below (units
        // per s), outside settle_range, up to max_trim. While it still moves, an overshoot would wind it up.
        float ki = 0.0f;
        float max_trim = 0.0f;
        float trim_below = 0.0f;
        // The part of that trim dropped per tick, inside settle_range, while it pushes away from the target.
        float trim_fade = 0.0f;
    };

    SmartMotor(pros::MotorGroup& motors, const Config& config, OutputFilter filter = nullptr);

    void tick();
    void reset();
    void set_position(float position);

    float position() const;
    float target() const;
    bool is_settled() const;

    void set_target(float target);
    void set_manual(int power);
    void hold_current();
    void set_slow_zone(float range, float power);
    void set_profile(float max_acceleration, float max_velocity, float kv, float max_lag, float ahead_fade,
                     float ahead_brake);
    void set_profile_finish(float fraction, float velocity);
    void set_profile_deceleration(float max_deceleration);
    void set_feedforward(const Feedforward* feedforward);

private:
    void run_pid(float goal, float position, bool new_target);
    void advance_profile(float goal, float position);
    float feedforward_output(const Feedforward& model, float position, float speed, float error, bool arrived);
    float average_raw_counts() const;
    void watch_for_skip();

    pros::MotorGroup& motors_;
    const Config config_;
    const OutputFilter filter_;
    lemlib::PID pid_;

    std::atomic<float> target_{0.0f};
    std::atomic<bool> target_changed_{false};
    std::atomic<bool> manual_{false};
    std::atomic<int> manual_power_{0};
    // The target the PID last braked on as settled, NaN while it isn't braked. Compared with the current target, so a
    // new set_target() never reads the move before's settle.
    std::atomic<float> braked_at_{std::numeric_limits<float>::quiet_NaN()};
    std::atomic<float> encoder_offset_{0.0f};
    std::atomic<bool> skipped_{false};
    std::atomic<float> raw_zero_{0.0f};
    std::atomic<float> slow_zone_range_{0.0f};
    std::atomic<float> slow_zone_power_{127.0f};
    std::atomic<float> profile_acceleration_{0.0f};
    std::atomic<float> profile_max_velocity_{0.0f};
    std::atomic<float> profile_kv_{0.0f};
    std::atomic<float> profile_max_lag_{0.0f};
    std::atomic<float> profile_ahead_fade_{0.0f};
    std::atomic<float> profile_ahead_brake_{0.0f};
    std::atomic<float> profile_finish_fraction_{0.0f};
    std::atomic<float> profile_finish_velocity_{0.0f};
    std::atomic<float> profile_deceleration_{0.0f};
    std::atomic<const Feedforward*> feedforward_{nullptr};

    // Used only by tick().
    std::uint32_t in_range_since_ = 0;
    std::uint32_t hold_in_range_since_ = 0;
    bool stopped_ = false;
    float profile_span_ = 0.0f;
    bool profile_active_ = false;
    float profile_position_ = 0.0f;
    float profile_velocity_ = 0.0f;
    float profile_acceleration_now_ = 0.0f;
    float last_error_ = 0.0f;
    bool last_error_valid_ = false;
    float trim_ = 0.0f;
    float last_pid_position_ = 0.0f;
    bool last_pid_position_valid_ = false;
};

}
