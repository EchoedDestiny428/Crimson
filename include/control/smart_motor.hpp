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
        // Outside settle_range, a push toward the target is raised to at least this power (0..127).
        float min_power = 0.0f;
        // Cap on output going negative, such as a lift coming down (0..127).
        float max_reverse_power = 127.0f;
        // > 0: position comes from the motors' raw encoder counts times this, so it doesn't depend on the gearset
        // setting (a red cartridge is 1800 counts per output turn).
        float degrees_per_count = 0.0f;
    };

    using OutputFilter = float (*)(float position, float output);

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
    // Overrides Config::min_power (the floor a move is pushed at toward its target); negative puts the config's back.
    void set_min_power(float power);
    // Active hold (off while near_range is 0): never brakes on settling, and once the setpoint has reached the target
    // adds gravity_power * sin(position + gravity_offset_deg) to the output; within near_range of a reached target the output is just that plus
    // near_kp * error - near_kd * speed (deg/s), with no minimum push. is_settled() still reports the settle.
    void set_active_hold(float near_range, float near_kp, float near_kd, float gravity_power, float gravity_offset_deg);
    void set_profile(float max_acceleration, float max_velocity, float kv, float max_lag, float ahead_fade,
                     float ahead_brake);
    void set_profile_finish(float fraction, float velocity);

private:
    void run_pid(float goal, float position, bool new_target);
    void advance_profile(float goal, float position);
    float average_raw_counts() const;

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
    std::atomic<float> raw_zero_{0.0f};
    std::atomic<float> min_power_override_{-1.0f};
    std::atomic<float> hold_near_range_{0.0f};
    std::atomic<float> hold_near_kp_{0.0f};
    std::atomic<float> hold_near_kd_{0.0f};
    std::atomic<float> hold_gravity_power_{0.0f};
    std::atomic<float> hold_gravity_offset_deg_{0.0f};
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

    // Used only by tick().
    std::uint32_t in_range_since_ = 0;
    std::uint32_t hold_in_range_since_ = 0;
    float profile_span_ = 0.0f;
    bool profile_active_ = false;
    float profile_position_ = 0.0f;
    float profile_velocity_ = 0.0f;
    float last_pid_position_ = 0.0f;
    bool last_pid_position_valid_ = false;
};

}
