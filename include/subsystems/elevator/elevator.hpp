#pragma once

#include "config/elevator.hpp"
#include "subsystems/elevator/pose.hpp"
#include <cstdint>
#include <functional>
#include <optional>

// The elevator (lift, arm and claw) as autons, driver control, the HUD and the logger see it.
namespace subsystems::elevator {

// How aim() swings the arm. The default is the tuned swing for a pin.
struct Aim {
    // > 0: one steady swing at this top speed with no slow finish (the preload).
    float steady_deg_per_s = 0.0f;
    // Onto the back hard stop and pressed into it, ignoring the pose's arm angle; steady_deg_per_s as above.
    bool onto_back_stop = false;
    // > 0: two moves. The arm goes to via_arm_deg first; once it is there and the lift is up to via_lift_fraction of
    // the pose's lift (or via_timeout_ms passes), it waits via_hang_ms, then swings on to the pose's angle in one
    // steady swing at via_swing_deg_per_s.
    double via_arm_deg = 0.0;
    double via_lift_fraction = 0.0;
    std::uint32_t via_hang_ms = 0;
    float via_swing_deg_per_s = 0.0f;
    std::uint32_t via_timeout_ms = 0;
};

void init();
void zero_lift();
void zero_lift_after_home(std::uint32_t wait_ms = config::elevator::lift::kRezeroArmWaitMs);
void enable();
void disable();

void aim(Pose pose, const Aim& how = {});
void home(float lift_power_fraction = 1.0f, double lower_below_arm_deg = 0.0, std::uint32_t lower_max_ms = 0);
void to_stage(int stage, Goal goal, float lift_power_fraction, bool front = false);
void stop();
void begin_command(std::optional<int> stage);
void cancel_pending();
void clear_pending();
void when(std::function<bool()> ready, std::function<void()> action, std::uint32_t timeout_ms, bool cancel_on_command);
bool settled();
bool wait_steady();
double home_lift_cm();
void set_rest_lift_cm(double cm);

void set_lift_cm(double cm);
void set_lift_power(int power);
void hold_lift();
void park_arm(double deg);
bool on_back_stop();

void open_claw();
void close_claw();
void toggle_claw();
bool claw_closed();

// Neutral lift is the alliance lift plus the live extra, except back L1 and L7, which use their stored poses.
Pose preset(int stage, Goal goal, bool front = false);
// Tuning Neutral lift steps the extra, except back L1 and L7, which edit that Neutral cell.
void tune(int stage, Goal goal, double lift_step_cm, double arm_step_deg, bool front = false);
double neutral_extra_cm();

Pose pose();
Pose target();
double tip_cm();
std::optional<int> target_stage();
std::uint32_t command_count();

}
