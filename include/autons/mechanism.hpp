#pragma once

#include "autons/routine.hpp"
#include "pros/rtos.hpp"
#include <cstdint>
#include <functional>

// Elevator, claw and side-toggle steps shared by the autons (the match auton and skills). Each function is documented
// in mechanism.cpp.
namespace autons::mech {

inline constexpr int kAlliance = 0;
inline constexpr int kNeutral = 1;
inline constexpr int kCenter = 2;

inline constexpr std::uint32_t kMatchAutonMs = 15000;
inline constexpr std::uint32_t kSkillsRunMs = 60000;

inline constexpr std::uint32_t kDropMs = 100;
inline constexpr std::uint32_t kGripMs = 150;

inline constexpr double kWallPinArmDeg = 29.0;
inline constexpr double kWallPin2ArmDeg = 30.5;

inline constexpr double kPreloadLiftCm = 7.5;
inline constexpr float kPreloadSwingDegPerS = 280.0f;
inline constexpr double kNeutralGoalExtraCm = 6.4;
inline constexpr double kCenterGoalExtraCm = 2 * subsystems::elevator::constants::kGoalTierStepCm;

// How score() scores: the claw opens once the arm is steady (or pressed on its back stop) and the lift has arrived.
struct Score {
    std::uint32_t drop_ms = kDropMs;    // claw open -> the arm moves
    double push_down_cm = 0.0;          // first, the lift this much lower onto the post
    double raise_cm = 0.0;              // after the drop, the lift this much up (skipped at the low angle, arm past 270)
    double lower_below_arm_deg = 180.0; // the lift held up until the arm swings back past this; 0: lift and arm together
    double park_arm_deg = 0.0;          // > 0: the arm parks here instead of homing
    bool wait_rocking = false;          // also wait for the robot to stop rocking first (macros::wait_rocking_stopped)
    std::uint32_t settle_ms = 0;        // then this much longer before the claw opens
    double push_floor_cm = 0.0;         // the push-down goes no lower than this (below 0 drives the lift into its bottom)
};
inline constexpr Score kPreloadScore{.drop_ms = 350, .push_down_cm = kPreloadLiftCm, .lower_below_arm_deg = 0.0};
inline constexpr Score kCupPin1Score{.drop_ms = 75};
inline constexpr Score kCupPin2Score{.drop_ms = 100, .lower_below_arm_deg = 260.0};
inline constexpr Score kWallPin1Score{.push_down_cm = 5.0};

template <typename Done> void wait_until(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    while (!done() && pros::millis() - start < timeout_ms) {
        pros::delay(10);
    }
}

bool lift_arrived();
bool arrived();
void lift_to(double cm);
void after(std::uint32_t delay_ms, std::function<void()> fn);

void grab_now();
void grab_wait(bool carry = true);
void grab_near(float x, float y);
void wait_claw_low();
void wait_arm_forward();
void home_when_below_y(float y);

void score(const Score& how = {});
void release_when_arrived();

macros::Pose cup_pin_1_pose();
macros::Pose cup_pin_2_pose();
void aim_two_move(macros::Pose pose);
void raise_for_wall_pin(double arm_deg = kWallPinArmDeg, double lift_cm = 0.0);
void flick_side_toggles();
void drop_at_deadline(std::uint32_t end_ms);

double preload_lift_cm(int tier);
void swing_preload(double lift_cm, float max_speed_deg_s = 0.0f);
void swing_onto_back_stop(double lift_cm, float max_speed_deg_s = 0.0f);
bool preload_ready();

}
