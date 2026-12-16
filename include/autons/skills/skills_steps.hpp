#pragma once

#include "autons/mechanism.hpp"
#include "config/elevator.hpp"
#include "util/units.hpp"
#include <cstdint>

// The steps and numbers skills' route uses on top of mechanism.hpp. Each function is documented in skills_steps.cpp.
namespace autons::skills {

using mech::Goal;
using mech::Pose;
using mech::Score;

// The arm aims kLeaveLoaderMs after the robot leaves a loader (800, from new-new-robot 2026-12-15; was 450), and
// kWallPinAimDelayMs after it leaves a wall pin; the center preload's back-stop swing starts kSlamSwingDelayMs into its
// drive.
inline constexpr std::uint32_t kLeaveLoaderMs = 800;
inline constexpr std::uint32_t kWallPinAimDelayMs = 500;
inline constexpr std::uint32_t kSlamSwingDelayMs = 350;
// The claw's bite on a loader pin.
inline constexpr std::uint32_t kLoaderGripMs = 150;
// A loader grab (skills with no donut, the user 2026-12-16; pull_off_loader): after the push the claw closes and the
// robot backs straight off kLoaderBackOffIn at kLoaderBackOffSpeed without stopping (kLoaderBackOffMs at most), since
// the claw wraps around the loader; kLoaderLiftDelayMs after the close (kGoal2PinLiftDelayMs for the pin it carries
// to red goal 2) the lift goes up to config::elevator::kCarryLiftCm.
inline constexpr std::uint32_t kLoaderLiftDelayMs = 250;
inline constexpr std::uint32_t kGoal2PinLiftDelayMs = 750;
inline constexpr float kLoaderBackOffIn = 2.0f;
inline constexpr float kLoaderBackOffSpeed = 25.0f;
inline constexpr int kLoaderBackOffMs = 1000;
// The arm homes once the robot drives below this y.
inline constexpr float kHomeBelowY = 30.0f;
// The preloads go this much over mechanism's preload height.
inline constexpr double kSkillsPreloadRaiseCm = util::in_to_cm(0.5);
// The arm's angle for a skills wall pin. (A loader pin is grabbed at config::elevator::kRestLiftCm.)
inline constexpr double kSkillsWallPinArmDeg = 37.5;
// Where a parking score leaves the arm.
inline constexpr double kParkArmDeg = 135.0;

// Skills' scores: the claw opens once the arm holds steady, kSkillsReadyMaxMs at most; kSkillsDropMs later the lift
// goes up kSkillsRaiseCm and the arm heads home once it is kSkillsRaiseWaitFraction of the way up, with the lift held
// until the arm is back past kSkillsLowerBelowArmDeg. Only the low-angle scores (arm 315) wait for that: dropped
// together with the arm still back, the claw came down onto the pin it had just scored (run 538: the lift fell 27 cm in
// 250 ms while the arm only reached 267). By 260 the arm has lifted the claw ~26 cm; the 222 scores are already past
// it. Time cuts (the user, 2026-12-17, run 549): at 222 the arm rocks +-3.5 deg and the steady wait ran up to 1.02 s
// (it was 1.5 s at most); the drop was 200 and the full raise ~0.3 s more.
inline constexpr std::uint32_t kSkillsDropMs = 100;
inline constexpr double kSkillsRaiseCm = 11.0;
inline constexpr double kSkillsRaiseWaitFraction = 0.5;
inline constexpr double kSkillsLowerBelowArmDeg = 260.0;
inline constexpr std::uint32_t kSkillsReadyMaxMs = 350;

/** A skills score that settles settle_ms (and, with wait_rocking, waits for the robot to stop rocking) first. */
constexpr Score skills_score(std::uint32_t settle_ms, bool wait_rocking = false) {
    return {.drop_ms = kSkillsDropMs,
            .raise_cm = kSkillsRaiseCm,
            .lower_below_arm_deg = kSkillsLowerBelowArmDeg,
            .wait_rocking = wait_rocking,
            .settle_ms = settle_ms,
            .ready_max_ms = kSkillsReadyMaxMs,
            .raise_wait_fraction = kSkillsRaiseWaitFraction};
}
inline constexpr Score kSkillsScore = skills_score(100);
inline constexpr Score kSkillsL3Score = skills_score(200);
inline constexpr Score kSkillsL5Score = skills_score(100, true);
inline constexpr Score kSkillsParkScore{
    .drop_ms = kSkillsDropMs, .raise_cm = kSkillsRaiseCm, .park_arm_deg = kParkArmDeg, .settle_ms = 100};
inline constexpr Score kSkillsCupPin2Score{
    .drop_ms = kSkillsDropMs, .lower_below_arm_deg = 260.0, .wait_rocking = true, .settle_ms = 200};
inline constexpr Score kSkillsPreloadScore{.drop_ms = mech::kPreloadScore.drop_ms,
                                           .push_down_cm = mech::kPreloadLiftCm,
                                           .lower_below_arm_deg = 0.0,
                                           .settle_ms = 100};

// A preload's score after slam_preload() has forced the lift down onto the post (skills with no donut, as
// new-new-robot), so no push down, and no wait for the arm to hold steady: after the slam it wobbles +-3 deg and never
// settled inside wait_ready's 2 deg band, so every preload waited out its 1.5 s limit (runs 443, 525). The robot
// leaves 100 ms after the claw opens (the user, 2026-12-17; both preloads waited the preload's 350, runs 547-549).
inline constexpr Score kSkillsSlammedScore{
    .drop_ms = 100, .lower_below_arm_deg = 0.0, .settle_ms = 100, .wait_ready = false};
// The neutral preload's slam starts kNeutralSlamAtMs into the goal-1 back-in's slow part, in the background
// (slam_preload_after), about 0.1 s before it used to start after the goal reset: the slow part takes ~540 ms and the
// reset ~200 ms more (runs 543-548). The user, 2026-12-17: the lift's string slack bounces with the landing's
// momentum, so slamming a little earlier catches it; 0.4 s earlier (400) was too much (run 549).
inline constexpr std::uint32_t kNeutralSlamAtMs = 640;
// The free pins' claw drives stop kFreePinShortIn short of the pin (free_pin_reach; the user, 2026-12-17: both
// overshot ~5 in, and odometry came back ~3 in behind after the (96, 96) leg).
inline constexpr float kFreePinShortIn = 4.0f;

const Score& goal1_score(int level);
void aim_score(int level, Goal goal);
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms);
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms);
void swing_slam_after(std::uint32_t delay_ms);
void pull_off_loader(std::uint32_t lift_delay_ms);
float free_pin_reach();

}
