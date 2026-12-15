#pragma once

#include "autons/mechanism.hpp"
#include "util/units.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

// The steps and numbers skills' route uses on top of mechanism.hpp. Each function is documented in skills_steps.cpp.
namespace autons::skills {

using mech::Goal;
using mech::Pose;
using mech::Score;

// The arm aims kLeaveLoaderMs after the robot leaves a loader, and kWallPinAimDelayMs after it leaves a wall pin; the
// center preload's back-stop swing starts kSlamSwingDelayMs into its drive.
inline constexpr std::uint32_t kLeaveLoaderMs = 800; // 450 + 350 (2026-12-15): the arm and lift wait longer after leaving
inline constexpr std::uint32_t kWallPinAimDelayMs = 500;
inline constexpr std::uint32_t kSlamSwingDelayMs = 350;
// The claw's bite on a loader pin.
inline constexpr std::uint32_t kLoaderGripMs = 150;
// The arm homes once the robot drives below this y.
inline constexpr float kHomeBelowY = 30.0f;
// The preloads go this much over mechanism's preload height.
inline constexpr double kSkillsPreloadRaiseCm = util::in_to_cm(0.5);
// The arm's angle for a skills wall pin, and the lift's height for a loader pin.
inline constexpr double kSkillsWallPinArmDeg = 37.5;
inline constexpr double kSkillsLoaderLiftCm = 1.0; // 1 cm (2026-12-15; was 1 in)
// Where a parking score leaves the arm.
inline constexpr double kParkArmDeg = 135.0;

// Skills' scores: claw open kSkillsDropMs, the lift up kSkillsRaiseCm, the lift and arm home together.
inline constexpr std::uint32_t kSkillsDropMs = 200;
inline constexpr double kSkillsRaiseCm = 11.0;

/** A skills score that settles settle_ms (and, with wait_rocking, waits for the robot to stop rocking) first. */
constexpr Score skills_score(std::uint32_t settle_ms, bool wait_rocking = false) {
    return {.drop_ms = kSkillsDropMs,
            .raise_cm = kSkillsRaiseCm,
            .lower_below_arm_deg = 0.0,
            .wait_rocking = wait_rocking,
            .settle_ms = settle_ms};
}
inline constexpr Score kSkillsScore = skills_score(100);
inline constexpr Score kSkillsL3Score = skills_score(200);
inline constexpr Score kSkillsL5Score = skills_score(100, true);
inline constexpr Score kSkillsParkScore{
    .drop_ms = kSkillsDropMs, .raise_cm = kSkillsRaiseCm, .park_arm_deg = kParkArmDeg, .settle_ms = 100};
inline constexpr Score kSkillsCupPin2Score{
    .drop_ms = kSkillsDropMs, .lower_below_arm_deg = 260.0, .wait_rocking = true, .settle_ms = 200};
// After slam_preload() (2026-12-15): the slam forces the lift down onto the post, so no push_down_cm.
inline constexpr Score kSkillsPreloadScore{.drop_ms = mech::kPreloadScore.drop_ms,
                                           .lower_below_arm_deg = 0.0,
                                           .settle_ms = 100};

// Where skills scores on each goal at levels 2-5, as the lift and arm are told: the driver's stages an inch lower,
// with skills' own adjustments (neutral L3 with the lift down, L4 3 deg and L5 2 deg closer to vertical, L5 an inch
// higher, center L2 1.5 in higher, neutral L5 its own pose).
inline constexpr int kFirstLevel = 2;
inline constexpr std::array<std::array<Pose, 3>, 4> kSkillsPoses{{
    {{{17.46, 308.5}, {22.555, 308.5}, {35.27, 308.5}}},
    {{{34.0, 308.5}, {0.0, 217.5}, {14.0, 224.5}}},
    {{{13.26, 220.5}, {18.355, 220.5}, {27.26, 220.5}}},
    {{{28.72, 222.5}, {35.8, 223.5}, {42.72, 222.5}}},
}};
/** Where skills scores a level (2-5) on a goal. */
constexpr Pose skills_pose(int level, Goal goal) {
    const auto row = static_cast<std::size_t>(std::clamp(level, kFirstLevel, kFirstLevel + 3) - kFirstLevel);
    return kSkillsPoses[row][static_cast<std::size_t>(goal)];
}

// The level each goal is at; the route counts them up as it scores.
inline int goal1a_level = 0;
inline int goal2_level = 0;
inline int goal0_level = 0;

const Score& goal1a_score();
void aim_score(int level, Goal goal);
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms);
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms, double raise_cm = 0.0);
void swing_slam_after(std::uint32_t delay_ms);

}
