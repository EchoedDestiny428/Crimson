#pragma once

#include "autons/mechanism.hpp"
#include "util/units.hpp"
#include <cstdint>

// The steps and numbers skills' route uses on top of mechanism.hpp. Each function is documented in skills_steps.cpp.
namespace autons::skills {

using mech::Goal;
using mech::Pose;
using mech::Score;

// The arm aims kLeaveLoaderMs after the robot leaves a loader (600, the user 2026-12-16; was 800 from new-new-robot, 450 before), and
// kWallPinAimDelayMs after it leaves a wall pin; the center preload's back-stop swing starts kSlamSwingDelayMs into its
// drive.
inline constexpr std::uint32_t kLeaveLoaderMs = 600; // 600 (the user, 2026-12-16; was 800)
inline constexpr std::uint32_t kWallPinAimDelayMs = 500;
inline constexpr std::uint32_t kSlamSwingDelayMs = 350;
// The claw's bite on a loader pin.
inline constexpr std::uint32_t kLoaderGripMs = 150;
// A loader grab (skills with no donut, the user 2026-12-15): kLoaderLiftDelayMs after the claw closes
// (kGoal2PinLiftDelayMs for the pin it carries to red goal 2) the lift goes up kLoaderCarryLiftCm, and
// kLoaderLiftWaitMs later the robot leaves.
inline constexpr std::uint32_t kLoaderLiftDelayMs = 250;
inline constexpr std::uint32_t kGoal2PinLiftDelayMs = 750;
inline constexpr double kLoaderCarryLiftCm = util::in_to_cm(1.0);
inline constexpr std::uint32_t kLoaderLiftWaitMs = 500;
// The arm homes once the robot drives below this y.
inline constexpr float kHomeBelowY = 30.0f;
// The preloads go this much over mechanism's preload height.
inline constexpr double kSkillsPreloadRaiseCm = util::in_to_cm(0.5);
// The arm's angle for a skills wall pin, and the lift's height for a loader pin (1 cm, from new-new-robot 2026-12-15;
// was 1 in). A loader's last pin, a single pin, is grabbed with the lift all the way down instead (2026-12-16).
inline constexpr double kSkillsWallPinArmDeg = 37.5;
inline constexpr double kSkillsLoaderLiftCm = 1.0;
// Where a parking score leaves the arm.
inline constexpr double kParkArmDeg = 135.0;

// Skills' scores (the user, 2026-12-16): claw open kSkillsDropMs, the lift up kSkillsRaiseCm, then the arm swings home
// and the drive leaves kSkillsArmLeadMs later; the lift goes home once the arm is kSkillsLowerAfterArmDeg back.
inline constexpr std::uint32_t kSkillsDropMs = 200;
inline constexpr double kSkillsRaiseCm = 5.0;
inline constexpr double kSkillsLowerAfterArmDeg = 30.0;
inline constexpr std::uint32_t kSkillsArmLeadMs = 150;

/** A skills score that settles settle_ms (and, with wait_rocking, waits for the robot to stop rocking) first. */
constexpr Score skills_score(std::uint32_t settle_ms, bool wait_rocking = false) {
    return {.drop_ms = kSkillsDropMs,
            .raise_cm = kSkillsRaiseCm,
            .lower_below_arm_deg = 0.0,
            .lower_after_arm_deg = kSkillsLowerAfterArmDeg,
            .arm_lead_ms = kSkillsArmLeadMs,
            .wait_rocking = wait_rocking,
            .settle_ms = settle_ms};
}
inline constexpr Score kSkillsScore = skills_score(100);
inline constexpr Score kSkillsL3Score = skills_score(200);
inline constexpr Score kSkillsL5Score = skills_score(100, true);
inline constexpr Score kSkillsParkScore{.drop_ms = kSkillsDropMs,
                                        .raise_cm = kSkillsRaiseCm,
                                        .arm_lead_ms = kSkillsArmLeadMs,
                                        .park_arm_deg = kParkArmDeg,
                                        .settle_ms = 100};
inline constexpr Score kSkillsCupPin2Score{.drop_ms = kSkillsDropMs,
                                           .lower_below_arm_deg = 260.0,
                                           .arm_lead_ms = kSkillsArmLeadMs,
                                           .wait_rocking = true,
                                           .settle_ms = 200};
inline constexpr Score kSkillsPreloadScore{.drop_ms = kSkillsDropMs,
                                           .push_down_cm = mech::kPreloadLiftCm,
                                           .raise_cm = kSkillsRaiseCm,
                                           .lower_below_arm_deg = 0.0,
                                           .lower_after_arm_deg = kSkillsLowerAfterArmDeg,
                                           .arm_lead_ms = kSkillsArmLeadMs,
                                           .settle_ms = 100};

// A preload's score after slam_preload() has forced the lift down onto the post (skills with no donut, as
// new-new-robot), so no push down.
inline constexpr Score kSkillsSlammedScore{.drop_ms = kSkillsDropMs,
                                           .raise_cm = kSkillsRaiseCm,
                                           .lower_below_arm_deg = 0.0,
                                           .lower_after_arm_deg = kSkillsLowerAfterArmDeg,
                                           .arm_lead_ms = kSkillsArmLeadMs,
                                           .settle_ms = 100};

const Score& goal1_score(int level);
void aim_score(int level, Goal goal);
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms);
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms);
void swing_slam_after(std::uint32_t delay_ms);

}
