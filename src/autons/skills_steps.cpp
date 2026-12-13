#include "autons/skills_steps.hpp"
#include <algorithm>
#include <array>

namespace autons::skills {

namespace {

constexpr int kTwoMoveFromLevel = 3;
constexpr double kTwoMoveBelowDeg = 270.0;
constexpr double kWallPinLowerCm = 5.0;

}

/** How goal 1a's current level scores: L3 settles longer, L5 and up waits for the robot to stop rocking. */
const Score& goal1a_score() {
    if (goal1a_level == 3) {
        return kSkillsL3Score;
    }
    return goal1a_level >= 5 ? kSkillsL5Score : kSkillsScore;
}

/** Aims at a level on a goal: in two moves for a high swing, else in one. Returns at once. */
void aim_score(int level, Goal goal) {
    const Pose pose = skills_pose(level, goal);
    if (level >= kTwoMoveFromLevel && pose.arm_deg < kTwoMoveBelowDeg) {
        elevator::aim(pose, mech::kTwoMoveSwing);
    } else {
        elevator::aim(pose);
    }
}

/** aim_score() delay_ms from now, in the background. */
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms) {
    mech::after(delay_ms, [level, goal] { aim_score(level, goal); });
}

/** Aims a wall pin kWallPinLowerCm under its level (plus raise_cm), delay_ms from now, in the background. */
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms, double raise_cm) {
    Pose pose = skills_pose(level, goal);
    pose.lift_cm = std::max(0.0, pose.lift_cm - kWallPinLowerCm + raise_cm);
    mech::after(delay_ms, [pose] { elevator::aim(pose); });
}

/** The center preload's swing onto the back stop, delay_ms from now, in the background. */
void swing_slam_after(std::uint32_t delay_ms) {
    mech::after(delay_ms, [] { elevator::aim({mech::preload_lift_cm(Goal::Center), 0.0}, mech::kBackStopSwing); });
}

}
