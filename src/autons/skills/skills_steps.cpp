#include "autons/skills/skills_steps.hpp"

namespace autons::skills {

namespace {

constexpr int kTwoMoveFromLevel = 3;
constexpr double kTwoMoveBelowDeg = 270.0;

}

/** How a score at `level` on goal 1 goes: L3 settles longer, L5 and up waits for the robot to stop rocking. */
const Score& goal1_score(int level) {
    if (level == 3) {
        return kSkillsL3Score;
    }
    return level >= 5 ? kSkillsL5Score : kSkillsScore;
}

/** Aims at a level's preset on a goal: the lift up first, then the arm (in two moves for a high swing, else in one). Returns at once. */
void aim_score(int level, Goal goal) {
    const Pose pose = elevator::preset(level, goal);
    // The lift up to the score height first, the arm only once it is there (or 1.5 s passes) (2026-12-16).
    mech::lift_to(pose.lift_cm);
    elevator::when(mech::lift_arrived, [level, pose] {
        if (level >= kTwoMoveFromLevel && pose.arm_deg < kTwoMoveBelowDeg) {
            elevator::aim(pose, mech::kTwoMoveSwing);
        } else {
            elevator::aim(pose);
        }
    }, 1500, false);
}

/** aim_score() delay_ms from now, in the background. */
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms) {
    mech::after(delay_ms, [level, goal] { aim_score(level, goal); });
}

/** Aims a wall pin at its level, delay_ms from now, in the background. */
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms) {
    const Pose pose = elevator::preset(level, goal);
    mech::after(delay_ms, [pose] { elevator::aim(pose); });
}

/** The center preload's swing onto the back stop, delay_ms from now, in the background. */
void swing_slam_after(std::uint32_t delay_ms) {
    mech::after(delay_ms, [] { elevator::aim({mech::preload_lift_cm(Goal::Center), 0.0}, mech::kBackStopSwing); });
}

}
