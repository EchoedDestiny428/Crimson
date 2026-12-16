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

/**
 * Aims at a level's preset on a goal. From kTwoMoveFromLevel up, a high swing (arm under kTwoMoveBelowDeg) goes in two
 * moves, and a low one (L3 at 315) waits at vertical for the lift (mech::kLiftFirstSwing); lower levels in one move.
 * Returns at once.
 */
void aim_score(int level, Goal goal) {
    const Pose pose = elevator::preset(level, goal);
    if (level < kTwoMoveFromLevel) {
        elevator::aim(pose);
    } else if (pose.arm_deg < kTwoMoveBelowDeg) {
        elevator::aim(pose, mech::kTwoMoveSwing);
    } else {
        elevator::aim(pose, mech::kLiftFirstSwing);
    }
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

/**
 * Takes the pin after the push into a loader: closes the claw, then backs kLoaderBackOffIn straight off at
 * kLoaderBackOffSpeed as its least speed too, so the next drive chains on without a stop; the lift goes to the carry
 * height lift_delay_ms after the close.
 */
void pull_off_loader(std::uint32_t lift_delay_ms) {
    elevator::close_claw();
    mech::after(lift_delay_ms, [] { mech::lift_to(config::elevator::kCarryLiftCm); });
    mech::drive_straight(-kLoaderBackOffIn, kLoaderBackOffMs,
                         {.maxSpeed = kLoaderBackOffSpeed, .minSpeed = kLoaderBackOffSpeed});
}

}
