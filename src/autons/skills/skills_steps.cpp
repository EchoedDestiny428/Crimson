#include "autons/skills/skills_steps.hpp"
#include <algorithm>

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
 * moves: at full speed to vertical, then, once the lift is 75% up, the rest at mech::kTwoMoveSwing's steady speed with
 * no hang (the user, 2026-12-17: from 10 deg short it overshot 222 by 7-9 deg, run 575; before that, hanging at vertical
 * then swinging 180 -> 222 at 120 deg/s took ~0.5 s, and the arm reached 222 0.6-0.7 s after the robot stopped at goal
 * 1, runs 547-548). A low one (L3 at 315) waits at vertical for the lift (mech::kLiftFirstSwing); lower levels go in
 * one move. With hold_low, a low-angle one (arm past kTwoMoveBelowDeg) only goes to kLowAimHoldShortDeg short of its angle with the lift at its
 * height, until finish_held_aim(). Returns at once.
 */
void aim_score(int level, Goal goal, bool hold_low) {
    const Pose pose = elevator::preset(level, goal);
    if (hold_low && pose.arm_deg >= kTwoMoveBelowDeg) {
        elevator::aim({.lift_cm = pose.lift_cm, .arm_deg = pose.arm_deg - kLowAimHoldShortDeg});
    } else if (level < kTwoMoveFromLevel) {
        elevator::aim(pose);
    } else if (pose.arm_deg < kTwoMoveBelowDeg) {
        mech::Aim aim = mech::kTwoMoveSwing;
        aim.via_arm_deg = config::elevator::kArmVerticalDeg; // slow from vertical (the user, 2026-12-17: it overshot 222 by 7-9 deg from 212, run 575)
        aim.via_hang_ms = 0;
        elevator::aim(pose, aim);
    } else {
        elevator::aim(pose, mech::kLiftFirstSwing);
    }
}

/** aim_score() delay_ms from now, in the background. */
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms, bool hold_low) {
    mech::after(delay_ms, [level, goal, hold_low] { aim_score(level, goal, hold_low); });
}

/**
 * After an aim_score(level, goal, true): a low-angle score's arm swings the rest of the way in one move (the lift is
 * already up) kLowAimFinishMs from now, in the background. Any other score was aimed in full already, so it is left
 * alone.
 */
void finish_held_aim(int level, Goal goal) {
    const Pose pose = elevator::preset(level, goal);
    if (pose.arm_deg >= kTwoMoveBelowDeg) {
        mech::after(kLowAimFinishMs, [pose] { elevator::aim(pose); });
    }
}

/** Aims a wall pin at its level, delay_ms from now, in the background. */
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms) {
    const Pose pose = elevator::preset(level, goal);
    mech::after(delay_ms, [pose] { elevator::aim(pose); });
}

/** The center preload's swing onto the back stop, raise_cm over its height, delay_ms from now, in the background. */
void swing_slam_after(std::uint32_t delay_ms, double raise_cm) {
    mech::after(delay_ms, [raise_cm] {
        elevator::aim({mech::preload_lift_cm(Goal::Center) + raise_cm, 0.0}, mech::kBackStopSwing);
    });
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

/** The claw's reach for the free pins' claw drives: kFreePinShortIn more, so the robot stops that much short. */
float free_pin_reach() {
    return mech::claw_reach() + kFreePinShortIn;
}

}
