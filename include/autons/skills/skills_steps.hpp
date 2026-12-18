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

// The arm aims kLeaveLoaderMs after the robot leaves a loader (800, from new-new-robot 2026-12-15; was 450; skills with
// no donut times each loop's aim instead, loop_aim_ms), and kWallPinAimDelayMs after it leaves a wall pin; the center
// preload's back-stop swing starts kSlamSwingDelayMs into its drive.
inline constexpr std::uint32_t kLeaveLoaderMs = 800;
inline constexpr std::uint32_t kWallPinAimDelayMs = 500;
inline constexpr std::uint32_t kSlamSwingDelayMs = 350;
// Skills' last pin, onto goal 0 (skills_no_donut_mid), is carried this much over the center preload height, then
// slammed down onto the post before the claw opens (the user, 2026-12-17: 2 in, then 2 in more).
inline constexpr double kMidPinRaiseCm = util::in_to_cm(4.0);
// Its end (the user, 2026-12-18): no goal reset, the robot drives back at kMidPushPower (out of 127) from the slow
// drive's end to the end of the run. The slow drive stops at kMidSlowMs: in runs 650 / 652 the robot was against
// goal 0 0.56 / 0.35 s into it and sat still to its timeout (1.2 / 1.6 s), 0.65-1.25 s lost. A push at kMidPushPower
// until it stops (kMidPushMaxMs at most) seats it before the slam if the slow drive ended short.
inline constexpr int kMidSlowMs = 700;
inline constexpr int kMidPushPower = 50;
inline constexpr int kMidPushMaxMs = 800;
// Its slam drops the lift kMidSlamCm below where it carried the pin (mech::slam_preload's set depth), then the claw
// opens. About half the old slam (the user, 2026-12-18: "we can't slam to zero"): a stall slam drove it down until it
// stopped, and in run 698 nothing stopped it before the bottom (27.7 cm to 0 in ~0.3 s). 0.5 in deeper (the user,
// 2026-12-18): in run 736 the 14 cm drop met nothing and the pin was let go too high.
inline constexpr double kMidSlamCm = 14.0 + util::in_to_cm(0.5);
// Its score: as kSkillsSlammedScore, but the claw just lets go and the arm and lift stay put, since the robot goes
// nowhere after it (the user, 2026-12-18).
inline constexpr Score kSkillsLastPinScore{
    .drop_ms = 100, .lower_below_arm_deg = 0.0, .settle_ms = 100, .wait_ready = false, .stay = true};
// The claw's bite on a loader pin.
inline constexpr std::uint32_t kLoaderGripMs = 150;
// A loader grab (skills with no donut, the user 2026-12-16; pull_off_loader): after the push the claw closes and the
// robot backs straight off kLoaderBackOffIn at kLoaderBackOffSpeed without stopping (kLoaderBackOffMs at most), since
// the claw wraps around the loader; kLoaderLiftDelayMs after the close (kGoal2PinLiftDelayMs for the pin it carries
// to red goal 2) the lift goes up to config::elevator::kCarryLiftCm.
inline constexpr std::uint32_t kLoaderLiftDelayMs = 250;
// Each side's last loader grab (left loop 4's pin, carried to red goal 2 in the transition, and right loop 5's,
// carried to goal 0) is with the lift all the way down (the user, 2026-12-17), not at config::elevator::kRestLiftCm as
// the other grabs.
inline constexpr double kLastLoopGrabLiftCm = 0.0;
inline constexpr std::uint32_t kGoal2PinLiftDelayMs = 750;
inline constexpr float kLoaderBackOffIn = 2.0f;
inline constexpr float kLoaderBackOffSpeed = 25.0f;
inline constexpr int kLoaderBackOffMs = 1000;
// Skills with no donut's loops back from the loader into their goal at kLoaderExitSpeed at most (out of 127, ~34 in/s;
// the slow part too, under its entry_speed): the user, 2026-12-17, less backwards momentum out of the loader. At full
// speed they peaked at 40-46 in/s, and the slow part's entry_speed allows 80 (~38 in/s) at the low lifts, so in run 551
// the L3 back-in met goal 1 at 40 in/s and twisted 84 -> 101 deg on it. Run 552 (left loops only): all goal resets
// applied; the user then had the right loops capped too, as they had started to overshoot.
inline constexpr float kLoaderExitSpeed = 70.0f;
// The arm homes once the robot drives below this y.
inline constexpr float kHomeBelowY = 30.0f;
// The preloads go this much over mechanism's preload height.
inline constexpr double kSkillsPreloadRaiseCm = util::in_to_cm(0.5) + 6.5; // 1 cm more, then 5 more, then 1.5 less (the user, 2026-12-17)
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
inline constexpr std::uint32_t kSkillsDropMs = 200; // 200 again (the user, 2026-12-17)
inline constexpr double kSkillsRaiseCm = 11.0;
inline constexpr double kSkillsRaiseWaitFraction = 0.5;
inline constexpr double kSkillsLowerBelowArmDeg = 260.0;
inline constexpr std::uint32_t kSkillsReadyMaxMs = 350;

/**
 * A skills score that settles settle_ms (and, with wait_rocking, waits for the robot to stop rocking) first; without
 * hold_steady the claw opens once the arm and lift are in place, without waiting for the arm to hold steady.
 */
constexpr Score skills_score(std::uint32_t settle_ms, bool wait_rocking = false, bool hold_steady = true) {
    return {.drop_ms = kSkillsDropMs,
            .raise_cm = kSkillsRaiseCm,
            .lower_below_arm_deg = kSkillsLowerBelowArmDeg,
            .wait_rocking = wait_rocking,
            .settle_ms = settle_ms,
            .ready_max_ms = kSkillsReadyMaxMs,
            .hold_steady = hold_steady,
            .raise_wait_fraction = kSkillsRaiseWaitFraction};
}
inline constexpr Score kSkillsScore = skills_score(100);
inline constexpr Score kSkillsL3Score = skills_score(200);
inline constexpr Score kSkillsL5Score = skills_score(100, true);
// Skills with no donut's loop scores (the user, 2026-12-17: arrive, release, leave): the arm is already at its pose
// when the robot stops (loop_aim_ms), so the claw opens as soon as the goal reset ends, with no settle and no wait for
// the arm to hold steady (it rocks +-3.5 deg from the impact; the user: fine). Run 549 opened 0.66-1.34 s after the
// robot stopped. Goal 1's L3 loses kSkillsL3Score's 200 ms settle (the user's, 2026-12-04, no reason recorded).
inline constexpr Score kSkillsLoopScore = skills_score(0, false, false);
// Red goal 2's L4 (the right loop) isn't slammed; it settles (the user, 2026-12-18): the arm holds steady
// (kSkillsReadyMaxMs at most), the robot stops rocking (config::elevator::kSteadyTimeoutMs at most), then 200 ms more,
// so up to ~1.55 s from the reset to the claw opening, ~1.2 s more than the slam took (0.31 s from the stop, run 652).
// Run 652 finished the whole route at 55.3 s, so there is room.
inline constexpr Score kSkillsSettledScore = skills_score(200, true);
// Red goal 2's L5 (the second right loop) backs its last 12 in into the goal at this speed, not 35 (the user,
// 2026-12-17: it went in too fast and the arm swung too much; a 500 ms settle before the release was tried instead).
inline constexpr float kL5AllianceSlowSpeed = 25.0f;
// Goal 1's L2 (the first left loop) ends its back-in 0.75 in deeper than mech::kGoalBackInExitIn (the user,
// 2026-12-17): run 647 finished that drive in 0.6 s at 6.75 in.
inline constexpr float kGoal1L2ExitIn = 6.75f;

/**
 * When a skills-with-no-donut loop's arm aim starts, after the robot leaves the loader: so the arm is at its pose about
 * 150 ms before the robot stops at the goal (the user, 2026-12-17: arrive, release, leave; the 315 one holds short at
 * kLowAimHoldShortDeg short). Run 549, all at kLeaveLoaderMs (800): loader to stop 1.37 / 1.22 / 1.21 s for goal 1's L2 / L3 /
 * L4 and 1.36 / 1.49 s for red goal 2's L4 / L5; the arm took 1.07 s to swing to 315 (L2) and 0.74-0.80 s to 222,
 * finishing 0.11-0.50 s after the stop. Run 550: the 222 ones were in place 0.15-0.30 s before the stop.
 */
constexpr std::uint32_t loop_aim_ms(int level, Goal goal) {
    if (goal == Goal::Neutral) {
        return level <= 2 ? 150 : 300;
    }
    return level <= 4 ? 450 : 550;
}
// A low-angle score (arm 315: goal 1's L2 in the left loop and red goal 2's L2 in the transition) aims with the arm
// held at kLowAimHoldShortDeg short and the lift up, then swings the rest kLowAimFinishMs into the back-in's slow part
// (finish_held_aim). Run 550: aimed in one move, the arm was at 233 deg and the lift at 28.6 cm when the slow part
// braked the robot from 39 in/s, and it tipped back ~28 deg (stuck ~0.6 s, 5.5 in short of goal 1). The user,
// 2026-12-17: hold at 210-215, as the two-move swing's pause; 210 keeps more margin from the 233 that tipped. The
// braking eases after ~200 ms (39 to 25 in/s, runs 547/549) and 210 to 315 takes ~0.45 s, so the arm lands ~0.1 s
// after the robot stops (run 552: 0.06 s before it, with the back-in capped at kLoaderExitSpeed).
// Goal 2's L2 too (the user, after run 552: it rocked back ~10 deg with the arm swinging 110 -> 260 as it braked).
// The user, 2026-12-17: held kLowAimHoldShortDeg short of the score angle instead (295 for the 315s; was 210).
inline constexpr double kLowAimHoldShortDeg = 20.0;
inline constexpr std::uint32_t kLowAimFinishMs = 200;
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
// momentum, so slamming a little earlier catches it; 0.4 s earlier (400) was too much (run 549). Then 0.5 s later
// (the user, 2026-12-17: it slammed too early; was 640), so ~0.4 s after the goal reset instead of ~0.1 s before it.
inline constexpr std::uint32_t kNeutralSlamAtMs = 1140;
// That slam drops the lift this far below the preload's carry height (mech::slam_preload's set depth), about half of
// what it could go (the user, 2026-12-18: slam less). It was a stall slam: full power down until the lift stopped,
// from ~17.8 cm, so to the bottom if nothing stopped it first.
inline constexpr double kNeutralSlamCm = 9.0;
// The free pins' claw drives stop kFreePinShortIn short of the pin (free_pin_reach; the user, 2026-12-17: both
// overshot ~5 in, and odometry came back ~3 in behind after the (96, 96) leg).
inline constexpr float kFreePinShortIn = 4.0f;

const Score& goal1_score(int level);
void aim_score(int level, Goal goal, bool hold_low = false);
void aim_score_after(int level, Goal goal, std::uint32_t delay_ms, bool hold_low = false);
void finish_held_aim(int level, Goal goal);
void aim_wall_pin_after(int level, Goal goal, std::uint32_t delay_ms);
void swing_slam_after(std::uint32_t delay_ms, double raise_cm = 0.0);
void pull_off_loader(std::uint32_t lift_delay_ms);
float free_pin_reach();

}
