#pragma once

#include "autons/routine.hpp"
#include "config/presets.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "util/wait.hpp"
#include <cstdint>
#include <functional>

// Elevator, claw and side-toggle steps shared by the autons (the match auton and skills). Autons score at the driver's
// presets (elevator::preset()); every other pose here is what the lift and arm are told. Each function is documented in
// mechanism.cpp.
namespace autons::mech {

using subsystems::elevator::Aim;
using subsystems::elevator::Goal;
using subsystems::elevator::Pose;
using util::wait_until;

// A goal back-in's last drive ends this far from the goal's centre (its earlyExitRange), then setPoseFromGoal's push
// seats it at 7.17 in. 7.5 (the user, 2026-12-17; was 8): the drive carries it further in, so the slow constant-power
// push only covers the last ~0.3 in. 6.75 everywhere (run 647) left goal 1's L3 and L4 back-ins pushing against the
// goal for their full 1.6 s timeout and the (96, 96) L2 onto red goal 2 for ~1 s; only goal 1's L2 keeps it
// (skills::kGoal1L2ExitIn). Under 7.17 a drive only ends if odometry reads past the seat.
inline constexpr float kGoalBackInExitIn = 7.5f;
// Skills runs 60 s; drop_at_deadline() drops the last pin before then.
inline constexpr std::uint32_t kSkillsRunMs = 60000;
// The 15 s match autons don't move before this far into the auton (the user: required; it was their opening 0.8 s
// wait). toggle_start() holds its turn until then.
inline constexpr std::uint32_t kMatchStillMs = 800;

// score(): the claw stays open this long before the arm moves.
inline constexpr std::uint32_t kDropMs = 100;
// grab_now() / grab_wait(): how long the claw takes to bite.
inline constexpr std::uint32_t kGripMs = 150;

// The arm's angle for a wall pin: lifted off its front hard stop so the claw clears the pin's holder.
inline constexpr double kWallPinArmDeg = 32.5;

// The preload: its lift over an alliance goal (a real height: 7.5 cm from the lift's rest before 2026-12-15), the
// extra over a neutral and a center goal, its arm angle, and its swing.
inline constexpr double kPreloadLiftCm = 3.58;
inline constexpr double kNeutralGoalExtraCm = config::presets::kNeutralGoalExtraCm;
inline constexpr double kCenterGoalExtraCm = config::presets::kCenterGoalExtraCm;
inline constexpr double kPreloadArmDeg = 312.5; // 1.5 deg more (the user, 2026-12-17; was 311)
inline constexpr float kPreloadSwingDegPerS = 280.0f;
inline constexpr Aim kPreloadSwing{.steady_deg_per_s = kPreloadSwingDegPerS};
inline constexpr Aim kBackStopSwing{.steady_deg_per_s = kPreloadSwingDegPerS, .onto_back_stop = true};
// A goal back-in's slow part runs at entry_speed(the lift height it carries the piece at): the stop's jolt goes like
// speed^2 * height, so 1 / speed^2 runs in a straight line from kEntryLowSpeed at kEntryLowLiftCm (the skills preload
// swing, kPreloadLiftCm + 0.5 in) to kEntryHighSpeed at kEntryHighLiftCm (alliance L6), clamped between the two.
inline constexpr double kEntryLowLiftCm = 4.85;
inline constexpr float kEntryLowSpeed = 80.0f;
inline constexpr double kEntryHighLiftCm = 38.80;
inline constexpr float kEntryHighSpeed = 40.0f;
// A high swing in two moves so it doesn't overshoot or jerk the robot: vertical first, then once the lift is 75% up
// and 100 ms more, on at a steady 120 deg/s.
inline constexpr Aim kTwoMoveSwing{.via_arm_deg = 180.0,
                                   .via_lift_fraction = 0.75,
                                   .via_hang_ms = 100,
                                   .via_swing_deg_per_s = 120.0f,
                                   .via_timeout_ms = 3000};
// A high level at the low angle (L3 at 315): the arm waits at vertical until the lift is 90% up, then swings on at a
// steady 200 deg/s. In one move the arm got there first and went in under the goal's top (runs 525 and before).
inline constexpr Aim kLiftFirstSwing{.via_arm_deg = 180.0,
                                     .via_lift_fraction = 0.9,
                                     .via_hang_ms = 0,
                                     .via_swing_deg_per_s = 200.0f,
                                     .via_timeout_ms = 3000};

// How score() scores: the claw opens once the arm is steady (or pressed on its back stop) and the lift has arrived.
struct Score {
    // Claw open -> the arm moves.
    std::uint32_t drop_ms = kDropMs;
    // First, the lift this much lower onto the post.
    double push_down_cm = 0.0;
    // After the drop, the lift this much up (skipped at the low angle, arm past 270).
    double raise_cm = 0.0;
    // The lift is held up until the arm swings back past this; 0 moves the lift and arm together.
    double lower_below_arm_deg = 180.0;
    // > 0: the arm parks here instead of homing.
    double park_arm_deg = 0.0;
    // Also wait for the robot to stop rocking first.
    bool wait_rocking = false;
    // Then this much longer before the claw opens.
    std::uint32_t settle_ms = 0;
    // Wait for the arm to hold steady first (wait_ready); false after a slam, which has seated the pin already.
    bool wait_ready = true;
    // wait_ready gives up after this long.
    std::uint32_t ready_max_ms = 1500;
    // wait_ready also waits for the arm to hold steady; false opens once the arm and lift are in place, rocking or not.
    bool hold_steady = true;
    // The arm swings home once the lift is this fraction of the way up its raise; 1 waits for the lift to arrive.
    double raise_wait_fraction = 1.0;
    // > 0: the arm swings home this long after the raise starts, instead of at raise_wait_fraction.
    std::uint32_t raise_wait_ms = 0;
    // > 0: after the drop, the robot backs straight off this far (in) before the arm and lift move. A front score at
    // L1-L3 needs it: the pin still leans on the open claw (the user, 2026-12-31: about 1.5 in).
    double back_off_in = 0.0;
    // After the drop, the arm and lift stay where they are: no raise, no home (a run's last pin).
    bool stay = false;
};
inline constexpr Score kPreloadScore{.drop_ms = 350, .lower_below_arm_deg = 0.0};
inline constexpr Score kCupPin1Score{.drop_ms = 75};
inline constexpr Score kCupPin2Score{.drop_ms = 100, .lower_below_arm_deg = 260.0};

bool lift_arrived();
bool arrived();
void lift_to(double cm);
void after(std::uint32_t delay_ms, std::function<void()> fn);

void grab_now();
void grab_wait(bool carry = true);
void grab_near(float x, float y, float (*reach)() = nullptr);
void drive_straight(float in, int timeout_ms, lemlib::MoveToPointParams params = {});
float claw_reach();
float claw_reach_at_arm();
void wait_claw_low();
void wait_arm_forward();
void home_when_below_y(float y);

void score(const Score& how = {});
void release_when_arrived();

void raise_for_wall_pin(double arm_deg = kWallPinArmDeg, double lift_cm = 0.0);
void flick_side_toggles();
void toggle_start(float turn_deg, std::uint32_t still_ms = 0);
void drop_at_deadline(std::uint32_t end_ms);

double preload_lift_cm(Goal goal);
float entry_speed(double lift_cm);
void swing_preload(double lift_cm);
bool preload_ready();
void slam_preload(double drop_cm = 0.0);
void slam_preload_after(std::uint32_t delay_ms, double drop_cm = 0.0);
void stop_auton();

}
