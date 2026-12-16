#pragma once

#include "subsystems/elevator/pose.hpp"
#include <array>
#include <cstdint>

// The driver's scoring stages, L1-L7: where the lift and arm go on each goal, and how each stage moves and scores.
// Retune them live (hold R1+R2): every step prints a line to paste in here.
namespace config::presets {

using subsystems::elevator::Pose;

// After the claw opens: the lift goes cm higher, at power_fraction of full power above L5's height, and the arm swings
// home once the lift is up or timeout_ms passes. L5 and L6 go further so the claw clears the taller stack.
struct Raise {
    double cm;
    std::uint32_t timeout_ms;
    float power_fraction;
};
inline constexpr Raise kRaise{11.0, 200, 0.75f};
inline constexpr Raise kHighRaise{26.0, 800, 0.90f};

struct Stage {
    // Where the lift and arm go on each goal, in Goal order: alliance, neutral, center.
    std::array<Pose, 3> on;
    Raise raise;
    // L6: the arm holds vertical until the lift is up (or kViaVerticalMaxMs passes), then swings back.
    bool via_vertical = false;
    // L7 scores in front: after the claw opens, the arm goes vertical and the lift comes down, and both stay there
    // until the driver homes.
    bool front = false;
    // L1: the arm's last 35 deg runs at 35% power.
    bool slow_finish = false;
};

// One row per stage, L1 to L7. Kept unformatted so each stage stays on one line.
// Tuned on the robot 2026-12-16: L2 and L3 up 0.75 in, L4 down 0.75 in, L5 and L6 up 1.25 in, and L4-L6's arm all at
// 219.3 (226.8 overshot; 211.8 fell short); then every lift height 1.5 in lower (everything overshot); then L1, L4 and
// L5 up 0.5 in and L2, L3 and L6 up 2.5 in, and L5 lifts kRaise after a score like L4, not kHighRaise. Before that,
// the following.
// Lift heights are real heights (config::elevator::lift::kSlackDeg): each is 3.92 cm under its 2026-12-12 value,
// which counted from the lift's rest at power-on with the rise 130.8 deg above it.
// L1-L6 (2026-12-12): the alliance column is from the bench stack run (run 321), in lift motor degrees over where the
// lift starts rising (33.33 per cm, 66 per in). L2-L5: where each was stacked, read with the lift still pushing down
// (136.8, 640.8, 33.6, 451.2), plus a cup-pin's height over a pin's (3.25 in), 1 in to float above, and the lift's 144
// of slack then. L1 is the preload's hover, its pin's bottom 1 in over the goal (186).
// L1-L3 score with the arm low, at the back limit; L4-L6 with it high (226.8), L4's 5 deg less (it swung 14-19 deg
// past and rested 8-17 past in driver runs 323 and 327). Neutral and center are the alliance heights plus the goals'
// risers (the manual: 2.52 and 5.52 in), not measured. L6 is L5 plus the L4-L5 step (its arm motor dropped out).
// 2026-12-16: L4-L7 lift heights 0.5 in (1.27 cm) lower.
// clang-format off
inline constexpr std::array<Stage, 7> kStages{{
    {.on = {{{3.04, 315.0}, {8.03, 315.0}, {13.97, 315.0}}}, .raise = kRaise, .slow_finish = true}, // placeholder: N C
    {.on = {{{21.29, 315.0}, {26.27, 315.0}, {32.22, 315.0}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{36.41, 315.0}, {41.40, 315.0}, {47.34, 315.0}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{8.04, 219.3}, {13.02, 219.3}, {18.96, 219.3}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{25.64, 219.3}, {30.63, 219.3}, {36.57, 219.3}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{43.24, 219.3}, {48.23, 219.3}, {54.17, 219.3}}}, .raise = kHighRaise, .via_vertical = true}, // placeholder
    {.on = {{{51.90, 159.5}, {56.99, 159.5}, {65.90, 159.5}}}, .raise = kRaise, .front = true},     // placeholder
}};
// clang-format on
inline constexpr int kTopStage = static_cast<int>(kStages.size());

// Every stage move, and a stage's lift-up after a score, is capped at this fraction of full power above L5's height.
inline constexpr float kStageLiftPowerFraction = 0.75f;
// How long after the claw opens the lift starts up.
inline constexpr std::uint32_t kRaiseDelayMs = 300;
// The longest L6's arm waits at vertical for the lift.
inline constexpr std::uint32_t kViaVerticalMaxMs = 3000;

}
