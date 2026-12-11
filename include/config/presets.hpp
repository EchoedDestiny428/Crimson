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
// L1-L6 (2026-12-12): the alliance column is from the bench stack run (run 321), in lift motor degrees over where the
// lift starts rising (130.8 over its rest at power-on; 33.33 per cm, 66 per in). L2-L5: where each was stacked, read
// with the lift still pushing down (136.8, 640.8, 33.6, 451.2), plus a cup-pin's height over a pin's (3.25 in), 1 in
// to float above, and the lift's 144 of slack. L1 is the preload's hover, its pin's bottom 1 in over the goal (186).
// L1-L3 score with the arm low, at the back limit; L4-L6 with it high (226.8), L4's 5 deg less (it swung 14-19 deg
// past and rested 8-17 past in driver runs 323 and 327). Neutral and center are the alliance heights plus the goals'
// risers (the manual: 2.52 and 5.52 in), not measured. L6 is L5 plus the L4-L5 step (its arm motor dropped out).
// clang-format off
inline constexpr std::array<Stage, 7> kStages{{
    {.on = {{{9.50, 315.0}, {14.49, 315.0}, {20.43, 315.0}}}, .raise = kRaise, .slow_finish = true}, // placeholder: N C
    {.on = {{{20.76, 315.0}, {25.75, 315.0}, {31.69, 315.0}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{35.88, 315.0}, {40.87, 315.0}, {46.81, 315.0}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{17.67, 221.8}, {22.66, 221.8}, {28.60, 221.8}}}, .raise = kRaise},                    // placeholder: N C
    {.on = {{{30.19, 226.8}, {35.18, 226.8}, {41.12, 226.8}}}, .raise = kHighRaise},                // placeholder: N C
    {.on = {{{42.72, 226.8}, {47.71, 226.8}, {53.65, 226.8}}}, .raise = kHighRaise, .via_vertical = true}, // placeholder
    {.on = {{{60.9, 159.5}, {65.995, 159.5}, {74.9, 159.5}}}, .raise = kRaise, .front = true},     // placeholder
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
