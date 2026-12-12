#pragma once

#include "subsystems/elevator/pose.hpp"
#include <array>
#include <cstdint>

// The driver's scoring stages, L1-L7: where the lift and arm go on each goal. Measure them with the bench stack run
// (config::bench, bench/seat_test.cpp).
namespace config::presets {

using subsystems::elevator::Pose;

struct Stage {
    // Where the lift and arm go on each goal, in Goal order: alliance, neutral, center.
    std::array<Pose, 3> on;
};

// One row per stage, L1 to L7. Kept unformatted so each stage stays on one line.
// L1-L6 (2026-12-12): the alliance column is from the bench stack run (run 321), in lift motor degrees over where the
// lift starts rising (130.8 over its power-on zero; 33.33 per cm, 66 per in). L2-L5: where each was stacked, read with
// the lift still pushing down (136.8, 640.8, 33.6, 451.2), plus a cup-pin's height over a pin's (3.25 in), 1 in to
// float above, and the lift's 144 of slack. L1 is the preload's hover, its pin's bottom 1 in over the goal (186).
// L1-L3 score with the arm low, at the back limit (the bench's bottom
// scoring, 323.6, is past it); L4-L6 with it high (226.8), L4's 5 deg less (it swung 14-19 deg past and rested 8-17
// past in runs 323 and 327). Neutral and center are the alliance heights plus the goals' risers (the manual: 2.52 and
// 5.52 in), not measured. L6 is L5 plus the L4-L5 step (its arm motor dropped out on the bench). L7 (scored in front)
// is unchanged, and driver control stops at config::driver::kTopStage for now.
// clang-format off
inline constexpr std::array<Stage, 7> kStages{{
    {.on = {{{9.50, 315.0}, {14.49, 315.0}, {20.43, 315.0}}}},                        // placeholder: N C
    {.on = {{{20.76, 315.0}, {25.75, 315.0}, {31.69, 315.0}}}},                       // placeholder: N C
    {.on = {{{35.88, 315.0}, {40.87, 315.0}, {46.81, 315.0}}}},                       // placeholder: N C
    {.on = {{{17.67, 221.8}, {22.66, 221.8}, {28.60, 221.8}}}},                       // placeholder: N C
    {.on = {{{28.92, 226.8}, {33.91, 226.8}, {39.85, 226.8}}}},                       // placeholder: N C. 0.5 in lower (2026-12-12)
    {.on = {{{50.34, 226.8}, {55.33, 226.8}, {61.27, 226.8}}}},                       // placeholder. 3 in higher (2026-12-12)
    {.on = {{{60.9, 159.5}, {65.995, 159.5}, {74.9, 159.5}}}},                        // placeholder
}};
// clang-format on
inline constexpr int kTopStage = static_cast<int>(kStages.size());

// A stage move sends the lift first; the arm swings once the lift is at the stage's height, or after this long.
inline constexpr std::uint32_t kLiftFirstMaxMs = 3000;

}
