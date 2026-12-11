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
// clang-format off
inline constexpr std::array<Stage, 7> kStages{{
    {.on = {{{3.0, 308.5}, {8.095, 308.5}, {17.0, 308.5}}}, .raise = kRaise, .slow_finish = true}, // placeholder
    {.on = {{{20.0, 308.5}, {25.095, 308.5}, {34.0, 308.5}}}, .raise = kRaise},                    // placeholder
    {.on = {{{36.54, 308.5}, {5.635, 216.5}, {16.54, 223.5}}}, .raise = kRaise},                   // placeholder
    {.on = {{{15.8, 222.5}, {20.895, 222.5}, {29.8, 222.5}}}, .raise = kRaise},                    // placeholder
    {.on = {{{28.72, 223.5}, {33.815, 223.5}, {42.72, 223.5}}}, .raise = kHighRaise},              // placeholder
    {.on = {{{45.72, 223.5}, {50.815, 223.5}, {59.72, 223.5}}}, .raise = kHighRaise, .via_vertical = true}, // placeholder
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
