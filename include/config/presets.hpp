#pragma once

#include "subsystems/elevator/pose.hpp"
#include <array>
#include <cstdint>

// The driver's scoring stages, L1-L7: where the lift and arm go on each goal, and how each stage moves and scores.
// Retune them live (hold R1+R2): every step prints a line to paste in here.
namespace config::presets {

using subsystems::elevator::Pose;

// Neutral scoring uses the alliance pose plus this extra lift height. Retune it on Neutral (Up / Down); paste the
// printed NEUTRAL EXTRA line here. Tuned 2026-12-26 on front L2. Back L1 on
// Neutral and front L1-L6 on alliance were converted to the 2026-12-28 lift scale: the lift stops where it was tuned.
inline constexpr double kNeutralGoalExtraCm = 8.0;
// The same for the center goal, L1-L6 (8 and 14: the user, 2026-12-28).
inline constexpr double kCenterGoalExtraCm = 14.0;

// After the claw opens: the lift goes cm higher (neutral_extra_cm more on a neutral goal), at power_fraction of full
// power above L5's height, and the arm swings home once the lift is up or timeout_ms passes. L5 and L6 go further so
// the claw clears the taller stack. L6 on a neutral goal goes 5 cm further (the user, 2026-12-17), so 31 cm; its
// timeout 950 (was 800) leaves the ~0.9 s that takes at the lift's ~35 cm/s.
struct Raise {
    double cm;
    std::uint32_t timeout_ms;
    float power_fraction;
    double neutral_extra_cm = 0.0;
};
inline constexpr Raise kRaise{11.0, 200, 0.75f};
inline constexpr Raise kHighRaise{26.0, 950, 0.90f, 5.0};
// Back L1 (the user, 2026-12-30): no raise. After kRaiseDelayMs only the arm swings home; the lift stays put until the
// arm is past vertical, then comes down.
inline constexpr Raise kNoRaise{0.0, 0, 0.75f};

struct Stage {
    // Where the lift and arm go on each goal, in Goal order: alliance, neutral, center. Neutral lift is the alliance
    // lift plus the live extra, except back L1, L3 and L7, which keep their own stored Neutral poses.
    std::array<Pose, 3> on;
    Raise raise;
    // L3 and L6: the arm mustn't come down before the lift is up. A high arm (L6) holds vertical until it is (or
    // kViaVerticalMaxMs passes), then swings back; a low arm (L3) swings in one move and holds only for a late lift
    // (kLateCheckDeg).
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
// L5 up 0.5 in and L2, L3 and L6 up 2.5 in, and L5 lifts kRaise after a score like L4, not kHighRaise; then L4-L6
// 0.5 in more. L3 on the neutral goal (goal 1) is the lift at 0 and the arm at L4-L6's 219.3, the user's pose, not
// the alliance height plus the riser. Then the arm at 222 wherever it was 219.3, neutral L3-L6 and alliance L4-L6
// up 0.75 in; L1 and L2 on every goal and alliance L3 (the low-angle scores) 1 in more. Then L4 and L5 up 0.5 in
// (1.27 cm) on every goal (2026-12-17); then alliance L2 0.5 in lower (1.27 cm; 23.83 -> 22.56; the user,
// 2026-12-17, alliance only). Before that, the following.
// Neutral L3 is on the high arm again (the user, 2026-12-31; it went to the low arm with the presets of 2026-12-26):
// 4.9 cm puts the claw where the low arm at 46.95 cm did, worked out from the arm's length, not tuned.
// The high arm is 217 on neutral L3-L6 and alliance L4-L6 (the user, 2026-12-31, on the robot; was 222), the lifts left
// as they were: the claw is 1.6 cm higher and 2 cm nearer the pivot. Center stays 222, not tuned.
// Alliance L3-L6 are where the user pushed the lift down to by hand, as the controller read (runs 27-28, 2026-12-31).
// Lift heights are real heights (config::elevator::lift::kSlackDeg): each is 3.92 cm under its 2026-12-12 value,
// which counted from the lift's rest at power-on with the rise 130.8 deg above it.
// L1-L6 (2026-12-12): the alliance column is from the bench stack run (run 321), in lift motor degrees over where the
// lift starts rising (33.33 per cm, 66 per in). L2-L5: where each was stacked, read with the lift still pushing down
// (136.8, 640.8, 33.6, 451.2), plus a cup-pin's height over a pin's (3.25 in), 1 in to float above, and the lift's 144
// of slack then. L1 is the preload's hover, its pin's bottom 1 in over the goal (186).
// L1-L3 score with the arm low, at the back limit; L4-L6 with it high (226.8), L4's 5 deg less (it swung 14-19 deg
// past and rested 8-17 past in driver runs 323 and 327). Neutral and center are the alliance heights plus the goals'
// risers (the manual: 2.52 and 5.52 in), not measured. L6 is L5 plus the L4-L5 step (its arm motor dropped out).
// ===== BACK presets: HOLD L1 on the controller. R1+R2 prints these rows as PRESET. =====
// clang-format off
inline constexpr std::array<Stage, 7> kStages{{
    {.on = {{{12.5, 315.0}, {8.52, 325.0}, {7.49 + kCenterGoalExtraCm, 315.0}}}, .raise = kNoRaise}, // L1 Neutral tuned 2026-12-26; C placeholder
    {.on = {{{22.06, 315.0}, {22.06 + kNeutralGoalExtraCm, 315.0}, {22.06 + kCenterGoalExtraCm, 315.0}}}, .raise = kRaise},                    // C placeholder
    {.on = {{{39.00, 320.0}, {4.9, 217.0}, {38.95 + kCenterGoalExtraCm, 315.0}}}, .raise = kRaise, .via_vertical = true},  // C placeholder
    {.on = {{{11.5, 217.0}, {13.0 + kNeutralGoalExtraCm, 217.0}, {13.75 + kCenterGoalExtraCm, 222.0}}}, .raise = kRaise},                    // C placeholder
    {.on = {{{28.5, 217.0}, {29.0 + kNeutralGoalExtraCm, 217.0}, {31.36 + kCenterGoalExtraCm, 222.0}}}, .raise = kRaise},                    // C placeholder
    {.on = {{{46.0, 217.0}, {45.5 + kNeutralGoalExtraCm, 217.0}, {47.69 + kCenterGoalExtraCm, 222.0}}}, .raise = kHighRaise, .via_vertical = true},
    {.on = {{{53.17, 159.5}, {58.26, 159.5}, {67.17, 159.5}}}, .raise = kRaise, .front = true},     // placeholder
}};
// clang-format on
// The highest stage that can be selected. L7 is impossible for now (the user, 2026-12-28): the lift can't get that high
// with its slack. Its rows stay for when it can; then this is 7 again.
inline constexpr int kTopStage = 6;
static_assert(kTopStage <= static_cast<int>(kStages.size()));

// Front scoring (the user, 2026-12-17): a tap of L1 sends the selected stage to its front preset on the current goal,
// L1-L7; in Goal order: alliance, neutral, center. L7 is its back row (it already scores in front; the user,
// 2026-12-18). L1-L6 were worked out from the back table: the pin always hangs straight down, so only the claw's
// place counts. The back aligner's centre is 6.4 in behind the arm pivot and the front's 8.25 in ahead; each front
// pose puts the claw as far from its post, and at the same height, as its back pose does (that pose's own claw offset
// kept: 4.25 cm at 315, 3.15 at 222), with the arm on the matching side: back 315 (the lift does the height) -> front
// 35.2, back 222 (the high chain bar) -> front 142.1. Placeholders until tuned on the robot (R1+R2 at a front preset
// prints the row).
// Every one raised 11 cm, then L2 2 down, L3 3 up, L4 6 down, L5 2 down and L6 3 up (the user, 2026-12-28).
// L1 scores with a slam (config::driver::kFrontSlamStage).
// Alliance and neutral tuned on the robot 2026-12-31 (the user; neutral follows alliance), center not. At L1-L3 the pin
// still leans on the open claw after a front score, so the robot has to back off about 1.5 in before the arm goes home.
// ===== FRONT presets: TAP L1 on the controller. R1+R2 prints these rows as FRONT. =====
// clang-format off
inline constexpr std::array<std::array<Pose, 3>, 7> kFrontStages{{
    {{{13.3, 41.4}, {13.3 + kNeutralGoalExtraCm, 41.4}, {15.00 + kCenterGoalExtraCm, 38.0}}},  // L1 slams
    {{{20.0, 53.6}, {20.0 + kNeutralGoalExtraCm, 53.6}, {24.36 + kCenterGoalExtraCm, 45.0}}},  // L2
    {{{36.4, 54.4}, {36.4 + kNeutralGoalExtraCm, 54.4}, {42.17 + kCenterGoalExtraCm, 45.0}}},  // L3
    {{{8.5, 145.0}, {8.5 + kNeutralGoalExtraCm, 145.0}, {11.24 + kCenterGoalExtraCm, 159.5}}},  // L4: recheck, the claw sits 2-3 cm low
    {{{26.9, 158.0}, {26.9 + kNeutralGoalExtraCm, 158.0}, {27.96 + kCenterGoalExtraCm, 159.5}}},  // L5
    {{{42.6, 160.4}, {42.6 + kNeutralGoalExtraCm, 160.4}, {44.67 + kCenterGoalExtraCm, 159.5}}},  // L6
    {{{64.17, 159.5}, {72.26, 159.5}, {78.17, 159.5}}},  // L7 impossible for now: the lift can't reach it (kTopStage)
}};
// clang-format on
static_assert(kFrontStages.size() == kStages.size());
// A front preset's target_stage() is its stage plus this, so it reads apart from the back stages.
inline constexpr int kFrontStageOffset = 10;

// Every stage move, and a stage's lift-up after a score, is capped at this fraction of full power above L5's height.
inline constexpr float kStageLiftPowerFraction = 0.75f;
// How long after the claw opens the lift starts up.
inline constexpr std::uint32_t kRaiseDelayMs = 300;
// The longest L6's arm waits at vertical for the lift.
inline constexpr std::uint32_t kViaVerticalMaxMs = 3000;
// L3's low arm (the user, 2026-12-31: one swing, like L2): if the lift is still more than kLateLiftCm short as the arm
// passes kLateCheckDeg, the arm holds at kLateHoldDeg, with the claw behind and above the stack, until the lift is
// within kLateGoCm. From runs 25-41: an on-time lift costs nothing, and without the hold a slow or binding one would
// bring the claw in up to 4 cm low.
inline constexpr double kLateCheckDeg = 268.0;
inline constexpr double kLateLiftCm = 8.0;
inline constexpr double kLateHoldDeg = 285.0;
inline constexpr double kLateGoCm = 5.0;

}
