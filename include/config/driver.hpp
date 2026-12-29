#pragma once

#include <array>
#include <cstdint>

// Driver-control tuning: how the mechanisms answer the controller, and what the controller shows.
namespace config::driver {

// How often each driver-control task runs.
inline constexpr std::uint32_t kLoopMs = 20;

// Driver skills (the user, 2026-12-17): driver control first runs skills with no donut (autons::run_skills()), then
// hands over to the driver. It does this in every driver period, a match's included, so it must be false for
// matches.
inline constexpr bool kDriverRunsSkills = false;

// Side toggle power while Y is held (out of 127). Negative spins them the way Y has to.
inline constexpr int kSideTogglePower = -127;

// The lift's rest and carry heights are config::elevator's kRestLiftCm and kCarryLiftCm, shared with the autons. After
// the zero at driver start, and on every home with the claw open, it waits at the rest height. Closing the claw (L2 or
// X) raises it to at least the carry height kClampLiftDelayMs later, so the cup doesn't drag on the floor; opening it
// puts the lift back if nothing has moved it more than kClampStillThereCm since. Holding a piece at home, it stays at
// least at the carry height; closing the claw at home raises it there kCarryDelayMs later, once the claw has hold.
inline constexpr std::uint32_t kClampLiftDelayMs = 200;
inline constexpr double kClampStillThereCm = 0.9;
inline constexpr std::uint32_t kCarryDelayMs = 500;
// B homes, then opens the claw once the arm is on the hard stop and the lift is home, or after this long.
inline constexpr std::uint32_t kHomeReleaseTimeoutMs = 2000;
// After a score's raise, the elevator homes with the lift held up until the arm is back past vertical
// (config::elevator::kArmVerticalDeg), at most this long (the user, 2026-12-17: the lift may only drop once the arm
// reaches 180).
inline constexpr std::uint32_t kScoreLowerMaxMs = 1500;
// Right cycles the goal (alliance, neutral, center). Away from a stage it only shifts the lift, this much per goal.
inline constexpr double kGoalShiftCm = 7.0;
// Manual lift power: full up; down is capped by config::elevator::lift::kDownPower.
inline constexpr int kLiftUpPower = 127;

// Live preset tuning (R1+R2 held): each step moves the selected preset's lift kTuneLiftStepCm (Up / Down) or its arm
// kTuneArmStepDeg (right stick past kTuneStickThreshold; up raises the pin, which is a smaller angle), at most once per
// kTuneRepeatMs. The lift has no tune clamp. The back arm has no tune clamp. The front arm stays within the limits
// below.
inline constexpr double kTuneLiftStepCm = 0.5;
inline constexpr double kTuneArmStepDeg = 1.0;
inline constexpr int kTuneStickThreshold = 40;
inline constexpr std::uint32_t kTuneRepeatMs = 200;
// The front presets' arm tuning range: from just off the front hard stop to vertical.
inline constexpr double kTuneFrontArmMinDeg = 30.0;
inline constexpr double kTuneFrontArmMaxDeg = 180.0;
// L1 released within this of its press is a tap (front scoring); longer is a hold (back scoring).
inline constexpr std::uint32_t kTapMaxMs = 250;
// A front score (the user, 2026-12-28) opens the claw and leaves the arm and lift there, so the driver backs away. At
// kFrontSlamStage it slams first: the lift driven straight down at config::elevator::lift::kDownPower until it moves less
// than kFrontSlamStillCm in kFrontSlamStillMs (not checked for the first kFrontSlamMinMs, kFrontSlamMaxMs at most).
// A back score at kFrontSlamStage on the neutral goal slams too, as skills' preload (the user, 2026-12-29), if the arm is
// within kBackSlamArmDeg of its angle; then it goes on as any back score.
// On the neutral goal any slam is only kNeutralSlamCm down (the user, 2026-12-29), or less if it stalls.
inline constexpr int kFrontSlamStage = 1;
inline constexpr double kNeutralSlamCm = 5.0;
inline constexpr double kBackSlamArmDeg = 10.0;
inline constexpr double kFrontSlamStillCm = 0.1;
inline constexpr std::uint32_t kFrontSlamStillMs = 100;
inline constexpr std::uint32_t kFrontSlamMinMs = 150;
inline constexpr std::uint32_t kFrontSlamMaxMs = 1000;

// Two short buzzes when R1 / R2 select this stage, so the driver feels it without looking.
inline constexpr int kBuzzStage = 3;
inline constexpr const char* kStageRumble = "..";
// What Right buzzes for the goal it lands on, in Goal order: alliance nothing, neutral once, center (goal 0) a spam of
// buzzes, sent again every kGoalRumbleRepeatMs for as long as that goal stays selected (0: only on landing; the user,
// 2026-12-17). The controller seems to queue a pattern sent while one plays: 8 buzzes every 1000 ms piled up and ran on
// after leaving center, so a repeat must outlast its pattern, and a short pattern stops soon after. Leaving a
// repeating goal for one with no pattern sends kRumbleStop, in case a new pattern cuts the old one off.
// '.' is a short buzz, '-' a long one, ' ' a pause; at most 8 characters.
inline constexpr std::array<const char*, 3> kGoalRumbles{nullptr, ".", "..."};
inline constexpr std::array<std::uint32_t, 3> kGoalRumbleRepeatMs{0, 0, 900};
inline constexpr const char* kRumbleStop = " ";
// V5 motors halve their current limit at 55 C and keep cutting it as they heat further; the controller shows the
// hottest motor from here on.
inline constexpr double kMotorWarnC = 55.0;

}
