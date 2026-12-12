#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "config/driver.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/units.hpp"

namespace autons::match::astraea {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.
// Starts at the default's x, 1.5 in further up the wall, facing up the field (+Y) toward red goal 2: the preload scores
// from the front. (The default starts at 90, its back to the goal, because it backs in.)
constexpr float kStartX = 135.4f;
constexpr float kStartY = 73.5f;
constexpr float kStartHeading = -90.0f;

// The side toggles: the left spins at once, the right kRightToggleDelayMs later, kTogglesMs in all, before the drive.
constexpr std::uint32_t kTogglesMs = 400;
constexpr std::uint32_t kRightToggleDelayMs = 200;

// The preload, scored from the front onto red goal 2: the arm at 50 deg with the lift 2 in up, the claw driven over the
// goal's centre (moveClawTo by the claw's reach at that arm angle), then the lift down and the claw opens.
constexpr float kGoalX = 120.0f;
constexpr float kGoalY = 96.0f;
constexpr Pose kPreloadFrontPose{util::in_to_cm(2.0), 50.0};

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

void run() {
    telemetry::route("astraea");
    chassis.setPose(kStartX, kStartY, kStartHeading);
    grab_now();
    telemetry::mark(2001);
    subsystems::side_toggle::spin_staggered(config::driver::kSideTogglePower, kRightToggleDelayMs, kTogglesMs);
    telemetry::mark(2002);
    elevator::aim(kPreloadFrontPose);
    chassis.moveClawTo(kGoalX, kGoalY, claw_reach_at_arm, 2000, {.earlyExitRange = 0.5}); // claw over red goal 2
    chassis.waitUntilDone();
    telemetry::mark(2003);
    lift_to(0.0); // down onto the goal
    release_when_arrived();
    telemetry::mark(2004);
    // Stops here for now (2026-12-12).
}

}
