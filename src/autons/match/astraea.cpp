#include "autons/mechanism.hpp"
#include "autons/routine.hpp"
#include "config/driver.hpp"
#include "subsystems/side_toggle.hpp"
#include "util/angle.hpp"
#include "util/units.hpp"
#include <cmath>

namespace autons::match::astraea {

using namespace mech;

// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.
// Starts at the default's x, 1.5 in further up the wall, facing 180 (toward blue); red goal 2 is ahead and to its right.
constexpr float kStartX = 135.4f;
constexpr float kStartY = 73.5f;
constexpr float kStartHeading = 180.0f;

// The side toggles: the left spins at once, the right kRightToggleDelayMs later, kTogglesMs in all, before the drive.
constexpr std::uint32_t kTogglesMs = 400;
constexpr std::uint32_t kRightToggleDelayMs = 200;

// The preload, scored from the front onto red goal 2: the chainbar at 48 deg (was 50, then 45) with the lift 3 in up to hover, the claw
// driven over the goal's centre (moveClawTo by the claw's reach at that arm angle), then the lift down and the claw
// opens. kDropMs later the robot backs straight off kBackOffIn with the arm left up.
constexpr float kGoalX = 120.0f;
constexpr float kGoalY = 96.0f;
constexpr Pose kPreloadFrontPose{util::in_to_cm(3.0), 48.0};
// The drive in stops kStopShortIn further from the goal than the claw's reach (the claw 1.5 cm short of its centre).
constexpr float kStopShortIn = util::cm_to_in(1.5f);
constexpr std::uint32_t kDropMs = 350;
constexpr float kBackOffIn = 5.0f; // was 2.5

// Then the wall pin on the red wall beside red goal 2: the arm to kWallPinArmDeg (lift still down), moveClawTo by the
// claw's reach at that angle, clamp, stop.
constexpr float kWallPinX = 141.8f;
constexpr float kWallPinY = 96.0f;
constexpr double kWallPinArmDeg = 50.0; // was 60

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
    chassis.moveClawTo(kGoalX, kGoalY, [] { return claw_reach_at_arm() + kStopShortIn; }, 2000,
                       {.earlyExitRange = 0.5}); // claw over red goal 2, 1.5 cm short
    chassis.waitUntilDone();
    telemetry::mark(2003);
    lift_to(0.0); // down onto the goal
    release_when_arrived();
    telemetry::mark(2004);
    pros::delay(kDropMs);
    // Straight back off the goal, the arm still up (no home).
    const lemlib::Pose at = chassis.getPose();
    const float h = static_cast<float>(util::deg_to_rad(at.theta)); // facing h points along (cos h, -sin h)
    chassis.moveToPoint(at.x - kBackOffIn * std::cos(h), at.y + kBackOffIn * std::sin(h), 600, {.forwards = false});
    chassis.waitUntilDone();
    telemetry::mark(2005);
    elevator::aim({0.0, kWallPinArmDeg});
    chassis.moveClawTo(kWallPinX, kWallPinY, claw_reach_at_arm, 2000, {.earlyExitRange = 0.5}); // claw onto the wall pin
    grab_claw_near(kWallPinX, kWallPinY, claw_reach_at_arm);
    chassis.waitUntilDone();
    telemetry::mark(2006);
    // Clamped; stops here for now (2026-12-12).
}

}
