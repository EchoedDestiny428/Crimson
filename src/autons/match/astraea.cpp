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

// Every claw target is kLeftIn to the robot's left of the spot (as it drives in), so the claw's edge scrapes it.
constexpr float kLeftIn = 1.0f;

struct Target {
    float x;
    float y;
};

/** (x, y) moved kLeftIn to the left of the robot's line to it, from where the robot is now. */
Target left_of(float x, float y) {
    const lemlib::Pose at = chassis.getPose();
    const float dx = x - at.x;
    const float dy = y - at.y;
    const float length = std::hypot(dx, dy);
    if (length < 1e-3f) {
        return {x, y};
    }
    return {x - kLeftIn * dy / length, y + kLeftIn * dx / length}; // (-dy, dx) is to the left of (dx, dy)
}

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
    const Target goal = left_of(kGoalX, kGoalY);
    chassis.moveClawTo(goal.x, goal.y, [] { return claw_reach_at_arm() + kStopShortIn; }, 2000,
                       {.earlyExitRange = 0.5}); // claw over red goal 2, 1.5 cm short, 1 in left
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
    const Target pin = left_of(kWallPinX, kWallPinY);
    chassis.moveClawTo(pin.x, pin.y, claw_reach_at_arm, 2000, {.earlyExitRange = 0.5}); // claw onto the wall pin, 1 in left
    grab_claw_near(pin.x, pin.y, claw_reach_at_arm);
    chassis.waitUntilDone();
    telemetry::mark(2006);
    // Clamped; stops here for now (2026-12-12).
}

}
