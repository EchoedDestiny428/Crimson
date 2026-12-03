#pragma once

#include "autons/routine.hpp"
#include "pros/rtos.hpp"
#include <cstdint>

// Elevator, claw and side-toggle steps shared by the autons. PointWeaver's generated code is pasted around calls to
// these (the match auton and skills), so the names stay short.
namespace autons::mech {

inline constexpr std::uint32_t kDropMs = 100; // claw open -> the arm homes (the scored pin falls clear first); was 150
inline constexpr std::uint32_t kGripMs = 150; // claw closed -> it has the pin
inline constexpr double kStillRpm = 10.0;     // the arm counts as still under this

// Block until `done` or timeout_ms.
template <typename Done> void wait_until(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    while (!done() && pros::millis() - start < timeout_ms) {
        pros::delay(10);
    }
}

// Block until `done` has stayed true for hold_ms, or timeout_ms.
template <typename Done> void wait_held(Done done, std::uint32_t hold_ms, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    std::uint32_t since = 0;
    while (pros::millis() - start < timeout_ms) {
        const std::uint32_t now = pros::millis();
        if (done()) {
            if (since == 0) {
                since = now == 0 ? 1 : now;
            }
            if (now - since >= hold_ms) {
                return;
            }
        } else {
            since = 0;
        }
        pros::delay(10);
    }
}

bool lift_arrived();  // the lift within 1.5 cm of its target
bool arrived();       // lift arrived and the arm within 4 deg of its target
bool arrived_still(); // arrived, with the arm under kStillRpm
void lift_to(double cm);

void grab_now();  // close the claw; 150 ms later, if the arm is low, lift to the auton carry height
void grab_wait(); // close the claw, wait kGripMs, then lift to the auton carry height
// During the drive to a free-standing pin at (x, y): the lift to 0 within 6 in, then grab_now() within 1 in (or when
// the drive ends).
void grab_near(float x, float y);
void wait_arrived(std::uint32_t timeout_ms);
// Until the claw is low enough to drive at the next pin: the arm under 45 deg and the lift arrived (or still), 1.2 s
// at most.
void wait_claw_low();
// Home the arm holding the lift where it is until the arm is past straight up (so the claw doesn't come down onto
// the pin it just scored), then the lift to 0.
void home_then_lower();
// The arm steady at its pose for 100 ms (within a 2 deg band, not by its speed), then (push_down_cm > 0) the lift that much lower onto the post, as the preload
// does, open the claw, drop_ms, then home_then_lower().
void score(std::uint32_t drop_ms = kDropMs, double push_down_cm = 0.0);
void release_when_arrived(); // the arm steady at its pose for 100 ms, then open the claw (the last score: no home)
// score() but, instead of homing, the arm only swings to park_arm_deg (skills: 135, forward with the claw up high, so
// that near a wall the chain bar stays above it), and the lift drops to 0 once the arm is past straight up (not onto
// the pin it just scored). Home later, e.g. with home_then_lower_after(), once clear of the wall.
void score_and_park(double park_arm_deg, double push_down_cm = 0.0, std::uint32_t drop_ms = kDropMs,
                    double raise_cm = 0.0);
// The driver's score (2026-12-03): the arm steady, open, drop_ms, the lift up raise_cm (until within 1.5 cm of it, or
// kRaiseMaxMs), then home the arm and lift together. Returns once the home starts. At the low angle (arm past 270) there
// is no lift-up, here or in score_and_park(): it homes (parks) right after drop_ms.
void score_raise_home(std::uint32_t drop_ms, double raise_cm);
void home_then_lower_after(std::uint32_t delay_ms); // home_then_lower() delay_ms from now, in the background
void raise_for_wall_pin();   // the arm up off its hardstop to 29 deg: the claw ~1.8 cm forward, ~0.9 cm up
// The two side toggles: 120 deg up, 135 down, 135 up each, both at the same time and speed, in the background.
void flick_side_toggles();

// The preload (the match auton's, run 120 on): hover 25 deg short of the arm's back hard stop on the back-in
// (preload_hover, skills), swing to the preload pose on the goal (swing_preload), then during the donut push the lift
// down onto the post, open the claw once the arm is steady there and home (score_preload). Since 2026-12-01 the pose is
// ~10 deg higher than the back hard stop (~312 deg instead of ~321), so the arm holds it by PID instead of pressing into
// the stop. Lift heights are for an alliance goal; a neutral goal is kNeutralGoalExtraCm taller, so add it to both
// (skills' goal 1a).
inline constexpr double kPreloadLiftCm = 7.5;       // the swing and hover, over an alliance goal
// The match preload's one steady swing (no hover stop): ~1.1 s for the ~286 deg, so it lands about
// as the robot re-seats on goal 2 (the old hover swing reached 290 at ~0.93 s, then waited 0.3-0.4 s mid air).
inline constexpr float kPreloadSwingDegPerS = 280.0f;
inline constexpr double kNeutralGoalExtraCm = 6.4;  // neutral goal 14.65 cm vs alliance 8.25 cm (new-robot's constants)
macros::Pose preload_hover(double lift_cm);
// The arm to the preload pose and the lift to lift_cm: one steady swing at max_speed_deg_s with no slow finish (the
// match), or the fast swing (0, skills: from the hover). Returns at once.
void swing_preload(double lift_cm, float max_speed_deg_s = 0.0f);
bool preload_ready(); // the lift and arm arrived (arrived())
void score_preload(double push_to_cm); // lift to push_to_cm, then the arm steady (wait_steady), open, 400 ms, home

}
