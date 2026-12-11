#include "autons/routine.hpp"
#include "pros/rtos.hpp"
#include <array>
#include <cmath>
#include <cstdint>

// Donut bench: the plain donut against DonutParams::kP / kD, before any path uses
// them. Seat the robot backed onto the goal (the goal in the hole) at the start heading, elevator home; nothing here
// moves the elevator. Each donut turns ~90 deg, alternating start heading -> +90 and back, the settings interleaved
// (A B C D E A B C D E ...) so battery and tile wear spread over all of them.
//
// Marks: base + 100 * setting (0 = A) + 10 * repeat, then +1 right before the donut, +2 when it ended, +3 after the
// 600 ms coast. Goal 2: base 2000 (A's first donut is 2001-2003, E's last 2421-2423). Goal 1a: base 3000.
namespace autons::donut_bench {

namespace {

constexpr float kSeatIn = 7.17f;
constexpr int kHoldPower = 40;
constexpr int kTimeoutMs = 1500;
constexpr std::uint32_t kCoastMs = 600;
constexpr int kRepeats = 3;

struct Bench {
    const char* route;
    float goal_x;
    float goal_y;
    float start_heading;
    int mark_base;
};

// Red goal 2 the way p1 leaves it: backed in from below, facing heading 90 (as the match auton starts).
constexpr Bench kGoal2{"donut bench", 120.0f, 96.0f, 90.0f, 2000};
// Neutral goal 1a the way p7 leaves it: backed in from above, facing heading -90.
constexpr Bench kGoal1a{"donut bench 1a", 120.0f, 48.0f, -90.0f, 3000};

// A (today), B (exit 9), C (own PD 40 / 200, exit 2), D (C, kD 180), E (C, kD 240).
constexpr std::array<crimson::DonutParams, 5> kGoal2Settings{{
    {.forwards = false, .earlyExitRange = 6, .minInner = 25, .stallInner = 100},
    {.forwards = false, .earlyExitRange = 9, .minInner = 25, .stallInner = 100},
    {.forwards = false, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 200},
    {.forwards = false, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 180},
    {.forwards = false, .earlyExitRange = 2, .stallInner = 100, .kP = 40, .kD = 240},
}};

// A, C and E (E won on goal 2), at 127/25 like every goal. Marks: setting 0 = A, 1 = C, 2 = E.
constexpr std::array<crimson::DonutParams, 3> kGoal1aSettings{
    {kGoal2Settings[0], kGoal2Settings[2], kGoal2Settings[4]}};

/**
 * Seats the robot on the bench's goal, then runs every setting kRepeats times, interleaved, each donut turning ~90 deg
 * (alternating start heading -> +90 and back), with marks before, after and 600 ms after each. Facing heading h points
 * along (cos h, -sin h).
 */
template <std::size_t N>
void run_bench(const Bench& bench, const std::array<crimson::DonutParams, N>& settings) {
    telemetry::route(bench.route);
    const float h = lemlib::degToRad(bench.start_heading);
    chassis.setPose(bench.goal_x + kSeatIn * std::cos(h), bench.goal_y - kSeatIn * std::sin(h), bench.start_heading);

    int index = 0;
    for (int repeat = 0; repeat < kRepeats; ++repeat) {
        for (std::size_t setting = 0; setting < N; ++setting, ++index) {
            const float target = index % 2 == 0 ? bench.start_heading + 90.0f : bench.start_heading;
            const int mark = bench.mark_base + 100 * static_cast<int>(setting) + 10 * repeat;
            chassis.setPoseFromGoal(bench.goal_x, bench.goal_y, {.distance = kSeatIn, .holdPower = kHoldPower});
            telemetry::mark(mark + 1);
            chassis.donut(target, kTimeoutMs, settings[setting]);
            chassis.waitUntilDone();
            telemetry::mark(mark + 2);
            pros::delay(kCoastMs);
            telemetry::mark(mark + 3);
        }
    }
}

}

/** Brakes the drive between motions. */
void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

/** The bench on red goal 2, settings A-E. */
void run() {
    run_bench(kGoal2, kGoal2Settings);
}

/** The bench on goal 1a, settings A, C and E. */
void run_1a() {
    run_bench(kGoal1a, kGoal1aSettings);
}

}
