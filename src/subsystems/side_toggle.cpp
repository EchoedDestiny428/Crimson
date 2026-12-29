#include "subsystems/side_toggle.hpp"
#include "config/controls.hpp"
#include "config/driver.hpp"
#include "config/ports.hpp"
#include "devices.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace subsystems::side_toggle {

namespace {

// flick(): each toggle goes kFlickFirstUpDeg up from where it rests, then strokes kFlickStrokeDeg down and back up, at
// kFlickRpm. A stroke ends within kFlickDoneDeg of its target or after kFlickStrokeMaxMs; the whole flick after
// kFlickMaxMs (twice that in turn). Positions are motor degrees, 4 per toggle degree: 120 up, 150 down, 150 up (the user, 2026-12-16, to
// clip the double toggle; was 135 down and up). A 540 stroke took ~0.3 s in runs 534-535.
constexpr double kFlickFirstUpDeg = 480.0;
constexpr double kFlickStrokeDeg = 600.0;
constexpr double kFlickDoneDeg = 30.0;
constexpr std::int32_t kFlickRpm = 200;
constexpr std::uint32_t kFlickStrokeMaxMs = 500;
constexpr std::uint32_t kFlickMaxMs = 1600;
constexpr std::uint32_t kFlickPollMs = 5;

bool spinning = false;
// Whether the last flick has finished its down stroke on both toggles (or given up).
std::atomic<bool> down_done{true};
// Whether the last flick has finished all its strokes (or given up).
std::atomic<bool> all_done{true};

// One side toggle's three strokes (up, down, up), stepped by update() from the flick's loop.
struct Strokes {
    pros::Motor motor;
    std::array<double, 3> targets{};
    std::size_t step = 0;
    bool started = false;
    std::uint32_t step_at = 0;

    /** Whether all three strokes have finished. */
    bool done() const {
        return step >= targets.size();
    }

    /** Starts the strokes on the first call, then moves to the next stroke when one arrives or times out. */
    void update(std::uint32_t elapsed_ms) {
        if (!started) {
            const double up = motor.get_position() - kFlickFirstUpDeg;
            targets = {up, up + kFlickStrokeDeg, up};
            started = true;
            step_at = elapsed_ms;
            motor.move_absolute(targets[0], kFlickRpm);
            return;
        }
        if (done()) {
            return;
        }
        const bool there = std::fabs(motor.get_position() - targets[step]) < kFlickDoneDeg;
        if (there || elapsed_ms - step_at >= kFlickStrokeMaxMs) {
            ++step;
            step_at = elapsed_ms;
            if (!done()) {
                motor.move_absolute(targets[step], kFlickRpm);
            }
        }
    }
};

}

/** Both toggles brake when not driven. */
void init() {
    side_toggle_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
}

/** Driver control: Y held spins both toggles; letting go brakes them. */
void update() {
    if (controller.get_digital(config::controls::kSideToggleSpin)) {
        spinning = true;
        side_toggle_motors.move(config::driver::kSideTogglePower);
        return;
    }
    if (spinning) {
        stop();
    }
}

/** Brakes both toggles. */
void stop() {
    spinning = false;
    side_toggle_motors.brake();
}

/** Whether the last flick() has finished its down stroke on both toggles (its last up stroke may still be running). */
bool flick_down_done() {
    return down_done.load();
}

/** Whether the last flick() has finished all its strokes. */
bool flick_done() {
    return all_done.load();
}

/** In the background: both toggles stroke up, down and up together (in_turn: the left, then the right), then brake. */
void flick(bool in_turn) {
    down_done = false;
    all_done = false;
    pros::Task task([in_turn] {
        Strokes left{pros::Motor(config::ports::kSideToggleLeft)};
        Strokes right{pros::Motor(config::ports::kSideToggleRight)};
        const std::uint32_t start = pros::millis();
        const std::uint32_t max_ms = in_turn ? 2 * kFlickMaxMs : kFlickMaxMs;
        while (!(left.done() && right.done()) && pros::millis() - start < max_ms) {
            const std::uint32_t elapsed = pros::millis() - start;
            left.update(elapsed);
            if (!in_turn || left.done()) {
                right.update(elapsed);
            }
            if (left.step >= 2 && right.step >= 2) {
                down_done = true;
            }
            pros::delay(kFlickPollMs);
        }
        down_done = true;
        side_toggle_motors.brake();
        all_done = true;
    });
}

}
