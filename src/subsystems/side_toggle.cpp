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

// flick(): each toggle goes kFlickUpDeg up from where it rests, kFlickDownDeg down and kFlickUpAgainDeg up, in the
// toggle's own degrees (the user, 2027-01-01; was about 130, 160 and 160), at kFlickRpm. A stroke ends within
// kFlickDoneTicks of its target or after kFlickStrokeMaxMs; the whole flick after kFlickMaxMs. Positions are encoder
// ticks: 900 a motor turn, 1.5 motor turns to one of the toggle's.
constexpr double kFlickUpDeg = 130.0;
constexpr double kFlickDownDeg = 150.0;
constexpr double kFlickUpAgainDeg = 180.0;
constexpr double kTicksPerDeg = 900.0 * 1.5 / 360.0;
constexpr double kFlickDoneTicks = 30.0;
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
            const double up = motor.get_position() - kFlickUpDeg * kTicksPerDeg;
            const double down = up + kFlickDownDeg * kTicksPerDeg;
            targets = {up, down, down - kFlickUpAgainDeg * kTicksPerDeg};
            started = true;
            step_at = elapsed_ms;
            motor.move_absolute(targets[0], kFlickRpm);
            return;
        }
        if (done()) {
            return;
        }
        const bool there = std::fabs(motor.get_position() - targets[step]) < kFlickDoneTicks;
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

/** In the background: both toggles stroke up, down and up together, then brake. */
void flick() {
    down_done = false;
    all_done = false;
    pros::Task task([] {
        Strokes left{pros::Motor(config::ports::kSideToggleLeft)};
        Strokes right{pros::Motor(config::ports::kSideToggleRight)};
        const std::uint32_t start = pros::millis();
        while (!(left.done() && right.done()) && pros::millis() - start < kFlickMaxMs) {
            const std::uint32_t elapsed = pros::millis() - start;
            left.update(elapsed);
            right.update(elapsed);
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
