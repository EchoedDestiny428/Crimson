#include "autons/mechanism.hpp"
#include "config/ports.hpp"
#include "pros/motors.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/elevator/extension.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace autons::mech {

namespace {

namespace constants = subsystems::elevator::constants;

constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;
constexpr std::uint32_t kStillHoldMs = 80; // was 100, then 60 (2026-12-02)
// Released once arrived and the arm has stayed inside a band this wide for kStillHoldMs. Not its speed: at the 228 deg
// pose the arm hunts ~1 deg with the speed reading jumping -15..+13 rpm, which kept an under-10-rpm check from
// passing for 0.9 s (skills runs 155 / 156, goal 1a L3); an arm swinging through (the match's run 142 / 144 misses,
// ~60 rpm) moves ~36 deg in 100 ms.
constexpr double kSteadyBandDeg = 2.0;
constexpr std::uint32_t kPushDownMaxMs = 400; // score(..., push_down_cm): the lift's wait to get there
constexpr std::uint32_t kRaiseMaxMs = 450;   // score_raise_home / score_and_park: the lift-up's longest wait before the home (was 1000, 2026-12-04)
constexpr double kLowerLiftBelowArmDeg = 180.0;
constexpr std::uint32_t kLowerLiftMaxMs = 1500;constexpr double kWallPinArmDeg = 29.0;
constexpr float kLowerWithinIn = 6.0f; // grab_near: the lift to 0 this close to the pin
constexpr float kGrabWithinIn = 1.0f;  // grab_near: close the claw this close
constexpr double kClawLowDeg = 55.0; // was 45, then 50 (2026-12-02): the drive to the next pin starts sooner
constexpr double kArmLowDeg = 60.0;
constexpr std::uint32_t kClawLowMaxMs = 1200;
constexpr double kLiftStillCm = 0.1;
constexpr std::uint32_t kLiftStillMs = 100;
// Side toggles, in these 5.5W motors' counts: 1440 is one toggle turn (runs 122 / 125).
constexpr double kToggleFirstUpDeg = 480.0;
constexpr double kToggleStrokeDeg = 540.0;
constexpr double kToggleStrokeDoneDeg = 30.0;
constexpr std::int32_t kToggleStrokeRpm = 200;
constexpr std::uint32_t kToggleStrokeMaxMs = 500;
constexpr std::uint32_t kToggleMaxMs = 1600;
// The preload's arm pose: commanded 311 deg after the slack adjustment, where it should sit ~312 (a 308.5 command sat
// at 309-311 in runs 142 / 144). That is 10 deg higher than the back hard stop it was pushed into until 2026-12-01
// (320-323.6 in those runs; the user: "for the preload pivot move it just like 10 degrees higher").
constexpr double kPreloadArmDeg = 311.0 + constants::kArmSlackAdjustmentDeg;
// Skills' hover on the back-in, unchanged: 25 deg short of the back stop's pose (318.5).
constexpr double kPreloadHoverArmDeg = 315.0 + constants::kArmSlackAdjustmentDeg - 25.0;
constexpr std::uint32_t kPreloadDropMs = 350; // was 400 (2026-12-02)

void carry_after_grip() {
    pros::Task task([] {
        pros::delay(kGripMs);
        const double carry = constants::kAutonCarryLiftCm;
        if (claw::is_closed() && macros::pose_now().arm_deg < kArmLowDeg && macros::target_now().lift_cm < carry) {
            lift_to(carry);
        }
    });
}

struct ToggleStrokes {
    pros::Motor motor;
    std::uint32_t start_after_ms;
    std::array<double, 3> targets{};
    std::size_t step = 0;
    bool started = false;
    std::uint32_t step_at = 0;

    bool done() const {
        return step >= targets.size();
    }

    void update(std::uint32_t elapsed_ms) {
        if (!started) {
            if (elapsed_ms < start_after_ms) {
                return;
            }
            const double rest = motor.get_position();
            const double up = rest - kToggleFirstUpDeg;
            targets = {up, up + kToggleStrokeDeg, up};
            started = true;
            step_at = elapsed_ms;
            motor.move_absolute(targets[0], kToggleStrokeRpm);
            return;
        }
        if (done()) {
            return;
        }
        const bool there = std::fabs(motor.get_position() - targets[step]) < kToggleStrokeDoneDeg;
        if (there || elapsed_ms - step_at >= kToggleStrokeMaxMs) {
            ++step;
            step_at = elapsed_ms;
            if (!done()) {
                motor.move_absolute(targets[step], kToggleStrokeRpm);
            }
        }
    }
};

}

bool lift_arrived() {
    return std::fabs(macros::pose_now().lift_cm - macros::target_now().lift_cm) < kArriveLiftCm;
}

bool arrived() {
    return lift_arrived() && std::fabs(macros::pose_now().arm_deg - macros::target_now().arm_deg) < kArriveArmDeg;
}

bool arrived_still() {
    const double rpm = arm_pivot_motor.get_actual_velocity();
    return arrived() && (!std::isfinite(rpm) || std::fabs(rpm) < kStillRpm);
}

void lift_to(double cm) {
    subsystems::elevator::extension::set_target(constants::extension_cm_to_motor_deg(cm));
}

void grab_now() {
    claw::grab();
    carry_after_grip();
}

void grab_wait() {
    claw::grab();
    pros::delay(kGripMs);
    const double carry = constants::kAutonCarryLiftCm;
    if (macros::target_now().lift_cm < carry) {
        lift_to(carry);
    }
}

void grab_near(float x, float y) {
    bool lowered = false;
    while (chassis.isInMotion()) {
        const lemlib::Pose pose = chassis.getPose();
        const float distance = std::hypot(pose.x - x, pose.y - y);
        if (!lowered && distance <= kLowerWithinIn) {
            lift_to(0.0);
            lowered = true;
        }
        if (distance <= kGrabWithinIn) {
            break;
        }
        pros::delay(10);
    }
    if (!lowered) {
        lift_to(0.0);
        wait_until(lift_arrived, 300);
    }
    grab_now();
}

void wait_arrived(std::uint32_t timeout_ms) {
    wait_until(arrived, timeout_ms);
}

void wait_claw_low() {
    const std::uint32_t start = pros::millis();
    double still_lift = macros::pose_now().lift_cm;
    std::uint32_t still_since = start;
    while (true) {
        const std::uint32_t now = pros::millis();
        const macros::Pose pose = macros::pose_now();
        if (std::fabs(pose.lift_cm - still_lift) >= kLiftStillCm) {
            still_lift = pose.lift_cm;
            still_since = now;
        }
        const bool lift_done = lift_arrived() || now - still_since >= kLiftStillMs;
        if ((pose.arm_deg < kClawLowDeg && lift_done) || now - start >= kClawLowMaxMs) {
            return;
        }
        pros::delay(10);
    }
}

void home_then_lower() {
    const double held = macros::target_now().lift_cm;
    macros::home_async();
    lift_to(held);
    pros::Task task([held] {
        const std::uint32_t start = pros::millis();
        while (macros::pose_now().arm_deg >= kLowerLiftBelowArmDeg && pros::millis() - start < kLowerLiftMaxMs) {
            pros::delay(10);
        }
        if (std::fabs(macros::target_now().lift_cm - held) < 0.01) {
            lift_to(0.0);
        }
    });
}

void wait_steady(std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    std::uint32_t since = 0;
    double low = 0.0;
    double high = 0.0;
    while (pros::millis() - start < timeout_ms) {
        const std::uint32_t now = pros::millis();
        const double arm = macros::pose_now().arm_deg;
        if (!arrived()) {
            since = 0;
        } else if (since == 0 || std::max(high, arm) - std::min(low, arm) > kSteadyBandDeg) {
            since = now == 0 ? 1 : now;
            low = high = arm;
        } else {
            low = std::min(low, arm);
            high = std::max(high, arm);
            if (now - since >= kStillHoldMs) {
                return;
            }
        }
        pros::delay(10);
    }
}

void push_lift_down(double cm) {
    if (cm > 0.0) {
        lift_to(std::max(0.0, macros::target_now().lift_cm - cm));
        wait_until(lift_arrived, kPushDownMaxMs);
    }
}

void score(std::uint32_t drop_ms, double push_down_cm) {
    wait_steady(1500);
    push_lift_down(push_down_cm);
    claw::release();
    pros::delay(drop_ms);
    home_then_lower();
}

// The chain bar at a low scoring angle (past horizontal behind, pointing down: L1-L2 and alliance L3 at 312): the claw
// comes up off the pin as the arm swings back, so the scores skip the lift-up (2026-12-04).
constexpr double kLowAngleAboveDeg = 270.0;
bool at_low_angle() {
    return macros::target_now().arm_deg > kLowAngleAboveDeg;
}

void score_raise_home(std::uint32_t drop_ms, double raise_cm) {
    wait_steady(1500);
    claw::release();
    pros::delay(drop_ms);
    if (!at_low_angle()) {
        lift_to(macros::target_now().lift_cm + raise_cm);
        wait_until(lift_arrived, kRaiseMaxMs);
    }
    macros::home_async();
}

void release_when_arrived() {
    wait_steady(1200);
    claw::release();
}

void score_and_park(double park_arm_deg, double push_down_cm, std::uint32_t drop_ms, double raise_cm) {
    wait_steady(1500);
    push_lift_down(push_down_cm);
    claw::release();
    pros::delay(drop_ms);
    if (raise_cm > 0.0 && !at_low_angle()) {
        lift_to(macros::target_now().lift_cm + raise_cm);
        wait_until(lift_arrived, kRaiseMaxMs);
    }
    const double held = macros::target_now().lift_cm;
    subsystems::elevator::arm_pivot::move_to(constants::arm_deg_to_motor_deg(park_arm_deg));
    lift_to(held);
    pros::Task task([held] {
        const std::uint32_t start = pros::millis();
        while (macros::pose_now().arm_deg >= kLowerLiftBelowArmDeg && pros::millis() - start < kLowerLiftMaxMs) {
            pros::delay(10);
        }
        if (std::fabs(macros::target_now().lift_cm - held) < 0.01) {
            lift_to(0.0);
        }
    });
}

void home_then_lower_after(std::uint32_t delay_ms) {
    pros::Task task([delay_ms] {
        pros::delay(delay_ms);
        home_then_lower();
    });
}

void raise_for_wall_pin() {
    subsystems::elevator::arm_pivot::move_to(
        constants::arm_deg_to_motor_deg(kWallPinArmDeg + constants::kArmSlackAdjustmentDeg));
}

macros::Pose preload_hover(double lift_cm) {
    return {lift_cm, kPreloadHoverArmDeg};
}

void swing_preload(double lift_cm, float max_speed_deg_s) {
    macros::aim_steady({lift_cm, kPreloadArmDeg}, max_speed_deg_s);
}

bool preload_ready() {
    return arrived();
}

void score_preload(double push_to_cm) {
    lift_to(push_to_cm);
    wait_steady(1200);
    claw::release();
    pros::delay(kPreloadDropMs);
    macros::home_async();
}

void flick_side_toggles() {
    pros::Task task([] {
        ToggleStrokes left{pros::Motor(ports::kSideToggleLeft), 0};
        ToggleStrokes right{pros::Motor(ports::kSideToggleRight), 0};
        const std::uint32_t start = pros::millis();
        while (!(left.done() && right.done()) && pros::millis() - start < kToggleMaxMs) {
            const std::uint32_t elapsed = pros::millis() - start;
            left.update(elapsed);
            right.update(elapsed);
            pros::delay(5);
        }
        side_toggle_motors.brake();
    });
}

}
