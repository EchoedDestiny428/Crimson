#include "autons/routine.hpp"
#include "config/ports.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include "subsystems/elevator/arm_pivot.hpp"
#include "subsystems/elevator/extension.hpp"
#include <array>
#include <cmath>
#include <cstdint>

namespace autons::match::default_match {

namespace {

constexpr double kArriveLiftCm = 1.5;
constexpr double kArriveArmDeg = 4.0;
constexpr std::uint32_t kDropMs = 150;
constexpr std::uint32_t kPreloadDropMs = 400;
constexpr double kLowerLiftBelowArmDeg = 180.0;
constexpr std::uint32_t kLowerLiftMaxMs = 1500;
constexpr float kGrabWithinIn = 1.0f;
constexpr int kNeutral = 1;
constexpr double kWallPinArmDeg = 29.0;
constexpr double kStillRpm = 10.0;
constexpr double kClawLowDeg = 45.0;
constexpr double kPreloadHoverDeg = 25.0;
constexpr double kPreloadArmDeg = 315.0 + subsystems::elevator::constants::kArmSlackAdjustmentDeg;
constexpr double kPreloadLiftCm = 7.5;
constexpr float kLowerWithinIn = 6.0f;
constexpr std::uint32_t kGripMs = 150;
constexpr double kArmLowDeg = 60.0;
constexpr std::uint32_t kClawLowMaxMs = 1200;
constexpr double kLiftStillCm = 0.1;
constexpr std::uint32_t kLiftStillMs = 100;
constexpr double kToggleFirstUpDeg = 480.0;
constexpr double kToggleStrokeDeg = 540.0;
constexpr double kToggleStrokeDoneDeg = 30.0;
constexpr std::int32_t kToggleStrokeRpm = 200;
constexpr std::uint32_t kToggleStrokeMaxMs = 500;
constexpr std::uint32_t kToggleStaggerMs = 150;
constexpr std::uint32_t kToggleMaxMs = 1600;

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

bool preload_ready() {
    const double rpm = arm_pivot_motor.get_actual_velocity();
    return lift_arrived() && subsystems::elevator::arm_pivot::on_back_stop() &&
           (!std::isfinite(rpm) || std::fabs(rpm) < kStillRpm);
}

macros::Pose preload_pose() {
    return {kPreloadLiftCm, kPreloadArmDeg};
}

macros::Pose preload_hover() {
    macros::Pose pose = preload_pose();
    pose.arm_deg -= kPreloadHoverDeg;
    return pose;
}

template <typename Done> void wait_until(Done done, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();
    while (!done() && pros::millis() - start < timeout_ms) {
        pros::delay(10);
    }
}

void lift_to(double cm) {
    subsystems::elevator::extension::set_target(subsystems::elevator::constants::extension_cm_to_motor_deg(cm));
}

void carry_after_grip() {
    pros::Task task([] {
        pros::delay(kGripMs);
        const double carry = subsystems::elevator::constants::kAutonCarryLiftCm;
        if (claw::is_closed() && macros::pose_now().arm_deg < kArmLowDeg && macros::target_now().lift_cm < carry) {
            lift_to(carry);
        }
    });
}

void grab_now() {
    claw::grab();
    carry_after_grip();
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

void score(std::uint32_t drop_ms = kDropMs) {
    wait_until(arrived_still, 1500);
    claw::release();
    pros::delay(drop_ms);
    home_then_lower();
}

void score_preload() {
    lift_to(0.0);
    wait_until(preload_ready, 1500);
    claw::release();
    pros::delay(kPreloadDropMs);
    macros::home_async();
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

void raise_for_wall_pin() {
    namespace constants = subsystems::elevator::constants;
    subsystems::elevator::arm_pivot::move_to(
        constants::arm_deg_to_motor_deg(kWallPinArmDeg + constants::kArmSlackAdjustmentDeg));
}

void grab_wait() {
    claw::grab();
    pros::delay(kGripMs);
    const double carry = subsystems::elevator::constants::kAutonCarryLiftCm;
    if (macros::target_now().lift_cm < carry) {
        lift_to(carry);
    }
}

void release_when_arrived() {
    wait_until(arrived_still, 1500);
    claw::release();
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

void flick_side_toggles() {
    pros::Task task([] {
        ToggleStrokes left{pros::Motor(ports::kSideToggleLeft), 0};
        ToggleStrokes right{pros::Motor(ports::kSideToggleRight), kToggleStaggerMs};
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

void setup() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

// default, made in PointWeaver.
// Field frame: (0, 0) is the corner on blue's right, +X toward red, heading 0 faces red, clockwise. Inches.

// red-snacky/main
void red_snacky_main() {
    pros::delay(1000);
    telemetry::mark(1001);
    chassis.moveToPoint(120, 96, 600, {.forwards = false}); // red goal 2, note: Red goal 2, backing straight up x = 120. Slowdown 0.75 (was 0.5, 0.4 before): it still hit goal 2 at ~25 in/s with the arm already swung back over the goal and tipped back ~20 deg, wheels off the ground for 0.4 s (runs 101-105, video), costing ~0.9 s (the slow part and the reset push ran out). The back-ins that touch at 3-15 in/s never tip. Crimson swings the chain bar to a hover during this back-in, finishes the swing on the goal after the reset, and drops the preload during the donut. Re-seat before the donut: the swing on the goal rocks the robot (run 39: 1.4 in of false odometry travel), so the donut would orbit the wrong goal. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). Donut 1800 ms (the ghost estimate at 127/25: ~1.55 s for ~110 deg); the timeout only matters if it hangs. Donut to 180 faces pin (96, 96). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading.
    telemetry::mark(1002);
    macros::aim(preload_hover());
    chassis.waitUntil(7.13);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(120, 96, 1200, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 75%
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1007);
    macros::aim_back_stop(kPreloadLiftCm);
    wait_until(preload_ready, 800);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1008);
    chassis.donut(180, 1800, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1009);
    score_preload();
    wait_claw_low();
    chassis.moveToPoint(102.3, 95, 950, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (96, 96), note: Claw on yellow pin (96, 96). Snapped (robot at 102.3); RedSnacky stopped 0.75 in short, at 103.05, if the grab suffers. Exit 0.5 in: done within half an inch instead of LemLib's settle. Mechanism: wait_homed() before this drive; claw::grab() when within 1 in (clamp in the last inch); then aim(stage(2)) while backing onto the goal. Aim right -1 in (1 in to the robot's left as it drives in; -0.5 still landed a little right, run 126): at +1 the claw closed 1.5-2 in right of the pin (run 121; LemLib turns the robot toward the shifted spot, so the claw moves ~1.6-2x the aim), and the user saw it well right. Tune it on the field.
    telemetry::mark(1010);
    grab_near(102.3, 95);
    chassis.moveToPoint(120, 96, 750, {.forwards = false}); // red goal 2, note: Red goal 2 again. Mechanism: wait until the chain bar arrives before the donut so it doesn't lever the goal off; score during the donut. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). This one walked off goal 2 at 127/35 (run 53: 7.2 -> 11 in from its centre). Run 39 hung here after a crooked seat (p2 arrived 24 deg off). Faces pin (120, 120). Donut 1450 ms (was 1300: run 107 took 1.13 s, and the PD may wait on LemLib 3 deg / 150 ms exit). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading.
    telemetry::mark(1011);
    macros::aim(macros::stage(2));
    chassis.waitUntil(7.08);
    telemetry::mark(1012);
    chassis.cancelMotion();
    telemetry::mark(1013);
    chassis.moveToPoint(120, 96, 350, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 60%
    telemetry::mark(1014);
    chassis.waitUntilDone();
    telemetry::mark(1015);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1016);
    wait_arrived(800);
    chassis.donut(-90, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1017);
    score();
    wait_claw_low();
    chassis.moveToPoint(119, 113.7, 950, {.minSpeed = 1, .earlyExitRange = 0.5}); // claw on yellow pin (120, 120), note: Claw on yellow pin (120, 120). Snapped (robot at 113.7); RedSnacky stopped 0.75 in short, at 112.95, if the grab suffers. Mechanism: wait_homed() before the drive; claw::grab() within the last inch; the 100 ms lets the pneumatics bite before the arm whips back; then aim(stage(3)) while backing. Aim right -1 in (1 in to the robot's left as it drives in; -0.5 still landed a little right, run 126): at +1 the claw closed 1.5-2 in right of the pin (run 121; LemLib turns the robot toward the shifted spot, so the claw moves ~1.6-2x the aim), and the user saw it well right. Tune it on the field.
    telemetry::mark(1018);
    grab_near(119, 113.7);
    chassis.waitUntilDone();
    telemetry::mark(1019);
    pros::delay(100);
    telemetry::mark(1020);
    chassis.moveToPoint(120, 96, 600, {.forwards = false}); // red goal 2, note: Red goal 2, third pin. Slowdown 0.7 (was 0.6: run 99 hit the goal at 24 in/s with the L3 swing landing in the push, which rocked it so the reset never saw it still and was skipped). Re-seat before the donut: puts the pose back on goal 2 even when the reset was skipped (run 99: 1.1 in off, so the wall-pin-5 drive came in too close, got no heading correction and ended 4 in low, 18 deg off). Mechanism: score during the donut, then wait until the claw is low before driving at the wall. Donut 127/25, the robot default since 2026-11-28 (at 127/35 the donuts slipped off their goals: runs 53, 55, 57; at 127/25 p3 stayed on). Min inner 25 = the slow speed (only if the PD is taken off). Donut 1450 ms (was 1300: run 107 took 1.15 s, and the PD may wait on LemLib 3 deg / 150 ms exit), so a start 10-15 deg late still finishes. Donut to 0 faces the wall pin. Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Exit hold 80 ms: keeps the donut PID and its push into the goal running past the exit until under 20 deg/s, so it stops on the post instead of sliding 0.5-0.7 in off it (run 118), which put the claw off the wall pin on the short wall-pin drive. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading.
    telemetry::mark(1021);
    macros::aim(macros::stage(3));
    chassis.waitUntil(5.31);
    telemetry::mark(1022);
    chassis.cancelMotion();
    telemetry::mark(1023);
    chassis.moveToPoint(120, 96, 450, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 70%
    telemetry::mark(1024);
    chassis.waitUntilDone();
    telemetry::mark(1025);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1026);
    chassis.setPoseFromGoal(120, 96, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40}); // again, before the donut
    telemetry::mark(1027);
    chassis.donut(0, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1028);
    score();
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 97, 700, {.minSpeed = 100, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 96), note: Claw on wall pin 5. Turns toward goal 1a right away: with its nose ~1 in from the wall, the turn runs a corner into the wall and the wall cups (on purpose: it levers the pin out of its holder). Mechanism: aim_lift({6 cm, 30 deg}) before the drive; claw grab on arrival; aim(stage(2, neutral)) during the turn and the drive to goal 1a. Into the wall at 100/127 (the user, after trying 127): min speed 100 so the drive doesn't slow toward the pin, then push on at 100/127 until it stops against the wall (up to 400 ms); the claw only seats on the wall pin when the robot rams the wall (run 126). Aim right -1 in, as the cup-pins (the user); on this ~8 in drive LemLib barely steers (it stops steering inside 7.5 in), so tune it from the log.
    telemetry::mark(1029);
    chassis.waitUntilDone();
    telemetry::mark(1030);
    chassis.pushUntilStopped(true, 100, 400);
    telemetry::mark(1031);
    grab_wait();
    chassis.turnToPoint(120, 48, 800, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3}); // facing point 7
    telemetry::mark(1032);
    macros::aim(macros::stage(2, kNeutral));
    chassis.moveToPoint(122.5, 48, 1250, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11}); // goal 1, note: Neutral goal 1a. Max 100: run 39 tipped back 13 deg braking from ~61 in/s with the lift at 27 cm (run 37 hit the goal at ~60 in/s and tipped 32 deg). Slowed for the last ~22 in (0.45). Exit 11 (not 8): goal 1a is touched ~2.5 in early, so the slow part ends before the touch and the reset's 40/127 push seats it. Crimson keeps the lift at L2 height on the fast part and raises it after the slow part starts. Donut 127/25, the robot default (127/25 at every goal, 2026-11-29; it was 127/35 here: goal 1a's seat twists the robot 7-18 deg and the outer side can jam on the post, and the one 127/25 donut here jammed in run 99, before the aim offset centred the seat). Check it on the goal 1a bench. Min inner 25 (only if the PD is taken off). Donut to face wall pin 4: 84-91 deg after the twist, 1600 ms (at 1250 runs 51 and 53 were still 6 deg short). Donut PD kP 40 / kD 240, exit 2 (setting E of the run 115 bench: within 0.6 deg of the heading 0.5 s after the exit on every cw repeat, about as fast as exit 6 at full split, which ended 4-5 deg past). Min inner is left out of the code with kP set. Hold into the goal 40 (run 50: with the drive off after the reset, the arm finishing its swing on the goal rocked the robot forward off it and the donut never grabbed): keep pushing in until the donut takes over. Stall rescue 100: if the donut stops turning (a jammed or slipping seat: run 99 p7, run 98 p1), the inside wheels drive at 100 for a moment to break it free. Aim +2.5 in x (drive at (122.5, 48); the reset and donut stay on the goal): every run the post met the robot ~2.5 in right of the notch although odometry aimed straight (runs 39-105), so the donut walked off (pivot ~2 in right) or jammed (~4 in right). Tune it from the p7 reset: once centred, its x correction reads the real miss. Exit hold 80 ms: keeps the donut PID and its push into the goal running past the exit until under 20 deg/s, so it stops on the post instead of sliding 0.5-0.7 in off it (run 118), which put the claw off the wall pin on the short wall-pin drive. Exit 4 (was 2): after the exit the PD donut keeps turning another 3.2-5 deg (runs 120, 121), so at exit 2 it ended 1-3 deg past; at 4 the coast should land on the heading.
    telemetry::mark(1033);
    chassis.waitUntil(27.35);
    telemetry::mark(1034);
    chassis.cancelMotion();
    telemetry::mark(1035);
    chassis.moveToPoint(122.5, 48, 1050, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 11}); // last 45%
    telemetry::mark(1036);
    chassis.waitUntilDone();
    telemetry::mark(1037);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1038);
    chassis.donut(0, 1600, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1039);
    score();
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(135.5, 49, 700, {.minSpeed = 100, .earlyExitRange = 0.5}); // claw on yellow pin (141.8, 48), note: Claw on wall pin 4 (141.8, 48). Mechanism: wait for the home before the drive (the claw can't come down on the wall); claw grab on arrival; aim(stage(3, neutral)) while backing. Into the wall at 100/127 (the user, after trying 127): min speed 100 so the drive doesn't slow toward the pin, then push on at 100/127 until it stops against the wall (up to 400 ms); the claw only seats on the wall pin when the robot rams the wall (run 126). Aim right -1 in, as the cup-pins (the user); on this ~8 in drive LemLib barely steers (it stops steering inside 7.5 in), so tune it from the log.
    telemetry::mark(1040);
    chassis.waitUntilDone();
    telemetry::mark(1041);
    chassis.pushUntilStopped(true, 100, 400);
    telemetry::mark(1042);
    grab_wait();
    chassis.moveToPoint(120, 48, 550, {.forwards = false}); // goal 1, note: Neutral goal 1a again, 15 in back from the wall pin: most of it slowed (the slow part has to start 2 in before its exit line). Mechanism: score (wait arrived, drop). The 250 ms is the scoring dwell; the auton ends here.
    telemetry::mark(1043);
    macros::aim(macros::stage(3, kNeutral));
    chassis.waitUntil(5.43);
    telemetry::mark(1044);
    chassis.cancelMotion();
    telemetry::mark(1045);
    chassis.moveToPoint(120, 48, 300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8}); // last 65%
    telemetry::mark(1046);
    chassis.waitUntilDone();
    telemetry::mark(1047);
    chassis.setPoseFromGoal(120, 48, {.distance = 7.17});
    telemetry::mark(1048); 
    release_when_arrived();
    pros::delay(250);
    telemetry::mark(1049);
}

// red_snacky_main mirrored across y = x for the other red quadrant: red goal 3 (96, 120), neutral goal (48, 120),
// wall pins (96, 141.8) and (48, 141.8). (x, y) -> (y, x), heading -> -90 - heading. Zach's robot-relative aim
// offsets (cup pins 1 in to the robot's left, wall pins 1 in left, neutral goal 2.5 in right) stay on the same side
// of the robot instead of flipping with the mirror. Telemetry marks are the original's.
void red_snacky_mirror_main() {
    pros::delay(1000);
    telemetry::mark(1001);
    chassis.moveToPoint(96, 120, 600, {.forwards = false});
    telemetry::mark(1002);
    macros::aim(preload_hover());
    chassis.waitUntil(7.13);
    telemetry::mark(1003);
    chassis.cancelMotion();
    telemetry::mark(1004);
    chassis.moveToPoint(96, 120, 1200, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1005);
    chassis.waitUntilDone();
    telemetry::mark(1006);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1007);
    macros::aim_back_stop(kPreloadLiftCm);
    wait_until(preload_ready, 800);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40});
    telemetry::mark(1008);
    chassis.donut(90, 1800, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1009);
    score_preload();
    wait_claw_low();
    chassis.moveToPoint(97, 102.3, 950, {.minSpeed = 1, .earlyExitRange = 0.5});
    telemetry::mark(1010);
    grab_near(97, 102.3);
    chassis.moveToPoint(96, 120, 750, {.forwards = false});
    telemetry::mark(1011);
    macros::aim(macros::stage(2));
    chassis.waitUntil(7.08);
    telemetry::mark(1012);
    chassis.cancelMotion();
    telemetry::mark(1013);
    chassis.moveToPoint(96, 120, 350, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1014);
    chassis.waitUntilDone();
    telemetry::mark(1015);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1016);
    wait_arrived(800);
    chassis.donut(0, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240});
    telemetry::mark(1017);
    score();
    wait_claw_low();
    chassis.moveToPoint(113.7, 121, 950, {.minSpeed = 1, .earlyExitRange = 0.5});
    telemetry::mark(1018);
    grab_near(113.7, 121);
    chassis.waitUntilDone();
    telemetry::mark(1019);
    pros::delay(100);
    telemetry::mark(1020);
    chassis.moveToPoint(96, 120, 600, {.forwards = false});
    telemetry::mark(1021);
    macros::aim(macros::stage(3));
    chassis.waitUntil(5.31);
    telemetry::mark(1022);
    chassis.cancelMotion();
    telemetry::mark(1023);
    chassis.moveToPoint(96, 120, 450, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1024);
    chassis.waitUntilDone();
    telemetry::mark(1025);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1026);
    chassis.setPoseFromGoal(96, 120, {.distance = 7.17, .maxCorrection = 3, .pushPower = 0, .holdPower = 40});
    telemetry::mark(1027);
    chassis.donut(-90, 1450, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1028);
    score();
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(95, 135.5, 700, {.minSpeed = 100, .earlyExitRange = 0.5});
    telemetry::mark(1029);
    chassis.waitUntilDone();
    telemetry::mark(1030);
    chassis.pushUntilStopped(true, 100, 400);
    telemetry::mark(1031);
    grab_wait();
    chassis.turnToPoint(48, 120, 800, {.forwards = false, .minSpeed = 1, .earlyExitRange = 3});
    telemetry::mark(1032);
    macros::aim(macros::stage(2, kNeutral));
    chassis.moveToPoint(48, 117.5, 1250, {.forwards = false, .maxSpeed = 100, .earlyExitRange = 11});
    telemetry::mark(1033);
    chassis.waitUntil(27.35);
    telemetry::mark(1034);
    chassis.cancelMotion();
    telemetry::mark(1035);
    chassis.moveToPoint(48, 117.5, 1050, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 11});
    telemetry::mark(1036);
    chassis.waitUntilDone();
    telemetry::mark(1037);
    chassis.setPoseFromGoal(48, 120, {.distance = 7.17, .holdPower = 40});
    telemetry::mark(1038);
    chassis.donut(-90, 1600, {.forwards = false, .earlyExitRange = 4, .stallInner = 100, .kP = 40, .kD = 240, .exitHold = 80});
    telemetry::mark(1039);
    score();
    wait_claw_low();
    raise_for_wall_pin();
    chassis.moveToPoint(47, 135.5, 700, {.minSpeed = 100, .earlyExitRange = 0.5});
    telemetry::mark(1040);
    chassis.waitUntilDone();
    telemetry::mark(1041);
    chassis.pushUntilStopped(true, 100, 400);
    telemetry::mark(1042);
    grab_wait();
    chassis.moveToPoint(48, 120, 550, {.forwards = false});
    telemetry::mark(1043);
    macros::aim(macros::stage(3, kNeutral));
    chassis.waitUntil(5.43);
    telemetry::mark(1044);
    chassis.cancelMotion();
    telemetry::mark(1045);
    chassis.moveToPoint(48, 120, 300, {.forwards = false, .maxSpeed = 40, .minSpeed = 1, .earlyExitRange = 8});
    telemetry::mark(1046);
    chassis.waitUntilDone();
    telemetry::mark(1047);
    chassis.setPoseFromGoal(48, 120, {.distance = 7.17});
    telemetry::mark(1048); 
    release_when_arrived();
    pros::delay(250);
    telemetry::mark(1049);
}

void run() {
    telemetry::route("default #a9724f2d");
    chassis.setPose(135.4, 72, 90);
    grab_now();
    flick_side_toggles();
    red_snacky_main();
}

void run_mirror() {
    telemetry::route("default mirror");
    chassis.setPose(72, 135.4, 180); // (135.4, 72, 90) mirrored
    grab_now();
    flick_side_toggles();
    red_snacky_mirror_main();
}

}
