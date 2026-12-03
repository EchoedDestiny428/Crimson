#include "subsystems/elevator/arm_pivot.hpp"
#include "config/controls.hpp"
#include "lemlib/smartMotor.hpp"
#include "robotconfig.hpp"
#include "subsystems/elevator/extension.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace subsystems::elevator::arm_pivot {

namespace {

// PID on the motor's encoder, in arm degrees (direct drive), with a minimum speed that stays
// on the whole move: the PID is the main controller (kP 1.15 is full power until ~110 deg out;
// kD 6 per 10 ms tick damps the approach so home <-> L1 doesn't run into the crossbar at 315),
// and whenever it asks for less than kMinPower toward the target (outside the deadband) the
// push is raised to kMinPower, a bang-bang that finishes the move and keeps friction and
// gravity from stalling it short. No handoffs or ranges. No kI, no kG (counterbanded).
constexpr float kP = 1.15f;
constexpr float kD = 6.0f;
// 45, not 30 (arm-tuning run 49, 2026-11-28): after an L3 overshoot with a cup-pin, 30 (-2.8 V) could barely lift the
// arm back against gravity (it stayed 4-9 deg past); 45 brings it back within 2 deg every time. (Empty, 20 stalled at
// ~235 climbing toward 180.)
constexpr float kMinPower = 45.0f;
// Two ways to settle: inside kSettleRange (1 deg) for kSettleTimeMs, or inside the wider
// kHoldRange (2 deg) for kHoldTimeMs. Either brakes (HOLD); the minimum speed stops at kSettleRange.
constexpr float kSettleRange = 1.0f;         // motor deg
constexpr std::uint32_t kSettleTimeMs = 150;
constexpr float kHoldRange = 2.0f;           // motor deg
constexpr std::uint32_t kHoldTimeMs = 350;
// Red cartridge: 1800 raw encoder counts per output turn, independent of the gearset
// setting (which wasn't taking, so PROS degrees read wrong).
constexpr float kDegreesPerCount = 360.0f / 1800.0f;
// Slow zone: the last kSlowRangeDeg of a move capped at 35%, either direction (the arm
// falls into stage 1 behind going forward, and into home going back).
constexpr float kSlowRangeDeg = 35.0f;
constexpr float kSlowPower = 30.0f; // 35% of 127

// Soft limits, arm degrees from straight down: setpoints are clamped into this range, and
// manual power that would push past a limit holds at the limit instead.
constexpr double kMinArmDeg = constants::kArmHardstopDeg; // the lower hardstop
constexpr double kMaxArmDeg = 315.0;
// Hard slowdown: within kLimitSlowRangeDeg of a soft limit, anything driving toward it
// (manual or PID) is capped at kLimitSlowPower.
constexpr double kLimitSlowRangeDeg = 15.0;
constexpr float kLimitSlowPower = 25.0f; // ~20% of 127

// Swing profile: the arm speeds up and slows down by at most a set rate (deg/s^2) instead of full power until the PID
// lets go. Measured with a cup-pin (arm-swing-testing's automatic test, 2026-11-26):
// - Lift down (L3): full power took 0.77 s to get within 2 deg (it overshoots and hunts) and slid the robot 0.9 in;
//   3000 took 0.59 s and slid it 0.4 in, and barely tipped it.
// - Lift all the way up (L7): the robot rocks past its lean 2.3 deg at 1000, 4.6 at 1500, 4.9 at 2000 and 7.5 at
//   3000 (at a claw ~1.2 m up, 2.3 deg is ~5 cm). The arm's shove tips the robot about the wheels through the pivot,
//   so the higher the pivot, the gentler the swing has to be.
// So the rate scales with 1 / pivot height: kSwingAccelLiftDownDegPerS2 with the lift down, about 1100 at L7, never
// under kSwingAccelMinDegPerS2 (the gentlest measured). The height is the higher of where the lift is and where it is
// going, updated every 10 ms: a swing out to a high stage is gentle from the start, a swing home speeds up as the lift
// comes down.
constexpr double kSwingAccelLiftDownDegPerS2 = 3000.0;
constexpr double kSwingAccelMinDegPerS2 = 1000.0;
constexpr float kSwingMaxSpeedDegPerS = 480.0f; // a red motor tops out at 600 deg/s; the rest is room for the PID
constexpr float kSwingKV = 127.0f / 600.0f;     // power per deg/s of setpoint speed (full power is ~600 deg/s)
constexpr float kSwingMaxLagDeg = 15.0f;        // the setpoint waits for the arm if it gets this far ahead
// The speed push fades out over the first kSwingAheadFadeDeg the arm gets ahead of its setpoint (gravity carrying it
// down the far side of a swing): full push wasn't letting the PID brake, and every swing in run 37 overshot 12-25 deg.
constexpr float kSwingAheadFadeDeg = 5.0f;
// And while the arm is ahead and faster than its setpoint, push back kSwingAheadBrake per deg/s of the difference: the
// fade alone left L3 (44 deg past straight up, gravity pulling it on) overshooting ~13 deg in a model fitted to run 37;
// with this ~7-9 deg, the low-angle swings 3-5 deg, and none stopping short, across +-20-30% model error. 0.4 started
// ending past the 2 deg hold range.
constexpr float kSwingAheadBrake = 0.3f;
// Swinging home (from a stage back to the front): near full speed onto the padded hardstop, easing in over only the
// last 15% at 60% speed. The arm tuning is for scoring (the user, 2026-11-28: "when we home, you can go at bascially
// max speed ... still not too fast tho"): homes also run with no brake (below) and no slow zone (macros.cpp). In the
// arm model that puts the claw under 45 deg 0.25-0.3 s sooner than the old last-40%-at-40% (0.67 vs 0.96 s from L1 /
// L2, 0.48 vs 0.72 from L3), arriving at the hardstop at ~20-30 rpm; with no end slowdown at all it would hit ~45 rpm.
constexpr float kHomeFinishFraction = 0.15f;
constexpr float kHomeFinishSpeedDegPerS = 0.6f * kSwingMaxSpeedDegPerS;
// Swings out (move_to): the last kOutFinishFraction at kOutFinishSpeed. The fade and brake above turned out not to stop
// the overshoot (arm-tuning, 2026-11-28, cup-pin): past the top the arm and pin run ahead of the motor into the arm's
// slack, where the motor's encoder can't see them (it pushes on at 0 mA), then the slack closes and the arm drags the
// motor 10-15 deg past whatever the brake. Arriving slower leaves less to carry it past: with the last 20% at 40%,
// L1 / L2 / L2N overshoot 2-3 deg (was 10-17), L3 ~10 deg and comes back (with kMinPower 45), every swing ends within
// 1.7 deg, and the claw can open after ~1.1-1.2 s. 15% was 0.1 s faster in all but rocked the robot 4.5 deg; 25-35%
// and 60% speed were worse.
constexpr float kOutFinishFraction = 0.2f;
constexpr float kOutFinishSpeedDegPerS = 0.4f * kSwingMaxSpeedDegPerS;

std::atomic<float> swing_accel_now{static_cast<float>(kSwingAccelLiftDownDegPerS2)};
// The fade and brake in use, from kSwingAheadFadeDeg / kSwingAheadBrake; set_swing_tuning changes them (arm-tuning).
std::atomic<float> swing_fade_now{kSwingAheadFadeDeg};
std::atomic<float> swing_brake_now{kSwingAheadBrake};
// The swing-out slowdown in use, from kOutFinishFraction / kOutFinishSpeedDegPerS; set_swing_finish changes it.
std::atomic<float> out_finish_fraction{kOutFinishFraction};
std::atomic<float> out_finish_speed{kOutFinishSpeedDegPerS};

lemlib::SmartMotor motor(&arm_pivot_motor, lemlib::PID(kP, 0.0f, kD), kSettleRange);

double swing_accel_for(double lift_cm) {
    const double pivot_cm = constants::kPivotStartHeightCm + std::max(0.0, lift_cm);
    return std::clamp(kSwingAccelLiftDownDegPerS2 * constants::kPivotStartHeightCm / pivot_cm,
                      kSwingAccelMinDegPerS2, kSwingAccelLiftDownDegPerS2);
}

enum class Home { Idle, Approach, Push, Seat };
std::atomic<Home> home_state{Home::Idle};

// push_to_back_stop(): a fast swing to the back soft limit (kMaxArmDeg), where the arm meets a hard stop, then once
// within kBackPushHandoffDeg a steady push into it, held until the next arm command, so it can't swing back off it (run
// 121: reached 316.2, came back to 313.2). Only with a light claw, the preload: with a cup-pin the claw hits something
// at max degrees (the user, 2026-11-30).
enum class BackPush { Idle, Approach, Push };
std::atomic<BackPush> back_push{BackPush::Idle};
constexpr float kBackPushHandoffDeg = 3.0f;
constexpr int kBackPushPower = 27; // of 127, ~2.6 V (was 20, like the home's push onto the front hardstop)

// Fast swings (move_to(..., true)), for the preload: the scoring swings' gentle slowdown (their lift-scaled rate, ~2500
// deg/s^2 at the preload's 7.5 cm) and ~190 deg/s finish, but a 600 deg/s top speed and only the last
// kFastFinishFraction at the finish speed (the scoring swings: 480, the last 20%). Past straight up the arm leads the
// motor through the gear slack (gravity pulls it on), so how hard the motor slows matters more than how fast it
// arrives. The preload hover swing (27 -> ~290 deg) in the logs:
// - runs 118 / 120 / 122, tuned (slowing at ~2500, the last 20% at 192): +2-3 deg, reached 0.90-0.96 s, settled 0.90-1.17;
// - run 121, the home's finish (15% at 60%, no brake): 310 deg/s, +9 deg, settled 1.08 s;
// - runs 123 / 124, 600 deg/s with a 6000 deg/s^2 stop: +17-20 deg, reached 0.70 s, settled 0.94-0.99;
// - run 125, 600 deg/s, slowing at 4000 to 190 for the last 5%: the motor did slow (31 rpm at 287), but the arm ran
//   on through the slack (290 -> 307 at ~1 V) and dragged the motor 18.6 deg past ("still a bit of bounce").
// So the slowdown stays the tuned one; the time saved is the faster top speed and the shorter finish, roughly 0.05-0.1
// s on the hover, with the tuned swings' 2-4 deg overshoot.
// The back soft limit's 20% cap only covers the last kFastLimitSlowRangeDeg, not kLimitSlowRangeDeg (15): with 15 every
// swing to L1 / L2 (308.5 deg) crawled its last ~8 deg at 25/127.
constexpr double kFastLimitSlowRangeDeg = 5.0;
constexpr float kFullSwingSpeedDegPerS = 600.0f;
constexpr float kFastFinishFraction = 0.15f;
constexpr float kFastFinishSpeedDegPerS = 190.0f;
std::atomic<bool> fast_swing{false};
// move_steady / push_to_back_stop(max_speed_deg_s > 0): that top speed instead, and no slow finish (only the profile's own easing),
// for one steady swing all the way into the stop; 0: the mode's usual speed.
std::atomic<float> swing_speed_override{0.0f};

// The brake is for scoring swings: on a home, gravity carries the arm down the front ahead of its setpoint, and the
// brake held it back (homes ~0.1 s slower in run 39 than run 37). The fade stays: it only stops pushing the arm on
// past its setpoint, so it eases the landing without slowing the swing.
void update_profile() {
    const double lift_cm = constants::extension_motor_deg_to_cm(std::max(extension::height(), extension::target()));
    const bool full = fast_swing.load();
    const double accel = std::isfinite(lift_cm) ? swing_accel_for(lift_cm) : kSwingAccelMinDegPerS2;
    swing_accel_now = static_cast<float>(accel);
    const float brake = home_state.load() == Home::Idle ? swing_brake_now.load() : 0.0f;
    const float speed_override = swing_speed_override.load();
    const float top_speed = speed_override > 0.0f ? speed_override : (full ? kFullSwingSpeedDegPerS : kSwingMaxSpeedDegPerS);
    motor.setProfile(static_cast<float>(accel), top_speed, kSwingKV,
                     kSwingMaxLagDeg, swing_fade_now, brake);
}

// Homing: PID to the home angle, then once within kHomeHandoffDeg of it, push down at
// kHomePushPower until the arm sits on the hardstop: it has moved less than kStallDeg over
// kStallWindowMs (or kHomePushTimeoutMs passed), then hold there. Stalled within
// kRezeroWindowDeg of where the encoder thinks the hardstop is, the encoder is reset to it
// (new-robot), so a slipped arm comes back right after every home; stalled further off, it's
// more likely caught on something, and the encoder is left alone.
constexpr float kHomeHandoffDeg = 2.0f;
constexpr int kHomePushPower = -20; // of 127, ~1.9 V
constexpr float kStallDeg = 0.5f;
constexpr std::uint32_t kStallWindowMs = 100;
constexpr std::uint32_t kHomePushTimeoutMs = 1500;
constexpr std::uint32_t kHomeLoopMs = 10;
constexpr double kRezeroWindowDeg = 10.0;
// Startup seat: drive onto the lower hardstop, then call that contact home. Faster than the home's push (20) because
// the side toggles only leave a short window. The first 150 ms is slack; a stall after that (or 700 ms) ends it.
constexpr int kSeatPower = -50;
constexpr std::uint32_t kSeatMinMs = 150;
constexpr std::uint32_t kSeatTimeoutMs = 700;

void home_loop() {
    std::uint32_t push_start = 0;
    std::uint32_t window_start = 0;
    float window_pos = 0.0f;
    bool seating = false;
    std::uint32_t seat_start = 0;
    std::uint32_t now = pros::millis();
    while (true) {
        update_profile();
        const Home state = home_state.load();
        const float pos = motor.getRotation();
        if (state != Home::Seat) {
            seating = false;
        }
        if (state == Home::Approach && std::isfinite(pos) && pos - motor.getTarget() < kHomeHandoffDeg) {
            Home expected = Home::Approach; // unless a new command cancelled homing meanwhile
            if (home_state.compare_exchange_strong(expected, Home::Push)) {
                motor.setManual(kHomePushPower);
                push_start = window_start = now;
                window_pos = pos;
            }
        } else if (state == Home::Push && std::isfinite(pos)) {
            if (now - window_start >= kStallWindowMs) {
                const bool stalled = std::fabs(pos - window_pos) < kStallDeg;
                if (stalled || now - push_start >= kHomePushTimeoutMs) {
                    Home expected = Home::Push;
                    if (home_state.compare_exchange_strong(expected, Home::Idle)) {
                        const double hardstop = constants::arm_deg_to_motor_deg(constants::kArmHardstopDeg);
                        if (stalled && std::fabs(pos - hardstop) < kRezeroWindowDeg) {
                            motor.setPosition(static_cast<float>(hardstop));
                        }
                        motor.holdCurrent(); // brakes (HOLD) on the hardstop
                    }
                }
                window_start = now;
                window_pos = pos;
            }
        } else if (state == Home::Seat) {
            if (!seating) {
                motor.setManual(kSeatPower);
                seating = true;
                seat_start = window_start = now;
                window_pos = std::isfinite(pos) ? pos : 0.0f;
            } else if (std::isfinite(pos) && now - seat_start >= kSeatMinMs && now - window_start >= kStallWindowMs) {
                const bool stalled = std::fabs(pos - window_pos) < kStallDeg;
                if (stalled || now - seat_start >= kSeatTimeoutMs) {
                    Home expected = Home::Seat;
                    if (home_state.compare_exchange_strong(expected, Home::Idle)) {
                        if (stalled) {
                            motor.setPosition(static_cast<float>(constants::arm_deg_to_motor_deg(constants::kArmHardstopDeg)));
                        }
                        motor.holdCurrent();
                    }
                    seating = false;
                }
                window_start = now;
                window_pos = pos;
            }
        }
        if (back_push.load() == BackPush::Approach && std::isfinite(pos) &&
            motor.getTarget() - pos < kBackPushHandoffDeg) {
            BackPush expected = BackPush::Approach; // unless a new command cancelled it meanwhile
            if (back_push.compare_exchange_strong(expected, BackPush::Push)) {
                motor.setManual(kBackPushPower);
            }
        }
        pros::Task::delay_until(&now, kHomeLoopMs);
    }
}

double clamp_motor_deg(double motor_deg) {
    return std::clamp(motor_deg, constants::arm_deg_to_motor_deg(kMinArmDeg), constants::arm_deg_to_motor_deg(kMaxArmDeg));
}

// Open-loop power unless it pushes past a soft limit; then hold at that limit.
void drive(int power) {
    const double arm_deg = constants::arm_motor_deg_to_deg(motor.getRotation());
    if (power > 0 && arm_deg >= kMaxArmDeg) {
        motor.setTarget(static_cast<float>(constants::arm_deg_to_motor_deg(kMaxArmDeg)));
    } else if (power < 0 && arm_deg <= kMinArmDeg) {
        motor.setTarget(static_cast<float>(constants::arm_deg_to_motor_deg(kMinArmDeg)));
    } else {
        motor.setManual(power);
    }
}

}

void init() {
    arm_pivot_motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST); // starts disabled: coast until auton/driver
    motor.useRawCounts(kDegreesPerCount);
    motor.setSettleTime(kSettleTimeMs);
    motor.setSettleHold(kHoldRange, kHoldTimeMs);
    motor.setMinPower(kMinPower);
    motor.reset(); // motor 0 = constants::kArmStartDeg until begin_seat_home() presses the hardstop and rewrites it
    motor.setOutputFilter([](float motor_deg, float output) {
        const double arm_deg = constants::arm_motor_deg_to_deg(motor_deg);
        const double back_range = fast_swing.load() ? kFastLimitSlowRangeDeg : kLimitSlowRangeDeg;
        if (output > 0.0f && arm_deg >= kMaxArmDeg - back_range) {
            return std::min(output, kLimitSlowPower);
        }
        // The startup tare already reads as the hardstop, so this cap would hold the seat at -25. Let that push through.
        if (output < 0.0f && arm_deg <= kMinArmDeg + kLimitSlowRangeDeg && home_state.load() != Home::Seat) {
            return std::max(output, -kLimitSlowPower);
        }
        return output;
    });
    update_profile();
    motor.start();
    pros::Task home_task(home_loop, "Arm home");
}

double swing_accel() {
    return swing_accel_now;
}

void set_swing_tuning(double fade_deg, double brake) {
    swing_fade_now = static_cast<float>(std::max(0.0, fade_deg));
    swing_brake_now = static_cast<float>(std::max(0.0, brake));
}

double swing_fade() {
    return swing_fade_now;
}

double swing_brake() {
    return swing_brake_now;
}

void set_swing_finish(double fraction, double speed_fraction) {
    out_finish_speed = static_cast<float>(std::clamp(speed_fraction, 0.0, 1.0) * kSwingMaxSpeedDegPerS);
    out_finish_fraction = static_cast<float>(std::clamp(fraction, 0.0, 1.0));
}

double swing_finish_fraction() {
    return out_finish_fraction;
}

double swing_finish_speed_fraction() {
    return out_finish_speed / kSwingMaxSpeedDegPerS;
}

namespace {
std::atomic<float> hold_power_now{kMinPower};
}

void set_hold_power(double power) {
    hold_power_now = static_cast<float>(std::clamp(power, 0.0, 127.0));
    motor.setMinPower(hold_power_now);
}

double hold_power() {
    return hold_power_now;
}

void stop() {
    swing_speed_override = 0.0f;
    home_state = Home::Idle;
    back_push = BackPush::Idle;
    motor.holdCurrent();
}

void set_hold(bool hold) {
    swing_speed_override = 0.0f;
    home_state = Home::Idle;
    back_push = BackPush::Idle;
    arm_pivot_motor.set_brake_mode_all(hold ? pros::E_MOTOR_BRAKE_HOLD : pros::E_MOTOR_BRAKE_COAST);
    if (hold) {
        motor.holdCurrent();
    }
}

void home(double motor_deg) {
    swing_speed_override = 0.0f;
    fast_swing = false;
    back_push = BackPush::Idle;
    motor.setProfileFinish(kHomeFinishFraction, kHomeFinishSpeedDegPerS);
    motor.setTarget(static_cast<float>(clamp_motor_deg(motor_deg)));
    home_state = Home::Approach;
}

void begin_seat_home() {
    swing_speed_override = 0.0f;
    fast_swing = false;
    back_push = BackPush::Idle;
    home_state = Home::Seat;
}

void seat_home() {
    begin_seat_home();
    const std::uint32_t start = pros::millis();
    while (home_state.load() == Home::Seat && pros::millis() - start < kSeatTimeoutMs + 100) {
        pros::delay(10);
    }
}

bool on_back_stop() {
    return back_push == BackPush::Push;
}

bool homing() {
    return home_state != Home::Idle;
}

bool is_settled() {
    return back_push == BackPush::Push || (home_state == Home::Idle && motor.isSettled());
}

void set_slow_zone(bool enabled) {
    motor.setSlowZone(enabled ? kSlowRangeDeg : 0.0f, kSlowPower);
}

void set_power(int power) {
    swing_speed_override = 0.0f;
    home_state = Home::Idle;
    back_push = BackPush::Idle;
    fast_swing = false;
    drive(power);
}

void move_to(double motor_deg, bool fast) {
    swing_speed_override = 0.0f;
    home_state = Home::Idle;
    back_push = BackPush::Idle;
    fast_swing = fast;
    if (fast) {
        motor.setProfileFinish(kFastFinishFraction, kFastFinishSpeedDegPerS); // the last 15% at 190 deg/s
    } else {
        motor.setProfileFinish(out_finish_fraction, out_finish_speed); // the last 20% at 40% (kOutFinish*)
    }
    update_profile(); // this move's rate and top speed from the first tick, not the next 10 ms one
    motor.setTarget(static_cast<float>(clamp_motor_deg(motor_deg)));
}

void move_steady(double motor_deg, float max_speed_deg_s) {
    move_to(motor_deg, true);
    if (max_speed_deg_s > 0.0f) {
        swing_speed_override = max_speed_deg_s;
        motor.setProfileFinish(0.0f, 0.0f);
        update_profile();
    }
}

void push_to_back_stop(float max_speed_deg_s) {
    move_steady(constants::arm_deg_to_motor_deg(kMaxArmDeg), max_speed_deg_s);
    back_push = BackPush::Approach;
}

double get_pos() {
    return motor.getRotation();
}

double target() {
    return motor.getTarget();
}

}
