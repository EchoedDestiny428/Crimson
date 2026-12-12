#include "motion/chassis.hpp"
#include "pros/rtos.hpp"
#include "telemetry/logger.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace crimson {

namespace {

constexpr std::uint32_t kPeriodMs = 10;
constexpr float kSettleWindowDeg = 90.0f;

// pushUntilStopped (and setPoseFromGoal's push through it): against something once odometry has moved slower than its
// stillInPerS (checked every kPeriodMs tick) for kStoppedMs, after at least kPushMinMs of pushing (so a robot still
// rolling in isn't mistaken for stopped).
constexpr std::uint32_t kStoppedMs = 60;
// setPoseFromGoal's fallback (see poseResetFallbacks()): a push that timed out still resets if raw odometry moved under
// kFallbackNetIn over its last kFallbackWindowMs and the correction is at most kFallbackMaxCorrectionIn. Run 99 p5 moved
// 0.16 in over its last 200 ms, rocking against the goal (a 1.14 in correction); a real miss at 40/127 moves 3 in or more.
constexpr float kFallbackNetIn = 0.5f;
constexpr std::uint32_t kFallbackWindowMs = 200;
constexpr float kFallbackMaxCorrectionIn = 2.0f;
// donut()'s stall rescue (DonutParams::stallInner).
constexpr std::uint32_t kStallAfterMs = 300;
constexpr std::uint32_t kStallWindowMs = 150;
constexpr float kStallDeg = 3.75f; // 25 deg/s over kStallWindowMs
constexpr std::uint32_t kStallBoostMs = 250;
constexpr float kStallPdMinErrorDeg = 10.0f; // with DonutParams::kP set, a boost only starts this far out
// A boost only starts on a jam: the outer side's motors (the larger command) average under this measured speed. A slip
// spins them freely (run 118 p1: 360-440 rpm); a jam holds them (run 99 p7: 0-74 rpm).
constexpr double kStallOuterMaxRpm = 150.0;
// DonutParams::exitHold ends once the turn is slower than this.
constexpr float kExitHoldRateDps = 20.0f;
// Without an IMU reading, the turn rate comes from the heading change over at least this long.
constexpr std::uint32_t kRateWindowMs = 30;

// A drive side's measured speed: its motors' average |rpm|. 0 if none reads (keeps the old boost-on-stall behaviour).
double side_rpm(pros::MotorGroup* motors) {
    double sum = 0.0;
    int count = 0;
    for (const double rpm : motors->get_actual_velocity_all()) {
        if (std::isfinite(rpm)) {
            sum += std::fabs(rpm);
            ++count;
        }
    }
    return count > 0 ? sum / count : 0.0;
}
constexpr std::uint32_t kPushMinMs = 80;

struct LemlibPoint {
    float x;
    float y;
};

struct FieldPoint {
    float x;
    float y;
};

// Field (x, y) to LemLib's frame. Field heading 0 points along field +X, which is LemLib's +Y.
LemlibPoint to_lemlib(float x, float y) {
    return {-y, x};
}

}

Chassis::StepScope::StepScope(Chassis& chassis) : chassis(chassis) {
    ++chassis.step_depth_;
}

Chassis::StepScope::~StepScope() {
    if (--chassis.step_depth_ == 0) {
        telemetry::step();
    }
}

void Chassis::turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams params, bool async) {
    StepScope step(*this);
    lemlib::Chassis::turnToHeading(theta, timeout, params, async);
}

void Chassis::waitUntil(float dist) {
    StepScope step(*this);
    lemlib::Chassis::waitUntil(dist);
}

void Chassis::waitUntilDone() {
    StepScope step(*this);
    lemlib::Chassis::waitUntilDone();
}

void Chassis::cancelMotion() {
    StepScope step(*this);
    lemlib::Chassis::cancelMotion();
}

lemlib::Pose Chassis::getPose(bool radians, bool standardPos) {
    const lemlib::Pose lemlib_pose = lemlib::Chassis::getPose(radians);
    return {lemlib_pose.y, -lemlib_pose.x, standardPos ? -lemlib_pose.theta : lemlib_pose.theta};
}

void Chassis::setPose(float x, float y, float theta, bool radians) {
    pose_mutex_.take();
    const lemlib::Pose before = getPose(); // field frame, only to log the correction
    const LemlibPoint point = to_lemlib(x, y);
    lemlib::Chassis::setPose(point.x, point.y, theta, radians);
    reset_dx_ = x - before.x;
    reset_dy_ = y - before.y;
    nudge_x_ = 0.0f;
    nudge_y_ = 0.0f;
    ++pose_resets_;
    pose_mutex_.give();
}

void Chassis::nudge(float dx, float dy) {
    pose_mutex_.take();
    const lemlib::Pose now = lemlib::Chassis::getPose(); // LemLib frame
    const LemlibPoint shift = to_lemlib(dx, dy);           // field (x, y) -> LemLib (-y, x) works for a shift too
    lemlib::Chassis::setPose(now.x + shift.x, now.y + shift.y, now.theta);
    nudge_x_ = nudge_x_ + dx;
    nudge_y_ = nudge_y_ + dy;
    pose_mutex_.give();
}

float Chassis::nudgeX() const {
    return nudge_x_;
}

float Chassis::nudgeY() const {
    return nudge_y_;
}

Chassis::OdomSample Chassis::sample() {
    pose_mutex_.take();
    const OdomSample result{getPose(), nudge_x_, nudge_y_, pose_resets_};
    pose_mutex_.give();
    return result;
}

std::uint32_t Chassis::poseResets() const {
    return pose_resets_;
}

float Chassis::lastResetDx() const {
    return reset_dx_;
}

float Chassis::lastResetDy() const {
    return reset_dy_;
}

std::uint32_t Chassis::poseResetSkips() const {
    return reset_skips_;
}

std::uint32_t Chassis::poseResetFallbacks() const {
    return reset_fallbacks_;
}

void Chassis::setPose(lemlib::Pose pose, bool radians) {
    setPose(pose.x, pose.y, pose.theta, radians);
}

void Chassis::turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params, bool async) {
    StepScope step(*this);
    const LemlibPoint point = to_lemlib(x, y);
    lemlib::Chassis::turnToPoint(point.x, point.y, timeout, params, async);
}

void Chassis::swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout,
                           lemlib::SwingToPointParams params, bool async) {
    const LemlibPoint point = to_lemlib(x, y);
    lemlib::Chassis::swingToPoint(point.x, point.y, lockedSide, timeout, params, async);
}

void Chassis::moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params, bool async) {
    StepScope step(*this);
    const LemlibPoint point = to_lemlib(x + params.xOffset, y + params.yOffset); // the offset in the field frame
    lemlib::Chassis::moveToPose(point.x, point.y, theta, timeout,
                                {.forwards = params.forwards,
                                 .horizontalDrift = params.horizontalDrift,
                                 .lead = params.lead,
                                 .maxSpeed = params.maxSpeed,
                                 .minSpeed = params.minSpeed,
                                 .earlyExitRange = params.earlyExitRange},
                                async);
}

void Chassis::moveToPoint(float x, float y, int timeout, MoveToPointParams params, bool async) {
    StepScope step(*this);
    const LemlibPoint point = to_lemlib(x + params.xOffset, y + params.yOffset); // the offset in the field frame
    lemlib::Chassis::moveToPoint(point.x, point.y, timeout,
                                 {.forwards = params.forwards,
                                  .maxSpeed = params.maxSpeed,
                                  .minSpeed = params.minSpeed,
                                  .earlyExitRange = params.earlyExitRange},
                                 async);
}

void Chassis::moveClawTo(float x, float y, std::function<float()> clawOffsetIn, int timeout, ClawPointParams params,
                         bool async) {
    StepScope step(*this);
    moveOffsetTo(x, y, std::move(clawOffsetIn), true, timeout, params, async);
}

void Chassis::moveOffsetTo(float x, float y, std::function<float()> offsetIn, bool forwards, int timeout,
                           ClawPointParams params, bool async) {
    requestMotionStart();
    if (!motionRunning) {
        return;
    }

    if (async) {
        pros::Task task([this, x, y, offsetIn, forwards, timeout, params] {
            moveOffsetTo(x, y, offsetIn, forwards, timeout, params, false);
        });
        endMotion();
        pros::delay(kPeriodMs);
        return;
    }

    lateralPID.reset();
    angularPID.reset();
    lateralSmallExit.reset();
    lateralLargeExit.reset();

    const lemlib::Pose start_pose = getPose();
    const float max_speed = static_cast<float>(params.maxSpeed);
    const float travel = forwards ? 1.0f : -1.0f; // the point leads along the facing, or trails behind it
    const std::uint32_t start_time = pros::millis();
    distTraveled = 0;

    while (motionRunning && pros::millis() - start_time < static_cast<std::uint32_t>(timeout) &&
           !lateralSmallExit.getExit() && !lateralLargeExit.getExit()) {
        const lemlib::Pose pose = getPose();
        distTraveled = std::hypot(pose.x - start_pose.x, pose.y - start_pose.y);

        const float h = lemlib::degToRad(pose.theta); // facing h in the field frame points along (cos h, -sin h)
        const float dir_x = travel * std::cos(h);     // the way the robot drives, toward the point
        const float dir_y = -travel * std::sin(h);
        const float offset = offsetIn();
        const float dx = x - pose.x;
        const float dy = y - pose.y;
        const float distance = std::hypot(dx, dy);
        // Along the drive direction, how far the offset point still is from (x, y) (negative: past it).
        const float along = dx * dir_x + dy * dir_y - offset;
        const float point_distance = std::hypot(x - (pose.x + offset * dir_x), y - (pose.y + offset * dir_y));

        lateralSmallExit.update(along);
        lateralLargeExit.update(along);
        if (params.earlyExitRange > 0 && point_distance < params.earlyExitRange) {
            break;
        }
        if (params.minSpeed > 0 && along < 0) {
            break; // chaining: passed it
        }

        // Point the drive direction at (x, y). Once it is nearly under the robot's centre the bearing swings around,
        // so stop steering.
        float angular = 0;
        if (distance > 2.0f) {
            float heading = lemlib::radToDeg(std::atan2(-dy, dx)); // facing that points at (x, y)
            if (!forwards) {
                heading += 180.0f; // the back points at it
            }
            angular = std::clamp(angularPID.update(lemlib::angleError(heading, pose.theta, false)), -max_speed,
                                 max_speed);
        }
        float lateral = std::clamp(lateralPID.update(along), -max_speed, max_speed);
        if (params.minSpeed > 0 && lateral > 0 && lateral < params.minSpeed) {
            lateral = static_cast<float>(params.minSpeed);
        }
        lateral *= travel;

        float left = lateral + angular;
        float right = lateral - angular;
        const float ratio = std::max(std::fabs(left), std::fabs(right)) / max_speed;
        if (ratio > 1) {
            left /= ratio;
            right /= ratio;
        }
        drivetrain.leftMotors->move(static_cast<std::int32_t>(std::lround(left)));
        drivetrain.rightMotors->move(static_cast<std::int32_t>(std::lround(right)));
        pros::delay(kPeriodMs);
    }

    if (params.minSpeed == 0) {
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
    }
    distTraveled = -1;
    endMotion();
}

void Chassis::donut(float theta, int timeout, DonutParams params, bool async) {
    StepScope step(*this);
    runDonut(theta, timeout, params, async);
}

// donut() without the telemetry mark: its async task runs this, so the task never touches step_depth_.
void Chassis::runDonut(float theta, int timeout, DonutParams params, bool async) {
    requestMotionStart();
    if (!motionRunning) {
        return;
    }

    if (async) {
        pros::Task task([this, theta, timeout, params] { runDonut(theta, timeout, params, false); });
        endMotion();
        pros::delay(kPeriodMs);
        return;
    }

    // The goal this donut pivots on, from where the robot starts: goal distance behind it (in front when forwards).
    const lemlib::Pose start_pose = getPose();
    const float side = params.forwards ? -1.0f : 1.0f; // as in setPoseFromGoal: robot = goal + side * d * facing
    const float goal_distance =
        params.goalDistance > 0.0f ? params.goalDistance : (params.forwards ? kGoalResetFrontIn : kGoalResetBackIn);
    const auto goal_from = [side, goal_distance](const lemlib::Pose& pose) {
        const float h = lemlib::degToRad(pose.theta); // facing h in the field frame points along (cos h, -sin h)
        return FieldPoint{pose.x - side * goal_distance * std::cos(h), pose.y + side * goal_distance * std::sin(h)};
    };
    const FieldPoint goal = goal_from(start_pose);

    const float start_heading = start_pose.theta;
    const lemlib::AngularDirection direction = lemlib::angleError(theta, start_heading, false, params.direction) >= 0
                                                   ? lemlib::AngularDirection::CW_CLOCKWISE
                                                   : lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;

    const float travel = params.forwards ? 1.0f : -1.0f;
    const float push = travel * static_cast<float>(params.fastSpeed - params.slowSpeed) / 2.0f;
    const float max_spin = static_cast<float>(params.fastSpeed + params.slowSpeed) / 2.0f;

    // DonutParams::kP / kD: this donut's own PD; the turns keep angularPID.
    const bool own_pd = params.kP > 0.0f;
    lemlib::PID donut_pid(params.kP, 0.0f, params.kD);
    lemlib::PID& pid = own_pd ? donut_pid : angularPID;
    angularPID.reset();
    angularLargeExit.reset();
    angularSmallExit.reset();

    const std::uint32_t start_time = pros::millis();
    std::optional<float> previous_raw_error;
    bool settling = false;
    distTraveled = 0;
    // The heading over the last few hundred ms (stallInner, and exitHold's rate without an IMU), and the boost in progress
    struct Heading {
        std::uint32_t ms;
        float deg;
    };
    std::array<Heading, 32> headings{};
    std::size_t heading_count = 0;
    std::uint32_t boost_until = 0;
    std::uint32_t next_stall_check = 0;
    // exitHold: when it first came within earlyExitRange
    const bool hold_exit = own_pd && params.exitHold > 0.0f;
    std::optional<std::uint32_t> exit_at;
    // |turn rate| in deg/s: the IMU's gyro, else the heading change over kRateWindowMs (infinite until there is one)
    const auto turn_rate = [this, &headings, &heading_count](std::uint32_t now_ms, float heading) {
        if (sensors.imu != nullptr) {
            const double gz = sensors.imu->get_gyro_rate().z;
            if (std::isfinite(gz)) {
                return static_cast<float>(std::fabs(gz));
            }
        }
        const std::size_t kept = std::min(heading_count, headings.size());
        for (std::size_t back = 1; back <= kept; ++back) {
            const Heading& then = headings[(heading_count - back) % headings.size()];
            if (now_ms - then.ms >= kRateWindowMs) {
                return std::fabs(lemlib::angleError(heading, then.deg, false)) * 1000.0f /
                       static_cast<float>(now_ms - then.ms);
            }
        }
        return std::numeric_limits<float>::infinity();
    };

    while (motionRunning && pros::millis() - start_time < static_cast<std::uint32_t>(timeout) &&
           !angularLargeExit.getExit() && !angularSmallExit.getExit()) {
        const float heading = getPose().theta;
        const std::uint32_t now_ms = pros::millis();
        distTraveled = std::fabs(heading - start_heading);

        const float raw_error = lemlib::angleError(theta, heading, false);
        if (previous_raw_error && std::fabs(raw_error) < kSettleWindowDeg &&
            (raw_error > 0) != (*previous_raw_error > 0)) {
            settling = true;
        }
        previous_raw_error = raw_error;

        const float error = settling ? raw_error : lemlib::angleError(theta, heading, false, direction);
        angularLargeExit.update(error);
        angularSmallExit.update(error);
        if (!exit_at && params.earlyExitRange > 0 && std::fabs(error) < params.earlyExitRange) {
            if (!hold_exit) {
                break;
            }
            exit_at = now_ms; // exitHold: keep spinning and pushing into the goal until the turn has slowed
        }
        if (exit_at && (static_cast<float>(now_ms - *exit_at) >= params.exitHold ||
                        turn_rate(now_ms, heading) < kExitHoldRateDps)) {
            break;
        }
        headings[heading_count % headings.size()] = {now_ms, heading};
        ++heading_count;

        float spin = std::clamp(pid.update(error), -max_spin, max_spin);
        // minInner: until it has crossed theta, turn at least hard enough that the inner side drives minInner the slow
        // way (|push| + minInner), toward the target. Not with its own PD, whose brake it would hold at full split.
        if (params.minInner > 0 && !settling && !own_pd) {
            const float least = std::min(max_spin, std::fabs(push) + static_cast<float>(params.minInner));
            if (std::fabs(spin) < least) {
                spin = std::copysign(least, error);
            }
        }
        float left = push + spin;
        float right = push - spin;
        if (params.stallInner > 0) {
            const bool full_split = std::fabs(spin) >= max_spin - 0.5f;
            // With its own PD, the brake near the heading comes off full split on purpose: no boost there (it would
            // push through the heading), and a boost running when the brake starts ends. None in an exit hold either.
            const bool can_boost = (!own_pd || std::fabs(error) > kStallPdMinErrorDeg) && !exit_at;
            if (boost_until == 0 && !settling && full_split && can_boost && now_ms - start_time >= kStallAfterMs &&
                now_ms >= next_stall_check) {
                // the newest heading at least kStallWindowMs old
                const std::size_t kept = std::min(heading_count, headings.size());
                for (std::size_t back = 1; back <= kept; ++back) {
                    const Heading& then = headings[(heading_count - back) % headings.size()];
                    if (now_ms - then.ms >= kStallWindowMs) {
                        // a jam, not a slip: the outer side (the larger command) is nearly stopped too
                        pros::MotorGroup* outer =
                            std::fabs(left) > std::fabs(right) ? drivetrain.leftMotors : drivetrain.rightMotors;
                        if (std::fabs(lemlib::angleError(heading, then.deg, false)) < kStallDeg &&
                            side_rpm(outer) < kStallOuterMaxRpm) {
                            boost_until = now_ms + kStallBoostMs;
                        }
                        break;
                    }
                }
            }
            if (boost_until != 0) {
                if (now_ms < boost_until && !settling && !(own_pd && !full_split) && !exit_at) {
                    // the inner side (the slower one) at stallInner, the same way it's already going; outer unchanged
                    float& inner = std::fabs(left) <= std::fabs(right) ? left : right;
                    inner = std::copysign(static_cast<float>(params.stallInner), inner);
                } else {
                    boost_until = 0;
                    next_stall_check = now_ms + kStallWindowMs; // a fresh window before it can boost again
                }
            }
        }
        drivetrain.leftMotors->move(static_cast<std::int32_t>(std::lround(left)));
        drivetrain.rightMotors->move(static_cast<std::int32_t>(std::lround(right)));
        pros::delay(kPeriodMs);
    }

    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);

    if (params.reanchor) {
        // Back onto the goal it started on, if it stayed on it: ended facing about where it should (the IMU), and
        // odometry still puts the goal about where it was.
        const lemlib::Pose end_pose = getPose();
        const FieldPoint goal_now = goal_from(end_pose);
        const bool on_heading = std::fabs(lemlib::angleError(theta, end_pose.theta, false)) <= params.reanchorMaxDeg;
        const bool on_goal = std::hypot(goal_now.x - goal.x, goal_now.y - goal.y) <= params.reanchorMaxDriftIn;
        if (on_heading && on_goal) {
            const float h = lemlib::degToRad(end_pose.theta);
            setPose(goal.x + side * goal_distance * std::cos(h), goal.y - side * goal_distance * std::sin(h),
                    end_pose.theta);
        } else {
            ++reset_skips_;
        }
    }

    distTraveled = -1;
    endMotion();
}

bool Chassis::pushUntilStopped(bool forwards, int power, int timeoutMs, float stillInPerS) {
    StepScope step(*this);
    waitUntilDone();
    if (power <= 0 || timeoutMs <= 0) {
        return false;
    }
    const float still_in_per_tick = std::max(stillInPerS, 0.0f) * static_cast<float>(kPeriodMs) / 1000.0f;
    const int signed_power = forwards ? power : -power;
    drivetrain.leftMotors->move(signed_power);
    drivetrain.rightMotors->move(signed_power);
    const std::uint32_t start = pros::millis();
    // Odometry without the camera feed's nudges: the feed may slide the pose while the robot sits against something,
    // which isn't the robot moving.
    const auto raw_pose = [this] {
        const OdomSample now = sample();
        return lemlib::Pose(now.pose.x - now.nudge_x, now.pose.y - now.nudge_y, now.pose.theta);
    };
    lemlib::Pose last = raw_pose();
    std::uint32_t stopped_since = 0;
    bool contact = false;
    // the raw pose over the last few hundred ms, for setPoseFromGoal's fallback
    struct Sample {
        std::uint32_t ms;
        float x;
        float y;
    };
    std::array<Sample, 32> samples{};
    std::size_t sample_count = 0;
    samples[sample_count++ % samples.size()] = {start, last.x, last.y};
    while (pros::millis() - start < static_cast<std::uint32_t>(timeoutMs)) {
        pros::delay(kPeriodMs);
        const std::uint32_t now_ms = pros::millis();
        const lemlib::Pose pose = raw_pose();
        samples[sample_count++ % samples.size()] = {now_ms, pose.x, pose.y};
        const bool still = std::hypot(pose.x - last.x, pose.y - last.y) < still_in_per_tick;
        last = pose;
        if (!still || now_ms - start < kPushMinMs) {
            stopped_since = 0;
        } else if (stopped_since == 0) {
            stopped_since = now_ms;
        } else if (now_ms - stopped_since >= kStoppedMs) {
            contact = true;
            break;
        }
    }
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    // net movement over the last kFallbackWindowMs (NaN if the push was shorter than that)
    last_push_net_in_ = std::numeric_limits<float>::quiet_NaN();
    const Sample& newest = samples[(sample_count - 1) % samples.size()];
    const std::size_t kept = std::min(sample_count, samples.size());
    for (std::size_t back = 1; back <= kept; ++back) {
        const Sample& then = samples[(sample_count - back) % samples.size()];
        if (newest.ms - then.ms >= kFallbackWindowMs) {
            last_push_net_in_ = std::hypot(newest.x - then.x, newest.y - then.y);
            break;
        }
    }
    return contact;
}

bool Chassis::setPoseFromGoal(float goalX, float goalY, GoalPoseParams params) {
    StepScope step(*this);
    // holdPower: leave both sides pushing toward the goal, reset or not, for the next motion to take over from.
    const auto hold = [this, &params] {
        if (params.holdPower > 0) {
            const int power = params.forwards ? params.holdPower : -params.holdPower;
            drivetrain.leftMotors->move(power);
            drivetrain.rightMotors->move(power);
        }
    };
    // Push toward the goal until odometry stops: then the robot is really against it. If the push times out still
    // moving a little (rocking against the goal), the fallback resets anyway when it had nearly settled and the
    // correction is small (kFallback*); anything else (it missed the goal, or slid) isn't trusted.
    bool fallback = false;
    if (params.pushPower > 0 &&
        !pushUntilStopped(params.forwards, params.pushPower, params.pushTimeout, params.stillInPerS)) {
        if (!(last_push_net_in_ < kFallbackNetIn)) { // also catches NaN: too short to tell
            reset_dx_ = 0.0f;
            reset_dy_ = 0.0f;
            ++reset_skips_;
            hold();
            return false;
        }
        fallback = true;
    }
    const lemlib::Pose now = getPose();
    const float heading = lemlib::degToRad(now.theta);
    const float side = params.forwards ? -1.0f : 1.0f;
    const float distance =
        params.distance > 0.0f ? params.distance : (params.forwards ? kGoalResetFrontIn : kGoalResetBackIn);
    // Facing heading h in the field frame points along (cos h, -sin h).
    const float x = goalX + side * distance * std::cos(heading);
    const float y = goalY - side * distance * std::sin(heading);
    const float max_correction = fallback ? std::min(params.maxCorrection, kFallbackMaxCorrectionIn) : params.maxCorrection;
    if (std::hypot(x - now.x, y - now.y) > max_correction) {
        reset_dx_ = 0.0f; // for the log: this reset was skipped
        reset_dy_ = 0.0f;
        ++reset_skips_;
        hold();
        return false;
    }
    setPose(x, y, now.theta); // logs the correction
    if (fallback) {
        ++reset_fallbacks_;
    }
    hold();
    return true;
}

bool Chassis::resetFromGoalFront(float goalX, float goalY) {
    return setPoseFromGoal(goalX, goalY, {.forwards = true, .maxCorrection = 1000});
}

bool Chassis::resetFromGoalBack(float goalX, float goalY) {
    return setPoseFromGoal(goalX, goalY, {.forwards = false, .maxCorrection = 1000});
}

}
