#include "motion/chassis.hpp"
#include "pros/rtos.hpp"
#include "util/history.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

namespace crimson {

namespace {

namespace cfg = config::drivetrain;

constexpr std::uint32_t kPeriodMs = 10;
// Enough headings or pose samples to look back a few hundred ms at kPeriodMs.
constexpr std::size_t kHistorySize = 32;

struct Point {
    float x;
    float y;
};

/** Field (x, y) to LemLib's frame: field heading 0 points along field +X, which is LemLib's +Y. Works for a shift too.
 */
Point to_lemlib(float x, float y) {
    return {-y, x};
}

/** Goal centre to robot centre for a seated robot: `distance`, or the front / back default when it is 0. */
float seat_distance(float distance, bool forwards) {
    return distance > 0.0f ? distance : (forwards ? cfg::kGoalResetFrontIn : cfg::kGoalResetBackIn);
}

/**
 * The goal a robot at `pose` is seated on, `distance` behind it (side 1) or in front of it (side -1). Facing heading h
 * in the field frame points along (cos h, -sin h).
 */
Point goal_under(const lemlib::Pose& pose, float side, float distance) {
    const float h = lemlib::degToRad(pose.theta);
    return {pose.x - side * distance * std::cos(h), pose.y + side * distance * std::sin(h)};
}

/** A drive side's measured speed: its motors' average |rpm|, 0 if none reads. */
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

/**
 * The donut's |turn rate| in deg/s: the IMU's gyro, else the heading change over at least cfg::kDonutRateWindowMs
 * (infinite until there is one).
 */
float turn_rate(pros::Imu* imu, const util::History<float, kHistorySize>& headings, std::uint32_t now_ms,
                float heading) {
    if (imu != nullptr) {
        const double gz = imu->get_gyro_rate().z;
        if (std::isfinite(gz)) {
            return static_cast<float>(std::fabs(gz));
        }
    }
    const auto* then = headings.at_least(now_ms, cfg::kDonutRateWindowMs);
    if (then == nullptr) {
        return std::numeric_limits<float>::infinity();
    }
    return std::fabs(lemlib::angleError(heading, then->value, false)) * 1000.0f / static_cast<float>(now_ms - then->ms);
}

/**
 * Whether the donut has jammed: its heading moved under cfg::kDonutStallDeg over cfg::kDonutStallWindowMs while the
 * outer side (the larger command) is nearly stopped too. A slip spins the outer motors freely; a jam holds them.
 */
bool jammed(const util::History<float, kHistorySize>& headings, std::uint32_t now_ms, float heading,
            pros::MotorGroup* outer) {
    const auto* then = headings.at_least(now_ms, cfg::kDonutStallWindowMs);
    return then != nullptr && std::fabs(lemlib::angleError(heading, then->value, false)) < cfg::kDonutStallDeg &&
           side_rpm(outer) < cfg::kDonutStallOuterMaxRpm;
}

}

/** The pose in the field frame. */
lemlib::Pose Chassis::getPose(bool radians, bool standardPos) {
    const lemlib::Pose lemlib_pose = lemlib::Chassis::getPose(radians);
    return {lemlib_pose.y, -lemlib_pose.x, standardPos ? -lemlib_pose.theta : lemlib_pose.theta};
}

/** Teleports odometry to a field-frame pose, logging the correction and zeroing the camera's nudge totals. */
void Chassis::setPose(float x, float y, float theta, bool radians) {
    pose_mutex_.take();
    const lemlib::Pose before = getPose();
    const Point point = to_lemlib(x, y);
    lemlib::Chassis::setPose(point.x, point.y, theta, radians);
    reset_dx_ = x - before.x;
    reset_dy_ = y - before.y;
    nudge_x_ = 0.0f;
    nudge_y_ = 0.0f;
    ++pose_resets_;
    pose_mutex_.give();
}

/**
 * The camera feed's shift: moves odometry by a field-frame (dx, dy) without counting as a teleport (poseResets() stays
 * put), adding it to the running totals so the localizer can tell its own shifts from driving. setPose zeroes them.
 */
void Chassis::nudge(float dx, float dy) {
    pose_mutex_.take();
    const lemlib::Pose now = lemlib::Chassis::getPose();
    const Point shift = to_lemlib(dx, dy);
    lemlib::Chassis::setPose(now.x + shift.x, now.y + shift.y, now.theta);
    nudge_x_ = nudge_x_ + dx;
    nudge_y_ = nudge_y_ + dy;
    pose_mutex_.give();
}

/** The camera's x nudges since the last setPose, inches. */
float Chassis::nudgeX() const {
    return nudge_x_;
}

/** The camera's y nudges since the last setPose, inches. */
float Chassis::nudgeY() const {
    return nudge_y_;
}

/** The pose, the nudge totals and the reset count, read together. */
Chassis::OdomSample Chassis::sample() {
    pose_mutex_.take();
    const OdomSample result{getPose(), nudge_x_, nudge_y_, pose_resets_};
    pose_mutex_.give();
    return result;
}

/**
 * How many times setPose has teleported odometry (auton start, goal resets), so anything following odometry by its
 * motion can tell a reset from real driving.
 */
std::uint32_t Chassis::poseResets() const {
    return pose_resets_;
}

/** The last setPose's x correction (new - old), 0 after a skipped goal reset. */
float Chassis::lastResetDx() const {
    return reset_dx_;
}

/** The last setPose's y correction (new - old), 0 after a skipped goal reset. */
float Chassis::lastResetDy() const {
    return reset_dy_;
}

/** Goal resets skipped (too far off, or no contact) plus donut re-anchors skipped (it left the goal). */
std::uint32_t Chassis::poseResetSkips() const {
    return reset_skips_;
}

/**
 * Goal resets applied by setPoseFromGoal's fallback: the push timed out, but the robot had settled against the goal and
 * the correction was small. They count as resets too.
 */
std::uint32_t Chassis::poseResetFallbacks() const {
    return reset_fallbacks_;
}

/** setPose with a pose. */
void Chassis::setPose(lemlib::Pose pose, bool radians) {
    setPose(pose.x, pose.y, pose.theta, radians);
}

/** LemLib's turnToPoint with a field-frame point. */
void Chassis::turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params, bool async) {
    const Point point = to_lemlib(x, y);
    lemlib::Chassis::turnToPoint(point.x, point.y, timeout, params, async);
}

/** LemLib's swingToPoint with a field-frame point. */
void Chassis::swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout,
                           lemlib::SwingToPointParams params, bool async) {
    const Point point = to_lemlib(x, y);
    lemlib::Chassis::swingToPoint(point.x, point.y, lockedSide, timeout, params, async);
}

/** LemLib's moveToPose with a field-frame point. */
void Chassis::moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams params, bool async) {
    const Point point = to_lemlib(x, y);
    lemlib::Chassis::moveToPose(point.x, point.y, theta, timeout, params, async);
}

/** LemLib's moveToPoint with a field-frame point. */
void Chassis::moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params, bool async) {
    const Point point = to_lemlib(x, y);
    lemlib::Chassis::moveToPoint(point.x, point.y, timeout, params, async);
}

/** Drives forwards until the claw, clawOffsetIn() ahead of the robot's centre, is on (x, y): moveOffsetTo(). */
void Chassis::moveClawTo(float x, float y, std::function<float()> clawOffsetIn, int timeout, ClawPointParams params,
                         bool async) {
    moveOffsetTo(x, y, std::move(clawOffsetIn), true, timeout, params, async);
}

/**
 * moveClawTo()'s worker: drives (forwards, or backwards when false) until the point offsetIn() ahead of the centre
 * along the drive direction is on (x, y). Facing h in the field frame points along (cos h, -sin h). Each cycle,
 * `along` is how far that point still is from (x, y) along the drive direction (negative: past it), and the heading
 * error is how far the drive direction is from pointing at (x, y), left at 0 once (x, y) is within 2 in of the centre,
 * where the bearing swings around. It ends on LemLib's lateral exits, the timeout, within earlyExitRange of the point,
 * or (chaining, minSpeed > 0) once past a point that has been ahead: one that starts behind or beside the robot, such
 * as driving off a goal facing away from the next pin, reads negative before the robot has turned to it. The drive is
 * scaled by how well the robot faces the point (none 90 deg or more away), so a point behind it turns the robot in
 * place instead of driving it backwards; minSpeed is the least forward power, and both sides scale down together past
 * maxSpeed. Without minSpeed it stops the drive at the end.
 */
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
    const float travel = forwards ? 1.0f : -1.0f;
    const std::uint32_t start_time = pros::millis();
    distTraveled = 0;
    bool was_ahead = false;

    while (motionRunning && pros::millis() - start_time < static_cast<std::uint32_t>(timeout) &&
           !lateralSmallExit.getExit() && !lateralLargeExit.getExit()) {
        const lemlib::Pose pose = getPose();
        distTraveled = std::hypot(pose.x - start_pose.x, pose.y - start_pose.y);

        const float h = lemlib::degToRad(pose.theta);
        const float dir_x = travel * std::cos(h);
        const float dir_y = -travel * std::sin(h);
        const float offset = offsetIn();
        const float dx = x - pose.x;
        const float dy = y - pose.y;
        const float distance = std::hypot(dx, dy);
        const float along = dx * dir_x + dy * dir_y - offset;
        const float point_distance = std::hypot(x - (pose.x + offset * dir_x), y - (pose.y + offset * dir_y));

        float heading_error = 0;
        if (distance > 2.0f) {
            float heading = lemlib::radToDeg(std::atan2(-dy, dx));
            if (!forwards) {
                heading += 180.0f;
            }
            heading_error = lemlib::angleError(heading, pose.theta, false);
        }

        lateralSmallExit.update(along);
        lateralLargeExit.update(along);
        if (params.earlyExitRange > 0 && point_distance < params.earlyExitRange) {
            break;
        }
        if (along > 0) {
            was_ahead = true;
        } else if (params.minSpeed > 0 && was_ahead) {
            break;
        }

        const float angular = std::clamp(angularPID.update(heading_error), -max_speed, max_speed);
        const float facing = std::max(0.0f, static_cast<float>(std::cos(lemlib::degToRad(heading_error))));
        float lateral = std::clamp(lateralPID.update(along), -max_speed, max_speed) * facing;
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

/**
 * Turns to `theta` pivoting on the goal under the robot: one side drives +fastSpeed and the other -slowSpeed at full
 * turn (a forward push of their difference plus a spin from the PID). The direction is forced until the heading error
 * first changes sign inside cfg::kDonutSettleWindowDeg, then it settles either way. DonutParams adds a minimum inner
 * speed, a stall boost, its own PD and an exit hold (see chassis.hpp). When it ends, the pose is re-anchored on the
 * goal it started on, if the robot stayed on it.
 */
void Chassis::donut(float theta, int timeout, DonutParams params, bool async) {
    requestMotionStart();
    if (!motionRunning) {
        return;
    }
    if (async) {
        pros::Task task([this, theta, timeout, params] { donut(theta, timeout, params, false); });
        endMotion();
        pros::delay(kPeriodMs);
        return;
    }

    const lemlib::Pose start_pose = getPose();
    const float side = params.forwards ? -1.0f : 1.0f;
    const float goal_distance = seat_distance(params.goalDistance, params.forwards);
    const Point goal = goal_under(start_pose, side, goal_distance);

    const float start_heading = start_pose.theta;
    const lemlib::AngularDirection direction = lemlib::angleError(theta, start_heading, false, params.direction) >= 0
                                                   ? lemlib::AngularDirection::CW_CLOCKWISE
                                                   : lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
    const float travel = params.forwards ? 1.0f : -1.0f;
    const float push = travel * static_cast<float>(params.fastSpeed - params.slowSpeed) / 2.0f;
    const float max_spin = static_cast<float>(params.fastSpeed + params.slowSpeed) / 2.0f;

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
    util::History<float, kHistorySize> headings;
    std::uint32_t boost_until = 0;
    std::uint32_t next_stall_check = 0;
    const bool hold_exit = own_pd && params.exitHold > 0.0f;
    std::optional<std::uint32_t> exit_at;

    while (motionRunning && pros::millis() - start_time < static_cast<std::uint32_t>(timeout) &&
           !angularLargeExit.getExit() && !angularSmallExit.getExit()) {
        const float heading = getPose().theta;
        const std::uint32_t now_ms = pros::millis();
        distTraveled = std::fabs(heading - start_heading);

        const float raw_error = lemlib::angleError(theta, heading, false);
        if (previous_raw_error && std::fabs(raw_error) < cfg::kDonutSettleWindowDeg &&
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
            exit_at = now_ms;
        }
        if (exit_at && (static_cast<float>(now_ms - *exit_at) >= params.exitHold ||
                        turn_rate(sensors.imu, headings, now_ms, heading) < cfg::kDonutExitHoldRateDegPerS)) {
            break;
        }
        headings.push(now_ms, heading);

        float spin = std::clamp(pid.update(error), -max_spin, max_spin);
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
            const bool can_boost = (!own_pd || std::fabs(error) > cfg::kDonutStallPdMinErrorDeg) && !exit_at;
            if (boost_until == 0 && !settling && full_split && can_boost &&
                now_ms - start_time >= cfg::kDonutStallAfterMs && now_ms >= next_stall_check) {
                pros::MotorGroup* outer =
                    std::fabs(left) > std::fabs(right) ? drivetrain.leftMotors : drivetrain.rightMotors;
                if (jammed(headings, now_ms, heading, outer)) {
                    boost_until = now_ms + cfg::kDonutStallBoostMs;
                }
            }
            if (boost_until != 0) {
                if (now_ms < boost_until && !settling && !(own_pd && !full_split) && !exit_at) {
                    float& inner = std::fabs(left) <= std::fabs(right) ? left : right;
                    inner = std::copysign(static_cast<float>(params.stallInner), inner);
                } else {
                    boost_until = 0;
                    next_stall_check = now_ms + cfg::kDonutStallWindowMs;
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
        const lemlib::Pose end_pose = getPose();
        const Point goal_now = goal_under(end_pose, side, goal_distance);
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

/**
 * Waits for the current motion, then drives both sides at `power` until odometry (without the camera's nudges, which
 * may slide the pose while the robot sits still) stops: slower than stillInPerS for cfg::kPushStoppedMs, after at least
 * cfg::kPushMinMs. Records how far the robot moved over the push's last cfg::kPushFallbackWindowMs (NaN if the push was
 * shorter) for setPoseFromGoal's fallback. True if it stopped against something; false if it timed out still moving or
 * power / timeoutMs <= 0. The pose is left alone. Ending a drive into a loader with a short push instead of creeping
 * the last inch: chassis.waitUntilDone(); chassis.pushUntilStopped(true, 45, 300);
 */
bool Chassis::pushUntilStopped(bool forwards, int power, int timeoutMs, float stillInPerS) {
    waitUntilDone();
    if (power <= 0 || timeoutMs <= 0) {
        return false;
    }
    const float still_in_per_tick = std::max(stillInPerS, 0.0f) * static_cast<float>(kPeriodMs) / 1000.0f;
    const int signed_power = forwards ? power : -power;
    drivetrain.leftMotors->move(signed_power);
    drivetrain.rightMotors->move(signed_power);
    const std::uint32_t start = pros::millis();
    const auto raw_pose = [this] {
        const OdomSample now = sample();
        return lemlib::Pose(now.pose.x - now.nudge_x, now.pose.y - now.nudge_y, now.pose.theta);
    };
    lemlib::Pose last = raw_pose();
    std::uint32_t stopped_since = 0;
    bool contact = false;
    util::History<Point, kHistorySize> samples;
    samples.push(start, {last.x, last.y});
    while (pros::millis() - start < static_cast<std::uint32_t>(timeoutMs)) {
        pros::delay(kPeriodMs);
        const std::uint32_t now_ms = pros::millis();
        const lemlib::Pose pose = raw_pose();
        samples.push(now_ms, {pose.x, pose.y});
        const bool still = std::hypot(pose.x - last.x, pose.y - last.y) < still_in_per_tick;
        last = pose;
        if (!still || now_ms - start < cfg::kPushMinMs) {
            stopped_since = 0;
        } else if (stopped_since == 0) {
            stopped_since = now_ms;
        } else if (now_ms - stopped_since >= cfg::kPushStoppedMs) {
            contact = true;
            break;
        }
    }
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    const auto& newest = samples.newest();
    const auto* then = samples.at_least(newest.ms, cfg::kPushFallbackWindowMs);
    last_push_net_in_ = then != nullptr ? std::hypot(newest.value.x - then->value.x, newest.value.y - then->value.y)
                                        : std::numeric_limits<float>::quiet_NaN();
    return contact;
}

/**
 * Resets odometry from a goal the robot is pressed against: pushes toward it until odometry stops, then puts the pose
 * `distance` from the goal along the IMU heading. A push that timed out still resets (the fallback) if it had nearly
 * settled and the correction is small; otherwise, or if the correction is over maxCorrection, the reset is skipped.
 * Either way the drive is left pushing at holdPower for the next motion to take over from.
 */
bool Chassis::setPoseFromGoal(float goalX, float goalY, GoalPoseParams params) {
    const auto hold = [this, &params] {
        if (params.holdPower > 0) {
            const int power = params.forwards ? params.holdPower : -params.holdPower;
            drivetrain.leftMotors->move(power);
            drivetrain.rightMotors->move(power);
        }
    };
    bool fallback = false;
    if (params.pushPower > 0 &&
        !pushUntilStopped(params.forwards, params.pushPower, params.pushTimeout, params.stillInPerS)) {
        if (!(last_push_net_in_ < cfg::kPushFallbackNetIn)) {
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
    const float distance = seat_distance(params.distance, params.forwards);
    const float x = goalX + side * distance * std::cos(heading);
    const float y = goalY - side * distance * std::sin(heading);
    const float max_correction =
        fallback ? std::min(params.maxCorrection, cfg::kPushFallbackMaxCorrectionIn) : params.maxCorrection;
    if (std::hypot(x - now.x, y - now.y) > max_correction) {
        reset_dx_ = 0.0f;
        reset_dy_ = 0.0f;
        ++reset_skips_;
        hold();
        return false;
    }
    setPose(x, y, now.theta);
    if (fallback) {
        ++reset_fallbacks_;
    }
    hold();
    return true;
}

}
