#include "vision/localizer.hpp"
#include "config/ports.hpp"
#include "config/vision.hpp"
#include "constants/field.hpp"
#include "devices.hpp"
#include "pros/ai_vision.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include "util/angle.hpp"
#include "util/history.hpp"
#include "util/units.hpp"
#include "vision/pose_filter.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <mutex>

namespace vision::localizer {

namespace {

namespace cfg = config::vision;

// The localizer follows odometry every tick and reads the camera every kCameraEveryTicks ticks. It keeps
// kHistorySize ticks of odometry (1.28 s), longer than the camera's latency.
constexpr std::uint32_t kTickMs = 10;
constexpr std::uint32_t kCameraEveryTicks = cfg::kCameraReadMs / kTickMs;
constexpr std::size_t kHistorySize = 128;
constexpr std::uint32_t kResetPollMs = 10;

constexpr Camera kCamera{cfg::kCameraHeightMm,
                         cfg::kFocalXPx,
                         cfg::kFocalYPx,
                         cfg::kCenterXPx,
                         cfg::kCenterYPx,
                         cfg::kCameraPitchDeg,
                         cfg::kCameraForwardIn * util::kMmPerIn,
                         cfg::kCameraRightIn * util::kMmPerIn,
                         cfg::kCameraYawDeg};

using OdomHistory = util::History<Pose, kHistorySize>;

// Raw odometry (without the camera feed's own nudges, so sliding odometry toward the estimate never reads back as
// driving), the nudges since the last setPose, and how many setPoses there have been.
struct OdomRead {
    Pose raw;
    double nudge_x_mm;
    double nudge_y_mm;
    std::uint32_t resets;
};

// The localizer task's state between ticks.
struct State {
    PoseFilter filter;
    OdomHistory history;
    Pose odom{};
    std::uint32_t resets = 0;
    std::array<Detection, kMaxDetections> tags{};
    std::array<Detection, kMaxDetections> last_tags{};
    std::size_t last_count = 0;
    bool configured = false;
    std::optional<std::uint32_t> last_fix_ms;
    // Detached (detach_odometry()): turns raw odometry into the localizer's frame, x_mm and y_mm a shift and
    // heading_deg a turn (clockwise) applied before it. Zero otherwise.
    Pose frame{};
    std::uint32_t accepted = 0;
    std::uint32_t reads = 0;
    Snapshot published;
};

pros::Mutex shared_mutex;
Snapshot shared;
// detach_odometry(): the camera feed stops, and the estimate keeps its own frame across setPoses.
std::atomic<bool> detached{false};

/** A pose in mm as the field-frame inches the rest of the code uses. */
FieldPose to_field_pose(const Pose& pose) {
    return {pose.x_mm / util::kMmPerIn, pose.y_mm / util::kMmPerIn, pose.heading_deg};
}

/** Makes `next` the snapshot snapshot() returns. */
void publish(const Snapshot& next) {
    const std::lock_guard lock(shared_mutex);
    shared = next;
}

/** Sets the sensor to detect the field's tags only. False if it isn't answering. */
bool configure(pros::AIVision& sensor) {
    using pros::AivisionModeType;
    return sensor.enable_detection_types(AivisionModeType::tags) != PROS_ERR &&
           sensor.disable_detection_types(AivisionModeType::colors, AivisionModeType::objects) != PROS_ERR &&
           sensor.set_tag_family(pros::AivisionTagFamily::tag_21H7, true) != PROS_ERR;
}

/** Reads the tags in view into `tags`: how many, or nothing if the sensor is not answering. */
std::optional<std::size_t> read_tags(pros::AIVision& sensor, std::array<Detection, kMaxDetections>& tags) {
    const std::int32_t objects = sensor.get_object_count();
    if (objects == PROS_ERR) {
        return std::nullopt;
    }
    std::size_t count = 0;
    for (std::int32_t i = 0; i < objects && count < tags.size(); ++i) {
        const pros::AIVision::Object object = sensor.get_object(static_cast<std::uint32_t>(i));
        if (!pros::AIVision::is_type(object, pros::AivisionDetectType::tag)) {
            continue;
        }
        const auto& tag = object.object.tag;
        tags[count++] = {object.id,
                         {{{static_cast<double>(tag.x0), static_cast<double>(tag.y0)},
                           {static_cast<double>(tag.x1), static_cast<double>(tag.y1)},
                           {static_cast<double>(tag.x2), static_cast<double>(tag.y2)},
                           {static_cast<double>(tag.x3), static_cast<double>(tag.y3)}}}};
    }
    return count;
}

/**
 * The three tallest tags in view, tallest first, unsolved, for calibrating against a tape measure or the log; empty
 * past the last one.
 */
std::array<std::optional<RawTag>, 3> tallest_tags(std::span<const Detection> tags) {
    std::array<std::optional<RawTag>, 3> tallest;
    for (const Detection& tag : tags) {
        const auto [top_left, top_right, bottom_right, bottom_left] = order_corners(tag.corners);
        std::optional<RawTag> raw = RawTag{tag.id,
                                           (top_left.u + top_right.u + bottom_right.u + bottom_left.u) / 4.0,
                                           (top_left.v + top_right.v + bottom_right.v + bottom_left.v) / 4.0,
                                           ((top_right.u - top_left.u) + (bottom_right.u - bottom_left.u)) / 2.0,
                                           ((bottom_left.v - top_left.v) + (bottom_right.v - top_right.v)) / 2.0,
                                           {top_left, top_right, bottom_right, bottom_left}};
        for (std::optional<RawTag>& slot : tallest) {
            if (!slot || raw->height_px > slot->height_px) {
                std::swap(slot, raw);
                if (!raw) {
                    break;
                }
            }
        }
    }
    return tallest;
}

/** Odometry from the chassis (which owns the IMU), in mm, without the camera's own nudges. */
OdomRead read_odometry() {
    const crimson::Chassis::OdomSample sample = chassis.sample();
    return {{(sample.pose.x - sample.nudge_x) * util::kMmPerIn, (sample.pose.y - sample.nudge_y) * util::kMmPerIn,
             sample.pose.theta},
            sample.nudge_x * util::kMmPerIn,
            sample.nudge_y * util::kMmPerIn,
            sample.resets};
}

/**
 * One tick of the camera feed: slides odometry toward the filter's estimate (x and y), at most cfg::kCameraFeedInPerS,
 * only while the estimate is within cfg::kCameraFeedMaxIn of raw odometry, ignoring gaps under the deadband.
 */
void feed_odometry(const Pose& estimate, const OdomRead& odom) {
    if (!cfg::kCameraFeedsOdometry || detached) {
        return;
    }
    const double want_x = estimate.x_mm - odom.raw.x_mm;
    const double want_y = estimate.y_mm - odom.raw.y_mm;
    if (std::hypot(want_x, want_y) > cfg::kCameraFeedMaxIn * util::kMmPerIn) {
        return;
    }
    const double gap_x = want_x - odom.nudge_x_mm;
    const double gap_y = want_y - odom.nudge_y_mm;
    const double gap = std::hypot(gap_x, gap_y);
    if (gap < cfg::kCameraFeedDeadbandIn * util::kMmPerIn) {
        return;
    }
    const double step = std::min(gap, cfg::kCameraFeedInPerS * util::kMmPerIn * kTickMs / 1000.0);
    chassis.nudge(static_cast<float>(gap_x / gap * step / util::kMmPerIn),
                  static_cast<float>(gap_y / gap * step / util::kMmPerIn));
}

/** Whether every part of a pose is a number. */
bool finite(const Pose& pose) {
    return std::isfinite(pose.x_mm) && std::isfinite(pose.y_mm) && std::isfinite(pose.heading_deg);
}

/** Odometry at `ms`, straight-line between samples; nothing if `ms` is older than everything kept. */
std::optional<Pose> odometry_at(const OdomHistory& history, std::uint32_t ms) {
    if (history.size() == 0 || ms < history.oldest().ms) {
        return std::nullopt;
    }
    for (std::size_t i = history.size() - 1; i > 0; --i) {
        const OdomHistory::Entry& before = history.oldest(i - 1);
        const OdomHistory::Entry& after = history.oldest(i);
        if (ms >= after.ms) {
            return after.value;
        }
        if (ms >= before.ms) {
            const double f = static_cast<double>(ms - before.ms) / static_cast<double>(after.ms - before.ms);
            return Pose{before.value.x_mm + f * (after.value.x_mm - before.value.x_mm),
                        before.value.y_mm + f * (after.value.y_mm - before.value.y_mm),
                        before.value.heading_deg + f * (after.value.heading_deg - before.value.heading_deg)};
        }
    }
    return history.oldest().value;
}

/** Whether two reads saw exactly the same corners: the sensor handing back the same picture. */
bool same_view(std::span<const Detection> a, std::span<const Detection> b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i].id != b[i].id) {
            return false;
        }
        for (std::size_t k = 0; k < a[i].corners.size(); ++k) {
            if (a[i].corners[k].u != b[i].corners[k].u || a[i].corners[k].v != b[i].corners[k].v) {
                return false;
            }
        }
    }
    return true;
}

/** Moves each candidate from where the robot was when the picture was taken to where odometry says it is now. */
void move_forward(Solution& solution, const Pose& then, const Pose& now) {
    for (std::size_t i = 0; i < solution.count; ++i) {
        Pose& pose = solution.candidates[i].pose;
        pose.x_mm += now.x_mm - then.x_mm;
        pose.y_mm += now.y_mm - then.y_mm;
        pose.heading_deg += now.heading_deg - then.heading_deg;
    }
}

/** `raw` turned by frame.heading_deg (clockwise) and then shifted by frame's x and y. */
Pose in_frame(const Pose& raw, const Pose& frame) {
    const double turn = util::deg_to_rad(frame.heading_deg);
    const double c = std::cos(turn);
    const double s = std::sin(turn);
    return {raw.x_mm * c + raw.y_mm * s + frame.x_mm, -raw.x_mm * s + raw.y_mm * c + frame.y_mm,
            raw.heading_deg + frame.heading_deg};
}

/**
 * Follows odometry one tick. A setPose is a teleport, not driving: the estimate starts over at the new pose. Otherwise
 * the filter moves by however far odometry did. Detached, a setPose instead moves the localizer's frame so odometry
 * carries on from where it was in it, and the estimate keeps going. Returns whether odometry teleported. Leaves
 * read.raw in the localizer's frame.
 */
bool follow_odometry(State& state, OdomRead& read, std::uint32_t now_ms, double dt_s) {
    const bool teleported = read.resets != state.resets;
    const bool own_frame = detached;
    if (own_frame && teleported && finite(read.raw) && finite(state.odom)) {
        const double turn = state.odom.heading_deg - read.raw.heading_deg;
        const Pose turned = in_frame(read.raw, {0.0, 0.0, turn});
        state.frame = {state.odom.x_mm - turned.x_mm, state.odom.y_mm - turned.y_mm, turn};
        state.resets = read.resets;
    }
    if (own_frame) {
        read.raw = in_frame(read.raw, state.frame);
    }
    const Pose& now = read.raw;
    const bool odom_ok = finite(now);
    if (read.resets != state.resets && odom_ok) {
        state.resets = read.resets;
        state.filter.reset(now, cfg::kResetSigmaMm);
        state.history.clear();
        state.last_fix_ms.reset();
        state.last_count = 0;
    } else if (odom_ok && finite(state.odom)) {
        state.filter.predict(now.x_mm - state.odom.x_mm, now.y_mm - state.odom.y_mm,
                             now.heading_deg - state.odom.heading_deg, dt_s);
    } else {
        state.filter.predict(0.0, 0.0, 0.0, dt_s);
    }
    if (odom_ok) {
        state.odom = now;
        state.history.push(now_ms, now);
    }
    return teleported;
}

/**
 * Judges a new read and, if it is a fresh picture of a robot that was nearly still, solves it with the heading the
 * robot had when it was taken, brings the answers up to now, and hands the ones close enough to trust to the filter.
 * Sets next's outcome (and correction on an accepted fix) and `solution`; returns the filter's verdict.
 */
Fix judge_picture(State& state, std::span<const Detection> seen, std::uint32_t now_ms, Snapshot& next,
                  Solution& solution) {
    const bool repeat = same_view(seen, std::span<const Detection>(state.last_tags).first(state.last_count));
    const std::optional<Pose> then = odometry_at(state.history, now_ms - cfg::kCameraLatencyMs);
    const std::optional<Pose> lead = odometry_at(state.history, now_ms - cfg::kCameraLatencyMs - cfg::kStillLeadMs);
    double speed_in_s = 0.0;
    double turn_deg_s = 0.0;
    if (then && lead) {
        const auto rates = [&](const Pose& a, const Pose& b, double seconds) {
            speed_in_s = std::max(speed_in_s, std::hypot(b.x_mm - a.x_mm, b.y_mm - a.y_mm) / util::kMmPerIn / seconds);
            turn_deg_s = std::max(turn_deg_s, std::fabs(b.heading_deg - a.heading_deg) / seconds);
        };
        rates(*lead, *then, cfg::kStillLeadMs / 1000.0);
        rates(*then, state.odom, cfg::kCameraLatencyMs / 1000.0);
    }

    if (seen.empty()) {
        next.outcome = Outcome::NoTags;
        return Fix::None;
    }
    if (repeat) {
        next.outcome = Outcome::Stale;
        return Fix::None;
    }
    if (!then || !lead) {
        next.outcome = Outcome::NoHistory;
        return Fix::None;
    }
    if (turn_deg_s > cfg::kStillMaxDegPerS) {
        next.outcome = Outcome::Turning;
        return Fix::None;
    }
    if (speed_in_s > cfg::kStillMaxInPerS) {
        next.outcome = Outcome::Moving;
        return Fix::None;
    }

    const Pose before = state.filter.pose();
    const double heading_then = before.heading_deg - (state.odom.heading_deg - then->heading_deg);
    solution = solve(seen, heading_then, kCamera);
    move_forward(solution, *then, state.odom);
    Solution usable;
    for (std::size_t i = 0; i < solution.count; ++i) {
        if (solution.candidates[i].range_mm <= cfg::kCameraMaxRangeIn * util::kMmPerIn) {
            usable.candidates[usable.count++] = solution.candidates[i];
        }
    }
    if (solution.count > 0 && usable.count == 0) {
        next.outcome = Outcome::TooFar;
        return Fix::None;
    }
    const Fix fix = state.filter.update(usable);
    if (fix == Fix::Accepted) {
        state.last_fix_ms = now_ms;
        ++state.accepted;
        const Pose after = state.filter.pose();
        next.correction_in = std::hypot(after.x_mm - before.x_mm, after.y_mm - before.y_mm) / util::kMmPerIn;
    }
    next.outcome = fix == Fix::Accepted    ? Outcome::Accepted
                   : fix == Fix::Ambiguous ? Outcome::Ambiguous
                   : fix == Fix::Rejected  ? Outcome::Rejected
                                           : Outcome::NoFit;
    return fix;
}

/** Reads the camera and builds the snapshot for this read: status, counts, the best fit and the tallest tag. */
Snapshot read_camera(State& state, pros::AIVision& sensor, std::uint32_t now_ms) {
    state.configured = state.configured || configure(sensor);
    const std::optional<std::size_t> count = state.configured ? read_tags(sensor, state.tags) : std::nullopt;
    state.configured = count.has_value();

    Snapshot next;
    next.correction_in = state.published.correction_in;
    if (!count) {
        next.status = Status::NoSensor;
        return next;
    }
    const auto seen = std::span<const Detection>(state.tags).first(*count);
    Solution solution;
    const Fix fix = judge_picture(state, seen, now_ms, next, solution);

    const bool recent = state.last_fix_ms && now_ms - *state.last_fix_ms <= cfg::kLockHoldMs;
    next.status = fix == Fix::Ambiguous ? Status::Ambiguous : recent ? Status::Locked : Status::Searching;
    next.tags = static_cast<int>(*count);
    next.candidates = static_cast<int>(solution.count);
    const std::array<std::optional<RawTag>, 3> tallest = tallest_tags(seen);
    next.raw = tallest[0];
    next.more_raw = {tallest[1], tallest[2]};
    if (solution.count > 0) {
        next.fix = to_field_pose(solution.candidates[0].pose);
        next.goals = solution.candidates[0].goals;
        next.error_px = solution.candidates[0].error_px;
        next.range_in = solution.candidates[0].range_mm / util::kMmPerIn;
    }
    std::copy(seen.begin(), seen.end(), state.last_tags.begin());
    state.last_count = seen.size();
    next.read_ms = now_ms;
    next.reads = ++state.reads;
    return next;
}

/**
 * The localizer task: every tick it follows odometry and publishes the estimate; every kCameraEveryTicks it reads the
 * camera; then the camera feed slides odometry toward the estimate (not on a tick that just saw a setPose). It starts
 * from odometry, which main.cpp has already put at config::drivetrain::kStart*.
 */
void run() {
    pros::AIVision sensor(config::ports::kVision);
    State state;
    const OdomRead first = read_odometry();
    state.odom = first.raw;
    state.resets = first.resets;
    state.filter.reset(state.odom, cfg::kBootSigmaMm);
    state.published.pose = to_field_pose(state.odom);
    publish(state.published);

    std::uint32_t tick = 0;
    std::uint32_t last_ms = pros::millis();
    std::uint32_t wake_ms = last_ms;
    while (true) {
        const std::uint32_t now_ms = pros::millis();
        OdomRead read = read_odometry();
        const bool odom_ok = finite(read.raw);
        const double dt_s = static_cast<double>(now_ms - last_ms) / 1000.0;
        last_ms = now_ms;
        const bool teleported = follow_odometry(state, read, now_ms, dt_s);

        if (++tick % kCameraEveryTicks == 0) {
            Snapshot next = read_camera(state, sensor, now_ms);
            if (!odom_ok) {
                next.status = Status::NoOdometry;
            }
            next.accepted = state.accepted;
            state.published = next;
        }

        state.published.pose = to_field_pose(state.filter.pose());
        publish(state.published);
        if (odom_ok && !teleported) {
            feed_odometry(state.filter.pose(), read);
        }
        pros::Task::delay_until(&wake_ms, kTickMs);
    }
}

/** The name an odometry reset's outcome is printed as. */
const char* reset_name(ResetOutcome outcome) {
    switch (outcome) {
    case ResetOutcome::Applied:
        return "applied";
    case ResetOutcome::Agreed:
        return "agreed";
    case ResetOutcome::TooFar:
        return "too_far";
    case ResetOutcome::NoCamera:
        return "no_camera";
    case ResetOutcome::StillMoving:
        return "still_moving";
    }
    return "?";
}

/** Prints an odometry reset's outcome on the terminal and returns it. */
ResetResult report(ResetOutcome outcome, double difference_in) {
    std::printf("ODOM_RESET,%s,%.2f\n", reset_name(outcome), difference_in);
    return {outcome, difference_in};
}

}

/** Starts the localizer task. */
void start() {
    pros::Task task(run, "Localizer");
}

/** The latest estimate and camera status. */
Snapshot snapshot() {
    const std::lock_guard lock(shared_mutex);
    return shared;
}

/**
 * For the odometry check: from now on the camera feed leaves odometry alone, so odometry's own error isn't corrected,
 * and a setPose no longer restarts the estimate: odometry's moves are turned into the frame the estimate was already
 * in (the field, from config::drivetrain::kStart* at boot), so it keeps solving and logging in the field frame while
 * odometry starts over at (0, 0, 0). Until the next program start.
 */
void detach_odometry() {
    detached = true;
}

/**
 * For autons: waits for the current motion, then for the robot to stand still for still_ms with `fixes` new accepted
 * camera pictures, then moves odometry's x and y to the camera's (keeping the IMU heading: the camera only measures
 * heading with two goals in view). Leaves odometry alone if they disagree by less than min_correction_in or more than
 * max_correction_in, or after timeout_ms.
 */
ResetResult reset_odometry(const ResetParams& params) {
    chassis.waitUntilDone();
    const std::uint32_t start = pros::millis();
    lemlib::Pose anchor = chassis.getPose();
    std::uint32_t still_since = start;
    std::uint32_t fixes_at_still = snapshot().accepted;
    bool was_still = false;

    while (pros::millis() - start <= params.timeout_ms) {
        const std::uint32_t now = pros::millis();
        const lemlib::Pose odom = chassis.getPose();
        if (std::hypot(odom.x - anchor.x, odom.y - anchor.y) > cfg::kResetStillDriftIn ||
            std::fabs(odom.theta - anchor.theta) > cfg::kResetStillTurnDeg) {
            anchor = odom;
            still_since = now;
            fixes_at_still = snapshot().accepted;
        }

        const Snapshot camera = snapshot();
        const bool still = now - still_since >= params.still_ms;
        was_still = was_still || still;
        const bool fresh = static_cast<int>(camera.accepted - fixes_at_still) >= params.fixes;
        if (still && fresh && camera.status == Status::Locked) {
            const double difference = std::hypot(camera.pose.x_in - odom.x, camera.pose.y_in - odom.y);
            if (difference > params.max_correction_in) {
                return report(ResetOutcome::TooFar, difference);
            }
            if (difference < params.min_correction_in) {
                return report(ResetOutcome::Agreed, difference);
            }
            chassis.setPose(static_cast<float>(camera.pose.x_in), static_cast<float>(camera.pose.y_in), odom.theta);
            return report(ResetOutcome::Applied, difference);
        }
        pros::delay(kResetPollMs);
    }
    return report(was_still ? ResetOutcome::NoCamera : ResetOutcome::StillMoving, 0.0);
}

}
