#include "vision/pose_filter.hpp"
#include "config/vision.hpp"
#include "util/angle.hpp"
#include <cmath>
#include <limits>

namespace vision {

namespace cfg = config::vision;

namespace {

/** value squared. */
constexpr double square(double value) {
    return value * value;
}

/**
 * A camera fix's position variance: its base uncertainty plus a share of its range, smaller when it saw two or more
 * goals.
 */
double position_variance(const Candidate& candidate) {
    const double sigma = cfg::kBaseSigmaMm + cfg::kSigmaPerRange * candidate.range_mm;
    return square(candidate.goals >= 2 ? sigma * cfg::kManyGoalsSigmaScale : sigma);
}

}

/** Starts over at value with this variance. */
void Kalman1D::reset(double value, double variance) {
    value_ = value;
    variance_ = variance;
}

/**
 * Moves by `control` (how far the state is known to have moved since the last step), growing the variance by
 * process_variance.
 */
void Kalman1D::predict(double control, double process_variance) {
    value_ += control;
    variance_ += process_variance;
}

/** Blends in a measurement `innovation` away from the value, weighted by the two variances. */
void Kalman1D::correct(double innovation, double measurement_variance) {
    const double gain = variance_ / (variance_ + measurement_variance);
    value_ += gain * innovation;
    variance_ *= 1.0 - gain;
}

/**
 * Starts over at `start`, sigma_mm unsure of the position (a setPose the robot trusts can pass less than boot's
 * default).
 */
void PoseFilter::reset(const Pose& start, double sigma_mm) {
    x_.reset(start.x_mm, square(sigma_mm));
    y_.reset(start.y_mm, square(sigma_mm));
    heading_.reset(start.heading_deg, square(cfg::kStartHeadingSigmaDeg));
    pending_frames_ = 0;
}

/**
 * Moves the estimate by however far odometry moved, the uncertainty growing with the distance driven and a little with
 * time.
 */
void PoseFilter::predict(double dx_mm, double dy_mm, double dheading_deg, double dt_s) {
    const double position_noise =
        cfg::kOdomDriftMm2PerMm * std::hypot(dx_mm, dy_mm) + square(cfg::kPositionDriftMmPerRootS) * dt_s;
    x_.predict(dx_mm, position_noise);
    y_.predict(dy_mm, position_noise);
    heading_.predict(dheading_deg, square(cfg::kHeadingDriftDegPerRootS) * dt_s);
}

/**
 * Takes a camera solution. One candidate inside the gate is applied; several are ambiguous. One clear answer far from
 * the estimate is either a glitch or odometry being wrong: it is rejected until kRelockFrames repeat it in the same
 * place (candidates are already moved forward to now, so a moving robot still repeats in place), then the estimate
 * jumps there.
 */
Fix PoseFilter::update(const Solution& solution) {
    if (solution.count == 0) {
        return Fix::None;
    }

    const Candidate* nearest = nullptr;
    double nearest_distance = std::numeric_limits<double>::infinity();
    std::size_t inside_gate = 0;

    for (std::size_t i = 0; i < solution.count; ++i) {
        const Candidate& candidate = solution.candidates[i];
        const double variance = position_variance(candidate);
        const double distance = square(candidate.pose.x_mm - x_.value()) / (x_.variance() + variance) +
                                square(candidate.pose.y_mm - y_.value()) / (y_.variance() + variance);
        inside_gate += distance <= square(cfg::kGateSigmas) ? 1 : 0;
        if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest = &candidate;
        }
    }

    if (inside_gate == 1) {
        apply(*nearest);
        pending_frames_ = 0;
        return Fix::Accepted;
    }
    if (solution.count > 1) {
        return Fix::Ambiguous;
    }

    const Candidate& only = solution.candidates[0];
    const bool repeat = pending_frames_ > 0 && std::hypot(only.pose.x_mm - pending_.pose.x_mm,
                                                          only.pose.y_mm - pending_.pose.y_mm) < cfg::kRelockRadiusMm;
    pending_ = only;
    pending_frames_ = repeat ? pending_frames_ + 1 : 1;
    if (pending_frames_ < cfg::kRelockFrames) {
        return Fix::Rejected;
    }

    const double variance = position_variance(only);
    x_.reset(only.pose.x_mm, variance);
    y_.reset(only.pose.y_mm, variance);
    pending_frames_ = 0;
    return Fix::Accepted;
}

/** The estimate, heading wrapped to [0, 360). */
Pose PoseFilter::pose() const {
    return {x_.value(), y_.value(), util::wrap_degrees(heading_.value())};
}

/** Corrects the estimate with a fix: x and y always, heading only if the fix measured it. */
void PoseFilter::apply(const Candidate& candidate) {
    const double variance = position_variance(candidate);
    x_.correct(candidate.pose.x_mm - x_.value(), variance);
    y_.correct(candidate.pose.y_mm - y_.value(), variance);
    if (candidate.yaw_solved) {
        const double innovation = util::wrap_signed_degrees(candidate.pose.heading_deg - heading_.value());
        heading_.correct(innovation, square(cfg::kYawSigmaDeg));
    }
}

}
