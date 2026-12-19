#pragma once

#include "vision/tag_solver.hpp"

namespace vision {

// One value and its variance, filtered.
class Kalman1D {
public:
    void reset(double value, double variance);
    void predict(double control, double process_variance);
    void correct(double innovation, double measurement_variance);

    /** The filtered value. */
    double value() const {
        return value_;
    }

    /** Its variance. */
    double variance() const {
        return variance_;
    }

private:
    double value_ = 0.0;
    double variance_ = 0.0;
};

// What a camera solution did to the estimate.
enum class Fix { None, Accepted, Ambiguous, Rejected };

// X, Y and heading each run a 1D filter. Odometry is the feedforward for all three: each step moves the estimate by
// however far odometry moved, and uncertainty grows with the distance driven (odometry drifts as it goes), plus a
// little with time. The camera then only has to correct odometry's drift.
class PoseFilter {
public:
    void reset(const Pose& start, double sigma_mm = 300.0);
    void predict(double dx_mm, double dy_mm, double dheading_deg, double dt_s);
    Fix update(const Solution& solution);

    Pose pose() const;

private:
    void apply(const Candidate& candidate);

    Kalman1D x_;
    Kalman1D y_;
    Kalman1D heading_;
    Candidate pending_{};
    int pending_frames_ = 0;
};

}
