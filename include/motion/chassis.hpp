#pragma once

#include "config/drivetrain.hpp"
#include "lemlib/api.hpp"
#include <atomic>
#include <cstdint>
#include <functional>
#include <utility>

// The chassis in the field frame, with goal resets, pushes and donuts.
namespace crimson {

// How a donut turns. PointWeaver writes these fields by name, in this order, and leaves out any that equal the
// defaults here (config/drivetrain.hpp), so keep the order and keep its defaults in step.
struct DonutParams {
    lemlib::AngularDirection direction = lemlib::AngularDirection::AUTO;
    bool forwards = true;
    // At full turn one side drives +fastSpeed and the other -slowSpeed (out of 127).
    int fastSpeed = config::drivetrain::kDonutFastSpeed;
    int slowSpeed = config::drivetrain::kDonutSlowSpeed;
    float earlyExitRange = 0;
    // Until it first crosses theta, the inner side keeps driving at least minInner (out of 127) the slow way. Without
    // it the inner side's command reaches 0 about 8-10 deg out and the robot parks short of earlyExitRange until its
    // timeout. 0 leaves it off.
    int minInner = 0;
    // Stall rescue: once jammed (config/drivetrain.hpp's kDonutStall*: the heading barely moving at full split while
    // the outer side is nearly stopped too), the inner side drives at stallInner (out of 127) for a moment, the outer
    // side unchanged; it can repeat. Only on a jam: boosting a slip spins the robot off the goal. 0 leaves it off.
    int stallInner = 0;
    // The donut's own turn gains instead of the chassis's angular PID: spin = kP * error + kD * (change in error per 10
    // ms tick), clamped to (fast + slow) / 2, so it brakes onto its heading instead of coasting past it at full split.
    // kD about 5x kP; under ~30 kP parks short against the goal. With kP set, minInner is ignored and the stall rescue
    // only starts more than 10 deg out. 0 keeps the chassis's PID.
    float kP = 0.0f;
    float kD = 0.0f;
    // Exit hold, ms (kP set only): reaching earlyExitRange doesn't end the donut; the spin and the push into the goal
    // carry on until the turn slows under 20 deg/s or exitHold passes, so the robot stops on the post instead of
    // sliding 0.25-0.55 in off it. 0 ends at the exit.
    float exitHold = 0.0f;
    // Re-anchor: the goal stays in the hole through a donut, so when it ends the pose is put back on that goal (as at
    // the start, goal distance along the new heading), wiping out what odometry drifted while spinning (0.1-0.35 in).
    // Only if the IMU heading ended within reanchorMaxDeg of theta and the goal odometry implies moved under
    // reanchorMaxDriftIn; otherwise the pose is left alone and poseResetSkips() goes up.
    bool reanchor = true;
    // Goal centre to robot centre; 0 uses kGoalResetFrontIn or kGoalResetBackIn to match `forwards`.
    float goalDistance = 0.0f;
    float reanchorMaxDeg = config::drivetrain::kDonutReanchorMaxDeg;
    float reanchorMaxDriftIn = config::drivetrain::kDonutReanchorMaxDriftIn;
};

// How setPoseFromGoal resets odometry from a goal. It first pushes toward the goal at pushPower (out of 127) until
// odometry stops (it hit the goal), so a move that stopped short or a robot still coasting in isn't reset in mid-air;
// no contact within pushTimeout (ms) skips the reset. pushPower 0 resets straight away. PointWeaver writes these
// fields by name, in this order, and leaves out any that equal the defaults.
struct GoalPoseParams {
    // True: the robot's front is against the goal; false: its back.
    bool forwards = false;
    // Goal centre to robot centre; 0 uses kGoalResetFrontIn or kGoalResetBackIn to match `forwards`.
    float distance = 0.0f;
    float maxCorrection = config::drivetrain::kGoalMaxCorrectionIn;
    int pushPower = config::drivetrain::kGoalPushPower;
    int pushTimeout = config::drivetrain::kGoalPushTimeoutMs;
    // Against the goal once odometry moves slower than this (in/s).
    float stillInPerS = config::drivetrain::kGoalStillInPerS;
    // After the reset (applied or skipped), both sides keep pushing toward the goal at this power (out of 127), so the
    // robot stays seated until the next motion (a donut) takes over: stopped, the arm's swing rocked it off the goal.
    // 0 stops the drive.
    int holdPower = 0;
};

// moveClawTo(): speeds out of 127; earlyExitRange ends the drive once the claw is that close to where it is going.
struct ClawPointParams {
    int maxSpeed = 127;
    int minSpeed = 0;
    float earlyExitRange = 0;
};

// Every pose in and out of this class is in the field frame of constants/field.hpp, the one the camera and
// PointWeaver use: (0, 0) is the corner on blue's right, +X runs from the blue wall to the red wall, and heading 0
// faces red, turning clockwise. LemLib's own frame (heading 0 along its +Y) is kept inside: the overrides below turn
// field (x, y) into LemLib (-y, x) and back. Headings are the same number in both frames, so turnToHeading,
// swingToHeading and donut need no override.
class Chassis : public lemlib::Chassis {
public:
    /**
     * lemlib::Chassis's constructor, plus: before any motion has run, count the last motion as done (distTraveled -1),
     * so waitUntilDone() / waitUntil() return straight away. LemLib starts distTraveled at 0 and waitUntilDone() waits
     * for -1, so waiting before the first motion would hang forever.
     */
    template <typename... Args>
    explicit Chassis(Args&&... args) : lemlib::Chassis(std::forward<Args>(args)...) {
        distTraveled = -1;
    }

    lemlib::Pose getPose(bool radians = false, bool standardPos = false);
    void setPose(float x, float y, float theta, bool radians = false);
    void setPose(lemlib::Pose pose, bool radians = false);
    void turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params = {}, bool async = true);
    void swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout,
                      lemlib::SwingToPointParams params = {}, bool async = true);
    void moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams params = {},
                    bool async = true);
    void moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params = {}, bool async = true);
    // Drives forwards until the claw, not the robot's centre, is on (x, y): it steers the robot to face the point and
    // stops it clawOffsetIn() short, read every cycle (the claw's reach ahead of the robot's centre, in). Off line after
    // a bad donut, it turns onto the pin instead of driving its centre to a fixed spot and knocking the pin away.
    // distTraveled (waitUntil) counts the robot's centre.
    void moveClawTo(float x, float y, std::function<float()> clawOffsetIn, int timeout, ClawPointParams params = {},
                    bool async = true);

    std::uint32_t poseResets() const;
    float lastResetDx() const;
    float lastResetDy() const;
    std::uint32_t poseResetSkips() const;
    std::uint32_t poseResetFallbacks() const;

    void nudge(float dx, float dy);
    float nudgeX() const;
    float nudgeY() const;
    // The pose (field frame), the nudge totals and poseResets(), read together so none of them changes in between.
    struct OdomSample {
        lemlib::Pose pose;
        float nudge_x;
        float nudge_y;
        std::uint32_t resets;
    };
    OdomSample sample();

    void donut(float theta, int timeout, DonutParams params = {}, bool async = true);
    bool pushUntilStopped(bool forwards, int power, int timeoutMs,
                          float stillInPerS = config::drivetrain::kPushStillInPerS);
    bool setPoseFromGoal(float goalX, float goalY, GoalPoseParams params = {});

private:
    // moveClawTo()'s worker: drive (forwards, or backwards when false) until the point offsetIn() ahead of the centre
    // along the drive direction is on (x, y).
    void moveOffsetTo(float x, float y, std::function<float()> offsetIn, bool forwards, int timeout,
                      ClawPointParams params, bool async);

    std::atomic<std::uint32_t> pose_resets_{0};
    std::atomic<float> reset_dx_{0.0f};
    std::atomic<float> reset_dy_{0.0f};
    std::atomic<std::uint32_t> reset_skips_{0};
    std::atomic<std::uint32_t> reset_fallbacks_{0};
    // How far raw odometry moved over the last push's last 200 ms (in), for setPoseFromGoal's fallback; NaN if unknown.
    float last_push_net_in_ = 0.0f;
    std::atomic<float> nudge_x_{0.0f};
    std::atomic<float> nudge_y_{0.0f};
    // Held by setPose, nudge and sample, so they read and write the pose and the nudge totals together.
    pros::Mutex pose_mutex_;
};

}
