#pragma once

#include "lemlib/api.hpp"
#include <atomic>
#include <cstdint>
#include <functional>

namespace crimson {

// At full turn one side drives +fastSpeed and the other -slowSpeed (out of 127). 127 / 30 is what every donut in the
// old autons used (partially-beneficial: snacky, teambad). PointWeaver's DEFAULTS (src/editor/types.ts) must match:
// it leaves speeds out of the code when they equal its defaults.
struct DonutParams {
    lemlib::AngularDirection direction = lemlib::AngularDirection::AUTO;
    bool forwards = true;
    int fastSpeed = 127;
    int slowSpeed = 15;
    float earlyExitRange = 0;
    // Re-anchor (from Zach's prelude-to-chaos donut): the goal stays in the hole through a donut, so when it ends the
    // pose is put back on that goal (where it was at the start, goal distance along the new heading), wiping out what
    // odometry drifted while spinning (0.1-0.35 in a donut in the 2026-11-27 logs). Only if the donut really stayed on
    // the goal: the IMU heading ended within reanchorMaxDeg of theta, and the goal position odometry implies moved less
    // than reanchorMaxDriftIn. Otherwise (the donut left the goal) the pose is left alone. Off unless asked for:
    // goalDistance has to match the distance the auton resets from the goal with, or it re-anchors off by the difference.
    bool reanchor = false;
    float goalDistance = 0.0f; // 0 uses kGoalResetFrontIn or kGoalResetBackIn to match `forwards`
    float reanchorMaxDeg = 10.0f;
    float reanchorMaxDriftIn = 2.0f;
};

// The v1 robot's curve: exit along exitHeading, aim for a point entryLength short of the target along entryHeading,
// then turn and drive the last leg in. Speeds out of 127; minSpeed keeps the first two legs chained without stopping.
struct CurveParams {
    bool forwards = true;
    int minSpeed = 10;
    int maxSpeed = 127;
    int exitMaxSpeed = 127;  // the short straight exit leg; lower it to keep the robot from swinging wide
    float exitBias = 0.0f;  // 0-1: turn the exit carrot toward the entry carrot to start the curve sooner
    float entryBias = 0.0f; // 0-1: same for the entry carrot; also tilts the final approach off entryHeading
    int finalMaxSpeed = 127; // last leg into the target, e.g. slow onto a goal
    int finalTimeout = 800;
    // Shift the carrot nearest the target this far (in) off the approach line toward the inside of the turn, so
    // momentum carries the robot onto the line instead of past it: curve()'s entry carrot, curveReverse()'s last one.
    // curveReverse() takes it from `drive`, not `path`, so it doesn't move the path it reverses.
    float lead = 0.0f;
    // curveReverse() only (in `drive`): once squared up at (fromX, fromY), drive straight on this far along
    // exitHeading, e.g. into a loader to load.
    float deeper = 0.0f;
};

// moveClawTo() / moveBackTo(): speeds out of 127; earlyExitRange ends the drive once the claw (or back point) is that
// close to where it is going.
struct ClawPointParams {
    int maxSpeed = 127;
    int minSpeed = 0;
    float earlyExitRange = 0;
};

// moveBackTo(): the point on the back that meets a goal, behind the robot's centre, and the goal's radius (in).
inline constexpr float kBackPointIn = 4.5f;
inline constexpr float kGoalRadiusIn = 3.0f;

// Goal center to robot center when the robot is pressed against a goal, in inches
// (LemLib units; / 2.54 converts cm). Front and back differ on the new robot.
inline constexpr float kGoalResetFrontIn = 15.0f / 2.54f; // front of the robot against the goal
inline constexpr float kGoalResetBackIn = 22.0f / 2.54f;  // back of the robot against the goal

struct GoalPoseParams {
    bool forwards = false;     // true: front against the goal; false: back against it
    float distance = 0.0f;     // 0 uses kGoalResetFrontIn or kGoalResetBackIn to match `forwards`
    float maxCorrection = 10;
};

// Every pose in and out of this class is in the field frame of constants/field_constants.hpp, the one the camera and
// PointWeaver use: (0, 0) is the corner on blue's right, +X runs from the blue wall to the red wall, and heading 0
// faces red, turning clockwise. LemLib's own frame (heading 0 along its +Y) is kept inside: the overrides below turn
// field (x, y) into LemLib (-y, x) and back. Headings are the same number in both frames, so turnToHeading,
// swingToHeading and donut need no override.
class Chassis : public lemlib::Chassis {
public:
    using lemlib::Chassis::Chassis;

    lemlib::Pose getPose(bool radians = false, bool standardPos = false);
    void setPose(float x, float y, float theta, bool radians = false);
    void setPose(lemlib::Pose pose, bool radians = false);
    void turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params = {}, bool async = true);
    void swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout,
                      lemlib::SwingToPointParams params = {}, bool async = true);
    void moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams params = {},
                    bool async = true);
    void moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params = {}, bool async = true);

    // Goes up by one every time setPose teleports odometry (auton start, goal resets), so anything following odometry
    // by its motion can tell a reset from real driving.
    std::uint32_t poseResets() const;

    void donut(float theta, int timeout, DonutParams params = {}, bool async = true);
    // Drive forwards until the claw, not the robot's centre, is on (x, y): it steers the robot to face the point and
    // stops it clawOffsetIn() short, read every cycle (claw ahead of the robot's centre, in). Off line after a bad
    // donut, it turns onto the pin instead of driving its centre to a fixed spot and knocking the pin away.
    // distTraveled (waitUntil) counts the robot's centre.
    void moveClawTo(float x, float y, std::function<float()> clawOffsetIn, int timeout, ClawPointParams params = {},
                    bool async = true);
    // Back onto the goal at (goalX, goalY) by the back point (kBackPointIn behind the centre), not the robot's centre:
    // steers the back to face the goal and stops with that point on the goal's edge (kGoalRadiusIn out), so it squares
    // up onto the goal even from off line. distTraveled (waitUntil) counts the robot's centre.
    void moveBackTo(float goalX, float goalY, int timeout, ClawPointParams params = {}, bool async = true);
    // From the current pose to (x, y); headings are the robot's own facing at the exit and entry points.
    void curve(float x, float y, float exitHeading, float entryHeading, float exitLength, float entryLength,
               int timeout, CurveParams params = {});
    // Drive curve()'s path backwards: the path curve(x, y, ...) with `path` would take from (fromX, fromY), run from
    // (x, y) back to (fromX, fromY) and end squared up at exitHeading (e.g. goal to loader along the loader-to-goal
    // curve). `drive` sets the speeds: minSpeed and maxSpeed for the first two legs, finalMaxSpeed and finalTimeout
    // for the last.
    void curveReverse(float fromX, float fromY, float x, float y, float exitHeading, float entryHeading,
                      float exitLength, float entryLength, const CurveParams& path, int timeout,
                      CurveParams drive = {});
    bool setPoseFromGoal(float goalX, float goalY, GoalPoseParams params = {});
    // The robot's front (or back) is pressed against the goal at (goalX, goalY); keeps
    // the IMU heading and always applies the reset.
    bool resetFromGoalFront(float goalX, float goalY);
    bool resetFromGoalBack(float goalX, float goalY);

private:
    // moveClawTo() and moveBackTo(): drive (forwards, or backwards) until the point offsetIn() ahead of the centre
    // along the drive direction is on (x, y).
    void moveOffsetTo(float x, float y, std::function<float()> offsetIn, bool forwards, int timeout,
                      ClawPointParams params, bool async);

    std::atomic<std::uint32_t> pose_resets_{0};
};

}
