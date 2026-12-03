#pragma once

#include "lemlib/api.hpp"
#include <atomic>
#include <cstdint>
#include <functional>
#include <utility>

namespace crimson {

// At full turn one side drives +fastSpeed and the other -slowSpeed (out of 127). 127 / 25 since 2026-11-28 (was 35):
// at 127/35 the robot walked off the goal during donuts (centre 8.2-10.7 in from the goal centre, 7.17 seated, runs
// 55/57); at 127/25 it stayed within 7.8. PointWeaver's DEFAULTS (src/editor/types.ts) must match: it leaves speeds
// out of the code when they equal its defaults, so skills donuts follow this too.
struct DonutParams {
    lemlib::AngularDirection direction = lemlib::AngularDirection::AUTO;
    bool forwards = true;
    int fastSpeed = 127;
    int slowSpeed = 25;
    float earlyExitRange = 0;
    // Until it first crosses theta, the inner side keeps driving at least minInner (out of 127) the slow way. Without it
    // the turn command (a PD on the heading error, clamped) falls to the constant forward push near the end, the inner
    // side's command reaches 0 about 8-10 deg out, and the robot parks there short of earlyExitRange and runs out its
    // timeout (every match donut in runs 37 and 39 that didn't hang). 0 (the default) leaves it off; PointWeaver writes
    // it per donut. Keep it right after earlyExitRange: generated code names the fields in this order.
    int minInner = 0;
    // Stall rescue: from kStallAfterMs into the donut, if the turn is at its full split (not settling) but the heading
    // moved under 3.75 deg in the last 150 ms (25 deg/s), the inner side drives at stallInner (out of 127, the same way
    // as minInner) for 250 ms, the outer side unchanged, then it carries on; it can repeat. Logged stalls (runs 37 p7, 39
    // p3, 98 p1, 99 p7) first went under 25 deg/s 0.45-0.59 s in, working donuts never under 39.9; in run 99 the left side
    // at +7-10 V pivoted a jammed robot free. Only on a jam, not a slip: the outer side (the larger command) must also be
    // nearly stopped, its motors averaging under 150 rpm (run 99 p7's jam turned 0-74 rpm; in run 118 p1 the outer
    // wheels slipped on the tile at 360-440 rpm, and the boost spun the robot up to 180 deg/s and walked it 3.4 in off
    // goal 2). 0 (the default) leaves it off. Keep it right after minInner: generated code names the fields in this order.
    int stallInner = 0;
    // Its own turn gains instead of the chassis's angular PID (angular_controller 5.5 / 0 / 40, which every
    // turnToHeading / turnToPoint shares). kP > 0: spin = kP * error + kD * (change in error per 10 ms tick), clamped
    // to (fast + slow) / 2, so it brakes onto its heading instead of coasting past it at full split. 40 / 200 with
    // earlyExitRange 2 (plan of 2026-11-29): it starts braking ~6-7 deg out and hands off at ~13 deg/s. kD ~5x kP:
    // kD 40 with a high kP brakes too late and still overshoots 2.5-5 deg; kP under ~30 parks short against the goal
    // (the push outweighs the spin there). With kP set, minInner is ignored (its floor would hold the full split
    // through the brake) and the stall rescue only starts more than 10 deg out. 0 (the default) keeps the chassis's
    // PID: today's donut. Keep kP, kD right after stallInner: generated code names the fields in this order.
    float kP = 0.0f;
    float kD = 0.0f;
    // Exit hold, in ms (kP set only): reaching earlyExitRange doesn't end the donut; the PD spin and the push into the
    // goal carry on until the turn slows under 20 deg/s (the IMU's gyro) or exitHold ms have passed (or a LemLib exit or
    // the timeout), with no stall boost meanwhile. Ending at the exit stops the push while the robot is still orbiting
    // at ~90 deg/s: on the run 115 bench every PD donut slid 0.25-0.55 in sideways off the post within 0.15 s, and in
    // run 118 that put the claw 0.5-0.7 in off the wall pins. 0 (the default) ends at the exit, as before. Keep it right
    // after kD: generated code names the fields in this order.
    float exitHold = 0.0f;
    // Re-anchor: the goal stays in the hole through a donut, so when it ends the pose is put back on that goal (where
    // it was at the start, goal distance along the new heading), wiping out what odometry drifted while spinning
    // (0.1-0.35 in a donut in the 2026-11-27 logs). Only if the donut really stayed on the goal: the IMU heading ended
    // within reanchorMaxDeg of theta, and the goal position odometry implies moved less than reanchorMaxDriftIn.
    // Otherwise (the donut failed and left the goal) the pose is left alone and poseResetSkips() goes up.
    bool reanchor = true;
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
inline constexpr float kGoalResetBackIn = 18.2f / 2.54f;  // back of the robot against the goal (measured 2026-11-27)

// setPoseFromGoal only resets once the robot is really against the goal: it first pushes toward the goal at
// pushPower (out of 127) until odometry stops moving (it hit the goal), then resets. A move that timed out short of
// the goal, or a robot still coasting in, gets there first instead of being reset in mid-air. No contact within
// pushTimeout (missed the goal, or it slid): the reset is skipped and odometry is left alone. pushPower 0: no push,
// reset straight away (the old behaviour).
struct GoalPoseParams {
    bool forwards = false;     // true: front against the goal; false: back against it
    float distance = 0.0f;     // 0 uses kGoalResetFrontIn or kGoalResetBackIn to match `forwards`
    float maxCorrection = 10;
    int pushPower = 40;        // out of 127
    int pushTimeout = 500;     // ms
    // Against the goal once odometry moves slower than this (in/s; loader pushes use 1). 2, not 1: in run 37 two goal
    // pushes crept against the goal at 1-2 in/s to their 500 ms cap; replayed at 2 they end 0.29 s sooner, with the
    // pose within ~0.2 in and 0.5 deg of where the 1 in/s push stopped.
    float stillInPerS = 2.0f;
    // After the reset (applied or skipped), leave both sides pushing toward the goal at this power (out of 127) instead
    // of stopped, so the robot stays seated until the next motion takes over the drive (a donut). Runs 50/51: with the
    // drive at 0 between the reset and the donut, the arm finishing its swing on the goal rocked the robot or crept it
    // 0.5 in forward off the goal, and the donut didn't grab on. 0 (the default) stops as before. Keep it last:
    // generated code names the fields in this order.
    int holdPower = 0;
};

// Every pose in and out of this class is in the field frame of constants/field_constants.hpp, the one the camera and
// PointWeaver use: (0, 0) is the corner on blue's right, +X runs from the blue wall to the red wall, and heading 0
// faces red, turning clockwise. LemLib's own frame (heading 0 along its +Y) is kept inside: the overrides below turn
// field (x, y) into LemLib (-y, x) and back. Headings are the same number in both frames, so turnToHeading,
// swingToHeading and donut need no override.
class Chassis : public lemlib::Chassis {
public:
    // lemlib::Chassis's constructor, plus: before any motion has run, count the last motion as done (distTraveled -1),
    // so waitUntilDone() / waitUntil() return straight away. LemLib starts distTraveled at 0, and waitUntilDone()
    // waits for -1, so waiting before the first motion hangs forever: the donut bench never moved, stuck in its first
    // setPoseFromGoal (pushUntilStopped waits for the last motion before pushing).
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

    // Goes up by one every time setPose teleports odometry (auton start, goal resets), so anything following odometry
    // by its motion can tell a reset from real driving.
    std::uint32_t poseResets() const;
    // For the log: how far (field-frame inches) the last setPose moved odometry (new - old), and how many goal resets
    // setPoseFromGoal skipped (too far off, or no contact) plus donut re-anchors skipped (it left the goal).
    // A skipped setPoseFromGoal sets the correction to 0.
    float lastResetDx() const;
    float lastResetDy() const;
    std::uint32_t poseResetSkips() const;
    // setPoseFromGoal resets applied by its fallback: the push timed out, but the robot had settled against the goal
    // (moved under 0.5 in over the push's last 200 ms) and the correction was 2 in or less. Counted as resets too.
    std::uint32_t poseResetFallbacks() const;

    // Camera feed (vision/localizer): shifts the pose by (dx, dy) field-frame inches without counting as a teleport
    // (poseResets() stays put), and keeps the running total, so the localizer can tell its own shifts apart from
    // driving. setPose (a teleport) zeroes the total.
    void nudge(float dx, float dy);
    float nudgeX() const; // running totals since the last setPose, inches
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
    // Waits for the current motion, then drives both sides at power (out of 127; forwards, or backwards when false)
    // until odometry stops (moving slower than stillInPerS for 60 ms: pressed against a wall, loader or goal), then
    // stops the motors. Blocks up to timeoutMs.
    // True if it stopped against something (contact), false if it timed out still moving or power / timeoutMs <= 0.
    // The pose is left alone, and it counts as neither a pose reset nor a skip. setPoseFromGoal pushes with this.
    // For ending a drive into a loader with a short push instead of creeping the last inch:
    //     chassis.waitUntilDone();
    //     chassis.pushUntilStopped(true, 45, 300);
    bool pushUntilStopped(bool forwards, int power, int timeoutMs, float stillInPerS = 1.0f);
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
    std::atomic<float> reset_dx_{0.0f};
    std::atomic<float> reset_dy_{0.0f};
    std::atomic<std::uint32_t> reset_skips_{0};
    std::atomic<std::uint32_t> reset_fallbacks_{0};
    // How far raw odometry moved over the last push's last 200 ms (in), for setPoseFromGoal's fallback; NaN if unknown.
    float last_push_net_in_ = 0.0f;
    std::atomic<float> nudge_x_{0.0f};
    std::atomic<float> nudge_y_{0.0f};
    pros::Mutex pose_mutex_; // setPose, nudge and sample
};

}
