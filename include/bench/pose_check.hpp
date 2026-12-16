#pragma once

// Pose check (config::driver::kPoseCheckMode): driver control with odometry set to the selected auton's start, everything coasting
// (drive, lift, arm, side toggles) so the robot can be driven with the sticks or pushed by hand, and the pose shown on
// the controller and logged as usual.
namespace bench::pose_check {

void start();
void tick();

}
