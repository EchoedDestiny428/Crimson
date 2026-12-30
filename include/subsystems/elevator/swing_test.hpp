#pragma once

#include "subsystems/elevator/pose.hpp"

// goofy-testing only: how fast a stage's preset can go without wobbling. Started with config::controls::kArmTest in
// driver control, on the selected stage and goal, holding a cup-pin with clear floor behind the robot. From home, the
// real stage move (lift and arm together) runs kRepeats times at each swing setting, "now" being what driver control
// does today. Each run waits for the robot to be still, and measures:
//   there   s until the arm and lift are where they end up
//   steady  s until the robot has stopped rocking too: when a pin could be let go
//   wob     cm the claw sways after it is there, from the IMU's tilt
//   over    deg the arm swings past where it ends up
//   drop    deg/s, the fastest the robot tips: how hard it falls back onto its wheels
// The table stays on the brain, and each run goes in the log (note arm_test; pw_mark = stage, setting, run).
namespace subsystems::elevator::swing_test {

void run(int stage, Goal goal);
bool running();

}
