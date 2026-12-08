#pragma once

namespace debug::calibration {

// Driver control on the debug branch: an odometry calibration screen instead of the driver's controls.
//
// Controller:
//   Up / Down (hold)    both drive sides at the same commanded speed, forwards / backwards (straight test)
//   Left / Right (hold) spin in place, counter-clockwise / clockwise, both sides at that speed (spin test)
//   R1 / R2             test speed up / down by kRpmStep (drive motor rpm, of 600)
//   A                   zero every reading (and odometry to 0, 0, 0)
// Released, the drive coasts so the robot can be pushed by hand.
//
// The brain screen shows each sensor's raw reading, the conversion the code uses, and the numbers to compare with what
// you measure: tracking wheel inches (diameter), wheel travel per radian of turn (offsets), the IMU's total rotation
// (its scale), and the two sides' actual speeds (whether equal commands give equal speeds). The same values go to the
// terminal as CAL lines every 100 ms.
void run();

}
