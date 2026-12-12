#pragma once

// Odometry check (config::driver::kOdomCheckMode): driver control drives as usual and logs as usual (the run is named
// "odomcheck"), with odometry set to (0, 0, 0) at the start. A marks a checkpoint: the log's pw_mark becomes the
// checkpoint's number (the start is 0), the controller shows it with the pose odometry has there, and the terminal
// gets an ODOMCP line. Drive somewhere, stop, press A, measure where the robot really is from the start (x forward,
// y to its left, the turn clockwise), and write the measurements down against the checkpoint's number.
namespace bench::odom_check {

void start();
void tick();

}
