#pragma once

#include "autons/autons.hpp"
#include "devices.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "telemetry/logger.hpp"
#include "vision/localizer.hpp"

// What every auton file includes: the chassis, the elevator, PointWeaver's telemetry::route() and telemetry::mark(),
// and the camera's odometry reset.
namespace autons {

namespace elevator = subsystems::elevator;

// Where the robot stops with its back (the camera) toward a goal within about 2 ft, reset_odometry() waits for it to
// settle, then moves odometry to the camera's position if they disagree by 0.25 to 6 in.
using vision::localizer::reset_odometry;

}
