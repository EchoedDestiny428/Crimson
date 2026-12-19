#include "subsystems/drive.hpp"
#include "config/controls.hpp"
#include "devices.hpp"

namespace subsystems::drive {

/** Calibrates the chassis: the IMU and odometry. */
void calibrate() {
    chassis.calibrate();
}

/** Driver control: plain arcade, no drive curve and no slew (the motor groups clamp to +/-127). */
void update() {
    const int throttle = controller.get_analog(config::controls::kThrottle);
    const int turn = controller.get_analog(config::controls::kTurn);
    left_motors.move(throttle + turn);
    right_motors.move(throttle - turn);
}

/** Stops both sides (the sticks are jogging the elevator, arm-tuning). */
void stop() {
    left_motors.move(0);
    right_motors.move(0);
}

}
