#pragma once

#include "subsystems/elevator/constants.hpp"

namespace subsystems::elevator::arm_pivot {

void init();
void stop();
// Brake mode: coast while disabled, hold in auton and driver control. Turning hold on also
// retargets the PID to where the arm is now, so a coasted arm isn't yanked back on enable.
void set_hold(bool hold);
// fast (the preload): a 600 deg/s top speed and only the last 15% at 190 deg/s, with the scoring swings' gentle
// slowdown (slowing harder makes the arm slap through its gear slack and overshoot, run 125); the back soft limit's
// slowdown only in its last 5 deg, not 15. Scoring swings with a pin keep the tuned profile (false).
void move_to(double motor_deg, bool fast = false);
// move_to(motor_deg, true), but with max_speed_deg_s > 0: one steady swing at that top speed with no slow finish (only
// the profile's own easing). 0: the fast swing's usual speed and finish.
void move_steady(double motor_deg, float max_speed_deg_s);
// A fast swing to the back soft limit (max degrees, where the arm meets a hard stop), then a steady push into the stop,
// held until the next arm command so it can't bounce back off it. Preload only: with a cup-pin the claw hits something
// there.
// max_speed_deg_s: as move_steady's. No auton uses it since 2026-12-01 (the preload now stops 10 deg short of the stop).
void push_to_back_stop(float max_speed_deg_s = 0.0f);
// push_to_back_stop() has reached the stop and is pressing into it (the stop is at ~321 deg, past the 315 target, so
// "within a few degrees of the target" never comes true there).
bool on_back_stop();
// PID to motor_deg (the home angle), then push down at power 20 into the hardstop and hold
// once the arm stops moving. Any other arm command cancels it. The swing home runs near
// full speed (no brake, no slow zone), easing in over its last 15% at 60% speed.
void home(double motor_deg);
// Creep into the lower hardstop and, once the arm stalls on it, call that spot home (25 deg). Program load only tares
// the encoder wherever the arm happens to be, which sits 3-5 deg off the stop, so every preset is shifted until this
// runs. begin_ returns at once: the auton starts it with the side toggles, and the chain bar is not commanded until
// after it finishes. seat_home blocks until it finishes.
void begin_seat_home();
void seat_home();
bool homing(); // a home() or seat is still on its way to the hardstop
void set_power(int power); // open loop, -127..127
void set_slow_zone(bool enabled); // cap the last 30 deg of PID moves at 35%
double get_pos();
double target(); // motor deg
bool is_settled(); // settled on its target, and not mid-home (autons)
// How hard swings speed up and slow down right now (deg/s^2): 3000 with the lift down, gentler
// the higher the lift (about 1100 at L7). See arm_pivot.cpp for the measurements behind it.
double swing_accel();
// Runtime tuning (the arm-tuning branch's tuner uses these; every value starts at its constant in arm_pivot.cpp):
// - set_swing_tuning: fade_deg, how far ahead of its setpoint the arm gets before the speed push is gone (0 = never
//   fades); brake, power per deg/s the arm is faster than its setpoint while ahead (0 = off). 5 / 0.3 to start.
// - set_swing_finish: swings out (move_to) slow to speed_fraction of full swing speed for their last `fraction` of
//   the move, like the swing home does (0 = off). 0.2 at 0.4 to start. Applies from the next move.
// - set_hold_power: the minimum push (out of 127) toward the target once a move has arrived and is more than 1 deg
//   off; it is what pulls the arm back after an overshoot. 45 to start (30 could barely lift a cup-pin back at L3).
void set_swing_tuning(double fade_deg, double brake);
double swing_fade();
double swing_brake();
void set_swing_finish(double fraction, double speed_fraction);
double swing_finish_fraction();
double swing_finish_speed_fraction();
void set_hold_power(double power);
double hold_power();

}
