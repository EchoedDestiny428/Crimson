#pragma once

#include "subsystems/elevator/constants.hpp"

namespace subsystems::elevator::extension {

void init();
void hold();
void set_target(double height);
void set_manual(int power);
double height();
double target();
bool is_settled(); // the PID has settled on its target (autons)
// Driver control: above L5's lift height the stage macros' lift moves (a stage, the score's lift-up, home) run at 75%
// power, eased in over the few cm below it (no sudden stop). Manual lift is never capped. Off in autons.
void set_high_slow(bool on);
// The most power (out of 127) a move to a target may use coming down: constants::kExtensionDownPower normally, more
// for the homes (macros::go_to_stage(0)).
void set_down_power(int power);

}
