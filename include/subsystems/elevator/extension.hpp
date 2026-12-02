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
// Driver control: above L5's lift height the lift runs at a third of its power (eased in over the few cm below it,
// no sudden stop), going up to L7 and coming back down, and by hand. Off in autons.
void set_high_slow(bool on);

}
