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
// true: the lift goes limp (coast brake mode, no power) and falls under its own weight; the match auton's last pin
// slams down onto the post this way and stays coasting until driver control. false: brake mode back to hold, and the
// lift holds where it is now.
void set_coast(bool coast);

}
