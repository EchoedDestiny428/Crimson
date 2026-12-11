#pragma once

#include "subsystems/elevator/pose.hpp"

// Driver control of the elevator: L1 / L2 pick L1-L6 on an alliance goal, A toggles the claw, and holding R1 takes the
// elevator to the picked level's scoring height (the lift first, then the arm); letting go drops the piece and homes.
// And what the controller readout shows about it.
namespace subsystems::elevator::driver {

void update();
void stop();
int selected_stage();
Goal goal();
bool scoring();

}
