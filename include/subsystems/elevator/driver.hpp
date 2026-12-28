#pragma once

#include "subsystems/elevator/pose.hpp"

// Driver control of the elevator, and what the controller readout shows about it.
namespace subsystems::elevator::driver {

void start(bool for_skills);
void update();
void stop();
int selected_stage();
Goal goal();
bool tuning();

}
