#pragma once

namespace subsystems::screen {

void start();
// While paused the task draws nothing, so something else (the debug calibration screen) can use the brain screen.
void set_paused(bool paused);

}
