#pragma once

// The brain screen: the auton selector while disabled, the pose dashboard otherwise.
namespace display::screen {

void start();
// Pause the dashboard so another screen (preset dump) can stay up. Resume redraws the dashboard.
void hold(bool held);

}
