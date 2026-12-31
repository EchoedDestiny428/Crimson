#pragma once

#include <cstdint>

// New Year's fireworks over the dashboard, driver control only: the dashboard's button turns them on and off, and a tap
// anywhere else while they are on bursts one there.
namespace display::fireworks {

bool active();
bool update();
void stop();
std::uint32_t* backdrop();
void draw();

}
