#pragma once

#include <cstdint>

// The side toggles: a 5.5 W motor on each side, spun together; they brake when let go.
namespace subsystems::side_toggle {

void init();
void update();
void stop();
void flick();
void spin_staggered(int power, std::uint32_t right_delay_ms, std::uint32_t total_ms);

}
