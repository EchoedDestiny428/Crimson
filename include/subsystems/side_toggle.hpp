#pragma once

// Side toggle: a 5.5W motor on each side that just spin together (they don't take a piece);
// brake when released.
namespace subsystems::side_toggle {

inline constexpr int kForwardPower = 127; // negate a ports::kSideToggle* port to flip that side
inline constexpr int kReversePower = -127;

void init();
void update(); // Y held spins forward, L2 held spins reverse, release brakes
void stop();
void spin(int power);

}
