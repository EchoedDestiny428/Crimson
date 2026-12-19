#pragma once

#include <cstdint>

// The string lift, in cm above where it boots. Only elevator.cpp and driver.cpp use it directly. Its encoder counts
// motor turns, not height: something holding the lift up (a pin resting on a post) lets string out instead.
namespace subsystems::elevator::lift {

void init();
void tick();
void set_target_cm(double cm, float power_fraction = 1.0f);
void hold(float power_fraction = 1.0f);
void set_manual(int power);
void set_height_cm(double cm);
double height_cm();
double motor_deg();
double target_cm();
bool is_settled();
std::uint32_t commands();

}
