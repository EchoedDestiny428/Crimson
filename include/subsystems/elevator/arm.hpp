#pragma once

// The chain-bar arm, in degrees from straight down (180 is straight up). Only elevator.cpp and driver.cpp use it
// directly.
namespace subsystems::elevator::arm {

// Normal: the tuned swing for a pin. Fast: the preload's quicker swing, only for a light claw.
enum class Swing { Normal, Fast };

void init();
void tick();
void set_hold(bool hold);
void set_min_power(float power);
void set_active_hold(bool on);
void stop();
void set_manual(int power);
void set_angle_deg(double deg);
void move_to(double deg, Swing swing = Swing::Normal, bool slow_finish = false);
void move_steady(double deg, float max_speed_deg_s);
void move_paced(double deg);
void push_to_back_stop(float max_speed_deg_s);
void home(double deg);
void zero();
bool homing();
bool on_back_stop();
bool is_settled();
double angle_deg();
double target_deg();
double swing_accel();

}
