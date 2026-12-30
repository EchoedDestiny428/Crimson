#pragma once

// The chain-bar arm, in degrees from straight down (180 is straight up). Only elevator.cpp and driver.cpp use it
// directly.
namespace subsystems::elevator::arm {

// Normal: the tuned swing for a pin. Fast: the preload's quicker swing, only for a light claw.
enum class Swing { Normal, Fast };

// Swing settings the arm test tries on the stage moves (swing_test): the usual acceleration times accel_scale, how hard
// it slows, and the last finish_deg at finish_speed. With direct, L3 and L6 don't wait at vertical for the lift. With
// old_control, the PID swing from before the model, and the rest is ignored.
struct Trial {
    float accel_scale;
    float decel_deg_per_s2;
    float finish_deg;
    float finish_speed_deg_per_s;
    bool direct = false;
    bool old_control = false;
};

void init();
void tick();
void set_hold(bool hold);
void stop();
void move_to(double deg, Swing swing = Swing::Normal, bool slow_finish = false);
void move_steady(double deg, float max_speed_deg_s);
void push_to_back_stop(float max_speed_deg_s);
void land_on_back_stop();
void home(double deg);
void set_trial(const Trial* trial);
const Trial* trial();
bool homing();
bool on_back_stop();
bool is_settled();
double angle_deg();
double target_deg();
double swing_accel();

}
