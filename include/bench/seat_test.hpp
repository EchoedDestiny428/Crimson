#pragma once

// Bench tuning's stack run on an alliance goal (config/bench.hpp): L1 the preload (it hovers over the goal, where the
// right stick nudges it and A slams it), then a cup-pin for every level to L6, each taken when A is pressed, and a
// summary of every level's preset at the end. Every level starts and ends with an auto-zero of the arm and lift.
// main.cpp's bench mode runs it; B or either stick (except the right one at the hover) stops it.
namespace bench::seat_test {

void start();
void tick();
void abort(const char* reason);
bool running();
const char* phase_name();
bool takes_lift_stick();
void lift_stick(int power);

}
