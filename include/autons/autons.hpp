#pragma once

#include "lemlib/pose.hpp"
#include <cstdint>

// Every auton routine, and the selector that picks and runs one.
namespace autons {

// The 15 s match auton "default" from PointWeaver (its own drawn RedSnacky). "default" is a C++ keyword, hence the
// namespace name.
namespace match::default_match {

void setup();
void setup_mirror();
void run();
void run_mirror();
lemlib::Pose start_pose();
lemlib::Pose start_pose_mirror();

}

// Astraea: the 15 s match auton (2026-12-12), starting beside the default's start; the pin test grabs wall pin 1 alone.
namespace match::astraea {

void setup();
void run();
void run_pin_test();

}

// The 5-pin 15 s auton from opt-15s, reordered (2026-12-16): preload, wall pin 1 and both free pins onto red goal 2, wall
// pin 2 onto goal 1.
namespace match::five_pin {

void setup();
void run();
void setup_mirror();
void run_mirror();

}

namespace match::wall_pin {

void setup_mirror();
void run_mirror();

}

namespace skills {

void setup();
void run();
lemlib::Pose start_pose();

}

// Skills with no donuts, PointWeaver's skills-no-donut (new-new-robot's tested route): the start onto goal 1, one left
// loop, then red goal 2 and the claw onto the (96, 96) pin, where it ends for now.
namespace skills::no_donut {

void setup();
void run();
lemlib::Pose start_pose();

}

// Bench: today's donut against the donut-only PD (DonutParams::kP / kD). run() on red goal 2, run_1() on goal 1.
namespace donut_bench {

void setup();
void setup_1();
void run();
void run_1();
lemlib::Pose start_pose();
lemlib::Pose start_pose_1();

}

void select();
void draw_selector();
void run_selected();
void start_at(const lemlib::Pose& pose);
void place_at_start();
std::uint32_t auton_start_ms();

}
