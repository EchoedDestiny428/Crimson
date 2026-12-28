#pragma once

#include "lemlib/pose.hpp"
#include <cstdint>

// Every auton routine, and the selector that picks and runs one.
namespace autons {

// The 15 s match auton "default", wall pin first (PointWeaver's route, 2026-12-17): the preload, wall pin 5,
// (120, 120) and (96, 96) on red goal 2; its mirror onto red goal 3's side. "default" is a C++ keyword,
// hence the namespace name.
namespace match::default_match {

void setup();
void setup_mirror();
void run();
void run_mirror();
lemlib::Pose start_pose();
lemlib::Pose start_pose_mirror();

}

// A 15 s match auton that only scores the preload (the user, 2026-12-17): skills' start onto red goal 2, or its mirror
// onto red goal 3.
namespace match::preload {

void setup();
void setup_mirror();
void run();
void run_mirror();
lemlib::Pose start_pose();
lemlib::Pose start_pose_mirror();

}

// The second 15 s match auton (the user, 2026-12-17; PointWeaver's route): the preload and wall pin 5 on red goal 2,
// then wall pin 4 onto goal 1; its mirror onto red goal 3's side.
namespace match::secondary {

void setup();
void setup_mirror();
void run();
void run_mirror();
lemlib::Pose start_pose();
lemlib::Pose start_pose_mirror();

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

// The new skills (2026-12-28), being built up: so far the preload, wall pin 4 and three left cycles onto goal 1.
namespace skills::cosmos {

void setup();
void run();
lemlib::Pose start_pose();

}

// The front-scoring 15 s match auton (2026-12-24, PointWeaver's route_wall_cut): the preload, (120, 120), (96, 96) and
// wall pin 4, front scored except the last, on red goal 2 and neutral goal 1.
namespace match::front_wall {

void setup();
void run();
lemlib::Pose start_pose();

}

// The 15 s match auton with both vertical pins before any wall pin (2026-12-24, PointWeaver's route_vert_first_5pin):
// the preload, (96, 96) and (120, 120) back onto red goal 2, then wall pin 5 and wall pin 4 back onto neutral goal 1.
namespace match::vert_first {

void setup();
void run();
lemlib::Pose start_pose();

}

// Front preset tuning: each front preset in turn, microadjusted on the controller and confirmed with Left.
namespace preset_tune {

void setup();

}

void select();
void draw_selector();
bool preset_tune_selected();
bool skills_selected();
void run_selected();
void run_skills();
void start_at(const lemlib::Pose& pose);
void place_at_start();
std::uint32_t auton_start_ms();

}
