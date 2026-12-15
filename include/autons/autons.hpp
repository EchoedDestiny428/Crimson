#pragma once

#include <cstdint>

// Every auton routine, and the selector that picks and runs one.
namespace autons {

// The 15 s match auton "default" from PointWeaver (its own drawn RedSnacky). "default" is a C++ keyword, hence the
// namespace name.
namespace match::default_match {

void setup();
void run();
void run_mirror();
// Driver test (X, like R1): holding swings the preload to its hover (preload_test_aim); letting go slams and scores it
// (preload_test_score), the 15 s preload's elevator motion with no driving.
void preload_test_aim();
void preload_test_score();

}

// Astraea: the 15 s match auton being built (2026-12-12), starting beside the default's start.
namespace match::astraea {

void setup();
void run();
void run_pin_test();

}

namespace skills {

void setup();
void run();
void run_lift_test();

}

// Bench: today's donut against the donut-only PD (DonutParams::kP / kD). run() on red goal 2, run_1a() on goal 1a.
namespace donut_bench {

void setup();
void run();
void run_1a();

}

void select();
void draw_selector();
void run_selected();
std::uint32_t auton_start_ms();

}
