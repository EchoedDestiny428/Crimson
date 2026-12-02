#pragma once

#include <cstdint>

namespace autons {

// The 15 s match auton "default" from PointWeaver (its own drawn RedSnacky). "default" is a C++ keyword, hence the
// namespace name.
namespace match::default_match {

void setup();
void run();
void run_mirror(); // run() mirrored across y = x: red goal 3's quadrant

}

namespace skills {

void setup();
void run();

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
// pros::millis() when run_selected() started the auton, before its setup and log file.
std::uint32_t auton_start_ms();

}
