#pragma once

namespace autons {

namespace match::short_stage1 {

void setup();
void run();

}

namespace match::snacky {

void setup();
void run();

}

namespace match::red_snacky {

void setup();
void run();

}

// The 15 s match auton "default" from PointWeaver (its own drawn RedSnacky). "default" is a C++ keyword, hence the
// namespace name. run_mirror(): the same auton mirrored across y = x, onto red goal 3's quadrant.
namespace match::default_match {

void setup();
void run();
void run_mirror();

}

namespace skills {

void setup();
void run();

}

namespace loop_test {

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

}
