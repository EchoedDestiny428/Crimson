#pragma once

// The side toggles: a 5.5 W motor on each side, spun together; they brake when let go.
namespace subsystems::side_toggle {

void init();
void update();
void stop();
void flick(bool in_turn = false);
bool flick_down_done();
bool flick_done();

}
