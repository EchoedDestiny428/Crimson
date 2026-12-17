#pragma once

#include "lemlib/pose.hpp"

// The steps the match autons (Preload, Default, Secondary) share, each documented in src/autons/match/match_steps.cpp:
// the y = x mirror onto red goal 3's side, Preload's start and preload score on red goal 2, a re-seat and donut on a
// goal, the ram onto a wall pin, wall pin 5 onto red goal 2, and the claw onto a free pin.
namespace autons::match {

lemlib::Pose on_side(lemlib::Pose pose, bool mirror);
float heading_on_side(float deg, bool mirror);
void score_preload(bool mirror);
void donut_on_goal(lemlib::Pose goal, float heading_deg, int timeout_ms, float exit_hold_ms = 0.0f);
void ram_wall_pin(lemlib::Pose spot);
void wall_pin_5_onto_goal_2(bool mirror);
void claw_onto_pin(lemlib::Pose spot);

}
