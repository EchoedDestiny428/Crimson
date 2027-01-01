#pragma once

#include "autons/mechanism.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"
#include "util/units.hpp"
#include <cstdint>

// The steps the match autons (Preload, Default, Secondary) share, each documented in src/autons/match/match_steps.cpp:
// the y = x mirror onto red goal 3's side and a swing on it, Preload's start and preload score on red goal 2, a re-seat
// and donut on a goal, the wait for the arm and the ram onto a wall pin, its slam at L2, wall pin 5 onto red goal 2
// with or without a donut first, the claw onto a free pin, and a turn the long way round.
namespace autons::match {

// Skills' poses, slams and grab for the same pins (skills_cosmos.cpp's preload() and wall_pin(), the 118 run,
// 2027-01-01). It scores both on neutral goal 1; an alliance goal is 2.52 in lower (the manual), so those heights come
// down by that. The wall pin's slam is 1 cm deeper here, as the lower height isn't tuned on the robot yet.
inline constexpr double kAllianceLowerCm = util::in_to_cm(2.52);
inline constexpr mech::Pose kPreloadPose{18.0 - kAllianceLowerCm, 316.0};
inline constexpr double kPreloadSlamCm = 11.0;
inline constexpr mech::Pose kWallPinL2Pose{26.56 - kAllianceLowerCm, 313.0};
inline constexpr double kWallPinL2SlamCm = 13.5;
// The alliance L2 comes in this much over its pose until the slam, as the arm swings a few degrees past on the way (as
// Skills' first free pin).
inline constexpr double kWallPinL2OverCm = 2.0;
inline constexpr double kWallPinGrabCm = 4.5;
inline constexpr std::uint32_t kWallPinGripMs = 350;

lemlib::Pose on_side(lemlib::Pose pose, bool mirror);
float heading_on_side(float deg, bool mirror);
void swing_on_side(float deg, lemlib::DriveSide held, lemlib::AngularDirection way, int timeout_ms,
                   lemlib::SwingToHeadingParams params, bool mirror);
void score_preload(bool mirror);
void donut_on_goal(lemlib::Pose goal, float heading_deg, int timeout_ms, float exit_hold_ms = 0.0f);
void wait_ready_for_wall_pin();
void ram_wall_pin(lemlib::Pose spot, double lift_cm = kWallPinGrabCm);
void slam_wall_pin(double drop_cm);
void wall_pin_5_straight(lemlib::Pose spot, bool mirror, double reads_high_cm = 0.0);
void wall_pin_5_onto_goal_2(bool mirror);
void claw_onto_pin(lemlib::Pose spot);
lemlib::AngularDirection long_way_to(float x, float y, bool forwards);

}
