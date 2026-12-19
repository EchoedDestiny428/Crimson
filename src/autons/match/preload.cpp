#include "autons/match/match_steps.hpp"
#include "autons/routine.hpp"

namespace autons::match::preload {

/** Where the route starts: skills' start facing the other way, its back toward red goal 2. */
lemlib::Pose start_pose() {
    return {135.0f, 72.0f, 90.0f};
}

/** Where the mirror starts, on red goal 3's side. */
lemlib::Pose start_pose_mirror() {
    return on_side(start_pose(), true);
}

void setup() {
    start_at(start_pose());
}

void setup_mirror() {
    start_at(start_pose_mirror());
}

void run() {
    telemetry::route("preload");
    score_preload(false);
}

void run_mirror() {
    telemetry::route("preload mirror");
    score_preload(true);
}

}
