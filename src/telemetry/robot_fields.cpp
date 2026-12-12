#include "telemetry/robot_fields.hpp"
#include "config/controls.hpp"
#include "devices.hpp"
#include "subsystems/elevator/arm.hpp"
#include "subsystems/elevator/elevator.hpp"
#include "vision/localizer.hpp"
#include <array>
#include <cstddef>
#include <limits>
#include <optional>

namespace telemetry {

namespace {

namespace elevator = subsystems::elevator;

struct Column {
    const char* name;
    Logger::FieldCallback read;
};

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// The pose and the camera snapshot, read once per row before the columns (refresh()).
lemlib::Pose pose{0.0f, 0.0f, 0.0f};
vision::localizer::Snapshot camera{};

/** Re-reads the pose and the camera snapshot; the logger runs it before each row. */
void refresh() {
    pose = chassis.getPose();
    camera = vision::localizer::snapshot();
}

/**
 * One number from a tag in the camera's last read: 0-3 its centre u, v, width and height; 4-11 its corners top left
 * u, v, top right u, v, bottom right u, v, bottom left u, v. NaN when there is no such tag.
 */
double tag_value(const std::optional<vision::localizer::RawTag>& raw, int which) {
    if (!raw) {
        return kNaN;
    }
    const vision::localizer::RawTag& tag = *raw;
    switch (which) {
    case 0:
        return tag.u;
    case 1:
        return tag.v;
    case 2:
        return tag.width_px;
    case 3:
        return tag.height_px;
    default: {
        const vision::Pixel& corner = tag.corners[static_cast<std::size_t>((which - 4) / 2)];
        return (which - 4) % 2 == 0 ? corner.u : corner.v;
    }
    }
}

/** tag_value() of the largest tag. */
double tag_value(int which) {
    return tag_value(camera.raw, which);
}

/** tag_value() of the second (rank 0) or third (rank 1) tallest tag. */
double more_tag_value(std::size_t rank, int which) {
    return tag_value(camera.more_raw[rank], which);
}

/** The second (rank 0) or third (rank 1) tallest tag's ID; -1 when there is no such tag. */
double more_tag_id(std::size_t rank) {
    return camera.more_raw[rank] ? camera.more_raw[rank]->id : -1.0;
}

/** One part of the last solved picture's best fit on its own: 0 x, 1 y, 2 heading. NaN when there is none. */
double fix_value(int which) {
    if (!camera.fix) {
        return kNaN;
    }
    return which == 0 ? camera.fix->x_in : which == 1 ? camera.fix->y_in : camera.fix->heading_deg;
}

// Every column, in the order they appear in the log. The pose is the field frame; the odometry wheels read
// centidegrees; vision_outcome is vision::localizer::Outcome (0 no tags ... 9 moving); camera_nudge is how far the
// camera feed has slid odometry since the last setPose; the vision_read columns let the camera's latency be checked
// against odometry; vision_fix is the best fit of the last solved picture alone, before the filter blends it with
// odometry; vision_tag2 and vision_tag3 are the second and third tallest tags' raw corners; the sticks are raw, -127..127; the elevator columns are as the macros see it (lift cm above its
// start, arm degrees from straight down, and their targets).
const Column kColumns[] = {
    {"pose_x_in", [](const void*) -> double { return pose.x; }},
    {"pose_y_in", [](const void*) -> double { return pose.y; }},
    {"pose_theta_deg", [](const void*) -> double { return pose.theta; }},
    {"odom_vertical_position_cdeg", [](const void*) { return int_or_nan(vertical_odom.get_position()); }},
    {"odom_vertical_velocity_cdeg_s", [](const void*) { return int_or_nan(vertical_odom.get_velocity()); }},
    {"odom_horizontal_position_cdeg", [](const void*) { return int_or_nan(horizontal_odom.get_position()); }},
    {"odom_horizontal_velocity_cdeg_s", [](const void*) { return int_or_nan(horizontal_odom.get_velocity()); }},
    {"imu_heading_deg", [](const void*) { return imu.get_heading(); }},
    {"imu_rotation_deg", [](const void*) { return imu.get_rotation(); }},
    {"imu_pitch_deg", [](const void*) { return imu.get_pitch(); }},
    {"imu_roll_deg", [](const void*) { return imu.get_roll(); }},
    {"imu_gyro_x_dps", [](const void*) { return imu.get_gyro_rate().x; }},
    {"imu_gyro_y_dps", [](const void*) { return imu.get_gyro_rate().y; }},
    {"imu_gyro_z_dps", [](const void*) { return imu.get_gyro_rate().z; }},
    {"imu_accel_x_g", [](const void*) { return imu.get_accel().x; }},
    {"imu_accel_y_g", [](const void*) { return imu.get_accel().y; }},
    {"imu_accel_z_g", [](const void*) { return imu.get_accel().z; }},
    {"imu_status", [](const void*) { return static_cast<double>(static_cast<int>(imu.get_status())); }},
    {"vision_locked", [](const void*) { return camera.status == vision::localizer::Status::Locked ? 1.0 : 0.0; }},
    {"vision_tag_count", [](const void*) -> double { return camera.tags; }},
    {"vision_tag_id", [](const void*) { return camera.raw ? camera.raw->id : -1.0; }},
    {"vision_range_in", [](const void*) { return camera.candidates > 0 ? camera.range_in : kNaN; }},
    {"vision_error_px", [](const void*) { return camera.candidates > 0 ? camera.error_px : kNaN; }},
    {"vision_pose_x_in", [](const void*) { return camera.pose.x_in; }},
    {"vision_pose_y_in", [](const void*) { return camera.pose.y_in; }},
    {"vision_pose_theta_deg", [](const void*) { return camera.pose.heading_deg; }},
    {"vision_outcome", [](const void*) { return static_cast<double>(static_cast<int>(camera.outcome)); }},
    {"vision_correction_in", [](const void*) { return camera.correction_in; }},
    {"vision_fix_x_in", [](const void*) { return fix_value(0); }},
    {"vision_fix_y_in", [](const void*) { return fix_value(1); }},
    {"vision_fix_theta_deg", [](const void*) { return fix_value(2); }},
    {"vision_goals", [](const void*) { return camera.candidates > 0 ? camera.goals : -1.0; }},
    {"vision_candidates", [](const void*) -> double { return camera.candidates; }},
    {"camera_nudge_x_in", [](const void*) -> double { return chassis.nudgeX(); }},
    {"camera_nudge_y_in", [](const void*) -> double { return chassis.nudgeY(); }},
    {"vision_read_ms", [](const void*) { return camera.reads > 0 ? static_cast<double>(camera.read_ms) : -1.0; }},
    {"vision_reads", [](const void*) -> double { return camera.reads; }},
    {"vision_tag_u_px", [](const void*) { return tag_value(0); }},
    {"vision_tag_v_px", [](const void*) { return tag_value(1); }},
    {"vision_tag_w_px", [](const void*) { return tag_value(2); }},
    {"vision_tag_h_px", [](const void*) { return tag_value(3); }},
    {"vision_tag_tl_u_px", [](const void*) { return tag_value(4); }},
    {"vision_tag_tl_v_px", [](const void*) { return tag_value(5); }},
    {"vision_tag_tr_u_px", [](const void*) { return tag_value(6); }},
    {"vision_tag_tr_v_px", [](const void*) { return tag_value(7); }},
    {"vision_tag_br_u_px", [](const void*) { return tag_value(8); }},
    {"vision_tag_br_v_px", [](const void*) { return tag_value(9); }},
    {"vision_tag_bl_u_px", [](const void*) { return tag_value(10); }},
    {"vision_tag_bl_v_px", [](const void*) { return tag_value(11); }},
    {"vision_tag2_id", [](const void*) { return more_tag_id(0); }},
    {"vision_tag2_tl_u_px", [](const void*) { return more_tag_value(0, 4); }},
    {"vision_tag2_tl_v_px", [](const void*) { return more_tag_value(0, 5); }},
    {"vision_tag2_tr_u_px", [](const void*) { return more_tag_value(0, 6); }},
    {"vision_tag2_tr_v_px", [](const void*) { return more_tag_value(0, 7); }},
    {"vision_tag2_br_u_px", [](const void*) { return more_tag_value(0, 8); }},
    {"vision_tag2_br_v_px", [](const void*) { return more_tag_value(0, 9); }},
    {"vision_tag2_bl_u_px", [](const void*) { return more_tag_value(0, 10); }},
    {"vision_tag2_bl_v_px", [](const void*) { return more_tag_value(0, 11); }},
    {"vision_tag3_id", [](const void*) { return more_tag_id(1); }},
    {"vision_tag3_tl_u_px", [](const void*) { return more_tag_value(1, 4); }},
    {"vision_tag3_tl_v_px", [](const void*) { return more_tag_value(1, 5); }},
    {"vision_tag3_tr_u_px", [](const void*) { return more_tag_value(1, 6); }},
    {"vision_tag3_tr_v_px", [](const void*) { return more_tag_value(1, 7); }},
    {"vision_tag3_br_u_px", [](const void*) { return more_tag_value(1, 8); }},
    {"vision_tag3_br_v_px", [](const void*) { return more_tag_value(1, 9); }},
    {"vision_tag3_bl_u_px", [](const void*) { return more_tag_value(1, 10); }},
    {"vision_tag3_bl_v_px", [](const void*) { return more_tag_value(1, 11); }},
    {"stick_throttle", [](const void*) { return int_or_nan(controller.get_analog(config::controls::kThrottle)); }},
    {"stick_turn", [](const void*) { return int_or_nan(controller.get_analog(config::controls::kTurn)); }},
    {"arm_swing_accel_dps2", [](const void*) { return elevator::arm::swing_accel(); }},
    {"lift_cm", [](const void*) { return elevator::pose().lift_cm; }},
    {"lift_target_cm", [](const void*) { return elevator::target().lift_cm; }},
    {"arm_deg", [](const void*) { return elevator::pose().arm_deg; }},
    {"arm_target_deg", [](const void*) { return elevator::target().arm_deg; }},
    {"claw_closed", [](const void*) { return elevator::claw_closed() ? 1.0 : 0.0; }},
    {"elev_settled", [](const void*) { return elevator::settled() ? 1.0 : 0.0; }},
    {"arm_homing", [](const void*) { return elevator::arm::homing() ? 1.0 : 0.0; }},
    {"pose_reset_fallbacks", [](const void*) { return static_cast<double>(chassis.poseResetFallbacks()); }},
};

}

/**
 * Adds every robot column to the logger in log order: each motor's port columns, then the fields, refreshing the shared
 * pose and camera before each row.
 */
void register_robot_fields() {
    for (pros::MotorGroup* motors : {&left_motors, &right_motors, &lift_motors, &arm_motor, &side_toggle_motors}) {
        logger.attach(motors);
    }
    logger.set_row_hook(refresh);
    for (const Column& column : kColumns) {
        logger.register_field(column.name, column.read);
    }
}

}
