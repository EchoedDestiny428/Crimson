#include "display/dashboard.hpp"
#include "constants/field.hpp"
#include "display/canvas.hpp"
#include "display/fireworks.hpp"
#include "util/angle.hpp"
#include "util/units.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

extern "C" const char* const _PROS_COMPILE_TIMESTAMP;

namespace display {

namespace {

using vision::localizer::FieldPose;
using vision::localizer::Snapshot;
using vision::localizer::Status;

constexpr std::uint32_t kBackground = 0x1E1E24;
constexpr std::uint32_t kHeaderBackground = 0x15151A;
constexpr std::uint32_t kFieldBackground = 0x252830;
constexpr std::uint32_t kFieldLine = 0x4B5363;
constexpr std::uint32_t kOdomColor = 0x00F0B5;
constexpr std::uint32_t kCameraColor = 0xE879F9;
constexpr std::uint32_t kGoalRed = 0xFF4D4D;
constexpr std::uint32_t kGoalBlue = 0x3B82F6;
constexpr std::uint32_t kGoalNeutral = 0xFBBF24;
constexpr std::uint32_t kTextWhite = 0xF8F9FA;
constexpr std::uint32_t kTextAccent = 0xA5B4FC;
constexpr std::uint32_t kTextDim = 0x9CA3AF;

constexpr int kScreenWidth = 480;
constexpr int kScreenHeight = 240;
constexpr int kHeaderHeight = 30;
constexpr int kStatusPanelX = 320;
constexpr int kStatusTextX = 340;
constexpr int kPanelX = 235;
constexpr int kLegendTextX = kPanelX + 20;
constexpr int kLegendBoxOffsetY = 8;
constexpr int kGoalRadius = 5;
constexpr int kBoxHalf = 6;
constexpr int kHeadingLength = 14;
constexpr int kTitleX = 15;
constexpr int kTitleY = 6;
constexpr int kMediumTextHalfHeight = 8;
constexpr int kStationGap = 2;
constexpr int kStationThickness = 3;
constexpr int kTickSpacingIn = 24;
constexpr int kTickLength = 4;
constexpr int kTickLabelGap = 3;
constexpr int kSmallCharWidth = 7;
constexpr int kSmallCharHalfHeight = 6;

constexpr int kOdomLegendY = 36;
constexpr int kOdomPoseY = 56;
constexpr int kCameraLegendY = 82;
constexpr int kCameraPoseY = 102;
constexpr int kCountsY = 126;
constexpr int kFitY = 148;
constexpr int kRawSizeY = 172;
constexpr int kRawCentreY = 194;
constexpr int kBuildY = 222;

constexpr int kAutonColumns = 3;
constexpr int kAutonMargin = 12;
constexpr int kAutonGap = 10;
constexpr int kAutonTop = kHeaderHeight + kAutonMargin;
constexpr int kAutonTextPadding = 14;
constexpr int kAutonFooterHeight = 36;
constexpr int kAutonBottom = kScreenHeight - kAutonFooterHeight;
constexpr int kPoseTextY = kScreenHeight - 26;

struct Rect {
    int x0;
    int y0;
    int x1;
    int y1;
};

/** The screen rectangle of auton button `index` of `count`, in a grid of kAutonColumns. */
Rect auton_button(std::size_t index, std::size_t count) {
    const int rows = static_cast<int>((count + kAutonColumns - 1) / kAutonColumns);
    const int width = (kScreenWidth - 2 * kAutonMargin - (kAutonColumns - 1) * kAutonGap) / kAutonColumns;
    const int height = (kAutonBottom - kAutonTop - (rows - 1) * kAutonGap) / rows;
    const int x = kAutonMargin + static_cast<int>(index % kAutonColumns) * (width + kAutonGap);
    const int y = kAutonTop + static_cast<int>(index / kAutonColumns) * (height + kAutonGap);
    return {x, y, x + width, y + height};
}

constexpr Rect kFireworksButton{kPanelX, 172, kPanelX + 118, 206};

/** Draws the header bar with a title. */
void draw_header(const char* title) {
    canvas::set_pen(kHeaderBackground);
    canvas::fill_rect(0, 0, kScreenWidth, kHeaderHeight);
    canvas::set_pen(kTextWhite);
    canvas::print(pros::E_TEXT_MEDIUM, kTitleX, kTitleY, "%s", title);
}

/** Draws one button, filled when selected. */
void draw_button(const Rect& rect, const char* name, bool selected) {
    const std::uint32_t fill = selected ? kOdomColor : kFieldBackground;
    canvas::set_pen(fill);
    canvas::fill_rect(rect.x0, rect.y0, rect.x1, rect.y1);
    canvas::set_pen(selected ? kOdomColor : kFieldLine);
    canvas::draw_rect(rect.x0, rect.y0, rect.x1, rect.y1);

    canvas::set_eraser(fill);
    canvas::set_pen(selected ? kHeaderBackground : kTextWhite);
    canvas::print(pros::E_TEXT_MEDIUM, rect.x0 + kAutonTextPadding,
                        (rect.y0 + rect.y1) / 2 - kMediumTextHalfHeight, "%s", name);
    canvas::set_eraser(kBackground);
}

/** Fills a square marker centred on a point. */
void draw_box(int center_x, int center_y, std::uint32_t color) {
    canvas::set_pen(color);
    canvas::fill_rect(center_x - kBoxHalf, center_y - kBoxHalf, center_x + kBoxHalf, center_y + kBoxHalf);
}

/** Whether every part of a pose is a number. */
bool pose_valid(const lemlib::Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

/** A goal's colour on the map. */
std::uint32_t goal_color(field::GoalType type) {
    switch (type) {
    case field::GoalType::Red:
        return kGoalRed;
    case field::GoalType::Blue:
        return kGoalBlue;
    default:
        return kGoalNeutral;
    }
}

/** The camera status's colour. */
std::uint32_t status_color(Status status) {
    switch (status) {
    case Status::Locked:
        return kCameraColor;
    case Status::Ambiguous:
        return kGoalNeutral;
    case Status::NoOdometry:
    case Status::NoSensor:
        return kGoalRed;
    default:
        return kTextAccent;
    }
}

/** The camera status as text. */
const char* status_text(Status status) {
    switch (status) {
    case Status::Locked:
        return "LOCKED";
    case Status::Searching:
        return "SEARCHING";
    case Status::NoSensor:
        return "NO SENSOR";
    case Status::NoOdometry:
        return "NO ODOM";
    default:
        return "CALIBRATING";
    }
}

}

/** Clears the screen and draws the header, the tick labels and the field map. */
void Dashboard::initialize() {
    canvas::set_pen(kBackground);
    canvas::set_eraser(kBackground);
    canvas::erase();

    draw_header("CRIMSON | POSE ESTIMATION");
    draw_tick_labels();
    draw_field();
}

/** Shows a status text in the header. */
void Dashboard::show_status(const char* text) {
    draw_status(text, kTextAccent);
}

/** Redraws the pose dashboard: the camera status, both poses on the map, and the numbers beside it. */
void Dashboard::update(const lemlib::Pose& odom, const Snapshot& camera) {
    if (showing_autons_) {
        showing_autons_ = false;
        initialize();
    }

    // Camera removed: the dashboard shows odometry only.
    // const std::uint32_t camera_color = camera.status == Status::Locked ? kCameraColor : kTextDim;
    // if (camera.status == Status::Ambiguous) {
    //     char text[16];
    //     std::snprintf(text, sizeof(text), "%d CANDIDATES", camera.candidates);
    //     draw_status(text, status_color(camera.status));
    // } else {
    //     draw_status(status_text(camera.status), status_color(camera.status));
    // }
    (void)camera;
    draw_status("ODOM", kOdomColor);

    const FieldPose robot{odom.x, odom.y, odom.theta};
    draw_field();
    // draw_pose(camera.pose, camera_color);
    draw_pose(robot, kOdomColor);
    print_stats(robot, camera, kTextDim);
}

/**
 * Draws the auton selector: one button per routine, the selected one filled, and the pose below; redraws only what
 * changed.
 */
void Dashboard::show_autons(std::span<const char* const> names, std::size_t selected, const lemlib::Pose& odom) {
    const bool first = !showing_autons_;
    if (first) {
        canvas::set_eraser(kBackground);
        canvas::erase();
        draw_header("CRIMSON | AUTON");
    }
    if (first || selected != shown_auton_) {
        for (std::size_t i = 0; i < names.size(); ++i) {
            draw_button(auton_button(i, names.size()), names[i], i == selected);
        }
    }

    char pose[sizeof(shown_pose_)];
    std::snprintf(pose, sizeof(pose), "X %6.1f  Y %6.1f  H %6.1f", odom.x, odom.y, util::wrap_degrees(odom.theta));
    if (first || std::strcmp(pose, shown_pose_) != 0) {
        canvas::set_pen(kBackground);
        canvas::fill_rect(0, kAutonBottom + 1, kScreenWidth, kScreenHeight);
        canvas::set_pen(pose_valid(odom) ? kOdomColor : kGoalRed);
        canvas::print(pros::E_TEXT_MEDIUM, kAutonMargin, kPoseTextY, "%s", pose);
        std::strcpy(shown_pose_, pose);
    }

    showing_autons_ = true;
    shown_auton_ = selected;
}

/** The auton button at a screen point, if any. */
std::optional<std::size_t> Dashboard::auton_at(int x, int y, std::size_t count) {
    for (std::size_t i = 0; i < count; ++i) {
        const Rect rect = auton_button(i, count);
        if (x >= rect.x0 && x <= rect.x1 && y >= rect.y0 && y <= rect.y1) {
            return i;
        }
    }
    return std::nullopt;
}

/** Whether a screen point is on the dashboard's fireworks button. */
bool Dashboard::on_fireworks_button(int x, int y) {
    return x >= kFireworksButton.x0 && x <= kFireworksButton.x1 && y >= kFireworksButton.y0 && y <= kFireworksButton.y1;
}

/** A field x (in) as a map column. */
int Dashboard::to_screen_x(double x_in) {
    const double fraction = std::clamp(x_in / field::kFieldSizeIn, 0.0, 1.0);
    return kMapOffsetX + static_cast<int>(fraction * kMapSize);
}

/** A field y (in) as a map row (up the screen). */
int Dashboard::to_screen_y(double y_in) {
    const double fraction = std::clamp(y_in / field::kFieldSizeIn, 0.0, 1.0);
    return kMapOffsetY + kMapSize - static_cast<int>(fraction * kMapSize);
}

/** Draws a status text in the header's right side. */
void Dashboard::draw_status(const char* text, std::uint32_t color) {
    canvas::set_pen(kHeaderBackground);
    canvas::fill_rect(kStatusPanelX, 0, kScreenWidth, kHeaderHeight);
    canvas::set_pen(color);
    canvas::print(pros::E_TEXT_MEDIUM, kStatusTextX, kTitleY, "%s", text);
}

/** Draws the field map: the grid ticks, both alliance stations and every goal. */
void Dashboard::draw_field() {
    canvas::set_pen(kFieldBackground);
    canvas::fill_rect(kMapOffsetX, kMapOffsetY, kMapOffsetX + kMapSize, kMapOffsetY + kMapSize);

    canvas::set_pen(kFieldLine);
    canvas::draw_rect(kMapOffsetX, kMapOffsetY, kMapOffsetX + kMapSize, kMapOffsetY + kMapSize);

    const int map_bottom = kMapOffsetY + kMapSize;
    canvas::set_pen(kTextDim);
    for (int inches = kTickSpacingIn; inches < field::kFieldSizeIn; inches += kTickSpacingIn) {
        const int x = to_screen_x(inches);
        const int y = to_screen_y(inches);
        canvas::draw_line(x, map_bottom, x, map_bottom - kTickLength);
        canvas::draw_line(kMapOffsetX, y, kMapOffsetX + kTickLength, y);
    }

    const int blue_station_x = kMapOffsetX - kStationGap;
    const int red_station_x = kMapOffsetX + kMapSize + kStationGap;

    canvas::set_pen(kGoalBlue);
    canvas::draw_rect(blue_station_x - kStationThickness, kMapOffsetY, blue_station_x, map_bottom);
    canvas::set_pen(kGoalRed);
    canvas::draw_rect(red_station_x, kMapOffsetY, red_station_x + kStationThickness, map_bottom);

    for (const field::Goal& goal : field::kGoals) {
        canvas::set_pen(goal_color(goal.type));
        canvas::fill_circle(to_screen_x(goal.pos.x / util::kMmPerIn), to_screen_y(goal.pos.y / util::kMmPerIn),
                                  kGoalRadius);
    }
}

/** Draws the map's tick labels and axis letters. */
void Dashboard::draw_tick_labels() {
    const int y_labels_right = kMapOffsetX - kStationGap - kStationThickness - kTickLabelGap;
    const int x_labels_top = kMapOffsetY + kMapSize + kTickLabelGap;

    canvas::set_pen(kTextDim);
    for (int inches = 0; inches < field::kFieldSizeIn; inches += kTickSpacingIn) {
        char label[8];
        const int width = std::snprintf(label, sizeof(label), "%d", inches) * kSmallCharWidth;
        canvas::print(pros::E_TEXT_SMALL, to_screen_x(inches) - width / 2, x_labels_top, "%s", label);
        canvas::print(pros::E_TEXT_SMALL, y_labels_right - width, to_screen_y(inches) - kSmallCharHalfHeight,
                            "%s", label);
    }

    canvas::set_pen(kTextAccent);
    canvas::print(pros::E_TEXT_SMALL, kMapOffsetX + kMapSize - kSmallCharWidth, x_labels_top, "X");
    canvas::print(pros::E_TEXT_SMALL, y_labels_right - kSmallCharWidth, kMapOffsetY, "Y");
}

/** Draws a pose on the map: a box and a heading line, kept inside the map. */
void Dashboard::draw_pose(const FieldPose& pose, std::uint32_t color) {
    const int x = std::clamp(to_screen_x(pose.x_in), kMapOffsetX + kBoxHalf, kMapOffsetX + kMapSize - kBoxHalf);
    const int y = std::clamp(to_screen_y(pose.y_in), kMapOffsetY + kBoxHalf, kMapOffsetY + kMapSize - kBoxHalf);
    draw_box(x, y, color);

    const double heading = util::deg_to_rad(pose.heading_deg);
    const int tip_x = std::clamp(x + static_cast<int>(std::lround(kHeadingLength * std::cos(heading))), kMapOffsetX,
                                 kMapOffsetX + kMapSize);
    const int tip_y = std::clamp(y + static_cast<int>(std::lround(kHeadingLength * std::sin(heading))), kMapOffsetY,
                                 kMapOffsetY + kMapSize);
    canvas::draw_line(x, y, tip_x, tip_y);
}

/** Draws a legend entry: a coloured box and its label. */
void Dashboard::draw_legend(int y, const char* label, std::uint32_t color) {
    draw_box(kPanelX + kBoxHalf, y + kLegendBoxOffsetY, color);
    canvas::print(pros::E_TEXT_MEDIUM, kLegendTextX, y, "%s", label);
}

/**
 * Prints the numbers beside the map: both poses, the tag and fit counts, the fit error and range, the tallest tag's
 * raw size and centre, and the build time.
 */
void Dashboard::print_stats(const FieldPose& odom, const Snapshot& camera, std::uint32_t camera_color) {
    canvas::set_pen(kBackground);
    canvas::fill_rect(kPanelX, kHeaderHeight + 1, kScreenWidth, kScreenHeight);

    draw_legend(kOdomLegendY, "ODOMETRY", kOdomColor);
    canvas::set_pen(kTextWhite);
    canvas::print(pros::E_TEXT_MEDIUM, kPanelX, kOdomPoseY, "X %5.1f Y %5.1f H %5.1f", odom.x_in, odom.y_in,
                        util::wrap_degrees(odom.heading_deg));

    // Camera removed.
    // draw_legend(kCameraLegendY, "CAMERA", camera_color);
    // pros::screen::set_pen(kTextWhite);
    // pros::screen::print(pros::E_TEXT_MEDIUM, kPanelX, kCameraPoseY, "X %5.1f Y %5.1f H %5.1f", camera.pose.x_in,
    //                     camera.pose.y_in, camera.pose.heading_deg);
    //
    // pros::screen::set_pen(kTextAccent);
    // pros::screen::print(pros::E_TEXT_MEDIUM, kPanelX, kCountsY, "TAGS %d  GOALS %d  FITS %d", camera.tags, camera.goals,
    //                     camera.candidates);
    // if (camera.candidates > 0) {
    //     pros::screen::print(pros::E_TEXT_MEDIUM, kPanelX, kFitY, "ERR %.1f px  R %.1f in", camera.error_px,
    //                         camera.range_in);
    // }
    //
    // pros::screen::set_pen(kTextDim);
    // if (camera.raw) {
    //     pros::screen::print(pros::E_TEXT_MEDIUM, kPanelX, kRawSizeY, "RAW ID %d  W %.0f  H %.0f", camera.raw->id,
    //                         camera.raw->width_px, camera.raw->height_px);
    //     pros::screen::print(pros::E_TEXT_MEDIUM, kPanelX, kRawCentreY, "CENTRE U %.0f  V %.0f", camera.raw->u,
    //                         camera.raw->v);
    // }
    (void)camera;
    (void)camera_color;
    canvas::set_pen(kTextDim);
    canvas::print(pros::E_TEXT_SMALL, kPanelX, kBuildY, "Build %s", _PROS_COMPILE_TIMESTAMP);
    draw_button(kFireworksButton, "FIREWORKS", fireworks::active());
}

}
