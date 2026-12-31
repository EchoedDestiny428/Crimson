#pragma once

#include "pros/screen.hpp"
#include <cstdint>
#include <cstdio>

// The pros::screen drawing calls the dashboard uses, sent to the brain screen, or into a 480 x 240 picture in memory
// while one is set (display/fireworks.hpp draws over it).
namespace display::canvas {

inline constexpr int kWidth = 480;
inline constexpr int kHeight = 240;

void set_target(std::uint32_t* picture);
void set_pen(std::uint32_t color);
void set_eraser(std::uint32_t color);
void erase();
void fill_rect(int x0, int y0, int x1, int y1);
void draw_rect(int x0, int y0, int x1, int y1);
void draw_line(int x0, int y0, int x1, int y1);
void fill_circle(int x, int y, int radius);
void print_text(pros::text_format_e_t size, int x, int y, const char* text);

/** Prints like printf, its top left corner at (x, y). */
template <typename... Args>
void print(pros::text_format_e_t size, int x, int y, const char* format, Args... args) {
    char text[96];
    std::snprintf(text, sizeof(text), format, args...);
    print_text(size, x, y, text);
}

}
