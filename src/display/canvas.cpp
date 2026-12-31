#include "display/canvas.hpp"
#include "display/font.hpp"
#include <algorithm>
#include <cstdlib>

namespace display::canvas {

namespace {

std::uint32_t* target = nullptr;
std::uint32_t pen = 0xFFFFFF;
std::uint32_t eraser = 0;

/** Sets one pixel of the picture, if it is inside. */
void plot(int x, int y) {
    if (x >= 0 && x < kWidth && y >= 0 && y < kHeight) {
        target[y * kWidth + x] = pen;
    }
}

/** Draws one letter from its rows, the left column in the highest of `width` bits. */
void draw_letter(const std::uint16_t* rows, int width, int height, int x, int y) {
    for (int row = 0; row < height; ++row) {
        for (int column = 0; column < width; ++column) {
            if ((rows[row] >> (width - 1 - column)) & 1) {
                plot(x + column, y + row);
            }
        }
    }
}

}

/** Draws into a 480 x 240 picture from now on, or onto the brain screen again with nullptr. */
void set_target(std::uint32_t* picture) {
    target = picture;
}

/** The colour drawn with. */
void set_pen(std::uint32_t color) {
    pen = color;
    if (target == nullptr) {
        pros::screen::set_pen(color);
    }
}

/** The colour erased with. */
void set_eraser(std::uint32_t color) {
    eraser = color;
    if (target == nullptr) {
        pros::screen::set_eraser(color);
    }
}

/** Fills everything with the eraser's colour. */
void erase() {
    if (target == nullptr) {
        pros::screen::erase();
        return;
    }
    std::fill_n(target, kWidth * kHeight, eraser);
}

/** Fills a rectangle, both corners in it. */
void fill_rect(int x0, int y0, int x1, int y1) {
    if (target == nullptr) {
        pros::screen::fill_rect(x0, y0, x1, y1);
        return;
    }
    for (int y = std::max(y0, 0); y <= std::min(y1, kHeight - 1); ++y) {
        for (int x = std::max(x0, 0); x <= std::min(x1, kWidth - 1); ++x) {
            target[y * kWidth + x] = pen;
        }
    }
}

/** Draws a rectangle's outline. */
void draw_rect(int x0, int y0, int x1, int y1) {
    if (target == nullptr) {
        pros::screen::draw_rect(x0, y0, x1, y1);
        return;
    }
    fill_rect(x0, y0, x1, y0);
    fill_rect(x0, y1, x1, y1);
    fill_rect(x0, y0, x0, y1);
    fill_rect(x1, y0, x1, y1);
}

/** Draws a line. */
void draw_line(int x0, int y0, int x1, int y1) {
    if (target == nullptr) {
        pros::screen::draw_line(x0, y0, x1, y1);
        return;
    }
    const int steps = std::max({std::abs(x1 - x0), std::abs(y1 - y0), 1});
    for (int i = 0; i <= steps; ++i) {
        plot(x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps);
    }
}

/** Fills a circle. */
void fill_circle(int x, int y, int radius) {
    if (target == nullptr) {
        pros::screen::fill_circle(x, y, radius);
        return;
    }
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            if (dx * dx + dy * dy <= radius * radius) {
                plot(x + dx, y + dy);
            }
        }
    }
}

/** Prints text, small or else medium in a picture. */
void print_text(pros::text_format_e_t size, int x, int y, const char* text) {
    if (target == nullptr) {
        pros::screen::print(size, x, y, "%s", text);
        return;
    }
    const bool small = size == pros::E_TEXT_SMALL;
    const int width = small ? font::kSmallWidth : font::kMediumWidth;
    for (; *text != '\0'; ++text, x += width) {
        const int letter = *text - font::kFirst;
        if (letter < 0 || letter >= font::kCount) {
            continue;
        }
        draw_letter(small ? font::kSmall[letter] : font::kMedium[letter], width,
                    small ? font::kSmallHeight : font::kMediumHeight, x, y);
    }
}

}
