#include "display/fireworks.hpp"
#include "display/canvas.hpp"
#include "display/dashboard.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>

namespace display::fireworks {

namespace {

constexpr int kWidth = canvas::kWidth;
constexpr int kHeight = canvas::kHeight;
constexpr float kGravity = 0.035f;
constexpr float kTau = 6.2831853f;
constexpr std::uint32_t kLaunchEveryFrames = 34;
constexpr std::uint32_t kFinaleEveryFrames = 1000;
constexpr std::uint32_t kFinaleFrames = 160;
constexpr std::uint32_t kPalette[] = {0xFF4D4D, 0xFFB020, 0xFFE66D, 0x4ADE80, 0x22D3EE, 0x60A5FA, 0xC084FC, 0xF472B6};
constexpr std::uint32_t kGold = 0xFFC04A;
constexpr std::uint32_t kWhite = 0xFFFFFF;

enum class Kind : std::uint8_t { Off, Rocket, Spark, Willow, Crackle };

struct Particle {
    float x = 0.0f;
    float y = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
    float life = 0.0f;
    float fade = 0.0f;
    std::uint32_t color = 0;
    Kind kind = Kind::Off;
};

using Picture = std::array<std::uint32_t, kWidth * kHeight>;
// The fireworks alone, the dashboard behind them, and the two together.
Picture frame{};
Picture dashboard_picture{};
Picture shown{};
std::array<Particle, 1800> particles{};
std::size_t next_particle = 0;
std::uint32_t seed = 0x2027;
std::uint32_t ticks = 0;
std::int32_t last_presses = -1;
bool on = false;

/** A random number from low to high. */
float random(float low, float high) {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return low + (high - low) * static_cast<float>(seed & 0xFFFF) / 65535.0f;
}

/** A colour from the palette. */
std::uint32_t random_color() {
    return kPalette[static_cast<std::size_t>(random(0.0f, 0.999f) * std::size(kPalette))];
}

/** Adds a colour's light, scaled 0 to 1, onto a pixel. Off the screen does nothing. */
void glow(int x, int y, std::uint32_t color, float light) {
    if (x < 0 || x >= kWidth || y < 0 || y >= kHeight || light <= 0.0f) {
        return;
    }
    std::uint32_t& pixel = frame[y * kWidth + x];
    std::uint32_t mixed = 0;
    for (int shift = 0; shift < 24; shift += 8) {
        const int added = static_cast<int>(static_cast<float>((color >> shift) & 0xFF) * light);
        mixed |= static_cast<std::uint32_t>(std::min<int>(255, ((pixel >> shift) & 0xFF) + added)) << shift;
    }
    pixel = mixed;
}

/** Puts a particle in the next slot, over the oldest one. */
void add(float x, float y, float vx, float vy, float fade, std::uint32_t color, Kind kind) {
    particles[next_particle] = {x, y, vx, vy, 1.0f, fade, color, kind};
    next_particle = (next_particle + 1) % particles.size();
}

/** Bursts a firework at a point: a ball, two rings, a gold willow, a crackle or a heart. */
void burst(float x, float y) {
    const std::uint32_t color = random_color();
    const std::uint32_t second = random_color();
    const int shape = static_cast<int>(random(0.0f, 4.999f));
    const int count = shape == 2 ? 90 : 120;
    for (int i = 0; i < count; ++i) {
        const float angle = kTau * static_cast<float>(i) / static_cast<float>(count);
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        if (shape == 1) {
            const float speed = i % 2 == 0 ? 2.5f : 1.4f;
            add(x, y, c * speed, s * speed, 0.016f, i % 2 == 0 ? color : second, Kind::Spark);
        } else if (shape == 2) {
            const float speed = random(0.3f, 2.3f);
            add(x, y, c * speed, s * speed - 0.5f, random(0.007f, 0.011f), kGold, Kind::Willow);
        } else if (shape == 4) {
            const float heart_y =
                std::cos(4 * angle) + 2.0f * std::cos(3 * angle) + 5.0f * std::cos(2 * angle) - 13.0f * c;
            add(x, y, 16.0f * s * s * s * 0.15f, heart_y * 0.15f, 0.014f, 0xFF4D7D, Kind::Spark);
        } else {
            const float speed = 2.7f * std::sqrt(random(0.03f, 1.0f));
            add(x, y, c * speed, s * speed, random(0.012f, 0.022f), i % 3 == 0 ? second : color,
                shape == 3 ? Kind::Crackle : Kind::Spark);
        }
    }
    for (int dy = -6; dy <= 6; ++dy) {
        for (int dx = -6; dx <= 6; ++dx) {
            glow(static_cast<int>(x) + dx, static_cast<int>(y) + dy, kWhite, 1.0f - std::hypot(dx, dy) / 6.5f);
        }
    }
}

/** Moves and draws every particle: rockets burst at the top of their climb, crackles pop as they die. */
void step_particles() {
    for (Particle& p : particles) {
        if (p.kind == Kind::Off) {
            continue;
        }
        const bool rocket = p.kind == Kind::Rocket;
        const float drag = rocket ? 1.0f : p.kind == Kind::Willow ? 0.975f : 0.965f;
        p.vx *= drag;
        p.vy = p.vy * drag + kGravity;
        p.x += p.vx;
        p.y += p.vy;
        p.life -= p.fade;
        const int x = static_cast<int>(p.x);
        const int y = static_cast<int>(p.y);
        if (rocket) {
            glow(x, y, kWhite, 1.0f);
            glow(x, y + 1, kGold, 0.9f);
            glow(x + static_cast<int>(random(-1.5f, 1.5f)), y + 3, kGold, 0.6f);
            if (p.vy > -0.5f) {
                p.kind = Kind::Off;
                burst(p.x, p.y);
            }
            continue;
        }
        if (p.life <= 0.0f || p.y > kHeight) {
            if (p.kind == Kind::Crackle && p.y <= kHeight) {
                for (int i = 0; i < 4; ++i) {
                    const int dx = static_cast<int>(random(-3.0f, 3.0f));
                    glow(x + dx, y + static_cast<int>(random(-3.0f, 3.0f)), kWhite, 1.0f);
                }
            }
            p.kind = Kind::Off;
            continue;
        }
        const float light = p.life * (p.life < 0.4f ? random(0.4f, 1.0f) : 1.0f);
        glow(x, y, p.color, light);
        glow(x + 1, y, p.color, light * 0.5f);
        glow(x, y + 1, p.color, light * 0.5f);
        glow(x + 1, y + 1, p.color, light * 0.3f);
    }
}

/** Fades the last frame by an eighth, which leaves the trails. */
void fade_frame() {
    for (std::uint32_t& pixel : frame) {
        pixel = ((pixel >> 1) & 0x7F7F7F) + ((pixel >> 2) & 0x3F3F3F) + ((pixel >> 3) & 0x1F1F1F);
    }
}

/** Launches a rocket from the bottom of the screen, with a little sideways lean. */
void launch() {
    const float height = random(80.0f, 215.0f);
    add(random(40.0f, kWidth - 40.0f), kHeight - 1.0f, random(-0.7f, 0.7f), -std::sqrt(2.0f * kGravity * height), 0.0f,
        kGold, Kind::Rocket);
}

/** The dashboard's colour at half brightness with the fireworks' light added, each channel stopping at full. */
std::uint32_t over(std::uint32_t behind, std::uint32_t light) {
    const std::uint32_t dim = (behind >> 1) & 0x7F7F7F;
    if (light == 0) {
        return dim;
    }
    const std::uint32_t sum = ((dim & 0x7F7F7F) + (light & 0x7F7F7F)) ^ ((dim ^ light) & 0x808080);
    const std::uint32_t carry = ((dim & light) | ((dim | light) & ~sum)) & 0x808080;
    return (sum | ((carry << 1) - (carry >> 7))) & 0xFFFFFF;
}

/** Clears the sky for a new show. */
void begin() {
    frame.fill(0);
    particles.fill({});
    ticks = 0;
    seed += pros::millis() | 1;
    on = true;
}

}

/** Whether they are on. */
bool active() {
    return on;
}

/**
 * Reads the touch screen, once a tick in driver control: the button turns them on or off, and a tap anywhere else bursts
 * one there while they are on. Returns whether they are on.
 */
bool update() {
    const pros::screen_touch_status_s_t touch = pros::screen::touch_status();
    const bool tapped = last_presses >= 0 && touch.press_count != last_presses;
    last_presses = touch.press_count;
    if (tapped && Dashboard::on_fireworks_button(touch.x, touch.y)) {
        if (on) {
            on = false;
        } else {
            begin();
        }
    } else if (tapped && on) {
        burst(touch.x, touch.y);
    }
    return on;
}

/** Turns them off, and ignores any tap up to now. For whenever it isn't driver control. */
void stop() {
    on = false;
    last_presses = pros::screen::touch_status().press_count;
}

/** The picture the dashboard is drawn into while they are on. */
std::uint32_t* backdrop() {
    return dashboard_picture.data();
}

/** Moves the fireworks on one tick and shows them over the dimmed dashboard. */
void draw() {
    ++ticks;
    const bool finale = ticks % kFinaleEveryFrames > kFinaleEveryFrames - kFinaleFrames;
    if (ticks % (finale ? 6 : kLaunchEveryFrames) == 0) {
        launch();
    }
    fade_frame();
    step_particles();
    std::transform(dashboard_picture.begin(), dashboard_picture.end(), frame.begin(), shown.begin(), over);
    pros::screen::copy_area(0, 0, kWidth - 1, kHeight - 1, shown.data(), kWidth);
}

}
