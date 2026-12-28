#pragma once

#include "imu_types.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace imu {

constexpr int    kOledWidth  = 128;
constexpr int    kOledHeight = 64;
constexpr size_t kOledPages  = 8U;
constexpr size_t kOledFbSize = static_cast<size_t>(kOledWidth) * kOledPages;

class HorizonFramebuffer {
public:
    HorizonFramebuffer() noexcept : data_{} {}

    void clear() noexcept { data_.fill(0U); }

    void set_pixel(int x, int y, bool on = true) noexcept {
        if ((x < 0) || (x >= kOledWidth) || (y < 0) || (y >= kOledHeight)) {
            return;
        }
        const size_t  page = static_cast<size_t>(y / 8);
        const uint8_t mask = static_cast<uint8_t>(1U << static_cast<unsigned>(y % 8));
        const size_t  idx  = (page * static_cast<size_t>(kOledWidth)) + static_cast<size_t>(x);
        if (on) {
            data_[idx] |= mask;
        } else {
            data_[idx] = static_cast<uint8_t>(data_[idx] & static_cast<uint8_t>(~mask));
        }
    }

    [[nodiscard]] bool get_pixel(int x, int y) const noexcept {
        if ((x < 0) || (x >= kOledWidth) || (y < 0) || (y >= kOledHeight)) {
            return false;
        }
        const size_t  page = static_cast<size_t>(y / 8);
        const uint8_t mask = static_cast<uint8_t>(1U << static_cast<unsigned>(y % 8));
        const size_t  idx  = (page * static_cast<size_t>(kOledWidth)) + static_cast<size_t>(x);
        return (data_[idx] & mask) != 0U;
    }

    void draw_line(int x0, int y0, int x1, int y1) noexcept {
        // Bresenham integer line algorithm (zero heap, fast on Cortex-M33)
        int dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
        int dy = (y1 >= y0) ? (y1 - y0) : (y0 - y1);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;

        for (int steps = 0; steps < 256; ++steps) {
            set_pixel(x0, y0, true);
            if ((x0 == x1) && (y0 == y1)) {
                break;
            }
            const int e2 = 2 * err;
            if (e2 > -dy) {
                err -= dy;
                x0 += sx;
            }
            if (e2 < dx) {
                err += dx;
                y0 += sy;
            }
        }
    }

    [[nodiscard]] const uint8_t *page_ptr(size_t page) const noexcept {
        return &data_[page * static_cast<size_t>(kOledWidth)];
    }

    [[nodiscard]] const std::array<uint8_t, kOledFbSize> &raw() const noexcept { return data_; }

private:
    std::array<uint8_t, kOledFbSize> data_;
};

namespace detail {

constexpr float kDegToRad = 0.017453292519943295f;

// Pure IEEE-754 sin/cos in degrees (max error < 1e-5, zero RP2350 DCP dependency).
[[nodiscard]] inline float sin_deg(float deg) noexcept {
    // Wrap into [-180, +180]
    float d = std::fmod(deg, 360.0f);
    if (d > 180.0f) {
        d -= 360.0f;
    } else if (d < -180.0f) {
        d += 360.0f;
    }
    // Fold into [-90, +90] using sin(180 - x) = sin(x)
    if (d > 90.0f) {
        d = 180.0f - d;
    } else if (d < -90.0f) {
        d = -180.0f - d;
    }
    const float x  = d * kDegToRad;
    const float x2 = x * x;
    return x * (1.0f - (x2 / 6.0f) * (1.0f - (x2 / 20.0f) * (1.0f - (x2 / 42.0f) * (1.0f - (x2 / 72.0f)))));
}

[[nodiscard]] inline float cos_deg(float deg) noexcept {
    return sin_deg(deg + 90.0f);
}

// Minimal 5x7 uppercase glyph bitmaps (5 columns, LSB = top row) stored in Flash (.rodata)
struct Glyph5x7 {
    char    ch;
    uint8_t cols[5];
};

constexpr Glyph5x7 kGlyphTable[] = {
    {'A', {0x7E, 0x11, 0x11, 0x11, 0x7E}},
    {'D', {0x7F, 0x41, 0x41, 0x22, 0x1C}},
    {'E', {0x7F, 0x49, 0x49, 0x49, 0x41}},
    {'F', {0x7F, 0x09, 0x09, 0x09, 0x01}},
    {'G', {0x3E, 0x41, 0x49, 0x49, 0x7A}},
    {'I', {0x00, 0x41, 0x7F, 0x41, 0x00}},
    {'K', {0x7F, 0x08, 0x14, 0x22, 0x41}},
    {'L', {0x7F, 0x40, 0x40, 0x40, 0x40}},
    {'M', {0x7F, 0x02, 0x0C, 0x02, 0x7F}},
    {'N', {0x7F, 0x04, 0x08, 0x10, 0x7F}},
    {'O', {0x3E, 0x41, 0x41, 0x41, 0x3E}},
    {'T', {0x01, 0x01, 0x7F, 0x01, 0x01}},
    {'U', {0x3F, 0x40, 0x40, 0x40, 0x3F}},
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00}},
};

inline void draw_char(HorizonFramebuffer &fb, int x, int y, char c, int scale = 1) noexcept {
    for (const auto &g : kGlyphTable) {
        if (g.ch == c) {
            for (int col = 0; col < 5; ++col) {
                for (int row = 0; row < 7; ++row) {
                    if ((g.cols[col] & (1U << static_cast<unsigned>(row))) != 0U) {
                        for (int sx = 0; sx < scale; ++sx) {
                            for (int sy = 0; sy < scale; ++sy) {
                                fb.set_pixel(x + (col * scale) + sx, y + (row * scale) + sy, true);
                            }
                        }
                    }
                }
            }
            return;
        }
    }
}

inline void draw_text(HorizonFramebuffer &fb, int x, int y, const char *str, int scale = 1) noexcept {
    int cx = x;
    while (*str != '\0') {
        draw_char(fb, cx, y, *str, scale);
        cx += 6 * scale;
        ++str;
    }
}

inline void draw_border(HorizonFramebuffer &fb) noexcept {
    fb.draw_line(0, 0, kOledWidth - 1, 0);
    fb.draw_line(0, kOledHeight - 1, kOledWidth - 1, kOledHeight - 1);
    fb.draw_line(0, 0, 0, kOledHeight - 1);
    fb.draw_line(kOledWidth - 1, 0, kOledWidth - 1, kOledHeight - 1);
}

}  // namespace detail

inline void render_horizon(HorizonFramebuffer &fb, const AttitudeSample &sample) noexcept {
    fb.clear();
    detail::draw_border(fb);

    // Safety invariant: NEVER draw horizon lines on Fault, Init, or non-finite angles!
    if (sample.state == SystemState::Fault) {
        detail::draw_text(fb, 10, 24, "IMU FAULT", 2);
        return;
    }
    if (sample.state == SystemState::Init) {
        detail::draw_text(fb, 40, 24, "INIT", 2);
        return;
    }
    if (!std::isfinite(sample.pitch_deg) || !std::isfinite(sample.roll_deg)) {
        detail::draw_text(fb, 10, 24, "IMU FAULT", 2);
        return;
    }

    // Center of 128x64 display
    constexpr int cx = kOledWidth / 2;
    constexpr int cy = kOledHeight / 2;

    // Pitch shifts horizon vertically (1 px per ~1.5 deg, clamped to display interior)
    const float pitch_clamped = (sample.pitch_deg < -45.0f) ? -45.0f
                              : (sample.pitch_deg > 45.0f)  ? 45.0f
                                                            : sample.pitch_deg;
    const float y_center = static_cast<float>(cy) + (pitch_clamped * 0.6f);

    // Roll rotates horizon line around (cx, y_center)
    const float half_len = 50.0f;
    const float dx = half_len * detail::cos_deg(sample.roll_deg);
    const float dy = half_len * detail::sin_deg(sample.roll_deg);

    const int x0 = static_cast<int>(std::lround(static_cast<float>(cx) - dx));
    const int y0 = static_cast<int>(std::lround(y_center - dy));
    const int x1 = static_cast<int>(std::lround(static_cast<float>(cx) + dx));
    const int y1 = static_cast<int>(std::lround(y_center + dy));

    fb.draw_line(x0, y0, x1, y1);

    // Fixed center aircraft reticle (wings + center dot)
    fb.draw_line(cx - 10, cy, cx - 4, cy);
    fb.draw_line(cx + 4, cy, cx + 10, cy);
    fb.set_pixel(cx, cy, true);
    fb.set_pixel(cx, cy + 1, true);

    // Small status badge in top-left corner
    if (sample.state == SystemState::Degraded) {
        detail::draw_text(fb, 4, 4, "DEG", 1);
    } else {
        detail::draw_text(fb, 4, 4, "OK", 1);
    }
}

}  // namespace imu
