// SPDX-License-Identifier: MIT
// OpenMDP — Strip-based RGB565 tile renderer (320x16 = 10 KiB RAM) and
// fixed-point std::to_chars formatting helpers.

#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include "hal/platform.hpp"

namespace ui {

[[nodiscard]] constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) noexcept {
    return static_cast<uint16_t>(
        ((static_cast<uint16_t>(r) & 0xF8u) << 8) |
        ((static_cast<uint16_t>(g) & 0xFCu) << 3) |
        (static_cast<uint16_t>(b) >> 3));
}

// Blend two RGB565 colors by alpha in [0, 255] (0 = a, 255 = b).
[[nodiscard]] constexpr uint16_t blend565(uint16_t a, uint16_t b, uint8_t alpha) noexcept {
    const uint32_t inv = 255u - alpha;
    const uint32_t ra = (a >> 11) & 0x1Fu;
    const uint32_t ga = (a >> 5) & 0x3Fu;
    const uint32_t ba = a & 0x1Fu;
    const uint32_t rb = (b >> 11) & 0x1Fu;
    const uint32_t gb = (b >> 5) & 0x3Fu;
    const uint32_t bb = b & 0x1Fu;
    const uint32_t r = (ra * inv + rb * alpha + 127u) / 255u;
    const uint32_t g = (ga * inv + gb * alpha + 127u) / 255u;
    const uint32_t bl = (ba * inv + bb * alpha + 127u) / 255u;
    return static_cast<uint16_t>((r << 11) | (g << 5) | bl);
}

class Canvas {
public:
    // Uses the single static 320x16 RGB565 strip buffer (10,240 B in .bss).
    Canvas() noexcept;

    // Uses a caller-supplied strip buffer (handy for unit tests).
    Canvas(std::span<uint16_t> strip_buf, uint16_t width, uint16_t strip_h) noexcept;

    // Prepare the strip buffer covering screen rows [strip_y, strip_y + strip_h).
    void begin_strip(int16_t strip_y, uint16_t bg_color) noexcept;

    // Blit the current strip to the platform display (clipped to screen height).
    void flush_strip(const hal::Platform& p) const noexcept;

    [[nodiscard]] int16_t strip_y() const noexcept { return strip_y_; }
    [[nodiscard]] uint16_t width() const noexcept { return width_; }
    [[nodiscard]] uint16_t strip_height() const noexcept { return strip_h_; }
    [[nodiscard]] const uint16_t* data() const noexcept { return buf_; }

    // Clipped drawing primitives (coordinates in full-screen space 0..319 x 0..239).
    void put_pixel(int16_t x, int16_t y, uint16_t color) noexcept;
    void hline(int16_t x, int16_t y, int16_t w, uint16_t color) noexcept;
    void draw_dotted_hline(int16_t x, int16_t y, int16_t w, uint16_t color,
                           int16_t step = 3) noexcept;
    void vline(int16_t x, int16_t y, int16_t h, uint16_t color) noexcept;
    void draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) noexcept;
    void fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) noexcept;
    void draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color,
                   int16_t thickness = 1) noexcept;
    void fill_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                         uint16_t color) noexcept;
    void draw_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                         uint16_t color) noexcept;

    void draw_char(int16_t x, int16_t y, char ch, uint16_t fg, uint8_t scale = 1) noexcept;
    void draw_text(int16_t x, int16_t y, std::string_view text, uint16_t fg,
                   uint8_t scale = 1) noexcept;
    void draw_text_right(int16_t right_x, int16_t y, std::string_view text, uint16_t fg,
                         uint8_t scale = 1) noexcept;
    void draw_text_center(int16_t center_x, int16_t y, std::string_view text, uint16_t fg,
                          uint8_t scale = 1) noexcept;

    void draw_bar(int16_t x, int16_t y, int16_t w, int16_t h,
                  uint32_t value, uint32_t max_value,
                  uint16_t fill_color, uint16_t track_color) noexcept;

private:
    uint16_t* buf_ = nullptr;
    uint16_t width_ = 0;
    uint16_t strip_h_ = 0;
    int16_t strip_y_ = 0;
};

// Fixed-point & integer formatting helpers using std::to_chars (zero heap, zero float printf).
// All functions return a string_view into `out` (empty if `out` is too small).
[[nodiscard]] std::string_view fmt_uint(std::span<char> out, uint32_t value) noexcept;
[[nodiscard]] std::string_view fmt_millivolts(std::span<char> out, uint32_t mv) noexcept;
[[nodiscard]] std::string_view fmt_milliamps(std::span<char> out, uint32_t ma) noexcept;
[[nodiscard]] std::string_view fmt_milliwatts(std::span<char> out, uint32_t mw) noexcept;
[[nodiscard]] std::string_view fmt_milliohms(std::span<char> out, uint32_t mohm) noexcept;
[[nodiscard]] std::string_view fmt_deci_celsius(std::span<char> out, uint16_t deci_c) noexcept;
[[nodiscard]] std::string_view fmt_energy_wh(std::span<char> out, uint32_t mwh) noexcept;
[[nodiscard]] std::string_view fmt_charge_ah(std::span<char> out, uint32_t mah) noexcept;
[[nodiscard]] std::string_view fmt_hex32(std::span<char> out, uint32_t value) noexcept;
[[nodiscard]] std::string_view fmt_uptime(std::span<char> out, uint32_t total_secs) noexcept;

}  // namespace ui
