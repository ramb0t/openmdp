// SPDX-License-Identifier: MIT
// OpenMDP — Strip-based RGB565 tile renderer and fixed-point formatters.

#include "app/canvas.hpp"

#include <algorithm>
#include <charconv>
#include <cstddef>

#include "app/font.hpp"

namespace ui {

namespace {

// Single static 320x16 RGB565 strip buffer (10,240 bytes total RAM).
alignas(4) uint16_t s_default_strip[hal::kScreenW * hal::kStripH];

// Integer horizontal inset for a rounded corner row at distance `dy` from the corner edge
// (0 <= dy < r), using exact quarter-circle geometry: smallest inset such that
// (r - 1 - inset)^2 + (r - 1 - dy)^2 <= r^2 (biased cleanly for crisp small radii).
[[nodiscard]] int16_t round_corner_inset(int16_t r, int16_t dy) noexcept {
    if (r <= 0 || dy < 0 || dy >= r) {
        return 0;
    }
    // Distance from circle center along Y (using half-pixel-centered grid * 2).
    const int32_t cy = 2 * r - 1 - 2 * dy;
    const int32_t r2 = 4 * static_cast<int32_t>(r) * static_cast<int32_t>(r);
    int16_t inset = r;
    for (int16_t dx = 0; dx < r; ++dx) {
        const int32_t cx = 2 * r - 1 - 2 * dx;
        if (cx * cx + cy * cy <= r2) {
            inset = dx;
            break;
        }
    }
    return inset;
}

class BufWriter {
public:
    explicit constexpr BufWriter(std::span<char> buf) noexcept : buf_(buf) {}

    bool put_char(char c) noexcept {
        if (pos_ >= buf_.size()) {
            ok_ = false;
            return false;
        }
        buf_[pos_++] = c;
        return true;
    }

    bool put_str(std::string_view s) noexcept {
        if (pos_ + s.size() > buf_.size()) {
            ok_ = false;
            return false;
        }
        for (char c : s) {
            buf_[pos_++] = c;
        }
        return true;
    }

    bool put_uint(uint32_t v) noexcept {
        if (pos_ >= buf_.size()) {
            ok_ = false;
            return false;
        }
        auto res = std::to_chars(buf_.data() + pos_, buf_.data() + buf_.size(), v);
        if (res.ec != std::errc{}) {
            ok_ = false;
            return false;
        }
        pos_ = static_cast<std::size_t>(res.ptr - buf_.data());
        return true;
    }

    bool put_uint_padded(uint32_t v, std::size_t width) noexcept {
        char tmp[10];
        auto res = std::to_chars(tmp, tmp + sizeof(tmp), v);
        if (res.ec != std::errc{}) {
            ok_ = false;
            return false;
        }
        const std::size_t digits = static_cast<std::size_t>(res.ptr - tmp);
        if (digits < width) {
            for (std::size_t i = 0; i < width - digits; ++i) {
                if (!put_char('0')) {
                    return false;
                }
            }
        }
        return put_str(std::string_view(tmp, digits));
    }

    [[nodiscard]] std::string_view finish() noexcept {
        if (!ok_) {
            return {};
        }
        if (pos_ < buf_.size()) {
            buf_[pos_] = '\0';
        }
        return std::string_view(buf_.data(), pos_);
    }

private:
    std::span<char> buf_;
    std::size_t pos_ = 0;
    bool ok_ = true;
};

}  // namespace

Canvas::Canvas() noexcept
    : buf_(s_default_strip), width_(hal::kScreenW), strip_h_(hal::kStripH), strip_y_(0) {}

Canvas::Canvas(std::span<uint16_t> strip_buf, uint16_t width, uint16_t strip_h) noexcept
    : buf_(strip_buf.data()), width_(width), strip_h_(strip_h), strip_y_(0) {
    const uint32_t needed = static_cast<uint32_t>(width) * static_cast<uint32_t>(strip_h);
    if (strip_buf.size() < needed) {
        buf_ = nullptr;
        width_ = 0;
        strip_h_ = 0;
    }
}

void Canvas::begin_strip(int16_t strip_y, uint16_t bg_color) noexcept {
    strip_y_ = strip_y;
    if (!buf_ || width_ == 0 || strip_h_ == 0) {
        return;
    }
    const uint32_t count = static_cast<uint32_t>(width_) * static_cast<uint32_t>(strip_h_);
    for (uint32_t i = 0; i < count; ++i) {
        buf_[i] = bg_color;
    }
}

void Canvas::flush_strip(const hal::Platform& p) const noexcept {
    if (!buf_ || width_ == 0 || strip_h_ == 0) {
        return;
    }
    if (strip_y_ < 0 || strip_y_ >= static_cast<int16_t>(hal::kScreenH)) {
        return;
    }
    const uint16_t rem_h = static_cast<uint16_t>(hal::kScreenH - static_cast<uint16_t>(strip_y_));
    const uint16_t h = (strip_h_ < rem_h) ? strip_h_ : rem_h;
    p.blit_strip(0, static_cast<uint16_t>(strip_y_), width_, h, buf_);
}

void Canvas::put_pixel(int16_t x, int16_t y, uint16_t color) noexcept {
    if (!buf_) {
        return;
    }
    const int32_t ly = static_cast<int32_t>(y) - static_cast<int32_t>(strip_y_);
    if (x < 0 || x >= static_cast<int32_t>(width_) || ly < 0 ||
        ly >= static_cast<int32_t>(strip_h_)) {
        return;
    }
    buf_[static_cast<uint32_t>(ly) * width_ + static_cast<uint32_t>(x)] = color;
}

void Canvas::hline(int16_t x, int16_t y, int16_t w, uint16_t color) noexcept {
    if (!buf_ || w <= 0) {
        return;
    }
    const int32_t ly = static_cast<int32_t>(y) - static_cast<int32_t>(strip_y_);
    if (ly < 0 || ly >= static_cast<int32_t>(strip_h_)) {
        return;
    }
    int32_t x0 = x;
    int32_t x1 = static_cast<int32_t>(x) + static_cast<int32_t>(w);
    if (x0 < 0) {
        x0 = 0;
    }
    if (x1 > static_cast<int32_t>(width_)) {
        x1 = static_cast<int32_t>(width_);
    }
    if (x0 >= x1) {
        return;
    }
    uint16_t* row = buf_ + static_cast<uint32_t>(ly) * width_;
    for (int32_t cx = x0; cx < x1; ++cx) {
        row[cx] = color;
    }
}

void Canvas::draw_dotted_hline(int16_t x, int16_t y, int16_t w, uint16_t color,
                               int16_t step) noexcept {
    if (!buf_ || w <= 0 || step <= 0) {
        return;
    }
    const int32_t ly = static_cast<int32_t>(y) - static_cast<int32_t>(strip_y_);
    if (ly < 0 || ly >= static_cast<int32_t>(strip_h_)) {
        return;
    }
    const int32_t x_end = static_cast<int32_t>(x) + static_cast<int32_t>(w);
    uint16_t* row = buf_ + static_cast<uint32_t>(ly) * width_;
    for (int32_t cx = x; cx < x_end; cx += step) {
        if (cx >= 0 && cx < static_cast<int32_t>(width_)) {
            row[cx] = color;
        }
    }
}

void Canvas::vline(int16_t x, int16_t y, int16_t h, uint16_t color) noexcept {
    if (!buf_ || h <= 0) {
        return;
    }
    if (x < 0 || x >= static_cast<int32_t>(width_)) {
        return;
    }
    int32_t y0 = static_cast<int32_t>(y) - static_cast<int32_t>(strip_y_);
    int32_t y1 = y0 + static_cast<int32_t>(h);
    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 > static_cast<int32_t>(strip_h_)) {
        y1 = static_cast<int32_t>(strip_h_);
    }
    if (y0 >= y1) {
        return;
    }
    for (int32_t ly = y0; ly < y1; ++ly) {
        buf_[static_cast<uint32_t>(ly) * width_ + static_cast<uint32_t>(x)] = color;
    }
}

void Canvas::draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) noexcept {
    if (!buf_) {
        return;
    }
    const int32_t strip_top = strip_y_;
    const int32_t strip_bot = static_cast<int32_t>(strip_y_) + static_cast<int32_t>(strip_h_);
    if (std::max(y0, y1) < strip_top || std::min(y0, y1) >= strip_bot) {
        return;
    }
    if (std::max(x0, x1) < 0 || std::min(x0, x1) >= static_cast<int32_t>(width_)) {
        return;
    }

    int32_t ix0 = x0;
    int32_t iy0 = y0;
    const int32_t ix1 = x1;
    const int32_t iy1 = y1;
    const int32_t dx = (ix1 >= ix0) ? (ix1 - ix0) : (ix0 - ix1);
    const int32_t sx = (ix0 < ix1) ? 1 : -1;
    const int32_t dy = -((iy1 >= iy0) ? (iy1 - iy0) : (iy0 - iy1));
    const int32_t sy = (iy0 < iy1) ? 1 : -1;
    int32_t err = dx + dy;

    while (true) {
        if (ix0 >= 0 && ix0 < static_cast<int32_t>(width_) && iy0 >= strip_top && iy0 < strip_bot) {
            const uint32_t ly = static_cast<uint32_t>(iy0 - strip_top);
            buf_[ly * width_ + static_cast<uint32_t>(ix0)] = color;
        }
        if (ix0 == ix1 && iy0 == iy1) {
            break;
        }
        const int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            ix0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            iy0 += sy;
        }
    }
}

void Canvas::fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) noexcept {
    if (!buf_ || w <= 0 || h <= 0) {
        return;
    }
    int32_t x0 = x;
    int32_t x1 = static_cast<int32_t>(x) + static_cast<int32_t>(w);
    int32_t y0 = static_cast<int32_t>(y) - static_cast<int32_t>(strip_y_);
    int32_t y1 = y0 + static_cast<int32_t>(h);

    if (x0 < 0) {
        x0 = 0;
    }
    if (x1 > static_cast<int32_t>(width_)) {
        x1 = static_cast<int32_t>(width_);
    }
    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 > static_cast<int32_t>(strip_h_)) {
        y1 = static_cast<int32_t>(strip_h_);
    }
    if (x0 >= x1 || y0 >= y1) {
        return;
    }

    for (int32_t ly = y0; ly < y1; ++ly) {
        uint16_t* row = buf_ + static_cast<uint32_t>(ly) * width_;
        for (int32_t cx = x0; cx < x1; ++cx) {
            row[cx] = color;
        }
    }
}

void Canvas::draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color,
                       int16_t thickness) noexcept {
    if (w <= 0 || h <= 0 || thickness <= 0) {
        return;
    }
    if (thickness * 2 >= w || thickness * 2 >= h) {
        fill_rect(x, y, w, h, color);
        return;
    }
    fill_rect(x, y, w, thickness, color);
    fill_rect(x, static_cast<int16_t>(y + h - thickness), w, thickness, color);
    fill_rect(x, static_cast<int16_t>(y + thickness), thickness,
              static_cast<int16_t>(h - 2 * thickness), color);
    fill_rect(static_cast<int16_t>(x + w - thickness), static_cast<int16_t>(y + thickness),
              thickness, static_cast<int16_t>(h - 2 * thickness), color);
}

void Canvas::fill_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                             uint16_t color) noexcept {
    if (!buf_ || w <= 0 || h <= 0) {
        return;
    }
    if (r <= 0) {
        fill_rect(x, y, w, h, color);
        return;
    }
    const int16_t max_r = static_cast<int16_t>(std::min(w, h) / 2);
    if (r > max_r) {
        r = max_r;
    }
    const int32_t strip_top = strip_y_;
    const int32_t strip_bot = static_cast<int32_t>(strip_y_) + static_cast<int32_t>(strip_h_);
    const int32_t y_start = std::max<int32_t>(y, strip_top);
    const int32_t y_end = std::min<int32_t>(static_cast<int32_t>(y) + h, strip_bot);
    if (y_start >= y_end) {
        return;
    }

    for (int32_t sy = y_start; sy < y_end; ++sy) {
        const int16_t dy_top = static_cast<int16_t>(sy - y);
        const int16_t dy_bot = static_cast<int16_t>(y + h - 1 - sy);
        int16_t inset = 0;
        if (dy_top < r) {
            inset = round_corner_inset(r, dy_top);
        } else if (dy_bot < r) {
            inset = round_corner_inset(r, dy_bot);
        }
        hline(static_cast<int16_t>(x + inset), static_cast<int16_t>(sy),
              static_cast<int16_t>(w - 2 * inset), color);
    }
}

void Canvas::draw_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                             uint16_t color) noexcept {
    if (!buf_ || w <= 0 || h <= 0) {
        return;
    }
    if (r <= 0) {
        draw_rect(x, y, w, h, color, 1);
        return;
    }
    const int16_t max_r = static_cast<int16_t>(std::min(w, h) / 2);
    if (r > max_r) {
        r = max_r;
    }
    const int32_t strip_top = strip_y_;
    const int32_t strip_bot = static_cast<int32_t>(strip_y_) + static_cast<int32_t>(strip_h_);
    const int32_t y_start = std::max<int32_t>(y, strip_top);
    const int32_t y_end = std::min<int32_t>(static_cast<int32_t>(y) + h, strip_bot);
    if (y_start >= y_end) {
        return;
    }

    for (int32_t sy = y_start; sy < y_end; ++sy) {
        const int16_t dy_top = static_cast<int16_t>(sy - y);
        const int16_t dy_bot = static_cast<int16_t>(y + h - 1 - sy);
        const int16_t cur_edge = std::min(dy_top, dy_bot);
        if (cur_edge == 0) {
            const int16_t inset = round_corner_inset(r, 0);
            hline(static_cast<int16_t>(x + inset), static_cast<int16_t>(sy),
                  static_cast<int16_t>(w - 2 * inset), color);
        } else if (cur_edge < r) {
            const int16_t inset = round_corner_inset(r, cur_edge);
            const int16_t prev_inset = round_corner_inset(r, static_cast<int16_t>(cur_edge - 1));
            const int16_t span = static_cast<int16_t>(std::max<int16_t>(1, prev_inset - inset));
            hline(static_cast<int16_t>(x + inset), static_cast<int16_t>(sy), span, color);
            hline(static_cast<int16_t>(x + w - inset - span), static_cast<int16_t>(sy), span,
                  color);
        } else {
            put_pixel(x, static_cast<int16_t>(sy), color);
            put_pixel(static_cast<int16_t>(x + w - 1), static_cast<int16_t>(sy), color);
        }
    }
}

void Canvas::draw_char(int16_t x, int16_t y, char ch, uint16_t fg, uint8_t scale) noexcept {
    if (!buf_ || scale == 0) {
        return;
    }
    const int32_t glyph_h = static_cast<int32_t>(kFontGlyphH) * scale;
    const int32_t glyph_w = static_cast<int32_t>(kFontGlyphW) * scale;
    if (y >= static_cast<int32_t>(strip_y_) + static_cast<int32_t>(strip_h_) ||
        static_cast<int32_t>(y) + glyph_h <= static_cast<int32_t>(strip_y_)) {
        return;
    }
    if (x >= static_cast<int32_t>(width_) || static_cast<int32_t>(x) + glyph_w <= 0) {
        return;
    }

    const uint8_t* cols = font_glyph(ch);
    if (scale == 1) {
        for (int16_t col = 0; col < kFontGlyphW; ++col) {
            const int32_t px = static_cast<int32_t>(x) + col;
            if (px < 0 || px >= static_cast<int32_t>(width_)) {
                continue;
            }
            const uint8_t bits = cols[col];
            if (bits == 0) {
                continue;
            }
            for (int16_t row = 0; row < kFontGlyphH; ++row) {
                if ((bits & (1u << row)) != 0) {
                    const int32_t ly = static_cast<int32_t>(y) + row - static_cast<int32_t>(strip_y_);
                    if (ly >= 0 && ly < static_cast<int32_t>(strip_h_)) {
                        buf_[static_cast<uint32_t>(ly) * width_ + static_cast<uint32_t>(px)] = fg;
                    }
                }
            }
        }
        return;
    }

    for (int16_t col = 0; col < kFontGlyphW; ++col) {
        const uint8_t bits = cols[col];
        if (bits == 0) {
            continue;
        }
        const int16_t px = static_cast<int16_t>(x + col * scale);
        for (int16_t row = 0; row < kFontGlyphH; ++row) {
            if ((bits & (1u << row)) != 0) {
                fill_rect(px, static_cast<int16_t>(y + row * scale), scale, scale, fg);
            }
        }
    }
}

void Canvas::draw_text(int16_t x, int16_t y, std::string_view text, uint16_t fg,
                       uint8_t scale) noexcept {
    if (!buf_ || text.empty() || scale == 0) {
        return;
    }
    const int32_t glyph_h = static_cast<int32_t>(kFontGlyphH) * scale;
    if (y >= static_cast<int32_t>(strip_y_) + static_cast<int32_t>(strip_h_) ||
        static_cast<int32_t>(y) + glyph_h <= static_cast<int32_t>(strip_y_)) {
        return;
    }
    const int32_t adv = static_cast<int32_t>(kFontAdvX) * scale;
    int32_t cx = x;
    for (char ch : text) {
        if (cx >= static_cast<int32_t>(width_)) {
            break;
        }
        if (cx + adv > 0) {
            draw_char(static_cast<int16_t>(cx), y, ch, fg, scale);
        }
        cx += adv;
    }
}

void Canvas::draw_text_right(int16_t right_x, int16_t y, std::string_view text, uint16_t fg,
                             uint8_t scale) noexcept {
    const int16_t w = font_text_width(text, scale);
    draw_text(static_cast<int16_t>(right_x - w), y, text, fg, scale);
}

void Canvas::draw_text_center(int16_t center_x, int16_t y, std::string_view text, uint16_t fg,
                              uint8_t scale) noexcept {
    const int16_t w = font_text_width(text, scale);
    draw_text(static_cast<int16_t>(center_x - w / 2), y, text, fg, scale);
}

void Canvas::draw_bar(int16_t x, int16_t y, int16_t w, int16_t h,
                      uint32_t value, uint32_t max_value,
                      uint16_t fill_color, uint16_t track_color) noexcept {
    if (w <= 0 || h <= 0) {
        return;
    }
    fill_rect(x, y, w, h, track_color);
    if (max_value == 0 || value == 0) {
        return;
    }
    const uint32_t clamped = (value > max_value) ? max_value : value;
    const auto fill_w = static_cast<int16_t>(
        (static_cast<uint64_t>(clamped) * static_cast<uint32_t>(w) + (max_value / 2u)) /
        max_value);
    if (fill_w > 0) {
        fill_rect(x, y, fill_w, h, fill_color);
    }
}

std::string_view fmt_uint(std::span<char> out, uint32_t value) noexcept {
    BufWriter w(out);
    w.put_uint(value);
    return w.finish();
}

std::string_view fmt_millivolts(std::span<char> out, uint32_t mv) noexcept {
    // Round to nearest 10 mV (centivolt): e.g. 12050 -> "12.05V"
    const uint32_t cv = (mv + 5u) / 10u;
    const uint32_t whole = cv / 100u;
    const uint32_t frac = cv % 100u;
    BufWriter w(out);
    w.put_uint(whole);
    w.put_char('.');
    w.put_uint_padded(frac, 2);
    w.put_char('V');
    return w.finish();
}

std::string_view fmt_milliamps(std::span<char> out, uint32_t ma) noexcept {
    // Exact milliamps with 3 decimals: e.g. 1250 -> "1.250A"
    const uint32_t whole = ma / 1000u;
    const uint32_t frac = ma % 1000u;
    BufWriter w(out);
    w.put_uint(whole);
    w.put_char('.');
    w.put_uint_padded(frac, 3);
    w.put_char('A');
    return w.finish();
}

std::string_view fmt_milliwatts(std::span<char> out, uint32_t mw) noexcept {
    // Round to nearest 0.1 W: e.g. 15000 -> "15.0W"
    const uint32_t dw = (mw + 50u) / 100u;
    const uint32_t whole = dw / 10u;
    const uint32_t frac = dw % 10u;
    BufWriter w(out);
    w.put_uint(whole);
    w.put_char('.');
    w.put_uint(frac);
    w.put_char('W');
    return w.finish();
}

std::string_view fmt_milliohms(std::span<char> out, uint32_t mohm) noexcept {
    BufWriter w(out);
    if (mohm < 1000u) {
        w.put_uint(mohm);
        w.put_str("mR");
    } else if (mohm < 1000000u) {
        // Ohms with 1 decimal: e.g. 10000 mOhm -> "10.0R"
        const uint32_t dohm = (mohm + 50u) / 100u;
        w.put_uint(dohm / 10u);
        w.put_char('.');
        w.put_uint(dohm % 10u);
        w.put_char('R');
    } else {
        // Kilohms with 2 decimals: e.g. 1500000 mOhm -> "1.50kR"
        const uint32_t ck = (mohm + 5000u) / 10000u;
        w.put_uint(ck / 100u);
        w.put_char('.');
        w.put_uint_padded(ck % 100u, 2);
        w.put_str("kR");
    }
    return w.finish();
}

std::string_view fmt_deci_celsius(std::span<char> out, uint16_t deci_c) noexcept {
    BufWriter w(out);
    w.put_uint(deci_c / 10u);
    w.put_char('.');
    w.put_uint(deci_c % 10u);
    w.put_char('C');
    return w.finish();
}

std::string_view fmt_energy_wh(std::span<char> out, uint32_t mwh) noexcept {
    BufWriter w(out);
    if (mwh < 10000u) {
        w.put_uint(mwh / 1000u);
        w.put_char('.');
        w.put_uint_padded(mwh % 1000u, 3);
    } else {
        const uint32_t cwh = (mwh + 5u) / 10u;
        w.put_uint(cwh / 100u);
        w.put_char('.');
        w.put_uint_padded(cwh % 100u, 2);
    }
    w.put_str("Wh");
    return w.finish();
}

std::string_view fmt_charge_ah(std::span<char> out, uint32_t mah) noexcept {
    BufWriter w(out);
    if (mah < 10000u) {
        w.put_uint(mah / 1000u);
        w.put_char('.');
        w.put_uint_padded(mah % 1000u, 3);
    } else {
        const uint32_t cah = (mah + 5u) / 10u;
        w.put_uint(cah / 100u);
        w.put_char('.');
        w.put_uint_padded(cah % 100u, 2);
    }
    w.put_str("Ah");
    return w.finish();
}

std::string_view fmt_hex32(std::span<char> out, uint32_t value) noexcept {
    if (out.size() < 8) {
        return {};
    }
    static constexpr char kHex[] = "0123456789ABCDEF";
    for (int i = 7; i >= 0; --i) {
        out[static_cast<std::size_t>(i)] = kHex[value & 0xFu];
        value >>= 4;
    }
    if (out.size() > 8) {
        out[8] = '\0';
    }
    return std::string_view(out.data(), 8);
}

std::string_view fmt_uptime(std::span<char> out, uint32_t total_secs) noexcept {
    const uint32_t secs = total_secs % 60u;
    const uint32_t mins = (total_secs / 60u) % 60u;
    const uint32_t hrs = total_secs / 3600u;
    BufWriter w(out);
    if (hrs > 0) {
        w.put_uint(hrs);
        w.put_char(':');
    }
    w.put_uint_padded(mins, 2);
    w.put_char(':');
    w.put_uint_padded(secs, 2);
    return w.finish();
}

}  // namespace ui
