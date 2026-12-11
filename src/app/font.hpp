// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room 5x7 ASCII bitmap font (0x20..0x7E).

#pragma once

#include <cstdint>
#include <string_view>

namespace ui {

inline constexpr uint8_t kFontGlyphW = 5;
inline constexpr uint8_t kFontGlyphH = 7;
inline constexpr uint8_t kFontAdvX   = 6;  // 5 px glyph + 1 px inter-glyph space
inline constexpr uint8_t kFontLineH  = 8;  // 7 px glyph + 1 px line spacing

// Returns pointer to 5 column bytes for ASCII character ch (bit 0 = top row, bit 6 = bottom row).
// Characters outside [0x20, 0x7E] map to '?' (0x3F).
[[nodiscard]] const uint8_t* font_glyph(char ch) noexcept;

// Pixel width of text rendered at given integer scale (1, 2, 3, ...), excluding trailing gap.
[[nodiscard]] constexpr int16_t font_text_width(std::string_view text, uint8_t scale = 1) noexcept {
    if (text.empty() || scale == 0) {
        return 0;
    }
    const auto n = static_cast<int32_t>(text.size());
    const int32_t w = (n * kFontAdvX - 1) * static_cast<int32_t>(scale);
    return static_cast<int16_t>(w);
}

[[nodiscard]] constexpr int16_t font_text_height(uint8_t scale = 1) noexcept {
    return static_cast<int16_t>(static_cast<int32_t>(kFontGlyphH) * scale);
}

}  // namespace ui
