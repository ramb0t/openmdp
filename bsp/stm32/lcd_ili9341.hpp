// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace bsp {

inline constexpr uint16_t kLcdWidth  = 320u;
inline constexpr uint16_t kLcdHeight = 240u;

// Initializes FSMC Bank1 NORSRAM1 (BCR1=0x00005011, BTR1=0x00000F01, BWTR1=0x00000300),
// FSMC GPIOs (strictly preserving PD11!), PB1 hardware reset, full 27-step ILI9341 init,
// DMA2 Ch1, and TIM2_CH4 backlight PWM on PB11.
void lcd_init();

// Blits a row-major RGB565 rectangle (w * h pixels) to (x, y) via DMA2 Ch1 -> 0x60080000.
void lcd_blit_strip(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t* rgb565);

// Sets PB11 backlight duty cycle via TIM2_CH4 PWM (0..100%).
void lcd_set_backlight(uint8_t percent);

} // namespace bsp
