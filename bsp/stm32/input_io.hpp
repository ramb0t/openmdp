// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace bsp {

struct RawInputState {
    uint8_t pressed_mask;
    uint8_t long_pressed_mask;
    uint8_t held_mask;
    int8_t  enc_left_delta;
    int8_t  enc_right_delta;
};

// Initializes buttons PE2-PE6 (with PB10 M01P strap check for PE2 polarity),
// Kailh EN8080 encoders PC0/1/13/15, and TIM4 PWM on PB6 (blue), PB8 (red), PB9 (buzzer).
void input_io_init();

// Drains latched press/long-press/encoder deltas and returns live held mask.
RawInputState input_poll();

// Sets red (PB8, active-low) and blue (PB6, active-low) LED brightness 0..100%.
void led_set(uint8_t red_pct, uint8_t blue_pct);

// Plays a non-blocking piezo buzzer tone on PB9 (TIM4_CH4, active-high).
void buzzer_beep(uint16_t freq_hz, uint16_t duration_ms);

// Computes the BKDR-131 hash of the 96-bit MCU UID at 0x1FFFF7E8..0x1FFFF7F3.
uint32_t read_uid_hash();

} // namespace bsp
