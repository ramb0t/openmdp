// SPDX-License-Identifier: MIT
// OpenMDP — Hardware Abstraction Layer interface between src/app and backends
// (bsp/stm32 on STM32F103VCT6 and sim/sdl on host).

#pragma once

#include <cstdint>

namespace hal {

inline constexpr uint16_t kScreenW = 320;
inline constexpr uint16_t kScreenH = 240;
inline constexpr uint16_t kStripH  = 16;  // 320 * 16 * 2 = 10,240 B RGB565 strip (15 strips/frame)
inline constexpr uint16_t kNumStrips = kScreenH / kStripH;

// Front-panel softkeys A..E matching hardware pins PE6..PE2 (left to right).
enum class Button : uint8_t {
    A = 0,  // PE6 (leftmost softkey)
    B = 1,  // PE5
    C = 2,  // PE4
    D = 3,  // PE3
    E = 4,  // PE2 (rightmost softkey)
};

[[nodiscard]] constexpr uint8_t button_bit(Button b) noexcept {
    return static_cast<uint8_t>(1u << static_cast<uint8_t>(b));
}

struct InputEvents {
    uint8_t pressed_mask = 0;       // Short-press edge bitmask (button_bit(Button::X))
    uint8_t long_pressed_mask = 0;  // Long-press edge bitmask (~500 ms hold)
    uint8_t held_mask = 0;          // Currently held button bitmask
    int8_t  enc_left_delta = 0;     // Left rotary encoder detents since last poll (+CW / -CCW)
    int8_t  enc_right_delta = 0;    // Right rotary encoder detents since last poll (+CW / -CCW)

    [[nodiscard]] constexpr bool pressed(Button b) const noexcept {
        return (pressed_mask & button_bit(b)) != 0;
    }
    [[nodiscard]] constexpr bool long_pressed(Button b) const noexcept {
        return (long_pressed_mask & button_bit(b)) != 0;
    }
    [[nodiscard]] constexpr bool held(Button b) const noexcept {
        return (held_mask & button_bit(b)) != 0;
    }
    [[nodiscard]] constexpr bool any_activity() const noexcept {
        return pressed_mask != 0 || long_pressed_mask != 0 ||
               enc_left_delta != 0 || enc_right_delta != 0;
    }
};

// Virtual-free function table (zero vtable / RTTI / __cxa_pure_virtual overhead).
// Each backend supplies a static constexpr PlatformOps instance and an optional ctx pointer.
//
// Pixel contract for blit_strip:
// - Standard RGB565 (R[15:11], G[10:5], B[4:0]) in native uint16_t.
// - Row-major order: rgb565[dy * w + dx] for 0 <= dy < h, 0 <= dx < w,
//   covering screen rectangle [x, x + w) x [y, y + h).
// - Backends using ILI9341 may configure row-major landscape MADCTL (MV=1, BGR=1)
//   for direct DMA2 blits, or transpose if keeping MADCTL=0x88.
struct PlatformOps {
    void (*blit_strip)(void* ctx, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                       const uint16_t* rgb565) = nullptr;
    void (*set_backlight)(void* ctx, uint8_t percent) = nullptr;
    InputEvents (*poll_input)(void* ctx) = nullptr;
    uint32_t (*millis)(void* ctx) = nullptr;
    void (*set_led)(void* ctx, uint8_t red_pct, uint8_t blue_pct) = nullptr;
    void (*beep)(void* ctx, uint16_t freq_hz, uint16_t duration_ms) = nullptr;
    uint32_t (*uid_hash)(void* ctx) = nullptr;
    const char* (*platform_name)(void* ctx) = nullptr;
};

struct Platform {
    const PlatformOps* ops = nullptr;
    void* ctx = nullptr;

    void blit_strip(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                    const uint16_t* rgb565) const noexcept {
        if (ops && ops->blit_strip) {
            ops->blit_strip(ctx, x, y, w, h, rgb565);
        }
    }

    void set_backlight(uint8_t percent) const noexcept {
        if (ops && ops->set_backlight) {
            ops->set_backlight(ctx, percent);
        }
    }

    [[nodiscard]] InputEvents poll_input() const noexcept {
        return (ops && ops->poll_input) ? ops->poll_input(ctx) : InputEvents{};
    }

    [[nodiscard]] uint32_t millis() const noexcept {
        return (ops && ops->millis) ? ops->millis(ctx) : 0u;
    }

    void set_led(uint8_t red_pct, uint8_t blue_pct) const noexcept {
        if (ops && ops->set_led) {
            ops->set_led(ctx, red_pct, blue_pct);
        }
    }

    void beep(uint16_t freq_hz, uint16_t duration_ms) const noexcept {
        if (ops && ops->beep) {
            ops->beep(ctx, freq_hz, duration_ms);
        }
    }

    [[nodiscard]] uint32_t uid_hash() const noexcept {
        return (ops && ops->uid_hash) ? ops->uid_hash(ctx) : 0u;
    }

    [[nodiscard]] const char* platform_name() const noexcept {
        return (ops && ops->platform_name) ? ops->platform_name(ctx) : "UNKNOWN";
    }
};

}  // namespace hal
