// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit tests (BKDR-131 UID hash, fixed-point formatting,
// RGB565 strip canvas clipping/bounds safety, and Kailh EN8080 decoder).

#include "app/canvas.hpp"
#include "app/font.hpp"
#include "hal/platform.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <string_view>

namespace {

int g_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_failures;
    }
}

#define CHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

// -----------------------------------------------------------------------------
// 1. BKDR-131 UID hash, RF channel, and 5-byte slot address derivation
//    (docs/hardware-and-protocol.md §6.2)
// -----------------------------------------------------------------------------

constexpr uint32_t bkdr131_uid_hash(const std::array<uint8_t, 12>& uid) noexcept {
    const uint32_t word0 = static_cast<uint32_t>(uid[0]) |
                           (static_cast<uint32_t>(uid[1]) << 8) |
                           (static_cast<uint32_t>(uid[2]) << 16) |
                           (static_cast<uint32_t>(uid[3]) << 24);
    if (word0 == 0u) {
        return 0u;
    }
    uint32_t h = 0u;
    for (uint8_t b : uid) {
        h = h * 131u + b;
    }
    return h;
}

constexpr uint8_t derive_rf_channel(uint32_t uid_hash) noexcept {
    return static_cast<uint8_t>((((uid_hash & 0xFFu) * 73u) / 255u) + 5u);
}

constexpr std::array<uint8_t, 5> derive_slot_addr_lsb(uint32_t uid_hash, uint8_t slot) noexcept {
    const uint8_t base0 = static_cast<uint8_t>((uid_hash & 0xF0u) + 1u);
    return {
        static_cast<uint8_t>(base0 + slot),
        static_cast<uint8_t>((uid_hash >> 0) & 0xFFu),
        static_cast<uint8_t>((uid_hash >> 8) & 0xFFu),
        static_cast<uint8_t>((uid_hash >> 16) & 0xFFu),
        static_cast<uint8_t>((uid_hash >> 24) & 0xFFu),
    };
}

std::string format_rx_addr_msb(const std::array<uint8_t, 5>& lsb_addr) {
    char buf[16]{};
    std::snprintf(buf, sizeof(buf), "%02x:%02x:%02x:%02x:%02x",
                  lsb_addr[4], lsb_addr[3], lsb_addr[2], lsb_addr[1], lsb_addr[0]);
    return std::string(buf);
}

void test_bkdr131_uid_hash() {
    // Synthetic 96-bit MCU UID vector: 0102030405060708090a0b0c
    constexpr std::array<uint8_t, 12> kTargetUid{
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
        0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C,
    };

    constexpr uint32_t h = bkdr131_uid_hash(kTargetUid);
    CHECK(h == 0x4BAA43EEu);

    constexpr uint8_t ch = derive_rf_channel(h);
    CHECK(ch == 73u);  // 2473 MHz

    constexpr auto slot1_addr = derive_slot_addr_lsb(h, 0);
    CHECK(slot1_addr[0] == 0xE1u);
    CHECK(slot1_addr[1] == 0xEEu);
    CHECK(slot1_addr[2] == 0x43u);
    CHECK(slot1_addr[3] == 0xAAu);
    CHECK(slot1_addr[4] == 0x4Bu);
    CHECK(format_rx_addr_msb(slot1_addr) == "4b:aa:43:ee:e1");

    // Slot 2 distinct LSB address
    constexpr auto slot2_addr = derive_slot_addr_lsb(h, 1);
    CHECK(format_rx_addr_msb(slot2_addr) == "4b:aa:43:ee:e2");

    // Zero word0 guard returns 0
    constexpr std::array<uint8_t, 12> kZeroWord0{
        0x00, 0x00, 0x00, 0x00, 0x12, 0x34,
        0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0,
    };
    CHECK(bkdr131_uid_hash(kZeroWord0) == 0u);

    // Channel stays strictly within [5, 78] for all 256 low-byte values
    for (uint32_t low = 0; low < 256u; ++low) {
        const uint8_t c = derive_rf_channel(low);
        CHECK(c >= 5u && c <= 78u);
    }
    CHECK(derive_rf_channel(0x00u) == 5u);
    CHECK(derive_rf_channel(0xFFu) == 78u);
}

// -----------------------------------------------------------------------------
// 2. Fixed-point formatting helpers (src/app/canvas.hpp, std::to_chars)
// -----------------------------------------------------------------------------

void test_fixed_point_formatting() {
    std::array<char, 24> buf{};

    // Integers
    CHECK(ui::fmt_uint(buf, 0u) == "0");
    CHECK(ui::fmt_uint(buf, 42u) == "42");
    CHECK(ui::fmt_uint(buf, 100000u) == "100000");

    // Millivolts -> XX.XXV (rounded to nearest 10 mV)
    CHECK(ui::fmt_millivolts(buf, 0u) == "0.00V");
    CHECK(ui::fmt_millivolts(buf, 50u) == "0.05V");
    CHECK(ui::fmt_millivolts(buf, 3300u) == "3.30V");
    CHECK(ui::fmt_millivolts(buf, 12050u) == "12.05V");
    CHECK(ui::fmt_millivolts(buf, 12055u) == "12.06V");  // half-up rounding
    CHECK(ui::fmt_millivolts(buf, 30000u) == "30.00V");
    CHECK(ui::fmt_millivolts(buf, 60000u) == "60.00V");

    // Milliamps -> X.XXXA (exact mA)
    CHECK(ui::fmt_milliamps(buf, 0u) == "0.000A");
    CHECK(ui::fmt_milliamps(buf, 7u) == "0.007A");
    CHECK(ui::fmt_milliamps(buf, 1250u) == "1.250A");
    CHECK(ui::fmt_milliamps(buf, 10000u) == "10.000A");

    // Milliwatts -> X.XW (rounded to nearest 0.1 W)
    CHECK(ui::fmt_milliwatts(buf, 0u) == "0.0W");
    CHECK(ui::fmt_milliwatts(buf, 15000u) == "15.0W");
    CHECK(ui::fmt_milliwatts(buf, 15050u) == "15.1W");
    CHECK(ui::fmt_milliwatts(buf, 300000u) == "300.0W");

    // Milliohms -> mR / R / kR
    CHECK(ui::fmt_milliohms(buf, 50u) == "50mR");
    CHECK(ui::fmt_milliohms(buf, 999u) == "999mR");
    CHECK(ui::fmt_milliohms(buf, 10000u) == "10.0R");
    CHECK(ui::fmt_milliohms(buf, 1500000u) == "1.50kR");
    CHECK(ui::fmt_milliohms(buf, 4000000u) == "4.00kR");

    // Deci-Celsius -> XX.XC
    CHECK(ui::fmt_deci_celsius(buf, 275u) == "27.5C");
    CHECK(ui::fmt_deci_celsius(buf, 0u) == "0.0C");

    // Hex32
    CHECK(ui::fmt_hex32(buf, 0x4BAA43EEu) == "4BAA43EE");
    CHECK(ui::fmt_hex32(buf, 0x0000000Au) == "0000000A");

    // Uptime
    CHECK(ui::fmt_uptime(buf, 0u) == "00:00");
    CHECK(ui::fmt_uptime(buf, 65u) == "01:05");
    CHECK(ui::fmt_uptime(buf, 3661u) == "1:01:01");

    // Undersized buffer safety: must return empty string_view without overflowing
    std::array<char, 4> tiny{};
    CHECK(ui::fmt_millivolts(tiny, 12050u).empty());
    CHECK(ui::fmt_milliamps(tiny, 1250u).empty());
    CHECK(ui::fmt_hex32(tiny, 0x4BAA43EEu).empty());
}

// -----------------------------------------------------------------------------
// 3. Canvas strip clipping and bounds safety (src/app/canvas.hpp)
// -----------------------------------------------------------------------------

void test_canvas_clipping_and_bounds() {
    constexpr uint16_t kW = 64;
    constexpr uint16_t kH = 16;
    constexpr size_t kGuard = 32;
    constexpr uint16_t kCanary = 0xBEEFu;
    constexpr uint16_t kBg = 0x0000u;
    constexpr uint16_t kFg = 0xF800u;
    constexpr uint16_t kAlt = 0x07E0u;

    std::array<uint16_t, kGuard + kW * kH + kGuard> storage{};
    storage.fill(kCanary);

    auto check_canaries = [&]() {
        for (size_t i = 0; i < kGuard; ++i) {
            CHECK(storage[i] == kCanary);
            CHECK(storage[kGuard + kW * kH + i] == kCanary);
        }
    };

    std::span<uint16_t> active(storage.data() + kGuard, kW * kH);
    auto px = [&](int x, int ly) -> uint16_t {
        return active[static_cast<size_t>(ly) * kW + static_cast<size_t>(x)];
    };

    // Undersized buffer rejects cleanly and ignores all draw calls
    {
        std::array<uint16_t, 8> too_small{};
        too_small.fill(kCanary);
        ui::Canvas bad(too_small, kW, kH);
        CHECK(bad.data() == nullptr);
        CHECK(bad.width() == 0);
        CHECK(bad.strip_height() == 0);
        bad.begin_strip(0, kBg);
        bad.fill_rect(0, 0, 10, 10, kFg);
        bad.draw_text(0, 0, "TEST", kFg, 2);
        for (uint16_t v : too_small) {
            CHECK(v == kCanary);
        }
    }

    // Active strip at screen rows [32, 48)
    ui::Canvas canvas(active, kW, kH);
    canvas.begin_strip(32, kBg);
    check_canaries();

    // Out-of-bounds put_pixel / hline / vline / fill_rect must not modify buffer or canaries
    canvas.put_pixel(-1, 32, kFg);
    canvas.put_pixel(kW, 32, kFg);
    canvas.put_pixel(10, 31, kFg);
    canvas.put_pixel(10, 48, kFg);
    canvas.hline(-20, 31, 100, kFg);
    canvas.hline(-20, 48, 100, kFg);
    canvas.vline(-1, 0, 100, kFg);
    canvas.vline(kW, 0, 100, kFg);
    canvas.fill_rect(-50, 0, 40, 200, kFg);
    canvas.fill_rect(kW + 10, 0, 40, 200, kFg);
    canvas.fill_rect(0, 0, kW, 32, kFg);   // ends at y=31, just above strip
    canvas.fill_rect(0, 48, kW, 32, kFg);  // starts at y=48, just below strip
    canvas.fill_rect(5, 35, 0, 5, kFg);
    canvas.fill_rect(5, 35, -5, 5, kFg);
    canvas.draw_text(0, 32, "CLIP", kFg, 0);  // scale 0 no-op
    for (uint16_t v : active) {
        CHECK(v == kBg);
    }
    check_canaries();

    // Partially overlapping fill_rect across left & top strip boundary: [-4, 4) x [28, 36)
    // Clipped intersection in strip coordinates: x in [0, 4), ly in [0, 4).
    canvas.fill_rect(-4, 28, 8, 8, kFg);
    for (int ly = 0; ly < kH; ++ly) {
        for (int x = 0; x < kW; ++x) {
            const uint16_t expected = (x < 4 && ly < 4) ? kFg : kBg;
            CHECK(px(x, ly) == expected);
        }
    }
    check_canaries();

    // Partially overlapping fill_rect across right & bottom strip boundary: [60, 70) x [44, 54)
    // Clipped intersection in strip coordinates: x in [60, 64), ly in [12, 16).
    canvas.fill_rect(60, 44, 10, 10, kAlt);
    CHECK(px(59, 12) == kBg);
    CHECK(px(60, 11) == kBg);
    CHECK(px(60, 12) == kAlt);
    CHECK(px(63, 15) == kAlt);
    check_canaries();

    // Rounded rect, text at 1x/2x/3x, and draw_bar clipped across strip edges
    canvas.begin_strip(32, kBg);
    canvas.fill_round_rect(-6, 26, 24, 24, 5, kFg);
    canvas.draw_round_rect(48, 36, 24, 24, 4, kAlt);
    canvas.draw_text(-8, 30, "12.05V", kFg, 2);
    canvas.draw_text(40, 40, "3.30V", kAlt, 3);
    canvas.draw_bar(-4, 46, 80, 6, 150, 100, kFg, kAlt);  // value > max clamps safely
    check_canaries();

    // Verify at least some pixels were drawn by text/bar/shapes
    int non_bg = 0;
    for (uint16_t v : active) {
        if (v != kBg) {
            ++non_bg;
        }
    }
    CHECK(non_bg > 0);

    // Test flush_strip vertical clipping at bottom of screen
    struct MockBlit {
        int calls = 0;
        uint16_t last_x = 0;
        uint16_t last_y = 0;
        uint16_t last_w = 0;
        uint16_t last_h = 0;
    } mock{};

    static constexpr hal::PlatformOps kMockOps{
        .blit_strip = [](void* raw, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                         const uint16_t*) {
            auto& m = *static_cast<MockBlit*>(raw);
            ++m.calls;
            m.last_x = x;
            m.last_y = y;
            m.last_w = w;
            m.last_h = h;
        },
    };
    hal::Platform mock_plat{&kMockOps, &mock};

    canvas.begin_strip(-16, kBg);
    canvas.flush_strip(mock_plat);
    CHECK(mock.calls == 0);

    canvas.begin_strip(static_cast<int16_t>(hal::kScreenH), kBg);
    canvas.flush_strip(mock_plat);
    CHECK(mock.calls == 0);

    // Strip starting at y = kScreenH - 6 must clamp height from 16 to 6
    canvas.begin_strip(static_cast<int16_t>(hal::kScreenH - 6), kBg);
    canvas.flush_strip(mock_plat);
    CHECK(mock.calls == 1);
    CHECK(mock.last_x == 0);
    CHECK(mock.last_y == hal::kScreenH - 6);
    CHECK(mock.last_w == kW);
    CHECK(mock.last_h == 6);
    check_canaries();
}

// -----------------------------------------------------------------------------
// 4. Kailh EN8080 non-quadrature rotary encoder decoder
//    (docs/hardware-and-protocol.md §4.4)
// -----------------------------------------------------------------------------

struct En8080EdgeDecoder {
    uint8_t prev = 0u;

    explicit constexpr En8080EdgeDecoder(uint8_t initial_ab = 0u) noexcept
        : prev(initial_ab & 0x03u) {}

    constexpr int8_t step(bool pin_a, bool pin_b) noexcept {
        const uint8_t cur = static_cast<uint8_t>((pin_a ? 1u : 0u) | (pin_b ? 2u : 0u));
        const uint8_t rise = static_cast<uint8_t>(cur & static_cast<uint8_t>(~prev));
        const uint8_t fall = static_cast<uint8_t>(prev & static_cast<uint8_t>(~cur));
        prev = cur;

        constexpr uint8_t kMaskA = 0x01u;
        constexpr uint8_t kMaskB = 0x02u;

        int8_t delta = 0;
        if ((rise & kMaskA) != 0u) {
            delta = ((rise & kMaskB) != 0u) ? -1 : +1;
        }
        if ((fall & kMaskA) != 0u) {
            delta = ((fall & kMaskB) != 0u) ? +1 : -1;
        }
        return delta;
    }
};

struct En8080DetentDecoder {
    uint8_t rest_detent = 0u;  // 0b00 or 0b11
    uint8_t prev = 0u;

    explicit constexpr En8080DetentDecoder(uint8_t initial_ab = 0u) noexcept
        : rest_detent((initial_ab & 0x03u) == 0x03u ? 0x03u : 0x00u),
          prev(initial_ab & 0x03u) {}

    constexpr int8_t step(bool pin_a, bool pin_b) noexcept {
        const uint8_t cur = static_cast<uint8_t>((pin_a ? 1u : 0u) | (pin_b ? 2u : 0u));
        const uint8_t old_prev = prev;
        prev = cur;

        if (cur == old_prev) {
            return 0;
        }
        if (cur == 0x01u || cur == 0x02u) {
            return 0;
        }
        if (cur == rest_detent) {
            return 0;
        }

        int8_t delta = 0;
        if (rest_detent == 0x00u && cur == 0x03u) {
            // 00 -> 11 direct = simultaneous rise (DEC); via 01/10 = staggered rise (INC)
            delta = (old_prev == 0x00u) ? -1 : +1;
        } else if (rest_detent == 0x03u && cur == 0x00u) {
            // 11 -> 00 direct = simultaneous fall (INC); via 01/10 = staggered fall (DEC)
            delta = (old_prev == 0x03u) ? +1 : -1;
        }
        rest_detent = cur;
        return delta;
    }
};

void test_en8080_encoder() {
    auto feed = [](auto& dec, std::initializer_list<uint8_t> seq) {
        int total = 0;
        for (uint8_t ab : seq) {
            total += dec.step((ab & 1u) != 0u, (ab & 2u) != 0u);
        }
        return total;
    };

    // CW (INC): staggered rise (00->01->11 or 00->10->11) + simultaneous fall (11->00)
    {
        En8080EdgeDecoder edge(0b00);
        En8080DetentDecoder detent(0b00);
        const std::initializer_list<uint8_t> cw_seq = {
            0b01, 0b11,  // detent +1 (staggered rise, A first)
            0b00,        // detent +1 (simultaneous fall)
            0b10, 0b11,  // detent +1 (staggered rise, B first)
            0b00,        // detent +1 (simultaneous fall)
        };
        CHECK(feed(edge, cw_seq) == +4);
        CHECK(feed(detent, cw_seq) == +4);
    }

    // CCW (DEC): simultaneous rise (00->11) + staggered fall (11->10->00 or 11->01->00)
    {
        En8080EdgeDecoder edge(0b00);
        En8080DetentDecoder detent(0b00);
        const std::initializer_list<uint8_t> ccw_seq = {
            0b11,        // detent -1 (simultaneous rise)
            0b10, 0b00,  // detent -1 (staggered fall, A first)
            0b11,        // detent -1 (simultaneous rise)
            0b01, 0b00,  // detent -1 (staggered fall, B first)
        };
        CHECK(feed(edge, ccw_seq) == -4);
        CHECK(feed(detent, ccw_seq) == -4);
    }

    // Direction reversal: 2 CW then 2 CCW returns to 0
    {
        En8080DetentDecoder detent(0b00);
        CHECK(feed(detent, {0b01, 0b11, 0b00, 0b11, 0b01, 0b00}) == 0);
    }

    // Bounce rejection: transient single-pin glitches at both 00 and 11 detents
    {
        En8080DetentDecoder detent(0b00);
        for (uint8_t ab : {uint8_t{0b01}, uint8_t{0b00}, uint8_t{0b10}, uint8_t{0b00},
                           uint8_t{0b01}, uint8_t{0b00}}) {
            CHECK(detent.step((ab & 1u) != 0u, (ab & 2u) != 0u) == 0);
        }
        CHECK(detent.step(true, true) == -1);
        for (uint8_t ab : {uint8_t{0b10}, uint8_t{0b11}, uint8_t{0b01}, uint8_t{0b11}}) {
            CHECK(detent.step((ab & 1u) != 0u, (ab & 2u) != 0u) == 0);
        }

        // Raw edge decoder also has zero net drift across A-only and B-only bounces
        En8080EdgeDecoder edge(0b00);
        CHECK(feed(edge, {0b01, 0b00, 0b10, 0b00}) == 0);
    }

    // Bounce during staggered rise still commits exactly +1 on arrival at 11
    {
        En8080DetentDecoder detent(0b00);
        CHECK(detent.step(true, false) == 0);   // 00 -> 01
        CHECK(detent.step(false, false) == 0);  // bounce back to 00
        CHECK(detent.step(true, false) == 0);   // 00 -> 01 again
        CHECK(detent.step(true, true) == +1);   // settles at 11 -> +1
    }
}

}  // namespace

int run_radio_tests();
int run_config_tests();
int run_proto_tests();
int run_flash_log_tests();
int run_pairing_tests();
int run_sequence_tests();
int run_ui_safety_tests();

int main() {
    test_bkdr131_uid_hash();
    test_fixed_point_formatting();
    test_canvas_clipping_and_bounds();
    test_en8080_encoder();
    g_failures += run_radio_tests();
    g_failures += run_config_tests();
    g_failures += run_proto_tests();
    g_failures += run_flash_log_tests();
    g_failures += run_pairing_tests();
    g_failures += run_sequence_tests();
    g_failures += run_ui_safety_tests();

    if (g_failures != 0) {
        std::fprintf(stderr, "openmdp_tests: %d check(s) FAILED\n", g_failures);
        return 1;
    }
    std::printf("openmdp_tests: all checks PASSED\n");
    return 0;
}
