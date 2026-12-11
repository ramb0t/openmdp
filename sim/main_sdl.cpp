// SPDX-License-Identifier: MIT
// OpenMDP — Desktop SDL2 Simulator (320x240 RGB565 virtual display, 3x scaled)

#include "app/app.hpp"
#include "hal/platform.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_flash_log.hpp"
#include "sim/mock_radio.hpp"
#include "sim/mock_usb.hpp"

#include <SDL.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr uint32_t kSimUidHash = 0x4BAA43EEu;
constexpr int kDefaultWindowScale = 3;      // 960x720 interactive window
constexpr int kDefaultScreenshotScale = 2;  // 640x480 crisp screenshot
constexpr uint32_t kLongPressMs = 500u;

struct SimContext {
    std::array<uint16_t, hal::kScreenW * hal::kScreenH> fb{};
    bool fb_dirty = true;
    uint8_t backlight_pct = 100;
    uint8_t led_red_pct = 0;
    uint8_t led_blue_pct = 0;
    uint16_t last_beep_hz = 0;
    uint16_t last_beep_ms = 0;

    // Input state
    hal::InputEvents pending_input{};
    uint8_t held_mask = 0;
    std::array<uint32_t, 5> press_start_ms{};
    uint8_t long_fired_mask = 0;

    // Timebase
    bool headless = false;
    uint32_t sim_millis = 0;
    bool quit_requested = false;
};

uint32_t sim_now_ms(const SimContext& ctx) {
    return ctx.headless ? ctx.sim_millis : SDL_GetTicks();
}

void ops_blit_strip(void* raw, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                    const uint16_t* rgb565) {
    if (!raw || !rgb565 || w == 0 || h == 0) {
        return;
    }
    auto& ctx = *static_cast<SimContext*>(raw);
    if (x >= hal::kScreenW || y >= hal::kScreenH) {
        return;
    }
    const uint16_t copy_w =
        static_cast<uint16_t>(std::min<uint32_t>(w, hal::kScreenW - x));
    const uint16_t copy_h =
        static_cast<uint16_t>(std::min<uint32_t>(h, hal::kScreenH - y));

    for (uint16_t dy = 0; dy < copy_h; ++dy) {
        const uint16_t* src_row = rgb565 + static_cast<size_t>(dy) * w;
        uint16_t* dst_row =
            ctx.fb.data() + static_cast<size_t>(y + dy) * hal::kScreenW + x;
        std::memcpy(dst_row, src_row, static_cast<size_t>(copy_w) * sizeof(uint16_t));
    }
    ctx.fb_dirty = true;
}

void ops_set_backlight(void* raw, uint8_t percent) {
    if (!raw) {
        return;
    }
    auto& ctx = *static_cast<SimContext*>(raw);
    ctx.backlight_pct = std::min<uint8_t>(percent, 100u);
    ctx.fb_dirty = true;
}

hal::InputEvents ops_poll_input(void* raw) {
    if (!raw) {
        return {};
    }
    auto& ctx = *static_cast<SimContext*>(raw);
    const uint32_t now = sim_now_ms(ctx);

    // Check held buttons for long-press edge (~500 ms)
    for (uint8_t i = 0; i < 5; ++i) {
        const uint8_t bit = static_cast<uint8_t>(1u << i);
        if ((ctx.held_mask & bit) != 0 && (ctx.long_fired_mask & bit) == 0) {
            if (static_cast<uint32_t>(now - ctx.press_start_ms[i]) >= kLongPressMs) {
                ctx.long_fired_mask |= bit;
                ctx.pending_input.long_pressed_mask |= bit;
            }
        }
    }

    hal::InputEvents out = ctx.pending_input;
    out.held_mask = ctx.held_mask;
    ctx.pending_input = {};
    return out;
}

uint32_t ops_millis(void* raw) {
    if (!raw) {
        return 0u;
    }
    return sim_now_ms(*static_cast<SimContext*>(raw));
}

void ops_set_led(void* raw, uint8_t red_pct, uint8_t blue_pct) {
    if (!raw) {
        return;
    }
    auto& ctx = *static_cast<SimContext*>(raw);
    ctx.led_red_pct = std::min<uint8_t>(red_pct, 100u);
    ctx.led_blue_pct = std::min<uint8_t>(blue_pct, 100u);
}

void ops_beep(void* raw, uint16_t freq_hz, uint16_t duration_ms) {
    if (!raw) {
        return;
    }
    auto& ctx = *static_cast<SimContext*>(raw);
    ctx.last_beep_hz = freq_hz;
    ctx.last_beep_ms = duration_ms;
}

uint32_t ops_uid_hash(void*) {
    return kSimUidHash;
}

const char* ops_platform_name(void*) {
    return "SDL2-SIM";
}

constexpr hal::PlatformOps kSimOps{
    .blit_strip = ops_blit_strip,
    .set_backlight = ops_set_backlight,
    .poll_input = ops_poll_input,
    .millis = ops_millis,
    .set_led = ops_set_led,
    .beep = ops_beep,
    .uid_hash = ops_uid_hash,
    .platform_name = ops_platform_name,
};

int map_button_key(SDL_Keycode sym) {
    switch (sym) {
        case SDLK_a:
        case SDLK_1:
            return static_cast<int>(hal::Button::A);
        case SDLK_b:
        case SDLK_2:
            return static_cast<int>(hal::Button::B);
        case SDLK_c:
        case SDLK_3:
            return static_cast<int>(hal::Button::C);
        case SDLK_d:
        case SDLK_4:
            return static_cast<int>(hal::Button::D);
        case SDLK_e:
        case SDLK_5:
            return static_cast<int>(hal::Button::E);
        default:
            return -1;
    }
}

void add_clamped_delta(int8_t& field, int delta) {
    const int sum = static_cast<int>(field) + delta;
    field = static_cast<int8_t>(std::clamp(sum, -127, 127));
}

bool save_bmp(const std::string& path, const SimContext& ctx, int scale) {
    scale = std::clamp(scale, 1, 4);
    const uint32_t out_w = static_cast<uint32_t>(hal::kScreenW) * static_cast<uint32_t>(scale);
    const uint32_t out_h = static_cast<uint32_t>(hal::kScreenH) * static_cast<uint32_t>(scale);
    const uint32_t row_bytes = out_w * 3u;
    const uint32_t row_stride = (row_bytes + 3u) & ~3u;
    const uint32_t pixel_bytes = row_stride * out_h;
    const uint32_t file_size = 54u + pixel_bytes;

    std::array<uint8_t, 54> hdr{};
    auto put16 = [&](size_t off, uint16_t v) {
        hdr[off + 0] = static_cast<uint8_t>(v & 0xFFu);
        hdr[off + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    };
    auto put32 = [&](size_t off, uint32_t v) {
        hdr[off + 0] = static_cast<uint8_t>(v & 0xFFu);
        hdr[off + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
        hdr[off + 2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
        hdr[off + 3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    };

    // BITMAPFILEHEADER
    hdr[0] = 'B';
    hdr[1] = 'M';
    put32(2, file_size);
    put32(10, 54u);
    // BITMAPINFOHEADER
    put32(14, 40u);
    put32(18, out_w);
    put32(22, out_h);  // bottom-up rows
    put16(26, 1u);     // planes
    put16(28, 24u);    // 24-bit BGR
    put32(34, pixel_bytes);
    put32(38, 2835u);  // 72 DPI
    put32(42, 2835u);

    std::ofstream f(path, std::ios::binary);
    if (!f) {
        std::fprintf(stderr, "openmdp_sim: failed to open '%s' for writing\n", path.c_str());
        return false;
    }
    f.write(reinterpret_cast<const char*>(hdr.data()), static_cast<std::streamsize>(hdr.size()));

    std::vector<uint8_t> row(row_stride, 0u);
    const uint32_t bl = ctx.backlight_pct;

    for (int sy = static_cast<int>(hal::kScreenH) - 1; sy >= 0; --sy) {
        const uint16_t* src = ctx.fb.data() + static_cast<size_t>(sy) * hal::kScreenW;
        for (int sx = 0; sx < static_cast<int>(hal::kScreenW); ++sx) {
            const uint16_t px = src[sx];
            const uint32_t r5 = (px >> 11) & 0x1Fu;
            const uint32_t g6 = (px >> 5) & 0x3Fu;
            const uint32_t b5 = px & 0x1Fu;
            const uint8_t r8 = static_cast<uint8_t>((((r5 << 3) | (r5 >> 2)) * bl) / 100u);
            const uint8_t g8 = static_cast<uint8_t>((((g6 << 2) | (g6 >> 4)) * bl) / 100u);
            const uint8_t b8 = static_cast<uint8_t>((((b5 << 3) | (b5 >> 2)) * bl) / 100u);

            for (int dx = 0; dx < scale; ++dx) {
                const size_t idx = static_cast<size_t>(sx * scale + dx) * 3u;
                row[idx + 0] = b8;
                row[idx + 1] = g8;
                row[idx + 2] = r8;
            }
        }
        for (int dy = 0; dy < scale; ++dy) {
            f.write(reinterpret_cast<const char*>(row.data()),
                    static_cast<std::streamsize>(row.size()));
        }
    }

    return f.good();
}

void process_sdl_events(SimContext& ctx) {
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
        switch (ev.type) {
            case SDL_QUIT:
                ctx.quit_requested = true;
                break;

            case SDL_KEYDOWN: {
                const SDL_Keycode sym = ev.key.keysym.sym;
                if (sym == SDLK_q || sym == SDLK_ESCAPE) {
                    ctx.quit_requested = true;
                    break;
                }
                if (sym == SDLK_F12) {
                    save_bmp("openmdp_screenshot.bmp", ctx, kDefaultScreenshotScale);
                    break;
                }
                if (sym == SDLK_LEFT) {
                    add_clamped_delta(ctx.pending_input.enc_left_delta, -1);
                    break;
                }
                if (sym == SDLK_RIGHT) {
                    add_clamped_delta(ctx.pending_input.enc_left_delta, +1);
                    break;
                }
                if (sym == SDLK_UP) {
                    add_clamped_delta(ctx.pending_input.enc_right_delta, +1);
                    break;
                }
                if (sym == SDLK_DOWN) {
                    add_clamped_delta(ctx.pending_input.enc_right_delta, -1);
                    break;
                }
                const int btn = map_button_key(sym);
                if (btn >= 0 && ev.key.repeat == 0) {
                    const uint8_t bit = static_cast<uint8_t>(1u << btn);
                    if ((ctx.held_mask & bit) == 0) {
                        ctx.held_mask |= bit;
                        ctx.long_fired_mask &= static_cast<uint8_t>(~bit);
                        ctx.press_start_ms[static_cast<size_t>(btn)] = sim_now_ms(ctx);
                    }
                }
                break;
            }

            case SDL_KEYUP: {
                const int btn = map_button_key(ev.key.keysym.sym);
                if (btn >= 0) {
                    const uint8_t bit = static_cast<uint8_t>(1u << btn);
                    // Match STM32 BSP (input_io.cpp): emit short press only on release
                    // when no long-press fired, so holding D for ALL-OFF never fires toggle first.
                    if ((ctx.held_mask & bit) != 0 && (ctx.long_fired_mask & bit) == 0) {
                        ctx.pending_input.pressed_mask |= bit;
                    }
                    ctx.held_mask &= static_cast<uint8_t>(~bit);
                    ctx.long_fired_mask &= static_cast<uint8_t>(~bit);
                }
                break;
            }

            case SDL_MOUSEWHEEL: {
                if (ev.wheel.y != 0) {
                    const int dir = (ev.wheel.direction == SDL_MOUSEWHEEL_FLIPPED) ? -1 : 1;
                    add_clamped_delta(ctx.pending_input.enc_right_delta, ev.wheel.y * dir);
                }
                break;
            }

            default:
                break;
        }
    }
}

void print_usage(const char* argv0) {
    std::printf(
        "Usage: %s [options]\n"
        "  --screenshot <out.bmp>   Render headless frames, write BMP, and exit 0\n"
        "  --view <home|focus|tools|pairing> Initial UI view (default: home)\n"
        "  --pairing-demo <idle|scan|confirm|done|swap> Drive Pairing UI phase in screenshot mode\n"
        "  --slot <0..5>            Initial focused channel slot (default: 0)\n"
        "  --edit-delta <N>         Inject right-encoder detents in screenshot mode (e.g. +3)\n"
        "  --demo-seq               Load & run a 4-step demo sequence on CH1 in screenshot mode\n"
        "  --demo-limits            Open On-Device Soft-Limit Editor with sample limits in screenshot mode\n"
        "  --demo-lock              Enable Remote Lock (LOC badge) in screenshot mode\n"
        "  --tcp <port>             Listen on 127.0.0.1:<port> for live SCPI/NDJSON over virtual USB\n"
        "  --config-file <path>     Persist 2x2048 B simulated flash config to file\n"
        "  --flash-log-file <path>  Persist 1 MiB simulated W25Q64 telemetry log to file\n"
        "  --scale <1|2|3>          Pixel scale factor (default: 3 window, 2 screenshot)\n"
        "  --ticks <N>              Number of app_tick() cycles in screenshot mode (default: 400)\n"
        "  -h, --help               Show this help\n"
        "\nControls (interactive):\n"
        "  A-E or 1-5               Front-panel buttons A-E\n"
        "  Left / Right             Left rotary encoder (CCW / CW)\n"
        "  Up / Down or Wheel       Right rotary encoder (CW / CCW)\n"
        "  F12                      Save openmdp_screenshot.bmp\n"
        "  Q / ESC                  Quit\n",
        argv0);
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string screenshot_path;
    std::string config_file_path;
    std::string flash_log_file_path;
    std::string pairing_demo;
    AppView initial_view = AppView::Home;
    uint8_t initial_slot = 0;
    int edit_delta = 0;
    bool demo_seq = false;
    bool demo_limits = false;
    bool demo_lock = false;
    uint16_t tcp_port = 0;
    int scale_override = 0;
    int screenshot_ticks = 400;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        } else if (arg == "--screenshot" && i + 1 < argc) {
            screenshot_path = argv[++i];
        } else if (arg == "--config-file" && i + 1 < argc) {
            config_file_path = argv[++i];
        } else if (arg == "--flash-log-file" && i + 1 < argc) {
            flash_log_file_path = argv[++i];
        } else if (arg == "--view" && i + 1 < argc) {
            const std::string v = argv[++i];
            if (v == "focus") {
                initial_view = AppView::Focus;
            } else if (v == "home") {
                initial_view = AppView::Home;
            } else if (v == "tools") {
                initial_view = AppView::Tools;
            } else if (v == "pairing") {
                initial_view = AppView::Pairing;
            } else {
                std::fprintf(stderr,
                             "openmdp_sim: unknown --view '%s' (use home, focus, tools, or pairing)\n",
                             v.c_str());
                return 2;
            }
        } else if (arg == "--pairing-demo" && i + 1 < argc) {
            pairing_demo = argv[++i];
            if (pairing_demo != "idle" && pairing_demo != "scan" &&
                pairing_demo != "confirm" && pairing_demo != "done" &&
                pairing_demo != "swap") {
                std::fprintf(stderr,
                             "openmdp_sim: unknown --pairing-demo '%s' (use idle, scan, confirm, done, or swap)\n",
                             pairing_demo.c_str());
                return 2;
            }
        } else if (arg == "--slot" && i + 1 < argc) {
            const int s = std::atoi(argv[++i]);
            initial_slot = static_cast<uint8_t>(std::clamp(s, 0, static_cast<int>(radio::kNumSlots) - 1));
        } else if (arg == "--edit-delta" && i + 1 < argc) {
            edit_delta = std::clamp(std::atoi(argv[++i]), -100, 100);
        } else if (arg == "--demo-seq") {
            demo_seq = true;
        } else if (arg == "--demo-limits") {
            demo_limits = true;
        } else if (arg == "--demo-lock") {
            demo_lock = true;
        } else if (arg == "--tcp" && i + 1 < argc) {
            const int p = std::atoi(argv[++i]);
            if (p <= 0 || p > 65535) {
                std::fprintf(stderr, "openmdp_sim: invalid --tcp port '%s'\n", argv[i]);
                return 2;
            }
            tcp_port = static_cast<uint16_t>(p);
        } else if (arg == "--scale" && i + 1 < argc) {
            scale_override = std::atoi(argv[++i]);
        } else if (arg == "--ticks" && i + 1 < argc) {
            screenshot_ticks = std::max(1, std::atoi(argv[++i]));
        } else {
            std::fprintf(stderr, "openmdp_sim: unknown argument '%s'\n", arg.c_str());
            print_usage(argv[0]);
            return 2;
        }
    }

    SimContext ctx{};
    hal::Platform platform{&kSimOps, &ctx};
    sim::MockRadioSim mock_radio;
    sim::MockUsbSerial mock_usb;
    sim::MockConfigStore mock_config;
    sim::MockFlashLog mock_flash_log;
    if (!config_file_path.empty()) {
        mock_config.attach_file(config_file_path);
    }
    if (!flash_log_file_path.empty()) {
        mock_flash_log.attach_file(flash_log_file_path);
    }
    hal::RadioDriver radio_drv = mock_radio.radio_driver();
    hal::PairingSource pairing_src = mock_radio.pairing_source();
    hal::UsbSerial usb_drv = mock_usb.usb_serial();
    hal::ConfigStore cfg_store = mock_config.config_store();
    hal::SpiFlashLog flash_log = mock_flash_log.spi_flash_log();

    if (!screenshot_path.empty()) {
        ctx.headless = true;
        // Initialize SDL video cleanly (falls back to dummy if no display is present).
        if (SDL_Init(SDL_INIT_VIDEO) != 0) {
            SDL_setenv("SDL_VIDEODRIVER", "dummy", 1);
            SDL_Init(SDL_INIT_VIDEO);
        }

        app_init(platform, radio_drv, pairing_src, usb_drv, cfg_store, flash_log);
        app_set_focus_slot(initial_slot);
        // Warm up telemetry first so online slots show realistic live links and sparklines.
        if (demo_seq) {
            app_set_view(initial_view);
            // Bring modules online first, then load & start a 4-step ramp sequence on initial_slot.
            for (int t = 0; t < 120; ++t) {
                ctx.sim_millis += 20u;
                app_tick(platform);
            }
            auto& se = app_sequence_engine();
            (void)se.clear(initial_slot);
            (void)se.append_step(initial_slot, seq::Step{3300u, 1000u, 1200u, 1u, 0u, {}});
            (void)se.append_step(initial_slot, seq::Step{5000u, 1200u, 1200u, 1u, 0u, {}});
            (void)se.append_step(initial_slot, seq::Step{9000u, 1000u, 1200u, 1u, 0u, {}});
            (void)se.append_step(initial_slot, seq::Step{12000u, 800u, 1200u, 1u, 0u, {}});
            (void)se.set_repeat(initial_slot, 3u);
            (void)se.start(initial_slot, ctx.sim_millis, /*from_host=*/false);
            if (initial_view == AppView::Tools) {
                // Move Tools cursor down to row 5 (SEQUENCE) so it is highlighted in screenshots.
                ctx.pending_input.enc_left_delta = 5;
            }
        }
        for (int t = 0; t < screenshot_ticks; ++t) {
            ctx.sim_millis += 20u;
            app_tick(platform);
        }
        app_set_focus_slot(initial_slot);
        app_set_view(initial_view);
        ctx.sim_millis += 20u;
        app_tick(platform);

        if (initial_view == AppView::Pairing && !pairing_demo.empty() && pairing_demo != "idle") {
            auto press_btn = [&](hal::Button b, int ticks_after) {
                ctx.pending_input.pressed_mask |= hal::button_bit(b);
                for (int k = 0; k < ticks_after; ++k) {
                    ctx.sim_millis += 20u;
                    app_tick(platform);
                }
            };
            // P1 safety: all outputs must be OFF before entering guided pairing scan/swap.
            ctx.pending_input.long_pressed_mask |= hal::button_bit(hal::Button::D);
            for (int k = 0; k < 120; ++k) {
                ctx.sim_millis += 20u;
                app_tick(platform);
            }
            if (pairing_demo == "swap") {
                // Pin current slot (e.g. --slot 2 = CH3 P906) via Long B and move destination to a distinct slot
                ctx.pending_input.long_pressed_mask |= hal::button_bit(hal::Button::B);
                for (int k = 0; k < 5; ++k) {
                    ctx.sim_millis += 20u;
                    app_tick(platform);
                }
                ctx.pending_input.enc_left_delta =
                    (initial_slot == 0u) ? static_cast<int8_t>(2) : -static_cast<int8_t>(initial_slot);
                for (int k = 0; k < 5; ++k) {
                    ctx.sim_millis += 20u;
                    app_tick(platform);
                }
            } else if (pairing_demo == "scan") {
                // Start scanning with no responding candidate so Scanning screen is shown cleanly
                press_btn(hal::Button::C, 40);
            } else if (pairing_demo == "confirm" || pairing_demo == "done") {
                sim::MockPairCandidate cand{};
                cand.active = true;
                cand.uid[0] = 0x40; cand.uid[1] = 0xD5; cand.uid[2] = 0x90; cand.uid[3] = 0x06;
                cand.type = radio::ModuleType::P906;
                mock_radio.set_pair_candidate(cand);
                // Press C to scan -> discovers candidate -> enters Confirm
                press_btn(hal::Button::C, 20);
                if (pairing_demo == "done") {
                    // Press C to confirm -> sends 0x06 -> receives ACK -> saves flash -> enters Done
                    press_btn(hal::Button::C, 40);
                }
            }
        }

        if (demo_lock) {
            // Enable on-device Remote Lock via Tools row 7 (REMOTE LOCK)
            app_set_view(AppView::Tools);
            ctx.sim_millis += 20u;
            app_tick(platform);
            ctx.pending_input.enc_left_delta = 7;
            ctx.sim_millis += 20u;
            app_tick(platform);
            ctx.pending_input.pressed_mask |= hal::button_bit(hal::Button::C);
            ctx.sim_millis += 20u;
            app_tick(platform);
            if (initial_view != AppView::Tools) {
                app_set_view(initial_view);
                ctx.sim_millis += 20u;
                app_tick(platform);
            }
        }

        if (demo_limits) {
            // Open On-Device Soft-Limit Editor from Focus (Long-press B) and stage 12V / 2.0A / 25W
            app_set_focus_slot(initial_slot);
            app_set_view(AppView::Focus);
            ctx.sim_millis += 20u;
            app_tick(platform);
            ctx.pending_input.long_pressed_mask |= hal::button_bit(hal::Button::B);
            ctx.sim_millis += 20u;
            app_tick(platform);
            // Row 1 (Max V, med step 1.0V): step down from 30V to 12V (-18 detents)
            ctx.pending_input.enc_right_delta = -18;
            ctx.sim_millis += 20u;
            app_tick(platform);
            // Move to Row 2 (Max I, med step 0.5A): step down from 5.0A to 2.0A (-6 detents)
            ctx.pending_input.enc_left_delta = 1;
            ctx.sim_millis += 20u;
            app_tick(platform);
            ctx.pending_input.enc_right_delta = -6;
            ctx.sim_millis += 20u;
            app_tick(platform);
            // Move to Row 3 (Max W, med step 10W): step down from 90W to 30W (-6 detents)
            ctx.pending_input.enc_left_delta = 1;
            ctx.sim_millis += 20u;
            app_tick(platform);
            ctx.pending_input.enc_right_delta = -6;
            ctx.sim_millis += 20u;
            app_tick(platform);
            // Move cursor back to Row 1 (Max V) and apply (if initial_view != Focus, stay in editor!)
            ctx.pending_input.enc_left_delta = -2;
            ctx.sim_millis += 20u;
            app_tick(platform);
            if (initial_view == AppView::Focus) {
                // Apply limits and return to Focus so Focus LIM badge is visible
                ctx.pending_input.pressed_mask |= hal::button_bit(hal::Button::C);
                ctx.sim_millis += 20u;
                app_tick(platform);
                ctx.pending_input.pressed_mask |= hal::button_bit(hal::Button::A);
                ctx.sim_millis += 20u;
                app_tick(platform);
            }
        }

        if (edit_delta != 0) {
            add_clamped_delta(ctx.pending_input.enc_right_delta, edit_delta);
            ctx.sim_millis += 20u;
            app_tick(platform);
        }

        const int out_scale = (scale_override > 0) ? scale_override : kDefaultScreenshotScale;
        const bool ok = save_bmp(screenshot_path, ctx, out_scale);
        SDL_Quit();
        return ok ? 0 : 1;
    }

    if (tcp_port != 0u) {
        if (!mock_usb.start_tcp_server(tcp_port)) {
            return 1;
        }
        std::printf("openmdp_sim: listening for SCPI/NDJSON on 127.0.0.1:%u\n",
                    static_cast<unsigned>(tcp_port));
        std::fflush(stdout);
    }

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::fprintf(stderr, "openmdp_sim: SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    const int win_scale =
        std::clamp(scale_override > 0 ? scale_override : kDefaultWindowScale, 1, 4);
    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0");

    SDL_Window* window = SDL_CreateWindow(
        "OpenMDP Simulator",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        hal::kScreenW * win_scale,
        hal::kScreenH * win_scale,
        SDL_WINDOW_SHOWN);
    if (!window) {
        std::fprintf(stderr, "openmdp_sim: SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    SDL_Renderer* renderer =
        SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!renderer) {
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    }
    if (!renderer) {
        std::fprintf(stderr, "openmdp_sim: SDL_CreateRenderer failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    SDL_RenderSetLogicalSize(renderer, hal::kScreenW, hal::kScreenH);

    SDL_Texture* texture = SDL_CreateTexture(
        renderer,
        SDL_PIXELFORMAT_RGB565,
        SDL_TEXTUREACCESS_STREAMING,
        hal::kScreenW,
        hal::kScreenH);
    if (!texture) {
        std::fprintf(stderr, "openmdp_sim: SDL_CreateTexture failed: %s\n", SDL_GetError());
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    app_init(platform, radio_drv, pairing_src, usb_drv, cfg_store, flash_log);
    app_set_focus_slot(initial_slot);
    app_set_view(initial_view);

    while (!ctx.quit_requested) {
        process_sdl_events(ctx);
        mock_usb.poll_tcp();
        app_tick(platform);
        mock_usb.poll_tcp();

        if (ctx.fb_dirty) {
            SDL_UpdateTexture(texture, nullptr, ctx.fb.data(),
                              static_cast<int>(hal::kScreenW * sizeof(uint16_t)));
            const uint8_t mod =
                static_cast<uint8_t>((static_cast<uint32_t>(ctx.backlight_pct) * 255u) / 100u);
            SDL_SetTextureColorMod(texture, mod, mod, mod);
            ctx.fb_dirty = false;
        }

        SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
        SDL_RenderClear(renderer);
        SDL_RenderCopy(renderer, texture, nullptr, nullptr);
        SDL_RenderPresent(renderer);

        SDL_Delay(10);
    }

    SDL_DestroyTexture(texture);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
