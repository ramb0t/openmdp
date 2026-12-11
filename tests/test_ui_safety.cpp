// SPDX-License-Identifier: MIT
// OpenMDP — Front-panel UI safety regression tests:
// Defect #1 (no stale/default untouched-field overwrite), Live-edit overshoot,
// L1060 mode guard, external host-update draft invalidation, tracked-V + I apply,
// pending-ON cancellation on D / Group, Tools short-D ALL-OFF, On-Device Soft-Limit Editor,
// and Remote Lock / framebuffer rendering checks.

#include "app/canvas.hpp"
#include "app/sequence.hpp"
#include "app/ui_m0.hpp"
#include "config/config_store.hpp"
#include "hal/platform.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_radio.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace {

int g_ui_failures = 0;

void ui_check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_ui_failures;
    }
}

#define UICHECK(expr) ui_check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

struct TestPlatState {
    uint32_t now_ms = 0;
    uint32_t uid_hash = 0x12345678u;
    uint8_t backlight = 100u;
    uint8_t led_red = 0u;
    uint8_t led_blue = 0u;
    std::array<uint16_t, hal::kScreenW * hal::kScreenH> fb{};
    uint32_t blit_calls = 0;
};

constexpr hal::PlatformOps kTestPlatOps{
    .blit_strip = [](void* raw, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                     const uint16_t* px) {
        auto& st = *static_cast<TestPlatState*>(raw);
        ++st.blit_calls;
        if (!px || x >= hal::kScreenW || y >= hal::kScreenH) return;
        for (uint16_t dy = 0; dy < h && (y + dy) < hal::kScreenH; ++dy) {
            for (uint16_t dx = 0; dx < w && (x + dx) < hal::kScreenW; ++dx) {
                st.fb[static_cast<size_t>(y + dy) * hal::kScreenW + (x + dx)] =
                    px[static_cast<size_t>(dy) * w + dx];
            }
        }
    },
    .set_backlight = [](void* raw, uint8_t pct) {
        static_cast<TestPlatState*>(raw)->backlight = pct;
    },
    .poll_input = [](void*) { return hal::InputEvents{}; },
    .millis = [](void* raw) { return static_cast<TestPlatState*>(raw)->now_ms; },
    .set_led = [](void* raw, uint8_t r, uint8_t b) {
        auto& st = *static_cast<TestPlatState*>(raw);
        st.led_red = r;
        st.led_blue = b;
    },
    .beep = [](void*, uint16_t, uint16_t) {},
    .uid_hash = [](void* raw) { return static_cast<TestPlatState*>(raw)->uid_hash; },
    .platform_name = [](void*) { return "TEST"; },
};

struct UiHarness {
    TestPlatState pstate{};
    hal::Platform plat{&kTestPlatOps, &pstate};
    sim::MockRadioSim mock_radio{};
    sim::MockConfigStore mock_cfg{};
    hal::RadioDriver radio_drv{};
    hal::PairingSource pairing_src{};
    hal::ConfigStore cfg_store{};
    radio::SlotManager slots{};
    config::ConfigManager cfg{};
    seq::SequenceEngine seq{};
    ui::UiState st{};
    ui::Canvas canvas{};

    void init(bool bring_online = true) {
        radio_drv = mock_radio.radio_driver();
        pairing_src = mock_radio.pairing_source();
        cfg_store = mock_cfg.config_store();
        slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
        (void)cfg.load(cfg_store);
        cfg.apply_to(slots);
        seq.init(slots);
        const auto data = make_data();
        ui::ui_init(st, plat, data);
        if (bring_online) {
            step_rf(1500u);
        }
    }

    [[nodiscard]] ui::DashboardViewData make_data() const noexcept {
        return ui::DashboardViewData{
            .slots = &slots.slot(0),
            .cfg = &cfg,
            .seq = &seq,
            .now_ms = pstate.now_ms,
            .rf_ok = slots.rf_ok(),
            .usb_connected = true,
            .wdt_armed = false,
            .wdt_tripped = false,
            .rx_addr_found = slots.rx_addr_found(),
            .spi_flash_id = slots.spi_flash_id(),
        };
    }

    void step_rf(uint32_t ms) {
        const uint32_t end = pstate.now_ms + ms;
        while (pstate.now_ms < end) {
            pstate.now_ms += 10u;
            slots.tick(pstate.now_ms);
        }
    }

    void send_input(const hal::InputEvents& ev) {
        pstate.now_ms += 20u;
        slots.tick(pstate.now_ms);
        const auto data = make_data();
        ui::ui_update(st, plat, ev, slots, cfg, cfg_store, data, pstate.now_ms, &seq);
        slots.set_focused_slot(st.focused_slot);
    }

    void press(hal::Button b) {
        hal::InputEvents ev{};
        ev.pressed_mask = hal::button_bit(b);
        send_input(ev);
    }

    void long_press(hal::Button b) {
        hal::InputEvents ev{};
        ev.long_pressed_mask = hal::button_bit(b);
        send_input(ev);
    }

    void turn_left(int8_t d) {
        hal::InputEvents ev{};
        ev.enc_left_delta = d;
        send_input(ev);
    }

    void turn_right(int8_t d) {
        hal::InputEvents ev{};
        ev.enc_right_delta = d;
        send_input(ev);
    }

    [[nodiscard]] std::string_view toast() const noexcept {
        return std::string_view(st.toast_text, st.toast_len);
    }
};

// -----------------------------------------------------------------------------
// 1. Defect #1 Case A: Host changes V (12 V -> 3.3 V) while panel edits I;
//    applying current edit MUST preserve 3.3 V and apply ONLY current!
// -----------------------------------------------------------------------------
void test_defect1_untouched_voltage_preserved() {
    UiHarness h;
    h.init(true);

    // Default bench CH2 (slot 1, P905) starts at 12.000 V / 1.250 A.
    UICHECK(h.slots.slot(1u).link == radio::LinkStatus::Online);
    UICHECK(h.slots.slot(1u).set_mv == 12000u);
    UICHECK(h.slots.slot(1u).set_ma == 1250u);

    // Navigate to CH2 and enter Focus
    h.st.focused_slot = 1u;
    h.slots.set_focused_slot(1u);
    h.press(hal::Button::C);
    UICHECK(h.st.view == AppView::Focus);

    // Press C to arm Confirm draft, select Current field (L-ENC CW), dial -1 (-0.100 A -> 1.150 A)
    h.press(hal::Button::C);
    UICHECK(h.st.draft.active);
    UICHECK(h.st.draft.touched_mask == 0u);
    h.turn_left(+1);
    UICHECK(h.st.draft.field_idx == 1u);
    h.turn_right(-1);
    UICHECK(h.st.draft.ma == 1150u);
    UICHECK(h.st.draft.touched_mask == ui::kDraftI);

    // Concurrently, host lowers CH2 voltage from 12.000 V to 3.300 V and module confirms!
    radio::SetRequest host_req{};
    host_req.has_v = true;
    host_req.v_mv = 3300u;
    UICHECK(h.slots.request_set(1u, host_req, /*from_host=*/true) == radio::ControlError::None);
    h.step_rf(800u);
    UICHECK(h.mock_radio.module(1u).set_mv == 3300u);
    UICHECK(h.slots.slot(1u).set_mv == 3300u);

    // Panel user presses C to APPLY their current edit (1.150 A)
    h.press(hal::Button::C);
    h.step_rf(800u);

    // CRITICAL ASSERTION: Host's 3.300 V MUST be preserved; ONLY current updated to 1.150 A!
    UICHECK(!h.st.draft.active);
    UICHECK(h.mock_radio.module(1u).set_mv == 3300u);
    UICHECK(h.mock_radio.module(1u).set_ma == 1150u);
    UICHECK(h.slots.slot(1u).set_mv == 3300u);
    UICHECK(h.slots.slot(1u).set_ma == 1150u);
}

// -----------------------------------------------------------------------------
// 2. Defect #1 Case B: Offline / No-echo boot MUST NOT invent 5 V / 1 A defaults
// -----------------------------------------------------------------------------
void test_defect1_no_invented_defaults_offline() {
    UiHarness h;
    // Set CH3 (slot 2, P906) offline at boot with real module setpoint 3.300 V / 0.500 A
    h.mock_radio.module(2u).set_mv = 3300u;
    h.mock_radio.module(2u).set_ma = 500u;
    h.mock_radio.set_slot_online(2u, false);
    h.init(/*bring_online=*/false);

    h.st.focused_slot = 2u;
    h.st.view = AppView::Focus;
    UICHECK(h.slots.slot(2u).link == radio::LinkStatus::Offline);

    // Turning R-ENC -1 on offline slot MUST be refused and NEVER seed 5000 mV / 1000 mA!
    h.turn_right(-1);
    UICHECK(!h.st.draft.active);
    UICHECK(h.st.draft.touched_mask == 0u);
    UICHECK(h.toast() == "CHANNEL OFFLINE");

    // Pressing C on offline slot MUST also refuse draft arming
    h.press(hal::Button::C);
    UICHECK(!h.st.draft.active);

    // Now CH3 comes online and reports real echo 3.300 V / 0.500 A
    h.mock_radio.set_slot_online(2u, true);
    h.step_rf(1500u);
    UICHECK(h.slots.slot(2u).link == radio::LinkStatus::Online);
    UICHECK(h.slots.slot(2u).set_mv == 3300u);
    UICHECK(h.slots.slot(2u).set_ma == 500u);

    // One detent down on V (0.1 V step) -> 3.200 V; current stays 0.500 A!
    h.turn_right(-1);
    UICHECK(h.st.draft.active);
    UICHECK(h.st.draft.mv == 3200u);
    UICHECK(h.st.draft.touched_mask == ui::kDraftV);
    h.press(hal::Button::C);
    h.step_rf(800u);
    UICHECK(h.mock_radio.module(2u).set_mv == 3200u);
    UICHECK(h.mock_radio.module(2u).set_ma == 500u);
}

// -----------------------------------------------------------------------------
// 3. External conflict: Host changes the SAME field user is editing -> cancel draft!
// -----------------------------------------------------------------------------
void test_host_conflict_cancels_stale_draft() {
    UiHarness h;
    h.init(true);

    h.st.focused_slot = 1u;
    h.slots.set_focused_slot(1u);
    h.st.view = AppView::Focus;

    // User stages V: 12.00 V -> 12.10 V
    h.turn_right(+1);
    UICHECK(h.st.draft.active && h.st.draft.mv == 12100u);

    // Host drops CH2 voltage to 3.000 V
    radio::SetRequest host_req{};
    host_req.has_v = true;
    host_req.v_mv = 3000u;
    UICHECK(h.slots.request_set(1u, host_req, /*from_host=*/true) == radio::ControlError::None);
    h.step_rf(800u);
    UICHECK(h.slots.slot(1u).set_mv == 3000u);

    // User presses C trying to apply stale 12.10 V -> sync cancels draft BEFORE apply!
    h.press(hal::Button::C);
    h.step_rf(800u);
    UICHECK(h.mock_radio.module(1u).set_mv == 3000u);
    UICHECK(h.slots.slot(1u).set_mv == 3000u);
}

// -----------------------------------------------------------------------------
// 4. Live-edit rapid reversal: 5 V -> 4 V -> 5 V (must NOT overshoot to 6 V!)
// -----------------------------------------------------------------------------
void test_live_edit_no_overshoot() {
    UiHarness h;
    h.init(true);

    // CH1 (slot 0, P905) starts at 5.000 V
    UICHECK(h.slots.slot(0u).set_mv == 5000u);
    h.st.focused_slot = 0u;
    h.slots.set_focused_slot(0u);
    h.st.view = AppView::Focus;
    h.st.live_edit_mode = true;
    h.cfg.config_mut().live_edit_mode = true;
    h.st.draft.field_idx = 0u;
    h.st.draft.step_idx = 2u;  // 1.0 V coarse step

    // Detent down (-1): 5.000 V -> 4.000 V (pending, echo still 5000 mV!)
    h.turn_right(-1);
    UICHECK(h.slots.slot(0u).desired_mv == 4000u);
    UICHECK(h.slots.slot(0u).set_mv == 5000u);

    // Next tick BEFORE echo arrives: detent up (+1) -> MUST target 5000 mV, NOT 6000 mV!
    h.turn_right(+1);
    UICHECK(h.slots.slot(0u).desired_mv == 5000u);

    h.step_rf(1000u);
    UICHECK(h.mock_radio.module(0u).set_mv == 5000u);
    UICHECK(h.slots.slot(0u).set_mv == 5000u);
}

// -----------------------------------------------------------------------------
// 5. L1060 Mode Guard: refuse mode change while ON, never live-apply mode change,
//    and cancel draft if host switches mode underneath!
// -----------------------------------------------------------------------------
void test_l1060_mode_safety() {
    UiHarness h;
    h.init(true);

    // CH4 (slot 3, L1060) starts ON in CR mode
    UICHECK(h.slots.slot(3u).type == radio::ModuleType::L1060);
    UICHECK(h.slots.slot(3u).output_on);
    UICHECK(h.slots.slot(3u).load_mode == radio::LoadMode::CR);

    h.st.focused_slot = 3u;
    h.slots.set_focused_slot(3u);
    h.st.view = AppView::Focus;
    h.st.live_edit_mode = true;
    h.cfg.config_mut().live_edit_mode = true;
    h.st.draft.field_idx = 0u;

    // Attempting mode detent while L1060 is ON MUST be refused!
    h.turn_right(+1);
    UICHECK(!h.st.draft.active);
    UICHECK(h.toast() == "TURN OFF FOR MODE");
    h.step_rf(500u);
    UICHECK(h.mock_radio.module(3u).load_mode == radio::LoadMode::CR);

    // Turn L1060 OFF
    h.press(hal::Button::D);
    h.step_rf(800u);
    UICHECK(!h.slots.slot(3u).output_on);

    // Even in LIVE edit mode, mode detent MUST stage Confirm draft (NOT apply immediately!)
    h.turn_right(+1);  // CR -> CP
    UICHECK(h.st.draft.active);
    UICHECK(h.st.draft.mode == radio::LoadMode::CP);
    UICHECK(h.st.draft.touched_mask == ui::kDraftMode);
    UICHECK(h.mock_radio.module(3u).load_mode == radio::LoadMode::CR);

    // Explicit C press confirms & applies CP mode
    h.press(hal::Button::C);
    h.step_rf(800u);
    UICHECK(!h.st.draft.active);
    UICHECK(h.mock_radio.module(3u).load_mode == radio::LoadMode::CP);

    // Host mode change underneath Confirm setpoint draft cancels draft without reverting mode
    h.st.live_edit_mode = false;
    h.cfg.config_mut().live_edit_mode = false;
    h.turn_left(+1);  // field_idx = 1 (active setpoint)
    h.turn_right(+1);
    UICHECK(h.st.draft.active);

    radio::SetRequest host_mode{};
    host_mode.has_mode = true;
    host_mode.mode = radio::LoadMode::CC;
    UICHECK(h.slots.request_set(3u, host_mode, /*from_host=*/true) == radio::ControlError::None);
    h.step_rf(800u);
    UICHECK(h.slots.slot(3u).load_mode == radio::LoadMode::CC);

    h.press(hal::Button::C);
    h.step_rf(800u);
    UICHECK(h.mock_radio.module(3u).load_mode == radio::LoadMode::CC);
}

// -----------------------------------------------------------------------------
// 6. Tracked-Voltage Apply: editing V then switching cursor to I preserves BOTH!
// -----------------------------------------------------------------------------
void test_tracked_voltage_preserves_current_edit() {
    UiHarness h;
    h.init(true);

    h.cfg.config_mut().group.member_mask = 0x03u;  // CH1 + CH2
    h.cfg.config_mut().group.track_voltage = true;

    h.st.focused_slot = 0u;
    h.slots.set_focused_slot(0u);
    h.st.view = AppView::Focus;
    h.st.draft.step_idx = 2u;  // 1.0 V / 1.0 A

    // Edit V on CH1: 5.00 V -> 6.00 V, then move cursor to I and edit I: 2.00 A -> 3.00 A
    h.turn_left(-1);
    h.turn_right(+1);
    UICHECK(h.st.draft.mv == 6000u);
    h.turn_left(+1);
    h.turn_right(+1);
    UICHECK(h.st.draft.ma == 3000u);
    UICHECK(h.st.draft.touched_mask == (ui::kDraftV | ui::kDraftI));

    // Press C while cursor is on I -> BOTH tracked V (CH1 & CH2 = 6 V) AND CH1 I (3 A) apply!
    h.press(hal::Button::C);
    h.step_rf(1200u);
    UICHECK(h.mock_radio.module(0u).set_mv == 6000u);
    UICHECK(h.mock_radio.module(1u).set_mv == 6000u);
    UICHECK(h.mock_radio.module(0u).set_ma == 3000u);
}

// -----------------------------------------------------------------------------
// 7. Pending-ON cancel on D & Tools Group toggle + Tools short-D ALL-OFF
// -----------------------------------------------------------------------------
void test_pending_on_cancel_and_tools_short_d() {
    UiHarness h;
    h.init(true);

    // CH3 (slot 2, P906) starts OFF
    UICHECK(!h.slots.slot(2u).output_on);
    h.st.focused_slot = 2u;
    h.slots.set_focused_slot(2u);
    h.st.view = AppView::Home;

    // First D queues pending ON
    h.press(hal::Button::D);
    UICHECK((h.slots.slot(2u).desired_dirty_mask & radio::kDesiredOutput) != 0u);
    UICHECK(h.slots.slot(2u).desired_on);
    UICHECK(!h.slots.slot(2u).output_on);

    // Second D BEFORE echo arrives MUST cancel pending ON (queue OFF)!
    h.press(hal::Button::D);
    UICHECK(!h.slots.slot(2u).desired_on);
    h.step_rf(800u);
    UICHECK(!h.mock_radio.module(2u).output_on);

    // Tools short-D MUST fire ALL OFF (matching the red D:ALL OFF pill!)
    UICHECK(h.slots.slot(0u).output_on && h.slots.slot(1u).output_on);
    h.st.view = AppView::Tools;
    h.press(hal::Button::D);
    UICHECK(h.toast() == "ALL OUTPUTS OFF");
    h.step_rf(1200u);
    UICHECK(!h.mock_radio.module(0u).output_on);
    UICHECK(!h.mock_radio.module(1u).output_on);
    UICHECK(!h.mock_radio.module(3u).output_on);
}

// -----------------------------------------------------------------------------
// 8. On-Device Soft-Limit Editor (Defect #4) + Focus Soft-Limit Clamping
// -----------------------------------------------------------------------------
void test_on_device_soft_limit_editor() {
    UiHarness h;
    h.init(true);

    // Open Soft-Limit Editor from Tools row 6
    h.st.view = AppView::Tools;
    h.turn_left(6);
    UICHECK(h.st.tools_cursor == 6u);
    h.press(hal::Button::C);
    UICHECK(h.st.limit_editor.open);
    UICHECK(h.st.limit_editor.slot_idx == 0u);
    UICHECK(h.st.limit_editor.row == 1u);  // Max V

    // CH1 (P905, hard 30V/5A/90W): med step V=1V, I=0.5A, W=10W
    // Dial Max V down by 25 detents -> 5.00 V (5000 mV)
    h.turn_right(-25);
    UICHECK(h.st.limit_editor.max_mv == 5000u);

    // Dialing far CCW must clamp to floor and NEVER wrap to 0 (unlimited)!
    h.turn_right(-50);
    UICHECK(h.st.limit_editor.max_mv == 1000u);
    h.turn_right(+4);
    UICHECK(h.st.limit_editor.max_mv == 5000u);

    // Move to Max I (row 2): dial down 7 detents from 5.0A by 0.5A -> 1.500 A
    h.turn_left(+1);
    UICHECK(h.st.limit_editor.row == 2u);
    h.turn_right(-7);
    UICHECK(h.st.limit_editor.max_ma == 1500u);

    // Move to Max W (row 3): dial down 7 detents from 90W by 10W -> 20.0 W
    h.turn_left(+1);
    UICHECK(h.st.limit_editor.row == 3u);
    h.turn_right(-7);
    UICHECK(h.st.limit_editor.max_mw == 20000u);

    // Apply with C
    h.press(hal::Button::C);
    UICHECK(h.slots.slot(0u).soft_max_mv == 5000u);
    UICHECK(h.slots.slot(0u).soft_max_ma == 1500u);
    UICHECK(h.slots.slot(0u).soft_max_mw == 20000u);
    UICHECK(!h.st.limit_editor.dirty);

    // Exit back to Tools, jump to Focus on CH1, verify Focus draft stops at 5.00 V soft limit!
    h.press(hal::Button::A);
    UICHECK(!h.st.limit_editor.open);
    h.st.view = AppView::Focus;
    h.st.focused_slot = 0u;
    h.st.draft.field_idx = 0u;
    h.st.draft.step_idx = 2u;  // 1.0 V
    h.turn_right(+2);
    UICHECK(h.st.draft.mv == 5000u);
    UICHECK(h.toast() == "AT SOFT LIMIT");
    h.press(hal::Button::A);  // cancel draft

    // Open Soft-Limit Editor directly from Focus via Long-Press B, raise Max V to 12 V, then clear all!
    h.long_press(hal::Button::B);
    UICHECK(h.st.limit_editor.open);
    UICHECK(h.st.limit_editor.max_mv == 5000u);
    h.turn_right(+7);  // raise 5V -> 12V (allowed ONLY on-device!)
    UICHECK(h.st.limit_editor.max_mv == 12000u);
    h.press(hal::Button::C);
    UICHECK(h.slots.slot(0u).soft_max_mv == 12000u);

    // Row 4: CLEAR ALL LIMITS TO HARD requires explicit two-press confirmation
    h.turn_left(+3);
    UICHECK(h.st.limit_editor.row == 4u);
    h.press(hal::Button::C);
    UICHECK(h.st.limit_editor.clear_armed);
    UICHECK(h.slots.slot(0u).soft_max_mv == 12000u);  // First press does NOT clear!
    h.press(hal::Button::C);
    UICHECK(!h.st.limit_editor.clear_armed);
    UICHECK(h.slots.slot(0u).soft_max_mv == 0u);
    UICHECK(h.slots.slot(0u).soft_max_ma == 0u);
    UICHECK(h.slots.slot(0u).soft_max_mw == 0u);
}

// -----------------------------------------------------------------------------
// 8b. Soft-Limit Editor touched_mask & live-refresh regression test:
//     Open soft-limit editor -> host tightens current limit -> user edits ONLY
//     voltage limit and applies -> tightened current limit MUST be preserved!
// -----------------------------------------------------------------------------
void test_soft_limit_editor_preserves_host_tightened_untouched_limit() {
    UiHarness h;
    h.init(true);

    // CH1 (slot 0, P905) starts with all soft limits at HARD (0).
    UICHECK(h.slots.slot(0u).soft_max_mv == 0u);
    UICHECK(h.slots.slot(0u).soft_max_ma == 0u);
    UICHECK(h.slots.slot(0u).soft_max_mw == 0u);

    // Open Soft-Limit Editor on CH1 via Focus long-press B.
    h.st.focused_slot = 0u;
    h.st.view = AppView::Focus;
    h.long_press(hal::Button::B);
    UICHECK(h.st.limit_editor.open);
    UICHECK(h.st.limit_editor.slot_idx == 0u);
    UICHECK(h.st.limit_editor.row == 1u);  // Max V
    UICHECK(h.st.limit_editor.touched_mask == 0u);
    UICHECK(h.st.limit_editor.max_ma == 0u);

    // Concurrently, host tightens CH1 current limit to 1.200 A (1200 mA).
    UICHECK(h.slots.set_soft_limit_ma(0u, 1200u, /*from_host=*/true) == radio::ControlError::None);
    UICHECK(h.slots.slot(0u).soft_max_ma == 1200u);

    // Pressing C with NO edits must NOT remove the host-tightened current limit,
    // and untouched Max I must live-refresh on screen to 1200 mA!
    h.press(hal::Button::C);
    UICHECK(h.slots.slot(0u).soft_max_ma == 1200u);
    UICHECK(h.st.limit_editor.max_ma == 1200u);
    UICHECK(h.toast() == "NO LIMIT CHANGES");

    // User edits ONLY Max V (30 V -> 5 V = -25 detents at 1 V medium step).
    h.turn_right(-25);
    UICHECK(h.st.limit_editor.max_mv == 5000u);
    UICHECK(h.st.limit_editor.touched_mask == ui::kLimV);

    // Host also tightens Max W to 15.0 W while Max V is staged!
    UICHECK(h.slots.set_soft_limit_mw(0u, 15000u, /*from_host=*/true) == radio::ControlError::None);

    // User presses C to apply ONLY their voltage limit edit -> BOTH host limits preserved!
    h.press(hal::Button::C);
    UICHECK(h.slots.slot(0u).soft_max_mv == 5000u);
    UICHECK(h.slots.slot(0u).soft_max_ma == 1200u);
    UICHECK(h.slots.slot(0u).soft_max_mw == 15000u);
    UICHECK(h.st.limit_editor.max_mv == 5000u);
    UICHECK(h.st.limit_editor.max_ma == 1200u);
    UICHECK(h.st.limit_editor.max_mw == 15000u);
    UICHECK(h.st.limit_editor.touched_mask == 0u);
    UICHECK(!h.st.limit_editor.dirty);
}

// -----------------------------------------------------------------------------
// 8c. Pending (not-yet-echoed) host setpoint update cancels stale Confirm draft,
//     and L1060 staged mode is never live-applied on field-1 setpoint detent.
// -----------------------------------------------------------------------------
void test_pending_host_conflict_and_l1060_staged_mode_gate() {
    UiHarness h;
    h.init(true);

    // Case 1: Host queues 3.0 V on CH2 without stepping RF yet (still pending, not echoed).
    h.st.focused_slot = 1u;
    h.slots.set_focused_slot(1u);
    h.st.view = AppView::Focus;
    h.turn_right(+1);  // Stage 12.1 V
    UICHECK(h.st.draft.active && h.st.draft.mv == 12100u);

    radio::SetRequest host_req{};
    host_req.has_v = true;
    host_req.v_mv = 3000u;
    UICHECK(h.slots.request_set(1u, host_req, /*from_host=*/true) == radio::ControlError::None);
    // Do NOT step RF: set_mv is still 12000, desired_mv is 3000!
    UICHECK(h.slots.slot(1u).set_mv == 12000u);
    UICHECK(h.slots.slot(1u).desired_mv == 3000u);

    // Pressing C must detect the pending host change and cancel the stale draft!
    h.press(hal::Button::C);
    UICHECK(!h.st.draft.active);
    h.step_rf(800u);
    UICHECK(h.mock_radio.module(1u).set_mv == 3000u);

    // Case 2: L1060 in LIVE mode — stage mode change on field 0, move L-ENC to field 1,
    // turn R-ENC: must NOT live-apply the staged mode change without explicit C!
    h.st.focused_slot = 3u;
    h.slots.set_focused_slot(3u);
    h.st.view = AppView::Focus;
    h.press(hal::Button::D);  // Turn CH4 L1060 OFF
    h.step_rf(800u);
    UICHECK(!h.slots.slot(3u).output_on);
    UICHECK(h.slots.slot(3u).load_mode == radio::LoadMode::CR);

    h.st.live_edit_mode = true;
    h.cfg.config_mut().live_edit_mode = true;
    h.st.draft.field_idx = 0u;
    h.turn_right(+1);  // Stage CR -> CP
    UICHECK(h.st.draft.active && (h.st.draft.touched_mask & ui::kDraftMode) != 0u);
    h.turn_left(+1);   // Move to field 1 (setpoint)
    h.turn_right(+1);  // Adjust setpoint while mode change is staged
    // Mode must STILL not have been sent to the module!
    UICHECK(h.st.draft.active);
    UICHECK(h.mock_radio.module(3u).load_mode == radio::LoadMode::CR);
    h.press(hal::Button::C);
    h.step_rf(800u);
    UICHECK(h.mock_radio.module(3u).load_mode == radio::LoadMode::CP);
}

// -----------------------------------------------------------------------------
// 9. Remote Lock toggle (Tools row 7) + Non-blank strip rendering verification
// -----------------------------------------------------------------------------
void test_remote_lock_and_rendering() {
    UiHarness h;
    h.init(true);

    // Toggle Remote Lock ON via Tools row 7
    h.st.view = AppView::Tools;
    h.turn_left(7);
    UICHECK(h.st.tools_cursor == 7u);
    UICHECK(!h.st.remote_locked);
    h.press(hal::Button::C);
    UICHECK(h.st.remote_locked);

    auto render_and_check_nonblank = [&]() {
        h.pstate.fb.fill(0u);
        h.pstate.blit_calls = 0u;
        h.st.dirty = true;
        const auto data = h.make_data();
        ui::ui_render(h.st, h.canvas, h.plat, data, h.pstate.now_ms);
        UICHECK(h.pstate.blit_calls == hal::kNumStrips);
        uint16_t first = h.pstate.fb[0];
        uint32_t diff_pixels = 0u;
        for (uint16_t px : h.pstate.fb) {
            if (px != first) ++diff_pixels;
        }
        UICHECK(diff_pixels > 5000u);
    };

    // Render Tools (with LOC badge), Home (with LOC badge), Focus (with LIM badge), and Soft-Limit Editor
    render_and_check_nonblank();

    h.st.view = AppView::Home;
    render_and_check_nonblank();

    UICHECK(h.slots.set_soft_limits(0u, 5000u, 1000u, 10000u) == radio::ControlError::None);
    h.st.view = AppView::Focus;
    render_and_check_nonblank();

    h.long_press(hal::Button::B);
    UICHECK(h.st.limit_editor.open);
    render_and_check_nonblank();

    // Toggle Remote Lock back OFF
    h.press(hal::Button::A);
    h.st.view = AppView::Tools;
    h.st.tools_cursor = 7u;
    h.press(hal::Button::C);
    UICHECK(!h.st.remote_locked);
}

// -----------------------------------------------------------------------------
// 10. RF-down ALL-OFF reports error toast instead of falsely claiming outputs OFF
// -----------------------------------------------------------------------------
void test_rf_down_all_off_toast() {
    UiHarness h;
    h.mock_radio.set_probe_ok(false);
    h.init(/*bring_online=*/false);
    UICHECK(!h.slots.rf_ok());

    h.long_press(hal::Button::D);
    UICHECK(h.toast() == "RF DOWN - CANNOT OFF");
    UICHECK(h.st.toast_is_error);
}

}  // namespace

int run_ui_safety_tests() {
    g_ui_failures = 0;
    test_defect1_untouched_voltage_preserved();
    test_defect1_no_invented_defaults_offline();
    test_host_conflict_cancels_stale_draft();
    test_live_edit_no_overshoot();
    test_l1060_mode_safety();
    test_tracked_voltage_preserves_current_edit();
    test_pending_on_cancel_and_tools_short_d();
    test_on_device_soft_limit_editor();
    test_soft_limit_editor_preserves_host_tightened_untouched_limit();
    test_pending_host_conflict_and_l1060_staged_mode_gate();
    test_remote_lock_and_rendering();
    test_rf_down_all_off_toast();
    return g_ui_failures;
}
