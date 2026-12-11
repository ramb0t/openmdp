// SPDX-License-Identifier: MIT
// OpenMDP — Platform-independent Milestone 3 application lifecycle
// (confirmed RF control + persistent ping-pong flash config + USB SCPI/NDJSON + Home/Focus/Tools UI).

#include "app/app.hpp"

#include "app/canvas.hpp"
#include "app/sequence.hpp"
#include "app/ui_m0.hpp"
#include "config/config_store.hpp"
#include "config/telemetry_log.hpp"
#include "proto/proto_engine.hpp"
#include "radio/slot_manager.hpp"

namespace {

hal::UsbSerial g_usb;
hal::ConfigStore g_config_store;
radio::SlotManager g_slots;
config::ConfigManager g_config;
config::TelemetryLog g_telemetry_log;
seq::SequenceEngine g_seq;
proto::ProtoEngine g_proto;
ui::UiState g_ui;
ui::Canvas g_canvas;

[[nodiscard]] ui::DashboardViewData make_view_data(uint32_t now_ms) noexcept {
    return ui::DashboardViewData{
        .slots = &g_slots.slot(0),
        .cfg = &g_config,
        .seq = &g_seq,
        .now_ms = now_ms,
        .rf_ok = g_slots.rf_ok(),
        .usb_connected = g_usb.is_connected(),
        .wdt_armed = g_proto.is_watchdog_armed(),
        .wdt_tripped = g_proto.watchdog_tripped(),
        .rx_addr_found = g_slots.rx_addr_found(),
        .spi_flash_id = g_slots.spi_flash_id(),
    };
}

// Keep Si24R1 RF polling & USB CDC draining between LCD strips (~1-2 ms service cadence).
void service_io_between_strips(void* ctx) noexcept {
    auto* p = static_cast<hal::Platform*>(ctx);
    const uint32_t t = p->millis();
    g_slots.tick(t);
    g_seq.tick(t);
    g_proto.tick(t);
}

}  // namespace

void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing,
              hal::UsbSerial& usb, hal::ConfigStore& config_store, hal::SpiFlashLog& flash_log) {
    g_canvas = ui::Canvas{};
    g_usb = usb;
    g_config_store = config_store;

    // Milestone 2/3 enables confirmed RF control (read_only = false).
    // Note: pairing reads RX_ADDR.TXT from W25Q64 before TelemetryLog initializes.
    g_slots.init(pairing, p.uid_hash(), radio, /*read_only=*/false);

    // Load persisted OpenMDP config (0x0803C800 ping-pong A/B CRC32) and apply limits/trims/names.
    (void)g_config.load(g_config_store);
    g_config.apply_to(g_slots);

    // Initialize optional W25Q64 telemetry logger (verifies FAT BPB/MBR safety at runtime).
    (void)g_telemetry_log.init(flash_log);

    g_seq.init(g_slots);
    g_proto.init(g_usb, g_slots, p.uid_hash(), g_config, g_config_store);
    g_proto.attach_telemetry_log(&g_telemetry_log);
    g_proto.attach_sequence(g_seq);

    const uint32_t init_ms = p.millis();
    const auto data = make_view_data(init_ms);
    ui::ui_init(g_ui, p, data);
    g_slots.set_focused_slot(g_ui.focused_slot);
    ui::ui_render(g_ui, g_canvas, p, data, init_ms);
}

void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing,
              hal::UsbSerial& usb, hal::ConfigStore& config_store) {
    hal::SpiFlashLog null_log{};
    app_init(p, radio, pairing, usb, config_store, null_log);
}

void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing,
              hal::UsbSerial& usb) {
    hal::ConfigStore null_cfg{};
    app_init(p, radio, pairing, usb, null_cfg);
}

void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing) {
    hal::UsbSerial null_usb{};
    hal::ConfigStore null_cfg{};
    app_init(p, radio, pairing, null_usb, null_cfg);
}

void app_init(hal::Platform& p) {
    hal::RadioDriver null_radio{};
    hal::PairingSource null_pairing{};
    hal::UsbSerial null_usb{};
    hal::ConfigStore null_cfg{};
    app_init(p, null_radio, null_pairing, null_usb, null_cfg);
}

void app_tick(hal::Platform& p) {
    const uint32_t now_ms = p.millis();
    g_slots.tick(now_ms);
    g_telemetry_log.tick(now_ms, g_slots);
    g_seq.tick(now_ms);
    g_proto.tick(now_ms);

    // Safety (P1): if an emergency ALL-OFF / watchdog unpaused SlotManager while the Pairing UI
    // was actively holding the radio (Scanning/Confirm/Assigning), abort pairing immediately and
    // return to Home (leaving Idle/Done/Failed views reachable).
    const bool pairing_rf_active =
        g_ui.pairing.phase == ui::PairingPhase::Scanning ||
        g_ui.pairing.phase == ui::PairingPhase::Confirm ||
        g_ui.pairing.phase == ui::PairingPhase::Assigning;
    if (g_ui.view == AppView::Pairing && pairing_rf_active && !g_slots.paused()) {
        ui::pairing_ui_abort(g_ui.pairing, g_slots);
        g_ui.view = AppView::Home;
        g_ui.dirty = true;
    }

    const hal::InputEvents ev = p.poll_input();
    const auto data = make_view_data(now_ms);
    ui::ui_update(g_ui, p, ev, g_slots, g_config, g_config_store, data, now_ms, &g_seq);
    g_slots.set_focused_slot(g_ui.focused_slot);
    ui::ui_render(g_ui, g_canvas, p, data, p.millis(), &service_io_between_strips, &p);
}

const radio::SlotManager& app_slot_manager() noexcept {
    return g_slots;
}

const proto::ProtoEngine& app_proto_engine() noexcept {
    return g_proto;
}

const config::ConfigManager& app_config_manager() noexcept {
    return g_config;
}

const config::TelemetryLog& app_telemetry_log() noexcept {
    return g_telemetry_log;
}

seq::SequenceEngine& app_sequence_engine() noexcept {
    return g_seq;
}

void app_set_view(AppView view) noexcept {
    if (g_ui.view != view) {
        if (g_ui.view == AppView::Pairing) {
            ui::pairing_ui_abort(g_ui.pairing, g_slots);
        }
        g_ui.view = view;
        g_ui.draft.active = false;
        if (view == AppView::Pairing) {
            ui::pairing_ui_enter(g_ui.pairing, g_ui.uid_hash, g_ui.focused_slot, g_slots);
        }
        g_ui.dirty = true;
    }
}

void app_set_focus_slot(uint8_t slot_index) noexcept {
    if (slot_index < radio::kNumSlots) {
        g_ui.focused_slot = slot_index;
        g_ui.draft.active = false;
        g_slots.set_focused_slot(slot_index);
        g_ui.dirty = true;
    }
}
