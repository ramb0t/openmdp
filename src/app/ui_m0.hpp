// SPDX-License-Identifier: MIT
// OpenMDP — Milestone 3 dark-theme interactive bench dashboard
// (Home 2x2/2x3 Grid + Focus 3x Readout/Edit/Sparkline + Tools/Presets/Groups/Flash Save).

#pragma once

#include <cstdint>

#include "app/app.hpp"
#include "app/canvas.hpp"
#include "app/pairing_ui.hpp"
#include "app/sequence.hpp"
#include "config/config_store.hpp"
#include "hal/config_hal.hpp"
#include "hal/platform.hpp"
#include "radio/slot_manager.hpp"
#include "radio/slot_state.hpp"

namespace ui {

enum class SparkMode : uint8_t {
    Both = 0,      // Voltage + Current traces
    VoltOnly = 1,  // Voltage trace only
    CurrOnly = 2,  // Current trace only
};

struct DashboardViewData {
    const radio::SlotState* slots = nullptr;  // Array of radio::kNumSlots (6)
    const config::ConfigManager* cfg = nullptr;
    const seq::SequenceEngine* seq = nullptr;
    uint32_t now_ms = 0;
    bool rf_ok = false;
    bool usb_connected = false;
    bool wdt_armed = false;
    bool wdt_tripped = false;
    bool rx_addr_found = false;
    uint32_t spi_flash_id = 0;
};

// Per-field dirty bitmasks for DraftEdit::touched_mask (Defect #1: send ONLY edited fields).
inline constexpr uint8_t kDraftV    = 1u << 0;
inline constexpr uint8_t kDraftI    = 1u << 1;
inline constexpr uint8_t kDraftR    = 1u << 2;
inline constexpr uint8_t kDraftP    = 1u << 3;
inline constexpr uint8_t kDraftMode = 1u << 4;

struct DraftEdit {
    uint8_t field_idx = 0;       // PSU: 0=V, 1=I; L1060: 0=Mode, 1=Active setpoint
    uint8_t step_idx = 1;        // 0=fine, 1=medium (default), 2=coarse
    bool active = false;         // True while user has staged unapplied edits (Confirm mode)
    uint8_t touched_mask = 0;    // Bitmask of kDraft* fields actually modified by user
    uint8_t seed_slot = 0;       // Slot index when draft was seeded
    uint8_t seed_echo_mask = 0;  // Echo validity mask when draft was seeded

    uint16_t mv = 0;
    uint16_t ma = 0;
    uint32_t r_mohm = 0;
    uint32_t p_mw = 0;
    radio::LoadMode mode = radio::LoadMode::CC;

    // Seeded live-echo snapshot used to detect external (host/preset/WDT) setpoint updates.
    uint16_t seed_mv = 0;
    uint16_t seed_ma = 0;
    uint32_t seed_r_mohm = 0;
    uint32_t seed_p_mw = 0;
    radio::LoadMode seed_mode = radio::LoadMode::CC;
};

// Per-field dirty bitmasks for LimitEditorState::touched_mask (write ONLY edited limits).
inline constexpr uint8_t kLimV = 1u << 0;
inline constexpr uint8_t kLimI = 1u << 1;
inline constexpr uint8_t kLimW = 1u << 2;

// On-device Soft-Limit Editor modal state (only the physical panel can raise/clear soft limits).
struct LimitEditorState {
    static constexpr uint8_t kRowCount = 5u;  // 0=Channel, 1=Max V, 2=Max I, 3=Max W, 4=Clear All
    bool open = false;
    AppView return_view = AppView::Tools;
    uint8_t slot_idx = 0;
    uint8_t row = 1;           // Default selection on Max V
    uint8_t step_idx = 1;      // 0=fine, 1=medium, 2=coarse
    uint8_t touched_mask = 0;  // Bitmask of kLim* fields actually modified by user
    uint16_t max_mv = 0;       // 0 = module hard rating
    uint16_t max_ma = 0;       // 0 = module hard rating
    uint32_t max_mw = 0;       // 0 = module hard rating
    bool clear_armed = false;  // Two-press confirmation guard on Row 4 (Clear All)
    bool dirty = false;
};

struct SparkRangeCache {
    uint32_t raw_v_min = 0;
    uint32_t raw_v_max = 1000;
    uint32_t raw_i_min = 0;
    uint32_t raw_i_max = 1000;
    uint32_t v_min = 0;
    uint32_t v_max = 1000;
    uint32_t i_min = 0;
    uint32_t i_max = 1000;
    bool valid = false;
};

using RenderYieldFn = void (*)(void* ctx) noexcept;

struct UiState {
    static constexpr uint8_t kToolsItemCount = 12u;  // 4 presets + group + seq + soft limits + remote lock + edit + buzzer + save + pairing
    static constexpr uint8_t kToolsVisibleRows = 10u;

    AppView view = AppView::Home;
    SparkMode spark_mode = SparkMode::Both;
    uint8_t focused_slot = 0;       // 0..5
    uint8_t tools_cursor = 0;       // 0..11
    uint8_t tools_scroll = 0;       // Scroll window top row (0..2)
    uint8_t tools_seq_slot = 0;     // 0..5 target channel for Tools Sequence row
    uint8_t backlight_pct = 100;    // 25, 50, 75, 100
    bool buzzer_enabled = true;
    bool live_edit_mode = false;
    bool show_diag = false;         // Home view bottom link diagnostics panel
    bool remote_locked = false;     // On-device USB Remote Lock mirror (LOC badge)

    DraftEdit draft{};
    LimitEditorState limit_editor{};
    SparkRangeCache spark_cache{};
    PairingUiState pairing{};

    // Brief status / error toast banner (auto-dismisses after ~2.2 s)
    char toast_text[28]{};
    uint8_t toast_len = 0;
    bool toast_is_error = false;
    uint32_t toast_expire_ms = 0;

    uint32_t uid_hash = 0;
    const char* platform_name = "UNKNOWN";

    uint32_t uptime_sec = 0;
    uint32_t last_render_ms = 0;
    uint32_t last_rx_total = 0;
    uint32_t last_seq_rev = 0;
    uint8_t last_online_mask = 0;
    uint8_t last_paired_mask = 0;
    uint8_t last_trip_mask = 0;
    uint8_t last_mismatch_mask = 0;
    bool last_usb_connected = false;
    bool last_wdt_armed = false;
    bool last_wdt_tripped = false;
    bool last_remote_locked = false;
    radio::ConfirmState last_confirm[radio::kNumSlots]{};
    uint16_t frames_in_sec = 0;
    uint16_t display_fps = 1;
    bool dirty = true;
};

// Initialize UI state from platform, persisted config, and initial telemetry snapshot.
void ui_init(UiState& st, const hal::Platform& p, const DashboardViewData& data) noexcept;

// Process input events, RF control, Tools/Presets/Groups/Sequence/Flash Save, and LED feedback.
void ui_update(UiState& st, const hal::Platform& p, const hal::InputEvents& ev,
               radio::SlotManager& slots, config::ConfigManager& cfg,
               hal::ConfigStore& store, const DashboardViewData& data,
               uint32_t now_ms, seq::SequenceEngine* seq = nullptr) noexcept;

// Render a single horizontal strip (canvas must already have begin_strip() called).
void ui_draw_strip(Canvas& canvas, const UiState& st, const DashboardViewData& data) noexcept;

// Render all 15 strips to the platform display when dirty.
// Optional `yield_fn` is called after each strip to keep RF/USB polling latency ~1-2 ms.
void ui_render(UiState& st, Canvas& canvas, const hal::Platform& p,
               const DashboardViewData& data, uint32_t now_ms,
               RenderYieldFn yield_fn = nullptr, void* yield_ctx = nullptr) noexcept;

}  // namespace ui
