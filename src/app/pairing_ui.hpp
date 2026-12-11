// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room Guided On-Device Pairing UI & 0x05/0x06 Radio Handshake Controller.
// Persists OpenMDP pairing overrides strictly inside OpenMDP ping-pong flash
// (0x0803C800..0x0803D7FF); stock 0x0803C000 and W25Q64 RX_ADDR.TXT remain read-only.

#pragma once

#include <cstdint>

#include "app/canvas.hpp"
#include "config/config_store.hpp"
#include "hal/config_hal.hpp"
#include "hal/platform.hpp"
#include "radio/slot_manager.hpp"
#include "radio/slot_state.hpp"

namespace ui {

enum class PairingPhase : uint8_t {
    Idle = 0,       // 6-slot overview + target RF channel selector
    Scanning = 1,   // Active 0x05 broadcast beacon on ch 78 (FF:FF:FF:FF:FF)
    Confirm = 2,    // Module discovered: review/edit slot & RF ch before 0x06 assign
    Assigning = 3,  // Sending 0x06 address assignment & waiting for 0x06 ACK
    Done = 4,       // Pairing succeeded & saved to OpenMDP ping-pong flash
    Failed = 5,     // Timeout or radio error with retry option
};

enum class PairingNavAction : uint8_t {
    Stay = 0,       // Remain in Pairing view
    ExitTools = 1,  // Exit back to Tools (or Home)
    OpenFocus = 2,  // Jump to Focus view on selected_slot
};

struct PairingUiState {
    static constexpr uint32_t kScanTimeoutMs     = 30000u;  // 30 s scan window
    static constexpr uint32_t kConfirmTimeoutMs  = 30000u;  // 30 s confirm window (prevents indefinite RF pause)
    static constexpr uint32_t kBeaconIntervalMs  = 150u;    // 0x05 beacon interval
    static constexpr uint32_t kPairRxTimeoutMs   = 1200u;   // Stock 4x300 ms RX wait after TX ACK
    static constexpr uint32_t kAssignIntervalMs  = 300u;    // Retry spacing for 0x06 assignment
    static constexpr uint8_t  kMaxAssignAttempts = 8u;

    PairingPhase phase = PairingPhase::Idle;
    uint8_t selected_slot = 0;   // Target slot 0..5
    uint8_t target_rf_ch = 27u;  // Target RF channel 5..78 (2400 + rf_ch MHz)
    uint8_t target_addr[5]{};    // Computed 5-byte LSB-first nRF24 slot address
    uint32_t uid_hash = 0;

    // Software Slot Swap / Reorder mode (active inside PairingPhase::Idle)
    bool swap_active = false;
    uint8_t swap_src_slot = 0;   // Pinned source slot A (0..5) when swap_active == true

    // Discovered module metadata (from 0x05 Pair Request / 0x06 Assignment ACK)
    uint8_t found_uid[4]{};
    int8_t duplicate_slot = -1;  // Existing slot holding found_uid, or -1 if new
    radio::ModuleType assigned_type = radio::ModuleType::Unknown;
    bool saved_to_flash = false;

    // Non-blocking RF handshake state
    uint32_t phase_start_ms = 0;
    uint32_t last_tx_ms = 0;
    uint32_t rx_deadline_ms = 0;
    bool rx_listening = false;
    uint16_t beacon_count = 0;
    uint8_t assign_attempts = 0;

    // Short static failure string (when phase == Failed)
    const char* fail_reason = "";

    // Outbound toast request consumed by parent UiState
    char toast_msg[28]{};
    uint8_t toast_len = 0;
    bool toast_is_error = false;
};

// Allocate a valid, non-colliding 5-byte LSB-first nRF24 address for `target_slot`.
// Reuses the slot's existing address if already paired on this M01's base address without
// colliding with other slots; otherwise allocates from the BKDR-131 base address.
void pairing_allocate_slot_addr(uint32_t uid_hash, uint8_t target_slot,
                                const radio::SlotState slots[radio::kNumSlots],
                                uint8_t out_addr[5]) noexcept;

// Initialize/enter Guided Pairing view in Idle phase.
void pairing_ui_enter(PairingUiState& pst, uint32_t uid_hash, uint8_t initial_slot,
                      const radio::SlotManager& slots) noexcept;

// Safely abort any active RF pairing scan/assignment, put radio in standby, and resume SlotManager.
void pairing_ui_abort(PairingUiState& pst, radio::SlotManager& slots) noexcept;

// Begin active 0x05 scanning on ch 78 (FF:FF:FF:FF:FF) for `pst.selected_slot`.
void pairing_ui_start_scan(PairingUiState& pst, const hal::Platform& p,
                           radio::SlotManager& slots, bool buzzer_enabled,
                           uint32_t now_ms) noexcept;

// Non-blocking radio handshake step; call every main-loop tick while in Pairing view.
// Returns true iff UI state changed and should be re-rendered.
[[nodiscard]] bool pairing_ui_tick(PairingUiState& pst, const hal::Platform& p,
                                   radio::SlotManager& slots, config::ConfigManager& cfg,
                                   hal::ConfigStore& store, bool buzzer_enabled,
                                   uint32_t now_ms) noexcept;

// Handle front-panel buttons A..E and left/right encoders in Pairing view.
// Sets `dirty_out = true` whenever visual state changed.
[[nodiscard]] PairingNavAction pairing_ui_handle_input(PairingUiState& pst, const hal::Platform& p,
                                                       const hal::InputEvents& ev,
                                                       radio::SlotManager& slots,
                                                       config::ConfigManager& cfg,
                                                       hal::ConfigStore& store,
                                                       bool buzzer_enabled, uint32_t now_ms,
                                                       bool& dirty_out) noexcept;

// Render main Pairing view body (y = 24..215) into the active canvas strip.
void pairing_ui_draw_strip(Canvas& canvas, const PairingUiState& pst,
                           const radio::SlotState* slots, const config::ConfigManager* cfg,
                           uint32_t now_ms) noexcept;

// Render context-sensitive Pairing view bottom softkey bar (y = 216..239).
void pairing_ui_draw_bottom_bar(Canvas& canvas, const PairingUiState& pst,
                                const radio::SlotState* slots,
                                const config::ConfigManager* cfg) noexcept;

}  // namespace ui
