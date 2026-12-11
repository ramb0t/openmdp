// SPDX-License-Identifier: MIT
// OpenMDP — 6-slot non-blocking Si24R1 poll scheduler, telemetry aggregator,
// energy integrator, hard/soft limits, cal trim, host watchdog, presets, linked groups,
// and desired-state reconciler.

#pragma once

#include <cstdint>
#include <string_view>

#include "hal/radio_hal.hpp"
#include "radio/codec.hpp"
#include "radio/pairing.hpp"
#include "radio/slot_state.hpp"

namespace config {
struct Preset;
}  // namespace config

namespace radio {

class SlotManager {
public:
    static constexpr uint32_t kInterSlotGapMs = 6u;        // Snappy ~6 ms gap between online polls
    static constexpr uint32_t kRxTimeoutMs = 60u;          // Matches stock 6 x 10 ms RX reply window
    static constexpr uint32_t kCtrlOutputRxWaitMs = 20u;   // Short RX window for 0x0C (modules often omit reply)
    static constexpr uint32_t kOfflinePollIntervalMs = 350u; // Backoff for offline slots (<0.4 s reconnect)
    static constexpr uint16_t kStaleMissThreshold = 8u;    // Consecutive misses -> Stale
    static constexpr uint16_t kOfflineMissThreshold = 20u; // Consecutive misses -> Offline (stock 0x14)
    static constexpr uint8_t kMaxConfirmRetries = 10u;     // Bounded retries before Failed (~300+ ms burst tolerance)
    static constexpr uint32_t kCtrlRetryBackoffMs = 30u;   // Pacing between control retries during P906 RF busy bursts
    static constexpr uint8_t kPsuConfirmWaitPolls = 2u;    // Wait >= 2 polls for Output/PSU settle
    static constexpr uint8_t kAckedOnConfirmWaitPolls = 5u; // Passive settle polls after ESB-ACKed ON (zero ON re-TX)
    static constexpr uint8_t kL1060EchoWaitPolls = 4u;     // L1060 cycles 4 TLV echo tags
    static constexpr uint8_t kMismatchDebouncePolls = 3u;  // Consecutive mismatch polls before flagging
    static constexpr uint8_t kAsyncEventCap = 8u;          // FIFO for async confirm-failure / trip events

    struct AsyncEvent {
        uint8_t slot_idx = 0;
        ControlError error = ControlError::None;
        TripReason trip = TripReason::None;
    };

    // Initialize pairing from PairingSource + probe Si24R1 radio.
    // Default read_only = true preserves M1 safety/tests; M2/M3 callers pass read_only = false.
    void init(hal::PairingSource& pairing, uint32_t uid_hash,
              hal::RadioDriver& radio, bool read_only = true) noexcept;

    // Non-blocking poll/RX/reconciler step; call frequently from main loop.
    void tick(uint32_t now_ms) noexcept;

    // --- Read-only state & diagnostics accessors ---
    [[nodiscard]] const SlotState& slot(uint8_t idx) const noexcept;
    [[nodiscard]] SlotState& slot_mut(uint8_t idx) noexcept;

    [[nodiscard]] bool rf_ok() const noexcept { return rf_ok_; }
    [[nodiscard]] bool read_only() const noexcept { return read_only_; }
    void set_read_only(bool ro) noexcept { read_only_ = ro; }

    // Front-panel-controlled Remote Lock: blocks USB writes while allowing read-only telemetry & OFF.
    [[nodiscard]] bool remote_locked() const noexcept { return remote_locked_; }
    void set_remote_locked(bool locked) noexcept { remote_locked_ = locked; }

    // True if any paired slot currently reports output_on or has a pending ON request.
    [[nodiscard]] bool any_output_on() const noexcept;

    // True if any paired slot currently has a persistent force-OFF latch active.
    [[nodiscard]] bool any_force_off_latched() const noexcept;

    // Drain asynchronous reconciler failures (confirm timeout/offline/lock/error) & supervisory trips.
    [[nodiscard]] bool pop_async_event(AsyncEvent& out) noexcept;

    // Pause/resume normal slot polling while front-panel Guided Pairing uses the radio on ch 78.
    void set_paused(bool paused) noexcept;
    [[nodiscard]] bool paused() const noexcept { return paused_; }

    // Read-only radio driver handle for front-panel guided pairing transactions.
    [[nodiscard]] const hal::RadioDriver& radio_driver() const noexcept { return radio_; }

    // Read-only stock baseline captured during init() (stock flash is never written).
    struct StockSlotBaseline {
        bool paired = false;
        uint8_t rf_ch = 27u;
        ModuleType type = ModuleType::Unknown;
        uint8_t addr[5]{};
        uint16_t color_rgb565 = 0;
        uint8_t uid[4]{};
    };
    [[nodiscard]] const StockSlotBaseline& stock_baseline(uint8_t idx) const noexcept;

    // Apply OpenMDP pairing override (or RF channel reassignment) without touching stock flash.
    [[nodiscard]] bool apply_pairing_override(uint8_t idx, const uint8_t addr[5], uint8_t rf_ch,
                                              const uint8_t uid[4], ModuleType type,
                                              uint16_t color_rgb565 = 0,
                                              uint8_t wire_slot = kNumSlots) noexcept;
    [[nodiscard]] bool set_slot_rf_channel(uint8_t idx, uint8_t rf_ch) noexcept;
    void clear_slot_pairing(uint8_t idx) noexcept;
    void restore_stock_pairing(uint8_t idx) noexcept;

    // Atomically swap two slots in RAM while preserving each module's original on-air wire_slot.
    // Strictly refuses if outputs are ON, any slot has force_off_latched/Pending, pairing is paused,
    // either slot is tripped, or from_host && remote_locked(). Callers must also check sequences!
    [[nodiscard]] ControlError swap_slots(uint8_t a, uint8_t b, bool from_host = false) noexcept;

    [[nodiscard]] uint8_t focused_slot() const noexcept { return focused_slot_; }
    void set_focused_slot(uint8_t idx) noexcept;

    [[nodiscard]] const PairingLoadSummary& pairing_summary() const noexcept {
        return pairing_summary_;
    }
    [[nodiscard]] uint32_t spi_flash_id() const noexcept {
        return pairing_summary_.spi_flash_id;
    }
    [[nodiscard]] bool rx_addr_found() const noexcept {
        return pairing_summary_.rx_addr_found;
    }
    [[nodiscard]] uint8_t paired_mask() const noexcept;
    [[nodiscard]] uint8_t online_mask() const noexcept;
    [[nodiscard]] uint8_t paired_count() const noexcept;
    [[nodiscard]] uint8_t online_count() const noexcept;

    // True if any paired slot currently has a pending desired-state confirmation.
    [[nodiscard]] bool any_pending() const noexcept;

    // Bitmask of slots whose output was enabled by a remote host (from_host=true).
    [[nodiscard]] uint8_t host_enabled_mask() const noexcept { return host_enabled_mask_; }

    // Reset energy/charge/on-time counters for one slot.
    void reset_energy(uint8_t idx) noexcept;

    // --- Per-slot names, user soft limits (0 = hard limit) & software cal trim ---
    // from_host == true: USB may ONLY tighten soft limits (never raise or clear to 0) and respects Remote Lock.
    // from_host == false: front-panel / boot config may set, raise, or clear (0 = hard rating).
    [[nodiscard]] ControlError set_slot_name(uint8_t idx, std::string_view name) noexcept;
    [[nodiscard]] ControlError set_soft_limits(uint8_t idx, uint16_t max_mv,
                                               uint16_t max_ma, uint32_t max_mw,
                                               bool from_host = false) noexcept;
    [[nodiscard]] ControlError set_soft_limit_mv(uint8_t idx, uint16_t max_mv,
                                                 bool from_host = false) noexcept;
    [[nodiscard]] ControlError set_soft_limit_ma(uint8_t idx, uint16_t max_ma,
                                                 bool from_host = false) noexcept;
    [[nodiscard]] ControlError set_soft_limit_mw(uint8_t idx, uint32_t max_mw,
                                                 bool from_host = false) noexcept;
    [[nodiscard]] ControlError set_cal_trim(uint8_t idx, const CalTrim& trim,
                                            bool from_host = false) noexcept;

    // --- Supervisory trips (OVP/OCP/OPP/OTP/Timer) ---
    // Clears a latched supervisory trip ONLY while output is confirmed OFF (!output_on && !force_off_latched).
    [[nodiscard]] ControlError clear_trip(uint8_t idx, bool from_host = false) noexcept;
    [[nodiscard]] ControlError set_trip_limits(uint8_t idx, uint16_t otp_dc,
                                               uint32_t timer_s,
                                               bool from_host = false) noexcept;

    // --- Milestone 2/3 atomic control, presets, linked groups & safety API ---
    // Validates offline/locked/error + hard/soft limits atomically before queuing.
    // Pure output-OFF requests bypass offline/locked/error refusal and are always attempted.
    // Never changes focused_slot().
    [[nodiscard]] ControlError request_set(uint8_t idx, const SetRequest& req,
                                           bool from_host = false) noexcept;

    // Recall preset setpoints onto active paired online slots with outputs forced OFF for safety.
    [[nodiscard]] ControlError apply_preset(const config::Preset& preset,
                                            bool from_host = false) noexcept;

    // Toggle outputs together across all paired slots in `member_mask`.
    // When `on == true`, validates all members atomically before enabling any.
    [[nodiscard]] ControlError set_group_output(uint8_t member_mask, bool on,
                                                bool from_host = false) noexcept;

    // Track voltage setpoint across all paired slots in `member_mask` (validated atomically).
    [[nodiscard]] ControlError set_tracked_voltage(uint8_t member_mask, uint16_t v_mv,
                                                   bool from_host = false) noexcept;

    // Immediately queues output=OFF on every paired slot (best-effort even if locked/offline/error).
    void request_all_off() noexcept;

    // Immediately queues output=OFF on every slot in host_enabled_mask_ OR currently output_on /
    // desired_on (so a missed/failed confirm can never leave a physically-ON module behind).
    void trigger_host_watchdog_off() noexcept;

    // --- Individual desired-state setters (retained for direct UI/test callers) ---
    [[nodiscard]] ControlError set_desired_voltage(uint8_t idx, uint16_t mv) noexcept;
    [[nodiscard]] ControlError set_desired_current(uint8_t idx, uint16_t ma) noexcept;
    [[nodiscard]] ControlError set_desired_vi(uint8_t idx, uint16_t mv, uint16_t ma) noexcept;
    [[nodiscard]] ControlError set_desired_resistance(uint8_t idx, uint32_t mohm) noexcept;
    [[nodiscard]] ControlError set_desired_power(uint8_t idx, uint32_t mw) noexcept;
    [[nodiscard]] ControlError set_desired_load_mode(uint8_t idx, LoadMode mode) noexcept;
    [[nodiscard]] ControlError set_desired_output(uint8_t idx, bool on) noexcept;

private:
    enum class PollPhase : uint8_t {
        Idle = 0,
        WaitRx = 1,
    };

    [[nodiscard]] bool find_next_paired_slot(uint8_t& out_idx, uint32_t now_ms) noexcept;
    [[nodiscard]] ControlError check_writable(uint8_t idx, bool allow_off_bypass,
                                              bool from_host = false) const noexcept;
    [[nodiscard]] ControlError validate_set_request(uint8_t idx, const SetRequest& req,
                                                    uint16_t& raw_v_out,
                                                    uint16_t& raw_i_out,
                                                    bool from_host = false) const noexcept;
    [[nodiscard]] ControlError validate_soft_limit_change(uint8_t idx, bool has_mv, uint16_t max_mv,
                                                          bool has_ma, uint16_t max_ma,
                                                          bool has_mw, uint32_t max_mw,
                                                          bool from_host) const noexcept;
    void enforce_live_soft_limits(uint8_t idx) noexcept;
    void clamp_soft_limits_to_ratings(uint8_t idx) noexcept;
    [[nodiscard]] bool pick_next_ctrl_field(const SlotState& s, CtrlReg& reg_out,
                                            uint32_t& val_out) const noexcept;

    void push_async_event(uint8_t idx, ControlError err,
                          TripReason trip = TripReason::None) noexcept;
    void queue_output_off_unchecked(uint8_t idx) noexcept;
    void latch_supervisory_trip(uint8_t idx, TripReason reason) noexcept;
    void evaluate_supervisory(uint8_t idx) noexcept;
    void cancel_non_off_pending(uint8_t idx, ControlError reason,
                                bool emit_event = true) noexcept;
    void reset_slot_runtime_state(uint8_t idx) noexcept;
    void start_poll_slot(uint8_t idx, uint32_t now_ms) noexcept;
    [[nodiscard]] bool handle_rx_packet(uint8_t idx, const uint8_t pkt[kPacketSize],
                                        uint32_t now_ms) noexcept;
    void record_miss(uint8_t idx, uint32_t now_ms, bool is_rx_timeout) noexcept;
    void integrate_energy(uint8_t idx, uint32_t now_ms) noexcept;
    void reconcile_on_psu_reply(uint8_t idx, const PsuTelemetry07& tel, uint32_t now_ms) noexcept;
    void reconcile_on_l1060_reply(uint8_t idx, const L1060Telemetry0A& tel, uint32_t now_ms) noexcept;
    void advance_confirm_wait(uint8_t idx, uint8_t wait_limit, uint32_t now_ms) noexcept;

    hal::RadioDriver radio_{};
    PairingLoadSummary pairing_summary_{};
    StockSlotBaseline stock_baseline_[kNumSlots]{};
    SlotState slots_[kNumSlots]{};

    bool rf_ok_ = false;
    bool read_only_ = true;
    bool paused_ = false;
    bool remote_locked_ = false;
    uint8_t focused_slot_ = 0;
    uint8_t host_enabled_mask_ = 0;

    // Non-blocking poll scheduler state
    PollPhase phase_ = PollPhase::Idle;
    uint8_t poll_cursor_ = 0;
    uint8_t active_slot_ = 0;
    bool active_is_info_ = false;
    bool active_is_ctrl_ = false;
    CtrlReg active_ctrl_reg_ = CtrlReg::Output;
    bool has_polled_ = false;
    bool skip_next_gap_ = false;
    bool rx_start_pending_ = false;
    uint32_t rx_start_ms_ = 0;
    uint32_t last_done_ms_ = 0;

    // Offline-slot backoff & miss classification
    bool offline_polled_[kNumSlots]{};
    uint32_t last_offline_poll_ms_[kNumSlots]{};
    bool last_miss_was_rx_timeout_[kNumSlots]{};

    // Exact remainder accumulators for zero-drift integer energy/charge integration
    uint32_t charge_rem_[kNumSlots]{};
    uint32_t energy_rem_[kNumSlots]{};

    // Per-slot reconciler in-flight tracking
    bool ctrl_awaiting_reply_[kNumSlots]{};
    bool ctrl_on_acked_[kNumSlots]{};
    uint8_t ctrl_on_tx_attempts_[kNumSlots]{};
    CtrlReg ctrl_target_reg_[kNumSlots]{};
    uint32_t ctrl_retry_not_before_ms_[kNumSlots]{};

    // Async failure / trip event queue drained by ProtoEngine for SYST:ERR? & *ESR?
    AsyncEvent async_q_[kAsyncEventCap]{};
    uint8_t async_head_ = 0;
    uint8_t async_count_ = 0;
};

}  // namespace radio
