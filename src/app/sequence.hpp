// SPDX-License-Identifier: MIT
// OpenMDP — Programmable List / Sequence Mode engine (zero-heap, zero-float).
// Runs timed voltage/current/output step tables per channel with hard/soft limit
// enforcement, RF confirmation gating, loop/repeat control, and fail-safe output-OFF
// on completion, abort, pause, fault, RF-offline, lock, or confirmation timeout.

#pragma once

#include <cstdint>

#include "radio/slot_manager.hpp"
#include "radio/slot_state.hpp"

namespace seq {

inline constexpr uint8_t kMaxSteps = 32u;
inline constexpr uint32_t kMinDwellMs = 50u;
inline constexpr uint32_t kMaxDwellMs = 86400000u;     // 24 hours max per step
inline constexpr uint32_t kConfirmTimeoutMs = 3000u;   // Safe fault if module won't confirm step

enum class State : uint8_t {
    Idle = 0,       // Ready / not running
    Running = 1,    // Executing steps
    Paused = 2,     // Paused with output safely OFF
    Completed = 3,  // Finished all loops cleanly (output OFF)
    Aborted = 4,    // Stopped by user/host/all-off/watchdog (output OFF)
    Faulted = 5,    // Stopped due to limit/RF/lock/error/timeout (output OFF)
};

[[nodiscard]] constexpr const char* state_name(State s) noexcept {
    switch (s) {
        case State::Idle:      return "IDLE";
        case State::Running:   return "RUNNING";
        case State::Paused:    return "PAUSED";
        case State::Completed: return "COMPLETED";
        case State::Aborted:   return "ABORTED";
        case State::Faulted:   return "FAULTED";
        default:               return "IDLE";
    }
}

enum class StopReason : uint8_t {
    None = 0,
    Completed = 1,
    UserStop = 2,
    AllOff = 3,
    Watchdog = 4,
    LimitExceeded = 5,
    RfOffline = 6,
    ChannelLocked = 7,
    ModuleError = 8,
    ConfirmTimeout = 9,
    InvalidConfig = 10,
    SupervisoryTrip = 11,
};

[[nodiscard]] constexpr const char* stop_reason_name(StopReason r) noexcept {
    switch (r) {
        case StopReason::None:            return "NONE";
        case StopReason::Completed:       return "COMPLETED";
        case StopReason::UserStop:        return "USER_STOP";
        case StopReason::AllOff:          return "ALL_OFF";
        case StopReason::Watchdog:        return "WATCHDOG";
        case StopReason::LimitExceeded:   return "LIMIT_EXCEEDED";
        case StopReason::RfOffline:       return "RF_OFFLINE";
        case StopReason::ChannelLocked:   return "CHANNEL_LOCKED";
        case StopReason::ModuleError:     return "MODULE_ERROR";
        case StopReason::ConfirmTimeout:  return "CONFIRM_TIMEOUT";
        case StopReason::InvalidConfig:   return "INVALID_CONFIG";
        case StopReason::SupervisoryTrip: return "TRIPPED";
        default:                          return "NONE";
    }
}

// Single step in a channel's static step table (12 bytes, zero heap, all-zero default -> .bss).
struct Step {
    uint16_t v_mv = 0;         // Target voltage (mV) — PSU or L1060 CV
    uint16_t i_ma = 0;         // Target current (mA) — PSU or L1060 CC
    uint32_t dwell_ms = 0;     // Step duration (ms) in [kMinDwellMs, kMaxDwellMs]
    uint8_t output_on = 0u;    // 1 = output ON during step, 0 = output OFF (rest step)
    uint8_t flags = 0u;        // Reserved bitmask (bit0=has_v, bit1=has_i, bit2=has_dwell for SCPI)
    uint8_t pad[2]{};
};

inline constexpr uint8_t kStepHasV     = 1u << 0;
inline constexpr uint8_t kStepHasI     = 1u << 1;
inline constexpr uint8_t kStepHasDwell = 1u << 2;

enum class StepPhase : uint8_t {
    Idle = 0,
    Confirming = 1,  // Waiting for SlotManager to confirm step setpoints/output over RF
    Dwelling = 2,    // Confirmed; timing dwell_ms
};

struct ChannelSequence {
    Step steps[kMaxSteps]{};
    uint8_t step_count = 0;
    uint16_t repeat_count = 0u;  // 0 = infinite loop; >= 1 = finite repetitions (init() sets 1)

    State state = State::Idle;
    StepPhase phase = StepPhase::Idle;
    StopReason stop_reason = StopReason::None;
    radio::ControlError last_error = radio::ControlError::None;

    uint8_t current_step = 0;
    uint16_t completed_loops = 0;
    bool started_by_host = false;
    bool expect_output_on = false;  // True once current sequence has confirmed output ON (prevents re-ON on ON->ON)

    uint32_t step_apply_ms = 0;
    uint32_t dwell_start_ms = 0;
    uint32_t dwell_target_ms = 0;
    uint32_t paused_rem_ms = 0;

    [[nodiscard]] bool is_active() const noexcept {
        return state == State::Running || state == State::Paused;
    }

    // 1-based current loop number (1..repeat_count, or 0 when never started).
    [[nodiscard]] uint16_t current_loop() const noexcept {
        if (state == State::Idle && completed_loops == 0u) {
            return 0u;
        }
        if (state == State::Completed) {
            return completed_loops;
        }
        return static_cast<uint16_t>(completed_loops + 1u);
    }

    [[nodiscard]] uint32_t elapsed_ms(uint32_t now_ms) const noexcept {
        if (state == State::Running) {
            if (phase == StepPhase::Dwelling) {
                const uint32_t el = static_cast<uint32_t>(now_ms - dwell_start_ms);
                return (el > dwell_target_ms) ? dwell_target_ms : el;
            }
            return 0u;
        }
        if (state == State::Paused) {
            return (dwell_target_ms > paused_rem_ms) ? (dwell_target_ms - paused_rem_ms) : 0u;
        }
        return 0u;
    }

    [[nodiscard]] uint32_t remaining_ms(uint32_t now_ms) const noexcept {
        if (state == State::Running) {
            if (phase == StepPhase::Dwelling) {
                const uint32_t el = static_cast<uint32_t>(now_ms - dwell_start_ms);
                return (el >= dwell_target_ms) ? 0u : (dwell_target_ms - el);
            }
            return dwell_target_ms;
        }
        if (state == State::Paused) {
            return paused_rem_ms;
        }
        return 0u;
    }
};

enum class SeqError : uint8_t {
    None = 0,
    InvalidChannel = 1,
    Busy = 2,            // Cannot edit table while Running/Paused
    Empty = 3,           // No steps loaded
    TableFull = 4,       // Exceeds kMaxSteps
    InvalidDwell = 5,    // Dwell outside [kMinDwellMs, kMaxDwellMs]
    InvalidStep = 6,     // Step index out of bounds or missing fields
    LimitExceeded = 7,   // Hard or soft V/I/W limit violated
    Offline = 8,
    Locked = 9,
    ModuleError = 10,
    Unsupported = 11,    // E.g. L1060 in CR/CP mode or unknown module
    NotRunning = 12,
    NotPaused = 13,
    ReadOnly = 14,
    Tripped = 15,
    RemoteLocked = 16,
};

[[nodiscard]] constexpr const char* seq_error_name(SeqError e) noexcept {
    switch (e) {
        case SeqError::None:           return "OK";
        case SeqError::InvalidChannel: return "INVALID_ARG";
        case SeqError::Busy:           return "BUSY";
        case SeqError::Empty:          return "EMPTY";
        case SeqError::TableFull:      return "TABLE_FULL";
        case SeqError::InvalidDwell:   return "INVALID_ARG";
        case SeqError::InvalidStep:    return "INVALID_ARG";
        case SeqError::LimitExceeded:  return "CLAMPED";
        case SeqError::Offline:        return "OFFLINE";
        case SeqError::Locked:         return "LOCKED";
        case SeqError::ModuleError:    return "MODULE_ERR";
        case SeqError::Unsupported:    return "UNSUPPORTED";
        case SeqError::NotRunning:     return "NOT_RUNNING";
        case SeqError::NotPaused:      return "NOT_PAUSED";
        case SeqError::ReadOnly:       return "READ_ONLY";
        case SeqError::Tripped:        return "TRIPPED";
        case SeqError::RemoteLocked:   return "REMOTE_LOCKED";
        default:                       return "ERR";
    }
}

class SequenceEngine {
public:
    void init(radio::SlotManager& slots) noexcept;

    // Non-blocking state machine tick; call frequently from app_tick() and strip yields.
    void tick(uint32_t now_ms) noexcept;

    // --- Table configuration (refused with Busy while Running or Paused) ---
    [[nodiscard]] SeqError clear(uint8_t slot) noexcept;
    [[nodiscard]] SeqError set_step(uint8_t slot, uint8_t idx, const Step& step) noexcept;
    [[nodiscard]] SeqError append_step(uint8_t slot, const Step& step) noexcept;
    [[nodiscard]] SeqError set_repeat(uint8_t slot, uint16_t repeat_count) noexcept;

    // Bulk column setters for SCPI LIST:VOLT / LIST:CURR / LIST:DWEL.
    // Single-element arrays broadcast when another column already has more steps.
    [[nodiscard]] SeqError set_volt_list(uint8_t slot, const uint16_t* mv_arr,
                                         uint8_t count) noexcept;
    [[nodiscard]] SeqError set_curr_list(uint8_t slot, const uint16_t* ma_arr,
                                         uint8_t count) noexcept;
    [[nodiscard]] SeqError set_dwell_list(uint8_t slot, const uint32_t* ms_arr,
                                          uint8_t count) noexcept;

    // --- Execution control ---
    // Validates all steps against current hard/soft limits & link health before enabling output.
    [[nodiscard]] SeqError start(uint8_t slot, uint32_t now_ms,
                                 bool from_host = false) noexcept;
    // Immediately forces output OFF for safety and saves remaining dwell time.
    [[nodiscard]] SeqError pause(uint8_t slot, uint32_t now_ms) noexcept;
    // Re-validates current step and resumes remaining dwell time.
    [[nodiscard]] SeqError resume(uint8_t slot, uint32_t now_ms,
                                  bool from_host = false) noexcept;
    // Stops sequence and immediately forces output OFF (idempotent when already stopped).
    [[nodiscard]] SeqError stop(uint8_t slot,
                                StopReason reason = StopReason::UserStop) noexcept;

    // Safety broadcast hooks (called on ALL OFF, *RST, and host watchdog trip).
    void abort_all(StopReason reason) noexcept;
    void abort_host_started(StopReason reason) noexcept;

    // Called when an external command manually turns channel(s) OFF so sequence doesn't fight it.
    void notify_manual_off(uint8_t slot) noexcept;
    void notify_manual_off_mask(uint8_t slot_mask) noexcept;

    // --- Read-only inspection ---
    [[nodiscard]] const ChannelSequence& channel(uint8_t slot) const noexcept;
    [[nodiscard]] bool any_running() const noexcept;
    [[nodiscard]] bool any_active() const noexcept;
    [[nodiscard]] uint8_t active_mask() const noexcept;
    [[nodiscard]] uint32_t revision() const noexcept { return revision_; }

private:
    [[nodiscard]] SeqError validate_step(uint8_t slot, const Step& st) const noexcept;
    [[nodiscard]] SeqError validate_slot_ready(uint8_t slot, bool from_host = false) const noexcept;
    [[nodiscard]] SeqError apply_step(uint8_t slot, uint8_t step_idx, uint32_t dwell_ms,
                                      uint32_t now_ms) noexcept;
    void force_slot_off(uint8_t slot) noexcept;
    void enter_fault(uint8_t slot, StopReason reason,
                     radio::ControlError ctrl_err = radio::ControlError::None) noexcept;
    void tick_channel(uint8_t slot, uint32_t now_ms) noexcept;

    radio::SlotManager* slots_ = nullptr;
    ChannelSequence ch_[radio::kNumSlots]{};
    uint32_t revision_ = 0;
};

}  // namespace seq
