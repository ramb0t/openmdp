// SPDX-License-Identifier: MIT
// OpenMDP — Per-slot radio state, hard/soft limits, software cal trim,
// telemetry, rolling sparkline buffer, and desired-state model.

#pragma once

#include <cstdint>

namespace radio {

inline constexpr uint8_t kNumSlots = 6;
inline constexpr uint8_t kSparklineSamples = 120;
inline constexpr int32_t kMaxCalTrimPpm = 50000;      // +/-5.0% max software gain trim
inline constexpr int16_t kMaxCalTrimOffMv = 500;      // +/-500 mV max voltage offset trim
inline constexpr int16_t kMaxCalTrimOffMa = 200;      // +/-200 mA max current offset trim
inline constexpr uint16_t kDefaultOtpLimitDc = 850u;  // 85.0 degC default supervisory OTP backstop

// Module type IDs match stock 0x0803C048 and RF 0x06/0x09 wire values.
enum class ModuleType : uint8_t {
    Unknown = 0,
    P905 = 1,
    P906 = 2,
    L1060 = 3,
};

[[nodiscard]] constexpr const char* module_type_name(ModuleType t) noexcept {
    switch (t) {
        case ModuleType::P905:  return "P905";
        case ModuleType::P906:  return "P906";
        case ModuleType::L1060: return "L1060";
        case ModuleType::Unknown:
        default:                return "---";
    }
}

[[nodiscard]] constexpr bool is_psu(ModuleType t) noexcept {
    return t == ModuleType::P905 || t == ModuleType::P906;
}

[[nodiscard]] constexpr bool is_load(ModuleType t) noexcept {
    return t == ModuleType::L1060;
}

// Per-module hardware ratings enforced in firmware (never exceeded).
struct ModuleRatings {
    uint16_t min_mv = 0;
    uint16_t max_mv = 0;
    uint16_t min_ma = 0;
    uint16_t max_ma = 0;
    uint32_t max_mw = 0;
    uint32_t min_r_mohm = 0;
    uint32_t max_r_mohm = 0;
    uint32_t min_p_mw = 0;
    uint32_t max_p_mw = 0;
};

[[nodiscard]] constexpr ModuleRatings module_ratings(ModuleType t) noexcept {
    switch (t) {
        case ModuleType::P905:
            return ModuleRatings{10u, 30000u, 0u, 5000u, 90000u, 0u, 0u, 0u, 0u};
        case ModuleType::P906:
            return ModuleRatings{10u, 30000u, 0u, 10000u, 300000u, 0u, 0u, 0u, 0u};
        case ModuleType::L1060:
            return ModuleRatings{100u, 60000u, 15u, 10000u, 100000u, 10u, 4000000u, 3u, 100000u};
        case ModuleType::Unknown:
        default:
            return ModuleRatings{};
    }
}

enum class LinkStatus : uint8_t {
    Offline = 0,
    InfoQuery = 1,
    Online = 2,
    Stale = 3,
};

[[nodiscard]] constexpr const char* link_status_name(LinkStatus s) noexcept {
    switch (s) {
        case LinkStatus::Offline:   return "OFFLINE";
        case LinkStatus::InfoQuery: return "SYNCING";
        case LinkStatus::Online:    return "ONLINE";
        case LinkStatus::Stale:     return "STALE";
        default:                    return "OFFLINE";
    }
}

enum class OperatingMode : uint8_t {
    Off = 0,
    CC = 1,
    CV = 2,
    CR = 3,
    CP = 4,
    On = 5,
    Error = 6,
};

[[nodiscard]] constexpr const char* operating_mode_name(OperatingMode m) noexcept {
    switch (m) {
        case OperatingMode::Off:   return "OFF";
        case OperatingMode::CC:    return "CC";
        case OperatingMode::CV:    return "CV";
        case OperatingMode::CR:    return "CR";
        case OperatingMode::CP:    return "CP";
        case OperatingMode::On:    return "ON";
        case OperatingMode::Error: return "ERR";
        default:                   return "OFF";
    }
}

// L1060 mode enum matching wire register 0x0B and high nibble of 0x0A byte [6].
enum class LoadMode : uint8_t {
    CC = 0,
    CV = 1,
    CR = 2,
    CP = 3,
};

[[nodiscard]] constexpr const char* load_mode_name(LoadMode m) noexcept {
    switch (m) {
        case LoadMode::CC: return "CC";
        case LoadMode::CV: return "CV";
        case LoadMode::CR: return "CR";
        case LoadMode::CP: return "CP";
        default:           return "CC";
    }
}

enum class ConfirmState : uint8_t {
    Idle = 0,
    Pending = 1,
    Confirmed = 2,
    Failed = 3,
};

[[nodiscard]] constexpr const char* confirm_state_name(ConfirmState c) noexcept {
    switch (c) {
        case ConfirmState::Idle:      return "IDLE";
        case ConfirmState::Pending:   return "PENDING";
        case ConfirmState::Confirmed: return "CONFIRMED";
        case ConfirmState::Failed:    return "FAILED";
        default:                      return "IDLE";
    }
}

enum class ControlError : uint8_t {
    None = 0,
    ReadOnly = 1,
    NotPaired = 2,
    Offline = 3,
    Locked = 4,
    ModuleError = 5,
    OutOfRange = 6,
    Unsupported = 7,
    NotConfirmed = 8,
    Clamped = 9,
    Tripped = 10,
    RemoteLocked = 11,
    Busy = 12,
};

[[nodiscard]] constexpr const char* control_error_name(ControlError e) noexcept {
    switch (e) {
        case ControlError::None:         return "OK";
        case ControlError::ReadOnly:     return "READ_ONLY";
        case ControlError::NotPaired:    return "NOT_PAIRED";
        case ControlError::Offline:      return "OFFLINE";
        case ControlError::Locked:       return "LOCKED";
        case ControlError::ModuleError:  return "MODULE_ERR";
        case ControlError::OutOfRange:   return "INVALID_ARG";
        case ControlError::Unsupported:  return "INVALID_ARG";
        case ControlError::NotConfirmed: return "TIMEOUT";
        case ControlError::Clamped:      return "CLAMPED";
        case ControlError::Tripped:      return "TRIPPED";
        case ControlError::RemoteLocked: return "REMOTE_LOCKED";
        case ControlError::Busy:         return "BUSY";
        default:                         return "ERR";
    }
}

enum class TripReason : uint8_t {
    None = 0,
    Ovp = 1,    // Supervisory over-voltage
    Ocp = 2,    // Supervisory over-current
    Opp = 3,    // Supervisory over-power
    Otp = 4,    // Supervisory over-temperature
    Timer = 5,  // Supervisory on-time timer
};

[[nodiscard]] constexpr const char* trip_reason_name(TripReason r) noexcept {
    switch (r) {
        case TripReason::None:  return "NONE";
        case TripReason::Ovp:   return "OVP";
        case TripReason::Ocp:   return "OCP";
        case TripReason::Opp:   return "OPP";
        case TripReason::Otp:   return "OTP";
        case TripReason::Timer: return "TIMER";
        default:                return "NONE";
    }
}

// Per-slot user software calibration trim (64-bit integer math, zero float).
// Positive gain_ppm scales up: e.g. +2700 corrects a -0.27% low module reading.
// Forward (readback):  true = round(raw * (1'000'000 + gain_ppm) / 1'000'000) + off
// Inverse (setpoint):  raw  = round((true - off) * 1'000'000 / (1'000'000 + gain_ppm))
struct CalTrim {
    int16_t v_off_mv = 0;
    int32_t v_gain_ppm = 0;
    int16_t i_off_ma = 0;
    int32_t i_gain_ppm = 0;

    [[nodiscard]] constexpr bool is_identity() const noexcept {
        return v_off_mv == 0 && v_gain_ppm == 0 && i_off_ma == 0 && i_gain_ppm == 0;
    }
};

[[nodiscard]] constexpr uint16_t apply_trim_u16(uint16_t raw, int16_t off,
                                                int32_t gain_ppm) noexcept {
    if (off == 0 && gain_ppm == 0) {
        return raw;
    }
    int32_t clamped_ppm = gain_ppm;
    if (clamped_ppm > kMaxCalTrimPpm) {
        clamped_ppm = kMaxCalTrimPpm;
    } else if (clamped_ppm < -kMaxCalTrimPpm) {
        clamped_ppm = -kMaxCalTrimPpm;
    }
    const int64_t scale = 1000000LL + static_cast<int64_t>(clamped_ppm);
    const int64_t val =
        (static_cast<int64_t>(raw) * scale + 500000LL) / 1000000LL + static_cast<int64_t>(off);
    if (val <= 0) {
        return 0u;
    }
    if (val >= 65535) {
        return 65535u;
    }
    return static_cast<uint16_t>(val);
}

[[nodiscard]] constexpr uint16_t inverse_trim_u16(uint16_t target, int16_t off,
                                                  int32_t gain_ppm) noexcept {
    if (off == 0 && gain_ppm == 0) {
        return target;
    }
    int32_t clamped_ppm = gain_ppm;
    if (clamped_ppm > kMaxCalTrimPpm) {
        clamped_ppm = kMaxCalTrimPpm;
    } else if (clamped_ppm < -kMaxCalTrimPpm) {
        clamped_ppm = -kMaxCalTrimPpm;
    }
    const int64_t shifted = static_cast<int64_t>(target) - static_cast<int64_t>(off);
    if (shifted <= 0) {
        return 0u;
    }
    const int64_t den = 1000000LL + static_cast<int64_t>(clamped_ppm);
    const int64_t raw = (shifted * 1000000LL + (den / 2)) / den;
    if (raw <= 0) {
        return 0u;
    }
    if (raw >= 65535) {
        return 65535u;
    }
    return static_cast<uint16_t>(raw);
}

// Atomic multi-field setpoint / output request for SlotManager::request_set().
struct SetRequest {
    bool has_v = false;
    bool has_i = false;
    bool has_r = false;
    bool has_p = false;
    bool has_mode = false;
    bool has_on = false;
    uint16_t v_mv = 0;
    uint16_t i_ma = 0;
    uint32_t r_mohm = 0;
    uint32_t p_mw = 0;
    LoadMode mode = LoadMode::CC;
    bool on = false;

    [[nodiscard]] constexpr bool empty() const noexcept {
        return !has_v && !has_i && !has_r && !has_p && !has_mode && !has_on;
    }
};

// Bitmasks for SlotState::echo_valid_mask.
inline constexpr uint8_t kEchoVoltage    = 1u << 0;  // set_mv confirmed from module echo
inline constexpr uint8_t kEchoCurrent    = 1u << 1;  // set_ma confirmed from module echo
inline constexpr uint8_t kEchoResistance = 1u << 2;  // set_r_mohm confirmed (L1060 0x0D)
inline constexpr uint8_t kEchoPower      = 1u << 3;  // set_p_mw confirmed (L1060 0x0E)

// Bitmasks for SlotState::desired_dirty_mask.
inline constexpr uint8_t kDesiredVoltage    = 1u << 0;
inline constexpr uint8_t kDesiredCurrent    = 1u << 1;
inline constexpr uint8_t kDesiredResistance = 1u << 2;
inline constexpr uint8_t kDesiredPower      = 1u << 3;
inline constexpr uint8_t kDesiredMode       = 1u << 4;
inline constexpr uint8_t kDesiredOutput     = 1u << 5;

// Fixed-size rolling V/I ring buffer (120 samples * 4 B = 480 B per slot).
struct SparklineRing {
    uint16_t v_mv[kSparklineSamples]{};
    uint16_t i_ma[kSparklineSamples]{};
    uint8_t head = 0;   // Next write position (0..kSparklineSamples-1)
    uint8_t count = 0;  // Number of valid samples (0..kSparklineSamples)

    void clear() noexcept {
        head = 0;
        count = 0;
    }

    void push(uint16_t mv, uint16_t ma) noexcept {
        v_mv[head] = mv;
        i_ma[head] = ma;
        head = static_cast<uint8_t>((head + 1u) % kSparklineSamples);
        if (count < kSparklineSamples) {
            ++count;
        }
    }

    // Index `i` in [0, count), where 0 is oldest and count - 1 is newest.
    [[nodiscard]] uint8_t raw_index(uint8_t idx_from_oldest) const noexcept {
        if (count == 0u) {
            return 0u;
        }
        const uint8_t oldest = (count < kSparklineSamples)
                                   ? 0u
                                   : head;
        return static_cast<uint8_t>((oldest + idx_from_oldest) % kSparklineSamples);
    }

    [[nodiscard]] uint16_t sample_v(uint8_t idx_from_oldest) const noexcept {
        return v_mv[raw_index(idx_from_oldest)];
    }

    [[nodiscard]] uint16_t sample_i(uint8_t idx_from_oldest) const noexcept {
        return i_ma[raw_index(idx_from_oldest)];
    }
};

struct SlotState {
    // --- Pairing configuration (loaded read-only from 0x0803C000 + RX_ADDR.TXT) ---
    bool paired = false;
    uint8_t addr[5]{};          // nRF24 LSB-first wire order (addr[4] = MSB, addr[0] = unique slot byte)
    uint8_t rf_ch = 27;         // RF channel 5..78 (2400 + rf_ch MHz)
    uint8_t wire_slot = 0;      // Original on-air wire slot byte out_pkt[6] (0..5; preserved across slot swaps)
    uint8_t uid[4]{};           // 4-byte module UID
    uint16_t color_rgb565 = 0;  // Channel accent RGB565 from stock settings
    ModuleType type = ModuleType::Unknown;

    // --- RF link status & statistics ---
    LinkStatus link = LinkStatus::Offline;
    uint32_t tx_count = 0;
    uint32_t ack_count = 0;
    uint32_t rx_count = 0;
    uint16_t missed_consecutive = 0;
    uint32_t last_rx_ms = 0;

    // --- Factory calibration (from 0x09 info reply; unused on L1060) ---
    uint16_t v_off = 0;
    uint16_t v_gain = 0;
    uint16_t i_off = 0;
    uint16_t i_gain = 0;
    bool cal_valid = false;
    bool info_synced = false;

    // --- User software calibration trim, custom name & soft limits (0 = use module hard rating) ---
    static constexpr size_t kNameBufLen = 9u;  // Up to 8 ASCII chars + NUL
    char name[kNameBufLen]{};
    CalTrim cal_trim{};
    uint16_t soft_max_mv = 0;
    uint16_t soft_max_ma = 0;
    uint32_t soft_max_mw = 0;

    // --- Reported telemetry (from 0x07 / 0x0A replies; out/set include cal_trim) ---
    uint16_t out_mv = 0;        // Trimmed output / terminal voltage (mV)
    uint16_t out_ma = 0;        // Trimmed output / terminal current (mA)
    uint16_t raw_out_mv = 0;    // Untrimmed output voltage from module (mV)
    uint16_t raw_out_ma = 0;    // Untrimmed output current from module (mA)
    uint16_t in_mv = 0;         // Input / USB-C supply voltage (mV)
    uint16_t in_ma = 0;         // Input current (PSU) or L1060 max_ma (mA)
    uint16_t aux_mv = 0;        // L1060 max_mv / aux voltage (mV)
    uint16_t max_ma = 0;        // L1060 reported hardware limit (0x0A bytes 10..11, mA)
    uint16_t max_mv = 0;        // L1060 reported hardware limit (0x0A bytes 12..14, mV)
    uint16_t set_mv = 0;        // Trimmed echoed voltage setpoint (mV)
    uint16_t set_ma = 0;        // Trimmed echoed current setpoint (mA)
    uint16_t raw_set_mv = 0;    // Untrimmed echoed voltage setpoint from module (mV)
    uint16_t raw_set_ma = 0;    // Untrimmed echoed current setpoint from module (mA)
    uint32_t set_r_mohm = 0;    // Echoed L1060 resistance setpoint (mOhm)
    uint32_t set_p_mw = 0;      // Echoed L1060 power setpoint (mW)
    uint16_t temp_dc = 0;       // Temperature in 0.1 degC (e.g. 275 = 27.5 C)
    OperatingMode mode = OperatingMode::Off;
    LoadMode load_mode = LoadMode::CC;
    bool output_on = false;
    bool locked = false;
    uint8_t error_flags = 0;
    uint8_t echo_valid_mask = 0;

    // --- Energy & charge integration ---
    uint64_t energy_mwh_x1000 = 0;  // uWh (divide by 1000 for mWh, 1000000 for Wh)
    uint64_t charge_mah_x1000 = 0;  // uAh (divide by 1000 for mAh, 1000000 for Ah)
    uint32_t on_ms = 0;             // Accumulated output-ON duration in ms
    uint32_t last_energy_ms = 0;    // Timestamp of last integration step
    bool energy_has_prev = false;

    // --- Rolling V/I waveform for Focus view ---
    SparklineRing sparkline{};

    // --- Desired-state reconciler ---
    bool desired_valid = false;
    uint16_t desired_mv = 0;      // User/trimmed desired voltage (mV)
    uint16_t desired_ma = 0;      // User/trimmed desired current (mA)
    uint16_t desired_raw_mv = 0;  // Inverse-trimmed wire voltage sent & confirmed (mV)
    uint16_t desired_raw_ma = 0;  // Inverse-trimmed wire current sent & confirmed (mA)
    uint32_t desired_r_mohm = 0;
    uint32_t desired_p_mw = 0;
    LoadMode desired_mode = LoadMode::CC;
    bool desired_on = false;
    uint8_t desired_dirty_mask = 0;
    ConfirmState confirm_state = ConfirmState::Idle;
    ControlError last_error = ControlError::None;
    uint8_t confirm_retries = 0;
    uint8_t confirm_polls_waited = 0;

    // --- Supervisory protection, mismatch detection & persistent OFF latch ---
    TripReason trip_reason = TripReason::None;
    uint16_t trip_temp_dc = 0;       // 0 = default kDefaultOtpLimitDc (85.0 degC)
    uint32_t trip_timer_s = 0;       // 0 = disabled
    bool mismatch = false;           // Output ON with measured V/I deviating sharply from setting
    uint8_t mismatch_polls = 0;      // Debounce counter for mismatch detection
    bool force_off_latched = false;  // Persistent OFF intent until telemetry confirms output_on == false

    [[nodiscard]] bool has_custom_name() const noexcept { return name[0] != '\0'; }
    [[nodiscard]] bool has_cal_trim() const noexcept { return !cal_trim.is_identity(); }
    [[nodiscard]] bool is_tripped() const noexcept { return trip_reason != TripReason::None; }
    [[nodiscard]] uint16_t eff_otp_dc() const noexcept {
        return (trip_temp_dc != 0u) ? trip_temp_dc : kDefaultOtpLimitDc;
    }

    // Effective upper limits = min(module hard rating, user soft limit when non-zero).
    [[nodiscard]] uint16_t eff_max_mv() const noexcept {
        const uint16_t hard = module_ratings(type).max_mv;
        if (soft_max_mv != 0u && (hard == 0u || soft_max_mv < hard)) {
            return soft_max_mv;
        }
        return hard;
    }

    [[nodiscard]] uint16_t eff_max_ma() const noexcept {
        const uint16_t hard = module_ratings(type).max_ma;
        if (soft_max_ma != 0u && (hard == 0u || soft_max_ma < hard)) {
            return soft_max_ma;
        }
        return hard;
    }

    [[nodiscard]] uint32_t eff_max_mw() const noexcept {
        const uint32_t hard = module_ratings(type).max_mw;
        if (soft_max_mw != 0u && (hard == 0u || soft_max_mw < hard)) {
            return soft_max_mw;
        }
        return hard;
    }

    // Rounded instantaneous output power in mW (zero floating point).
    [[nodiscard]] uint32_t out_mw() const noexcept {
        return static_cast<uint32_t>(
            (static_cast<uint64_t>(out_mv) * static_cast<uint64_t>(out_ma) + 500u) / 1000u);
    }

    // Hardware ESB ACK success percentage 0..100 (zero floating point).
    [[nodiscard]] uint8_t ack_percent() const noexcept {
        if (tx_count == 0u) {
            return 0u;
        }
        const uint64_t pct = (static_cast<uint64_t>(ack_count) * 100u) / tx_count;
        return static_cast<uint8_t>(pct > 100u ? 100u : pct);
    }
};

}  // namespace radio
