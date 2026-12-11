// SPDX-License-Identifier: MIT
// OpenMDP — Milestone 3 dark-theme Home (2x2 / 2x3) + Focus (3x digits,
// confirm/live editing & 120-sample sparkline) + Tools (Presets, Groups, Settings & Flash Save).

#include "app/ui_m0.hpp"

#include <algorithm>
#include <cstddef>
#include <string_view>

#include "app/font.hpp"

namespace ui {

namespace {

// Dark-theme bench instrument color palette (RGB565)
inline constexpr uint16_t kBg           = rgb565(12, 16, 22);
inline constexpr uint16_t kTopBarBg     = rgb565(20, 27, 38);
inline constexpr uint16_t kTopBarLine   = rgb565(48, 62, 84);
inline constexpr uint16_t kTopBarSep    = rgb565(42, 54, 74);

inline constexpr uint16_t kCardBg       = rgb565(22, 29, 40);
inline constexpr uint16_t kCardFocusBg  = rgb565(28, 38, 54);
inline constexpr uint16_t kCardEmptyBg  = rgb565(16, 21, 30);
inline constexpr uint16_t kCardBorder   = rgb565(46, 59, 78);
inline constexpr uint16_t kCardDivider  = rgb565(36, 47, 64);
inline constexpr uint16_t kBarTrack     = rgb565(36, 46, 62);

inline constexpr uint16_t kPlotBg       = rgb565(15, 20, 29);
inline constexpr uint16_t kPlotGrid     = rgb565(36, 48, 66);
inline constexpr uint16_t kVTrace       = rgb565(250, 204, 58);
inline constexpr uint16_t kITrace       = rgb565(56, 212, 250);

inline constexpr uint16_t kSoftkeyBg    = rgb565(17, 23, 33);
inline constexpr uint16_t kKeyPillBg    = rgb565(34, 45, 62);
inline constexpr uint16_t kKeyPillBorder= rgb565(56, 72, 96);
inline constexpr uint16_t kKeyActiveBg  = rgb565(34, 96, 164);
inline constexpr uint16_t kKeyApplyBg   = rgb565(22, 134, 72);
inline constexpr uint16_t kKeyOutOnBg   = rgb565(22, 122, 66);
inline constexpr uint16_t kKeyEditBg    = rgb565(120, 82, 18);
inline constexpr uint16_t kKeyKillBg    = rgb565(96, 28, 36);

inline constexpr uint16_t kWhite        = rgb565(250, 252, 255);
inline constexpr uint16_t kTextMain     = rgb565(238, 243, 249);
inline constexpr uint16_t kTextDim      = rgb565(138, 154, 176);
inline constexpr uint16_t kTextMuted    = rgb565(88, 102, 122);
inline constexpr uint16_t kBrandAccent  = rgb565(76, 208, 250);
inline constexpr uint16_t kBlAccent     = rgb565(245, 200, 75);
inline constexpr uint16_t kOkGreen      = rgb565(56, 214, 124);
inline constexpr uint16_t kWarnAmber    = rgb565(242, 176, 48);
inline constexpr uint16_t kErrRed       = rgb565(242, 76, 88);
inline constexpr uint16_t kSyncTeal     = rgb565(74, 186, 218);

// Top-bar & status badges
inline constexpr uint16_t kUsbOnBg      = rgb565(20, 96, 126);
inline constexpr uint16_t kUsbOnBorder  = rgb565(74, 204, 246);
inline constexpr uint16_t kUsbOffBg     = rgb565(26, 34, 46);
inline constexpr uint16_t kUsbOffBorder = rgb565(54, 68, 88);
inline constexpr uint16_t kWdtArmBg     = rgb565(82, 64, 20);
inline constexpr uint16_t kWdtArmBorder = rgb565(216, 168, 52);
inline constexpr uint16_t kWdtTripBg    = rgb565(172, 28, 40);
inline constexpr uint16_t kWdtTripBorder= rgb565(250, 110, 118);

// Edit / toast / trim colors
inline constexpr uint16_t kEditBandBg   = rgb565(62, 46, 14);
inline constexpr uint16_t kEditBandEdge = rgb565(236, 176, 42);
inline constexpr uint16_t kToastErrBg   = rgb565(142, 26, 36);
inline constexpr uint16_t kToastInfoBg  = rgb565(24, 78, 114);
inline constexpr uint16_t kPillTrimBg   = rgb565(82, 52, 136);
inline constexpr uint16_t kTrimText     = rgb565(222, 196, 255);

// Status pill fills
inline constexpr uint16_t kPillCvBg     = rgb565(22, 136, 72);
inline constexpr uint16_t kPillCcBg     = rgb565(204, 126, 18);
inline constexpr uint16_t kPillCrBg     = rgb565(156, 62, 188);
inline constexpr uint16_t kPillCpBg     = rgb565(42, 112, 214);
inline constexpr uint16_t kPillOnBg     = rgb565(26, 132, 112);
inline constexpr uint16_t kPillOffBg    = rgb565(48, 59, 76);
inline constexpr uint16_t kPillErrBg    = rgb565(186, 36, 48);
inline constexpr uint16_t kPillOfflBg   = rgb565(68, 36, 44);
inline constexpr uint16_t kPillSyncBg   = rgb565(28, 104, 146);
inline constexpr uint16_t kPillStaleBg  = rgb565(132, 84, 24);
inline constexpr uint16_t kPillLockBg   = rgb565(136, 102, 24);

// Default fallback channel accents (slots 0..5)
inline constexpr uint16_t kDefaultAccents[radio::kNumSlots] = {
    rgb565(250, 190, 42),   // CH1 Amber
    rgb565(48, 204, 248),   // CH2 Cyan
    rgb565(46, 214, 118),   // CH3 Emerald
    rgb565(246, 98, 148),   // CH4 Coral/Magenta
    rgb565(174, 130, 255),  // CH5 Violet
    rgb565(255, 138, 66),   // CH6 Orange
};

// Layout constants (320 x 240)
inline constexpr int16_t kTopBarH       = 24;
inline constexpr int16_t kBottomBarY    = 216;
inline constexpr int16_t kCardW         = 152;
inline constexpr int16_t kCardX[2]      = {5, 163};

inline constexpr uint32_t kMinTelemetryRedrawMs = 150u;
inline constexpr uint32_t kToastDurationMs      = 2200u;

// Step size tables for Focus editing (fine / medium / coarse)
inline constexpr uint32_t kVoltStepsMv[3]   = {10u, 100u, 1000u};
inline constexpr uint32_t kCurrStepsMa[3]   = {10u, 100u, 1000u};
inline constexpr uint32_t kResStepsMohm[3]  = {100u, 1000u, 10000u};
inline constexpr uint32_t kPowStepsMw[3]    = {100u, 1000u, 10000u};

// Step size tables for On-Device Soft-Limit Editor (fine / medium / coarse)
inline constexpr uint32_t kLimVoltStepsMv[3] = {100u, 1000u, 5000u};
inline constexpr uint32_t kLimCurrStepsMa[3] = {100u, 500u, 1000u};
inline constexpr uint32_t kLimPowStepsMw[3]  = {1000u, 10000u, 50000u};

// C++20 requires-guarded adapters for SlotState / SlotManager safety extensions
// (supervisory trips, measurement mismatch, latched force-off, and remote lock).
template <typename SlotT>
[[nodiscard]] bool slot_is_tripped(const SlotT& s) noexcept {
    if constexpr (requires { s.is_tripped(); }) {
        return s.is_tripped();
    } else {
        return false;
    }
}

template <typename SlotT>
[[nodiscard]] const char* slot_trip_reason_str(const SlotT& s) noexcept {
    if constexpr (requires { trip_reason_name(s.trip_reason); }) {
        return trip_reason_name(s.trip_reason);
    } else {
        return "NONE";
    }
}

template <typename SlotT>
[[nodiscard]] bool slot_has_mismatch(const SlotT& s) noexcept {
    if constexpr (requires { s.mismatch; }) {
        return s.mismatch;
    } else {
        return false;
    }
}

template <typename SlotT>
[[nodiscard]] bool slot_force_off_latched(const SlotT& s) noexcept {
    if constexpr (requires { s.force_off_latched; }) {
        return s.force_off_latched;
    } else {
        return false;
    }
}

template <typename MgrT>
[[nodiscard]] bool mgr_has_remote_lock_api(const MgrT&) noexcept {
    return requires(const MgrT& m) { m.remote_locked(); };
}

template <typename MgrT>
[[nodiscard]] bool mgr_remote_locked(const MgrT& slots) noexcept {
    if constexpr (requires { slots.remote_locked(); }) {
        return slots.remote_locked();
    } else {
        return false;
    }
}

template <typename MgrT>
void mgr_set_remote_locked(MgrT& slots, bool locked) noexcept {
    if constexpr (requires { slots.set_remote_locked(locked); }) {
        slots.set_remote_locked(locked);
    }
}

template <typename MgrT>
[[nodiscard]] radio::ControlError mgr_clear_trip(MgrT& slots, uint8_t idx) noexcept {
    if constexpr (requires { slots.clear_trip(idx, false); }) {
        return slots.clear_trip(idx, /*from_host=*/false);
    } else if constexpr (requires { slots.clear_trip(idx); }) {
        return slots.clear_trip(idx);
    } else {
        return radio::ControlError::None;
    }
}

[[nodiscard]] bool slot_wants_off_on_toggle(const radio::SlotState& s) noexcept {
    if (s.output_on) {
        return true;
    }
    return ((s.desired_dirty_mask & radio::kDesiredOutput) != 0u) && s.desired_on;
}

[[nodiscard]] bool slot_has_soft_limit(const radio::SlotState& s) noexcept {
    return s.soft_max_mv != 0u || s.soft_max_ma != 0u || s.soft_max_mw != 0u;
}

[[nodiscard]] bool can_edit_slot(const radio::SlotState& s) noexcept {
    return s.paired && (s.link == radio::LinkStatus::Online || s.link == radio::LinkStatus::Stale);
}

[[nodiscard]] bool field_has_live_value(const radio::SlotState& s, uint8_t draft_bit) noexcept {
    switch (draft_bit) {
        case kDraftV:
            return ((s.echo_valid_mask & radio::kEchoVoltage) != 0u) ||
                   (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredVoltage) != 0u);
        case kDraftI:
            return ((s.echo_valid_mask & radio::kEchoCurrent) != 0u) ||
                   (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredCurrent) != 0u);
        case kDraftR:
            return ((s.echo_valid_mask & radio::kEchoResistance) != 0u) ||
                   (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredResistance) != 0u);
        case kDraftP:
            return ((s.echo_valid_mask & radio::kEchoPower) != 0u) ||
                   (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredPower) != 0u);
        default:
            return false;
    }
}

[[nodiscard]] uint16_t authoritative_v_mv(const radio::SlotState& s) noexcept {
    if (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredVoltage) != 0u) {
        return s.desired_mv;
    }
    return s.set_mv;
}

[[nodiscard]] uint16_t authoritative_i_ma(const radio::SlotState& s) noexcept {
    if (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredCurrent) != 0u) {
        return s.desired_ma;
    }
    return s.set_ma;
}

[[nodiscard]] uint32_t authoritative_r_mohm(const radio::SlotState& s) noexcept {
    if (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredResistance) != 0u) {
        return s.desired_r_mohm;
    }
    return s.set_r_mohm;
}

[[nodiscard]] uint32_t authoritative_p_mw(const radio::SlotState& s) noexcept {
    if (s.desired_valid && (s.desired_dirty_mask & radio::kDesiredPower) != 0u) {
        return s.desired_p_mw;
    }
    return s.set_p_mw;
}

std::string_view fmt_trip_tag(std::span<char> out, const radio::SlotState& s) noexcept {
    if (out.size() < 9u) {
        return "TRIP";
    }
    out[0] = 'T'; out[1] = 'R'; out[2] = 'I'; out[3] = 'P'; out[4] = ':';
    const std::string_view r = slot_trip_reason_str(s);
    const std::size_t n = std::min(r.size(), out.size() - 6u);
    for (std::size_t i = 0; i < n; ++i) {
        out[5u + i] = r[i];
    }
    out[5u + n] = '\0';
    return std::string_view(out.data(), 5u + n);
}

// Candidate group masks cycled by R-ENC on the Tools Group row
inline constexpr uint8_t kGroupMaskPresets[6] = {
    0x00u,  // OFF
    0x03u,  // CH1+CH2
    0x05u,  // CH1+CH3
    0x06u,  // CH2+CH3
    0x07u,  // CH1+CH2+CH3
    0x0Fu,  // CH1..CH4
};

void ui_beep(const UiState& st, const hal::Platform& p, uint16_t freq_hz,
             uint16_t duration_ms) noexcept {
    if (st.buzzer_enabled) {
        p.beep(freq_hz, duration_ms);
    }
}

[[nodiscard]] constexpr uint16_t sanitize_accent(uint8_t slot_idx, uint16_t stock_rgb565) noexcept {
    const uint16_t fallback = kDefaultAccents[slot_idx % radio::kNumSlots];
    if (stock_rgb565 == 0x0000u || stock_rgb565 == 0xFFFFu) {
        return fallback;
    }
    const uint32_t r5 = (stock_rgb565 >> 11) & 0x1Fu;
    const uint32_t g6 = (stock_rgb565 >> 5) & 0x3Fu;
    const uint32_t b5 = stock_rgb565 & 0x1Fu;
    if (r5 + (g6 >> 1) + b5 < 14u) {
        return fallback;
    }
    return stock_rgb565;
}

[[nodiscard]] uint32_t slot_bar_max_mw(const radio::SlotState& s) noexcept {
    const uint32_t eff = s.eff_max_mw();
    return (eff > 0u) ? eff : 90000u;
}

[[nodiscard]] std::string_view slot_display_label(const radio::SlotState& s) noexcept {
    if (s.has_custom_name()) {
        return std::string_view(s.name);
    }
    return radio::module_type_name(s.type);
}

struct PillSpec {
    std::string_view text;
    uint16_t bg;
    uint16_t fg;
};

[[nodiscard]] PillSpec slot_pill_spec(const radio::SlotState& s) noexcept {
    if (s.link == radio::LinkStatus::Offline) {
        return {"OFFL", kPillOfflBg, kTextMain};
    }
    if (s.link == radio::LinkStatus::InfoQuery) {
        return {"SYNC", kPillSyncBg, kWhite};
    }
    if (s.link == radio::LinkStatus::Stale) {
        return {"STAL", kPillStaleBg, kWhite};
    }
    if (slot_is_tripped(s)) {
        return {"TRIP", kPillErrBg, kWhite};
    }
    if (s.error_flags != 0u || s.mode == radio::OperatingMode::Error) {
        return {"ERR", kPillErrBg, kWhite};
    }
    switch (s.mode) {
        case radio::OperatingMode::CV:  return {"CV", kPillCvBg, kWhite};
        case radio::OperatingMode::CC:  return {"CC", kPillCcBg, kWhite};
        case radio::OperatingMode::CR:  return {"CR", kPillCrBg, kWhite};
        case radio::OperatingMode::CP:  return {"CP", kPillCpBg, kWhite};
        case radio::OperatingMode::On:  return {"ON", kPillOnBg, kWhite};
        case radio::OperatingMode::Off:
        default:                        return {"OFF", kPillOffBg, kTextMain};
    }
}

struct PairedList {
    uint8_t indices[radio::kNumSlots]{};
    uint8_t count = 0;
    uint8_t online_count = 0;
};

[[nodiscard]] PairedList collect_paired(const DashboardViewData& data) noexcept {
    PairedList list{};
    if (!data.slots) {
        return list;
    }
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (data.slots[i].paired) {
            list.indices[list.count++] = i;
            if (data.slots[i].link == radio::LinkStatus::Online) {
                ++list.online_count;
            }
        }
    }
    return list;
}

void ensure_valid_focus(UiState& st, const DashboardViewData& data) noexcept {
    if (!data.slots) {
        st.focused_slot = 0;
        return;
    }
    if (st.focused_slot < radio::kNumSlots && data.slots[st.focused_slot].paired) {
        return;
    }
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (data.slots[i].paired) {
            st.focused_slot = i;
            return;
        }
    }
    st.focused_slot = 0;
}

void set_toast(UiState& st, std::string_view msg, bool is_error, uint32_t now_ms) noexcept {
    const std::size_t n = std::min(msg.size(), sizeof(st.toast_text) - 1u);
    for (std::size_t i = 0; i < n; ++i) {
        st.toast_text[i] = msg[i];
    }
    st.toast_text[n] = '\0';
    st.toast_len = static_cast<uint8_t>(n);
    st.toast_is_error = is_error;
    st.toast_expire_ms = now_ms + kToastDurationMs;
    st.dirty = true;
}

void set_slot_error_toast(UiState& st, uint8_t slot_idx, radio::ControlError err,
                          uint32_t now_ms) noexcept {
    char buf[28];
    buf[0] = 'C';
    buf[1] = 'H';
    buf[2] = static_cast<char>('1' + slot_idx);
    buf[3] = ':';
    buf[4] = ' ';
    const std::string_view ename = radio::control_error_name(err);
    const std::size_t n = std::min(ename.size(), sizeof(buf) - 6u);
    for (std::size_t i = 0; i < n; ++i) {
        buf[5 + i] = ename[i];
    }
    set_toast(st, std::string_view(buf, 5 + n), true, now_ms);
}

void seed_draft_from_slot(DraftEdit& d, uint8_t slot_idx, const radio::SlotState& s) noexcept {
    // Defect #1 fix: NEVER invent 5.000 V / 1.000 A defaults!
    // Seed strictly from authoritative live/pending values and clear touched_mask.
    d.touched_mask = 0u;
    d.seed_slot = slot_idx;
    d.seed_echo_mask = s.echo_valid_mask;
    d.mv = authoritative_v_mv(s);
    d.ma = authoritative_i_ma(s);
    d.r_mohm = authoritative_r_mohm(s);
    d.p_mw = authoritative_p_mw(s);
    d.mode = (s.desired_dirty_mask & radio::kDesiredMode) ? s.desired_mode : s.load_mode;

    d.seed_mv = d.mv;
    d.seed_ma = d.ma;
    d.seed_r_mohm = d.r_mohm;
    d.seed_p_mw = d.p_mw;
    d.seed_mode = d.mode;
}

void sync_leds(const hal::Platform& p, const DashboardViewData& data) noexcept {
    bool any_error = !data.rf_ok || data.wdt_tripped;
    bool any_output_on = false;
    bool any_online = false;
    if (data.slots) {
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            const auto& s = data.slots[i];
            if (!s.paired) {
                continue;
            }
            if (slot_is_tripped(s)) {
                any_error = true;
            }
            if (s.link == radio::LinkStatus::Online) {
                any_online = true;
                if (s.output_on) {
                    any_output_on = true;
                }
                if (s.error_flags != 0u || s.mode == radio::OperatingMode::Error ||
                    slot_has_mismatch(s)) {
                    any_error = true;
                }
            }
        }
    }
    const uint8_t red_pct = any_error ? 70u : 0u;
    const uint8_t blue_pct = any_output_on ? 70u : (any_online ? 20u : 0u);
    p.set_led(red_pct, blue_pct);
}

std::string_view fmt_pct(std::span<char> out, uint8_t pct) noexcept {
    if (out.size() < 2) {
        return {};
    }
    const auto num = fmt_uint(std::span<char>(out.data(), out.size() - 1), pct);
    if (num.empty()) {
        return {};
    }
    const std::size_t n = num.size();
    out[n] = '%';
    return std::string_view(out.data(), n + 1);
}

std::string_view fmt_hex16(std::span<char> out, uint16_t value) noexcept {
    if (out.size() < 4) {
        return {};
    }
    static constexpr char kHex[] = "0123456789ABCDEF";
    for (int i = 3; i >= 0; --i) {
        out[static_cast<std::size_t>(i)] = kHex[value & 0xFu];
        value >>= 4;
    }
    return std::string_view(out.data(), 4);
}

std::string_view fmt_addr_msb(std::span<char> out, const uint8_t addr[5]) noexcept {
    if (out.size() < 14) {
        return {};
    }
    static constexpr char kHex[] = "0123456789abcdef";
    std::size_t pos = 0;
    for (int i = 4; i >= 0; --i) {
        const uint8_t b = addr[i];
        out[pos++] = kHex[(b >> 4) & 0xFu];
        out[pos++] = kHex[b & 0xFu];
        if (i > 0) {
            out[pos++] = ':';
        }
    }
    return std::string_view(out.data(), pos);
}

std::string_view fmt_group_mask(std::span<char> out, uint8_t mask) noexcept {
    if (out.size() < 8u) {
        return {};
    }
    if (mask == 0u) {
        out[0] = 'N'; out[1] = 'O'; out[2] = 'N'; out[3] = 'E';
        return std::string_view(out.data(), 4);
    }
    std::size_t pos = 0u;
    bool first = true;
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if ((mask & static_cast<uint8_t>(1u << i)) == 0u) {
            continue;
        }
        if (!first) {
            if (pos + 2u >= out.size()) break;
            out[pos++] = '+';
        } else {
            if (pos + 3u >= out.size()) break;
            out[pos++] = 'C';
            out[pos++] = 'H';
            first = false;
        }
        out[pos++] = static_cast<char>('1' + i);
    }
    return std::string_view(out.data(), pos);
}

[[nodiscard]] std::string_view active_step_label(const radio::SlotState& s,
                                                 const DraftEdit& d) noexcept {
    const uint8_t si = (d.step_idx < 3u) ? d.step_idx : 1u;
    if (radio::is_load(s.type)) {
        if (d.field_idx == 0u) {
            return "B:MODE";
        }
        const radio::LoadMode m = d.active ? d.mode : s.load_mode;
        switch (m) {
            case radio::LoadMode::CC: {
                static constexpr std::string_view kLbl[3] = {"B:10mA", "B:0.1A", "B:1.0A"};
                return kLbl[si];
            }
            case radio::LoadMode::CV: {
                static constexpr std::string_view kLbl[3] = {"B:10mV", "B:0.1V", "B:1.0V"};
                return kLbl[si];
            }
            case radio::LoadMode::CR: {
                static constexpr std::string_view kLbl[3] = {"B:0.1R", "B:1.0R", "B:10R"};
                return kLbl[si];
            }
            case radio::LoadMode::CP: {
                static constexpr std::string_view kLbl[3] = {"B:0.1W", "B:1.0W", "B:10W"};
                return kLbl[si];
            }
        }
    }
    if (d.field_idx == 0u) {
        static constexpr std::string_view kLbl[3] = {"B:10mV", "B:0.1V", "B:1.0V"};
        return kLbl[si];
    }
    static constexpr std::string_view kLbl[3] = {"B:10mA", "B:0.1A", "B:1.0A"};
    return kLbl[si];
}

// -----------------------------------------------------------------------------
// Top Bar (y = 0..23) — M3: OpenMDP v0.3, RF n/m, USB, WDT, UID, BL%
// -----------------------------------------------------------------------------

void draw_top_bar(Canvas& c, const UiState& st, const DashboardViewData& data,
                  const PairedList& paired) noexcept {
    if (c.strip_y() >= kTopBarH) {
        return;
    }
    c.fill_rect(0, 0, hal::kScreenW, kTopBarH - 1, kTopBarBg);
    c.hline(0, kTopBarH - 1, hal::kScreenW, kTopBarLine);

    c.draw_text(3, 8, "OpenMDP", kBrandAccent, 1);
    c.vline(47, 5, 13, kTopBarSep);

    if (data.rf_ok) {
        c.draw_text(51, 8, "RF:OK", kOkGreen, 1);
    } else {
        c.draw_text(51, 8, "RF:ERR", kErrRed, 1);
    }

    char cnt_buf[4] = {
        static_cast<char>('0' + paired.online_count),
        '/',
        static_cast<char>('0' + paired.count),
        '\0',
    };
    const uint16_t cnt_col =
        (paired.count == 0) ? kTextDim
                            : ((paired.online_count == paired.count) ? kTextMain : kWarnAmber);
    c.draw_text(89, 8, std::string_view(cnt_buf, 3), cnt_col, 1);

    // USB connection badge
    c.fill_round_rect(110, 5, 24, 13, 2, data.usb_connected ? kUsbOnBg : kUsbOffBg);
    c.draw_round_rect(110, 5, 24, 13, 2, data.usb_connected ? kUsbOnBorder : kUsbOffBorder);
    c.draw_text_center(122, 8, "USB", data.usb_connected ? kWhite : kTextMuted, 1);

    // On-device Remote Lock (LOC) badge when USB writes are blocked
    if (st.remote_locked) {
        c.fill_round_rect(137, 5, 26, 13, 2, kPillLockBg);
        c.draw_round_rect(137, 5, 26, 13, 2, kWarnAmber);
        c.draw_text_center(150, 8, "LOC", kWhite, 1);
    }

    // Host watchdog badge (armed or tripped)
    if (data.wdt_tripped) {
        c.fill_round_rect(166, 5, 30, 13, 2, kWdtTripBg);
        c.draw_round_rect(166, 5, 30, 13, 2, kWdtTripBorder);
        c.draw_text_center(181, 8, "WDT!", kWhite, 1);
    } else if (data.wdt_armed) {
        c.fill_round_rect(166, 5, 30, 13, 2, kWdtArmBg);
        c.draw_round_rect(166, 5, 30, 13, 2, kWdtArmBorder);
        c.draw_text_center(181, 8, "WDT", kBlAccent, 1);
    }

    c.vline(200, 5, 13, kTopBarSep);

    // 8-char UID hex
    char uid_buf[12];
    c.draw_text(204, 8, fmt_hex32(uid_buf, st.uid_hash), kTextDim, 1);
    c.vline(256, 5, 13, kTopBarSep);

    // Backlight %
    char bl_buf[10];
    bl_buf[0] = 'B';
    bl_buf[1] = 'L';
    const auto bl_pct = fmt_pct(std::span<char>(bl_buf + 2, sizeof(bl_buf) - 2), st.backlight_pct);
    c.draw_text_right(316, 8, std::string_view(bl_buf, 2 + bl_pct.size()), kBlAccent, 1);
}

// -----------------------------------------------------------------------------
// Home View — 2x2 Card (152x89) & 2x3 Compact Card (152x59)
// -----------------------------------------------------------------------------

void draw_card_setpoint_row(Canvas& c, const radio::SlotState& s, int16_t x, int16_t y, int16_t w,
                            uint16_t accent, bool focused) noexcept {
    int16_t sx = static_cast<int16_t>(x + 11);
    if (focused) {
        c.draw_char(sx, y, '>', accent, 1);
        sx = static_cast<int16_t>(sx + 7);
    }

    const uint16_t lbl_col = focused ? kTextMain : kTextDim;
    const uint16_t val_col = focused ? blend565(accent, kWhite, 120) : kTextDim;

    if (radio::is_load(s.type)) {
        c.draw_text(sx, y, "SET", lbl_col, 1);
        sx = static_cast<int16_t>(sx + 21);
        char buf[14];
        bool drew = false;
        if (s.load_mode == radio::LoadMode::CR && (s.echo_valid_mask & radio::kEchoResistance)) {
            c.draw_text(sx, y, fmt_milliohms(buf, s.set_r_mohm), val_col, 1);
            drew = true;
        } else if (s.load_mode == radio::LoadMode::CP && (s.echo_valid_mask & radio::kEchoPower)) {
            c.draw_text(sx, y, fmt_milliwatts(buf, s.set_p_mw), val_col, 1);
            drew = true;
        } else if (s.load_mode == radio::LoadMode::CV && (s.echo_valid_mask & radio::kEchoVoltage)) {
            c.draw_text(sx, y, fmt_millivolts(buf, s.set_mv), val_col, 1);
            drew = true;
        } else if (s.load_mode == radio::LoadMode::CC && (s.echo_valid_mask & radio::kEchoCurrent)) {
            c.draw_text(sx, y, fmt_milliamps(buf, s.set_ma), val_col, 1);
            drew = true;
        }
        if (!drew) {
            c.draw_text(sx, y, "---", kTextMuted, 1);
        }
        c.draw_text_right(static_cast<int16_t>(x + w - 6), y,
                          radio::load_mode_name(s.load_mode), kTextDim, 1);
        return;
    }

    c.draw_text(sx, y, "SET", lbl_col, 1);
    sx = static_cast<int16_t>(sx + 21);
    if ((s.echo_valid_mask & radio::kEchoVoltage) != 0u) {
        char sv_buf[12];
        c.draw_text(sx, y, fmt_millivolts(sv_buf, s.set_mv), val_col, 1);
    } else {
        c.draw_text(sx, y, "---", kTextMuted, 1);
    }
    if ((s.echo_valid_mask & radio::kEchoCurrent) != 0u) {
        char si_buf[12];
        c.draw_text_right(static_cast<int16_t>(x + w - 6), y, fmt_milliamps(si_buf, s.set_ma),
                          kTextDim, 1);
    }
}

void draw_home_card_2x2(Canvas& c, uint8_t slot_idx, const radio::SlotState& s,
                        const seq::ChannelSequence* seq_ch,
                        int16_t x, int16_t y, bool focused) noexcept {
    constexpr int16_t kH = 89;
    if (c.strip_y() >= y + kH || c.strip_y() + c.strip_height() <= y) {
        return;
    }

    const uint16_t card_bg = focused ? kCardFocusBg : kCardBg;
    const uint16_t accent = sanitize_accent(slot_idx, s.color_rgb565);
    const bool live = (s.link == radio::LinkStatus::Online || s.link == radio::LinkStatus::Stale);
    const uint16_t accent_vis =
        ((live && s.output_on) || focused) ? accent : blend565(card_bg, accent, 115);

    c.fill_round_rect(x, y, kCardW, kH, 4, card_bg);
    if (focused) {
        c.fill_rect(static_cast<int16_t>(x + 9), static_cast<int16_t>(y + 3),
                    static_cast<int16_t>(kCardW - 12), 17,
                    blend565(card_bg, accent, 36));
    }
    c.fill_round_rect(static_cast<int16_t>(x + 3), static_cast<int16_t>(y + 5), 4,
                      static_cast<int16_t>(kH - 10), 2, accent_vis);

    if (focused) {
        c.draw_round_rect(x, y, kCardW, kH, 4, accent);
        c.draw_round_rect(static_cast<int16_t>(x + 1), static_cast<int16_t>(y + 1),
                          static_cast<int16_t>(kCardW - 2), static_cast<int16_t>(kH - 2), 3,
                          blend565(accent, kWhite, 150));
    } else {
        c.draw_round_rect(x, y, kCardW, kH, 4, kCardBorder);
    }

    // Header: "CHn" + custom slot name (or module type)
    char ch_lbl[4] = {'C', 'H', static_cast<char>('1' + slot_idx), '\0'};
    c.draw_text(static_cast<int16_t>(x + 11), static_cast<int16_t>(y + 8),
                std::string_view(ch_lbl, 3), accent_vis, 1);
    c.draw_text(static_cast<int16_t>(x + 33), static_cast<int16_t>(y + 8),
                slot_display_label(s), focused ? kWhite : kTextDim, 1);

    // Secondary badge before status pill: MISM > SEQ > SYNC > LOCK > LIM > TRM
    if (live && slot_has_mismatch(s)) {
        c.fill_round_rect(static_cast<int16_t>(x + 84), static_cast<int16_t>(y + 5), 30, 13, 2,
                          kPillStaleBg);
        c.draw_text_center(static_cast<int16_t>(x + 99), static_cast<int16_t>(y + 8), "MISM",
                           kWhite, 1);
    } else if (seq_ch && seq_ch->is_active()) {
        const bool paused = (seq_ch->state == seq::State::Paused);
        char sbuf[8];
        std::string_view slbl = "SEQ";
        if (paused) {
            slbl = "PAUS";
        } else if (seq_ch->step_count > 0u && seq_ch->step_count <= 9u) {
            sbuf[0] = 'S';
            sbuf[1] = static_cast<char>('1' + seq_ch->current_step);
            sbuf[2] = '/';
            sbuf[3] = static_cast<char>('0' + seq_ch->step_count);
            slbl = std::string_view(sbuf, 4);
        }
        c.fill_round_rect(static_cast<int16_t>(x + 84), static_cast<int16_t>(y + 5), 30, 13, 2,
                          paused ? kPillLockBg : kPillOnBg);
        c.draw_text_center(static_cast<int16_t>(x + 99), static_cast<int16_t>(y + 8), slbl,
                           kWhite, 1);
    } else if (live && s.confirm_state == radio::ConfirmState::Pending) {
        c.fill_round_rect(static_cast<int16_t>(x + 84), static_cast<int16_t>(y + 5), 30, 13, 2,
                          kPillSyncBg);
        c.draw_text_center(static_cast<int16_t>(x + 99), static_cast<int16_t>(y + 8), "SYNC",
                           kWhite, 1);
    } else if (live && s.locked) {
        c.fill_round_rect(static_cast<int16_t>(x + 101), static_cast<int16_t>(y + 5), 13, 13, 2,
                          kPillLockBg);
        c.draw_text_center(static_cast<int16_t>(x + 107), static_cast<int16_t>(y + 8), "L",
                           kWhite, 1);
    } else if (slot_has_soft_limit(s)) {
        c.fill_round_rect(static_cast<int16_t>(x + 90), static_cast<int16_t>(y + 5), 24, 13, 2,
                          kWdtArmBg);
        c.draw_text_center(static_cast<int16_t>(x + 102), static_cast<int16_t>(y + 8), "LIM",
                           kBlAccent, 1);
    } else if (s.has_cal_trim()) {
        c.fill_round_rect(static_cast<int16_t>(x + 90), static_cast<int16_t>(y + 5), 24, 13, 2,
                          kPillTrimBg);
        c.draw_text_center(static_cast<int16_t>(x + 102), static_cast<int16_t>(y + 8), "TRM",
                           kTrimText, 1);
    }

    // Status pill
    const PillSpec pill = slot_pill_spec(s);
    const int16_t pill_x = static_cast<int16_t>(x + 117);
    const int16_t pill_y = static_cast<int16_t>(y + 5);
    c.fill_round_rect(pill_x, pill_y, 30, 13, 2, pill.bg);
    c.draw_text_center(static_cast<int16_t>(pill_x + 15), static_cast<int16_t>(pill_y + 3),
                       pill.text, pill.fg, 1);

    c.hline(static_cast<int16_t>(x + 10), static_cast<int16_t>(y + 21),
            static_cast<int16_t>(kCardW - 14), kCardDivider);

    if (!live) {
        const bool syncing = (s.link == radio::LinkStatus::InfoQuery);
        c.draw_text_center(static_cast<int16_t>(x + kCardW / 2 + 2), static_cast<int16_t>(y + 30),
                           syncing ? "SYNCING" : "OFFLINE",
                           syncing ? kSyncTeal : kTextMuted, 2);
        c.draw_text_center(static_cast<int16_t>(x + kCardW / 2 + 2), static_cast<int16_t>(y + 50),
                           syncing ? "QUERYING CAL" : "WAITING RF",
                           kTextDim, 1);

        char rf_buf[16];
        rf_buf[0] = 'C';
        rf_buf[1] = 'H';
        const auto ch_sv = fmt_uint(std::span<char>(rf_buf + 2, 4), s.rf_ch);
        c.draw_text(static_cast<int16_t>(x + 11), static_cast<int16_t>(y + 73),
                    std::string_view(rf_buf, 2 + ch_sv.size()), kTextDim, 1);

        char ack_buf[8];
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 73),
                          fmt_pct(ack_buf, s.ack_percent()), kTextDim, 1);
        return;
    }

    char v_buf[12];
    const uint16_t v_col = (s.link == radio::LinkStatus::Stale)
                               ? kWarnAmber
                               : (s.output_on ? kWhite : kTextMuted);
    c.draw_text(static_cast<int16_t>(x + 11), static_cast<int16_t>(y + 25),
                fmt_millivolts(v_buf, s.out_mv), v_col, 2);

    const uint32_t out_mw = s.out_mw();
    char w_buf[12];
    c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 30),
                      fmt_milliwatts(w_buf, out_mw),
                      s.output_on ? accent_vis : kTextMuted, 1);

    char i_buf[12];
    const uint16_t i_col = (s.link == radio::LinkStatus::Stale)
                               ? kWarnAmber
                               : (s.output_on ? blend565(kTextMain, accent, 70) : kTextMuted);
    c.draw_text(static_cast<int16_t>(x + 11), static_cast<int16_t>(y + 44),
                fmt_milliamps(i_buf, s.out_ma), i_col, 2);

    if (slot_is_tripped(s)) {
        char tbuf[14];
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          fmt_trip_tag(tbuf, s), kErrRed, 1);
    } else if (s.confirm_state == radio::ConfirmState::Failed) {
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          "NO ACK", kErrRed, 1);
    } else if (s.error_flags != 0u || s.mode == radio::OperatingMode::Error) {
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          "ERR!", kErrRed, 1);
    } else if (slot_has_mismatch(s)) {
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          "MISM!", kWarnAmber, 1);
    } else if (s.link == radio::LinkStatus::Stale) {
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          "STALE", kWarnAmber, 1);
    } else if (s.locked) {
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          "LOCKED", kWarnAmber, 1);
    } else {
        char ack_buf[8];
        const uint8_t pct = s.ack_percent();
        const uint16_t ack_col = (pct >= 90u) ? kOkGreen : ((pct >= 60u) ? kWarnAmber : kErrRed);
        c.draw_text_right(static_cast<int16_t>(x + kCardW - 6), static_cast<int16_t>(y + 49),
                          fmt_pct(ack_buf, pct), ack_col, 1);
    }

    c.draw_bar(static_cast<int16_t>(x + 11), static_cast<int16_t>(y + 63), 135, 4,
               out_mw, slot_bar_max_mw(s), s.output_on ? accent : kTextMuted, kBarTrack);

    draw_card_setpoint_row(c, s, x, static_cast<int16_t>(y + 73), kCardW, accent, focused);
}

void draw_empty_card_2x2(Canvas& c, int16_t x, int16_t y) noexcept {
    constexpr int16_t kH = 89;
    if (c.strip_y() >= y + kH || c.strip_y() + c.strip_height() <= y) {
        return;
    }
    c.fill_round_rect(x, y, kCardW, kH, 4, kCardEmptyBg);
    c.draw_round_rect(x, y, kCardW, kH, 4, kCardDivider);
    c.draw_text_center(static_cast<int16_t>(x + kCardW / 2), static_cast<int16_t>(y + 41),
                       "UNPAIRED", kTextMuted, 1);
}

void draw_home_card_2x3(Canvas& c, uint8_t slot_idx, const radio::SlotState& s,
                        const seq::ChannelSequence* seq_ch,
                        int16_t x, int16_t y, bool focused) noexcept {
    constexpr int16_t kH = 59;
    if (c.strip_y() >= y + kH || c.strip_y() + c.strip_height() <= y) {
        return;
    }

    const uint16_t card_bg = focused ? kCardFocusBg : kCardBg;
    const uint16_t accent = sanitize_accent(slot_idx, s.color_rgb565);
    const bool live = (s.link == radio::LinkStatus::Online || s.link == radio::LinkStatus::Stale);
    const uint16_t accent_vis =
        ((live && s.output_on) || focused) ? accent : blend565(card_bg, accent, 115);

    c.fill_round_rect(x, y, kCardW, kH, 3, card_bg);
    c.fill_round_rect(static_cast<int16_t>(x + 3), static_cast<int16_t>(y + 4), 3,
                      static_cast<int16_t>(kH - 8), 1, accent_vis);

    if (focused) {
        c.draw_round_rect(x, y, kCardW, kH, 3, accent);
        c.draw_round_rect(static_cast<int16_t>(x + 1), static_cast<int16_t>(y + 1),
                          static_cast<int16_t>(kCardW - 2), static_cast<int16_t>(kH - 2), 2,
                          blend565(accent, kWhite, 150));
    } else {
        c.draw_round_rect(x, y, kCardW, kH, 3, kCardBorder);
    }

    char ch_lbl[4] = {'C', 'H', static_cast<char>('1' + slot_idx), '\0'};
    c.draw_text(static_cast<int16_t>(x + 9), static_cast<int16_t>(y + 5),
                std::string_view(ch_lbl, 3), accent_vis, 1);
    c.draw_text(static_cast<int16_t>(x + 30), static_cast<int16_t>(y + 5),
                slot_display_label(s), focused ? kWhite : kTextDim, 1);

    // Do not allow SYNC to hide STAL, TRIP, or ERR pills on 2x3 cards.
    const bool show_sync_pill = (s.link == radio::LinkStatus::Online) &&
                                !slot_is_tripped(s) && s.error_flags == 0u &&
                                (s.confirm_state == radio::ConfirmState::Pending);
    const PillSpec pill = show_sync_pill
                              ? PillSpec{"SYNC", kPillSyncBg, kWhite}
                              : slot_pill_spec(s);
    c.fill_round_rect(static_cast<int16_t>(x + 118), static_cast<int16_t>(y + 3), 29, 11, 2,
                      pill.bg);
    c.draw_text_center(static_cast<int16_t>(x + 132), static_cast<int16_t>(y + 5), pill.text,
                       pill.fg, 1);

    if (!live) {
        c.draw_text_center(static_cast<int16_t>(x + kCardW / 2), static_cast<int16_t>(y + 24),
                           s.link == radio::LinkStatus::InfoQuery ? "SYNCING..." : "OFFLINE",
                           kTextMuted, 1);
        return;
    }

    char v_buf[12];
    const uint16_t v_col = (s.link == radio::LinkStatus::Stale)
                               ? kWarnAmber
                               : (s.output_on ? kWhite : kTextMuted);
    c.draw_text(static_cast<int16_t>(x + 9), static_cast<int16_t>(y + 19),
                fmt_millivolts(v_buf, s.out_mv), v_col, 2);

    char i_buf[12];
    const uint16_t i_col = (s.link == radio::LinkStatus::Stale)
                               ? kWarnAmber
                               : (s.output_on ? blend565(kTextMain, accent, 70) : kTextMuted);
    c.draw_text_right(static_cast<int16_t>(x + kCardW - 5), static_cast<int16_t>(y + 19),
                      fmt_milliamps(i_buf, s.out_ma), i_col, 1);

    char w_buf[12];
    const uint32_t out_mw = s.out_mw();
    c.draw_text_right(static_cast<int16_t>(x + kCardW - 5), static_cast<int16_t>(y + 29),
                      fmt_milliwatts(w_buf, out_mw),
                      s.output_on ? accent_vis : kTextMuted, 1);

    c.draw_bar(static_cast<int16_t>(x + 9), static_cast<int16_t>(y + 42), 138, 3,
               out_mw, slot_bar_max_mw(s), s.output_on ? accent : kTextMuted, kBarTrack);

    // Priority order: TRIP > FAULT > NO ACK > MISMATCH > LOCKED > STALE > SEQ > LIM > TRIM > RF ACK
    char ack_buf[8];
    char tbuf[14];
    const bool seq_run = seq_ch && seq_ch->state == seq::State::Running;
    const bool seq_paus = seq_ch && seq_ch->state == seq::State::Paused;
    std::string_view status_lbl = "RF ACK";
    uint16_t status_col = kTextDim;
    if (slot_is_tripped(s)) {
        status_lbl = fmt_trip_tag(tbuf, s);
        status_col = kErrRed;
    } else if (s.error_flags != 0u || s.mode == radio::OperatingMode::Error) {
        status_lbl = "FAULT";
        status_col = kErrRed;
    } else if (s.confirm_state == radio::ConfirmState::Failed) {
        status_lbl = "NO ACK";
        status_col = kErrRed;
    } else if (slot_has_mismatch(s)) {
        status_lbl = "MISMATCH";
        status_col = kWarnAmber;
    } else if (s.locked) {
        status_lbl = "LOCKED";
        status_col = kWarnAmber;
    } else if (s.link == radio::LinkStatus::Stale) {
        status_lbl = "STALE";
        status_col = kWarnAmber;
    } else if (seq_run) {
        status_lbl = "SEQ RUN";
        status_col = kOkGreen;
    } else if (seq_paus) {
        status_lbl = "SEQ PAUS";
        status_col = kWarnAmber;
    } else if (slot_has_soft_limit(s)) {
        status_lbl = "LIMITS";
        status_col = kBlAccent;
    } else if (s.has_cal_trim()) {
        status_lbl = "TRIM";
        status_col = kTrimText;
    }
    c.draw_text(static_cast<int16_t>(x + 9), static_cast<int16_t>(y + 48),
                status_lbl, status_col, 1);
    c.draw_text_right(static_cast<int16_t>(x + kCardW - 5), static_cast<int16_t>(y + 48),
                      fmt_pct(ack_buf, s.ack_percent()), kTextDim, 1);
}

void draw_no_paired_view(Canvas& c, const UiState& st, const DashboardViewData& data) noexcept {
    constexpr int16_t kX = 20;
    constexpr int16_t kY = 52;
    constexpr int16_t kW = 280;
    constexpr int16_t kH = 132;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_round_rect(kX, kY, kW, kH, 6, kCardBg);
    c.draw_round_rect(kX, kY, kW, kH, 6, kCardBorder);
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 14),
                       "OFFLINE - WAITING RF", kWarnAmber, 2);
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 38),
                       "NO PAIRED MODULES FOUND", kTextMain, 1);

    c.hline(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 54),
            static_cast<int16_t>(kW - 32), kCardDivider);

    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 64),
                data.rf_ok ? "SI24R1 RADIO: OK" : "SI24R1 RADIO: NOT DETECTED",
                data.rf_ok ? kOkGreen : kErrRed, 1);

    char fl_buf[24];
    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 78),
                "W25Q64 FLASH ID: 0x", kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 134), static_cast<int16_t>(kY + 78),
                fmt_hex16(fl_buf, static_cast<uint16_t>(data.spi_flash_id & 0xFFFFu)),
                kTextMain, 1);

    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 92),
                data.rx_addr_found ? "RX_ADDR.TXT: FOUND" : "RX_ADDR.TXT: NOT FOUND",
                data.rx_addr_found ? kOkGreen : kTextDim, 1);

    char uid_buf[12];
    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 108),
                "M01 UID:", kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 74), static_cast<int16_t>(kY + 108),
                fmt_hex32(uid_buf, st.uid_hash), kBrandAccent, 1);
}

void draw_diag_overlay(Canvas& c, const UiState& st, const DashboardViewData& data) noexcept {
    constexpr int16_t kY = 182;
    constexpr int16_t kH = 34;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_rect(0, kY, hal::kScreenW, kH, rgb565(16, 22, 32));
    c.hline(0, kY, hal::kScreenW, kBrandAccent);

    if (!data.slots) {
        return;
    }
    const auto& s = data.slots[st.focused_slot];

    char hdr[8] = {'C', 'H', static_cast<char>('1' + st.focused_slot), ' ', 'R', 'F', ':', '\0'};
    c.draw_text(6, static_cast<int16_t>(kY + 5), std::string_view(hdr, 7), kBrandAccent, 1);
    char nbuf[16];
    c.draw_text(48, static_cast<int16_t>(kY + 5), fmt_uint(nbuf, s.rf_ch), kWhite, 1);

    char abuf[20];
    c.draw_text(70, static_cast<int16_t>(kY + 5), fmt_addr_msb(abuf, s.addr), kTextMain, 1);

    c.draw_text(168, static_cast<int16_t>(kY + 5), "FL:", kTextDim, 1);
    c.draw_text(186, static_cast<int16_t>(kY + 5),
                fmt_hex16(nbuf, static_cast<uint16_t>(data.spi_flash_id & 0xFFFFu)),
                kTextMain, 1);
    c.draw_text_right(314, static_cast<int16_t>(kY + 5),
                      data.rx_addr_found ? "RX_ADDR:OK" : "RX_ADDR:UID",
                      data.rx_addr_found ? kOkGreen : kWarnAmber, 1);

    c.draw_text(6, static_cast<int16_t>(kY + 19), "TX:", kTextDim, 1);
    c.draw_text(24, static_cast<int16_t>(kY + 19), fmt_uint(nbuf, s.tx_count), kTextMain, 1);

    c.draw_text(74, static_cast<int16_t>(kY + 19), "ACK:", kTextDim, 1);
    c.draw_text(98, static_cast<int16_t>(kY + 19), fmt_pct(nbuf, s.ack_percent()), kOkGreen, 1);

    c.draw_text(136, static_cast<int16_t>(kY + 19), "RX:", kTextDim, 1);
    c.draw_text(154, static_cast<int16_t>(kY + 19), fmt_uint(nbuf, s.rx_count), kTextMain, 1);

    c.draw_text(204, static_cast<int16_t>(kY + 19), "MISS:", kTextDim, 1);
    c.draw_text(234, static_cast<int16_t>(kY + 19), fmt_uint(nbuf, s.missed_consecutive),
                s.missed_consecutive > 0u ? kWarnAmber : kTextMain, 1);

    c.draw_text_right(314, static_cast<int16_t>(kY + 19),
                      s.cal_valid ? "CAL:OK" : (radio::is_load(s.type) ? "CAL:INT" : "CAL:--"),
                      kTextDim, 1);
}

void draw_home_view(Canvas& c, const UiState& st, const DashboardViewData& data,
                    const PairedList& paired) noexcept {
    if (paired.count == 0u || !data.slots) {
        draw_no_paired_view(c, st, data);
        return;
    }

    if (paired.count <= 4u) {
        static constexpr int16_t kRowY[2] = {28, 123};
        for (uint8_t cell = 0; cell < 4u; ++cell) {
            const int16_t cx = kCardX[cell % 2u];
            const int16_t cy = kRowY[cell / 2u];
            if (cell < paired.count) {
                const uint8_t slot_idx = paired.indices[cell];
                const seq::ChannelSequence* seq_ch =
                    data.seq ? &data.seq->channel(slot_idx) : nullptr;
                draw_home_card_2x2(c, slot_idx, data.slots[slot_idx], seq_ch, cx, cy,
                                   slot_idx == st.focused_slot);
            } else {
                draw_empty_card_2x2(c, cx, cy);
            }
        }
    } else {
        static constexpr int16_t kRowY[3] = {27, 90, 153};
        for (uint8_t cell = 0; cell < paired.count; ++cell) {
            const uint8_t slot_idx = paired.indices[cell];
            const seq::ChannelSequence* seq_ch =
                data.seq ? &data.seq->channel(slot_idx) : nullptr;
            draw_home_card_2x3(c, slot_idx, data.slots[slot_idx], seq_ch, kCardX[cell % 2u],
                               kRowY[cell / 2u], slot_idx == st.focused_slot);
        }
    }

    if (st.show_diag) {
        draw_diag_overlay(c, st, data);
    }
}

// -----------------------------------------------------------------------------
// Focus View — Header + 3x V/I + Interactive Edit Strip + Rolling Sparkline
// -----------------------------------------------------------------------------

void expand_plot_range(uint32_t& lo, uint32_t& hi, uint32_t min_span) noexcept {
    const uint32_t span = (hi >= lo) ? (hi - lo) : 0u;
    if (span < min_span) {
        const uint32_t pad = (min_span - span + 1u) / 2u;
        lo = (lo > pad) ? (lo - pad) : 0u;
        hi = lo + min_span;
    } else {
        const uint32_t pad = std::max<uint32_t>(span / 10u, 1u);
        lo = (lo > pad) ? (lo - pad) : 0u;
        hi += pad;
    }
}

void compute_spark_range(const radio::SlotState& s, SparkRangeCache& out) noexcept {
    const uint8_t count = s.sparkline.count;
    uint32_t v_min = 0xFFFFu;
    uint32_t v_max = 0u;
    uint32_t i_min = 0xFFFFu;
    uint32_t i_max = 0u;
    for (uint8_t k = 0; k < count; ++k) {
        const uint32_t v = s.sparkline.sample_v(k);
        const uint32_t i = s.sparkline.sample_i(k);
        if (v < v_min) v_min = v;
        if (v > v_max) v_max = v;
        if (i < i_min) i_min = i;
        if (i > i_max) i_max = i;
    }
    if (count == 0u) {
        v_min = 0u;
        v_max = 1000u;
        i_min = 0u;
        i_max = 1000u;
    }

    out.raw_v_min = v_min;
    out.raw_v_max = v_max;
    out.raw_i_min = i_min;
    out.raw_i_max = i_max;
    expand_plot_range(v_min, v_max, 100u);
    expand_plot_range(i_min, i_max, 50u);
    out.v_min = v_min;
    out.v_max = v_max;
    out.i_min = i_min;
    out.i_max = i_max;
    out.valid = true;
}

void draw_focus_seq_banner(Canvas& c, const seq::ChannelSequence& cs,
                           uint32_t now_ms) noexcept {
    constexpr int16_t kX = 4;
    constexpr int16_t kY = 121;
    constexpr int16_t kW = 312;
    constexpr int16_t kH = 18;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    const bool running = (cs.state == seq::State::Running);
    const bool paused = (cs.state == seq::State::Paused);
    const bool faulted = (cs.state == seq::State::Faulted);
    const bool completed = (cs.state == seq::State::Completed);

    const uint16_t border = running ? kOkGreen
                                    : (paused ? kWarnAmber
                                              : (faulted ? kErrRed : kCardBorder));
    c.fill_round_rect(kX, kY, kW, kH, 3, kCardFocusBg);
    c.draw_round_rect(kX, kY, kW, kH, 3, border);

    const std::string_view tag =
        running ? "RUN" : (paused ? "PAUS" : (faulted ? "FLT!" : (completed ? "DONE" : "STOP")));
    const uint16_t tag_bg =
        running ? kPillCvBg : (paused ? kPillLockBg : (faulted ? kPillErrBg : (completed ? kPillOnBg : kPillOffBg)));
    c.fill_round_rect(static_cast<int16_t>(kX + 3), static_cast<int16_t>(kY + 2), 30, 11, 2, tag_bg);
    c.draw_text_center(static_cast<int16_t>(kX + 18), static_cast<int16_t>(kY + 4), tag, kWhite, 1);

    // Step counter: "S 2/4"
    char sbuf[16];
    sbuf[0] = 'S';
    sbuf[1] = 'T';
    sbuf[2] = 'P';
    sbuf[3] = ' ';
    const uint32_t disp_step = (cs.step_count > 0u) ? (static_cast<uint32_t>(cs.current_step) + 1u) : 0u;
    const auto s1 = fmt_uint(std::span<char>(sbuf + 4, 4), disp_step);
    std::size_t pos = 4u + s1.size();
    sbuf[pos++] = '/';
    const auto s2 = fmt_uint(std::span<char>(sbuf + pos, 4), cs.step_count);
    pos += s2.size();
    c.draw_text(static_cast<int16_t>(kX + 38), static_cast<int16_t>(kY + 4),
                std::string_view(sbuf, pos), kWhite, 1);

    // Loop counter: "LP 1/3" or "LP 1/INF"
    char lbuf[18];
    lbuf[0] = 'L';
    lbuf[1] = 'P';
    lbuf[2] = ' ';
    const auto l1 = fmt_uint(std::span<char>(lbuf + 3, 6), cs.current_loop());
    std::size_t lpos = 3u + l1.size();
    lbuf[lpos++] = '/';
    if (cs.repeat_count == 0u) {
        lbuf[lpos++] = 'I';
        lbuf[lpos++] = 'N';
        lbuf[lpos++] = 'F';
    } else {
        const auto l2 = fmt_uint(std::span<char>(lbuf + lpos, 6), cs.repeat_count);
        lpos += l2.size();
    }
    c.draw_text(static_cast<int16_t>(kX + 100), static_cast<int16_t>(kY + 4),
                std::string_view(lbuf, lpos), kTextDim, 1);

    // Right side: active step target + remaining seconds, or stop reason
    if (running || paused) {
        const uint32_t rem_ds = (cs.remaining_ms(now_ms) + 50u) / 100u;
        char rbuf[24];
        const auto sec_sv = fmt_uint(std::span<char>(rbuf, 8), rem_ds / 10u);
        std::size_t rpos = sec_sv.size();
        rbuf[rpos++] = '.';
        rbuf[rpos++] = static_cast<char>('0' + (rem_ds % 10u));
        rbuf[rpos++] = 's';
        c.draw_text_right(static_cast<int16_t>(kX + kW - 5), static_cast<int16_t>(kY + 4),
                          std::string_view(rbuf, rpos), kBrandAccent, 1);
        if (cs.current_step < cs.step_count) {
            const seq::Step& stp = cs.steps[cs.current_step];
            char vbuf[12];
            const std::string_view vsv =
                (stp.output_on != 0u) ? fmt_millivolts(vbuf, stp.v_mv) : std::string_view("OFF");
            c.draw_text_right(static_cast<int16_t>(kX + kW - 46), static_cast<int16_t>(kY + 4),
                              vsv, kBlAccent, 1);
        }
    } else if (faulted) {
        c.draw_text_right(static_cast<int16_t>(kX + kW - 5), static_cast<int16_t>(kY + 4),
                          seq::stop_reason_name(cs.stop_reason), kErrRed, 1);
    } else {
        c.draw_text_right(static_cast<int16_t>(kX + kW - 5), static_cast<int16_t>(kY + 4),
                          "OUTPUT OFF", completed ? kOkGreen : kTextDim, 1);
    }

    // Bottom 2px step dwell progress bar
    const uint32_t prog_max = (cs.dwell_target_ms > 0u) ? cs.dwell_target_ms : 1u;
    const uint32_t prog_val = completed ? prog_max : cs.elapsed_ms(now_ms);
    c.draw_bar(static_cast<int16_t>(kX + 3), static_cast<int16_t>(kY + 14),
               static_cast<int16_t>(kW - 6), 2, prog_val, prog_max,
               running ? kOkGreen : (paused ? kWarnAmber : (faulted ? kErrRed : kSyncTeal)),
               kBarTrack);
}

void draw_sparkline_box(Canvas& c, const radio::SlotState& s, SparkMode mode,
                        const SparkRangeCache& cached, int16_t box_y = 121,
                        int16_t box_h = 92) noexcept {
    constexpr int16_t kBoxX = 4;
    const int16_t kBoxY = box_y;
    constexpr int16_t kBoxW = 312;
    const int16_t kBoxH = box_h;
    if (c.strip_y() >= kBoxY + kBoxH || c.strip_y() + c.strip_height() <= kBoxY) {
        return;
    }

    c.fill_round_rect(kBoxX, kBoxY, kBoxW, kBoxH, 3, kPlotBg);
    c.draw_round_rect(kBoxX, kBoxY, kBoxW, kBoxH, 3, kCardBorder);

    const uint8_t count = s.sparkline.count;
    const bool show_v = (mode == SparkMode::Both || mode == SparkMode::VoltOnly);
    const bool show_i = (mode == SparkMode::Both || mode == SparkMode::CurrOnly);

    SparkRangeCache local{};
    if (!cached.valid) {
        compute_spark_range(s, local);
    }
    const SparkRangeCache& rng = cached.valid ? cached : local;
    const uint32_t raw_v_min = rng.raw_v_min;
    const uint32_t raw_v_max = rng.raw_v_max;
    const uint32_t raw_i_min = rng.raw_i_min;
    const uint32_t raw_i_max = rng.raw_i_max;
    const uint32_t v_min = rng.v_min;
    const uint32_t v_max = rng.v_max;
    const uint32_t i_min = rng.i_min;
    const uint32_t i_max = rng.i_max;

    int16_t lx = static_cast<int16_t>(kBoxX + 6);
    const int16_t ly = static_cast<int16_t>(kBoxY + 4);
    char b1[12];
    char b2[12];
    if (show_v) {
        c.fill_rect(lx, static_cast<int16_t>(ly + 2), 6, 3, kVTrace);
        lx = static_cast<int16_t>(lx + 9);
        c.draw_text(lx, ly, "V:", kVTrace, 1);
        lx = static_cast<int16_t>(lx + 12);
        if (count > 0u) {
            const auto sv_lo = fmt_millivolts(b1, raw_v_min);
            const auto sv_hi = fmt_millivolts(b2, raw_v_max);
            c.draw_text(lx, ly, sv_lo, kTextDim, 1);
            lx = static_cast<int16_t>(lx + font_text_width(sv_lo, 1) + 2);
            c.draw_char(lx, ly, '-', kTextMuted, 1);
            lx = static_cast<int16_t>(lx + 6);
            c.draw_text(lx, ly, sv_hi, kTextMain, 1);
            lx = static_cast<int16_t>(lx + font_text_width(sv_hi, 1) + 10);
        } else {
            c.draw_text(lx, ly, "---", kTextMuted, 1);
            lx = static_cast<int16_t>(lx + 26);
        }
    }
    if (show_i) {
        c.fill_rect(lx, static_cast<int16_t>(ly + 2), 6, 3, kITrace);
        lx = static_cast<int16_t>(lx + 9);
        c.draw_text(lx, ly, "I:", kITrace, 1);
        lx = static_cast<int16_t>(lx + 12);
        if (count > 0u) {
            const auto si_lo = fmt_milliamps(b1, raw_i_min);
            const auto si_hi = fmt_milliamps(b2, raw_i_max);
            c.draw_text(lx, ly, si_lo, kTextDim, 1);
            lx = static_cast<int16_t>(lx + font_text_width(si_lo, 1) + 2);
            c.draw_char(lx, ly, '-', kTextMuted, 1);
            lx = static_cast<int16_t>(lx + 6);
            c.draw_text(lx, ly, si_hi, kTextMain, 1);
        } else {
            c.draw_text(lx, ly, "---", kTextMuted, 1);
        }
    }

    const std::string_view mode_tag =
        (mode == SparkMode::Both) ? "[V+I]" : ((mode == SparkMode::VoltOnly) ? "[V]" : "[I]");
    c.draw_text_right(static_cast<int16_t>(kBoxX + kBoxW - 6), ly, mode_tag, kBrandAccent, 1);

    constexpr int16_t kPlotX = 50;
    const int16_t kPlotY = static_cast<int16_t>(kBoxY + 15);
    constexpr int16_t kPlotW = 260;
    const int16_t kPlotH = static_cast<int16_t>(kBoxH - 20);
    const int16_t kUsableH = static_cast<int16_t>(kPlotH - 4);

    const bool axis_is_v = show_v;
    const uint32_t ax_lo = axis_is_v ? v_min : i_min;
    const uint32_t ax_hi = axis_is_v ? v_max : i_max;
    const uint32_t ax_mid = ax_lo + (ax_hi - ax_lo) / 2u;
    const uint16_t ax_col = axis_is_v ? kVTrace : kITrace;
    if (axis_is_v) {
        c.draw_text_right(46, kPlotY, fmt_millivolts(b1, ax_hi), ax_col, 1);
        c.draw_text_right(46, static_cast<int16_t>(kPlotY + kPlotH / 2 - 3),
                          fmt_millivolts(b1, ax_mid), kTextMuted, 1);
        c.draw_text_right(46, static_cast<int16_t>(kPlotY + kPlotH - 7),
                          fmt_millivolts(b1, ax_lo), kTextDim, 1);
    } else {
        c.draw_text_right(46, kPlotY, fmt_milliamps(b1, ax_hi), ax_col, 1);
        c.draw_text_right(46, static_cast<int16_t>(kPlotY + kPlotH / 2 - 3),
                          fmt_milliamps(b1, ax_mid), kTextMuted, 1);
        c.draw_text_right(46, static_cast<int16_t>(kPlotY + kPlotH - 7),
                          fmt_milliamps(b1, ax_lo), kTextDim, 1);
    }

    c.vline(static_cast<int16_t>(kPlotX - 1), kPlotY, kPlotH, kPlotGrid);
    c.draw_dotted_hline(kPlotX, kPlotY, kPlotW, kPlotGrid, 4);
    c.draw_dotted_hline(kPlotX, static_cast<int16_t>(kPlotY + kPlotH / 2), kPlotW, kPlotGrid, 4);
    c.draw_dotted_hline(kPlotX, static_cast<int16_t>(kPlotY + kPlotH - 1), kPlotW, kPlotGrid, 4);

    if (count < 2u) {
        c.draw_text_center(static_cast<int16_t>(kPlotX + kPlotW / 2),
                           static_cast<int16_t>(kPlotY + kPlotH / 2 - 3),
                           "COLLECTING SAMPLES...", kTextMuted, 1);
        return;
    }

    auto map_y = [&](uint32_t val, uint32_t lo, uint32_t hi) noexcept -> int16_t {
        const uint32_t span = (hi > lo) ? (hi - lo) : 1u;
        const uint32_t clamped = std::clamp(val, lo, hi);
        // Pure 32-bit integer scaling: (clamped - lo) <= 65535, kUsableH = 68 -> max 4.46M << 2^32.
        const uint32_t frac =
            ((clamped - lo) * static_cast<uint32_t>(kUsableH) + (span >> 1)) / span;
        return static_cast<int16_t>((kPlotY + kPlotH - 3) - static_cast<int32_t>(frac));
    };

    const uint32_t denom = static_cast<uint32_t>(count - 1u);
    auto map_x = [&](uint8_t k) noexcept -> int16_t {
        return static_cast<int16_t>(
            kPlotX + static_cast<int32_t>(
                         (static_cast<uint32_t>(k) * static_cast<uint32_t>(kPlotW - 1)) / denom));
    };

    if (show_i) {
        int16_t prev_x = map_x(0);
        int16_t prev_y = map_y(s.sparkline.sample_i(0), i_min, i_max);
        for (uint8_t k = 1; k < count; ++k) {
            const int16_t cur_x = map_x(k);
            const int16_t cur_y = map_y(s.sparkline.sample_i(k), i_min, i_max);
            c.draw_line(prev_x, prev_y, cur_x, cur_y, kITrace);
            prev_x = cur_x;
            prev_y = cur_y;
        }
    }

    if (show_v) {
        int16_t prev_x = map_x(0);
        int16_t prev_y = map_y(s.sparkline.sample_v(0), v_min, v_max);
        for (uint8_t k = 1; k < count; ++k) {
            const int16_t cur_x = map_x(k);
            const int16_t cur_y = map_y(s.sparkline.sample_v(k), v_min, v_max);
            c.draw_line(prev_x, prev_y, cur_x, cur_y, kVTrace);
            if (prev_y > kPlotY && cur_y > kPlotY) {
                c.draw_line(prev_x, static_cast<int16_t>(prev_y - 1), cur_x,
                            static_cast<int16_t>(cur_y - 1), kVTrace);
            }
            prev_x = cur_x;
            prev_y = cur_y;
        }
    }
}

void draw_focus_edit_strip(Canvas& c, const radio::SlotState& s, const DraftEdit& d,
                           bool live_edit_mode, bool tracked_group, uint16_t accent) noexcept {
    // When slot has a latched supervisory trip (and no active draft), show prominent TRIP clear banner.
    if (slot_is_tripped(s) && !d.active) {
        c.fill_round_rect(6, 100, 187, 16, 2, kToastErrBg);
        c.draw_round_rect(6, 100, 187, 16, 2, kErrRed);
        char tbuf[14];
        const auto ttag = fmt_trip_tag(tbuf, s);
        c.draw_text(10, 105, ttag, kWhite, 1);
        const bool can_clr = !s.output_on && !slot_force_off_latched(s);
        c.draw_text_right(189, 105, can_clr ? "C:CLEAR" : "WAIT OFF",
                          can_clr ? kBlAccent : kWarnAmber, 1);
        return;
    }

    if (d.active) {
        c.fill_round_rect(6, 100, 187, 16, 2, kEditBandBg);
        c.draw_round_rect(6, 100, 187, 16, 2, kEditBandEdge);
        c.draw_text(10, 105, tracked_group ? "TRK*" : "EDIT*", kWarnAmber, 1);
    } else {
        c.hline(10, 100, 179, kCardDivider);
        c.draw_text(10, 105, tracked_group ? "TRK" : (live_edit_mode ? "LIVE" : "SET"),
                    tracked_group ? kTrimText : (live_edit_mode ? kWarnAmber : kTextDim), 1);
    }

    const int16_t val_x = d.active ? 44 : (live_edit_mode ? 40 : 34);
    const uint16_t active_col = d.active ? kWhite : blend565(accent, kWhite, 130);
    const uint16_t passive_col = d.active ? kBlAccent : kTextDim;

    if (radio::is_load(s.type)) {
        const bool mode_touched = d.active && ((d.touched_mask & kDraftMode) != 0u);
        const radio::LoadMode m = mode_touched ? d.mode : s.load_mode;
        const std::string_view mname = radio::load_mode_name(m);
        if (d.field_idx == 0u) {
            c.fill_round_rect(val_x, 102, 26, 12, 2, d.active ? kEditBandEdge : kKeyPillBg);
            c.draw_text_center(static_cast<int16_t>(val_x + 13), 105, mname,
                               d.active ? kBg : active_col, 1);
        } else {
            c.draw_text(val_x, 105, mname, passive_col, 1);
        }

        char buf[14];
        std::string_view sv = "---";
        if (m == radio::LoadMode::CR) {
            const bool t = d.active && ((d.touched_mask & kDraftR) != 0u);
            if (t || (s.echo_valid_mask & radio::kEchoResistance)) {
                sv = fmt_milliohms(buf, t ? d.r_mohm : s.set_r_mohm);
            }
        } else if (m == radio::LoadMode::CP) {
            const bool t = d.active && ((d.touched_mask & kDraftP) != 0u);
            if (t || (s.echo_valid_mask & radio::kEchoPower)) {
                sv = fmt_milliwatts(buf, t ? d.p_mw : s.set_p_mw);
            }
        } else if (m == radio::LoadMode::CV) {
            const bool t = d.active && ((d.touched_mask & kDraftV) != 0u);
            if (t || (s.echo_valid_mask & radio::kEchoVoltage)) {
                sv = fmt_millivolts(buf, t ? d.mv : s.set_mv);
            }
        } else {
            const bool t = d.active && ((d.touched_mask & kDraftI) != 0u);
            if (t || (s.echo_valid_mask & radio::kEchoCurrent)) {
                sv = fmt_milliamps(buf, t ? d.ma : s.set_ma);
            }
        }
        const int16_t vx2 = static_cast<int16_t>(val_x + 34);
        if (d.field_idx == 1u) {
            const int16_t pw = static_cast<int16_t>(font_text_width(sv, 1) + 8);
            c.fill_round_rect(vx2, 102, pw, 12, 2, d.active ? kEditBandEdge : kKeyPillBg);
            c.draw_text(static_cast<int16_t>(vx2 + 4), 105, sv, d.active ? kBg : active_col, 1);
        } else {
            c.draw_text(vx2, 105, sv, passive_col, 1);
        }
        return;
    }

    // For untouched fields while editing, ALWAYS show live module echo so host changes remain visible!
    const bool v_touched = d.active && ((d.touched_mask & kDraftV) != 0u);
    const bool i_touched = d.active && ((d.touched_mask & kDraftI) != 0u);
    char vbuf[12];
    char ibuf[12];
    const std::string_view vsv =
        (v_touched || (s.echo_valid_mask & radio::kEchoVoltage))
            ? fmt_millivolts(vbuf, v_touched ? d.mv : s.set_mv)
            : std::string_view("---");
    const std::string_view isv =
        (i_touched || (s.echo_valid_mask & radio::kEchoCurrent))
            ? fmt_milliamps(ibuf, i_touched ? d.ma : s.set_ma)
            : std::string_view("---");

    if (d.field_idx == 0u) {
        const int16_t pw = static_cast<int16_t>(font_text_width(vsv, 1) + 6);
        c.fill_round_rect(val_x, 102, pw, 12, 2, d.active ? kEditBandEdge : kKeyPillBg);
        c.draw_text(static_cast<int16_t>(val_x + 3), 105, vsv, d.active ? kBg : active_col, 1);
    } else {
        c.draw_text(static_cast<int16_t>(val_x + 3), 105, vsv,
                    v_touched ? kWarnAmber : passive_col, 1);
    }

    const int16_t iw = static_cast<int16_t>(font_text_width(isv, 1) + 6);
    const int16_t ix = static_cast<int16_t>(190 - iw);
    if (d.field_idx == 1u) {
        c.fill_round_rect(ix, 102, iw, 12, 2, d.active ? kEditBandEdge : kKeyPillBg);
        c.draw_text(static_cast<int16_t>(ix + 3), 105, isv, d.active ? kBg : active_col, 1);
    } else {
        c.draw_text(static_cast<int16_t>(ix + 3), 105, isv,
                    i_touched ? kWarnAmber : passive_col, 1);
    }
}

void draw_focus_view(Canvas& c, const UiState& st, const DashboardViewData& data) noexcept {
    if (!data.slots || !data.slots[st.focused_slot].paired) {
        draw_no_paired_view(c, st, data);
        return;
    }

    const uint8_t slot_idx = st.focused_slot;
    const radio::SlotState& s = data.slots[slot_idx];
    const uint16_t accent = sanitize_accent(slot_idx, s.color_rgb565);
    const bool live = (s.link == radio::LinkStatus::Online || s.link == radio::LinkStatus::Stale);
    const bool tracked_group =
        (!radio::is_load(s.type) && data.cfg != nullptr &&
         data.cfg->config().group.track_voltage &&
         ((data.cfg->config().group.member_mask & static_cast<uint8_t>(1u << slot_idx)) != 0u));

    // 1. Sub-header strip (y = 24..44)
    if (c.strip_y() < 45 && c.strip_y() + c.strip_height() > 24) {
        c.fill_rect(0, 24, hal::kScreenW, 20, blend565(kCardBg, accent, 26));
        c.fill_rect(0, 24, 4, 20, accent);
        c.hline(0, 44, hal::kScreenW, kCardBorder);

        char ch_lbl[4] = {'C', 'H', static_cast<char>('1' + slot_idx), '\0'};
        c.draw_text(9, 31, std::string_view(ch_lbl, 3), accent, 1);
        const std::string_view name_lbl = slot_display_label(s);
        c.draw_text(32, 31, name_lbl, kWhite, 1);

        int16_t bx = static_cast<int16_t>(32 + font_text_width(name_lbl, 1) + 5);
        const PillSpec pill = slot_pill_spec(s);
        c.fill_round_rect(bx, 28, 30, 13, 2, pill.bg);
        c.draw_text_center(static_cast<int16_t>(bx + 15), 31, pill.text, pill.fg, 1);
        bx = static_cast<int16_t>(bx + 34);

        if (s.confirm_state == radio::ConfirmState::Failed && bx <= 162) {
            c.fill_round_rect(bx, 28, 38, 13, 2, kPillErrBg);
            c.draw_text_center(static_cast<int16_t>(bx + 19), 31, "NOACK", kWhite, 1);
            bx = static_cast<int16_t>(bx + 42);
        } else if (slot_has_mismatch(s) && bx <= 166) {
            c.fill_round_rect(bx, 28, 32, 13, 2, kPillStaleBg);
            c.draw_text_center(static_cast<int16_t>(bx + 16), 31, "MISM", kWhite, 1);
            bx = static_cast<int16_t>(bx + 36);
        } else if (s.confirm_state == radio::ConfirmState::Pending && bx <= 166) {
            c.fill_round_rect(bx, 28, 32, 13, 2, kPillSyncBg);
            c.draw_text_center(static_cast<int16_t>(bx + 16), 31, "SYNC", kWhite, 1);
            bx = static_cast<int16_t>(bx + 36);
        } else if (st.draft.active && bx <= 162) {
            c.fill_round_rect(bx, 28, 36, 13, 2, kEditBandBg);
            c.draw_round_rect(bx, 28, 36, 13, 2, kEditBandEdge);
            c.draw_text_center(static_cast<int16_t>(bx + 18), 31, "EDIT*", kWarnAmber, 1);
            bx = static_cast<int16_t>(bx + 40);
        }
        if (tracked_group && bx <= 174) {
            c.fill_round_rect(bx, 28, 24, 13, 2, kPillTrimBg);
            c.draw_text_center(static_cast<int16_t>(bx + 12), 31, "TRK", kTrimText, 1);
            bx = static_cast<int16_t>(bx + 28);
        }
        if (slot_has_soft_limit(s) && bx <= 174) {
            c.fill_round_rect(bx, 28, 24, 13, 2, kWdtArmBg);
            c.draw_text_center(static_cast<int16_t>(bx + 12), 31, "LIM", kBlAccent, 1);
            bx = static_cast<int16_t>(bx + 28);
        }
        if (s.has_cal_trim() && bx <= 174) {
            c.fill_round_rect(bx, 28, 24, 13, 2, kPillTrimBg);
            c.draw_text_center(static_cast<int16_t>(bx + 12), 31, "TRM", kTrimText, 1);
            bx = static_cast<int16_t>(bx + 28);
        }
        if (s.locked && bx <= 170) {
            c.fill_round_rect(bx, 28, 28, 13, 2, kPillLockBg);
            c.draw_text_center(static_cast<int16_t>(bx + 14), 31, "LCK", kWhite, 1);
            bx = static_cast<int16_t>(bx + 32);
        }
        if (s.error_flags != 0u && bx <= 174) {
            c.fill_round_rect(bx, 28, 24, 13, 2, kPillErrBg);
            c.draw_text_center(static_cast<int16_t>(bx + 12), 31, "ERR", kWhite, 1);
        }

        char buf[14];
        c.draw_text(204, 31, "IN", kTextDim, 1);
        c.draw_text_right(268, 31, live ? fmt_millivolts(buf, s.in_mv) : "--.--V", kTextMain, 1);
        c.draw_text_right(314, 31, live ? fmt_deci_celsius(buf, s.temp_dc) : "--.-C",
                          kBlAccent, 1);
    }

    // 2. Main 3x V/I readouts + Interactive Edit Strip + Energy/Link card (y = 46..119)
    if (c.strip_y() < 120 && c.strip_y() + c.strip_height() > 45) {
        c.fill_round_rect(4, 47, 191, 71, 3, kCardBg);
        const uint16_t main_border =
            slot_is_tripped(s) ? kErrRed : (st.draft.active ? kEditBandEdge : kCardBorder);
        c.draw_round_rect(4, 47, 191, 71, 3, main_border);

        char v_buf[12];
        char i_buf[12];
        const uint16_t v_col = (live && s.output_on) ? kWhite : kTextMuted;
        const uint16_t i_col =
            (live && s.output_on) ? blend565(kTextMain, kITrace, 120) : kTextMuted;

        if (!live) {
            c.draw_text_center(99, 58,
                               s.link == radio::LinkStatus::InfoQuery ? "SYNCING" : "OFFLINE",
                               s.link == radio::LinkStatus::InfoQuery ? kSyncTeal : kTextMuted, 2);
            c.draw_text_center(99, 82, "WAITING RADIO TELEMETRY", kTextDim, 1);
        } else {
            c.draw_text(11, 51, fmt_millivolts(v_buf, s.out_mv), v_col, 3);
            c.draw_text(11, 76, fmt_milliamps(i_buf, s.out_ma), i_col, 3);

            char w_buf[12];
            c.draw_text_right(190, 51, "POWER", kTextDim, 1);
            c.draw_text_right(190, 61, fmt_milliwatts(w_buf, s.out_mw()),
                              s.output_on ? accent : kTextMuted, 1);

            char on_buf[12];
            c.draw_text_right(190, 77, "ON TIME", kTextDim, 1);
            c.draw_text_right(190, 87, fmt_uptime(on_buf, s.on_ms / 1000u),
                              s.output_on ? kTextMain : kTextMuted, 1);

            draw_focus_edit_strip(c, s, st.draft, st.live_edit_mode, tracked_group, accent);
        }

        c.fill_round_rect(199, 47, 117, 71, 3, kCardBg);
        c.draw_round_rect(199, 47, 117, 71, 3, kCardBorder);

        char ebuf[14];
        const uint32_t mwh = static_cast<uint32_t>(s.energy_mwh_x1000 / 1000u);
        const uint32_t mah = static_cast<uint32_t>(s.charge_mah_x1000 / 1000u);

        c.draw_text(204, 52, "Wh", kTextDim, 1);
        c.draw_text_right(311, 52, fmt_energy_wh(ebuf, mwh), kVTrace, 1);

        c.draw_text(204, 63, "Ah", kTextDim, 1);
        c.draw_text_right(311, 63, fmt_charge_ah(ebuf, mah), kITrace, 1);

        c.hline(204, 73, 107, kCardDivider);

        const uint8_t pct = s.ack_percent();
        const uint16_t pct_col = (pct >= 90u) ? kOkGreen : ((pct >= 60u) ? kWarnAmber : kErrRed);
        c.draw_text(204, 78, "ACK", kTextDim, 1);
        c.draw_text_right(311, 78, fmt_pct(ebuf, pct), pct_col, 1);

        c.draw_text(204, 89, "RX", kTextDim, 1);
        c.draw_text_right(311, 89, fmt_uint(ebuf, s.rx_count), kTextMain, 1);

        c.draw_text(204, 100, "MISS", kTextDim, 1);
        c.draw_text_right(311, 100, fmt_uint(ebuf, s.missed_consecutive),
                          s.missed_consecutive > 0u ? kWarnAmber : kTextMain, 1);

        if (slot_has_soft_limit(s)) {
            c.draw_text(204, 109, "LIM", kBlAccent, 1);
            if (s.soft_max_mv > 0u) {
                c.draw_text_right(311, 109, fmt_millivolts(ebuf, s.soft_max_mv), kBlAccent, 1);
            } else if (s.soft_max_ma > 0u) {
                c.draw_text_right(311, 109, fmt_milliamps(ebuf, s.soft_max_ma), kBlAccent, 1);
            } else {
                c.draw_text_right(311, 109, fmt_milliwatts(ebuf, s.soft_max_mw), kBlAccent, 1);
            }
        } else {
            c.draw_text(204, 109, "CH", kTextDim, 1);
            c.draw_text_right(311, 109, fmt_uint(ebuf, s.rf_ch), kTextDim, 1);
        }
    }

    const seq::ChannelSequence* seq_ch = data.seq ? &data.seq->channel(slot_idx) : nullptr;
    const bool show_seq_banner =
        (seq_ch != nullptr && seq_ch->step_count > 0u && seq_ch->state != seq::State::Idle);
    if (show_seq_banner) {
        draw_focus_seq_banner(c, *seq_ch, data.now_ms);
        draw_sparkline_box(c, s, st.spark_mode, st.spark_cache, 141, 72);
    } else {
        draw_sparkline_box(c, s, st.spark_mode, st.spark_cache, 121, 92);
    }
}

// -----------------------------------------------------------------------------
// On-Device Soft-Limit Editor Modal (Defect #4: only panel may raise/clear limits)
// -----------------------------------------------------------------------------

[[nodiscard]] std::string_view limit_step_label(const LimitEditorState& le) noexcept {
    const uint8_t si = (le.step_idx < 3u) ? le.step_idx : 1u;
    if (le.row == 1u) {
        static constexpr std::string_view kLbl[3] = {"B:0.1V", "B:1.0V", "B:5.0V"};
        return kLbl[si];
    }
    if (le.row == 2u) {
        static constexpr std::string_view kLbl[3] = {"B:0.1A", "B:0.5A", "B:1.0A"};
        return kLbl[si];
    }
    if (le.row == 3u) {
        static constexpr std::string_view kLbl[3] = {"B:1W", "B:10W", "B:50W"};
        return kLbl[si];
    }
    return "B:STEP";
}

void draw_limit_editor_view(Canvas& c, const UiState& st, const DashboardViewData& data) noexcept {
    const LimitEditorState& le = st.limit_editor;
    const radio::SlotState empty_slot{};
    const radio::SlotState& s =
        (data.slots && le.slot_idx < radio::kNumSlots) ? data.slots[le.slot_idx] : empty_slot;
    const auto hard = radio::module_ratings(s.type);
    const uint16_t accent = sanitize_accent(le.slot_idx, s.color_rgb565);

    // Sub-header strip (y = 24..43)
    if (c.strip_y() < 44 && c.strip_y() + c.strip_height() > 24) {
        c.fill_rect(0, 24, hal::kScreenW, 19, blend565(kCardBg, kWarnAmber, 26));
        c.fill_rect(0, 24, 4, 19, kWarnAmber);
        c.hline(0, 43, hal::kScreenW, kCardBorder);
        c.draw_text(10, 30, "SOFT LIMITS (ON-DEVICE)", kWhite, 1);

        c.fill_round_rect(218, 27, 96, 13, 2, le.dirty ? kEditBandBg : kPillOnBg);
        c.draw_round_rect(218, 27, 96, 13, 2, le.dirty ? kEditBandEdge : kOkGreen);
        c.draw_text_center(266, 30, le.dirty ? "MODIFIED*" : "CAN RAISE/CLR",
                           le.dirty ? kWarnAmber : kWhite, 1);
    }

    auto draw_row_box = [&](uint8_t row_idx, int16_t ry, uint16_t row_acc) noexcept -> bool {
        constexpr int16_t kX = 8;
        constexpr int16_t kW = 304;
        constexpr int16_t kH = 24;
        if (c.strip_y() >= ry + kH || c.strip_y() + c.strip_height() <= ry) {
            return false;
        }
        const bool sel = (le.row == row_idx);
        c.fill_round_rect(kX, ry, kW, kH, 3, sel ? kCardFocusBg : kCardBg);
        c.draw_round_rect(kX, ry, kW, kH, 3, sel ? row_acc : kCardBorder);
        if (sel) {
            c.fill_rect(static_cast<int16_t>(kX + 2), static_cast<int16_t>(ry + 4), 3,
                        static_cast<int16_t>(kH - 8), row_acc);
        }
        return true;
    };

    // Row 0 (y = 48..72): Target Channel Selector
    if (draw_row_box(0u, 48, accent)) {
        const bool sel = (le.row == 0u);
        c.draw_text(18, 56, "CHANNEL", sel ? accent : kTextDim, 1);

        char ch_lbl[20];
        ch_lbl[0] = '<'; ch_lbl[1] = ' ';
        ch_lbl[2] = 'C'; ch_lbl[3] = 'H'; ch_lbl[4] = static_cast<char>('1' + le.slot_idx);
        ch_lbl[5] = ' ';
        const std::string_view mname = slot_display_label(s);
        std::size_t pos = 6u;
        for (std::size_t i = 0; i < mname.size() && pos + 3u < sizeof(ch_lbl); ++i) {
            ch_lbl[pos++] = mname[i];
        }
        ch_lbl[pos++] = ' '; ch_lbl[pos++] = '>';
        c.fill_round_rect(90, 52, 124, 16, 2, sel ? kKeyActiveBg : kKeyPillBg);
        c.draw_text_center(152, 56, std::string_view(ch_lbl, pos), kWhite, 1);

        c.draw_text_right(304, 56, s.paired ? radio::module_type_name(s.type) : "UNPAIRED",
                          s.paired ? kTextDim : kErrRed, 1);
    }

    // Row 1 (y = 76..100): Max Voltage soft limit
    if (draw_row_box(1u, 76, kVTrace)) {
        const bool sel = (le.row == 1u);
        c.draw_text(18, 84, "MAX VOLT", sel ? kVTrace : kTextDim, 1);

        char vbuf[14];
        char hbuf[14];
        const bool active = (le.max_mv > 0u);
        const std::string_view vsv = active ? fmt_millivolts(vbuf, le.max_mv)
                                            : std::string_view("HARD (UNLIM)");
        c.fill_round_rect(90, 80, 92, 16, 2,
                          active ? (sel ? kEditBandBg : kWdtArmBg) : kKeyPillBg);
        c.draw_round_rect(90, 80, 92, 16, 2,
                          active ? kWarnAmber : (sel ? kVTrace : kKeyPillBorder));
        c.draw_text_center(136, 84, vsv, active ? kWhite : kTextDim, 1);

        const uint32_t bar_val = active ? le.max_mv : hard.max_mv;
        const uint32_t bar_max = (hard.max_mv > 0u) ? hard.max_mv : 30000u;
        c.draw_bar(190, 92, 114, 4, bar_val, bar_max, active ? kVTrace : kTextMuted, kBarTrack);
        c.draw_text(190, 81, "HARD:", kTextMuted, 1);
        c.draw_text_right(304, 81, fmt_millivolts(hbuf, hard.max_mv), kTextDim, 1);
    }

    // Row 2 (y = 104..128): Max Current soft limit
    if (draw_row_box(2u, 104, kITrace)) {
        const bool sel = (le.row == 2u);
        c.draw_text(18, 112, "MAX CURR", sel ? kITrace : kTextDim, 1);

        char ibuf[14];
        char hbuf[14];
        const bool active = (le.max_ma > 0u);
        const std::string_view isv = active ? fmt_milliamps(ibuf, le.max_ma)
                                            : std::string_view("HARD (UNLIM)");
        c.fill_round_rect(90, 108, 92, 16, 2,
                          active ? (sel ? kEditBandBg : kWdtArmBg) : kKeyPillBg);
        c.draw_round_rect(90, 108, 92, 16, 2,
                          active ? kWarnAmber : (sel ? kITrace : kKeyPillBorder));
        c.draw_text_center(136, 112, isv, active ? kWhite : kTextDim, 1);

        const uint32_t bar_val = active ? le.max_ma : hard.max_ma;
        const uint32_t bar_max = (hard.max_ma > 0u) ? hard.max_ma : 5000u;
        c.draw_bar(190, 120, 114, 4, bar_val, bar_max, active ? kITrace : kTextMuted, kBarTrack);
        c.draw_text(190, 109, "HARD:", kTextMuted, 1);
        c.draw_text_right(304, 109, fmt_milliamps(hbuf, hard.max_ma), kTextDim, 1);
    }

    // Row 3 (y = 132..156): Max Power soft limit
    if (draw_row_box(3u, 132, kOkGreen)) {
        const bool sel = (le.row == 3u);
        c.draw_text(18, 140, "MAX PWR", sel ? kOkGreen : kTextDim, 1);

        char wbuf[14];
        char hbuf[14];
        const bool active = (le.max_mw > 0u);
        const std::string_view wsv = active ? fmt_milliwatts(wbuf, le.max_mw)
                                            : std::string_view("HARD (UNLIM)");
        c.fill_round_rect(90, 136, 92, 16, 2,
                          active ? (sel ? kEditBandBg : kWdtArmBg) : kKeyPillBg);
        c.draw_round_rect(90, 136, 92, 16, 2,
                          active ? kWarnAmber : (sel ? kOkGreen : kKeyPillBorder));
        c.draw_text_center(136, 140, wsv, active ? kWhite : kTextDim, 1);

        const uint32_t bar_val = active ? le.max_mw : hard.max_mw;
        const uint32_t bar_max = (hard.max_mw > 0u) ? hard.max_mw : 90000u;
        c.draw_bar(190, 148, 114, 4, bar_val, bar_max, active ? kOkGreen : kTextMuted, kBarTrack);
        c.draw_text(190, 137, "HARD:", kTextMuted, 1);
        c.draw_text_right(304, 137, fmt_milliwatts(hbuf, hard.max_mw), kTextDim, 1);
    }

    // Row 4 (y = 160..184): Clear all soft limits back to module hard rating
    if (draw_row_box(4u, 160, kErrRed)) {
        const bool sel = (le.row == 4u);
        const bool armed = sel && le.clear_armed;
        c.draw_text(18, 168, armed ? "CONFIRM CLEAR ALL LIMITS?" : "CLEAR ALL LIMITS TO HARD",
                    armed ? kErrRed : (sel ? kWhite : kTextMain), 1);
        c.fill_round_rect(236, 164, 68, 16, 2, (sel || armed) ? kKeyKillBg : kKeyPillBg);
        c.draw_text_center(270, 168, armed ? "C:YES!" : "C:CLEAR", kWhite, 1);
    }

    // Policy note strip (y = 188..198)
    if (c.strip_y() < 200 && c.strip_y() + c.strip_height() > 186) {
        c.draw_text_center(hal::kScreenW / 2, 188,
                           "USB TIGHTENS ONLY | C:APPLY | HOLD C:FLASH", kTextDim, 1);
    }
}

// -----------------------------------------------------------------------------
// Tools View — Presets (1..4), Groups, Seq, Soft Limits, Remote Lock & Settings
// -----------------------------------------------------------------------------

void draw_tools_row_bg(Canvas& c, int16_t y, bool selected, uint16_t accent) noexcept {
    constexpr int16_t kX = 6;
    constexpr int16_t kW = 306;
    constexpr int16_t kH = 15;
    if (c.strip_y() >= y + kH || c.strip_y() + c.strip_height() <= y) {
        return;
    }
    c.fill_round_rect(kX, y, kW, kH, 3, selected ? kCardFocusBg : kCardBg);
    c.draw_round_rect(kX, y, kW, kH, 3, selected ? accent : kCardBorder);
    if (selected) {
        c.fill_rect(static_cast<int16_t>(kX + 2), static_cast<int16_t>(y + 3), 3,
                    static_cast<int16_t>(kH - 6), accent);
    }
}

void draw_tools_view(Canvas& c, const UiState& st, const DashboardViewData& data) noexcept {
    const config::PersistentConfig default_cfg{};
    const config::PersistentConfig& cfg =
        data.cfg ? data.cfg->config() : default_cfg;

    // Sub-header strip (y = 24..42)
    if (c.strip_y() < 43 && c.strip_y() + c.strip_height() > 24) {
        c.fill_rect(0, 24, hal::kScreenW, 18, blend565(kCardBg, kBrandAccent, 24));
        c.fill_rect(0, 24, 4, 18, kBrandAccent);
        c.hline(0, 42, hal::kScreenW, kCardBorder);
        c.draw_text(10, 30, "TOOLS / SAFETY / CFG", kWhite, 1);

        // Scroll position indicator (e.g. "7/12")
        char sbuf[10];
        const auto cur_sv = fmt_uint(std::span<char>(sbuf, 4),
                                     static_cast<uint32_t>(st.tools_cursor) + 1u);
        std::size_t spos = cur_sv.size();
        sbuf[spos++] = '/';
        const auto tot_sv = fmt_uint(std::span<char>(sbuf + spos, 4), UiState::kToolsItemCount);
        spos += tot_sv.size();
        c.draw_text(196, 30, std::string_view(sbuf, spos), kTextDim, 1);

        if (data.cfg && data.cfg->active_page() != config::kNoActivePage) {
            char fbuf[16];
            fbuf[0] = 'P';
            fbuf[1] = static_cast<char>('0' + data.cfg->active_page());
            fbuf[2] = ' ';
            fbuf[3] = '#';
            const auto seq_sv = fmt_uint(std::span<char>(fbuf + 4, 10), cfg.seq);
            c.draw_text_right(313, 30, std::string_view(fbuf, 4 + seq_sv.size()), kOkGreen, 1);
        } else {
            c.draw_text_right(313, 30, "DEFAULTS", kTextDim, 1);
        }
    }

    // Compact scrollbar on right margin (x = 315..317, y = 44..210)
    if (c.strip_y() < 212 && c.strip_y() + c.strip_height() > 43) {
        c.fill_rect(315, 44, 3, 166, kBarTrack);
        const int16_t thumb_h =
            static_cast<int16_t>((166u * UiState::kToolsVisibleRows) / UiState::kToolsItemCount);
        const uint8_t max_scroll = UiState::kToolsItemCount - UiState::kToolsVisibleRows;
        const int16_t thumb_y = static_cast<int16_t>(
            44 + ((max_scroll > 0u) ? ((166 - thumb_h) * st.tools_scroll) / max_scroll : 0));
        c.fill_rect(315, thumb_y, 3, thumb_h, kBrandAccent);
    }

    // 10 visible rows out of 12: y = 43 + vis * 17 (height 15, 2px gap -> ends at 211)
    const uint8_t start_row = st.tools_scroll;
    const uint8_t end_row =
        std::min<uint8_t>(UiState::kToolsItemCount,
                          static_cast<uint8_t>(start_row + UiState::kToolsVisibleRows));

    for (uint8_t row = start_row; row < end_row; ++row) {
        const uint8_t vis = static_cast<uint8_t>(row - start_row);
        const auto ry = static_cast<int16_t>(43 + vis * 17);
        if (c.strip_y() >= ry + 15 || c.strip_y() + c.strip_height() <= ry) {
            continue;
        }
        const bool sel = (st.tools_cursor == row);
        const int16_t ty = static_cast<int16_t>(ry + 4);

        if (row < config::kNumPresets) {
            const auto& pr = cfg.presets[row];
            draw_tools_row_bg(c, ry, sel, kBrandAccent);

            char plbl[10] = {'P', 'R', 'E', 'S', 'E', 'T', ' ', static_cast<char>('1' + row), '\0'};
            c.draw_text(14, ty, std::string_view(plbl, 8), sel ? kBrandAccent : kTextDim, 1);

            if (pr.valid) {
                const std::string_view pname = (pr.name[0] != '\0') ? std::string_view(pr.name)
                                                                    : std::string_view("SAVED");
                c.draw_text(74, ty, pname, kWhite, 1);

                uint8_t active_ch = 0u;
                for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                    if (pr.slots[i].active) {
                        ++active_ch;
                    }
                }
                char cbuf[6] = {static_cast<char>('0' + active_ch), ' ', 'C', 'H', '\0'};
                c.draw_text(182, ty, std::string_view(cbuf, 4), kTextDim, 1);

                c.fill_round_rect(252, static_cast<int16_t>(ry + 2), 54, 12, 2,
                                  sel ? kKeyActiveBg : kKeyPillBg);
                c.draw_text_center(279, ty, "C:LOAD", kWhite, 1);
            } else {
                c.draw_text(74, ty, "(EMPTY)", kTextMuted, 1);
                c.draw_text_right(304, ty, "HOLD C:SAVE", sel ? kBlAccent : kTextMuted, 1);
            }
            continue;
        }

        if (row == 4u) {
            // Linked Channel Group row
            draw_tools_row_bg(c, ry, sel, kOkGreen);
            c.draw_text(14, ty, "GROUP:", sel ? kOkGreen : kTextDim, 1);

            char mbuf[20];
            c.draw_text(56, ty, fmt_group_mask(mbuf, cfg.group.member_mask), kWhite, 1);

            // Track-V badge
            const uint16_t tv_bg = cfg.group.track_voltage ? kPillTrimBg : kKeyPillBg;
            c.fill_round_rect(196, static_cast<int16_t>(ry + 2), 48, 12, 2, tv_bg);
            c.draw_text_center(220, ty, cfg.group.track_voltage ? "TRK:ON" : "TRK:OFF",
                               cfg.group.track_voltage ? kTrimText : kTextDim, 1);

            // Group output state pill (includes pending ON!)
            bool any_grp_on = false;
            if (data.slots) {
                for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                    if ((cfg.group.member_mask & static_cast<uint8_t>(1u << i)) != 0u &&
                        slot_wants_off_on_toggle(data.slots[i])) {
                        any_grp_on = true;
                        break;
                    }
                }
            }
            c.fill_round_rect(250, static_cast<int16_t>(ry + 2), 56, 12, 2,
                              any_grp_on ? kPillCvBg : kPillOffBg);
            c.draw_text_center(278, ty, any_grp_on ? "OUT:ON" : "OUT:OFF", kWhite, 1);
            continue;
        }

        if (row == 5u) {
            // List / Sequence Mode control row
            const uint8_t sidx = (st.tools_seq_slot < radio::kNumSlots) ? st.tools_seq_slot : 0u;
            const seq::ChannelSequence empty_cs{};
            const seq::ChannelSequence& cs = data.seq ? data.seq->channel(sidx) : empty_cs;
            const bool running = (cs.state == seq::State::Running);
            const bool paused = (cs.state == seq::State::Paused);
            const bool faulted = (cs.state == seq::State::Faulted);
            draw_tools_row_bg(c, ry, sel, kSyncTeal);

            char ch_lbl[9] = {'S', 'E', 'Q', ' ', 'C', 'H', static_cast<char>('1' + sidx), ':', '\0'};
            c.draw_text(14, ty, std::string_view(ch_lbl, 8), sel ? kSyncTeal : kTextDim, 1);

            if (running || paused) {
                char info_buf[24];
                std::size_t pos = 0;
                const char* pfx = running ? "RUN " : "PAUS ";
                for (const char* q = pfx; *q != '\0'; ++q) info_buf[pos++] = *q;
                const auto s1 = fmt_uint(std::span<char>(info_buf + pos, 4),
                                         static_cast<uint32_t>(cs.current_step) + 1u);
                pos += s1.size();
                info_buf[pos++] = '/';
                const auto s2 = fmt_uint(std::span<char>(info_buf + pos, 4), cs.step_count);
                pos += s2.size();
                info_buf[pos++] = ' ';
                info_buf[pos++] = 'L';
                const auto l1 = fmt_uint(std::span<char>(info_buf + pos, 5), cs.current_loop());
                pos += l1.size();
                c.draw_text(68, ty, std::string_view(info_buf, pos),
                            running ? kOkGreen : kWarnAmber, 1);
            } else if (faulted) {
                c.draw_text(68, ty, "FAULT", kErrRed, 1);
            } else if (cs.step_count > 0u) {
                char rbuf[16];
                rbuf[0] = 'R'; rbuf[1] = 'D'; rbuf[2] = 'Y'; rbuf[3] = ' ';
                const auto nsv = fmt_uint(std::span<char>(rbuf + 4, 4), cs.step_count);
                std::size_t pos = 4u + nsv.size();
                rbuf[pos++] = ' '; rbuf[pos++] = 'S'; rbuf[pos++] = 'T'; rbuf[pos++] = 'P';
                c.draw_text(68, ty, std::string_view(rbuf, pos), kWhite, 1);
            } else {
                c.draw_text(68, ty, "(NO STEPS)", kTextMuted, 1);
            }

            const std::string_view act_lbl =
                running ? "C:PAUSE"
                        : (paused ? "C:RESUM" : (cs.step_count > 0u ? "C:START" : "EMPTY"));
            const uint16_t act_bg =
                running ? kPillCcBg
                        : (paused ? kKeyActiveBg : (cs.step_count > 0u ? kKeyApplyBg : kPillOffBg));
            c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 12, 2, act_bg);
            c.draw_text_center(274, ty, act_lbl, kWhite, 1);
            continue;
        }

        if (row == 6u) {
            // Row 6: On-device Soft Limits editor (Defect #4)
            draw_tools_row_bg(c, ry, sel, kWarnAmber);
            c.draw_text(14, ty, "SOFT LIMITS", sel ? kWarnAmber : kTextMain, 1);

            uint8_t lim_cnt = 0u;
            if (data.slots) {
                for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                    if (data.slots[i].paired && slot_has_soft_limit(data.slots[i])) {
                        ++lim_cnt;
                    }
                }
            }
            if (lim_cnt > 0u) {
                char lbuf[14] = {static_cast<char>('0' + lim_cnt), ' ', 'C', 'H', ' ', 'A', 'C',
                                 'T', 'I', 'V', 'E', '\0'};
                c.draw_text(104, ty, std::string_view(lbuf, 11), kBlAccent, 1);
            } else {
                c.draw_text(104, ty, "ALL HARD", kTextDim, 1);
            }

            c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 12, 2,
                              sel ? kKeyEditBg : kKeyPillBg);
            c.draw_text_center(274, ty, "C:EDIT", kWhite, 1);
            continue;
        }

        if (row == 7u) {
            // Row 7: On-device Remote Lock toggle (Defect #6)
            draw_tools_row_bg(c, ry, sel, st.remote_locked ? kErrRed : kWarnAmber);
            c.draw_text(14, ty, "REMOTE LOCK", sel ? kWhite : kTextMain, 1);
            c.draw_text(104, ty, st.remote_locked ? "USB WRITES BLOCKED" : "USB CONTROL OPEN",
                        st.remote_locked ? kWarnAmber : kTextDim, 1);
            c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 12, 2,
                              st.remote_locked ? kPillErrBg : kPillOffBg);
            c.draw_text_center(274, ty, st.remote_locked ? "LOC:ON" : "LOC:OFF", kWhite, 1);
            continue;
        }

        if (row == 8u) {
            // Edit mode: CONFIRM vs LIVE
            draw_tools_row_bg(c, ry, sel, kWarnAmber);
            c.draw_text(14, ty, "EDIT MODE", sel ? kWhite : kTextMain, 1);
            c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 12, 2,
                              st.live_edit_mode ? kPillCcBg : kKeyActiveBg);
            c.draw_text_center(274, ty, st.live_edit_mode ? "LIVE" : "CONFIRM", kWhite, 1);
            continue;
        }

        if (row == 9u) {
            // Buzzer: ON vs MUTE
            draw_tools_row_bg(c, ry, sel, kBlAccent);
            c.draw_text(14, ty, "BUZZER", sel ? kWhite : kTextMain, 1);
            c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 12, 2,
                              st.buzzer_enabled ? kPillCvBg : kPillOffBg);
            c.draw_text_center(274, ty, st.buzzer_enabled ? "ON" : "MUTE", kWhite, 1);
            continue;
        }

        if (row == 10u) {
            // Row 10: SAVE CONFIG TO FLASH
            draw_tools_row_bg(c, ry, sel, kKeyApplyBg);
            c.draw_text(14, ty, "SAVE CONFIG TO FLASH", sel ? kOkGreen : kTextMain, 1);
            c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 11, 2,
                              sel ? kKeyApplyBg : kKeyPillBg);
            c.draw_text_center(274, ty, "C:SAVE", kWhite, 1);
            continue;
        }

        // Row 11: GUIDED PAIRING & RF CH
        draw_tools_row_bg(c, ry, sel, kSyncTeal);
        c.draw_text(14, ty, "GUIDED PAIRING & RF CH", sel ? kBrandAccent : kTextMain, 1);
        c.fill_round_rect(242, static_cast<int16_t>(ry + 2), 64, 11, 2,
                          sel ? kKeyActiveBg : kKeyPillBg);
        c.draw_text_center(274, ty, "C:OPEN", kWhite, 1);
    }
}

// -----------------------------------------------------------------------------
// Inline Toast Banner (y = 197..213)
// -----------------------------------------------------------------------------

void draw_toast(Canvas& c, const UiState& st) noexcept {
    if (st.toast_len == 0u) {
        return;
    }
    constexpr int16_t kY = 197;
    constexpr int16_t kH = 16;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }
    const std::string_view msg(st.toast_text, st.toast_len);
    const int16_t w = static_cast<int16_t>(std::min<int32_t>(300, font_text_width(msg, 1) + 22));
    const int16_t x = static_cast<int16_t>((hal::kScreenW - w) / 2);
    const uint16_t bg = st.toast_is_error ? kToastErrBg : kToastInfoBg;
    const uint16_t edge = st.toast_is_error ? kErrRed : kBrandAccent;
    c.fill_round_rect(x, kY, w, kH, 3, bg);
    c.draw_round_rect(x, kY, w, kH, 3, edge);
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 5), msg, kWhite, 1);
}

// -----------------------------------------------------------------------------
// Bottom Softkey Bar (y = 216..239) — Home / Focus / Tools / Limits
// -----------------------------------------------------------------------------

void draw_softkey_pill(Canvas& c, int16_t x, int16_t y, int16_t w, int16_t h,
                       std::string_view label, uint16_t bg, uint16_t fg,
                       uint16_t border = kKeyPillBorder) noexcept {
    c.fill_round_rect(x, y, w, h, 2, bg);
    c.draw_round_rect(x, y, w, h, 2, border);
    c.draw_text_center(static_cast<int16_t>(x + w / 2), static_cast<int16_t>(y + 3), label, fg, 1);
}

void draw_bottom_bar(Canvas& c, const UiState& st, const DashboardViewData& data) noexcept {
    if (c.strip_y() + c.strip_height() <= kBottomBarY) {
        return;
    }
    c.hline(0, kBottomBarY, hal::kScreenW, kTopBarLine);
    c.fill_rect(0, static_cast<int16_t>(kBottomBarY + 1), hal::kScreenW,
                static_cast<int16_t>(hal::kScreenH - kBottomBarY - 1), kSoftkeyBg);

    const int16_t py = static_cast<int16_t>(kBottomBarY + 11);
    const int16_t ph = 12;

    if (st.limit_editor.open) {
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                           "L-ENC:ROW  R-ENC:ADJ  C:APPLY  D:ALL OFF", kWarnAmber, 1);
        draw_softkey_pill(c, 3,   py, 54, ph, "A:BACK", kKeyPillBg, kWhite);
        draw_softkey_pill(c, 60,  py, 54, ph, limit_step_label(st.limit_editor),
                          kKeyPillBg, kBrandAccent);
        draw_softkey_pill(c, 117, py, 66, ph,
                          st.limit_editor.row == 4u ? "C:CLEAR" : "C:APPLY",
                          st.limit_editor.row == 4u ? kKeyKillBg : kKeyApplyBg, kWhite);
        draw_softkey_pill(c, 186, py, 64, ph, "D:ALL OFF", kKeyKillBg, kWhite);
        draw_softkey_pill(c, 253, py, 64, ph, "E:BL", kKeyPillBg, kBlAccent);
        return;
    }

    const radio::SlotState empty_slot{};
    const radio::SlotState& cur =
        (data.slots && st.focused_slot < radio::kNumSlots) ? data.slots[st.focused_slot] : empty_slot;
    const bool cur_live =
        (cur.link == radio::LinkStatus::Online || cur.link == radio::LinkStatus::Stale);
    const bool focused_on = cur_live && slot_wants_off_on_toggle(cur);
    const std::string_view out_lbl = !cur_live ? "D:OUT ?" : (focused_on ? "D:OUT ON" : "D:OUT");
    const uint16_t out_bg =
        !cur_live ? kPillOfflBg : (focused_on ? kKeyOutOnBg : kKeyPillBg);

    if (st.view == AppView::Home) {
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                           "L-ENC:CH  C:FOCUS  HOLD C:TOOLS  HOLD D:ALL OFF", kTextDim, 1);
        draw_softkey_pill(c, 3,   py, 48, ph, "A:CH-", kKeyPillBg, kTextMain);
        draw_softkey_pill(c, 54,  py, 48, ph, "B:CH+", kKeyPillBg, kTextMain);
        draw_softkey_pill(c, 105, py, 62, ph, "C:FOCUS", kKeyActiveBg, kWhite);
        draw_softkey_pill(c, 170, py, 72, ph, out_lbl, out_bg, kWhite);
        draw_softkey_pill(c, 245, py, 72, ph, st.show_diag ? "E:BL/DG" : "E:BL",
                          kKeyPillBg, kBlAccent, st.show_diag ? kBrandAccent : kKeyPillBorder);
        return;
    }

    if (st.view == AppView::Pairing) {
        pairing_ui_draw_bottom_bar(c, st.pairing, data.slots, data.cfg);
        return;
    }

    if (st.view == AppView::Tools) {
        std::string_view hint = "L-ENC:NAV  C:ACTIVATE  D:ALL OFF";
        std::string_view c_lbl = "C:TOGGLE";
        uint16_t c_bg = kKeyActiveBg;
        if (st.tools_cursor < config::kNumPresets) {
            hint = "L-ENC:NAV  C:LOAD  HOLD C:SAVE  D:ALL OFF";
            c_lbl = "C:LOAD";
        } else if (st.tools_cursor == 4u) {
            hint = "R-ENC:MASK  C:GRP OUT  HOLD C:TRK V  D:OFF";
            c_lbl = "C:GRP OUT";
        } else if (st.tools_cursor == 5u) {
            hint = "R-ENC:CH  C:RUN/PAUSE  HOLD C:STOP  D:OFF";
            c_lbl = "C:SEQ";
        } else if (st.tools_cursor == 6u) {
            hint = "C:ON-DEVICE SOFT LIMITS EDITOR  D:ALL OFF";
            c_lbl = "C:LIMITS";
            c_bg = kKeyEditBg;
        } else if (st.tools_cursor == 7u) {
            hint = "C/R-ENC:TOGGLE USB REMOTE LOCK  D:ALL OFF";
            c_lbl = st.remote_locked ? "C:UNLOCK" : "C:LOCK";
            c_bg = st.remote_locked ? kPillErrBg : kKeyActiveBg;
        } else if (st.tools_cursor == 10u) {
            hint = "C:WRITE PING-PONG FLASH  D:ALL OFF";
            c_lbl = "C:SAVE";
            c_bg = kKeyApplyBg;
        } else if (st.tools_cursor == 11u) {
            hint = "C:GUIDED MODULE PAIRING  D:ALL OFF";
            c_lbl = "C:PAIR";
            c_bg = kKeyActiveBg;
        }
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2), hint,
                           kTextDim, 1);
        draw_softkey_pill(c, 3,   py, 54, ph, "A:HOME", kKeyPillBg, kWhite);
        draw_softkey_pill(c, 60,  py, 52, ph, "B:NEXT", kKeyPillBg, kTextMain);
        draw_softkey_pill(c, 115, py, 68, ph, c_lbl, c_bg, kWhite);
        draw_softkey_pill(c, 186, py, 64, ph, "D:ALL OFF", kKeyKillBg, kWhite);
        draw_softkey_pill(c, 253, py, 64, ph, "E:BL", kKeyPillBg, kBlAccent);
        return;
    }

    // Focus view (idle vs active draft editing vs tripped)
    const bool tripped = slot_is_tripped(cur);
    if (st.draft.active) {
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                           "EDIT* R-ENC:ADJ  B:STEP  C:APPLY  A:CANCEL", kWarnAmber, 1);
    } else if (tripped) {
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                           "TRIPPED: TURN OFF THEN PRESS C TO CLEAR", kErrRed, 1);
    } else if (st.live_edit_mode) {
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                           "LIVE MODE: R-ENC APPLIES  HOLD B:LIM  HOLD D:OFF", kWarnAmber, 1);
    } else {
        c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                           "L-ENC:FLD  R-ENC:EDIT  HOLD B:LIM  HOLD D:OFF", kTextDim, 1);
    }

    const std::string_view plot_lbl =
        (st.spark_mode == SparkMode::Both)
            ? "E:V+I"
            : ((st.spark_mode == SparkMode::VoltOnly) ? "E:V" : "E:I");

    draw_softkey_pill(c, 3, py, 58, ph, st.draft.active ? "A:CANCEL" : "A:BACK",
                      st.draft.active ? kKeyEditBg : kKeyPillBg, kWhite,
                      st.draft.active ? kEditBandEdge : kKeyPillBorder);
    draw_softkey_pill(c, 64, py, 54, ph, active_step_label(cur, st.draft),
                      kKeyPillBg, kBrandAccent);
    const std::string_view c_focus_lbl =
        st.draft.active ? "C:APPLY"
                        : (tripped ? "C:CLR TRP" : (st.live_edit_mode ? "C:LIVE" : "C:EDIT"));
    const uint16_t c_focus_bg =
        st.draft.active ? kKeyApplyBg : (tripped ? kPillErrBg : kKeyActiveBg);
    draw_softkey_pill(c, 121, py, 62, ph, c_focus_lbl, c_focus_bg, kWhite);
    draw_softkey_pill(c, 186, py, 64, ph, out_lbl, out_bg, kWhite);
    draw_softkey_pill(c, 253, py, 64, ph, plot_lbl, kKeyPillBg, kTextMain);
}

// -----------------------------------------------------------------------------
// Focus Editing, Soft-Limit Editor & Tools Actions
// -----------------------------------------------------------------------------

void cycle_backlight(UiState& st, const hal::Platform& p, config::ConfigManager& cfg) noexcept;

void trigger_all_off(UiState& st, const hal::Platform& p, radio::SlotManager& slots,
                     seq::SequenceEngine* seq, uint32_t now_ms) noexcept {
    if (st.view == AppView::Pairing) {
        pairing_ui_abort(st.pairing, slots);
    }
    st.draft.active = false;
    st.draft.touched_mask = 0u;
    if (seq) {
        seq->abort_all(seq::StopReason::AllOff);
    }
    if (!slots.rf_ok()) {
        set_toast(st, "RF DOWN - CANNOT OFF", true, now_ms);
        ui_beep(st, p, 800u, 90u);
        return;
    }
    if (slots.read_only()) {
        set_toast(st, "READ ONLY - NO OFF", true, now_ms);
        ui_beep(st, p, 800u, 90u);
        return;
    }
    slots.request_all_off();
    set_toast(st, "ALL OUTPUTS OFF", false, now_ms);
    ui_beep(st, p, 1100u, 70u);
}

void sync_tools_scroll(UiState& st) noexcept {
    if (st.tools_cursor < st.tools_scroll) {
        st.tools_scroll = st.tools_cursor;
    } else if (st.tools_cursor >= static_cast<uint8_t>(st.tools_scroll + UiState::kToolsVisibleRows)) {
        st.tools_scroll =
            static_cast<uint8_t>(st.tools_cursor - UiState::kToolsVisibleRows + 1u);
    }
    const uint8_t max_scroll = UiState::kToolsItemCount - UiState::kToolsVisibleRows;
    if (st.tools_scroll > max_scroll) {
        st.tools_scroll = max_scroll;
    }
}

void load_limit_editor_slot(LimitEditorState& le, uint8_t slot_idx,
                            const radio::SlotManager& slots) noexcept {
    le.slot_idx = (slot_idx < radio::kNumSlots) ? slot_idx : 0u;
    const auto& s = slots.slot(le.slot_idx);
    le.max_mv = s.soft_max_mv;
    le.max_ma = s.soft_max_ma;
    le.max_mw = s.soft_max_mw;
    le.touched_mask = 0u;
    le.clear_armed = false;
    le.dirty = false;
}

void sync_limit_editor_with_live_slot(UiState& st, const radio::SlotManager& slots) noexcept {
    auto& le = st.limit_editor;
    if (!le.open || le.slot_idx >= radio::kNumSlots) {
        return;
    }
    const auto& s = slots.slot(le.slot_idx);
    bool changed = false;
    if ((le.touched_mask & kLimV) == 0u && le.max_mv != s.soft_max_mv) {
        le.max_mv = s.soft_max_mv;
        changed = true;
    }
    if ((le.touched_mask & kLimI) == 0u && le.max_ma != s.soft_max_ma) {
        le.max_ma = s.soft_max_ma;
        changed = true;
    }
    if ((le.touched_mask & kLimW) == 0u && le.max_mw != s.soft_max_mw) {
        le.max_mw = s.soft_max_mw;
        changed = true;
    }
    if (changed) {
        st.dirty = true;
    }
}

void open_limit_editor(UiState& st, AppView return_view, uint8_t slot_idx,
                       const radio::SlotManager& slots) noexcept {
    st.limit_editor = LimitEditorState{};
    st.limit_editor.open = true;
    st.limit_editor.return_view = return_view;
    st.limit_editor.row = 1u;
    st.limit_editor.step_idx = 1u;
    load_limit_editor_slot(st.limit_editor, slot_idx, slots);
    st.draft.active = false;
    st.draft.touched_mask = 0u;
    st.dirty = true;
}

// Adjusts a single soft-limit field (0 = HARD/unlimited).
// Safety rule: tightening (CCW) NEVER wraps below min to 0 (unlimited);
// raising (CW) stops at hard rating and snaps to 0 (HARD).
[[nodiscard]] uint32_t adjust_soft_limit_val(uint32_t cur, int8_t delta, uint32_t step,
                                             uint32_t min_val, uint32_t hard_max) noexcept {
    if (hard_max == 0u || delta == 0) {
        return cur;
    }
    const uint32_t floor_v = std::min(std::max<uint32_t>(min_val, step), hard_max);
    int64_t val = (cur == 0u) ? static_cast<int64_t>(hard_max) : static_cast<int64_t>(cur);
    val += static_cast<int64_t>(delta) * static_cast<int64_t>(step);
    if (val >= static_cast<int64_t>(hard_max)) {
        return 0u;  // HARD rating (no soft cap)
    }
    if (val < static_cast<int64_t>(floor_v)) {
        val = static_cast<int64_t>(floor_v);
    }
    return static_cast<uint32_t>(val);
}

void handle_limit_editor_input(UiState& st, const hal::Platform& p, const hal::InputEvents& ev,
                               radio::SlotManager& slots, config::ConfigManager& cfg,
                               hal::ConfigStore& store, const DashboardViewData& data,
                               uint32_t now_ms, seq::SequenceEngine* seq) noexcept {
    auto& le = st.limit_editor;

    // Short D also triggers emergency ALL OFF inside modal settings editor (matches red pill).
    if (ev.pressed(hal::Button::D)) {
        trigger_all_off(st, p, slots, seq, now_ms);
        st.dirty = true;
        return;
    }

    // A: exit back without applying unsaved edits
    if (ev.pressed(hal::Button::A)) {
        le.open = false;
        st.view = le.return_view;
        ui_beep(st, p, 2000u, 15u);
        st.dirty = true;
        return;
    }

    // L-ENC: select row 0..4 (Channel / Max V / Max I / Max W / Clear All)
    if (ev.enc_left_delta != 0) {
        int32_t next = (static_cast<int32_t>(le.row) + ev.enc_left_delta) %
                       static_cast<int32_t>(LimitEditorState::kRowCount);
        if (next < 0) {
            next += static_cast<int32_t>(LimitEditorState::kRowCount);
        }
        le.row = static_cast<uint8_t>(next);
        le.clear_armed = false;
        ui_beep(st, p, 2200u, 12u);
        st.dirty = true;
    }

    // B: cycle adjustment step size (fine / medium / coarse)
    if (ev.pressed(hal::Button::B)) {
        le.step_idx = static_cast<uint8_t>((le.step_idx + 1u) % 3u);
        le.clear_armed = false;
        ui_beep(st, p, 2500u, 12u);
        st.dirty = true;
    }

    // R-ENC: switch target slot (row 0) or adjust V/I/W soft limit (rows 1..3)
    if (ev.enc_right_delta != 0) {
        le.clear_armed = false;
        if (le.row == 0u) {
            const PairedList paired = collect_paired(data);
            if (paired.count > 0u) {
                int32_t pos = 0;
                for (uint8_t i = 0; i < paired.count; ++i) {
                    if (paired.indices[i] == le.slot_idx) {
                        pos = i;
                        break;
                    }
                }
                int32_t next = (pos + ev.enc_right_delta) % static_cast<int32_t>(paired.count);
                if (next < 0) next += static_cast<int32_t>(paired.count);
                load_limit_editor_slot(le, paired.indices[next], slots);
                ui_beep(st, p, 2600u, 12u);
                st.dirty = true;
            }
        } else if (le.row >= 1u && le.row <= 3u) {
            const auto& s = slots.slot(le.slot_idx);
            const auto hard = radio::module_ratings(s.type);
            const uint8_t si = (le.step_idx < 3u) ? le.step_idx : 1u;
            if (le.row == 1u) {
                le.max_mv = static_cast<uint16_t>(
                    adjust_soft_limit_val(le.max_mv, ev.enc_right_delta, kLimVoltStepsMv[si],
                                          std::max<uint32_t>(hard.min_mv, 100u), hard.max_mv));
                le.touched_mask |= kLimV;
            } else if (le.row == 2u) {
                le.max_ma = static_cast<uint16_t>(
                    adjust_soft_limit_val(le.max_ma, ev.enc_right_delta, kLimCurrStepsMa[si],
                                          100u, hard.max_ma));
                le.touched_mask |= kLimI;
            } else if (le.row == 3u) {
                le.max_mw = adjust_soft_limit_val(le.max_mw, ev.enc_right_delta, kLimPowStepsMw[si],
                                                  1000u, hard.max_mw);
                le.touched_mask |= kLimW;
            }
            le.dirty = (le.touched_mask != 0u);
            ui_beep(st, p, 2900u, 8u);
            st.dirty = true;
        }
    }

    auto apply_limits = [&](bool save_flash, bool clear_all) noexcept {
        if (clear_all) {
            // Require explicit two-press confirmation so accidental navigation to Row 4
            // cannot clear all soft limits in one press.
            if (!le.clear_armed) {
                le.clear_armed = true;
                set_toast(st, "PRESS C AGAIN TO CLEAR", true, now_ms);
                ui_beep(st, p, 2200u, 22u);
                st.dirty = true;
                return;
            }
            const auto err = slots.set_soft_limits(le.slot_idx, 0u, 0u, 0u);
            if (err != radio::ControlError::None) {
                set_slot_error_toast(st, le.slot_idx, err, now_ms);
                ui_beep(st, p, 900u, 60u);
                return;
            }
            le.clear_armed = false;
            le.touched_mask = 0u;
            le.dirty = false;
            const auto& updated = slots.slot(le.slot_idx);
            le.max_mv = updated.soft_max_mv;
            le.max_ma = updated.soft_max_ma;
            le.max_mw = updated.soft_max_mw;
            cfg.capture_from(slots);
            if (save_flash) {
                const bool ok = store.valid() && cfg.save(store);
                set_toast(st, ok ? "LIMITS CLEARED + SAVED" : "LIMITS CLEARED (RAM)", !ok, now_ms);
                ui_beep(st, p, ok ? 3100u : 2700u, 30u);
            } else {
                set_toast(st, "LIMITS CLEARED (RAM)", false, now_ms);
                ui_beep(st, p, 2900u, 22u);
            }
            st.dirty = true;
            return;
        }

        le.clear_armed = false;
        if (le.touched_mask == 0u) {
            // Nothing edited: never overwrite live limits (e.g. a limit tightened by the host).
            if (save_flash) {
                cfg.capture_from(slots);
                const bool ok = store.valid() && cfg.save(store);
                set_toast(st, ok ? "LIMITS SAVED TO FLASH" : "FLASH SAVE FAILED", !ok, now_ms);
                ui_beep(st, p, ok ? 3100u : 900u, 30u);
            } else {
                set_toast(st, "NO LIMIT CHANGES", false, now_ms);
                ui_beep(st, p, 2200u, 14u);
            }
            st.dirty = true;
            return;
        }

        // Apply ONLY fields actually modified by the user (preserving any concurrent host tightening
        // of untouched fields). On-device panel calls (from_host=false) may tighten, raise, or clear.
        radio::ControlError err = radio::ControlError::None;
        if ((le.touched_mask & kLimV) != 0u) {
            err = slots.set_soft_limit_mv(le.slot_idx, le.max_mv);
        }
        if (err == radio::ControlError::None && (le.touched_mask & kLimI) != 0u) {
            err = slots.set_soft_limit_ma(le.slot_idx, le.max_ma);
        }
        if (err == radio::ControlError::None && (le.touched_mask & kLimW) != 0u) {
            err = slots.set_soft_limit_mw(le.slot_idx, le.max_mw);
        }
        if (err != radio::ControlError::None) {
            set_slot_error_toast(st, le.slot_idx, err, now_ms);
            ui_beep(st, p, 900u, 60u);
            st.dirty = true;
            return;
        }
        const auto& updated = slots.slot(le.slot_idx);
        le.max_mv = updated.soft_max_mv;
        le.max_ma = updated.soft_max_ma;
        le.max_mw = updated.soft_max_mw;
        le.touched_mask = 0u;
        le.dirty = false;
        cfg.capture_from(slots);
        if (save_flash) {
            const bool ok = store.valid() && cfg.save(store);
            set_toast(st, ok ? "LIMITS SAVED TO FLASH" : "LIMITS APPLIED (RAM)", !ok, now_ms);
            ui_beep(st, p, ok ? 3100u : 2700u, 30u);
        } else {
            set_toast(st, "LIMITS APPLIED (RAM)", false, now_ms);
            ui_beep(st, p, 2900u, 22u);
        }
        st.dirty = true;
    };

    if (ev.long_pressed(hal::Button::C)) {
        apply_limits(/*save_flash=*/true, /*clear_all=*/(le.row == 4u));
        return;
    }

    if (ev.pressed(hal::Button::C)) {
        apply_limits(/*save_flash=*/false, /*clear_all=*/(le.row == 4u));
        return;
    }

    if (ev.pressed(hal::Button::E)) {
        cycle_backlight(st, p, cfg);
    }
}

enum class AdjustResult : uint8_t {
    Ok = 0,
    NoChange = 1,
    OfflineOrNoEcho = 2,
    ModeBlockedWhileOn = 3,
    HitSoftLimit = 4,
};

[[nodiscard]] AdjustResult adjust_draft_value(UiState& st, const radio::SlotState& s,
                                              int8_t delta) noexcept {
    if (delta == 0) {
        return AdjustResult::NoChange;
    }
    if (!can_edit_slot(s)) {
        return AdjustResult::OfflineOrNoEcho;
    }

    if (radio::is_load(s.type) && st.draft.field_idx == 0u) {
        // Safety (gap1#3 / ui-logic#8): refuse L1060 mode switch while load output is ON/pending ON.
        if (slot_wants_off_on_toggle(s)) {
            return AdjustResult::ModeBlockedWhileOn;
        }
        if (!st.draft.active) {
            seed_draft_from_slot(st.draft, st.focused_slot, s);
            st.draft.active = true;
        }
        const int32_t m = (static_cast<int32_t>(st.draft.mode) + (delta > 0 ? 1 : 3)) % 4;
        st.draft.mode = static_cast<radio::LoadMode>(m);
        st.draft.touched_mask |= kDraftMode;
        return AdjustResult::Ok;
    }

    // Determine which field is being edited and verify live echo (or pending desired) exists.
    uint8_t target_bit = 0u;
    if (radio::is_load(s.type)) {
        const radio::LoadMode m =
            (st.draft.active && (st.draft.touched_mask & kDraftMode)) ? st.draft.mode : s.load_mode;
        switch (m) {
            case radio::LoadMode::CC: target_bit = kDraftI; break;
            case radio::LoadMode::CV: target_bit = kDraftV; break;
            case radio::LoadMode::CR: target_bit = kDraftR; break;
            case radio::LoadMode::CP: target_bit = kDraftP; break;
        }
    } else {
        target_bit = (st.draft.field_idx == 0u) ? kDraftV : kDraftI;
    }

    const bool already_touched = st.draft.active && ((st.draft.touched_mask & target_bit) != 0u);
    if (!already_touched && !field_has_live_value(s, target_bit)) {
        return AdjustResult::OfflineOrNoEcho;
    }

    if (!st.draft.active) {
        seed_draft_from_slot(st.draft, st.focused_slot, s);
        st.draft.active = true;
    }

    const auto ratings = radio::module_ratings(s.type);
    const uint8_t si = (st.draft.step_idx < 3u) ? st.draft.step_idx : 1u;
    const uint16_t max_v = (s.eff_max_mv() > 0u) ? s.eff_max_mv() : ratings.max_mv;
    const uint16_t max_i = (s.eff_max_ma() > 0u) ? s.eff_max_ma() : ratings.max_ma;
    const uint32_t max_p = (s.eff_max_mw() > 0u) ? s.eff_max_mw() : ratings.max_p_mw;
    bool hit_soft = false;

    if (target_bit == kDraftV) {
        const int32_t step = static_cast<int32_t>(kVoltStepsMv[si]);
        const int32_t raw_next = static_cast<int32_t>(st.draft.mv) + static_cast<int32_t>(delta) * step;
        if (delta > 0 && s.soft_max_mv > 0u && raw_next > static_cast<int32_t>(max_v)) {
            hit_soft = true;
        }
        const int32_t clamped = std::clamp<int32_t>(
            raw_next, static_cast<int32_t>(ratings.min_mv), static_cast<int32_t>(max_v));
        st.draft.mv = static_cast<uint16_t>(clamped);
        st.draft.touched_mask |= kDraftV;
    } else if (target_bit == kDraftI) {
        const int32_t step = static_cast<int32_t>(kCurrStepsMa[si]);
        const int32_t raw_next = static_cast<int32_t>(st.draft.ma) + static_cast<int32_t>(delta) * step;
        if (delta > 0 && s.soft_max_ma > 0u && raw_next > static_cast<int32_t>(max_i)) {
            hit_soft = true;
        }
        const int32_t clamped = std::clamp<int32_t>(
            raw_next, static_cast<int32_t>(ratings.min_ma), static_cast<int32_t>(max_i));
        st.draft.ma = static_cast<uint16_t>(clamped);
        st.draft.touched_mask |= kDraftI;
    } else if (target_bit == kDraftR) {
        const int64_t step = static_cast<int64_t>(kResStepsMohm[si]);
        const int64_t raw_next = static_cast<int64_t>(st.draft.r_mohm) + static_cast<int64_t>(delta) * step;
        const int64_t clamped = std::clamp<int64_t>(
            raw_next, static_cast<int64_t>(ratings.min_r_mohm),
            static_cast<int64_t>(ratings.max_r_mohm));
        st.draft.r_mohm = static_cast<uint32_t>(clamped);
        st.draft.touched_mask |= kDraftR;
    } else if (target_bit == kDraftP) {
        const int64_t step = static_cast<int64_t>(kPowStepsMw[si]);
        const int64_t raw_next = static_cast<int64_t>(st.draft.p_mw) + static_cast<int64_t>(delta) * step;
        if (delta > 0 && s.soft_max_mw > 0u && raw_next > static_cast<int64_t>(max_p)) {
            hit_soft = true;
        }
        const int64_t clamped = std::clamp<int64_t>(
            raw_next, static_cast<int64_t>(ratings.min_p_mw), static_cast<int64_t>(max_p));
        st.draft.p_mw = static_cast<uint32_t>(clamped);
        st.draft.touched_mask |= kDraftP;
    }

    return hit_soft ? AdjustResult::HitSoftLimit : AdjustResult::Ok;
}

void apply_draft(UiState& st, const hal::Platform& p, radio::SlotManager& slots,
                 const config::ConfigManager& cfg, const radio::SlotState& s,
                 uint32_t now_ms) noexcept {
    // Defect #1 fix: if user touched no fields, close draft without transmitting anything.
    if (st.draft.touched_mask == 0u) {
        st.draft.active = false;
        ui_beep(st, p, 2000u, 12u);
        st.dirty = true;
        return;
    }

    if (!can_edit_slot(s)) {
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        set_slot_error_toast(st, st.focused_slot, radio::ControlError::Offline, now_ms);
        ui_beep(st, p, 900u, 60u);
        st.dirty = true;
        return;
    }

    // Tracked-voltage apply (ui-logic#9 / gap2#5): trigger whenever V was touched (regardless of cursor),
    // and also apply any staged current edit on the focused slot!
    const auto& grp = cfg.config().group;
    const bool in_grp = (grp.member_mask & static_cast<uint8_t>(1u << st.focused_slot)) != 0u;
    if (!radio::is_load(s.type) && grp.track_voltage && in_grp &&
        ((st.draft.touched_mask & kDraftV) != 0u)) {
        const auto verr = slots.set_tracked_voltage(grp.member_mask, st.draft.mv, false);
        if (verr != radio::ControlError::None) {
            set_slot_error_toast(st, st.focused_slot, verr, now_ms);
            ui_beep(st, p, 900u, 60u);
            if (st.live_edit_mode) {
                st.draft.active = false;
                st.draft.touched_mask = 0u;
            }
            st.dirty = true;
            return;
        }
        // If current was also edited in the same draft, apply it to the focused slot too.
        if ((st.draft.touched_mask & kDraftI) != 0u) {
            radio::SetRequest ireq{};
            ireq.has_i = true;
            ireq.i_ma = st.draft.ma;
            const auto ierr = slots.request_set(st.focused_slot, ireq, /*from_host=*/false);
            if (ierr != radio::ControlError::None) {
                set_slot_error_toast(st, st.focused_slot, ierr, now_ms);
                ui_beep(st, p, 900u, 60u);
                st.draft.touched_mask &= static_cast<uint8_t>(~kDraftV);
                st.dirty = true;
                return;
            }
        }
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        if (!st.live_edit_mode) {
            set_toast(st, "TRK V APPLIED TO GROUP", false, now_ms);
        }
        ui_beep(st, p, 2900u, 22u);
        st.dirty = true;
        return;
    }

    // Build SetRequest containing ONLY explicitly edited fields (never stale/untouched fields!).
    radio::SetRequest req{};
    if (radio::is_load(s.type)) {
        const bool mode_touched = (st.draft.touched_mask & kDraftMode) != 0u;
        if (mode_touched) {
            if (slot_wants_off_on_toggle(s)) {
                set_toast(st, "TURN OFF FOR MODE", true, now_ms);
                ui_beep(st, p, 900u, 60u);
                st.dirty = true;
                return;
            }
            req.has_mode = true;
            req.mode = st.draft.mode;
        } else if (st.draft.seed_mode != s.load_mode) {
            // Host changed L1060 mode underneath our draft — refuse stale setpoint apply.
            st.draft.active = false;
            st.draft.touched_mask = 0u;
            set_toast(st, "HOST CHANGED MODE", true, now_ms);
            ui_beep(st, p, 900u, 60u);
            st.dirty = true;
            return;
        }
        const radio::LoadMode active_m = mode_touched ? st.draft.mode : s.load_mode;
        if (active_m == radio::LoadMode::CC && (st.draft.touched_mask & kDraftI) != 0u) {
            req.has_i = true;
            req.i_ma = st.draft.ma;
        } else if (active_m == radio::LoadMode::CV && (st.draft.touched_mask & kDraftV) != 0u) {
            req.has_v = true;
            req.v_mv = st.draft.mv;
        } else if (active_m == radio::LoadMode::CR && (st.draft.touched_mask & kDraftR) != 0u) {
            req.has_r = true;
            req.r_mohm = st.draft.r_mohm;
        } else if (active_m == radio::LoadMode::CP && (st.draft.touched_mask & kDraftP) != 0u) {
            req.has_p = true;
            req.p_mw = st.draft.p_mw;
        }
    } else {
        if ((st.draft.touched_mask & kDraftV) != 0u) {
            req.has_v = true;
            req.v_mv = st.draft.mv;
        }
        if ((st.draft.touched_mask & kDraftI) != 0u) {
            req.has_i = true;
            req.i_ma = st.draft.ma;
        }
    }

    if (req.empty()) {
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        st.dirty = true;
        return;
    }

    const auto err = slots.request_set(st.focused_slot, req, /*from_host=*/false);
    if (err != radio::ControlError::None) {
        // Keep draft active in Confirm mode on refusal so user does not lose staged edit (ui-logic#13).
        if (st.live_edit_mode) {
            st.draft.active = false;
            st.draft.touched_mask = 0u;
        }
        set_slot_error_toast(st, st.focused_slot, err, now_ms);
        ui_beep(st, p, 900u, 60u);
    } else {
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        ui_beep(st, p, 2900u, 22u);
    }
    st.dirty = true;
}

// Detect external setpoint / mode / trip changes while a Confirm-mode draft is open (gap2#1, gap2#2).
// Untouched fields refresh seamlessly to live telemetry; conflicts on a touched field cancel the draft.
void sync_draft_with_live_slot(UiState& st, const radio::SlotState& cur,
                               const DashboardViewData& data, uint32_t now_ms) noexcept {
    if (!st.draft.active) {
        return;
    }
    if (st.view != AppView::Focus || st.limit_editor.open ||
        st.focused_slot != st.draft.seed_slot || !can_edit_slot(cur) ||
        slot_is_tripped(cur) || slot_force_off_latched(cur) ||
        (data.wdt_tripped && !st.last_wdt_tripped)) {
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        st.dirty = true;
        return;
    }

    const bool has_v = ((cur.echo_valid_mask & radio::kEchoVoltage) != 0u) ||
                       ((cur.desired_dirty_mask & radio::kDesiredVoltage) != 0u);
    const bool has_i = ((cur.echo_valid_mask & radio::kEchoCurrent) != 0u) ||
                       ((cur.desired_dirty_mask & radio::kDesiredCurrent) != 0u);
    const bool has_r = ((cur.echo_valid_mask & radio::kEchoResistance) != 0u) ||
                       ((cur.desired_dirty_mask & radio::kDesiredResistance) != 0u);
    const bool has_p = ((cur.echo_valid_mask & radio::kEchoPower) != 0u) ||
                       ((cur.desired_dirty_mask & radio::kDesiredPower) != 0u);
    const uint16_t live_v = authoritative_v_mv(cur);
    const uint16_t live_i = authoritative_i_ma(cur);
    const uint32_t live_r = authoritative_r_mohm(cur);
    const uint32_t live_p = authoritative_p_mw(cur);
    const radio::LoadMode live_mode =
        ((cur.desired_dirty_mask & radio::kDesiredMode) != 0u) ? cur.desired_mode : cur.load_mode;

    if (radio::is_load(cur.type)) {
        if (live_mode != st.draft.seed_mode) {
            st.draft.active = false;
            st.draft.touched_mask = 0u;
            set_toast(st, "HOST CHANGED MODE", true, now_ms);
            return;
        }
        if (((st.draft.touched_mask & kDraftV) != 0u && has_v && live_v != st.draft.seed_mv) ||
            ((st.draft.touched_mask & kDraftI) != 0u && has_i && live_i != st.draft.seed_ma) ||
            ((st.draft.touched_mask & kDraftR) != 0u && has_r && live_r != st.draft.seed_r_mohm) ||
            ((st.draft.touched_mask & kDraftP) != 0u && has_p && live_p != st.draft.seed_p_mw)) {
            st.draft.active = false;
            st.draft.touched_mask = 0u;
            set_toast(st, "HOST UPDATED SETPOINT", true, now_ms);
            return;
        }
        if ((st.draft.touched_mask & kDraftV) == 0u && has_v) {
            st.draft.mv = live_v;
            st.draft.seed_mv = live_v;
        }
        if ((st.draft.touched_mask & kDraftI) == 0u && has_i) {
            st.draft.ma = live_i;
            st.draft.seed_ma = live_i;
        }
        if ((st.draft.touched_mask & kDraftR) == 0u && has_r) {
            st.draft.r_mohm = live_r;
            st.draft.seed_r_mohm = live_r;
        }
        if ((st.draft.touched_mask & kDraftP) == 0u && has_p) {
            st.draft.p_mw = live_p;
            st.draft.seed_p_mw = live_p;
        }
        return;
    }

    // PSU slot: cancel if host updated (echoed or pending) a field the user is actively editing;
    // silently refresh untouched fields so live host changes stay visible and preserved!
    if ((st.draft.touched_mask & kDraftV) != 0u && has_v && live_v != st.draft.seed_mv) {
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        set_toast(st, "HOST UPDATED VOLTAGE", true, now_ms);
        return;
    }
    if ((st.draft.touched_mask & kDraftI) != 0u && has_i && live_i != st.draft.seed_ma) {
        st.draft.active = false;
        st.draft.touched_mask = 0u;
        set_toast(st, "HOST UPDATED CURRENT", true, now_ms);
        return;
    }
    if ((st.draft.touched_mask & kDraftV) == 0u && has_v) {
        st.draft.mv = live_v;
        st.draft.seed_mv = live_v;
    }
    if ((st.draft.touched_mask & kDraftI) == 0u && has_i) {
        st.draft.ma = live_i;
        st.draft.seed_ma = live_i;
    }
}

void toggle_focused_output(UiState& st, const hal::Platform& p, radio::SlotManager& slots,
                           const DashboardViewData& data, uint32_t now_ms,
                           seq::SequenceEngine* seq) noexcept {
    if (!data.slots || st.focused_slot >= radio::kNumSlots) {
        return;
    }
    const auto& s = data.slots[st.focused_slot];
    radio::SetRequest req{};
    req.has_on = true;
    // Safety (gap2#3): send OFF whenever reported output_on OR a pending desired_on is true,
    // so a second D press always cancels an in-flight ON!
    req.on = !slot_wants_off_on_toggle(s);
    if (seq && !req.on) {
        seq->notify_manual_off(st.focused_slot);
    }

    const auto err = slots.request_set(st.focused_slot, req, /*from_host=*/false);
    if (err != radio::ControlError::None) {
        set_slot_error_toast(st, st.focused_slot, err, now_ms);
        ui_beep(st, p, 900u, 60u);
    } else {
        ui_beep(st, p, req.on ? 2800u : 1600u, 25u);
    }
    st.dirty = true;
}

void cycle_backlight(UiState& st, const hal::Platform& p, config::ConfigManager& cfg) noexcept {
    switch (st.backlight_pct) {
        case 25:  st.backlight_pct = 50;  break;
        case 50:  st.backlight_pct = 75;  break;
        case 75:  st.backlight_pct = 100; break;
        default:  st.backlight_pct = 25;  break;
    }
    cfg.config_mut().backlight_pct = st.backlight_pct;
    p.set_backlight(st.backlight_pct);
    ui_beep(st, p, 2600u, 15u);
    st.dirty = true;
}

void cycle_group_mask(config::ConfigManager& cfg, int8_t delta) noexcept {
    const uint8_t cur = cfg.config().group.member_mask;
    int32_t idx = 0;
    for (int32_t i = 0; i < 6; ++i) {
        if (kGroupMaskPresets[i] == cur) {
            idx = i;
            break;
        }
    }
    int32_t next = (idx + (delta > 0 ? 1 : 5)) % 6;
    cfg.config_mut().group.member_mask = kGroupMaskPresets[next];
}

void toggle_remote_lock(UiState& st, const hal::Platform& p, radio::SlotManager& slots,
                        uint32_t now_ms) noexcept {
    const bool next = !st.remote_locked;
    st.remote_locked = next;
    mgr_set_remote_locked(slots, next);
    set_toast(st, next ? "REMOTE LOCK ON (USB RO)" : "REMOTE LOCK OFF", false, now_ms);
    ui_beep(st, p, next ? 2100u : 2700u, 22u);
    st.dirty = true;
}

void handle_tools_input(UiState& st, const hal::Platform& p, const hal::InputEvents& ev,
                        radio::SlotManager& slots, config::ConfigManager& cfg,
                        hal::ConfigStore& store, const DashboardViewData& data,
                        uint32_t now_ms, seq::SequenceEngine* seq) noexcept {
    // Safety (ui-logic#5): short press D on Tools also fires emergency ALL OFF (matches red pill!).
    if (ev.pressed(hal::Button::D)) {
        trigger_all_off(st, p, slots, seq, now_ms);
        st.dirty = true;
        return;
    }

    // A: return Home
    if (ev.pressed(hal::Button::A)) {
        st.view = AppView::Home;
        ui_beep(st, p, 2000u, 15u);
        st.dirty = true;
        return;
    }

    // L-ENC or B: navigate list (0..11)
    int32_t nav = ev.enc_left_delta;
    if (ev.pressed(hal::Button::B)) {
        nav += 1;
    }
    if (nav != 0) {
        int32_t next = (static_cast<int32_t>(st.tools_cursor) + nav) %
                       static_cast<int32_t>(UiState::kToolsItemCount);
        if (next < 0) {
            next += static_cast<int32_t>(UiState::kToolsItemCount);
        }
        st.tools_cursor = static_cast<uint8_t>(next);
        sync_tools_scroll(st);
        ui_beep(st, p, 2200u, 12u);
        st.dirty = true;
    }

    // R-ENC: adjust active Tools row (Group mask / Sequence CH / Remote Lock / Edit mode / Buzzer)
    if (ev.enc_right_delta != 0) {
        if (st.tools_cursor == 4u) {
            cycle_group_mask(cfg, ev.enc_right_delta);
            ui_beep(st, p, 2600u, 12u);
            st.dirty = true;
        } else if (st.tools_cursor == 5u) {
            const PairedList paired = collect_paired(data);
            if (paired.count > 0u) {
                int32_t pos = 0;
                for (uint8_t i = 0; i < paired.count; ++i) {
                    if (paired.indices[i] == st.tools_seq_slot) {
                        pos = i;
                        break;
                    }
                }
                int32_t next = (pos + ev.enc_right_delta) % static_cast<int32_t>(paired.count);
                if (next < 0) next += static_cast<int32_t>(paired.count);
                st.tools_seq_slot = paired.indices[next];
                ui_beep(st, p, 2600u, 12u);
                st.dirty = true;
            }
        } else if (st.tools_cursor == 7u) {
            toggle_remote_lock(st, p, slots, now_ms);
        } else if (st.tools_cursor == 8u) {
            st.live_edit_mode = !st.live_edit_mode;
            cfg.config_mut().live_edit_mode = st.live_edit_mode;
            ui_beep(st, p, 2500u, 12u);
            st.dirty = true;
        } else if (st.tools_cursor == 9u) {
            st.buzzer_enabled = !st.buzzer_enabled;
            cfg.config_mut().buzzer_enabled = st.buzzer_enabled;
            ui_beep(st, p, 2500u, 12u);
            st.dirty = true;
        }
    }

    // Long-press C: Save Preset (rows 0..3), Toggle Track-V (row 4), or Stop Sequence (row 5)
    if (ev.long_pressed(hal::Button::C)) {
        if (st.tools_cursor < config::kNumPresets) {
            const auto* existing = cfg.preset(st.tools_cursor);
            char default_name[8] = {'P', 'R', 'E', 'S', 'E', 'T',
                                    static_cast<char>('1' + st.tools_cursor), '\0'};
            const std::string_view pname =
                (existing && existing->valid && existing->name[0] != '\0')
                    ? std::string_view(existing->name)
                    : std::string_view(default_name, 7);
            if (cfg.save_preset(st.tools_cursor, pname, slots)) {
                set_toast(st, "PRESET STAGED - SAVE CFG", false, now_ms);
                ui_beep(st, p, 2900u, 25u);
            } else {
                set_toast(st, "SAVE PRESET ERR", true, now_ms);
                ui_beep(st, p, 900u, 60u);
            }
        } else if (st.tools_cursor == 4u) {
            cfg.config_mut().group.track_voltage = !cfg.config().group.track_voltage;
            set_toast(st, cfg.config().group.track_voltage ? "TRACK V ON" : "TRACK V OFF",
                      false, now_ms);
            ui_beep(st, p, 2700u, 18u);
        } else if (st.tools_cursor == 5u && seq) {
            (void)seq->stop(st.tools_seq_slot, seq::StopReason::UserStop);
            set_toast(st, "SEQ STOPPED", false, now_ms);
            ui_beep(st, p, 1400u, 40u);
        }
        return;
    }

    // Short-press C: activate selected Tools row
    if (ev.pressed(hal::Button::C)) {
        if (st.tools_cursor < config::kNumPresets) {
            const auto* pr = cfg.preset(st.tools_cursor);
            if (!pr || !pr->valid) {
                set_toast(st, "PRESET EMPTY", true, now_ms);
                ui_beep(st, p, 900u, 45u);
            } else {
                if (seq) {
                    seq->abort_all(seq::StopReason::AllOff);
                }
                const auto err = slots.apply_preset(*pr, /*from_host=*/false);
                if (err == radio::ControlError::None) {
                    set_toast(st, "PRESET LOADED", false, now_ms);
                    ui_beep(st, p, 2800u, 25u);
                } else {
                    set_toast(st, radio::control_error_name(err), true, now_ms);
                    ui_beep(st, p, 900u, 60u);
                }
            }
        } else if (st.tools_cursor == 4u) {
            const uint8_t mask = cfg.config().group.member_mask;
            if (mask == 0u) {
                set_toast(st, "GROUP EMPTY", true, now_ms);
                ui_beep(st, p, 900u, 45u);
            } else {
                // Safety (gap2#3): treat any member with output_on OR pending ON as ON -> send OFF!
                bool any_on = false;
                if (data.slots) {
                    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                        if ((mask & static_cast<uint8_t>(1u << i)) != 0u &&
                            slot_wants_off_on_toggle(data.slots[i])) {
                            any_on = true;
                            break;
                        }
                    }
                }
                if (seq && any_on) {
                    seq->notify_manual_off_mask(mask);
                }
                const auto err = slots.set_group_output(mask, !any_on, /*from_host=*/false);
                if (err == radio::ControlError::None) {
                    set_toast(st, any_on ? "GROUP OFF" : "GROUP ON", false, now_ms);
                    ui_beep(st, p, any_on ? 1600u : 2800u, 25u);
                } else {
                    set_toast(st, radio::control_error_name(err), true, now_ms);
                    ui_beep(st, p, 900u, 60u);
                }
            }
        } else if (st.tools_cursor == 5u) {
            if (!seq) {
                set_toast(st, "SEQ UNAVAILABLE", true, now_ms);
                ui_beep(st, p, 900u, 45u);
            } else {
                const auto& cs = seq->channel(st.tools_seq_slot);
                seq::SeqError err = seq::SeqError::None;
                const char* ok_msg = "SEQ STARTED";
                if (cs.state == seq::State::Running) {
                    err = seq->pause(st.tools_seq_slot, now_ms);
                    ok_msg = "SEQ PAUSED";
                } else if (cs.state == seq::State::Paused) {
                    err = seq->resume(st.tools_seq_slot, now_ms);
                    ok_msg = "SEQ RESUMED";
                } else {
                    err = seq->start(st.tools_seq_slot, now_ms, /*from_host=*/false);
                    ok_msg = "SEQ STARTED";
                }
                if (err == seq::SeqError::None) {
                    set_toast(st, ok_msg, false, now_ms);
                    ui_beep(st, p, 2800u, 25u);
                } else {
                    set_toast(st, seq::seq_error_name(err), true, now_ms);
                    ui_beep(st, p, 900u, 60u);
                }
            }
        } else if (st.tools_cursor == 6u) {
            open_limit_editor(st, AppView::Tools, st.focused_slot, slots);
            ui_beep(st, p, 2700u, 20u);
            return;
        } else if (st.tools_cursor == 7u) {
            toggle_remote_lock(st, p, slots, now_ms);
        } else if (st.tools_cursor == 8u) {
            st.live_edit_mode = !st.live_edit_mode;
            cfg.config_mut().live_edit_mode = st.live_edit_mode;
            ui_beep(st, p, 2500u, 15u);
            st.dirty = true;
        } else if (st.tools_cursor == 9u) {
            st.buzzer_enabled = !st.buzzer_enabled;
            cfg.config_mut().buzzer_enabled = st.buzzer_enabled;
            ui_beep(st, p, 2500u, 15u);
            st.dirty = true;
        } else if (st.tools_cursor == 10u) {
            cfg.capture_from(slots);
            cfg.config_mut().backlight_pct = st.backlight_pct;
            cfg.config_mut().buzzer_enabled = st.buzzer_enabled;
            cfg.config_mut().live_edit_mode = st.live_edit_mode;
            if (cfg.save(store)) {
                set_toast(st, "CONFIG SAVED", false, now_ms);
                ui_beep(st, p, 3000u, 30u);
            } else {
                set_toast(st, "SAVE ERR", true, now_ms);
                ui_beep(st, p, 900u, 70u);
            }
        } else if (st.tools_cursor == 11u) {
            pairing_ui_enter(st.pairing, st.uid_hash, st.focused_slot, slots);
            st.view = AppView::Pairing;
            ui_beep(st, p, 2700u, 20u);
            st.dirty = true;
            return;
        }
    }

    // E: cycle backlight
    if (ev.pressed(hal::Button::E)) {
        cycle_backlight(st, p, cfg);
    }
}

}  // namespace

void ui_init(UiState& st, const hal::Platform& p, const DashboardViewData& data) noexcept {
    st = UiState{};
    st.uid_hash = p.uid_hash();
    st.platform_name = p.platform_name();
    st.backlight_pct = 100u;
    st.buzzer_enabled = true;
    st.live_edit_mode = false;
    if (data.cfg) {
        const auto& c = data.cfg->config();
        if (c.backlight_pct == 25u || c.backlight_pct == 50u ||
            c.backlight_pct == 75u || c.backlight_pct == 100u) {
            st.backlight_pct = c.backlight_pct;
        }
        st.buzzer_enabled = c.buzzer_enabled;
        st.live_edit_mode = c.live_edit_mode;
    }
    st.view = AppView::Home;
    st.spark_mode = SparkMode::Both;
    st.tools_cursor = 0u;
    st.tools_scroll = 0u;
    st.show_diag = false;
    st.remote_locked = false;
    st.dirty = true;

    const uint32_t now_ms = p.millis();
    st.uptime_sec = now_ms / 1000u;
    st.last_render_ms = now_ms;
    st.frames_in_sec = 0;
    st.display_fps = 1;

    ensure_valid_focus(st, data);
    p.set_backlight(st.backlight_pct);
    sync_leds(p, data);
}

void ui_update(UiState& st, const hal::Platform& p, const hal::InputEvents& ev,
               radio::SlotManager& slots, config::ConfigManager& cfg,
               hal::ConfigStore& store, const DashboardViewData& data,
               uint32_t now_ms, seq::SequenceEngine* seq) noexcept {
    ensure_valid_focus(st, data);
    const PairedList paired = collect_paired(data);
    if (data.slots && !data.slots[st.tools_seq_slot].paired && paired.count > 0u) {
        st.tools_seq_slot = paired.indices[0];
    }

    // Mirror SlotManager::remote_locked() into UiState when available (conflict-free #97 contract).
    if (mgr_has_remote_lock_api(slots)) {
        const bool rl = mgr_remote_locked(slots);
        if (rl != st.remote_locked) {
            st.remote_locked = rl;
            st.dirty = true;
        }
    }

    // Sync preferences if modified externally (e.g. factory reset over USB)
    if (cfg.config().buzzer_enabled != st.buzzer_enabled) {
        st.buzzer_enabled = cfg.config().buzzer_enabled;
        st.dirty = true;
    }
    if (cfg.config().live_edit_mode != st.live_edit_mode) {
        st.live_edit_mode = cfg.config().live_edit_mode;
        st.dirty = true;
    }

    // Auto-expire toast banner
    if (st.toast_len > 0u && static_cast<int32_t>(now_ms - st.toast_expire_ms) >= 0) {
        st.toast_len = 0u;
        st.dirty = true;
    }

    // Check active Confirm draft against live telemetry BEFORE processing button C!
    bool draft_just_cancelled = false;
    if (st.draft.active && data.slots && st.focused_slot < radio::kNumSlots) {
        sync_draft_with_live_slot(st, data.slots[st.focused_slot], data, now_ms);
        draft_just_cancelled = !st.draft.active;
    }

    // Live-refresh untouched fields in Soft-Limit Editor so concurrent host tightenings are visible.
    if (st.limit_editor.open) {
        sync_limit_editor_with_live_slot(st, slots);
    }

    // Emergency ALL OFF: long-press D works in EVERY view (Home, Focus, Tools, Pairing, Limits)!
    if (ev.long_pressed(hal::Button::D)) {
        trigger_all_off(st, p, slots, seq, now_ms);
    } else if (st.limit_editor.open) {
        handle_limit_editor_input(st, p, ev, slots, cfg, store, data, now_ms, seq);
    } else if (st.view == AppView::Pairing) {
        if (pairing_ui_tick(st.pairing, p, slots, cfg, store, st.buzzer_enabled, now_ms)) {
            st.dirty = true;
        }
        // Safety (P1/P2): refuse pairing mutations/scan/swap while any sequence is running or paused.
        const bool seq_active = (seq != nullptr && seq->any_active());
        const bool pair_mut_attempt =
            (st.pairing.phase == PairingPhase::Idle || st.pairing.phase == PairingPhase::Failed) &&
            (ev.pressed(hal::Button::C) || ev.long_pressed(hal::Button::C) ||
             ev.pressed(hal::Button::D) || ev.long_pressed(hal::Button::B));
        if (seq_active && pair_mut_attempt) {
            st.pairing.swap_active = false;
            set_toast(st, "STOP SEQ BEFORE PAIR", true, now_ms);
            ui_beep(st, p, 900u, 60u);
        } else {
            bool pair_dirty = false;
            const PairingNavAction nav = pairing_ui_handle_input(
                st.pairing, p, ev, slots, cfg, store, st.buzzer_enabled, now_ms, pair_dirty);
            if (pair_dirty) {
                st.dirty = true;
            }
            if (st.pairing.toast_len > 0u) {
                set_toast(st, std::string_view(st.pairing.toast_msg, st.pairing.toast_len),
                          st.pairing.toast_is_error, now_ms);
                st.pairing.toast_len = 0u;
            }
            if (nav == PairingNavAction::ExitTools) {
                st.view = (slots.paired_count() > 0u) ? AppView::Tools : AppView::Home;
                st.dirty = true;
            } else if (nav == PairingNavAction::OpenFocus) {
                st.focused_slot = st.pairing.selected_slot;
                slots.set_focused_slot(st.focused_slot);
                st.view = AppView::Focus;
                st.draft.active = false;
                st.draft.touched_mask = 0u;
                st.draft.field_idx = 0u;
                seed_draft_from_slot(st.draft, st.focused_slot, slots.slot(st.focused_slot));
                st.dirty = true;
            }
        }
    } else if (st.view == AppView::Home) {
        int32_t nav_delta = ev.enc_left_delta;
        if (ev.pressed(hal::Button::A)) {
            nav_delta -= 1;
        }
        if (ev.pressed(hal::Button::B)) {
            nav_delta += 1;
        }
        if (nav_delta != 0 && paired.count > 0u) {
            int32_t pos = 0;
            for (uint8_t i = 0; i < paired.count; ++i) {
                if (paired.indices[i] == st.focused_slot) {
                    pos = i;
                    break;
                }
            }
            int32_t next_pos = (pos + nav_delta) % static_cast<int32_t>(paired.count);
            if (next_pos < 0) {
                next_pos += static_cast<int32_t>(paired.count);
            }
            st.focused_slot = paired.indices[next_pos];
            ui_beep(st, p, nav_delta > 0 ? 2400u : 2000u, 15u);
            st.dirty = true;
        }

        // Long-press C -> Tools view; short-press C -> Focus view
        if (ev.long_pressed(hal::Button::C)) {
            st.view = AppView::Tools;
            st.draft.active = false;
            st.draft.touched_mask = 0u;
            sync_tools_scroll(st);
            ui_beep(st, p, 2600u, 22u);
            st.dirty = true;
        } else if (ev.pressed(hal::Button::C)) {
            if (paired.count == 0u) {
                pairing_ui_enter(st.pairing, st.uid_hash, st.focused_slot, slots);
                st.view = AppView::Pairing;
                ui_beep(st, p, 2700u, 20u);
                st.dirty = true;
            } else {
                st.view = AppView::Focus;
                st.draft.active = false;
                st.draft.touched_mask = 0u;
                st.draft.field_idx = 0u;
                if (data.slots) {
                    seed_draft_from_slot(st.draft, st.focused_slot, data.slots[st.focused_slot]);
                }
                ui_beep(st, p, 2800u, 20u);
                st.dirty = true;
            }
        }

        if (ev.pressed(hal::Button::D)) {
            toggle_focused_output(st, p, slots, data, now_ms, seq);
        }

        if (ev.long_pressed(hal::Button::E)) {
            st.show_diag = !st.show_diag;
            ui_beep(st, p, st.show_diag ? 2600u : 1900u, 18u);
            st.dirty = true;
        } else if (ev.pressed(hal::Button::E)) {
            cycle_backlight(st, p, cfg);
        }
    } else if (st.view == AppView::Tools) {
        handle_tools_input(st, p, ev, slots, cfg, store, data, now_ms, seq);
    } else {
        // --- Focus View Controls (Confirm or Live edit mode) ---
        const radio::SlotState empty_slot{};
        const radio::SlotState& cur =
            (data.slots && st.focused_slot < radio::kNumSlots) ? data.slots[st.focused_slot]
                                                               : empty_slot;

        // Directional L-ENC field selection (ui-logic#17): CCW -> left field (0), CW -> right field (1).
        if (ev.enc_left_delta != 0) {
            const uint8_t next_field = (ev.enc_left_delta > 0) ? 1u : 0u;
            if (next_field != st.draft.field_idx) {
                st.draft.field_idx = next_field;
                ui_beep(st, p, 2200u, 12u);
                st.dirty = true;
            }
        }

        if (ev.enc_right_delta != 0 && cur.paired) {
            const AdjustResult res = adjust_draft_value(st, cur, ev.enc_right_delta);
            if (res == AdjustResult::OfflineOrNoEcho) {
                set_toast(st, can_edit_slot(cur) ? "WAIT SETPOINT ECHO" : "CHANNEL OFFLINE",
                          true, now_ms);
                ui_beep(st, p, 900u, 45u);
            } else if (res == AdjustResult::ModeBlockedWhileOn) {
                set_toast(st, "TURN OFF FOR MODE", true, now_ms);
                ui_beep(st, p, 900u, 55u);
            } else if (res == AdjustResult::Ok || res == AdjustResult::HitSoftLimit) {
                if (res == AdjustResult::HitSoftLimit) {
                    set_toast(st, "AT SOFT LIMIT", true, now_ms);
                }
                const bool is_load_mode_edit =
                    radio::is_load(cur.type) &&
                    ((st.draft.field_idx == 0u) || ((st.draft.touched_mask & kDraftMode) != 0u));
                // Safety (gap1#3 / ui-logic#8): NEVER auto-apply an L1060 mode change in Live mode!
                if (st.live_edit_mode && !is_load_mode_edit) {
                    apply_draft(st, p, slots, cfg, cur, now_ms);
                } else {
                    if (is_load_mode_edit && st.live_edit_mode) {
                        set_toast(st, "PRESS C TO CONFIRM MODE", false, now_ms);
                    }
                    ui_beep(st, p, 3000u, 8u);
                    st.dirty = true;
                }
            }
        }

        // Long-press B in Focus opens On-Device Soft-Limit Editor directly for this channel!
        if (ev.long_pressed(hal::Button::B) && cur.paired) {
            open_limit_editor(st, AppView::Focus, st.focused_slot, slots);
            ui_beep(st, p, 2700u, 20u);
        } else if (ev.pressed(hal::Button::B)) {
            st.draft.step_idx = static_cast<uint8_t>((st.draft.step_idx + 1u) % 3u);
            ui_beep(st, p, 2500u, 12u);
            st.dirty = true;
        }

        if (ev.pressed(hal::Button::C) && cur.paired) {
            if (st.draft.active) {
                apply_draft(st, p, slots, cfg, cur, now_ms);
            } else if (slot_is_tripped(cur)) {
                // Safe on-device supervisory trip clear while OFF (Defect #6)
                if (cur.output_on || slot_force_off_latched(cur)) {
                    set_toast(st, "TURN OFF TO CLEAR TRIP", true, now_ms);
                    ui_beep(st, p, 900u, 60u);
                } else {
                    const auto err = mgr_clear_trip(slots, st.focused_slot);
                    if (err == radio::ControlError::None) {
                        set_toast(st, "TRIP CLEARED", false, now_ms);
                        ui_beep(st, p, 2900u, 25u);
                    } else {
                        set_slot_error_toast(st, st.focused_slot, err, now_ms);
                        ui_beep(st, p, 900u, 60u);
                    }
                }
                st.dirty = true;
            } else if (!st.live_edit_mode && !draft_just_cancelled) {
                if (!can_edit_slot(cur)) {
                    set_toast(st, "CHANNEL OFFLINE", true, now_ms);
                    ui_beep(st, p, 900u, 45u);
                } else {
                    seed_draft_from_slot(st.draft, st.focused_slot, cur);
                    st.draft.active = true;
                    ui_beep(st, p, 2600u, 14u);
                    st.dirty = true;
                }
            }
        }

        if (ev.pressed(hal::Button::A)) {
            if (st.draft.active) {
                st.draft.active = false;
                st.draft.touched_mask = 0u;
                ui_beep(st, p, 1800u, 15u);
            } else {
                st.view = AppView::Home;
                ui_beep(st, p, 2000u, 15u);
            }
            st.dirty = true;
        }

        if (ev.pressed(hal::Button::D)) {
            toggle_focused_output(st, p, slots, data, now_ms, seq);
        }

        if (ev.long_pressed(hal::Button::E)) {
            cycle_backlight(st, p, cfg);
        } else if (ev.pressed(hal::Button::E)) {
            st.spark_mode = static_cast<SparkMode>((static_cast<uint8_t>(st.spark_mode) + 1u) % 3u);
            ui_beep(st, p, 2700u, 12u);
            st.dirty = true;
        }
    }

    // Track telemetry, confirmation transitions, trips, mismatch, USB, Remote Lock & watchdog status
    uint32_t rx_total = 0u;
    uint8_t online_mask = 0u;
    uint8_t paired_mask = 0u;
    uint8_t trip_mask = 0u;
    uint8_t mismatch_mask = 0u;
    bool confirm_changed = false;
    if (data.slots) {
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            const auto& s = data.slots[i];
            rx_total += s.rx_count;
            if (s.paired) {
                paired_mask |= static_cast<uint8_t>(1u << i);
            }
            if (s.link == radio::LinkStatus::Online) {
                online_mask |= static_cast<uint8_t>(1u << i);
            }
            if (slot_is_tripped(s)) {
                trip_mask |= static_cast<uint8_t>(1u << i);
            }
            if (slot_has_mismatch(s)) {
                mismatch_mask |= static_cast<uint8_t>(1u << i);
            }
            if (s.confirm_state != st.last_confirm[i]) {
                confirm_changed = true;
                if (s.confirm_state == radio::ConfirmState::Failed) {
                    set_slot_error_toast(st, i,
                                         s.last_error != radio::ControlError::None
                                             ? s.last_error
                                             : radio::ControlError::NotConfirmed,
                                         now_ms);
                    ui_beep(st, p, 900u, 60u);
                }
                st.last_confirm[i] = s.confirm_state;
            }
        }
    }

    // Announce newly tripped slot immediately via toast + alarm beep
    const uint8_t new_trips = static_cast<uint8_t>(trip_mask & static_cast<uint8_t>(~st.last_trip_mask));
    if (new_trips != 0u && data.slots) {
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            if ((new_trips & static_cast<uint8_t>(1u << i)) != 0u) {
                char msg[24];
                msg[0] = 'C'; msg[1] = 'H'; msg[2] = static_cast<char>('1' + i); msg[3] = ' ';
                char tbuf[14];
                const auto tsv = fmt_trip_tag(tbuf, data.slots[i]);
                std::size_t pos = 4u;
                for (std::size_t k = 0; k < tsv.size() && pos + 1u < sizeof(msg); ++k) {
                    msg[pos++] = tsv[k];
                }
                set_toast(st, std::string_view(msg, pos), true, now_ms);
                ui_beep(st, p, 950u, 90u);
                break;
            }
        }
    }

    const uint32_t seq_rev = data.seq ? data.seq->revision() : 0u;
    const bool seq_changed = (seq_rev != st.last_seq_rev);
    const bool seq_running = (data.seq && data.seq->any_running());

    const bool status_changed =
        (data.usb_connected != st.last_usb_connected) ||
        (data.wdt_armed != st.last_wdt_armed) ||
        (data.wdt_tripped != st.last_wdt_tripped) ||
        (st.remote_locked != st.last_remote_locked) ||
        (trip_mask != st.last_trip_mask) ||
        (mismatch_mask != st.last_mismatch_mask) ||
        seq_changed;

    if (data.wdt_tripped && !st.last_wdt_tripped) {
        set_toast(st, "HOST WDT TRIPPED", true, now_ms);
        ui_beep(st, p, 1000u, 80u);
    }

    if (status_changed) {
        st.last_usb_connected = data.usb_connected;
        st.last_wdt_armed = data.wdt_armed;
        st.last_wdt_tripped = data.wdt_tripped;
        st.last_remote_locked = st.remote_locked;
        st.last_trip_mask = trip_mask;
        st.last_mismatch_mask = mismatch_mask;
        st.last_seq_rev = seq_rev;
        st.dirty = true;
        sync_leds(p, data);
    }

    const bool telemetry_changed =
        (rx_total != st.last_rx_total) ||
        (online_mask != st.last_online_mask) ||
        (paired_mask != st.last_paired_mask) ||
        confirm_changed ||
        seq_running;

    if (telemetry_changed) {
        if ((now_ms - st.last_render_ms) >= kMinTelemetryRedrawMs ||
            online_mask != st.last_online_mask || paired_mask != st.last_paired_mask ||
            confirm_changed) {
            st.last_rx_total = rx_total;
            st.last_online_mask = online_mask;
            st.last_paired_mask = paired_mask;
            st.dirty = true;
        }
        sync_leds(p, data);
    }

    const uint32_t sec = now_ms / 1000u;
    if (sec != st.uptime_sec) {
        st.uptime_sec = sec;
        st.display_fps = (st.frames_in_sec > 0u) ? st.frames_in_sec : 1u;
        st.frames_in_sec = 0u;
        st.dirty = true;
    }
}

void ui_draw_strip(Canvas& canvas, const UiState& st, const DashboardViewData& data) noexcept {
    const PairedList paired = collect_paired(data);
    draw_top_bar(canvas, st, data, paired);

    if (st.limit_editor.open) {
        draw_limit_editor_view(canvas, st, data);
    } else if (st.view == AppView::Focus) {
        draw_focus_view(canvas, st, data);
    } else if (st.view == AppView::Tools) {
        draw_tools_view(canvas, st, data);
    } else if (st.view == AppView::Pairing) {
        pairing_ui_draw_strip(canvas, st.pairing, data.slots, data.cfg, st.last_render_ms);
    } else {
        draw_home_view(canvas, st, data, paired);
    }

    draw_toast(canvas, st);
    draw_bottom_bar(canvas, st, data);
}

void ui_render(UiState& st, Canvas& canvas, const hal::Platform& p,
               const DashboardViewData& data, uint32_t now_ms,
               RenderYieldFn yield_fn, void* yield_ctx) noexcept {
    if (!st.dirty) {
        return;
    }
    st.dirty = false;
    st.last_render_ms = now_ms;

    // Hoist Focus sparkline min/max scan once per frame instead of repeating across 6 strips.
    st.spark_cache.valid = false;
    if (!st.limit_editor.open && st.view == AppView::Focus && data.slots &&
        st.focused_slot < radio::kNumSlots && data.slots[st.focused_slot].paired) {
        compute_spark_range(data.slots[st.focused_slot], st.spark_cache);
    }

    for (uint16_t s = 0; s < hal::kNumStrips; ++s) {
        const auto strip_y = static_cast<int16_t>(s * hal::kStripH);
        canvas.begin_strip(strip_y, kBg);
        ui_draw_strip(canvas, st, data);
        canvas.flush_strip(p);
        if (yield_fn != nullptr) {
            yield_fn(yield_ctx);
        }
    }

    st.spark_cache.valid = false;

    if (st.frames_in_sec < 999u) {
        ++st.frames_in_sec;
    }
}

}  // namespace ui
