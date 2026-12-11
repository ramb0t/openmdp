// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room Guided On-Device Pairing UI & 0x05/0x06 Radio Handshake Controller.

#include "app/pairing_ui.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <string_view>

#include "app/font.hpp"
#include "radio/codec.hpp"
#include "radio/pairing.hpp"

namespace ui {

namespace {

// Palette matched cleanly to OpenMDP's dark bench instrument theme (RGB565).
inline constexpr uint16_t kCardBg       = rgb565(22, 29, 40);
inline constexpr uint16_t kCardFocusBg  = rgb565(28, 38, 54);
inline constexpr uint16_t kCardBorder   = rgb565(46, 59, 78);
inline constexpr uint16_t kCardDivider  = rgb565(36, 47, 64);
inline constexpr uint16_t kPlotBg       = rgb565(15, 20, 29);
inline constexpr uint16_t kBarTrack     = rgb565(36, 46, 62);
inline constexpr uint16_t kTopBarLine   = rgb565(48, 62, 84);
inline constexpr uint16_t kSoftkeyBg    = rgb565(17, 23, 33);

inline constexpr uint16_t kKeyPillBg    = rgb565(34, 45, 62);
inline constexpr uint16_t kKeyPillBorder= rgb565(56, 72, 96);
inline constexpr uint16_t kKeyActiveBg  = rgb565(34, 96, 164);
inline constexpr uint16_t kKeyApplyBg   = rgb565(22, 134, 72);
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

inline constexpr uint16_t kPillMdpBg    = rgb565(82, 52, 136);
inline constexpr uint16_t kPillMdpText  = rgb565(222, 196, 255);
inline constexpr uint16_t kPillStkBg    = rgb565(38, 52, 72);
inline constexpr uint16_t kPillClrBg    = rgb565(92, 34, 44);
inline constexpr uint16_t kPillOnBg     = rgb565(22, 136, 72);
inline constexpr uint16_t kPillSyncBg   = rgb565(28, 104, 146);
inline constexpr uint16_t kPillOfflBg   = rgb565(68, 36, 44);

inline constexpr int16_t kBottomBarY    = 216;

inline constexpr uint16_t kDefaultAccents[radio::kNumSlots] = {
    rgb565(250, 190, 42),   // CH1 Amber
    rgb565(48, 204, 248),   // CH2 Cyan
    rgb565(46, 214, 118),   // CH3 Emerald
    rgb565(246, 98, 148),   // CH4 Coral/Magenta
    rgb565(174, 130, 255),  // CH5 Violet
    rgb565(255, 138, 66),   // CH6 Orange
};

void pair_beep(bool buzzer_enabled, const hal::Platform& p, uint16_t freq_hz,
               uint16_t duration_ms) noexcept {
    if (buzzer_enabled) {
        p.beep(freq_hz, duration_ms);
    }
}

void set_pair_toast(PairingUiState& pst, std::string_view msg, bool is_error) noexcept {
    const size_t n = std::min(msg.size(), sizeof(pst.toast_msg) - 1u);
    for (size_t i = 0; i < n; ++i) {
        pst.toast_msg[i] = msg[i];
    }
    pst.toast_msg[n] = '\0';
    pst.toast_len = static_cast<uint8_t>(n);
    pst.toast_is_error = is_error;
}

[[nodiscard]] constexpr uint16_t sanitize_accent(uint8_t slot_idx,
                                                 uint16_t stock_rgb565) noexcept {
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

[[nodiscard]] bool is_valid_rf_addr(const uint8_t addr[5]) noexcept {
    bool all_zero = true;
    bool all_ff = true;
    for (size_t i = 0; i < 5u; ++i) {
        if (addr[i] != 0x00u) all_zero = false;
        if (addr[i] != 0xFFu) all_ff = false;
    }
    return !all_zero && !all_ff;
}

[[nodiscard]] bool addr_collides_other(const uint8_t cand[5], uint8_t target_slot,
                                       const radio::SlotState slots[radio::kNumSlots]) noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (i == target_slot || !slots[i].paired) {
            continue;
        }
        if (std::memcmp(slots[i].addr, cand, 5u) == 0) {
            return true;
        }
    }
    return false;
}

[[nodiscard]] int8_t find_uid_slot(const uint8_t uid[4], const radio::SlotManager& slots) noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        const auto& s = slots.slot(i);
        if (s.paired && std::memcmp(s.uid, uid, 4u) == 0) {
            return static_cast<int8_t>(i);
        }
    }
    return -1;
}

void sync_target_for_slot(PairingUiState& pst, const radio::SlotManager& slots,
                          bool sync_channel) noexcept {
    if (pst.selected_slot >= radio::kNumSlots) {
        pst.selected_slot = 0u;
    }
    const auto& s = slots.slot(pst.selected_slot);
    if (sync_channel) {
        if (s.paired && s.rf_ch >= radio::kMinRfChannel && s.rf_ch <= radio::kMaxRfChannel) {
            pst.target_rf_ch = s.rf_ch;
        } else {
            pst.target_rf_ch = radio::derive_default_rf_ch(pst.uid_hash);
        }
    }
    pairing_allocate_slot_addr(pst.uid_hash, pst.selected_slot, &slots.slot(0), pst.target_addr);
}

void adjust_rf_channel(PairingUiState& pst, int32_t delta) noexcept {
    if (delta == 0) {
        return;
    }
    constexpr int32_t kMin = static_cast<int32_t>(radio::kMinRfChannel);
    constexpr int32_t kMax = static_cast<int32_t>(radio::kMaxRfChannel);
    constexpr int32_t kSpan = kMax - kMin + 1;
    int32_t cur = static_cast<int32_t>(pst.target_rf_ch) - kMin;
    cur = (cur + delta) % kSpan;
    if (cur < 0) {
        cur += kSpan;
    }
    pst.target_rf_ch = static_cast<uint8_t>(kMin + cur);
}

std::string_view fmt_uid4(std::span<char> out, const uint8_t uid[4]) noexcept {
    if (out.size() < 8u) {
        return {};
    }
    static constexpr char kHex[] = "0123456789ABCDEF";
    for (size_t i = 0; i < 4u; ++i) {
        out[i * 2u + 0u] = kHex[(uid[i] >> 4) & 0x0Fu];
        out[i * 2u + 1u] = kHex[uid[i] & 0x0Fu];
    }
    return std::string_view(out.data(), 8u);
}

std::string_view fmt_addr_msb(std::span<char> out, const uint8_t addr[5]) noexcept {
    if (out.size() < 14u) {
        return {};
    }
    static constexpr char kHex[] = "0123456789abcdef";
    size_t pos = 0;
    for (int i = 4; i >= 0; --i) {
        const uint8_t b = addr[i];
        out[pos++] = kHex[(b >> 4) & 0x0Fu];
        out[pos++] = kHex[b & 0x0Fu];
        if (i > 0) {
            out[pos++] = ':';
        }
    }
    return std::string_view(out.data(), pos);
}

std::string_view fmt_ch_mhz(std::span<char> out, uint8_t rf_ch) noexcept {
    // Formats e.g. "CH27 (2427MHz)" (max 14 chars)
    if (out.size() < 16u) {
        return {};
    }
    size_t pos = 0;
    out[pos++] = 'C';
    out[pos++] = 'H';
    const auto ch_sv = fmt_uint(std::span<char>(out.data() + pos, out.size() - pos), rf_ch);
    pos += ch_sv.size();
    out[pos++] = ' ';
    out[pos++] = '(';
    const auto freq_sv =
        fmt_uint(std::span<char>(out.data() + pos, out.size() - pos), 2400u + rf_ch);
    pos += freq_sv.size();
    out[pos++] = 'M';
    out[pos++] = 'H';
    out[pos++] = 'z';
    out[pos++] = ')';
    return std::string_view(out.data(), pos);
}

std::string_view fmt_ch_short(std::span<char> out, uint8_t rf_ch) noexcept {
    if (out.size() < 5u) {
        return {};
    }
    out[0] = 'C';
    out[1] = 'H';
    const auto num = fmt_uint(std::span<char>(out.data() + 2, out.size() - 2), rf_ch);
    return std::string_view(out.data(), 2u + num.size());
}

void draw_softkey_pill(Canvas& c, int16_t x, int16_t y, int16_t w, int16_t h,
                       std::string_view label, uint16_t bg, uint16_t fg,
                       uint16_t border = kKeyPillBorder) noexcept {
    c.fill_round_rect(x, y, w, h, 2, bg);
    c.draw_round_rect(x, y, w, h, 2, border);
    c.draw_text_center(static_cast<int16_t>(x + w / 2), static_cast<int16_t>(y + 3), label, fg, 1);
}

[[nodiscard]] bool slot_is_live_or_pending_on(const radio::SlotState& s) noexcept {
    if (!s.paired) {
        return false;
    }
    if (s.output_on) {
        return true;
    }
    return ((s.desired_dirty_mask & radio::kDesiredOutput) != 0u) && s.desired_on;
}

template <typename MgrT>
[[nodiscard]] bool any_slot_live_or_pending_on(const MgrT& slots) noexcept {
    if constexpr (requires { slots.any_output_on(); }) {
        if (slots.any_output_on()) {
            return true;
        }
    }
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (slot_is_live_or_pending_on(slots.slot(i))) {
            return true;
        }
    }
    return false;
}

void begin_assign(PairingUiState& pst, const hal::Platform& p, radio::SlotManager& slots,
                  bool buzzer_enabled, uint32_t now_ms) noexcept {
    if (!slots.rf_ok()) {
        pst.phase = PairingPhase::Failed;
        pst.fail_reason = "SI24R1 RADIO NOT READY";
        slots.set_paused(false);
        pair_beep(buzzer_enabled, p, 900u, 70u);
        return;
    }
    if (any_slot_live_or_pending_on(slots)) {
        slots.set_paused(false);
        pst.phase = PairingPhase::Idle;
        pst.rx_listening = false;
        set_pair_toast(pst, "TURN ALL OFF TO PAIR", true);
        pair_beep(buzzer_enabled, p, 900u, 70u);
        return;
    }
    slots.set_paused(true);
    pst.phase = PairingPhase::Assigning;
    pst.phase_start_ms = now_ms;
    pst.last_tx_ms = 0u;
    pst.rx_deadline_ms = 0u;
    pst.rx_listening = false;
    pst.assign_attempts = 0u;
    pst.assigned_type = radio::ModuleType::Unknown;
    pst.saved_to_flash = false;
    pst.fail_reason = "";
    pair_beep(buzzer_enabled, p, 2700u, 20u);
}

void draw_subheader(Canvas& c, const PairingUiState& pst,
                    const config::ConfigManager* cfg) noexcept {
    if (c.strip_y() >= 43 || c.strip_y() + c.strip_height() <= 24) {
        return;
    }
    uint16_t accent = kBrandAccent;
    std::string_view title = "GUIDED PAIRING";
    std::string_view badge = (cfg && cfg->has_any_pairing_override()) ? "OPENMDP OVR" : "STOCK PAIR";
    uint16_t badge_col = (cfg && cfg->has_any_pairing_override()) ? kPillMdpText : kTextDim;

    switch (pst.phase) {
        case PairingPhase::Idle:
            if (pst.swap_active) {
                accent = kWarnAmber;
                title = "SWAP SLOTS - PICK DEST";
                char sbuf[8] = {'S', 'R', 'C', ' ', 'C', 'H',
                                static_cast<char>('1' + (pst.swap_src_slot % radio::kNumSlots)), '\0'};
                c.fill_rect(0, 24, hal::kScreenW, 18, blend565(kCardBg, accent, 24));
                c.fill_rect(0, 24, 4, 18, accent);
                c.hline(0, 42, hal::kScreenW, kCardBorder);
                c.draw_text(10, 30, title, kWhite, 1);
                c.draw_text_right(313, 30, std::string_view(sbuf, 7), kWarnAmber, 1);
                return;
            }
            break;
        case PairingPhase::Scanning:
            accent = kSyncTeal;
            title = "PAIRING - SCANNING";
            badge = "CH78 2478MHz";
            badge_col = kSyncTeal;
            break;
        case PairingPhase::Confirm:
            accent = kOkGreen;
            title = "PAIRING - CONFIRM";
            badge = "MODULE FOUND";
            badge_col = kOkGreen;
            break;
        case PairingPhase::Assigning:
            accent = kBrandAccent;
            title = "PAIRING - ASSIGNING";
            badge = "TX 0x06";
            badge_col = kBrandAccent;
            break;
        case PairingPhase::Done:
            accent = kOkGreen;
            title = "PAIRING - COMPLETE";
            badge = pst.saved_to_flash ? "FLASH SAVED" : "RAM ONLY";
            badge_col = pst.saved_to_flash ? kOkGreen : kWarnAmber;
            break;
        case PairingPhase::Failed:
            accent = kErrRed;
            title = "PAIRING - FAILED";
            badge = "RETRY / BACK";
            badge_col = kErrRed;
            break;
    }

    c.fill_rect(0, 24, hal::kScreenW, 18, blend565(kCardBg, accent, 24));
    c.fill_rect(0, 24, 4, 18, accent);
    c.hline(0, 42, hal::kScreenW, kCardBorder);
    c.draw_text(10, 30, title, kWhite, 1);
    c.draw_text_right(313, 30, badge, badge_col, 1);
}

void draw_idle_body(Canvas& c, const PairingUiState& pst, const radio::SlotState* slots,
                    const config::ConfigManager* cfg) noexcept {
    // 6 compact slot rows: y = 46, 65, 84, 103, 122, 141 (height 17, 2px gap -> ends at 158)
    for (uint8_t row = 0; row < radio::kNumSlots; ++row) {
        const auto ry = static_cast<int16_t>(46 + row * 19);
        constexpr int16_t kH = 17;
        if (c.strip_y() >= ry + kH || c.strip_y() + c.strip_height() <= ry) {
            continue;
        }

        const bool sel = (pst.selected_slot == row);
        const bool is_swap_src = pst.swap_active && (pst.swap_src_slot == row);
        const bool is_swap_dst = pst.swap_active && sel && !is_swap_src;
        const radio::SlotState empty_slot{};
        const radio::SlotState& s = slots ? slots[row] : empty_slot;
        const uint16_t accent =
            s.paired ? sanitize_accent(row, s.color_rgb565) : kDefaultAccents[row];
        const uint16_t row_bg = (sel || is_swap_src) ? kCardFocusBg : kCardBg;
        const uint16_t row_border =
            is_swap_src ? kWarnAmber : (is_swap_dst ? kOkGreen : (sel ? accent : kCardBorder));
        const uint16_t bar_col =
            is_swap_src ? kWarnAmber : (is_swap_dst ? kOkGreen : accent);

        c.fill_round_rect(6, ry, 308, kH, 3, row_bg);
        c.draw_round_rect(6, ry, 308, kH, 3, row_border);
        if (sel || is_swap_src) {
            c.fill_rect(8, static_cast<int16_t>(ry + 3), 3, static_cast<int16_t>(kH - 6), bar_col);
        }

        const int16_t ty = static_cast<int16_t>(ry + 5);
        char ch_lbl[4] = {'C', 'H', static_cast<char>('1' + row), '\0'};
        c.draw_text(14, ty, std::string_view(ch_lbl, 3),
                    (sel || is_swap_src) ? bar_col : kTextMain, 1);

        // Source badge: STK / MDP / CLR / ---
        const auto pmode = cfg ? cfg->pairing_mode(row) : config::PairingOverrideMode::InheritStock;
        std::string_view src_txt = "---";
        uint16_t src_bg = kPlotBg;
        uint16_t src_fg = kTextMuted;
        if (pmode == config::PairingOverrideMode::Paired) {
            src_txt = "MDP";
            src_bg = kPillMdpBg;
            src_fg = kPillMdpText;
        } else if (pmode == config::PairingOverrideMode::Cleared) {
            src_txt = "CLR";
            src_bg = kPillClrBg;
            src_fg = kWarnAmber;
        } else if (s.paired) {
            src_txt = "STK";
            src_bg = kPillStkBg;
            src_fg = kTextMain;
        }
        c.fill_round_rect(38, static_cast<int16_t>(ry + 3), 24, 11, 2, src_bg);
        c.draw_text_center(50, ty, src_txt, src_fg, 1);

        if (s.paired) {
            c.draw_text(68, ty, radio::module_type_name(s.type), kWhite, 1);

            char uid_buf[10];
            c.draw_text(106, ty, fmt_uid4(uid_buf, s.uid), kTextDim, 1);

            char rf_buf[8];
            c.draw_text(162, ty, fmt_ch_short(rf_buf, s.rf_ch), kTextMain, 1);

            char freq_buf[8];
            const auto fq = fmt_uint(freq_buf, 2400u + s.rf_ch);
            c.draw_text(196, ty, fq, kTextDim, 1);
            c.draw_text(221, ty, "MHz", kTextMuted, 1);

            // Subtle original wire-slot pill when slot was moved via software swap
            if (s.wire_slot < radio::kNumSlots && s.wire_slot != row) {
                char wbuf[3] = {'W', static_cast<char>('1' + s.wire_slot), '\0'};
                c.fill_round_rect(250, static_cast<int16_t>(ry + 3), 20, 11, 2, kPillMdpBg);
                c.draw_text_center(260, ty, std::string_view(wbuf, 2), kPillMdpText, 1);
            }

            if (is_swap_src) {
                c.fill_round_rect(276, static_cast<int16_t>(ry + 3), 32, 11, 2, kKeyEditBg);
                c.draw_text_center(292, ty, "SRC", kWarnAmber, 1);
            } else if (is_swap_dst) {
                c.fill_round_rect(276, static_cast<int16_t>(ry + 3), 32, 11, 2, kKeyApplyBg);
                c.draw_text_center(292, ty, "DST", kWhite, 1);
            } else {
                // Live link pill
                std::string_view lnk_txt = "OFFL";
                uint16_t lnk_bg = kPillOfflBg;
                uint16_t lnk_fg = kTextDim;
                if (s.link == radio::LinkStatus::Online) {
                    lnk_txt = "ON";
                    lnk_bg = kPillOnBg;
                    lnk_fg = kWhite;
                } else if (s.link == radio::LinkStatus::InfoQuery) {
                    lnk_txt = "SYNC";
                    lnk_bg = kPillSyncBg;
                    lnk_fg = kWhite;
                } else if (s.link == radio::LinkStatus::Stale) {
                    lnk_txt = "STAL";
                    lnk_bg = kKeyEditBg;
                    lnk_fg = kWhite;
                }
                c.fill_round_rect(276, static_cast<int16_t>(ry + 3), 32, 11, 2, lnk_bg);
                c.draw_text_center(292, ty, lnk_txt, lnk_fg, 1);
            }
        } else {
            c.draw_text(68, ty,
                        pmode == config::PairingOverrideMode::Cleared ? "CLEARED (STOCK SAFE)"
                                                                      : "EMPTY SLOT",
                        kTextMuted, 1);
            if (is_swap_src) {
                c.fill_round_rect(276, static_cast<int16_t>(ry + 3), 32, 11, 2, kKeyEditBg);
                c.draw_text_center(292, ty, "SRC", kWarnAmber, 1);
            } else if (is_swap_dst) {
                c.fill_round_rect(276, static_cast<int16_t>(ry + 3), 32, 11, 2, kKeyApplyBg);
                c.draw_text_center(292, ty, "DST", kWhite, 1);
            } else if (!pst.swap_active) {
                c.draw_text_right(306, ty, "C:PAIR", sel ? kBrandAccent : kTextMuted, 1);
            }
        }
    }

    // Selected-slot detail & target RF channel (or Swap preview) card (y = 163..212)
    constexpr int16_t kDetY = 163;
    constexpr int16_t kDetH = 49;
    if (c.strip_y() < kDetY + kDetH && c.strip_y() + c.strip_height() > kDetY) {
        const radio::SlotState empty_slot{};
        if (pst.swap_active) {
            const uint8_t src_i = pst.swap_src_slot % radio::kNumSlots;
            const uint8_t dst_i = pst.selected_slot % radio::kNumSlots;
            const radio::SlotState& sa = slots ? slots[src_i] : empty_slot;
            const radio::SlotState& sb = slots ? slots[dst_i] : empty_slot;
            const bool can_swap = (src_i != dst_i);

            c.fill_round_rect(6, kDetY, 308, kDetH, 3, kCardBg);
            c.draw_round_rect(6, kDetY, 308, kDetH, 3, can_swap ? kOkGreen : kWarnAmber);

            // Line 1: SWAP CHx (TYPE) <-> CHy (TYPE) + status badge
            char line1[40]{};
            size_t pos = 0u;
            auto append_sv = [&](std::string_view sv) noexcept {
                for (char ch : sv) {
                    if (pos + 1u < sizeof(line1)) {
                        line1[pos++] = ch;
                    }
                }
            };
            append_sv("SWAP CH");
            line1[pos++] = static_cast<char>('1' + src_i);
            append_sv(" (");
            append_sv(sa.paired ? radio::module_type_name(sa.type) : "EMPTY");
            append_sv(") <-> CH");
            line1[pos++] = static_cast<char>('1' + dst_i);
            append_sv(" (");
            append_sv(sb.paired ? radio::module_type_name(sb.type) : "EMPTY");
            append_sv(")");
            c.draw_text(13, static_cast<int16_t>(kDetY + 5),
                        std::string_view(line1, pos), kWhite, 1);
            c.draw_text_right(307, static_cast<int16_t>(kDetY + 5),
                              can_swap ? "READY" : "SAME",
                              can_swap ? kOkGreen : kWarnAmber, 1);

            // Line 2: Safety & wire-slot preservation guarantee
            c.draw_text(13, static_cast<int16_t>(kDetY + 20),
                        "WIRE SLOTS PRESERVED - STOCK FLASH SAFE", kBrandAccent, 1);

            // Line 3: Action guidance
            c.hline(12, static_cast<int16_t>(kDetY + 34), 296, kCardDivider);
            c.draw_text(13, static_cast<int16_t>(kDetY + 38),
                        "L-ENC/B:DEST  |  C:SWAP & SAVE  |  A:CANCEL", kTextDim, 1);
            return;
        }

        const radio::SlotState& sel_s =
            (slots && pst.selected_slot < radio::kNumSlots) ? slots[pst.selected_slot] : empty_slot;
        const bool ch_edited = sel_s.paired && (pst.target_rf_ch != sel_s.rf_ch);
        const uint16_t accent = sel_s.paired ? sanitize_accent(pst.selected_slot, sel_s.color_rgb565)
                                             : kDefaultAccents[pst.selected_slot % radio::kNumSlots];

        c.fill_round_rect(6, kDetY, 308, kDetH, 3, kCardBg);
        c.draw_round_rect(6, kDetY, 308, kDetH, 3, ch_edited ? kWarnAmber : accent);

        // Line 1: Selected slot + 5-byte address + storage source
        char sl_lbl[4] = {'C', 'H', static_cast<char>('1' + pst.selected_slot), '\0'};
        c.draw_text(13, static_cast<int16_t>(kDetY + 5), std::string_view(sl_lbl, 3), accent, 1);
        c.draw_text(37, static_cast<int16_t>(kDetY + 5), "ADDR", kTextDim, 1);
        char abuf[18];
        const uint8_t* show_addr = sel_s.paired ? sel_s.addr : pst.target_addr;
        c.draw_text(66, static_cast<int16_t>(kDetY + 5), fmt_addr_msb(abuf, show_addr), kWhite, 1);

        const auto pmode = cfg ? cfg->pairing_mode(pst.selected_slot)
                               : config::PairingOverrideMode::InheritStock;
        std::string_view src_long = sel_s.paired ? "SRC:STOCK" : "SRC:FREE";
        uint16_t src_col = kTextDim;
        if (pmode == config::PairingOverrideMode::Paired) {
            src_long = "SRC:OPENMDP";
            src_col = kPillMdpText;
        } else if (pmode == config::PairingOverrideMode::Cleared) {
            src_long = "SRC:CLEARED";
            src_col = kWarnAmber;
        }
        c.draw_text_right(307, static_cast<int16_t>(kDetY + 5), src_long, src_col, 1);

        // Line 2: Target RF channel pill (adjustable via R-ENC or E)
        c.draw_text(13, static_cast<int16_t>(kDetY + 20), "TARGET RF:", kTextDim, 1);
        char rf_buf[20];
        const auto rf_sv = fmt_ch_mhz(rf_buf, pst.target_rf_ch);
        c.fill_round_rect(76, static_cast<int16_t>(kDetY + 17), 96, 13, 2,
                          ch_edited ? kKeyEditBg : kKeyPillBg);
        c.draw_round_rect(76, static_cast<int16_t>(kDetY + 17), 96, 13, 2,
                          ch_edited ? kWarnAmber : kBrandAccent);
        c.draw_text_center(124, static_cast<int16_t>(kDetY + 20), rf_sv, kWhite, 1);
        c.draw_text_right(307, static_cast<int16_t>(kDetY + 20),
                          ch_edited ? "HOLD C:APPLY CH" : "R-ENC/E:SET CH",
                          ch_edited ? kWarnAmber : kTextDim, 1);

        // Line 3: Context guidance
        c.hline(12, static_cast<int16_t>(kDetY + 34), 296, kCardDivider);
        std::string_view tip = "C:PAIR MODULE  |  HOLD B:SWAP SLOTS";
        if (ch_edited) {
            tip = "C:RE-PAIR NEW CH  |  HOLD C:APPLY CH";
        } else if (pmode != config::PairingOverrideMode::InheritStock) {
            tip = "C:PAIR  |  D:STOCK  |  HOLD B:SWAP";
        } else if (sel_s.paired) {
            tip = "C:RE-PAIR  |  D:UNPAIR  |  HOLD B:SWAP";
        }
        c.draw_text(13, static_cast<int16_t>(kDetY + 38), tip, kTextDim, 1);
    }
}

void draw_scanning_body(Canvas& c, const PairingUiState& pst, uint32_t now_ms) noexcept {
    constexpr int16_t kX = 8;
    constexpr int16_t kY = 48;
    constexpr int16_t kW = 304;
    constexpr int16_t kH = 162;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_round_rect(kX, kY, kW, kH, 4, kCardBg);
    c.draw_round_rect(kX, kY, kW, kH, 4, kSyncTeal);

    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 10),
                       "SCANNING FOR MODULE", kBrandAccent, 2);

    // Remaining-time progress bar + animated sweep cursor
    const uint32_t elapsed = now_ms - pst.phase_start_ms;
    const uint32_t clamped = std::min(elapsed, PairingUiState::kScanTimeoutMs);
    const uint32_t remain_s =
        (PairingUiState::kScanTimeoutMs - clamped + 999u) / 1000u;

    c.draw_bar(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 32), 272, 6,
               PairingUiState::kScanTimeoutMs - clamped, PairingUiState::kScanTimeoutMs,
               kSyncTeal, kBarTrack);
    // Animated scanner pip sweeping across the bar
    const int16_t sweep = static_cast<int16_t>((pst.beacon_count * 17u) % 256u);
    c.fill_rect(static_cast<int16_t>(kX + 16 + sweep), static_cast<int16_t>(kY + 32), 16, 6,
                kWhite);

    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 44),
                "BEACON CH78 (2478MHz) FF:FF:FF:FF:FF", kTextDim, 1);

    char stat_buf[24];
    size_t pos = 0;
    const auto sec_sv = fmt_uint(std::span<char>(stat_buf, 8), remain_s);
    pos += sec_sv.size();
    stat_buf[pos++] = 's';
    stat_buf[pos++] = ' ';
    stat_buf[pos++] = 'T';
    stat_buf[pos++] = 'X';
    stat_buf[pos++] = ':';
    const auto tx_sv =
        fmt_uint(std::span<char>(stat_buf + pos, sizeof(stat_buf) - pos), pst.beacon_count);
    pos += tx_sv.size();
    c.draw_text_right(static_cast<int16_t>(kX + kW - 16), static_cast<int16_t>(kY + 44),
                      std::string_view(stat_buf, pos), kWhite, 1);

    // Guided instructions inset box
    c.fill_round_rect(static_cast<int16_t>(kX + 12), static_cast<int16_t>(kY + 58), 280, 62, 3,
                      kPlotBg);
    c.draw_round_rect(static_cast<int16_t>(kX + 12), static_cast<int16_t>(kY + 58), 280, 62, 3,
                      kCardDivider);
    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 65),
                "1. POWER ON P905 / P906 / L1060 MODULE", kTextMain, 1);
    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 79),
                "2. ENTER PAIR MODE ON MODULE FRONT PANEL", kTextMain, 1);
    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 93),
                "3. KEEP MODULE NEAR M01 UNTIL DETECTED", kTextMain, 1);
    c.draw_text(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 107),
                "NORMAL SLOT POLLING PAUSED DURING SCAN", kTextDim, 1);

    // Target assignment preview footer
    char sl_buf[6] = {'C', 'H', static_cast<char>('1' + pst.selected_slot), '\0'};
    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 129), "TARGET:", kTextDim,
                1);
    c.draw_text(static_cast<int16_t>(kX + 62), static_cast<int16_t>(kY + 129),
                std::string_view(sl_buf, 3), kDefaultAccents[pst.selected_slot % radio::kNumSlots],
                1);

    char rf_buf[20];
    c.draw_text_right(static_cast<int16_t>(kX + kW - 16), static_cast<int16_t>(kY + 129),
                      fmt_ch_mhz(rf_buf, pst.target_rf_ch), kBlAccent, 1);

    char abuf[18];
    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 144), "ADDR:", kTextDim,
                1);
    c.draw_text(static_cast<int16_t>(kX + 52), static_cast<int16_t>(kY + 144),
                fmt_addr_msb(abuf, pst.target_addr), kTextMain, 1);
    c.draw_text_right(static_cast<int16_t>(kX + kW - 16), static_cast<int16_t>(kY + 144),
                      "STOCK FLASH SAFE", kOkGreen, 1);
}

void draw_confirm_body(Canvas& c, const PairingUiState& pst,
                       const radio::SlotState* slots) noexcept {
    constexpr int16_t kX = 8;
    constexpr int16_t kY = 48;
    constexpr int16_t kW = 304;
    constexpr int16_t kH = 162;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_round_rect(kX, kY, kW, kH, 4, kCardBg);
    c.draw_round_rect(kX, kY, kW, kH, 4, kOkGreen);

    // Discovery header band
    c.fill_round_rect(static_cast<int16_t>(kX + 8), static_cast<int16_t>(kY + 7), 288, 24, 3,
                      blend565(kCardBg, kOkGreen, 44));
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 12), "MODULE FOUND!", kOkGreen,
                       2);

    // Discovered UID + duplicate/re-pair notice
    char uid_buf[10];
    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 40), "MODULE UID:",
                kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 88), static_cast<int16_t>(kY + 40),
                fmt_uid4(uid_buf, pst.found_uid), kWhite, 1);

    if (pst.duplicate_slot >= 0) {
        char dup_buf[16];
        if (static_cast<uint8_t>(pst.duplicate_slot) == pst.selected_slot) {
            dup_buf[0] = 'R'; dup_buf[1] = 'E'; dup_buf[2] = '-'; dup_buf[3] = 'P';
            dup_buf[4] = 'A'; dup_buf[5] = 'I'; dup_buf[6] = 'R'; dup_buf[7] = ' ';
            dup_buf[8] = 'C'; dup_buf[9] = 'H';
            dup_buf[10] = static_cast<char>('1' + pst.duplicate_slot);
            c.fill_round_rect(static_cast<int16_t>(kX + 206), static_cast<int16_t>(kY + 37), 86, 13,
                              2, kPillSyncBg);
            c.draw_text_center(static_cast<int16_t>(kX + 249), static_cast<int16_t>(kY + 40),
                               std::string_view(dup_buf, 11), kWhite, 1);
        } else {
            dup_buf[0] = 'M'; dup_buf[1] = 'O'; dup_buf[2] = 'V'; dup_buf[3] = 'E';
            dup_buf[4] = ' '; dup_buf[5] = 'C'; dup_buf[6] = 'H';
            dup_buf[7] = static_cast<char>('1' + pst.duplicate_slot);
            c.fill_round_rect(static_cast<int16_t>(kX + 214), static_cast<int16_t>(kY + 37), 78, 13,
                              2, kKeyEditBg);
            c.draw_text_center(static_cast<int16_t>(kX + 253), static_cast<int16_t>(kY + 40),
                               std::string_view(dup_buf, 8), kWarnAmber, 1);
        }
    } else {
        c.fill_round_rect(static_cast<int16_t>(kX + 228), static_cast<int16_t>(kY + 37), 64, 13, 2,
                          kPillOnBg);
        c.draw_text_center(static_cast<int16_t>(kX + 260), static_cast<int16_t>(kY + 40), "NEW",
                           kWhite, 1);
    }

    c.hline(static_cast<int16_t>(kX + 12), static_cast<int16_t>(kY + 55), 280, kCardDivider);

    // Editable target slot row
    const bool slot_occupied =
        (slots && pst.selected_slot < radio::kNumSlots && slots[pst.selected_slot].paired);
    const uint16_t accent = kDefaultAccents[pst.selected_slot % radio::kNumSlots];
    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 64), "TARGET SLOT:",
                kTextDim, 1);
    c.fill_round_rect(static_cast<int16_t>(kX + 96), static_cast<int16_t>(kY + 60), 104, 15, 2,
                      kCardFocusBg);
    c.draw_round_rect(static_cast<int16_t>(kX + 96), static_cast<int16_t>(kY + 60), 104, 15, 2,
                      accent);
    char slot_desc[14] = {'C', 'H', static_cast<char>('1' + pst.selected_slot), ' ', '(',
                          slot_occupied ? 'R' : 'F', slot_occupied ? 'E' : 'R',
                          slot_occupied ? 'P' : 'E', slot_occupied ? 'L' : 'E', ')', '\0'};
    c.draw_text_center(static_cast<int16_t>(kX + 148), static_cast<int16_t>(kY + 64),
                       std::string_view(slot_desc, 10), kWhite, 1);
    c.draw_text_right(static_cast<int16_t>(kX + kW - 14), static_cast<int16_t>(kY + 64),
                      "L-ENC / B", kTextDim, 1);

    // Editable RF channel row
    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 85), "RF CHANNEL:",
                kTextDim, 1);
    c.fill_round_rect(static_cast<int16_t>(kX + 96), static_cast<int16_t>(kY + 81), 104, 15, 2,
                      kCardFocusBg);
    c.draw_round_rect(static_cast<int16_t>(kX + 96), static_cast<int16_t>(kY + 81), 104, 15, 2,
                      kBrandAccent);
    char rf_buf[20];
    c.draw_text_center(static_cast<int16_t>(kX + 148), static_cast<int16_t>(kY + 85),
                       fmt_ch_mhz(rf_buf, pst.target_rf_ch), kWhite, 1);
    c.draw_text_right(static_cast<int16_t>(kX + kW - 14), static_cast<int16_t>(kY + 85),
                      "R-ENC / E", kTextDim, 1);

    // Derived 5-byte address & persistence info
    char abuf[18];
    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 106), "SLOT ADDR:",
                kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 96), static_cast<int16_t>(kY + 106),
                fmt_addr_msb(abuf, pst.target_addr), kTextMain, 1);

    c.draw_text(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 121), "STORAGE:",
                kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 96), static_cast<int16_t>(kY + 121),
                "OPENMDP FLASH (STOCK SAFE)", kOkGreen, 1);

    // Action prompt band
    c.fill_round_rect(static_cast<int16_t>(kX + 12), static_cast<int16_t>(kY + 138), 280, 17, 3,
                      kKeyApplyBg);
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 143),
                       "PRESS C TO ASSIGN MODULE & SAVE", kWhite, 1);
}

void draw_assigning_body(Canvas& c, const PairingUiState& pst) noexcept {
    constexpr int16_t kX = 8;
    constexpr int16_t kY = 48;
    constexpr int16_t kW = 304;
    constexpr int16_t kH = 162;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_round_rect(kX, kY, kW, kH, 4, kCardBg);
    c.draw_round_rect(kX, kY, kW, kH, 4, kBrandAccent);

    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 16), "ASSIGNING MODULE...",
                       kBrandAccent, 2);

    c.draw_bar(static_cast<int16_t>(kX + 20), static_cast<int16_t>(kY + 46), 264, 8,
               pst.assign_attempts, PairingUiState::kMaxAssignAttempts, kBrandAccent, kBarTrack);

    char att_buf[20] = {'A', 'T', 'T', 'E', 'M', 'P', 'T', ' ',
                        static_cast<char>('0' + std::min<uint8_t>(pst.assign_attempts, 9u)), '/',
                        static_cast<char>('0' + PairingUiState::kMaxAssignAttempts), '\0'};
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 62),
                       std::string_view(att_buf, 11), kTextMain, 1);

    c.fill_round_rect(static_cast<int16_t>(kX + 16), static_cast<int16_t>(kY + 80), 272, 64, 3,
                      kPlotBg);
    char uid_buf[10];
    c.draw_text(static_cast<int16_t>(kX + 26), static_cast<int16_t>(kY + 90), "UID:", kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 76), static_cast<int16_t>(kY + 90),
                fmt_uid4(uid_buf, pst.found_uid), kWhite, 1);

    char sl_buf[4] = {'C', 'H', static_cast<char>('1' + pst.selected_slot), '\0'};
    c.draw_text(static_cast<int16_t>(kX + 164), static_cast<int16_t>(kY + 90), "SLOT:", kTextDim,
                1);
    c.draw_text(static_cast<int16_t>(kX + 204), static_cast<int16_t>(kY + 90),
                std::string_view(sl_buf, 3), kDefaultAccents[pst.selected_slot % radio::kNumSlots],
                1);

    char rf_buf[20];
    c.draw_text(static_cast<int16_t>(kX + 26), static_cast<int16_t>(kY + 106), "RF:", kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 76), static_cast<int16_t>(kY + 106),
                fmt_ch_mhz(rf_buf, pst.target_rf_ch), kBlAccent, 1);

    char abuf[18];
    c.draw_text(static_cast<int16_t>(kX + 26), static_cast<int16_t>(kY + 122), "ADDR:", kTextDim,
                1);
    c.draw_text(static_cast<int16_t>(kX + 76), static_cast<int16_t>(kY + 122),
                fmt_addr_msb(abuf, pst.target_addr), kTextMain, 1);
}

void draw_done_body(Canvas& c, const PairingUiState& pst,
                    const radio::SlotState* slots) noexcept {
    constexpr int16_t kX = 8;
    constexpr int16_t kY = 48;
    constexpr int16_t kW = 304;
    constexpr int16_t kH = 162;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_round_rect(kX, kY, kW, kH, 4, kCardBg);
    c.draw_round_rect(kX, kY, kW, kH, 4, kOkGreen);

    c.fill_round_rect(static_cast<int16_t>(kX + 8), static_cast<int16_t>(kY + 8), 288, 24, 3,
                      blend565(kCardBg, kOkGreen, 56));
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 13), "PAIRING COMPLETE!",
                       kOkGreen, 2);

    // Paired slot & module badge
    const uint16_t accent = kDefaultAccents[pst.selected_slot % radio::kNumSlots];
    char hdr[16];
    hdr[0] = 'C'; hdr[1] = 'H'; hdr[2] = static_cast<char>('1' + pst.selected_slot);
    hdr[3] = ' '; hdr[4] = '-'; hdr[5] = ' ';
    const std::string_view mname = radio::module_type_name(pst.assigned_type);
    for (size_t i = 0; i < mname.size() && (6u + i) < sizeof(hdr); ++i) {
        hdr[6u + i] = mname[i];
    }
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 40),
                       std::string_view(hdr, 6u + mname.size()), accent, 2);

    // Metadata box
    c.fill_round_rect(static_cast<int16_t>(kX + 14), static_cast<int16_t>(kY + 62), 276, 62, 3,
                      kPlotBg);
    c.draw_round_rect(static_cast<int16_t>(kX + 14), static_cast<int16_t>(kY + 62), 276, 62, 3,
                      kCardDivider);

    char uid_buf[10];
    c.draw_text(static_cast<int16_t>(kX + 24), static_cast<int16_t>(kY + 70), "UID:", kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 74), static_cast<int16_t>(kY + 70),
                fmt_uid4(uid_buf, pst.found_uid), kWhite, 1);

    // Live link status of newly paired slot
    const radio::SlotState empty_slot{};
    const radio::SlotState& s =
        (slots && pst.selected_slot < radio::kNumSlots) ? slots[pst.selected_slot] : empty_slot;
    const bool online = (s.link == radio::LinkStatus::Online);
    c.fill_round_rect(static_cast<int16_t>(kX + 216), static_cast<int16_t>(kY + 67), 66, 13, 2,
                      online ? kPillOnBg : kPillSyncBg);
    c.draw_text_center(static_cast<int16_t>(kX + 249), static_cast<int16_t>(kY + 70),
                       online ? "ONLINE" : "SYNCING", kWhite, 1);

    char rf_buf[20];
    c.draw_text(static_cast<int16_t>(kX + 24), static_cast<int16_t>(kY + 86), "RF:", kTextDim, 1);
    c.draw_text(static_cast<int16_t>(kX + 74), static_cast<int16_t>(kY + 86),
                fmt_ch_mhz(rf_buf, pst.target_rf_ch), kBlAccent, 1);

    char abuf[18];
    c.draw_text(static_cast<int16_t>(kX + 24), static_cast<int16_t>(kY + 102), "ADDR:", kTextDim,
                1);
    c.draw_text(static_cast<int16_t>(kX + 74), static_cast<int16_t>(kY + 102),
                fmt_addr_msb(abuf, pst.target_addr), kTextMain, 1);

    // Flash safety reassurance
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 132),
                       pst.saved_to_flash ? "SAVED TO OPENMDP PING-PONG FLASH"
                                          : "ACTIVE IN RAM (NO FLASH STORE)",
                       pst.saved_to_flash ? kOkGreen : kWarnAmber, 1);
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 146),
                       "STOCK 0x0803C000 & RX_ADDR.TXT UNTOUCHED", kTextDim, 1);
}

void draw_failed_body(Canvas& c, const PairingUiState& pst) noexcept {
    constexpr int16_t kX = 8;
    constexpr int16_t kY = 48;
    constexpr int16_t kW = 304;
    constexpr int16_t kH = 162;
    if (c.strip_y() >= kY + kH || c.strip_y() + c.strip_height() <= kY) {
        return;
    }

    c.fill_round_rect(kX, kY, kW, kH, 4, kCardBg);
    c.draw_round_rect(kX, kY, kW, kH, 4, kErrRed);

    c.fill_round_rect(static_cast<int16_t>(kX + 8), static_cast<int16_t>(kY + 8), 288, 24, 3,
                      blend565(kCardBg, kErrRed, 52));
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 13), "PAIRING FAILED", kErrRed,
                       2);

    const std::string_view reason =
        (pst.fail_reason && pst.fail_reason[0] != '\0') ? std::string_view(pst.fail_reason)
                                                        : std::string_view("NO RESPONSE");
    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 46), reason, kWarnAmber, 1);

    c.fill_round_rect(static_cast<int16_t>(kX + 14), static_cast<int16_t>(kY + 66), 276, 62, 3,
                      kPlotBg);
    c.draw_text(static_cast<int16_t>(kX + 24), static_cast<int16_t>(kY + 76),
                "1. CONFIRM MODULE IS IN PAIRING MODE", kTextMain, 1);
    c.draw_text(static_cast<int16_t>(kX + 24), static_cast<int16_t>(kY + 92),
                "2. KEEP MODULE WITHIN 1M OF M01", kTextMain, 1);
    c.draw_text(static_cast<int16_t>(kX + 24), static_cast<int16_t>(kY + 108),
                "3. PRESS C TO RETRY OR A FOR SLOTS", kTextDim, 1);

    c.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kY + 142),
                       "EXISTING PAIRINGS WERE NOT MODIFIED", kOkGreen, 1);
}

}  // namespace

void pairing_allocate_slot_addr(uint32_t uid_hash, uint8_t target_slot,
                                const radio::SlotState slots[radio::kNumSlots],
                                uint8_t out_addr[5]) noexcept {
    uint8_t base[5]{};
    radio::derive_slot_addr(uid_hash, 0u, base);

    // If re-pairing an already-paired slot with a valid non-colliding address, keep it stable.
    if (slots != nullptr && target_slot < radio::kNumSlots && slots[target_slot].paired &&
        is_valid_rf_addr(slots[target_slot].addr) &&
        !addr_collides_other(slots[target_slot].addr, target_slot, slots)) {
        std::memcpy(out_addr, slots[target_slot].addr, 5u);
        return;
    }

    // Start from BKDR-131 derived address for target_slot, avoiding 0x00, 0xFF, and collisions.
    uint8_t cand[5]{};
    std::memcpy(cand, base, 5u);
    uint8_t start_b0 = static_cast<uint8_t>(base[0] + target_slot);
    if (start_b0 == 0x00u || start_b0 == 0xFFu) {
        start_b0 = 0x01u;
    }

    for (uint16_t step = 0; step < 254u; ++step) {
        uint8_t b0 = static_cast<uint8_t>(start_b0 + step);
        if (b0 == 0x00u || b0 == 0xFFu) {
            continue;
        }
        cand[0] = b0;
        if (!is_valid_rf_addr(cand)) {
            continue;
        }
        if (slots == nullptr || !addr_collides_other(cand, target_slot, slots)) {
            std::memcpy(out_addr, cand, 5u);
            return;
        }
    }

    // Guaranteed fallback (at most 5 other slots can exist, so loop above always succeeds).
    std::memcpy(out_addr, cand, 5u);
}

void pairing_ui_enter(PairingUiState& pst, uint32_t uid_hash, uint8_t initial_slot,
                      const radio::SlotManager& slots) noexcept {
    pst = PairingUiState{};
    pst.uid_hash = uid_hash;
    pst.phase = PairingPhase::Idle;
    pst.selected_slot = (initial_slot < radio::kNumSlots) ? initial_slot : 0u;
    sync_target_for_slot(pst, slots, /*sync_channel=*/true);
}

void pairing_ui_abort(PairingUiState& pst, radio::SlotManager& slots) noexcept {
    if (pst.phase == PairingPhase::Scanning || pst.phase == PairingPhase::Confirm ||
        pst.phase == PairingPhase::Assigning) {
        if (slots.rf_ok()) {
            slots.radio_driver().standby();
        }
        slots.set_paused(false);
    }
    pst.phase = PairingPhase::Idle;
    pst.swap_active = false;
    pst.rx_listening = false;
    pst.fail_reason = "";
    sync_target_for_slot(pst, slots, /*sync_channel=*/false);
}

void pairing_ui_start_scan(PairingUiState& pst, const hal::Platform& p, radio::SlotManager& slots,
                           bool buzzer_enabled, uint32_t now_ms) noexcept {
    if (!slots.rf_ok()) {
        pst.phase = PairingPhase::Failed;
        pst.fail_reason = "SI24R1 RADIO NOT READY";
        slots.set_paused(false);
        pair_beep(buzzer_enabled, p, 900u, 70u);
        return;
    }
    // Safety (P1/P2): never pause normal RF polling or mutate pairing while any output is ON.
    if (any_slot_live_or_pending_on(slots)) {
        slots.set_paused(false);
        pst.rx_listening = false;
        if (pst.phase == PairingPhase::Failed) {
            pst.fail_reason = "TURN ALL OUTPUTS OFF";
        } else {
            pst.phase = PairingPhase::Idle;
        }
        set_pair_toast(pst, "TURN ALL OFF TO PAIR", true);
        pair_beep(buzzer_enabled, p, 900u, 70u);
        return;
    }

    sync_target_for_slot(pst, slots, /*sync_channel=*/false);
    slots.set_paused(true);

    pst.phase = PairingPhase::Scanning;
    pst.phase_start_ms = now_ms;
    pst.last_tx_ms = 0u;
    pst.rx_deadline_ms = 0u;
    pst.rx_listening = false;
    pst.beacon_count = 0u;
    pst.assign_attempts = 0u;
    pst.duplicate_slot = -1;
    std::memset(pst.found_uid, 0, sizeof(pst.found_uid));
    pst.assigned_type = radio::ModuleType::Unknown;
    pst.saved_to_flash = false;
    pst.fail_reason = "";
    pair_beep(buzzer_enabled, p, 2600u, 20u);
}

bool pairing_ui_tick(PairingUiState& pst, const hal::Platform& p, radio::SlotManager& slots,
                     config::ConfigManager& cfg, hal::ConfigStore& store, bool buzzer_enabled,
                     uint32_t now_ms) noexcept {
    // Safety (P1): if SlotManager was externally unpaused (e.g. USB ALL-OFF or host watchdog),
    // immediately abort any active pairing RF phase so emergency OFF is never blocked.
    if ((pst.phase == PairingPhase::Scanning || pst.phase == PairingPhase::Confirm ||
         pst.phase == PairingPhase::Assigning) && !slots.paused()) {
        if (slots.rf_ok()) {
            slots.radio_driver().standby();
        }
        pst.rx_listening = false;
        pst.phase = PairingPhase::Idle;
        pst.fail_reason = "";
        set_pair_toast(pst, "PAIR ABORTED: ALL OFF", true);
        pair_beep(buzzer_enabled, p, 1100u, 60u);
        return true;
    }

    if (pst.phase == PairingPhase::Confirm) {
        // Safety (P1): bound Confirm wait to 30 s so SlotManager can never stay paused indefinitely.
        if ((now_ms - pst.phase_start_ms) >= PairingUiState::kConfirmTimeoutMs) {
            if (slots.rf_ok()) {
                slots.radio_driver().standby();
            }
            pst.rx_listening = false;
            slots.set_paused(false);
            pst.phase = PairingPhase::Failed;
            pst.fail_reason = "CONFIRM TIMEOUT (30S)";
            set_pair_toast(pst, "CONFIRM TIMEOUT", true);
            pair_beep(buzzer_enabled, p, 900u, 70u);
            return true;
        }
        return false;
    }

    if (pst.phase == PairingPhase::Scanning) {
        if (!slots.rf_ok()) {
            slots.set_paused(false);
            pst.phase = PairingPhase::Failed;
            pst.fail_reason = "SI24R1 RADIO ERROR";
            pair_beep(buzzer_enabled, p, 900u, 70u);
            return true;
        }

        const auto& drv = slots.radio_driver();

        // 1. Drain any received 0x05 Pair Request packet first.
        if (pst.rx_listening) {
            uint8_t rx_pkt[radio::kPacketSize]{};
            if (drv.poll_rx(rx_pkt)) {
                radio::PairRequest05 req{};
                if (radio::parse_pair_request_05(rx_pkt, req)) {
                    drv.standby();
                    pst.rx_listening = false;
                    std::memcpy(pst.found_uid, req.uid, 4u);
                    pst.duplicate_slot = find_uid_slot(req.uid, slots);
                    sync_target_for_slot(pst, slots, /*sync_channel=*/false);
                    pst.phase = PairingPhase::Confirm;
                    pst.phase_start_ms = now_ms;
                    pair_beep(buzzer_enabled, p, 3100u, 35u);
                    return true;
                }
            }
        }

        // 2. Check overall 30 s scan timeout.
        if ((now_ms - pst.phase_start_ms) >= PairingUiState::kScanTimeoutMs) {
            drv.standby();
            pst.rx_listening = false;
            slots.set_paused(false);
            pst.phase = PairingPhase::Failed;
            pst.fail_reason = "NO MODULE FOUND (TIMEOUT)";
            pair_beep(buzzer_enabled, p, 900u, 70u);
            return true;
        }

        // 3. Send periodic 0x05 broadcast beacon on ch 78 (FF:FF:FF:FF:FF).
        const bool rx_expired =
            !pst.rx_listening || static_cast<int32_t>(now_ms - pst.rx_deadline_ms) >= 0;
        const bool due = (pst.beacon_count == 0u) ||
                         (rx_expired && (now_ms - pst.last_tx_ms) >= PairingUiState::kBeaconIntervalMs);
        if (due) {
            uint8_t tx_pkt[radio::kPacketSize]{};
            radio::build_pair_beacon_05(tx_pkt);
            const bool acked =
                drv.tx_packet(radio::kPairRfChannel, radio::kPairBroadcastAddr, tx_pkt);
            ++pst.beacon_count;
            pst.last_tx_ms = now_ms;
            // Listen in PRX on broadcast pairing channel after every beacon;
            // extend listen window to stock 1200 ms when module hardware-ACKed the beacon.
            drv.start_rx(radio::kPairRfChannel, radio::kPairBroadcastAddr);
            pst.rx_listening = true;
            pst.rx_deadline_ms = now_ms + (acked ? PairingUiState::kPairRxTimeoutMs
                                                 : PairingUiState::kBeaconIntervalMs);
            return true;
        }
        return false;
    }

    if (pst.phase == PairingPhase::Assigning) {
        if (!slots.rf_ok()) {
            slots.set_paused(false);
            pst.phase = PairingPhase::Failed;
            pst.fail_reason = "SI24R1 RADIO ERROR";
            pair_beep(buzzer_enabled, p, 900u, 70u);
            return true;
        }

        const auto& drv = slots.radio_driver();

        // 1. Poll for module's 0x06 Assignment ACK.
        if (pst.rx_listening) {
            uint8_t rx_pkt[radio::kPacketSize]{};
            if (drv.poll_rx(rx_pkt)) {
                radio::PairAck06 ack{};
                if (radio::parse_pair_ack_06(rx_pkt, ack)) {
                    drv.standby();
                    pst.rx_listening = false;
                    pst.assigned_type =
                        (ack.type != radio::ModuleType::Unknown) ? ack.type : radio::ModuleType::P905;

                    // Prevent duplicate UID in another slot if the module moved slots.
                    if (pst.duplicate_slot >= 0 &&
                        static_cast<uint8_t>(pst.duplicate_slot) != pst.selected_slot) {
                        const auto old_slot = static_cast<uint8_t>(pst.duplicate_slot);
                        slots.clear_slot_pairing(old_slot);
                        if (slots.stock_baseline(old_slot).paired) {
                            cfg.clear_pairing_override(old_slot);
                        } else {
                            cfg.reset_pairing_to_stock(old_slot);
                        }
                    }

                    // Apply new pairing to SlotManager (forces output OFF + re-syncs 0x09).
                    const uint16_t slot_color = slots.stock_baseline(pst.selected_slot).color_rgb565;
                    (void)slots.apply_pairing_override(pst.selected_slot, pst.target_addr,
                                                       pst.target_rf_ch, pst.found_uid,
                                                       pst.assigned_type, slot_color);

                    // Persist strictly to OpenMDP ping-pong flash (stock 0x0803C000 untouched!).
                    cfg.set_pairing_override(pst.selected_slot, pst.target_addr, pst.target_rf_ch,
                                             pst.found_uid, pst.assigned_type, slot_color);
                    pst.saved_to_flash = store.valid() && cfg.save(store);

                    // Resume SlotManager polling immediately so newly paired slot comes ONLINE.
                    slots.set_focused_slot(pst.selected_slot);
                    slots.set_paused(false);
                    pst.phase = PairingPhase::Done;
                    pst.phase_start_ms = now_ms;
                    pair_beep(buzzer_enabled, p, 3200u, 45u);
                    return true;
                }
                if (rx_pkt[0] == radio::kCmdPairBeacon) {
                    // Module is still emitting 0x05 pair requests; cut RX wait short to retry 0x06.
                    pst.rx_deadline_ms = now_ms;
                }
            }
        }

        const bool rx_expired =
            !pst.rx_listening || static_cast<int32_t>(now_ms - pst.rx_deadline_ms) >= 0;
        if (rx_expired) {
            if (pst.assign_attempts >= PairingUiState::kMaxAssignAttempts) {
                drv.standby();
                pst.rx_listening = false;
                slots.set_paused(false);
                pst.phase = PairingPhase::Failed;
                pst.fail_reason = "ASSIGN ACK TIMEOUT";
                pair_beep(buzzer_enabled, p, 900u, 70u);
                return true;
            }

            if (pst.assign_attempts == 0u ||
                (now_ms - pst.last_tx_ms) >= PairingUiState::kAssignIntervalMs) {
                uint8_t tx_pkt[radio::kPacketSize]{};
                if (!radio::build_pair_assign_06(tx_pkt, pst.target_addr, pst.target_rf_ch)) {
                    drv.standby();
                    pst.rx_listening = false;
                    slots.set_paused(false);
                    pst.phase = PairingPhase::Failed;
                    pst.fail_reason = "INVALID SLOT ADDR/CH";
                    pair_beep(buzzer_enabled, p, 900u, 70u);
                    return true;
                }
                const bool acked =
                    drv.tx_packet(radio::kPairRfChannel, radio::kPairBroadcastAddr, tx_pkt);
                ++pst.assign_attempts;
                pst.last_tx_ms = now_ms;
                drv.start_rx(radio::kPairRfChannel, radio::kPairBroadcastAddr);
                pst.rx_listening = true;
                pst.rx_deadline_ms = now_ms + (acked ? PairingUiState::kPairRxTimeoutMs
                                                     : PairingUiState::kAssignIntervalMs);
                return true;
            }
        }
        return false;
    }

    return false;
}

PairingNavAction pairing_ui_handle_input(PairingUiState& pst, const hal::Platform& p,
                                         const hal::InputEvents& ev, radio::SlotManager& slots,
                                         config::ConfigManager& cfg, hal::ConfigStore& store,
                                         bool buzzer_enabled, uint32_t now_ms,
                                         bool& dirty_out) noexcept {
    dirty_out = false;

    if (pst.phase == PairingPhase::Idle) {
        if (pst.swap_active) {
            // Cancel Swap mode on A or Long B
            if (ev.pressed(hal::Button::A) || ev.long_pressed(hal::Button::B)) {
                pst.swap_active = false;
                set_pair_toast(pst, "SWAP CANCELLED", false);
                pair_beep(buzzer_enabled, p, 1800u, 15u);
                dirty_out = true;
                return PairingNavAction::Stay;
            }

            // L-ENC or B: pick destination slot B
            int32_t nav = ev.enc_left_delta;
            if (ev.pressed(hal::Button::B)) {
                nav += 1;
            }
            if (nav != 0) {
                int32_t next = (static_cast<int32_t>(pst.selected_slot) + nav) %
                               static_cast<int32_t>(radio::kNumSlots);
                if (next < 0) {
                    next += static_cast<int32_t>(radio::kNumSlots);
                }
                pst.selected_slot = static_cast<uint8_t>(next);
                pair_beep(buzzer_enabled, p, 2300u, 12u);
                dirty_out = true;
            }

            // C: confirm software swap + persist to OpenMDP ping-pong flash
            if (ev.pressed(hal::Button::C)) {
                const uint8_t src = pst.swap_src_slot;
                const uint8_t dst = pst.selected_slot;
                if (src == dst) {
                    set_pair_toast(pst, "PICK DIFFERENT SLOT", true);
                    pair_beep(buzzer_enabled, p, 900u, 50u);
                    dirty_out = true;
                    return PairingNavAction::Stay;
                }
                const auto err = slots.swap_slots(src, dst, /*from_host=*/false);
                pst.swap_active = false;
                if (err == radio::ControlError::None) {
                    cfg.sync_swapped_slots(src, dst, slots);
                    const bool saved = store.valid() && cfg.save(store);
                    char msg[28]{};
                    // "SWAP CH3<->CH1 SAVED" (20 chars) or "SWAP CH3<->CH1 (RAM)"
                    const char* tail = saved ? " SAVED" : " (RAM)";
                    msg[0] = 'S'; msg[1] = 'W'; msg[2] = 'A'; msg[3] = 'P'; msg[4] = ' ';
                    msg[5] = 'C'; msg[6] = 'H'; msg[7] = static_cast<char>('1' + src);
                    msg[8] = '<'; msg[9] = '-'; msg[10] = '>';
                    msg[11] = 'C'; msg[12] = 'H'; msg[13] = static_cast<char>('1' + dst);
                    size_t pos = 14u;
                    for (size_t k = 0; tail[k] != '\0' && pos + 1u < sizeof(msg); ++k) {
                        msg[pos++] = tail[k];
                    }
                    set_pair_toast(pst, std::string_view(msg, pos), false);
                    sync_target_for_slot(pst, slots, /*sync_channel=*/true);
                    pair_beep(buzzer_enabled, p, 3000u, 30u);
                } else {
                    if (err == radio::ControlError::Tripped) {
                        set_pair_toast(pst, "CLEAR TRIP TO SWAP", true);
                    } else if (any_slot_live_or_pending_on(slots)) {
                        set_pair_toast(pst, "TURN ALL OFF TO SWAP", true);
                    } else {
                        set_pair_toast(pst, "SWAP REFUSED: BUSY", true);
                    }
                    pair_beep(buzzer_enabled, p, 900u, 60u);
                }
                dirty_out = true;
            }
            return PairingNavAction::Stay;
        }

        if (ev.pressed(hal::Button::A)) {
            pair_beep(buzzer_enabled, p, 2000u, 15u);
            dirty_out = true;
            return PairingNavAction::ExitTools;
        }

        // Long B: enter software Swap Slot mode (marks current selected_slot as source A)
        if (ev.long_pressed(hal::Button::B)) {
            bool busy = any_slot_live_or_pending_on(slots) || slots.paused();
            for (uint8_t i = 0; !busy && i < radio::kNumSlots; ++i) {
                const auto& si = slots.slot(i);
                if (si.force_off_latched || si.confirm_state == radio::ConfirmState::Pending ||
                    si.desired_dirty_mask != 0u) {
                    busy = true;
                }
            }
            if (busy) {
                set_pair_toast(pst,
                               any_slot_live_or_pending_on(slots) ? "TURN ALL OFF TO SWAP"
                                                                  : "WAIT FOR IDLE STATE",
                               true);
                pair_beep(buzzer_enabled, p, 900u, 60u);
            } else if (slots.slot(pst.selected_slot).is_tripped()) {
                set_pair_toast(pst, "CLEAR TRIP TO SWAP", true);
                pair_beep(buzzer_enabled, p, 900u, 60u);
            } else {
                pst.swap_active = true;
                pst.swap_src_slot = pst.selected_slot;
                pair_beep(buzzer_enabled, p, 2700u, 20u);
            }
            dirty_out = true;
            return PairingNavAction::Stay;
        }

        // L-ENC or B: select slot CH1..CH6
        int32_t nav = ev.enc_left_delta;
        if (ev.pressed(hal::Button::B)) {
            nav += 1;
        }
        if (nav != 0) {
            int32_t next = (static_cast<int32_t>(pst.selected_slot) + nav) %
                           static_cast<int32_t>(radio::kNumSlots);
            if (next < 0) {
                next += static_cast<int32_t>(radio::kNumSlots);
            }
            pst.selected_slot = static_cast<uint8_t>(next);
            sync_target_for_slot(pst, slots, /*sync_channel=*/true);
            pair_beep(buzzer_enabled, p, 2200u, 12u);
            dirty_out = true;
        }

        // R-ENC or E: adjust target RF channel 5..78; Long E resets to MCU default channel
        if (ev.long_pressed(hal::Button::E)) {
            pst.target_rf_ch = radio::derive_default_rf_ch(pst.uid_hash);
            set_pair_toast(pst, "DEFAULT RF CH", false);
            pair_beep(buzzer_enabled, p, 2600u, 18u);
            dirty_out = true;
        } else {
            int32_t ch_delta = ev.enc_right_delta;
            if (ev.pressed(hal::Button::E)) {
                ch_delta += 1;
            }
            if (ch_delta != 0) {
                adjust_rf_channel(pst, ch_delta);
                pair_beep(buzzer_enabled, p, 2800u, 8u);
                dirty_out = true;
            }
        }

        // Long C: apply RF channel override directly to selected paired slot (without scanning)
        if (ev.long_pressed(hal::Button::C)) {
            const auto& cur = slots.slot(pst.selected_slot);
            if (!cur.paired) {
                set_pair_toast(pst, "SLOT NOT PAIRED", true);
                pair_beep(buzzer_enabled, p, 900u, 50u);
            } else if (slot_is_live_or_pending_on(cur)) {
                set_pair_toast(pst, "TURN OFF CH FIRST", true);
                pair_beep(buzzer_enabled, p, 900u, 60u);
            } else if (cur.rf_ch == pst.target_rf_ch) {
                set_pair_toast(pst, "RF CH UNCHANGED", false);
                pair_beep(buzzer_enabled, p, 2200u, 15u);
            } else if (slots.set_slot_rf_channel(pst.selected_slot, pst.target_rf_ch)) {
                const auto& updated = slots.slot(pst.selected_slot);
                cfg.set_pairing_override(pst.selected_slot, updated.addr, updated.rf_ch,
                                         updated.uid, updated.type, updated.color_rgb565,
                                         updated.wire_slot);
                const bool ok = store.valid() && cfg.save(store);
                set_pair_toast(pst, ok ? "RF CH SAVED" : "RF CH SET (RAM)", false);
                pair_beep(buzzer_enabled, p, 2900u, 25u);
            }
            dirty_out = true;
            return PairingNavAction::Stay;
        }

        // Short C: start guided wireless pairing scan for selected slot
        if (ev.pressed(hal::Button::C)) {
            pairing_ui_start_scan(pst, p, slots, buzzer_enabled, now_ms);
            dirty_out = true;
            return PairingNavAction::Stay;
        }

        // Short D: toggle Clear (unpair in OpenMDP) vs Restore Stock baseline
        if (ev.pressed(hal::Button::D)) {
            if (slot_is_live_or_pending_on(slots.slot(pst.selected_slot))) {
                set_pair_toast(pst, "TURN OFF CH FIRST", true);
                pair_beep(buzzer_enabled, p, 900u, 60u);
                dirty_out = true;
                return PairingNavAction::Stay;
            }
            const auto pmode = cfg.pairing_mode(pst.selected_slot);
            if (pmode != config::PairingOverrideMode::InheritStock) {
                cfg.reset_pairing_to_stock(pst.selected_slot);
                slots.restore_stock_pairing(pst.selected_slot);
                const bool ok = !store.valid() || cfg.save(store);
                set_pair_toast(pst, ok ? "RESTORED STOCK" : "STOCK RESTORE ERR", !ok);
                pair_beep(buzzer_enabled, p, ok ? 2700u : 900u, ok ? 22u : 60u);
            } else if (slots.slot(pst.selected_slot).paired) {
                cfg.clear_pairing_override(pst.selected_slot);
                slots.clear_slot_pairing(pst.selected_slot);
                const bool ok = !store.valid() || cfg.save(store);
                set_pair_toast(pst, ok ? "SLOT UNPAIRED" : "SAVE ERR", !ok);
                pair_beep(buzzer_enabled, p, ok ? 1800u : 900u, ok ? 25u : 60u);
            } else {
                set_pair_toast(pst, "SLOT EMPTY", false);
                pair_beep(buzzer_enabled, p, 1400u, 20u);
            }
            sync_target_for_slot(pst, slots, /*sync_channel=*/true);
            dirty_out = true;
        }

        return PairingNavAction::Stay;
    }

    if (pst.phase == PairingPhase::Scanning) {
        if (ev.pressed(hal::Button::A)) {
            pairing_ui_abort(pst, slots);
            set_pair_toast(pst, "SCAN CANCELLED", false);
            pair_beep(buzzer_enabled, p, 1800u, 18u);
            dirty_out = true;
            return PairingNavAction::Stay;
        }
        if (ev.enc_right_delta != 0) {
            adjust_rf_channel(pst, ev.enc_right_delta);
            pair_beep(buzzer_enabled, p, 2800u, 8u);
            dirty_out = true;
        }
        return PairingNavAction::Stay;
    }

    if (pst.phase == PairingPhase::Confirm) {
        if (ev.pressed(hal::Button::A)) {
            pairing_ui_abort(pst, slots);
            set_pair_toast(pst, "PAIR CANCELLED", false);
            pair_beep(buzzer_enabled, p, 1800u, 18u);
            dirty_out = true;
            return PairingNavAction::Stay;
        }

        // L-ENC or B: change target slot before assigning
        int32_t nav = ev.enc_left_delta;
        if (ev.pressed(hal::Button::B)) {
            nav += 1;
        }
        if (nav != 0) {
            int32_t next = (static_cast<int32_t>(pst.selected_slot) + nav) %
                           static_cast<int32_t>(radio::kNumSlots);
            if (next < 0) {
                next += static_cast<int32_t>(radio::kNumSlots);
            }
            pst.selected_slot = static_cast<uint8_t>(next);
            sync_target_for_slot(pst, slots, /*sync_channel=*/false);
            pair_beep(buzzer_enabled, p, 2300u, 12u);
            dirty_out = true;
        }

        // R-ENC or E: adjust target RF channel before assigning
        int32_t ch_delta = ev.enc_right_delta;
        if (ev.pressed(hal::Button::E)) {
            ch_delta += 1;
        }
        if (ch_delta != 0) {
            adjust_rf_channel(pst, ch_delta);
            pair_beep(buzzer_enabled, p, 2800u, 8u);
            dirty_out = true;
        }

        // C: confirm & transmit 0x06 address assignment
        if (ev.pressed(hal::Button::C)) {
            begin_assign(pst, p, slots, buzzer_enabled, now_ms);
            dirty_out = true;
        }
        return PairingNavAction::Stay;
    }

    if (pst.phase == PairingPhase::Assigning) {
        if (ev.pressed(hal::Button::A)) {
            pairing_ui_abort(pst, slots);
            set_pair_toast(pst, "ASSIGN CANCELLED", false);
            pair_beep(buzzer_enabled, p, 1800u, 18u);
            dirty_out = true;
        }
        return PairingNavAction::Stay;
    }

    if (pst.phase == PairingPhase::Done) {
        if (ev.pressed(hal::Button::C)) {
            pair_beep(buzzer_enabled, p, 2800u, 20u);
            dirty_out = true;
            return PairingNavAction::OpenFocus;
        }
        if (ev.pressed(hal::Button::A) || ev.pressed(hal::Button::B)) {
            pst.phase = PairingPhase::Idle;
            sync_target_for_slot(pst, slots, /*sync_channel=*/true);
            pair_beep(buzzer_enabled, p, 2200u, 15u);
            dirty_out = true;
        }
        return PairingNavAction::Stay;
    }

    // PairingPhase::Failed
    if (ev.pressed(hal::Button::C)) {
        pairing_ui_start_scan(pst, p, slots, buzzer_enabled, now_ms);
        dirty_out = true;
    } else if (ev.pressed(hal::Button::A)) {
        pst.phase = PairingPhase::Idle;
        sync_target_for_slot(pst, slots, /*sync_channel=*/true);
        pair_beep(buzzer_enabled, p, 2000u, 15u);
        dirty_out = true;
    }
    return PairingNavAction::Stay;
}

void pairing_ui_draw_strip(Canvas& canvas, const PairingUiState& pst,
                           const radio::SlotState* slots, const config::ConfigManager* cfg,
                           uint32_t now_ms) noexcept {
    draw_subheader(canvas, pst, cfg);

    switch (pst.phase) {
        case PairingPhase::Idle:
            draw_idle_body(canvas, pst, slots, cfg);
            break;
        case PairingPhase::Scanning:
            draw_scanning_body(canvas, pst, now_ms);
            break;
        case PairingPhase::Confirm:
            draw_confirm_body(canvas, pst, slots);
            break;
        case PairingPhase::Assigning:
            draw_assigning_body(canvas, pst);
            break;
        case PairingPhase::Done:
            draw_done_body(canvas, pst, slots);
            break;
        case PairingPhase::Failed:
            draw_failed_body(canvas, pst);
            break;
    }
}

void pairing_ui_draw_bottom_bar(Canvas& canvas, const PairingUiState& pst,
                                const radio::SlotState* slots,
                                const config::ConfigManager* cfg) noexcept {
    if (canvas.strip_y() + canvas.strip_height() <= kBottomBarY) {
        return;
    }
    canvas.hline(0, kBottomBarY, hal::kScreenW, kTopBarLine);
    canvas.fill_rect(0, static_cast<int16_t>(kBottomBarY + 1), hal::kScreenW,
                     static_cast<int16_t>(hal::kScreenH - kBottomBarY - 1), kSoftkeyBg);

    const int16_t py = static_cast<int16_t>(kBottomBarY + 11);
    const int16_t ph = 12;

    if (pst.phase == PairingPhase::Idle) {
        if (pst.swap_active) {
            const bool can_swap = (pst.selected_slot != pst.swap_src_slot);
            canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                                    "L-ENC/B:PICK DEST  C:SWAP & SAVE  A:CANCEL", kWarnAmber, 1);
            draw_softkey_pill(canvas, 3,   py, 60,  ph, "A:CANCEL", kKeyKillBg, kWhite);
            draw_softkey_pill(canvas, 66,  py, 58,  ph, "B:DEST+", kKeyPillBg, kTextMain);
            draw_softkey_pill(canvas, 127, py, 78,  ph, "C:SWAP!",
                              can_swap ? kKeyApplyBg : kKeyPillBg,
                              can_swap ? kWhite : kTextMuted);
            draw_softkey_pill(canvas, 208, py, 109, ph, "HOLD D:ALL OFF", kKeyPillBg, kTextDim);
            return;
        }

        const auto pmode = cfg ? cfg->pairing_mode(pst.selected_slot)
                               : config::PairingOverrideMode::InheritStock;
        const bool is_paired =
            slots && pst.selected_slot < radio::kNumSlots && slots[pst.selected_slot].paired;

        std::string_view d_lbl = "D:---";
        uint16_t d_bg = kKeyPillBg;
        if (pmode != config::PairingOverrideMode::InheritStock) {
            d_lbl = "D:STOCK";
            d_bg = kKeyEditBg;
        } else if (is_paired) {
            d_lbl = "D:UNPAIR";
            d_bg = kKeyKillBg;
        }

        canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                                "L-ENC:SLOT  HOLD B:SWAP  C:PAIR  HOLD D:ALL OFF", kTextDim, 1);
        draw_softkey_pill(canvas, 3,   py, 54, ph, "A:BACK", kKeyPillBg, kWhite);
        draw_softkey_pill(canvas, 60,  py, 56, ph, "B:SLOT+", kKeyPillBg, kTextMain);
        draw_softkey_pill(canvas, 119, py, 64, ph, "C:PAIR", kKeyApplyBg, kWhite);
        draw_softkey_pill(canvas, 186, py, 68, ph, d_lbl, d_bg, kWhite);
        draw_softkey_pill(canvas, 257, py, 60, ph, "E:RF CH+", kKeyPillBg, kBrandAccent);
        return;
    }

    if (pst.phase == PairingPhase::Scanning) {
        canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                                "WAITING FOR MODULE ON CH78  |  HOLD D:ALL OFF", kSyncTeal, 1);
        draw_softkey_pill(canvas, 3,   py, 74, ph, "A:CANCEL", kKeyKillBg, kWhite);
        draw_softkey_pill(canvas, 243, py, 74, ph, "HOLD D:OFF", kKeyPillBg, kTextDim);
        return;
    }

    if (pst.phase == PairingPhase::Confirm) {
        canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                                "L-ENC:SLOT  R-ENC:CH  C:CONFIRM  A:CANCEL", kOkGreen, 1);
        draw_softkey_pill(canvas, 3,   py, 60, ph, "A:CANCEL", kKeyKillBg, kWhite);
        draw_softkey_pill(canvas, 66,  py, 54, ph, "B:SLOT+", kKeyPillBg, kTextMain);
        draw_softkey_pill(canvas, 123, py, 74, ph, "C:CONFIRM", kKeyApplyBg, kWhite);
        draw_softkey_pill(canvas, 200, py, 56, ph, "D:---", kKeyPillBg, kTextMuted);
        draw_softkey_pill(canvas, 259, py, 58, ph, "E:RF CH+", kKeyPillBg, kBrandAccent);
        return;
    }

    if (pst.phase == PairingPhase::Assigning) {
        canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                                "TRANSMITTING 0x06 ASSIGNMENT...  A:CANCEL", kBrandAccent, 1);
        draw_softkey_pill(canvas, 3, py, 74, ph, "A:CANCEL", kKeyKillBg, kWhite);
        return;
    }

    if (pst.phase == PairingPhase::Done) {
        canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                                "C:OPEN SLOT FOCUS  B:PAIR ANOTHER  A:SLOTS", kOkGreen, 1);
        draw_softkey_pill(canvas, 3,   py, 58, ph, "A:SLOTS", kKeyPillBg, kWhite);
        draw_softkey_pill(canvas, 64,  py, 68, ph, "B:MORE", kKeyPillBg, kTextMain);
        draw_softkey_pill(canvas, 135, py, 86, ph, "C:OPEN CH", kKeyActiveBg, kWhite);
        draw_softkey_pill(canvas, 224, py, 93, ph, "HOLD D:ALL OFF", kKeyKillBg, kWhite);
        return;
    }

    // Failed
    canvas.draw_text_center(hal::kScreenW / 2, static_cast<int16_t>(kBottomBarY + 2),
                            "C:RETRY SCAN  A:BACK TO SLOTS  HOLD D:ALL OFF", kWarnAmber, 1);
    draw_softkey_pill(canvas, 3,   py, 64, ph, "A:SLOTS", kKeyPillBg, kWhite);
    draw_softkey_pill(canvas, 124, py, 72, ph, "C:RETRY", kKeyActiveBg, kWhite);
    draw_softkey_pill(canvas, 232, py, 85, ph, "HOLD D:OFF", kKeyKillBg, kWhite);
}

}  // namespace ui
