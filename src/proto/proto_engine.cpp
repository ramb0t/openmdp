// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room, zero-heap, zero-float dual SCPI + NDJSON protocol engine.
// Never uses malloc/new, float/double, strtod, sscanf, snprintf, RTTI, exceptions,
// or std::string_view::substr().

#include "proto/proto_engine.hpp"

#include <cstring>
#include <limits>

#include "app/sequence.hpp"
#include "proto/fixed_parse.hpp"

namespace proto {

namespace {

// Safe zero-exception string_view slicing (never calls std::string_view::substr).
[[nodiscard]] constexpr std::string_view sv_take(std::string_view sv, size_t n) noexcept {
    return (n >= sv.size()) ? sv : std::string_view(sv.data(), n);
}

[[nodiscard]] constexpr std::string_view sv_drop(std::string_view sv, size_t n) noexcept {
    if (n >= sv.size()) {
        return {};
    }
    sv.remove_prefix(n);
    return sv;
}

[[nodiscard]] constexpr std::string_view sv_slice(std::string_view sv, size_t start,
                                                  size_t end) noexcept {
    if (start >= sv.size() || start >= end) {
        return {};
    }
    if (end > sv.size()) {
        end = sv.size();
    }
    return std::string_view(sv.data() + start, end - start);
}

[[nodiscard]] constexpr bool slot_is_online(const radio::SlotState& s) noexcept {
    return s.paired &&
           (s.link == radio::LinkStatus::Online || s.link == radio::LinkStatus::Stale);
}

void put_json_escaped(BufWriter& w, const char* s) noexcept {
    if (!s) {
        return;
    }
    for (size_t i = 0; s[i] != '\0'; ++i) {
        const char c = s[i];
        if (c == '"' || c == '\\') {
            w.put_char('\\');
            w.put_char(c);
        } else if (static_cast<unsigned char>(c) >= 0x20u &&
                   static_cast<unsigned char>(c) <= 0x7Eu) {
            w.put_char(c);
        }
    }
}

[[nodiscard]] constexpr const char* default_preset_name(uint8_t slot) noexcept {
    switch (slot) {
        case 0u: return "PRESET1";
        case 1u: return "PRESET2";
        case 2u: return "PRESET3";
        case 3u: return "PRESET4";
        default: return "PRESET";
    }
}

// --- Minimal zero-heap top-level JSON object scanner ---

enum class JsonValKind : uint8_t {
    String = 0,
    Number = 1,
    Bool = 2,
    Null = 3,
    Other = 4,
};

struct JsonVal {
    JsonValKind kind = JsonValKind::Other;
    std::string_view raw{};
};

class JsonScanner {
public:
    explicit JsonScanner(std::string_view line) noexcept : obj_(trim_ws(line)) {
        valid_ = validate_structure();
    }

    [[nodiscard]] bool valid() const noexcept { return valid_; }

    [[nodiscard]] bool find(std::string_view key, JsonVal& out) const noexcept {
        if (!valid_) {
            return false;
        }
        size_t pos = 1u;  // skip '{'
        const size_t end = obj_.size() - 1u;  // index of '}'
        while (pos < end) {
            skip_ws(pos, end);
            if (pos >= end) {
                break;
            }
            std::string_view k{};
            if (!read_string(pos, end, k)) {
                return false;
            }
            skip_ws(pos, end);
            if (pos >= end || obj_[pos] != ':') {
                return false;
            }
            ++pos;
            skip_ws(pos, end);
            JsonVal v{};
            if (!read_value(pos, end, v)) {
                return false;
            }
            if (k == key) {
                out = v;
                return true;
            }
            skip_ws(pos, end);
            if (pos < end && obj_[pos] == ',') {
                ++pos;
            } else {
                break;
            }
        }
        return false;
    }

    [[nodiscard]] bool has(std::string_view key) const noexcept {
        JsonVal dummy{};
        return find(key, dummy);
    }

    [[nodiscard]] bool get_string(std::string_view key, std::string_view& out) const noexcept {
        JsonVal v{};
        if (!find(key, v) || v.kind != JsonValKind::String) {
            return false;
        }
        out = v.raw;
        return true;
    }

    [[nodiscard]] bool get_u32(std::string_view key, uint32_t& out) const noexcept {
        JsonVal v{};
        if (!find(key, v) || v.kind != JsonValKind::Number) {
            return false;
        }
        return parse_u32(v.raw, out);
    }

    [[nodiscard]] bool get_i32(std::string_view key, int32_t& out) const noexcept {
        JsonVal v{};
        if (!find(key, v) || v.kind != JsonValKind::Number) {
            return false;
        }
        return parse_i32(v.raw, out);
    }

    [[nodiscard]] bool get_bool(std::string_view key, bool& out) const noexcept {
        JsonVal v{};
        if (!find(key, v) || v.kind != JsonValKind::Bool) {
            return false;
        }
        if (v.raw == "true") {
            out = true;
            return true;
        }
        if (v.raw == "false") {
            out = false;
            return true;
        }
        return false;
    }

    [[nodiscard]] bool all_keys_in(const std::string_view* allowed,
                                   size_t count) const noexcept {
        if (!valid_) {
            return false;
        }
        size_t pos = 1u;
        const size_t end = obj_.size() - 1u;
        while (pos < end) {
            skip_ws(pos, end);
            if (pos >= end) {
                break;
            }
            std::string_view k{};
            if (!read_string(pos, end, k)) {
                return false;
            }
            bool ok = false;
            for (size_t i = 0; i < count; ++i) {
                if (k == allowed[i]) {
                    ok = true;
                    break;
                }
            }
            if (!ok) {
                return false;
            }
            skip_ws(pos, end);
            if (pos >= end || obj_[pos] != ':') {
                return false;
            }
            ++pos;
            skip_ws(pos, end);
            JsonVal v{};
            if (!read_value(pos, end, v)) {
                return false;
            }
            skip_ws(pos, end);
            if (pos < end && obj_[pos] == ',') {
                ++pos;
            } else {
                break;
            }
        }
        return true;
    }

    template <size_t N>
    [[nodiscard]] bool all_keys_in(const std::string_view (&allowed)[N]) const noexcept {
        return all_keys_in(allowed, N);
    }

private:
    void skip_ws(size_t& pos, size_t end) const noexcept {
        while (pos < end && is_ascii_space(obj_[pos])) {
            ++pos;
        }
    }

    [[nodiscard]] bool read_string(size_t& pos, size_t end,
                                   std::string_view& out) const noexcept {
        if (pos >= end || obj_[pos] != '"') {
            return false;
        }
        ++pos;
        const size_t start = pos;
        while (pos < end) {
            const char c = obj_[pos];
            if (c == '\\') {
                pos += 2u;
                if (pos > end) {
                    return false;
                }
                continue;
            }
            if (c == '"') {
                out = sv_slice(obj_, start, pos);
                ++pos;
                return true;
            }
            ++pos;
        }
        return false;
    }

    [[nodiscard]] bool read_value(size_t& pos, size_t end, JsonVal& out) const noexcept {
        if (pos >= end) {
            return false;
        }
        const char c = obj_[pos];
        if (c == '"') {
            std::string_view s{};
            if (!read_string(pos, end, s)) {
                return false;
            }
            out.kind = JsonValKind::String;
            out.raw = s;
            return true;
        }
        if (c == '{' || c == '[') {
            const size_t start = pos;
            char stack[16]{};
            size_t sp = 0u;
            bool in_str = false;
            while (pos < end) {
                const char ch = obj_[pos++];
                if (in_str) {
                    if (ch == '\\' && pos < end) {
                        ++pos;
                    } else if (ch == '"') {
                        in_str = false;
                    }
                    continue;
                }
                if (ch == '"') {
                    in_str = true;
                } else if (ch == '{' || ch == '[') {
                    if (sp >= sizeof(stack)) {
                        return false;
                    }
                    stack[sp++] = (ch == '{') ? '}' : ']';
                } else if (ch == '}' || ch == ']') {
                    if (sp == 0u || stack[sp - 1u] != ch) {
                        return false;
                    }
                    --sp;
                    if (sp == 0u) {
                        out.kind = JsonValKind::Other;
                        out.raw = sv_slice(obj_, start, pos);
                        return true;
                    }
                }
            }
            return false;
        }

        // Unquoted token: number, true, false, null.
        const size_t start = pos;
        while (pos < end && obj_[pos] != ',' && obj_[pos] != '}' && !is_ascii_space(obj_[pos])) {
            ++pos;
        }
        if (pos == start) {
            return false;
        }
        const std::string_view tok = sv_slice(obj_, start, pos);
        if (tok == "true" || tok == "false") {
            out.kind = JsonValKind::Bool;
            out.raw = tok;
            return true;
        }
        if (tok == "null") {
            out.kind = JsonValKind::Null;
            out.raw = tok;
            return true;
        }
        // Validate strict RFC 8259 JSON number grammar (no leading '+').
        size_t i = 0;
        if (tok[i] == '-') {
            ++i;
            if (i >= tok.size()) {
                return false;
            }
        }
        if (tok[i] == '0') {
            ++i;
        } else if (is_ascii_digit(tok[i])) {
            while (i < tok.size() && is_ascii_digit(tok[i])) {
                ++i;
            }
        } else {
            return false;
        }
        if (i < tok.size() && tok[i] == '.') {
            ++i;
            if (i >= tok.size() || !is_ascii_digit(tok[i])) {
                return false;
            }
            while (i < tok.size() && is_ascii_digit(tok[i])) {
                ++i;
            }
        }
        if (i < tok.size() && (tok[i] == 'e' || tok[i] == 'E')) {
            ++i;
            if (i < tok.size() && (tok[i] == '+' || tok[i] == '-')) {
                ++i;
            }
            if (i >= tok.size() || !is_ascii_digit(tok[i])) {
                return false;
            }
            while (i < tok.size() && is_ascii_digit(tok[i])) {
                ++i;
            }
        }
        if (i != tok.size()) {
            return false;
        }
        out.kind = JsonValKind::Number;
        out.raw = tok;
        return true;
    }

    [[nodiscard]] bool validate_structure() const noexcept {
        if (obj_.size() < 2u || obj_.front() != '{' || obj_.back() != '}') {
            return false;
        }
        size_t pos = 1u;
        const size_t end = obj_.size() - 1u;
        skip_ws(pos, end);
        if (pos == end) {
            return true;  // Empty object "{}"
        }
        constexpr size_t kMaxTopKeys = 16u;
        std::string_view seen_keys[kMaxTopKeys]{};
        size_t seen_count = 0u;
        while (pos < end) {
            skip_ws(pos, end);
            std::string_view k{};
            if (!read_string(pos, end, k)) {
                return false;
            }
            // Reject escaped keys and duplicate top-level keys (prevents proxy/firmware mismatch).
            for (char kc : k) {
                if (kc == '\\') {
                    return false;
                }
            }
            for (size_t i = 0; i < seen_count; ++i) {
                if (seen_keys[i] == k) {
                    return false;
                }
            }
            if (seen_count >= kMaxTopKeys) {
                return false;
            }
            seen_keys[seen_count++] = k;

            skip_ws(pos, end);
            if (pos >= end || obj_[pos] != ':') {
                return false;
            }
            ++pos;
            skip_ws(pos, end);
            JsonVal v{};
            if (!read_value(pos, end, v)) {
                return false;
            }
            skip_ws(pos, end);
            if (pos == end) {
                return true;
            }
            if (obj_[pos] != ',') {
                return false;
            }
            ++pos;
            skip_ws(pos, end);
            if (pos == end) {
                return false;  // Trailing comma
            }
        }
        return false;
    }

    std::string_view obj_{};
    bool valid_ = false;
};

// --- SCPI parsing helpers ---

[[nodiscard]] bool scpi_tok(std::string_view tok, std::string_view short_form,
                            std::string_view long_form) noexcept {
    return iequals(tok, short_form) || iequals(tok, long_form);
}

[[nodiscard]] bool parse_load_mode_str(std::string_view s, radio::LoadMode& out) noexcept {
    s = trim_ws(s);
    if (iequals(s, "CC") || iequals(s, "CURR") || iequals(s, "CURRENT")) {
        out = radio::LoadMode::CC;
        return true;
    }
    if (iequals(s, "CV") || iequals(s, "VOLT") || iequals(s, "VOLTAGE")) {
        out = radio::LoadMode::CV;
        return true;
    }
    if (iequals(s, "CR") || iequals(s, "RES") || iequals(s, "RESISTANCE")) {
        out = radio::LoadMode::CR;
        return true;
    }
    if (iequals(s, "CP") || iequals(s, "POW") || iequals(s, "POWER")) {
        out = radio::LoadMode::CP;
        return true;
    }
    return false;
}

[[nodiscard]] const char* scpi_func_name(radio::LoadMode m) noexcept {
    switch (m) {
        case radio::LoadMode::CC: return "CURR";
        case radio::LoadMode::CV: return "VOLT";
        case radio::LoadMode::CR: return "RES";
        case radio::LoadMode::CP: return "POW";
        default:                  return "CURR";
    }
}

[[nodiscard]] bool parse_scpi_bool(std::string_view s, bool& out) noexcept {
    s = trim_ws(s);
    if (iequals(s, "ON") || s == "1") {
        out = true;
        return true;
    }
    if (iequals(s, "OFF") || s == "0") {
        out = false;
        return true;
    }
    return false;
}

// Parse optional "(@<1..6>)" single-channel token.
[[nodiscard]] bool parse_at_channel(std::string_view tok, uint8_t& ch_out) noexcept {
    tok = trim_ws(tok);
    if (tok.size() < 4u || tok[0] != '(' || tok[1] != '@' || tok.back() != ')') {
        return false;
    }
    std::string_view inner = sv_slice(tok, 2u, tok.size() - 1u);
    uint32_t ch = 0;
    if (!parse_u32(inner, ch) || ch < 1u || ch > radio::kNumSlots) {
        return false;
    }
    ch_out = static_cast<uint8_t>(ch);
    return true;
}

// Parse SCPI channel list "(@1,2)" or "(@1:3)" into a 6-bit slot mask (rejects duplicates / reversed ranges).
[[nodiscard]] bool parse_at_channel_list(std::string_view tok, uint8_t& mask_out) noexcept {
    tok = trim_ws(tok);
    if (tok.size() < 4u || tok[0] != '(' || tok[1] != '@' || tok.back() != ')') {
        return false;
    }
    std::string_view rem = trim_ws(sv_slice(tok, 2u, tok.size() - 1u));
    if (rem.empty()) {
        return false;
    }
    uint8_t mask = 0u;
    while (!rem.empty()) {
        const size_t comma = rem.find(',');
        std::string_view item{};
        if (comma == std::string_view::npos) {
            item = trim_ws(rem);
            rem = {};
        } else {
            item = trim_ws(sv_take(rem, comma));
            rem = trim_ws(sv_drop(rem, comma + 1u));
            if (rem.empty()) {
                return false;  // Trailing comma
            }
        }
        if (item.empty()) {
            return false;
        }
        const size_t colon = item.find(':');
        if (colon == std::string_view::npos) {
            uint32_t ch = 0u;
            if (!parse_u32(item, ch) || ch < 1u || ch > radio::kNumSlots) {
                return false;
            }
            const uint8_t bit = static_cast<uint8_t>(1u << (ch - 1u));
            if ((mask & bit) != 0u) {
                return false;  // Duplicate channel
            }
            mask |= bit;
        } else {
            const std::string_view a_sv = trim_ws(sv_take(item, colon));
            const std::string_view b_sv = trim_ws(sv_drop(item, colon + 1u));
            uint32_t a = 0u;
            uint32_t b = 0u;
            if (!parse_u32(a_sv, a) || !parse_u32(b_sv, b) ||
                a < 1u || b > radio::kNumSlots || a > b) {
                return false;
            }
            for (uint32_t ch = a; ch <= b; ++ch) {
                const uint8_t bit = static_cast<uint8_t>(1u << (ch - 1u));
                if ((mask & bit) != 0u) {
                    return false;  // Overlapping range / duplicate
                }
                mask |= bit;
            }
        }
    }
    if (mask == 0u) {
        return false;
    }
    mask_out = mask;
    return true;
}

// Split a comma-separated SCPI argument string into value + optional "(@list)" suffix.
// Handles multi-channel lists such as "OFF,(@1,2)" by locating the first comma before "(@".
[[nodiscard]] bool split_arg_and_opt_ch_mask(std::string_view arg, uint8_t default_ch,
                                             std::string_view& val_out,
                                             uint8_t& mask_out) noexcept {
    arg = trim_ws(arg);
    mask_out = static_cast<uint8_t>(1u << (default_ch - 1u));
    const size_t comma = arg.find(',');
    if (comma == std::string_view::npos) {
        val_out = arg;
        return true;
    }
    val_out = trim_ws(sv_take(arg, comma));
    const std::string_view rest = trim_ws(sv_drop(arg, comma + 1u));
    return parse_at_channel_list(rest, mask_out);
}

// For query commands like "MEAS:VOLT? (@2)" where optional arg may specify a channel.
[[nodiscard]] bool parse_query_opt_ch(std::string_view arg, uint8_t default_ch,
                                      uint8_t& ch_out) noexcept {
    arg = trim_ws(arg);
    if (arg.empty()) {
        ch_out = default_ch;
        return true;
    }
    return parse_at_channel(arg, ch_out);
}

[[nodiscard]] bool parse_opt_ch_mask(std::string_view arg, uint8_t default_ch,
                                     uint8_t& mask_out) noexcept {
    arg = trim_ws(arg);
    if (arg.empty()) {
        mask_out = static_cast<uint8_t>(1u << (default_ch - 1u));
        return true;
    }
    return parse_at_channel_list(arg, mask_out);
}

[[nodiscard]] bool string_has_backslash(std::string_view s) noexcept {
    for (char c : s) {
        if (c == '\\') {
            return true;
        }
    }
    return false;
}

[[nodiscard]] uint16_t clamp_u32_for_limit_check(uint32_t v) noexcept {
    // No module rating exceeds 60000 mV or 10000 mA, so saturating >65535 to 65535 lets
    // SlotManager::request_set() check offline/locked/error first and then return Clamped.
    return (v > 65535u) ? 65535u : static_cast<uint16_t>(v);
}

}  // namespace

void ProtoEngine::init(hal::UsbSerial& usb, radio::SlotManager& slots,
                       uint32_t uid_hash) noexcept {
    usb_ = &usb;
    slots_ = &slots;
    cfg_ = nullptr;
    store_ = nullptr;
    log_ = nullptr;
    seq_ = nullptr;
    uid_hash_ = uid_hash;

    rx_len_ = 0;
    rx_overflow_ = false;
    rx_overflow_is_json_ = false;

    tx_head_ = 0;
    tx_len_ = 0;

    scpi_rem_head_ = 0;
    scpi_rem_len_ = 0;
    scpi_rem_safety_ran_ = false;
    deferred_rx_head_ = 0;
    deferred_rx_len_ = 0;
    suppress_tx_reply_ = false;

    emit_kind_ = MultiEmitKind::None;
    emit_next_idx_ = 0;
    emit_ch_filter_ = 0;
    emit_now_ms_ = 0;
    emit_first_item_ = true;
    emit_footer_pending_ = false;

    dump_cursor_ = config::LogReadCursor{};
    dump_limit_ = 0;
    dump_emitted_ = 0;
    dump_last_seq_ = 0;
    dump_more_ = false;

    scpi_ch_ = 1u;
    esr_ = 0;
    ese_ = 0xFFu;
    sre_ = 0;
    opc_query_pending_ = false;
    opc_cmd_pending_ = false;
    wai_pending_ = false;
    opc_start_ms_ = 0;
    clear_scpi_err();
    was_connected_ = usb.is_connected();

    wdt_timeout_ms_ = 0;
    wdt_last_rx_ms_ = 0;
    wdt_tripped_ = false;

    stream_hz_ = 0;
    stream_last_ms_ = 0;

    rx_line_count_ = 0;
    tx_byte_count_ = 0;
}

void ProtoEngine::init(hal::UsbSerial& usb, radio::SlotManager& slots,
                       uint32_t uid_hash, config::ConfigManager& cfg,
                       hal::ConfigStore& store) noexcept {
    init(usb, slots, uid_hash);
    cfg_ = &cfg;
    store_ = &store;
}

void ProtoEngine::drain_slot_async_events() noexcept {
    if (!slots_) {
        return;
    }
    radio::SlotManager::AsyncEvent ev{};
    while (slots_->pop_async_event(ev)) {
        if (ev.trip != radio::TripReason::None) {
            esr_ |= 0x08u;  // Device-dependent error
            switch (ev.trip) {
                case radio::TripReason::Ovp:
                    push_scpi_err(-310, "Supervisory trip OVP");
                    break;
                case radio::TripReason::Ocp:
                    push_scpi_err(-310, "Supervisory trip OCP");
                    break;
                case radio::TripReason::Opp:
                    push_scpi_err(-310, "Supervisory trip OPP");
                    break;
                case radio::TripReason::Otp:
                    push_scpi_err(-310, "Supervisory trip OTP");
                    break;
                case radio::TripReason::Timer:
                    push_scpi_err(-310, "Supervisory trip TIMER");
                    break;
                case radio::TripReason::None:
                default:
                    push_scpi_err(-310, "Supervisory trip");
                    break;
            }
        } else if (ev.error != radio::ControlError::None) {
            if (ev.error == radio::ControlError::NotConfirmed) {
                esr_ |= 0x08u;
                push_scpi_err(-310, "Confirm timeout");
            } else {
                push_control_err_to_scpi(ev.error);
            }
        }
    }
}

void ProtoEngine::tick(uint32_t now_ms) noexcept {
    if (!usb_ || !slots_) {
        return;
    }

    // 0. Always drain asynchronous reconciler failures & supervisory trips into SYST:ERR? / *ESR?.
    drain_slot_async_events();

    // Clear stale partial RX line, deferred waits, and unsolicited stream on fresh USB connect edge.
    const bool connected = usb_->is_connected();
    if (connected && !was_connected_) {
        rx_len_ = 0;
        rx_overflow_ = false;
        rx_overflow_is_json_ = false;
        scpi_rem_head_ = 0;
        scpi_rem_len_ = 0;
        scpi_rem_safety_ran_ = false;
        deferred_rx_head_ = 0;
        deferred_rx_len_ = 0;
        opc_query_pending_ = false;
        opc_cmd_pending_ = false;
        wai_pending_ = false;
        stream_hz_ = 0;
    }
    was_connected_ = connected;

    // 1. Drain any pending TX chunk or multi-slot JSON emit first.
    if (tx_head_ < tx_len_ || emit_kind_ != MultiEmitKind::None) {
        advance_multi_emit();
    }

    // 1b. Complete deferred *OPC / *OPC? / *WAI once all pending RF confirmations settle
    // (or bounded 10 s safety guard expires).
    if (opc_cmd_pending_ || opc_query_pending_ || wai_pending_) {
        constexpr uint32_t kOpcSafetyTimeoutMs = 10000u;
        const bool still_pending = slots_->any_pending();
        const bool timed_out =
            still_pending &&
            (static_cast<uint32_t>(now_ms - opc_start_ms_) >= kOpcSafetyTimeoutMs);
        if (!still_pending || timed_out) {
            // Re-drain async events so any failure that caused settling is ALREADY in SYST:ERR?.
            drain_slot_async_events();
            if (timed_out) {
                // Safety (RECHECK #10): never answer *OPC? = 1 silently on 10 s guard expiry
                // while settings are still pending — surface Confirm timeout in SYST:ERR? / *ESR?!
                esr_ |= 0x08u;
                push_scpi_err(-310, "Confirm timeout");
            }
            if (opc_cmd_pending_) {
                esr_ |= 0x01u;  // OPC bit
                opc_cmd_pending_ = false;
            }
            if (opc_query_pending_ && tx_head_ == tx_len_ && emit_kind_ == MultiEmitKind::None) {
                opc_query_pending_ = false;
                queue_tx_line("1");
            }
            if (wai_pending_) {
                wai_pending_ = false;
            }
        }
    }

    // 1c. Resume any deferred SCPI compound-line commands once TX is clear and not waiting on OPC/WAI.
    // Safety (RECHECK #7): if TX is stalled or *OPC?/*WAI is pending while scpi_rem_ holds a
    // trailing safety/OFF command (e.g. "STAT:JSON?;OUTP OFF"), execute the OFF immediately!
    if (scpi_rem_head_ < scpi_rem_len_) {
        if (tx_head_ == tx_len_ && emit_kind_ == MultiEmitKind::None &&
            !opc_query_pending_ && !wai_pending_) {
            process_scpi_pending(now_ms);
        } else if (!scpi_rem_safety_ran_) {
            execute_scpi_rem_urgent_safety(now_ms);
        }
    }

    // 1d. Drain queued non-urgent deferred RX lines once TX, compound SCPI, and *OPC?/*WAI are idle.
    while (deferred_rx_head_ < deferred_rx_len_ &&
           tx_head_ == tx_len_ && emit_kind_ == MultiEmitKind::None &&
           scpi_rem_head_ == scpi_rem_len_ && !opc_query_pending_ && !wai_pending_) {
        char line_copy[kRxLineBufSize];
        size_t line_len = 0;
        if (!pop_deferred_rx_line(line_copy, sizeof(line_copy), line_len)) {
            break;
        }
        handle_line(std::string_view(line_copy, line_len), now_ms);
    }

    // 2. ALWAYS drain incoming RX bytes so safety/OFF/watchdog-feed commands (OUTP OFF, OUTP:ALL OFF,
    // all_off, *RST, ABOR, ABOR:ALL, seq_stop, ping/wdog_ping/SYST:WDOG:FEED) execute IMMEDIATELY
    // even while TX is stalled (host not reading) OR *OPC?/*WAI is pending!
    {
        constexpr uint32_t kMaxBytesPerTick = 512u;
        uint32_t budget = kMaxBytesPerTick;
        uint8_t byte = 0;
        while (budget > 0u && usb_->read_byte(byte)) {
            --budget;
            const char c = static_cast<char>(byte);
            if (c == '\r') {
                continue;  // Handle both \r\n and \n cleanly
            }
            if (c == '\n') {
                const bool busy = (tx_head_ < tx_len_ || emit_kind_ != MultiEmitKind::None ||
                                   scpi_rem_head_ < scpi_rem_len_ ||
                                   deferred_rx_head_ < deferred_rx_len_ ||
                                   opc_query_pending_ || wai_pending_);
                if (rx_overflow_) {
                    const bool was_json = rx_overflow_is_json_;
                    rx_len_ = 0;
                    rx_overflow_ = false;
                    rx_overflow_is_json_ = false;
                    ++rx_line_count_;
                    if (was_json) {
                        if (tx_head_ == tx_len_ && emit_kind_ == MultiEmitKind::None) {
                            ndjson_send_err(false, 0, "LINE_TOO_LONG");
                        }
                    } else {
                        esr_ |= 0x08u;  // Device-dependent error
                        push_scpi_err(-363, "Input buffer overrun");
                    }
                } else {
                    const std::string_view line(rx_buf_, rx_len_);
                    rx_len_ = 0;
                    if (!busy) {
                        handle_line(line, now_ms);
                    } else if (is_urgent_safety_line(line)) {
                        handle_urgent_safety_line(line, now_ms);
                    } else {
                        enqueue_deferred_rx_line(line);
                    }
                }
                continue;
            }

            if (rx_overflow_) {
                continue;  // Discard remainder of oversized line until '\n'
            }

            if (rx_len_ < kRxLineBufSize) {
                rx_buf_[rx_len_++] = c;
            } else {
                rx_overflow_ = true;
                // Remember whether line started with '{' (ignoring leading spaces).
                size_t first = 0;
                while (first < rx_len_ && is_ascii_space(rx_buf_[first])) {
                    ++first;
                }
                rx_overflow_is_json_ = (first < rx_len_ && rx_buf_[first] == '{');
            }
        }
    }

    // 3. Periodic NDJSON status stream (if enabled and USB is connected & TX/SCPI idle).
    if (stream_hz_ > 0u && connected &&
        tx_head_ == tx_len_ && emit_kind_ == MultiEmitKind::None &&
        scpi_rem_head_ == scpi_rem_len_ && !opc_query_pending_) {
        const uint32_t period_ms = 1000u / static_cast<uint32_t>(stream_hz_);
        if (static_cast<uint32_t>(now_ms - stream_last_ms_) >= period_ms) {
            stream_last_ms_ = now_ms;
            begin_status_emit(/*is_event=*/true, /*has_id=*/false, 0, 0, now_ms);
        }
    }

    // 4. Host watchdog check (always runs even if TX is backpressured).
    if (wdt_timeout_ms_ > 0u && !wdt_tripped_) {
        if (static_cast<uint32_t>(now_ms - wdt_last_rx_ms_) > wdt_timeout_ms_) {
            wdt_tripped_ = true;
            if (seq_) {
                seq_->abort_host_started(seq::StopReason::Watchdog);
            }
            slots_->trigger_host_watchdog_off();
        }
    }
}

bool ProtoEngine::drain_tx() noexcept {
    if (!usb_) {
        tx_head_ = 0;
        tx_len_ = 0;
        return true;
    }
    while (tx_head_ < tx_len_) {
        const size_t want = tx_len_ - tx_head_;
        const size_t wrote = usb_->write(
            reinterpret_cast<const uint8_t*>(tx_buf_ + tx_head_), want);
        if (wrote == 0u) {
            return false;
        }
        tx_head_ += wrote;
        tx_byte_count_ += static_cast<uint32_t>(wrote);
    }
    tx_head_ = 0;
    tx_len_ = 0;
    return true;
}

void ProtoEngine::queue_tx(const char* data, size_t len) noexcept {
    if (suppress_tx_reply_ || !data || len == 0u) {
        return;
    }
    if (tx_len_ + len > kTxBufSize) {
        (void)drain_tx();
        if (tx_head_ > 0u) {
            const size_t rem = tx_len_ - tx_head_;
            std::memmove(tx_buf_, tx_buf_ + tx_head_, rem);
            tx_head_ = 0;
            tx_len_ = rem;
        }
    }
    if (tx_len_ + len <= kTxBufSize) {
        std::memcpy(tx_buf_ + tx_len_, data, len);
        tx_len_ += len;
        if (drain_tx() && usb_) {
            usb_->flush();
        }
    }
}

void ProtoEngine::queue_tx_line(std::string_view line) noexcept {
    if (suppress_tx_reply_) {
        return;
    }
    if (tx_len_ + line.size() + 1u > kTxBufSize) {
        (void)drain_tx();
        if (tx_head_ > 0u) {
            const size_t rem = tx_len_ - tx_head_;
            std::memmove(tx_buf_, tx_buf_ + tx_head_, rem);
            tx_head_ = 0;
            tx_len_ = rem;
        }
    }
    if (tx_len_ + line.size() + 1u <= kTxBufSize) {
        if (!line.empty()) {
            std::memcpy(tx_buf_ + tx_len_, line.data(), line.size());
            tx_len_ += line.size();
        }
        tx_buf_[tx_len_++] = '\n';
        if (drain_tx() && usb_) {
            usb_->flush();
        }
    }
}

void ProtoEngine::advance_multi_emit() noexcept {
    for (;;) {
        if (!drain_tx()) {
            return;
        }
        if (emit_kind_ == MultiEmitKind::None) {
            if (usb_) {
                usb_->flush();
            }
            return;
        }

        if (emit_kind_ == MultiEmitKind::StatusJson) {
            uint8_t next_slot = radio::kNumSlots;
            if (emit_ch_filter_ != 0u) {
                if (emit_next_idx_ == 0u) {
                    next_slot = static_cast<uint8_t>(emit_ch_filter_ - 1u);
                    emit_next_idx_ = radio::kNumSlots;
                }
            } else {
                while (emit_next_idx_ < radio::kNumSlots) {
                    const uint8_t cand = emit_next_idx_++;
                    if (slots_->slot(cand).paired) {
                        next_slot = cand;
                        break;
                    }
                }
            }

            if (next_slot < radio::kNumSlots) {
                format_slot_json(next_slot);
                emit_first_item_ = false;
                continue;
            }
            if (emit_footer_pending_) {
                tx_buf_[0] = ']';
                tx_buf_[1] = '}';
                tx_buf_[2] = '\n';
                tx_head_ = 0;
                tx_len_ = 3u;
                emit_footer_pending_ = false;
                emit_kind_ = MultiEmitKind::None;
                continue;
            }
            emit_kind_ = MultiEmitKind::None;
            return;
        }

        if (emit_kind_ == MultiEmitKind::InfoJson) {
            if (emit_next_idx_ < radio::kNumSlots) {
                const uint8_t idx = emit_next_idx_++;
                const radio::SlotState& s = slots_->slot(idx);
                BufWriter w{};
                w.reset(tx_buf_, kTxBufSize);
                if (!emit_first_item_) {
                    w.put_char(',');
                }
                w.put_sv("{\"ch\":");
                w.put_u32(static_cast<uint32_t>(idx) + 1u);
                w.put_sv(",\"paired\":");
                w.put_bool(s.paired);
                w.put_sv(",\"type\":\"");
                w.put_sv(radio::module_type_name(s.type));
                w.put_sv("\",\"online\":");
                w.put_bool(slot_is_online(s));
                w.put_char('}');
                tx_head_ = 0;
                tx_len_ = w.len;
                emit_first_item_ = false;
                continue;
            }
            if (emit_footer_pending_) {
                tx_buf_[0] = ']';
                tx_buf_[1] = '}';
                tx_buf_[2] = '\n';
                tx_head_ = 0;
                tx_len_ = 3u;
                emit_footer_pending_ = false;
                emit_kind_ = MultiEmitKind::None;
                continue;
            }
            emit_kind_ = MultiEmitKind::None;
            return;
        }

        if (emit_kind_ == MultiEmitKind::LogDumpJson) {
            if (log_ && dump_emitted_ < dump_limit_ && !dump_cursor_.done) {
                config::LogRecord rec{};
                const config::LogReadResult rr = log_->read_next(dump_cursor_, rec);
                if (rr == config::LogReadResult::Busy) {
                    return;  // Yield non-blockingly while flash erase/program or scan runs
                }
                if (rr == config::LogReadResult::Record) {
                    format_log_record_json(rec);
                    ++dump_emitted_;
                    dump_last_seq_ = rec.seq;
                    emit_first_item_ = false;
                    continue;
                }
                // Reached End
                dump_more_ = false;
            } else if (log_ && !dump_cursor_.done && emit_footer_pending_) {
                // Exact check whether at least one more matching record exists beyond limit.
                // Advance dump_cursor_ in-place so multi-tick Busy yields always make progress.
                config::LogRecord dummy{};
                const config::LogReadResult pr = log_->read_next(dump_cursor_, dummy);
                if (pr == config::LogReadResult::Busy) {
                    return;
                }
                dump_more_ = (pr == config::LogReadResult::Record);
                dump_cursor_.done = true;
            }

            if (emit_footer_pending_) {
                BufWriter w{};
                w.reset(tx_buf_, kTxBufSize);
                w.put_sv("],\"more\":");
                w.put_bool(dump_more_);
                w.put_sv(",\"next_seq\":");
                uint32_t next_seq = 0u;
                if (dump_emitted_ > 0u) {
                    next_seq = dump_last_seq_ + 1u;
                    if (next_seq == 0u || next_seq == 0xFFFFFFFFu) {
                        next_seq = 1u;
                    }
                }
                w.put_u32(next_seq);
                w.put_sv("}\n");
                tx_head_ = 0;
                tx_len_ = w.len;
                emit_footer_pending_ = false;
                emit_kind_ = MultiEmitKind::None;
                continue;
            }
            emit_kind_ = MultiEmitKind::None;
            return;
        }

        if (emit_kind_ == MultiEmitKind::SeqStatusJson && seq_) {
            uint8_t next_slot = radio::kNumSlots;
            while (emit_next_idx_ < radio::kNumSlots) {
                const uint8_t cand = emit_next_idx_++;
                if (slots_->slot(cand).paired) {
                    next_slot = cand;
                    break;
                }
            }
            if (next_slot < radio::kNumSlots) {
                format_seq_channel_json(next_slot, emit_now_ms_);
                emit_first_item_ = false;
                continue;
            }
            if (emit_footer_pending_) {
                tx_buf_[0] = ']';
                tx_buf_[1] = '}';
                tx_buf_[2] = '\n';
                tx_head_ = 0;
                tx_len_ = 3u;
                emit_footer_pending_ = false;
                emit_kind_ = MultiEmitKind::None;
                continue;
            }
            emit_kind_ = MultiEmitKind::None;
            return;
        }

        if (emit_kind_ == MultiEmitKind::SeqStepsJson && seq_) {
            const uint8_t slot = static_cast<uint8_t>(emit_ch_filter_ - 1u);
            const seq::ChannelSequence& cs = seq_->channel(slot);
            if (emit_next_idx_ < cs.step_count) {
                const uint8_t idx = emit_next_idx_++;
                const seq::Step& st = cs.steps[idx];
                BufWriter w{};
                w.reset(tx_buf_, kTxBufSize);
                if (!emit_first_item_) {
                    w.put_char(',');
                }
                w.put_sv("{\"idx\":");
                w.put_u32(idx);
                w.put_sv(",\"v_mv\":");
                w.put_u32(st.v_mv);
                w.put_sv(",\"i_ma\":");
                w.put_u32(st.i_ma);
                w.put_sv(",\"dwell_ms\":");
                w.put_u32(st.dwell_ms);
                w.put_sv(",\"on\":");
                w.put_bool(st.output_on != 0u);
                w.put_char('}');
                tx_head_ = 0;
                tx_len_ = w.len;
                emit_first_item_ = false;
                continue;
            }
            if (emit_footer_pending_) {
                tx_buf_[0] = ']';
                tx_buf_[1] = '}';
                tx_buf_[2] = '\n';
                tx_head_ = 0;
                tx_len_ = 3u;
                emit_footer_pending_ = false;
                emit_kind_ = MultiEmitKind::None;
                continue;
            }
            emit_kind_ = MultiEmitKind::None;
            return;
        }
    }
}

void ProtoEngine::begin_status_emit(bool is_event, bool has_id, int32_t id,
                                    uint8_t ch_filter, uint32_t now_ms) noexcept {
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    if (is_event) {
        w.put_sv("{\"event\":\"status\",\"ms\":");
        w.put_u32(now_ms);
        w.put_sv(",\"remote_locked\":");
        w.put_bool(slots_->remote_locked());
        w.put_sv(",\"slots\":[");
    } else {
        w.put_char('{');
        if (has_id) {
            w.put_sv("\"id\":");
            w.put_i32(id);
            w.put_char(',');
        }
        w.put_sv("\"ok\":true,\"remote_locked\":");
        w.put_bool(slots_->remote_locked());
        w.put_sv(",\"slots\":[");
    }
    tx_head_ = 0;
    tx_len_ = w.len;

    emit_kind_ = MultiEmitKind::StatusJson;
    emit_next_idx_ = 0;
    emit_ch_filter_ = ch_filter;
    emit_first_item_ = true;
    emit_footer_pending_ = true;

    advance_multi_emit();
}

void ProtoEngine::begin_info_emit(bool has_id, int32_t id) noexcept {
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"fw\":\"");
    w.put_sv(kFwVersion);
    w.put_sv("\",\"uid\":\"");
    w.put_hex32_upper(uid_hash_);
    w.put_sv("\",\"rf_ok\":");
    w.put_bool(slots_->rf_ok());
    w.put_sv(",\"remote_locked\":");
    w.put_bool(slots_->remote_locked());
    w.put_sv(",\"capabilities\":[\"scpi\",\"ndjson\",\"limits\",\"cal_trim\",\"watchdog\",\"stream\",\"presets\",\"groups\",\"config\",\"sequence\",\"supervisory_trips\",\"slot_swap\"");
    if (log_ && log_->available()) {
        w.put_sv(",\"flash_log\"");
    }
    w.put_sv("],\"slots\":[");
    tx_head_ = 0;
    tx_len_ = w.len;

    emit_kind_ = MultiEmitKind::InfoJson;
    emit_next_idx_ = 0;
    emit_ch_filter_ = 0;
    emit_first_item_ = true;
    emit_footer_pending_ = true;

    advance_multi_emit();
}

void ProtoEngine::format_slot_json(uint8_t idx) noexcept {
    const radio::SlotState& s = slots_->slot(idx);
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    if (!emit_first_item_) {
        w.put_char(',');
    }
    w.put_sv("{\"ch\":");
    w.put_u32(static_cast<uint32_t>(idx) + 1u);
    w.put_sv(",\"name\":\"");
    put_json_escaped(w, s.name);
    w.put_sv("\",\"type\":\"");
    w.put_sv(radio::module_type_name(s.type));
    w.put_sv("\",\"online\":");
    w.put_bool(slot_is_online(s));
    w.put_sv(",\"trimmed\":");
    w.put_bool(s.has_cal_trim());
    w.put_sv(",\"link_ack\":");
    w.put_u32(s.ack_percent());
    w.put_sv(",\"v_mv\":");
    w.put_u32(s.out_mv);
    w.put_sv(",\"i_ma\":");
    w.put_u32(s.out_ma);
    w.put_sv(",\"p_mw\":");
    w.put_u32(s.out_mw());
    w.put_sv(",\"in_mv\":");
    w.put_u32(s.in_mv);
    w.put_sv(",\"temp_dc\":");
    w.put_u32(s.temp_dc);
    w.put_sv(",\"mode\":\"");
    w.put_sv(radio::operating_mode_name(s.mode));
    w.put_sv("\",\"on\":");
    w.put_bool(s.output_on);
    w.put_sv(",\"locked\":");
    w.put_bool(s.locked);
    w.put_sv(",\"err\":");
    w.put_u32(s.error_flags);
    w.put_sv(",\"set_mv\":");
    w.put_u32(s.set_mv);
    w.put_sv(",\"set_ma\":");
    w.put_u32(s.set_ma);
    w.put_sv(",\"set_r_mohm\":");
    w.put_u32(s.set_r_mohm);
    w.put_sv(",\"set_p_mw\":");
    w.put_u32(s.set_p_mw);
    w.put_sv(",\"confirm\":\"");
    w.put_sv(radio::confirm_state_name(s.confirm_state));
    w.put_sv("\",\"lim_mv\":");
    w.put_u32(s.eff_max_mv());
    w.put_sv(",\"lim_ma\":");
    w.put_u32(s.eff_max_ma());
    w.put_sv(",\"lim_mw\":");
    w.put_u32(s.eff_max_mw());
    w.put_sv(",\"wh_mwh\":");
    w.put_u64(s.energy_mwh_x1000 / 1000ull);
    w.put_sv(",\"ah_mah\":");
    w.put_u64(s.charge_mah_x1000 / 1000ull);
    w.put_sv(",\"trip\":\"");
    w.put_sv(radio::trip_reason_name(s.trip_reason));
    w.put_sv("\",\"mismatch\":");
    w.put_bool(s.mismatch);
    if (seq_) {
        w.put_sv(",\"seq\":\"");
        w.put_sv(seq::state_name(seq_->channel(idx).state));
        w.put_char('"');
    }
    w.put_char('}');

    tx_head_ = 0;
    tx_len_ = w.len;
}

void ProtoEngine::begin_log_dump_emit(bool has_id, int32_t id, uint32_t since_seq,
                                      uint32_t limit, uint8_t ch_filter) noexcept {
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"records\":[");
    tx_head_ = 0;
    tx_len_ = w.len;

    emit_kind_ = MultiEmitKind::LogDumpJson;
    emit_next_idx_ = 0;
    emit_ch_filter_ = ch_filter;
    emit_first_item_ = true;
    emit_footer_pending_ = true;

    dump_limit_ = limit;
    dump_emitted_ = 0;
    dump_last_seq_ = 0;
    dump_more_ = false;
    if (log_) {
        log_->begin_read(dump_cursor_, since_seq, ch_filter);
    } else {
        dump_cursor_ = config::LogReadCursor{};
    }

    advance_multi_emit();
}

void ProtoEngine::format_log_record_json(const config::LogRecord& rec) noexcept {
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    if (!emit_first_item_) {
        w.put_char(',');
    }
    w.put_sv("{\"seq\":");
    w.put_u32(rec.seq);
    w.put_sv(",\"ms\":");
    w.put_u32(rec.uptime_ms);
    w.put_sv(",\"ch\":");
    w.put_u32(rec.ch);
    w.put_sv(",\"type\":\"");
    w.put_sv(radio::module_type_name(static_cast<radio::ModuleType>(rec.module_type)));
    w.put_sv("\",\"v_mv\":");
    w.put_u32(rec.out_mv);
    w.put_sv(",\"i_ma\":");
    w.put_u32(rec.out_ma);
    w.put_sv(",\"p_mw\":");
    w.put_u32(rec.out_mw);
    w.put_sv(",\"in_mv\":");
    w.put_u32(rec.in_mv);
    w.put_sv(",\"temp_dc\":");
    w.put_u32(rec.temp_dc);
    w.put_sv(",\"mode\":\"");
    w.put_sv(radio::operating_mode_name(static_cast<radio::OperatingMode>(rec.mode)));
    w.put_sv("\",\"on\":");
    w.put_bool((rec.flags & config::kLogFlagOutputOn) != 0u);
    w.put_sv(",\"flags\":");
    w.put_u32(rec.flags);
    w.put_char('}');

    tx_head_ = 0;
    tx_len_ = w.len;
}

void ProtoEngine::touch_watchdog(uint32_t now_ms) noexcept {
    wdt_last_rx_ms_ = now_ms;
    wdt_tripped_ = false;
}

bool ProtoEngine::is_urgent_safety_scpi_cmd(std::string_view cmd_line) const noexcept {
    cmd_line = trim_ws(cmd_line);
    if (cmd_line.empty()) {
        return false;
    }
    size_t sp = 0;
    while (sp < cmd_line.size() && !is_ascii_space(cmd_line[sp])) {
        ++sp;
    }
    std::string_view hdr = sv_take(cmd_line, sp);
    const std::string_view arg = trim_ws(sv_drop(cmd_line, sp));
    if (hdr.empty()) {
        return false;
    }
    if (hdr.front() == '*') {
        return iequals(hdr, "*RST");
    }
    if (!hdr.empty() && hdr.front() == ':') {
        hdr.remove_prefix(1u);
    }
    if (hdr.empty() || hdr.back() == '?' || hdr.back() == ':') {
        return false;  // Queries / malformed headers are never urgent safety commands.
    }
    std::string_view seg[4]{};
    uint8_t nseg = 0;
    std::string_view rem = hdr;
    while (!rem.empty()) {
        if (nseg >= 4u) {
            return false;
        }
        const size_t colon = rem.find(':');
        if (colon == std::string_view::npos) {
            seg[nseg++] = rem;
            rem = {};
        } else {
            if (colon == 0u) {
                return false;
            }
            seg[nseg++] = sv_take(rem, colon);
            rem = sv_drop(rem, colon + 1u);
        }
    }
    if (nseg == 0u) {
        return false;
    }
    if (nseg >= 2u && scpi_tok(seg[0], "SOUR", "SOURCE")) {
        for (uint8_t i = 0; i + 1u < nseg; ++i) {
            seg[i] = seg[i + 1u];
        }
        --nseg;
    }
    // ABOR / ABORT [(@list)] / ABOR:ALL
    if (scpi_tok(seg[0], "ABOR", "ABORT")) {
        return (nseg == 1u) || (nseg == 2u && iequals(seg[1], "ALL"));
    }
    // SYST:WDOG:FEED / SYST:COMM:PING
    if (scpi_tok(seg[0], "SYST", "SYSTEM") && nseg == 3u) {
        if ((scpi_tok(seg[1], "WDOG", "WATCHDOG") && iequals(seg[2], "FEED")) ||
            (scpi_tok(seg[1], "COMM", "COMMUNICATE") && iequals(seg[2], "PING"))) {
            return true;
        }
    }
    // OUTP / OUTPUT / OUTP:STAT / OUTP:ALL / OUTP:STAT:ALL / OUTP:SYNC with OFF / 0
    if (scpi_tok(seg[0], "OUTP", "OUTPUT")) {
        if ((nseg == 2u && (iequals(seg[1], "ALL") || iequals(seg[1], "SYNC"))) ||
            (nseg == 3u && scpi_tok(seg[1], "STAT", "STATE") && iequals(seg[2], "ALL"))) {
            bool on = true;
            return parse_scpi_bool(arg, on) && !on;
        }
        if (nseg == 1u || (nseg == 2u && scpi_tok(seg[1], "STAT", "STATE"))) {
            // Check leading boolean token before optional ',' or whitespace '(@...)'
            size_t end_tok = 0;
            while (end_tok < arg.size() && arg[end_tok] != ',' && !is_ascii_space(arg[end_tok])) {
                ++end_tok;
            }
            bool on = true;
            return parse_scpi_bool(sv_take(arg, end_tok), on) && !on;
        }
    }
    return false;
}

bool ProtoEngine::is_urgent_safety_line(std::string_view line) const noexcept {
    line = trim_ws(line);
    if (line.empty()) {
        return false;
    }
    if (line.front() == '{') {
        const JsonScanner js(line);
        if (!js.valid()) {
            return false;
        }
        std::string_view cmd{};
        if (!js.get_string("cmd", cmd)) {
            return false;
        }
        if (cmd == "all_off" || cmd == "ping" || cmd == "wdog_ping" ||
            cmd == "seq_stop" || cmd == "seq_pause") {
            return true;
        }
        if (cmd == "set" || cmd == "group_set") {
            bool on = true;
            return js.get_bool("on", on) && !on;
        }
        return false;
    }
    // Scan semicolon-separated SCPI compound commands for any urgent safety command.
    std::string_view rem = line;
    while (!rem.empty()) {
        size_t semi = std::string_view::npos;
        bool in_quote = false;
        for (size_t i = 0; i < rem.size(); ++i) {
            if (rem[i] == '"') {
                in_quote = !in_quote;
            } else if (!in_quote && rem[i] == ';') {
                semi = i;
                break;
            }
        }
        const std::string_view part =
            (semi == std::string_view::npos) ? rem : sv_take(rem, semi);
        if (is_urgent_safety_scpi_cmd(part)) {
            return true;
        }
        if (semi == std::string_view::npos) {
            break;
        }
        rem = sv_drop(rem, semi + 1u);
    }
    return false;
}

void ProtoEngine::handle_urgent_safety_line(std::string_view line, uint32_t now_ms) noexcept {
    line = trim_ws(line);
    if (line.empty()) {
        return;
    }
    ++rx_line_count_;
    const bool tx_busy = (tx_head_ < tx_len_ || emit_kind_ != MultiEmitKind::None);
    if (line.front() == '{') {
        const bool prev_suppress = suppress_tx_reply_;
        if (tx_busy) {
            suppress_tx_reply_ = true;
        }
        handle_ndjson(line, now_ms);
        suppress_tx_reply_ = prev_suppress;
        return;
    }
    // Execute every urgent safety SCPI segment immediately without clobbering scpi_rem_buf_ or tx_buf_.
    std::string_view rem = line;
    while (!rem.empty()) {
        size_t semi = std::string_view::npos;
        bool in_quote = false;
        for (size_t i = 0; i < rem.size(); ++i) {
            if (rem[i] == '"') {
                in_quote = !in_quote;
            } else if (!in_quote && rem[i] == ';') {
                semi = i;
                break;
            }
        }
        const std::string_view part =
            (semi == std::string_view::npos) ? rem : sv_take(rem, semi);
        if (is_urgent_safety_scpi_cmd(part)) {
            const bool prev_suppress = suppress_tx_reply_;
            if (tx_busy) {
                suppress_tx_reply_ = true;
            }
            handle_scpi_single(part, now_ms);
            suppress_tx_reply_ = prev_suppress;
        }
        if (semi == std::string_view::npos) {
            break;
        }
        rem = sv_drop(rem, semi + 1u);
    }
}

void ProtoEngine::execute_scpi_rem_urgent_safety(uint32_t now_ms) noexcept {
    scpi_rem_safety_ran_ = true;
    if (scpi_rem_head_ >= scpi_rem_len_) {
        return;
    }
    const bool tx_busy = (tx_head_ < tx_len_ || emit_kind_ != MultiEmitKind::None);
    std::string_view rem(scpi_rem_buf_ + scpi_rem_head_, scpi_rem_len_ - scpi_rem_head_);
    while (!rem.empty()) {
        size_t semi = std::string_view::npos;
        bool in_quote = false;
        for (size_t i = 0; i < rem.size(); ++i) {
            if (rem[i] == '"') {
                in_quote = !in_quote;
            } else if (!in_quote && rem[i] == ';') {
                semi = i;
                break;
            }
        }
        const std::string_view part =
            (semi == std::string_view::npos) ? rem : sv_take(rem, semi);
        if (is_urgent_safety_scpi_cmd(part)) {
            const bool prev_suppress = suppress_tx_reply_;
            if (tx_busy) {
                suppress_tx_reply_ = true;
            }
            handle_scpi_single(part, now_ms);
            suppress_tx_reply_ = prev_suppress;
        }
        if (semi == std::string_view::npos) {
            break;
        }
        rem = sv_drop(rem, semi + 1u);
    }
}

void ProtoEngine::enqueue_deferred_rx_line(std::string_view line) noexcept {
    line = trim_ws(line);
    if (line.empty()) {
        return;
    }
    if (deferred_rx_head_ > 0u) {
        const size_t rem = deferred_rx_len_ - deferred_rx_head_;
        if (rem > 0u) {
            std::memmove(deferred_rx_buf_, deferred_rx_buf_ + deferred_rx_head_, rem);
        }
        deferred_rx_head_ = 0;
        deferred_rx_len_ = rem;
    }
    if (deferred_rx_len_ + line.size() + 1u <= kDeferredRxBufSize) {
        std::memcpy(deferred_rx_buf_ + deferred_rx_len_, line.data(), line.size());
        deferred_rx_len_ += line.size();
        deferred_rx_buf_[deferred_rx_len_++] = '\n';
    } else {
        esr_ |= 0x08u;
        push_scpi_err(-363, "Input buffer overrun");
    }
}

bool ProtoEngine::pop_deferred_rx_line(char* dst, size_t dst_cap, size_t& len_out) noexcept {
    if (deferred_rx_head_ >= deferred_rx_len_) {
        deferred_rx_head_ = 0;
        deferred_rx_len_ = 0;
        return false;
    }
    size_t nl = deferred_rx_head_;
    while (nl < deferred_rx_len_ && deferred_rx_buf_[nl] != '\n') {
        ++nl;
    }
    const size_t line_len = nl - deferred_rx_head_;
    const size_t copy_len = (line_len <= dst_cap) ? line_len : dst_cap;
    if (copy_len > 0u) {
        std::memcpy(dst, deferred_rx_buf_ + deferred_rx_head_, copy_len);
    }
    len_out = copy_len;
    deferred_rx_head_ = (nl < deferred_rx_len_) ? (nl + 1u) : deferred_rx_len_;
    if (deferred_rx_head_ >= deferred_rx_len_) {
        deferred_rx_head_ = 0;
        deferred_rx_len_ = 0;
    }
    return true;
}

void ProtoEngine::handle_line(std::string_view line, uint32_t now_ms) noexcept {
    line = trim_ws(line);
    if (line.empty()) {
        return;
    }
    ++rx_line_count_;

    const char c0 = line.front();
    if (c0 == '{') {
        handle_ndjson(line, now_ms);
    } else if (c0 == '*' || c0 == ':' ||
               (c0 >= 'A' && c0 <= 'Z') || (c0 >= 'a' && c0 <= 'z')) {
        handle_scpi(line, now_ms);
    } else {
        esr_ |= 0x20u;  // Command error
        push_scpi_err(-102, "Syntax error");
    }
}

// ============================================================================
// NDJSON Handler
// ============================================================================

void ProtoEngine::ndjson_send_ok(bool has_id, int32_t id, bool with_queued) noexcept {
    if (suppress_tx_reply_) {
        return;
    }
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true");
    if (with_queued) {
        w.put_sv(",\"queued\":true");
    }
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_send_err(bool has_id, int32_t id, const char* err_code) noexcept {
    if (suppress_tx_reply_) {
        return;
    }
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":false,\"err\":\"");
    w.put_sv(err_code ? err_code : "ERR");
    w.put_sv("\"}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::handle_ndjson(std::string_view line, uint32_t now_ms) noexcept {
    const JsonScanner js(line);
    if (!js.valid()) {
        ndjson_send_err(false, 0, "INVALID_ARG");
        return;
    }

    bool has_id = false;
    int32_t id = 0;
    if (js.has("id")) {
        if (!js.get_i32("id", id)) {
            ndjson_send_err(false, 0, "INVALID_ARG");
            return;
        }
        has_id = true;
    }

    std::string_view cmd{};
    if (!js.get_string("cmd", cmd)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    static constexpr std::string_view kInfoKeys[] = {"cmd", "id"};
    static constexpr std::string_view kStatusKeys[] = {"cmd", "id", "ch"};
    static constexpr std::string_view kSimpleKeys[] = {"cmd", "id"};

    if (cmd == "info") {
        if (!js.all_keys_in(kInfoKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_info(has_id, id);
    } else if (cmd == "status") {
        if (!js.all_keys_in(kStatusKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        uint8_t ch_filter = 0;
        if (js.has("ch")) {
            uint32_t ch = 0;
            if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
                ndjson_send_err(has_id, id, "INVALID_ARG");
                return;
            }
            ch_filter = static_cast<uint8_t>(ch);
        }
        ndjson_cmd_status(has_id, id, ch_filter);
    } else if (cmd == "set") {
        ndjson_cmd_set(line, has_id, id, now_ms);
    } else if (cmd == "all_off") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        touch_watchdog(now_ms);
        if (seq_) {
            seq_->abort_all(seq::StopReason::AllOff);
        }
        slots_->request_all_off();
        ndjson_send_ok(has_id, id, false);
    } else if (cmd == "limits") {
        ndjson_cmd_limits(line, has_id, id, now_ms);
    } else if (cmd == "cal_trim") {
        ndjson_cmd_cal_trim(line, has_id, id, now_ms);
    } else if (cmd == "clear_trip") {
        ndjson_cmd_clear_trip(line, has_id, id, now_ms);
    } else if (cmd == "trip_limits") {
        ndjson_cmd_trip_limits(line, has_id, id, now_ms);
    } else if (cmd == "watchdog") {
        ndjson_cmd_watchdog(line, has_id, id, now_ms);
    } else if (cmd == "ping" || cmd == "wdog_ping") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        touch_watchdog(now_ms);
        ndjson_send_ok(has_id, id, false);
    } else if (cmd == "stream") {
        ndjson_cmd_stream(line, has_id, id, now_ms);
    } else if (cmd == "rename") {
        ndjson_cmd_rename(line, has_id, id, now_ms);
    } else if (cmd == "slot_swap") {
        ndjson_cmd_slot_swap(line, has_id, id, now_ms);
    } else if (cmd == "presets") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_presets(has_id, id, now_ms);
    } else if (cmd == "preset_save") {
        ndjson_cmd_preset_save(line, has_id, id, now_ms);
    } else if (cmd == "preset_load") {
        ndjson_cmd_preset_load(line, has_id, id, now_ms);
    } else if (cmd == "group") {
        ndjson_cmd_group(line, has_id, id, now_ms);
    } else if (cmd == "group_set") {
        ndjson_cmd_group_set(line, has_id, id, now_ms);
    } else if (cmd == "save") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_save(has_id, id, now_ms);
    } else if (cmd == "factory_reset_config") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_factory_reset(has_id, id, now_ms);
    } else if (cmd == "log_status") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_log_status(has_id, id, now_ms);
    } else if (cmd == "log_start") {
        ndjson_cmd_log_start(line, has_id, id, now_ms);
    } else if (cmd == "log_stop") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_log_stop(has_id, id, now_ms);
    } else if (cmd == "log_clear") {
        if (!js.all_keys_in(kSimpleKeys)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ndjson_cmd_log_clear(has_id, id, now_ms);
    } else if (cmd == "log_dump") {
        ndjson_cmd_log_dump(line, has_id, id, now_ms);
    } else if (cmd == "seq_clear") {
        ndjson_cmd_seq_clear(line, has_id, id, now_ms);
    } else if (cmd == "seq_step") {
        ndjson_cmd_seq_step(line, has_id, id, now_ms);
    } else if (cmd == "seq_config") {
        ndjson_cmd_seq_config(line, has_id, id, now_ms);
    } else if (cmd == "seq_start" || cmd == "seq_pause" ||
               cmd == "seq_resume" || cmd == "seq_stop") {
        ndjson_cmd_seq_ctrl(cmd, line, has_id, id, now_ms);
    } else if (cmd == "seq_status") {
        ndjson_cmd_seq_status(line, has_id, id, now_ms);
    } else if (cmd == "seq_steps") {
        ndjson_cmd_seq_steps(line, has_id, id, now_ms);
    } else {
        ndjson_send_err(has_id, id, "INVALID_ARG");
    }
}

void ProtoEngine::ndjson_cmd_info(bool has_id, int32_t id) noexcept {
    begin_info_emit(has_id, id);
}

void ProtoEngine::ndjson_cmd_status(bool has_id, int32_t id, uint8_t ch_filter) noexcept {
    begin_status_emit(/*is_event=*/false, has_id, id, ch_filter, 0u);
}

void ProtoEngine::ndjson_cmd_set(std::string_view line, bool has_id, int32_t id,
                                 uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {
        "cmd", "id", "ch", "v_mv", "i_ma", "r_mohm", "p_mw", "mode", "on",
    };
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    radio::SetRequest req{};
    if (js.has("v_mv")) {
        uint32_t v = 0;
        if (!js.get_u32("v_mv", v)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        req.has_v = true;
        req.v_mv = clamp_u32_for_limit_check(v);
    }
    if (js.has("i_ma")) {
        uint32_t i = 0;
        if (!js.get_u32("i_ma", i)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        req.has_i = true;
        req.i_ma = clamp_u32_for_limit_check(i);
    }
    if (js.has("r_mohm")) {
        uint32_t r = 0;
        if (!js.get_u32("r_mohm", r)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        req.has_r = true;
        req.r_mohm = r;
    }
    if (js.has("p_mw")) {
        uint32_t p = 0;
        if (!js.get_u32("p_mw", p)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        req.has_p = true;
        req.p_mw = p;
    }
    if (js.has("mode")) {
        std::string_view mstr{};
        radio::LoadMode lm = radio::LoadMode::CC;
        if (!js.get_string("mode", mstr) || !parse_load_mode_str(mstr, lm)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        req.has_mode = true;
        req.mode = lm;
    }
    if (js.has("on")) {
        bool on = false;
        if (!js.get_bool("on", on)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        req.has_on = true;
        req.on = on;
    }

    if (req.empty()) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    touch_watchdog(now_ms);
    if (seq_ && req.has_on && !req.on) {
        seq_->notify_manual_off(static_cast<uint8_t>(ch - 1u));
    }
    // Remote USB commands NEVER change UI focused_slot().
    const radio::ControlError err =
        slots_->request_set(static_cast<uint8_t>(ch - 1u), req, /*from_host=*/true);
    if (err == radio::ControlError::None) {
        ndjson_send_ok(has_id, id, /*with_queued=*/true);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_limits(std::string_view line, bool has_id, int32_t id,
                                    uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {
        "cmd", "id", "ch", "max_mv", "max_ma", "max_mw",
    };
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const uint8_t idx = static_cast<uint8_t>(ch - 1u);

    const bool has_mv = js.has("max_mv");
    const bool has_ma = js.has("max_ma");
    const bool has_mw = js.has("max_mw");
    if (!has_mv && !has_ma && !has_mw) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    uint16_t max_mv = 0;
    uint16_t max_ma = 0;
    uint32_t max_mw = 0;

    if (has_mv) {
        uint32_t v = 0;
        if (!js.get_u32("max_mv", v) || v > 65535u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        max_mv = static_cast<uint16_t>(v);
    }
    if (has_ma) {
        uint32_t i = 0;
        if (!js.get_u32("max_ma", i) || i > 65535u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        max_ma = static_cast<uint16_t>(i);
    }
    if (has_mw) {
        uint32_t p = 0;
        if (!js.get_u32("max_mw", p)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        max_mw = p;
    }

    touch_watchdog(now_ms);

    // Atomic pre-check before mutating any field (USB may ONLY tighten soft limits; never raise/clear).
    const radio::SlotState saved = slots_->slot(idx);
    radio::ControlError err = radio::ControlError::None;
    if (has_mv) {
        err = slots_->set_soft_limit_mv(idx, max_mv, /*from_host=*/true);
    }
    if (err == radio::ControlError::None && has_ma) {
        err = slots_->set_soft_limit_ma(idx, max_ma, /*from_host=*/true);
    }
    if (err == radio::ControlError::None && has_mw) {
        err = slots_->set_soft_limit_mw(idx, max_mw, /*from_host=*/true);
    }
    if (err != radio::ControlError::None) {
        // Roll back any partially applied fields on atomic refusal.
        (void)slots_->set_soft_limits(idx, saved.soft_max_mv, saved.soft_max_ma, saved.soft_max_mw,
                                      /*from_host=*/false);
        ndjson_send_err(has_id, id, radio::control_error_name(err));
        return;
    }
    ndjson_send_ok(has_id, id, false);
}

void ProtoEngine::ndjson_cmd_cal_trim(std::string_view line, bool has_id, int32_t id,
                                      uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {
        "cmd", "id", "ch", "v_off_mv", "v_gain_ppm", "i_off_ma", "i_gain_ppm",
    };
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const uint8_t idx = static_cast<uint8_t>(ch - 1u);

    const bool has_v_off = js.has("v_off_mv");
    const bool has_v_gain = js.has("v_gain_ppm");
    const bool has_i_off = js.has("i_off_ma");
    const bool has_i_gain = js.has("i_gain_ppm");
    if (!has_v_off && !has_v_gain && !has_i_off && !has_i_gain) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    radio::CalTrim trim = slots_->slot(idx).cal_trim;

    if (has_v_off) {
        int32_t v = 0;
        if (!js.get_i32("v_off_mv", v) ||
            v < -radio::kMaxCalTrimOffMv || v > radio::kMaxCalTrimOffMv) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        trim.v_off_mv = static_cast<int16_t>(v);
    }
    if (has_v_gain) {
        int32_t g = 0;
        if (!js.get_i32("v_gain_ppm", g) ||
            g < -radio::kMaxCalTrimPpm || g > radio::kMaxCalTrimPpm) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        trim.v_gain_ppm = g;
    }
    if (has_i_off) {
        int32_t v = 0;
        if (!js.get_i32("i_off_ma", v) ||
            v < -radio::kMaxCalTrimOffMa || v > radio::kMaxCalTrimOffMa) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        trim.i_off_ma = static_cast<int16_t>(v);
    }
    if (has_i_gain) {
        int32_t g = 0;
        if (!js.get_i32("i_gain_ppm", g) ||
            g < -radio::kMaxCalTrimPpm || g > radio::kMaxCalTrimPpm) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        trim.i_gain_ppm = g;
    }

    touch_watchdog(now_ms);
    const radio::ControlError err = slots_->set_cal_trim(idx, trim, /*from_host=*/true);
    if (err == radio::ControlError::None) {
        ndjson_send_ok(has_id, id, false);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_clear_trip(std::string_view line, bool has_id, int32_t id,
                                        uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch"};
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    touch_watchdog(now_ms);
    const radio::ControlError err =
        slots_->clear_trip(static_cast<uint8_t>(ch - 1u), /*from_host=*/true);
    if (err == radio::ControlError::None) {
        ndjson_send_ok(has_id, id, false);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_trip_limits(std::string_view line, bool has_id, int32_t id,
                                         uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch", "otp_dc", "timer_s"};
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const uint8_t idx = static_cast<uint8_t>(ch - 1u);
    const bool has_otp = js.has("otp_dc");
    const bool has_timer = js.has("timer_s");
    if (!has_otp && !has_timer) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint16_t otp_dc = slots_->slot(idx).eff_otp_dc();
    uint32_t timer_s = slots_->slot(idx).trip_timer_s;
    if (has_otp) {
        uint32_t v = 0;
        if (!js.get_u32("otp_dc", v) || v > 65535u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        otp_dc = static_cast<uint16_t>(v);
    }
    if (has_timer) {
        if (!js.get_u32("timer_s", timer_s)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
    }
    touch_watchdog(now_ms);
    const radio::ControlError err =
        slots_->set_trip_limits(idx, otp_dc, timer_s, /*from_host=*/true);
    if (err == radio::ControlError::None) {
        ndjson_send_ok(has_id, id, false);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_watchdog(std::string_view line, bool has_id, int32_t id,
                                      uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "timeout_ms"};
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t timeout_ms = 0;
    if (!js.get_u32("timeout_ms", timeout_ms)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    // Under remote lock, refuse disarming or loosening an already-armed watchdog.
    if (slots_->remote_locked() && wdt_timeout_ms_ > 0u &&
        (timeout_ms == 0u || timeout_ms > wdt_timeout_ms_)) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    wdt_timeout_ms_ = timeout_ms;
    wdt_last_rx_ms_ = now_ms;
    wdt_tripped_ = false;
    ndjson_send_ok(has_id, id, false);
}

void ProtoEngine::ndjson_cmd_stream(std::string_view line, bool has_id, int32_t id,
                                    uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "hz"};
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t hz = 0;
    if (!js.get_u32("hz", hz) || hz > kMaxStreamHz) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    stream_hz_ = static_cast<uint8_t>(hz);
    stream_last_ms_ = now_ms;
    ndjson_send_ok(has_id, id, false);
}

void ProtoEngine::ndjson_cmd_rename(std::string_view line, bool has_id, int32_t id,
                                    uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch", "name"};
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    uint32_t ch = 0;
    std::string_view name{};
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots ||
        !js.get_string("name", name) || string_has_backslash(name)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    touch_watchdog(now_ms);
    const uint8_t idx = static_cast<uint8_t>(ch - 1u);
    const radio::ControlError err = slots_->set_slot_name(idx, name);
    if (err == radio::ControlError::None) {
        if (cfg_) {
            config::copy_sanitized_name(cfg_->config_mut().slots[idx].name, name);
        }
        ndjson_send_ok(has_id, id, false);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_slot_swap(std::string_view line, bool has_id, int32_t id,
                                       uint32_t now_ms) noexcept {
    // Strictly swaps existing paired/empty slots ONLY — never accepts RF addresses or pairs hardware.
    // Does NOT auto-write flash; caller persists explicitly with {"cmd":"save"}.
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch_a", "ch_b"};
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch_a = 0u;
    uint32_t ch_b = 0u;
    if (!js.get_u32("ch_a", ch_a) || !js.get_u32("ch_b", ch_b) ||
        ch_a < 1u || ch_a > radio::kNumSlots ||
        ch_b < 1u || ch_b > radio::kNumSlots || ch_a == ch_b) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    if (seq_ && seq_->any_active()) {
        ndjson_send_err(has_id, id, "BUSY");
        return;
    }

    touch_watchdog(now_ms);
    const uint8_t a = static_cast<uint8_t>(ch_a - 1u);
    const uint8_t b = static_cast<uint8_t>(ch_b - 1u);
    const radio::ControlError err = slots_->swap_slots(a, b, /*from_host=*/true);
    if (err != radio::ControlError::None) {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
        return;
    }
    if (cfg_) {
        cfg_->sync_swapped_slots(a, b, *slots_);
    }
    ndjson_send_ok(has_id, id, false);
}

void ProtoEngine::ndjson_cmd_presets(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    if (!cfg_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    (void)now_ms;
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"presets\":[");
    for (uint8_t i = 0; i < config::kNumPresets; ++i) {
        if (i > 0u) {
            w.put_char(',');
        }
        const config::Preset* p = cfg_->preset(i);
        w.put_sv("{\"slot\":");
        w.put_u32(i);
        w.put_sv(",\"valid\":");
        w.put_bool(p && p->valid);
        w.put_sv(",\"name\":\"");
        if (p) {
            put_json_escaped(w, p->name);
        }
        w.put_sv("\"}");
    }
    w.put_sv("]}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_preset_save(std::string_view line, bool has_id, int32_t id,
                                         uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "slot", "name"};
    if (!cfg_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    uint32_t slot = 0;
    if (!js.get_u32("slot", slot) || slot >= config::kNumPresets) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    std::string_view name{};
    if (js.has("name")) {
        if (!js.get_string("name", name) || string_has_backslash(name)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
    } else {
        const config::Preset* cur = cfg_->preset(static_cast<uint8_t>(slot));
        name = (cur && cur->name[0] != '\0')
                   ? std::string_view(cur->name)
                   : std::string_view(default_preset_name(static_cast<uint8_t>(slot)));
    }
    touch_watchdog(now_ms);
    if (!cfg_->save_preset(static_cast<uint8_t>(slot), name, *slots_)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    ndjson_send_ok(has_id, id, false);
}

void ProtoEngine::ndjson_cmd_preset_load(std::string_view line, bool has_id, int32_t id,
                                         uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "slot"};
    if (!cfg_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    uint32_t slot = 0;
    if (!js.get_u32("slot", slot) || slot >= config::kNumPresets) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const config::Preset* p = cfg_->preset(static_cast<uint8_t>(slot));
    if (!p || !p->valid) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    touch_watchdog(now_ms);
    if (seq_) {
        seq_->abort_all(seq::StopReason::AllOff);
    }
    const radio::ControlError err = slots_->apply_preset(*p, /*from_host=*/true);
    if (err == radio::ControlError::None) {
        ndjson_send_ok(has_id, id, /*with_queued=*/true);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_group(std::string_view line, bool has_id, int32_t id,
                                   uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {
        "cmd", "id", "mask", "common_on", "track_v", "track_voltage",
    };
    if (!cfg_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const bool has_mask = js.has("mask");
    const bool has_common = js.has("common_on");
    const bool has_track_v = js.has("track_v");
    const bool has_track_voltage = js.has("track_voltage");

    const bool mutating = has_mask || has_common || has_track_v || has_track_voltage;
    if (mutating && slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }

    config::LinkGroup grp = cfg_->config().group;
    if (has_mask) {
        uint32_t m = 0;
        if (!js.get_u32("mask", m) || m > 63u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        grp.member_mask = static_cast<uint8_t>(m);
    }
    if (has_common) {
        bool b = false;
        if (!js.get_bool("common_on", b)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        grp.common_on = b;
    }
    if (has_track_v || has_track_voltage) {
        bool b = false;
        if (!(has_track_v ? js.get_bool("track_v", b) : js.get_bool("track_voltage", b))) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        grp.track_voltage = b;
    }

    touch_watchdog(now_ms);
    if (mutating) {
        cfg_->config_mut().group = grp;
    }

    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"mask\":");
    w.put_u32(grp.member_mask);
    w.put_sv(",\"common_on\":");
    w.put_bool(grp.common_on);
    w.put_sv(",\"track_v\":");
    w.put_bool(grp.track_voltage);
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_group_set(std::string_view line, bool has_id, int32_t id,
                                       uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "mask", "on", "v_mv"};
    if (!cfg_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint8_t mask = cfg_->config().group.member_mask;
    if (js.has("mask")) {
        uint32_t m = 0;
        if (!js.get_u32("mask", m) || m > 63u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        mask = static_cast<uint8_t>(m);
    }

    const bool has_on = js.has("on");
    const bool has_v = js.has("v_mv");
    if (mask == 0u || (!has_on && !has_v)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    bool on = false;
    if (has_on && !js.get_bool("on", on)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t v_mv = 0;
    if (has_v && !js.get_u32("v_mv", v_mv)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    touch_watchdog(now_ms);
    radio::ControlError err = radio::ControlError::None;
    if (has_on && !on) {
        if (seq_) {
            seq_->notify_manual_off_mask(mask);
        }
        err = slots_->set_group_output(mask, false, /*from_host=*/true);
        if (err == radio::ControlError::None && has_v) {
            err = slots_->set_tracked_voltage(mask, clamp_u32_for_limit_check(v_mv),
                                              /*from_host=*/true);
        }
    } else {
        if (has_v) {
            err = slots_->set_tracked_voltage(mask, clamp_u32_for_limit_check(v_mv),
                                              /*from_host=*/true);
        }
        if (err == radio::ControlError::None && has_on) {
            err = slots_->set_group_output(mask, true, /*from_host=*/true);
        }
    }

    if (err == radio::ControlError::None) {
        ndjson_send_ok(has_id, id, /*with_queued=*/true);
    } else {
        ndjson_send_err(has_id, id, radio::control_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_save(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    if (!cfg_ || !store_ || !store_->valid()) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    touch_watchdog(now_ms);
    cfg_->capture_from(*slots_);
    if (!cfg_->save(*store_)) {
        ndjson_send_err(has_id, id, "FLASH_ERR");
        return;
    }
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"seq\":");
    w.put_u32(cfg_->config().seq);
    w.put_sv(",\"page\":");
    w.put_u32(cfg_->active_page());
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_factory_reset(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    if (!cfg_ || !store_ || !store_->valid()) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    // Safety (REVIEW #3 / Defect #4): USB factory_reset_config MUST NEVER raise or clear
    // any active or persisted soft limit without on-device authorization!
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const auto& live = slots_->slot(s);
        const auto& stored = cfg_->config().slots[s];
        if (live.soft_max_mv != 0u || live.soft_max_ma != 0u || live.soft_max_mw != 0u ||
            stored.soft_max_mv != 0u || stored.soft_max_ma != 0u || stored.soft_max_mw != 0u) {
            ndjson_send_err(has_id, id, "READ_ONLY");
            return;
        }
    }
    // Safety (RECHECK #2): NEVER reset pairing/config while any output is live, any OFF latch
    // or confirmation is pending, pairing is paused, or any sequence is active (would orphan a live module!).
    if (slots_->any_output_on()) {
        ndjson_send_err(has_id, id, "OUTPUT_ON");
        return;
    }
    if (slots_->any_force_off_latched() || slots_->any_pending() || slots_->paused() ||
        (seq_ && seq_->any_active())) {
        ndjson_send_err(has_id, id, "BUSY");
        return;
    }
    (void)now_ms;
    if (!cfg_->factory_reset(*store_)) {
        ndjson_send_err(has_id, id, "FLASH_ERR");
        return;
    }
    cfg_->apply_to(*slots_);
    ndjson_send_ok(has_id, id, false);
}

void ProtoEngine::ndjson_cmd_log_status(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    if (!log_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    (void)now_ms;
    const config::TelemetryLogStats st = log_->stats();

    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"available\":");
    w.put_bool(st.available);
    w.put_sv(",\"safe\":");
    w.put_bool(st.safe);
    w.put_sv(",\"safety\":\"");
    w.put_sv(config::flash_safety_name(st.safety));
    w.put_sv("\",\"enabled\":");
    w.put_bool(st.enabled);
    w.put_sv(",\"busy\":");
    w.put_bool(st.busy);
    w.put_sv(",\"flash_id\":\"");
    w.put_hex32_upper(st.flash_id);
    w.put_sv("\",\"fat_end\":");
    w.put_u32(st.fat_end_bytes);
    w.put_sv(",\"region_base\":");
    w.put_u32(st.region_base);
    w.put_sv(",\"region_bytes\":");
    w.put_u32(st.region_bytes);
    w.put_sv(",\"interval_ms\":");
    w.put_u32(st.interval_ms);
    w.put_sv(",\"ch_mask\":");
    w.put_u32(st.ch_mask);
    w.put_sv(",\"records\":");
    w.put_u32(st.record_count);
    w.put_sv(",\"capacity\":");
    w.put_u32(st.capacity);
    w.put_sv(",\"seq_min\":");
    w.put_u32(st.seq_min);
    w.put_sv(",\"seq_max\":");
    w.put_u32(st.seq_max);
    w.put_sv(",\"dropped\":");
    w.put_u32(st.dropped_count);
    w.put_sv(",\"errors\":");
    w.put_u32(st.error_count);
    w.put_sv("}\n");

    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_log_start(std::string_view line, bool has_id, int32_t id,
                                       uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "interval_ms", "ch_mask"};
    if (!log_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }

    uint32_t interval_ms = log_->interval_ms();
    if (js.has("interval_ms")) {
        if (!js.get_u32("interval_ms", interval_ms) ||
            interval_ms < config::kLogMinIntervalMs ||
            interval_ms > config::kLogMaxIntervalMs) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
    }

    uint8_t ch_mask = log_->ch_mask();
    if (js.has("ch_mask")) {
        uint32_t m = 0;
        if (!js.get_u32("ch_mask", m) || m == 0u || m > 63u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ch_mask = static_cast<uint8_t>(m);
    }

    touch_watchdog(now_ms);
    if (!log_->safe_to_write()) {
        ndjson_send_err(has_id, id, config::flash_safety_name(log_->safety_status()));
        return;
    }
    if (log_->is_clearing()) {
        ndjson_send_err(has_id, id, "BUSY");
        return;
    }

    (void)log_->set_interval_ms(interval_ms);
    (void)log_->set_ch_mask(ch_mask);
    if (!log_->start(now_ms)) {
        ndjson_send_err(has_id, id, "FLASH_ERR");
        return;
    }

    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"enabled\":true,\"interval_ms\":");
    w.put_u32(log_->interval_ms());
    w.put_sv(",\"ch_mask\":");
    w.put_u32(log_->ch_mask());
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_log_stop(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    if (!log_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    touch_watchdog(now_ms);
    log_->stop();
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"enabled\":false}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_log_clear(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    if (!log_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    touch_watchdog(now_ms);
    if (!log_->safe_to_write()) {
        ndjson_send_err(has_id, id, config::flash_safety_name(log_->safety_status()));
        return;
    }
    if (!log_->begin_clear(now_ms)) {
        ndjson_send_err(has_id, id, "FLASH_ERR");
        return;
    }
    ndjson_send_ok(has_id, id, /*with_queued=*/true);
}

void ProtoEngine::ndjson_cmd_log_dump(std::string_view line, bool has_id, int32_t id,
                                      uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "since_seq", "limit", "ch"};
    if (!log_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    uint32_t since_seq = 0u;
    if (js.has("since_seq")) {
        if (!js.get_u32("since_seq", since_seq)) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
    }

    uint32_t limit = 64u;
    if (js.has("limit")) {
        if (!js.get_u32("limit", limit) || limit == 0u || limit > 1024u) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
    }

    uint8_t ch_filter = 0u;
    if (js.has("ch")) {
        uint32_t ch = 0u;
        if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        ch_filter = static_cast<uint8_t>(ch);
    }

    (void)now_ms;
    if (log_->is_clearing()) {
        ndjson_send_err(has_id, id, "BUSY");
        return;
    }
    begin_log_dump_emit(has_id, id, since_seq, limit, ch_filter);
}

// ============================================================================
// SCPI Error Queue
// ============================================================================

void ProtoEngine::push_scpi_err(int16_t code, const char* msg) noexcept {
    if (err_count_ >= kErrQueueCap) {
        // IEEE 488.2: replace newest entry with queue overflow (-350).
        const uint8_t last = static_cast<uint8_t>((err_head_ + err_count_ - 1u) % kErrQueueCap);
        err_q_[last] = ScpiError{-350, "Queue overflow"};
        return;
    }
    const uint8_t tail = static_cast<uint8_t>((err_head_ + err_count_) % kErrQueueCap);
    err_q_[tail] = ScpiError{code, msg ? msg : "Error"};
    ++err_count_;
}

ProtoEngine::ScpiError ProtoEngine::pop_scpi_err() noexcept {
    if (err_count_ == 0u) {
        return ScpiError{0, "No error"};
    }
    const ScpiError e = err_q_[err_head_];
    err_head_ = static_cast<uint8_t>((err_head_ + 1u) % kErrQueueCap);
    --err_count_;
    return e;
}

void ProtoEngine::clear_scpi_err() noexcept {
    err_head_ = 0;
    err_count_ = 0;
}

void ProtoEngine::push_control_err_to_scpi(radio::ControlError err) noexcept {
    if (err == radio::ControlError::None) {
        return;
    }
    esr_ |= 0x10u;  // Execution error
    switch (err) {
        case radio::ControlError::ReadOnly:
            push_scpi_err(-203, "Command protected");
            break;
        case radio::ControlError::NotPaired:
            push_scpi_err(-241, "Hardware missing");
            break;
        case radio::ControlError::Offline:
            push_scpi_err(-240, "Hardware offline");
            break;
        case radio::ControlError::Locked:
            push_scpi_err(-203, "Channel locked");
            break;
        case radio::ControlError::ModuleError:
            push_scpi_err(-310, "Module error");
            break;
        case radio::ControlError::Clamped:
            push_scpi_err(-222, "Limit exceeded");
            break;
        case radio::ControlError::OutOfRange:
            push_scpi_err(-222, "Data out of range");
            break;
        case radio::ControlError::Unsupported:
            push_scpi_err(-221, "Settings conflict");
            break;
        case radio::ControlError::NotConfirmed:
            push_scpi_err(-310, "Confirm timeout");
            break;
        case radio::ControlError::Tripped:
            push_scpi_err(-310, "Supervisory trip");
            break;
        case radio::ControlError::RemoteLocked:
            push_scpi_err(-203, "Remote locked");
            break;
        case radio::ControlError::Busy:
            push_scpi_err(-200, "Execution error; busy");
            break;
        case radio::ControlError::None:
        default:
            break;
    }
}

// ============================================================================
// SCPI Handler
// ============================================================================

void ProtoEngine::handle_scpi(std::string_view line, uint32_t now_ms) noexcept {
    // Buffer the SCPI line so multi-slot emits, TX backpressure, or deferred *WAI/*OPC?
    // resume cleanly on subsequent ticks without EVER dropping trailing commands (e.g. OUTP OFF)!
    const size_t copy_len = (line.size() <= kRxLineBufSize) ? line.size() : kRxLineBufSize;
    if (copy_len > 0u) {
        std::memcpy(scpi_rem_buf_, line.data(), copy_len);
    }
    scpi_rem_head_ = 0;
    scpi_rem_len_ = copy_len;
    scpi_rem_safety_ran_ = false;
    process_scpi_pending(now_ms);
}

void ProtoEngine::process_scpi_pending(uint32_t now_ms) noexcept {
    while (scpi_rem_head_ < scpi_rem_len_) {
        // Never overwrite pending TX bytes or run ahead of a multi-emit / *OPC? / *WAI wait.
        if (emit_kind_ != MultiEmitKind::None) {
            return;
        }
        if (tx_head_ < tx_len_ && !drain_tx()) {
            return;
        }
        if (opc_query_pending_ || wai_pending_) {
            return;
        }

        const std::string_view rem(scpi_rem_buf_ + scpi_rem_head_, scpi_rem_len_ - scpi_rem_head_);
        size_t semi = std::string_view::npos;
        bool in_quote = false;
        for (size_t i = 0; i < rem.size(); ++i) {
            if (rem[i] == '"') {
                in_quote = !in_quote;
            } else if (!in_quote && rem[i] == ';') {
                semi = i;
                break;
            }
        }

        std::string_view part{};
        if (semi == std::string_view::npos) {
            part = rem;
            scpi_rem_head_ = scpi_rem_len_;
        } else {
            part = sv_take(rem, semi);
            scpi_rem_head_ += semi + 1u;
        }

        part = trim_ws(part);
        if (!part.empty()) {
            handle_scpi_single(part, now_ms);
            // If this command started a multi-emit, stalled TX, or armed *OPC?/*WAI,
            // pause here and resume the remainder on the next tick once clear!
            if (emit_kind_ != MultiEmitKind::None || tx_head_ < tx_len_ ||
                opc_query_pending_ || wai_pending_) {
                return;
            }
        }
    }
    scpi_rem_head_ = 0;
    scpi_rem_len_ = 0;
}

void ProtoEngine::handle_scpi_single(std::string_view cmd_line, uint32_t now_ms) noexcept {
    cmd_line = trim_ws(cmd_line);
    if (cmd_line.empty()) {
        return;
    }

    // Split header and optional argument at first ASCII whitespace.
    size_t sp = 0;
    while (sp < cmd_line.size() && !is_ascii_space(cmd_line[sp])) {
        ++sp;
    }
    std::string_view hdr = sv_take(cmd_line, sp);
    const std::string_view arg = trim_ws(sv_drop(cmd_line, sp));

    // Helper to send a formatted single-line response via temporary stack buffer -> queue_tx.
    auto send_buf = [this](const BufWriter& w) noexcept {
        if (!w.overflow) {
            queue_tx(w.data, w.len);
        }
    };

    // --- IEEE 488.2 Common Commands ('*') ---
    if (hdr.front() == '*') {
        if (iequals(hdr, "*IDN?")) {
            char tmp[96];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_sv("OpenMDP,MDP-M01,");
            w.put_hex32_upper(uid_hash_);
            w.put_char(',');
            w.put_sv(kFwVersion);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (iequals(hdr, "*RST")) {
            touch_watchdog(now_ms);
            if (seq_) {
                seq_->abort_all(seq::StopReason::AllOff);
            }
            slots_->request_all_off();
            return;
        }
        if (iequals(hdr, "*CLS")) {
            clear_scpi_err();
            esr_ = 0;
            opc_cmd_pending_ = false;
            return;
        }
        if (iequals(hdr, "*OPC?")) {
            // IEEE 488.2 & spec.md: defer reply until all pending settings confirm or fail
            // (failures are drained into SYST:ERR? before emitting "1").
            if (!slots_->any_pending()) {
                drain_slot_async_events();
                queue_tx_line("1");
            } else {
                opc_query_pending_ = true;
                opc_start_ms_ = now_ms;
            }
            return;
        }
        if (iequals(hdr, "*OPC")) {
            if (!slots_->any_pending()) {
                drain_slot_async_events();
                esr_ |= 0x01u;
            } else {
                opc_cmd_pending_ = true;
                opc_start_ms_ = now_ms;
            }
            return;
        }
        if (iequals(hdr, "*ESE?")) {
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(ese_);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (iequals(hdr, "*ESE")) {
            uint32_t mask = 0;
            if (!parse_u32(arg, mask) || mask > 255u) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            ese_ = static_cast<uint8_t>(mask);
            return;
        }
        if (iequals(hdr, "*SRE?")) {
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(sre_);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (iequals(hdr, "*SRE")) {
            uint32_t mask = 0;
            if (!parse_u32(arg, mask) || mask > 255u) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            sre_ = static_cast<uint8_t>(mask & ~0x40u);  // Bit 6 is MSS/RQS (read-only)
            return;
        }
        if (iequals(hdr, "*ESR?")) {
            drain_slot_async_events();
            const uint8_t val = esr_;
            esr_ = 0;
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(val);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (iequals(hdr, "*STB?")) {
            drain_slot_async_events();
            uint8_t stb = 0;
            if (err_count_ > 0u) {
                stb |= 0x04u;  // EAV (Error Available)
            }
            if ((esr_ & ese_) != 0u) {
                stb |= 0x20u;  // ESB (Event Status Summary)
            }
            if (tx_head_ < tx_len_) {
                stb |= 0x10u;  // MAV (Message Available)
            }
            if ((stb & sre_) != 0u) {
                stb |= 0x40u;  // MSS (Master Summary Status)
            }
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(stb);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (iequals(hdr, "*WAI")) {
            if (slots_->any_pending()) {
                wai_pending_ = true;
                opc_start_ms_ = now_ms;
            }
            return;
        }
        if (iequals(hdr, "*SAV")) {
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            uint32_t slot = 0;
            if (!parse_u32(arg, slot) || slot >= config::kNumPresets) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            if (!cfg_) {
                esr_ |= 0x10u;
                push_scpi_err(-241, "Hardware missing");
                return;
            }
            touch_watchdog(now_ms);
            const config::Preset* cur = cfg_->preset(static_cast<uint8_t>(slot));
            const std::string_view pname =
                (cur && cur->name[0] != '\0')
                    ? std::string_view(cur->name)
                    : std::string_view(default_preset_name(static_cast<uint8_t>(slot)));
            if (!cfg_->save_preset(static_cast<uint8_t>(slot), pname, *slots_)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
            }
            return;
        }
        if (iequals(hdr, "*RCL")) {
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            uint32_t slot = 0;
            if (!parse_u32(arg, slot) || slot >= config::kNumPresets) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            if (!cfg_) {
                esr_ |= 0x10u;
                push_scpi_err(-241, "Hardware missing");
                return;
            }
            const config::Preset* p = cfg_->preset(static_cast<uint8_t>(slot));
            if (!p || !p->valid) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            if (seq_) {
                seq_->abort_all(seq::StopReason::AllOff);
            }
            push_control_err_to_scpi(slots_->apply_preset(*p, /*from_host=*/true));
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // Strip optional leading ':' (SCPI root specifier).
    if (!hdr.empty() && hdr.front() == ':') {
        hdr.remove_prefix(1u);
    }

    bool is_query = false;
    if (!hdr.empty() && hdr.back() == '?') {
        is_query = true;
        hdr.remove_suffix(1u);
    }

    // Reject trailing ':' or empty segments (e.g. "VOLT:", "VOLT:?").
    if (hdr.empty() || hdr.back() == ':') {
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // Tokenize header by ':' (up to 4 segments).
    std::string_view seg[4]{};
    uint8_t nseg = 0;
    std::string_view rem = hdr;
    while (!rem.empty()) {
        if (nseg >= 4u) {
            esr_ |= 0x20u;
            push_scpi_err(-113, "Undefined header");
            return;
        }
        const size_t colon = rem.find(':');
        if (colon == std::string_view::npos) {
            seg[nseg++] = rem;
            rem = {};
        } else {
            if (colon == 0u) {
                esr_ |= 0x20u;
                push_scpi_err(-113, "Undefined header");
                return;
            }
            seg[nseg++] = sv_take(rem, colon);
            rem = sv_drop(rem, colon + 1u);
        }
    }
    if (nseg == 0u) {
        esr_ |= 0x20u;
        push_scpi_err(-102, "Syntax error");
        return;
    }

    // Strip optional leading SOUR / SOURCE prefix (e.g. SOUR:VOLT -> VOLT).
    if (nseg >= 2u && scpi_tok(seg[0], "SOUR", "SOURCE")) {
        for (uint8_t i = 0; i + 1u < nseg; ++i) {
            seg[i] = seg[i + 1u];
        }
        --nseg;
    }

    // --- SYST / SYSTEM ---
    if (scpi_tok(seg[0], "SYST", "SYSTEM")) {
        if (nseg >= 2u && scpi_tok(seg[1], "ERR", "ERROR") && is_query &&
            (nseg == 2u || (nseg == 3u && iequals(seg[2], "NEXT")))) {
            drain_slot_async_events();
            const ScpiError e = pop_scpi_err();
            char tmp[80];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_i32(e.code);
            w.put_sv(",\"");
            w.put_sv(e.msg);
            w.put_sv("\"\n");
            send_buf(w);
            return;
        }
        if (nseg == 2u && scpi_tok(seg[1], "VERS", "VERSION") && is_query) {
            queue_tx_line("1999.0");
            return;
        }
        if (nseg == 3u && scpi_tok(seg[1], "CHAN", "CHANNEL") &&
            scpi_tok(seg[2], "COUN", "COUNT") && is_query) {
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(slots_->paired_count());
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (nseg == 3u && !is_query &&
            ((scpi_tok(seg[1], "WDOG", "WATCHDOG") && iequals(seg[2], "FEED")) ||
             (scpi_tok(seg[1], "COMM", "COMMUNICATE") && iequals(seg[2], "PING")))) {
            touch_watchdog(now_ms);
            return;
        }
        if (nseg == 3u && scpi_tok(seg[1], "COMM", "COMMUNICATE") &&
            scpi_tok(seg[2], "TIM", "TIMEOUT")) {
            if (is_query) {
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_u32(wdt_timeout_ms_);
                w.put_char('\n');
                send_buf(w);
                return;
            }
            uint32_t ms = 0;
            if (!parse_u32(arg, ms)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            if (slots_->remote_locked() && wdt_timeout_ms_ > 0u &&
                (ms == 0u || ms > wdt_timeout_ms_)) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            wdt_timeout_ms_ = ms;
            wdt_last_rx_ms_ = now_ms;
            wdt_tripped_ = false;
            return;
        }
        if (nseg == 2u && iequals(seg[1], "LINK") && is_query) {
            char tmp[256];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            bool first = true;
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                const radio::SlotState& s = slots_->slot(i);
                if (!s.paired) {
                    continue;
                }
                if (!first) {
                    w.put_char(',');
                }
                first = false;
                w.put_u32(static_cast<uint32_t>(i) + 1u);
                w.put_char(':');
                w.put_sv(radio::link_status_name(s.link));
                w.put_char(':');
                w.put_u32(s.ack_percent());
                w.put_char(':');
                w.put_u32(s.missed_consecutive);
                w.put_char(':');
                w.put_u32(s.confirm_retries);
                w.put_char(':');
                const uint32_t age_ms =
                    (s.rx_count > 0u) ? static_cast<uint32_t>(now_ms - s.last_rx_ms) : 0u;
                w.put_u32(age_ms);
            }
            if (first) {
                w.put_sv("NONE");
            }
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (nseg == 3u &&
            (scpi_tok(seg[1], "CONF", "CONFIG") || iequals(seg[1], "CONFIGURATION")) &&
            iequals(seg[2], "SAVE") && !is_query) {
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            if (!cfg_ || !store_ || !store_->valid()) {
                esr_ |= 0x10u;
                push_scpi_err(-241, "Hardware missing");
                return;
            }
            cfg_->capture_from(*slots_);
            if (!cfg_->save(*store_)) {
                esr_ |= 0x08u;
                push_scpi_err(-310, "Flash write failed");
            }
            return;
        }
        if (nseg == 2u && scpi_tok(seg[1], "LOC", "LOCAL")) {
            if (is_query) {
                queue_tx_line(slots_->remote_locked() ? "1" : "0");
            }
            return;
        }
        if (nseg == 2u && !is_query &&
            (scpi_tok(seg[1], "REM", "REMOTE") || iequals(seg[1], "RWL"))) {
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            if (iequals(seg[1], "RWL")) {
                // Front panel always retains local safety authority; host cannot lock out front panel.
                esr_ |= 0x10u;
                push_scpi_err(-203, "Command protected");
            }
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // --- INST / INSTRUMENT ---
    if (scpi_tok(seg[0], "INST", "INSTRUMENT")) {
        if (nseg == 2u && scpi_tok(seg[1], "NSEL", "NSELECT")) {
            if (is_query) {
                char tmp[16];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_u32(scpi_ch_);
                w.put_char('\n');
                send_buf(w);
                return;
            }
            uint32_t ch = 0;
            if (!parse_u32(arg, ch) || ch < 1u || ch > radio::kNumSlots) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            // Protocol-local channel selection ONLY; never changes UI focused_slot().
            scpi_ch_ = static_cast<uint8_t>(ch);
            return;
        }
        if (nseg == 2u && scpi_tok(seg[1], "CAT", "CATALOG") && is_query) {
            char tmp[256];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            bool first = true;
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                const radio::SlotState& s = slots_->slot(i);
                if (!s.paired) {
                    continue;
                }
                if (!first) {
                    w.put_char(',');
                }
                first = false;
                w.put_sv("\"CH");
                w.put_u32(static_cast<uint32_t>(i) + 1u);
                w.put_char(':');
                w.put_sv(radio::module_type_name(s.type));
                w.put_char(':');
                w.put_sv(radio::link_status_name(s.link));
                w.put_char(':');
                w.put_sv(s.output_on ? "ON" : "OFF");
                w.put_char('"');
            }
            if (first) {
                w.put_sv("\"\"");
            }
            w.put_char('\n');
            send_buf(w);
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // --- VOLT / VOLTAGE (+ VOLT:LIM) ---
    if (scpi_tok(seg[0], "VOLT", "VOLTAGE")) {
        if (nseg == 1u || (nseg == 2u && scpi_tok(seg[1], "LEV", "LEVEL"))) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.set_mv);
                w.put_char('\n');
                send_buf(w);
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            uint32_t mv = 0;
            if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
                !parse_scaled_u32(val_sv, 1000u, mv, UnitKind::Volt)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            radio::SetRequest req{};
            req.has_v = true;
            req.v_mv = clamp_u32_for_limit_check(mv);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
                }
            }
            return;
        }
        if (nseg >= 2u && scpi_tok(seg[1], "LIM", "LIMIT") &&
            (nseg == 2u || (nseg == 3u && iequals(seg[2], "HIGH")))) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.eff_max_mv());
                w.put_char('\n');
                send_buf(w);
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            uint32_t mv = 0;
            if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
                !parse_scaled_u32(val_sv, 1000u, mv, UnitKind::Volt) || mv > 65535u) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(
                        slots_->set_soft_limit_mv(i, static_cast<uint16_t>(mv), /*from_host=*/true));
                }
            }
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // --- CURR / CURRENT (+ CURR:LIM) ---
    if (scpi_tok(seg[0], "CURR", "CURRENT")) {
        if (nseg == 1u || (nseg == 2u && scpi_tok(seg[1], "LEV", "LEVEL"))) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.set_ma);
                w.put_char('\n');
                send_buf(w);
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            uint32_t ma = 0;
            if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
                !parse_scaled_u32(val_sv, 1000u, ma, UnitKind::Amp)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            radio::SetRequest req{};
            req.has_i = true;
            req.i_ma = clamp_u32_for_limit_check(ma);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
                }
            }
            return;
        }
        if (nseg >= 2u && scpi_tok(seg[1], "LIM", "LIMIT") &&
            (nseg == 2u || (nseg == 3u && iequals(seg[2], "HIGH")))) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.eff_max_ma());
                w.put_char('\n');
                send_buf(w);
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            uint32_t ma = 0;
            if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
                !parse_scaled_u32(val_sv, 1000u, ma, UnitKind::Amp) || ma > 65535u) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(
                        slots_->set_soft_limit_ma(i, static_cast<uint16_t>(ma), /*from_host=*/true));
                }
            }
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // --- APPL / APPLY <v>,<i> ---
    if (nseg == 1u && scpi_tok(seg[0], "APPL", "APPLY")) {
        if (is_query) {
            uint8_t ch = scpi_ch_;
            if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
            char tmp[40];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_milli(s.set_mv);
            w.put_char(',');
            w.put_milli(s.set_ma);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        const size_t c1 = arg.find(',');
        if (c1 == std::string_view::npos) {
            esr_ |= 0x20u;
            push_scpi_err(-109, "Missing parameter");
            return;
        }
        const std::string_view v_sv = trim_ws(sv_take(arg, c1));
        const std::string_view rest = trim_ws(sv_drop(arg, c1 + 1u));
        std::string_view i_sv{};
        uint8_t ch_mask = 0;
        if (!split_arg_and_opt_ch_mask(rest, scpi_ch_, i_sv, ch_mask)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return;
        }
        uint32_t mv = 0;
        uint32_t ma = 0;
        if (!parse_scaled_u32(v_sv, 1000u, mv, UnitKind::Volt) ||
            !parse_scaled_u32(i_sv, 1000u, ma, UnitKind::Amp)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return;
        }
        touch_watchdog(now_ms);
        radio::SetRequest req{};
        req.has_v = true;
        req.v_mv = clamp_u32_for_limit_check(mv);
        req.has_i = true;
        req.i_ma = clamp_u32_for_limit_check(ma);
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
            }
        }
        return;
    }

    // --- OUTP / OUTPUT (+ OUTP:ALL OFF, OUTP:PROT:CLE) ---
    if (scpi_tok(seg[0], "OUTP", "OUTPUT")) {
        if (nseg == 3u && scpi_tok(seg[1], "PROT", "PROTECTION") &&
            scpi_tok(seg[2], "CLE", "CLEAR") && !is_query) {
            uint8_t ch_mask = 0;
            if (!parse_opt_ch_mask(arg, scpi_ch_, ch_mask)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(slots_->clear_trip(i, /*from_host=*/true));
                }
            }
            return;
        }
        if ((nseg == 2u && iequals(seg[1], "ALL")) ||
            (nseg == 3u && scpi_tok(seg[1], "STAT", "STATE") && iequals(seg[2], "ALL"))) {
            if (is_query) {
                esr_ |= 0x20u;
                push_scpi_err(-113, "Undefined header");
                return;
            }
            bool on = true;
            if (!parse_scpi_bool(arg, on) || on) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            if (seq_) {
                seq_->abort_all(seq::StopReason::AllOff);
            }
            slots_->request_all_off();
            return;
        }
        if (nseg == 2u && iequals(seg[1], "SYNC")) {
            if (!cfg_) {
                esr_ |= 0x10u;
                push_scpi_err(-241, "Hardware missing");
                return;
            }
            const uint8_t mask = cfg_->config().group.member_mask;
            if (is_query) {
                bool any_member = false;
                bool all_on = true;
                for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                    if ((mask & static_cast<uint8_t>(1u << i)) != 0u && slots_->slot(i).paired) {
                        any_member = true;
                        if (!slots_->slot(i).output_on) {
                            all_on = false;
                        }
                    }
                }
                queue_tx_line((any_member && all_on) ? "1" : "0");
                return;
            }
            bool on = false;
            if (!parse_scpi_bool(arg, on)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            if (mask == 0u) {
                esr_ |= 0x10u;
                push_scpi_err(-221, "Settings conflict");
                return;
            }
            touch_watchdog(now_ms);
            if (seq_ && !on) {
                seq_->notify_manual_off_mask(mask);
            }
            push_control_err_to_scpi(slots_->set_group_output(mask, on, /*from_host=*/true));
            return;
        }
        if (nseg == 1u || (nseg == 2u && scpi_tok(seg[1], "STAT", "STATE"))) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                queue_tx_line(s.output_on ? "1" : "0");
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            bool on = false;
            const bool list_ok = split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask);
            if (!list_ok || !parse_scpi_bool(val_sv, on)) {
                // Safety (RECHECK): even if a channel list has an out-of-range item (e.g. OUTP OFF,(@1,9))
                // or omits the comma (e.g. OUTP OFF (@1,2)), still report -222 AND best-effort turn OFF
                // every valid channel referenced in (@...)!
                size_t end_tok = 0;
                while (end_tok < arg.size() && arg[end_tok] != ',' && !is_ascii_space(arg[end_tok])) {
                    ++end_tok;
                }
                bool maybe_on = true;
                if (parse_scpi_bool(sv_take(arg, end_tok), maybe_on) && !maybe_on) {
                    const size_t at_pos = arg.find("(@");
                    if (at_pos != std::string_view::npos) {
                        const size_t close_pos = arg.find(')', at_pos + 2u);
                        if (close_pos != std::string_view::npos) {
                            std::string_view rem_list =
                                trim_ws(sv_slice(arg, at_pos + 2u, close_pos));
                            uint8_t valid_off_mask = 0u;
                            while (!rem_list.empty()) {
                                const size_t c = rem_list.find(',');
                                const std::string_view item =
                                    trim_ws((c == std::string_view::npos) ? rem_list
                                                                          : sv_take(rem_list, c));
                                uint32_t ch_num = 0u;
                                if (parse_u32(item, ch_num) && ch_num >= 1u &&
                                    ch_num <= radio::kNumSlots) {
                                    valid_off_mask |= static_cast<uint8_t>(1u << (ch_num - 1u));
                                }
                                if (c == std::string_view::npos) break;
                                rem_list = trim_ws(sv_drop(rem_list, c + 1u));
                            }
                            if (valid_off_mask != 0u) {
                                touch_watchdog(now_ms);
                                if (seq_) {
                                    seq_->notify_manual_off_mask(valid_off_mask);
                                }
                                radio::SetRequest off_req{};
                                off_req.has_on = true;
                                off_req.on = false;
                                for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                                    if ((valid_off_mask & static_cast<uint8_t>(1u << i)) != 0u &&
                                        slots_->slot(i).paired) {
                                        (void)slots_->request_set(i, off_req, /*from_host=*/true);
                                    }
                                }
                            }
                        }
                    }
                }
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            if (!on) {
                if (seq_) {
                    seq_->notify_manual_off_mask(ch_mask);
                }
                radio::SetRequest req{};
                req.has_on = true;
                req.on = false;
                for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                    if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                        push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
                    }
                }
            } else {
                // Atomic enable across all channels in (@list) (single or multi-channel).
                push_control_err_to_scpi(
                    slots_->set_group_output(ch_mask, true, /*from_host=*/true));
            }
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // --- MEAS / MEASURE ---
    if (scpi_tok(seg[0], "MEAS", "MEASURE") && is_query && nseg >= 2u) {
        uint8_t ch = scpi_ch_;
        if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return;
        }
        const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));

        if (scpi_tok(seg[1], "VOLT", "VOLTAGE")) {
            if (nseg == 3u && scpi_tok(seg[2], "INP", "INPUT")) {
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.in_mv);
                w.put_char('\n');
                send_buf(w);
                return;
            }
            if (nseg == 2u || (nseg == 3u && iequals(seg[2], "DC"))) {
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.out_mv);
                w.put_char('\n');
                send_buf(w);
                return;
            }
        }
        if (scpi_tok(seg[1], "CURR", "CURRENT") &&
            (nseg == 2u || (nseg == 3u && iequals(seg[2], "DC")))) {
            char tmp[24];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_milli(s.out_ma);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (scpi_tok(seg[1], "POW", "POWER") &&
            (nseg == 2u || (nseg == 3u && iequals(seg[2], "DC")))) {
            char tmp[24];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_milli(s.out_mw());
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (nseg == 2u && scpi_tok(seg[1], "TEMP", "TEMPERATURE")) {
            char tmp[24];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_deci(s.temp_dc);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (nseg == 2u && iequals(seg[1], "ALL")) {
            char tmp[96];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_milli(s.out_mv);
            w.put_char(',');
            w.put_milli(s.out_ma);
            w.put_char(',');
            w.put_milli(s.out_mw());
            w.put_char(',');
            w.put_milli(s.in_mv);
            w.put_char(',');
            w.put_deci(s.temp_dc);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        esr_ |= 0x20u;
        push_scpi_err(-113, "Undefined header");
        return;
    }

    // --- SENS:ENER? ---
    if (nseg == 2u && scpi_tok(seg[0], "SENS", "SENSE") &&
        scpi_tok(seg[1], "ENER", "ENERGY") && is_query) {
        uint8_t ch = scpi_ch_;
        if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return;
        }
        const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
        char tmp[64];
        BufWriter w{};
        w.reset(tmp, sizeof(tmp));
        w.put_milli_u64(s.energy_mwh_x1000 / 1000ull);
        w.put_char(',');
        w.put_milli_u64(s.charge_mah_x1000 / 1000ull);
        w.put_char(',');
        w.put_u32(s.on_ms / 1000u);
        w.put_char('\n');
        send_buf(w);
        return;
    }

    // --- L1060 Electronic Load: FUNC / RES / POW ---
    if (nseg == 1u && (scpi_tok(seg[0], "FUNC", "FUNCTION") || iequals(seg[0], "MODE"))) {
        if (is_query) {
            uint8_t ch = scpi_ch_;
            if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
            queue_tx_line(scpi_func_name(s.load_mode));
            return;
        }
        std::string_view val_sv{};
        uint8_t ch_mask = 0;
        radio::LoadMode lm = radio::LoadMode::CC;
        if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
            !parse_load_mode_str(val_sv, lm)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return;
        }
        touch_watchdog(now_ms);
        radio::SetRequest req{};
        req.has_mode = true;
        req.mode = lm;
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
            }
        }
        return;
    }

    if (nseg == 1u && scpi_tok(seg[0], "RES", "RESISTANCE")) {
        if (is_query) {
            uint8_t ch = scpi_ch_;
            if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
            char tmp[24];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_milli(s.set_r_mohm);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        std::string_view val_sv{};
        uint8_t ch_mask = 0;
        uint32_t mohm = 0;
        if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
            !parse_scaled_u32(val_sv, 1000u, mohm, UnitKind::Ohm)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return;
        }
        touch_watchdog(now_ms);
        radio::SetRequest req{};
        req.has_r = true;
        req.r_mohm = mohm;
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
            }
        }
        return;
    }

    if (scpi_tok(seg[0], "POW", "POWER")) {
        if (nseg == 1u) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.set_p_mw);
                w.put_char('\n');
                send_buf(w);
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            uint32_t mw = 0;
            if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
                !parse_scaled_u32(val_sv, 1000u, mw, UnitKind::Watt)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            radio::SetRequest req{};
            req.has_p = true;
            req.p_mw = mw;
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(slots_->request_set(i, req, /*from_host=*/true));
                }
            }
            return;
        }
        if (nseg >= 2u && scpi_tok(seg[1], "LIM", "LIMIT") &&
            (nseg == 2u || (nseg == 3u && iequals(seg[2], "HIGH")))) {
            if (is_query) {
                uint8_t ch = scpi_ch_;
                if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_milli(s.eff_max_mw());
                w.put_char('\n');
                send_buf(w);
                return;
            }
            std::string_view val_sv{};
            uint8_t ch_mask = 0;
            uint32_t mw = 0;
            if (!split_arg_and_opt_ch_mask(arg, scpi_ch_, val_sv, ch_mask) ||
                !parse_scaled_u32(val_sv, 1000u, mw, UnitKind::Watt)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_control_err_to_scpi(
                        slots_->set_soft_limit_mw(i, mw, /*from_host=*/true));
                }
            }
            return;
        }
    }

    // --- STAT / STATUS ---
    if (scpi_tok(seg[0], "STAT", "STATUS") && is_query) {
        if (nseg == 2u && iequals(seg[1], "JSON")) {
            uint8_t ch_filter = 0;
            if (!arg.empty()) {
                uint8_t ch = 0;
                if (!parse_at_channel(arg, ch)) {
                    esr_ |= 0x10u;
                    push_scpi_err(-222, "Data out of range");
                    return;
                }
                ch_filter = ch;
            }
            begin_status_emit(/*is_event=*/false, /*has_id=*/false, 0, ch_filter, now_ms);
            return;
        }
        if (nseg == 3u && scpi_tok(seg[1], "OPER", "OPERATION") &&
            scpi_tok(seg[2], "COND", "CONDITION")) {
            uint8_t ch = scpi_ch_;
            if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
            uint32_t cond = 0;
            if (s.output_on) cond |= (1u << 0);
            if (s.mode == radio::OperatingMode::CV) cond |= (1u << 1);
            if (s.mode == radio::OperatingMode::CC) cond |= (1u << 2);
            if (s.confirm_state == radio::ConfirmState::Confirmed) cond |= (1u << 3);
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(cond);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (nseg == 3u && scpi_tok(seg[1], "QUES", "QUESTIONABLE") &&
            scpi_tok(seg[2], "COND", "CONDITION")) {
            uint8_t ch = scpi_ch_;
            if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            const radio::SlotState& s = slots_->slot(static_cast<uint8_t>(ch - 1u));
            uint32_t cond = 0;
            if (!slot_is_online(s)) cond |= (1u << 0);
            if (s.locked) cond |= (1u << 1);
            if (s.error_flags != 0u) cond |= (1u << 2);
            if (s.confirm_state == radio::ConfirmState::Failed) cond |= (1u << 3);
            if (s.is_tripped()) cond |= (1u << 4);
            if (s.mismatch) cond |= (1u << 5);
            if (slots_->remote_locked()) cond |= (1u << 6);
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(cond);
            w.put_char('\n');
            send_buf(w);
            return;
        }
    }

    // --- LOG / LOGGER (W25Q64 telemetry ring buffer) ---
    if (scpi_tok(seg[0], "LOG", "LOGGER") && nseg == 2u) {
        if (!log_) {
            esr_ |= 0x10u;
            push_scpi_err(-241, "Hardware missing");
            return;
        }
        if (scpi_tok(seg[1], "STAT", "STATE")) {
            if (is_query) {
                queue_tx_line(log_->enabled() ? "1" : "0");
                return;
            }
            bool on = false;
            if (!parse_scpi_bool(arg, on)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            if (!on) {
                log_->stop();
                return;
            }
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            if (!log_->safe_to_write()) {
                esr_ |= 0x10u;
                push_scpi_err(-203, "Flash write protected");
                return;
            }
            if (log_->is_clearing() || !log_->start(now_ms)) {
                esr_ |= 0x08u;
                push_scpi_err(-310, "Log busy");
            }
            return;
        }
        if (scpi_tok(seg[1], "INT", "INTERVAL")) {
            if (is_query) {
                char tmp[24];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_u32(log_->interval_ms());
                w.put_char('\n');
                send_buf(w);
                return;
            }
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            uint32_t ms = 0u;
            if (!parse_u32(arg, ms) || !log_->set_interval_ms(ms)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            return;
        }
        if (iequals(seg[1], "MASK")) {
            if (is_query) {
                char tmp[16];
                BufWriter w{};
                w.reset(tmp, sizeof(tmp));
                w.put_u32(log_->ch_mask());
                w.put_char('\n');
                send_buf(w);
                return;
            }
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            uint32_t m = 0u;
            if (!parse_u32(arg, m) || m == 0u || m > 63u ||
                !log_->set_ch_mask(static_cast<uint8_t>(m))) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return;
            }
            touch_watchdog(now_ms);
            return;
        }
        if (scpi_tok(seg[1], "COUN", "COUNT") && is_query) {
            char tmp[24];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(log_->record_count());
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (iequals(seg[1], "INFO") && is_query) {
            const config::TelemetryLogStats st = log_->stats();
            char tmp[128];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_sv(config::flash_safety_name(st.safety));
            w.put_char(',');
            w.put_u32(st.enabled ? 1u : 0u);
            w.put_char(',');
            w.put_u32(st.record_count);
            w.put_char(',');
            w.put_u32(st.capacity);
            w.put_char(',');
            w.put_u32(st.fat_end_bytes);
            w.put_char(',');
            w.put_u32(st.region_base);
            w.put_char(',');
            w.put_u32(st.interval_ms);
            w.put_char('\n');
            send_buf(w);
            return;
        }
        if (scpi_tok(seg[1], "CLE", "CLEAR") && !is_query) {
            touch_watchdog(now_ms);
            if (slots_->remote_locked()) {
                push_control_err_to_scpi(radio::ControlError::RemoteLocked);
                return;
            }
            if (!log_->safe_to_write()) {
                esr_ |= 0x10u;
                push_scpi_err(-203, "Flash write protected");
                return;
            }
            if (!log_->begin_clear(now_ms)) {
                esr_ |= 0x08u;
                push_scpi_err(-310, "Flash erase failed");
            }
            return;
        }
        if (iequals(seg[1], "DUMP") && is_query) {
            uint32_t limit = 64u;
            uint32_t since_seq = 0u;
            if (!arg.empty()) {
                const size_t comma = arg.find(',');
                if (comma == std::string_view::npos) {
                    if (!parse_u32(arg, limit) || limit == 0u || limit > 1024u) {
                        esr_ |= 0x10u;
                        push_scpi_err(-222, "Data out of range");
                        return;
                    }
                } else {
                    const std::string_view p0 = trim_ws(sv_take(arg, comma));
                    const std::string_view p1 = trim_ws(sv_drop(arg, comma + 1u));
                    if (!parse_u32(p0, limit) || limit == 0u || limit > 1024u ||
                        !parse_u32(p1, since_seq)) {
                        esr_ |= 0x10u;
                        push_scpi_err(-222, "Data out of range");
                        return;
                    }
                }
            }
            if (log_->is_clearing()) {
                esr_ |= 0x08u;
                push_scpi_err(-310, "Log busy");
                return;
            }
            begin_log_dump_emit(/*has_id=*/false, 0, since_seq, limit, 0u);
            return;
        }
    }

    // --- LIST / INIT / ABOR (List / Sequence Mode) ---
    if (handle_scpi_list(seg, nseg, is_query, arg, now_ms)) {
        return;
    }

    esr_ |= 0x20u;
    push_scpi_err(-113, "Undefined header");
}

// ============================================================================
// List / Sequence Mode — NDJSON & SCPI Handlers
// ============================================================================

namespace {

void append_seq_channel_fields(BufWriter& w, uint8_t idx, const seq::ChannelSequence& cs,
                               uint32_t now_ms) noexcept {
    w.put_sv("\"ch\":");
    w.put_u32(static_cast<uint32_t>(idx) + 1u);
    w.put_sv(",\"state\":\"");
    w.put_sv(seq::state_name(cs.state));
    w.put_sv("\",\"step\":");
    w.put_u32(cs.current_step);
    w.put_sv(",\"steps\":");
    w.put_u32(cs.step_count);
    w.put_sv(",\"loop\":");
    w.put_u32(cs.current_loop());
    w.put_sv(",\"repeat\":");
    w.put_u32(cs.repeat_count);
    w.put_sv(",\"dwell_ms\":");
    w.put_u32(cs.dwell_target_ms);
    w.put_sv(",\"elapsed_ms\":");
    w.put_u32(cs.elapsed_ms(now_ms));
    w.put_sv(",\"rem_ms\":");
    w.put_u32(cs.remaining_ms(now_ms));
    w.put_sv(",\"reason\":\"");
    w.put_sv(seq::stop_reason_name(cs.stop_reason));
    w.put_char('"');
    if (cs.step_count > 0u && cs.current_step < cs.step_count) {
        const seq::Step& st = cs.steps[cs.current_step];
        w.put_sv(",\"v_mv\":");
        w.put_u32(st.v_mv);
        w.put_sv(",\"i_ma\":");
        w.put_u32(st.i_ma);
        w.put_sv(",\"step_on\":");
        w.put_bool(st.output_on != 0u);
    }
}

}  // namespace

void ProtoEngine::format_seq_channel_json(uint8_t idx, uint32_t now_ms) noexcept {
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    if (!emit_first_item_) {
        w.put_char(',');
    }
    w.put_char('{');
    append_seq_channel_fields(w, idx, seq_->channel(idx), now_ms);
    w.put_char('}');
    tx_head_ = 0;
    tx_len_ = w.len;
}

void ProtoEngine::begin_seq_status_emit(bool has_id, int32_t id, uint32_t now_ms) noexcept {
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"sequences\":[");
    tx_head_ = 0;
    tx_len_ = w.len;

    emit_kind_ = MultiEmitKind::SeqStatusJson;
    emit_next_idx_ = 0;
    emit_ch_filter_ = 0;
    emit_now_ms_ = now_ms;
    emit_first_item_ = true;
    emit_footer_pending_ = true;

    advance_multi_emit();
}

void ProtoEngine::begin_seq_steps_emit(bool has_id, int32_t id, uint8_t ch) noexcept {
    const seq::ChannelSequence& cs = seq_->channel(static_cast<uint8_t>(ch - 1u));
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"ch\":");
    w.put_u32(ch);
    w.put_sv(",\"repeat\":");
    w.put_u32(cs.repeat_count);
    w.put_sv(",\"steps\":[");
    tx_head_ = 0;
    tx_len_ = w.len;

    emit_kind_ = MultiEmitKind::SeqStepsJson;
    emit_next_idx_ = 0;
    emit_ch_filter_ = ch;
    emit_first_item_ = true;
    emit_footer_pending_ = true;

    advance_multi_emit();
}

void ProtoEngine::ndjson_cmd_seq_clear(std::string_view line, bool has_id, int32_t id,
                                       uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch"};
    if (!seq_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    touch_watchdog(now_ms);
    const seq::SeqError err = seq_->clear(static_cast<uint8_t>(ch - 1u));
    if (err == seq::SeqError::None) {
        ndjson_send_ok(has_id, id, false);
    } else {
        ndjson_send_err(has_id, id, seq::seq_error_name(err));
    }
}

void ProtoEngine::ndjson_cmd_seq_step(std::string_view line, bool has_id, int32_t id,
                                      uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {
        "cmd", "id", "ch", "idx", "v_mv", "i_ma", "dwell_ms", "on",
    };
    if (!seq_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    uint32_t ch = 0;
    uint32_t dwell_ms = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots ||
        !js.get_u32("dwell_ms", dwell_ms)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    uint32_t v_mv = 0;
    if (js.has("v_mv") && !js.get_u32("v_mv", v_mv)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t i_ma = 0;
    if (js.has("i_ma") && !js.get_u32("i_ma", i_ma)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    bool on = (v_mv > 0u || i_ma > 0u);
    if (js.has("on") && !js.get_bool("on", on)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    seq::Step st{};
    st.v_mv = clamp_u32_for_limit_check(v_mv);
    st.i_ma = clamp_u32_for_limit_check(i_ma);
    st.dwell_ms = dwell_ms;
    st.output_on = on ? 1u : 0u;

    const uint8_t slot = static_cast<uint8_t>(ch - 1u);
    touch_watchdog(now_ms);

    seq::SeqError err = seq::SeqError::None;
    if (js.has("idx")) {
        uint32_t idx = 0;
        if (!js.get_u32("idx", idx) || idx >= seq::kMaxSteps) {
            ndjson_send_err(has_id, id, "INVALID_ARG");
            return;
        }
        err = seq_->set_step(slot, static_cast<uint8_t>(idx), st);
    } else {
        err = seq_->append_step(slot, st);
    }

    if (err != seq::SeqError::None) {
        ndjson_send_err(has_id, id, seq::seq_error_name(err));
        return;
    }

    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"ch\":");
    w.put_u32(ch);
    w.put_sv(",\"count\":");
    w.put_u32(seq_->channel(slot).step_count);
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_seq_config(std::string_view line, bool has_id, int32_t id,
                                        uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch", "repeat"};
    if (!seq_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    if (slots_->remote_locked()) {
        ndjson_send_err(has_id, id, "REMOTE_LOCKED");
        return;
    }
    uint32_t ch = 0;
    uint32_t repeat = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots ||
        !js.get_u32("repeat", repeat) || repeat > 65535u) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    touch_watchdog(now_ms);
    const seq::SeqError err =
        seq_->set_repeat(static_cast<uint8_t>(ch - 1u), static_cast<uint16_t>(repeat));
    if (err != seq::SeqError::None) {
        ndjson_send_err(has_id, id, seq::seq_error_name(err));
        return;
    }
    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"ch\":");
    w.put_u32(ch);
    w.put_sv(",\"repeat\":");
    w.put_u32(repeat);
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_seq_ctrl(std::string_view cmd, std::string_view line, bool has_id,
                                      int32_t id, uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch"};
    if (!seq_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    if (cmd == "seq_stop" && !js.has("ch")) {
        touch_watchdog(now_ms);
        seq_->abort_all(seq::StopReason::UserStop);
        BufWriter w{};
        w.reset(tx_buf_, kTxBufSize);
        w.put_char('{');
        if (has_id) {
            w.put_sv("\"id\":");
            w.put_i32(id);
            w.put_char(',');
        }
        w.put_sv("\"ok\":true,\"state\":\"ABORTED\"}\n");
        tx_head_ = 0;
        tx_len_ = w.len;
        if (drain_tx() && usb_) {
            usb_->flush();
        }
        return;
    }

    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const uint8_t slot = static_cast<uint8_t>(ch - 1u);
    touch_watchdog(now_ms);

    seq::SeqError err = seq::SeqError::None;
    if (cmd == "seq_start") {
        err = seq_->start(slot, now_ms, /*from_host=*/true);
    } else if (cmd == "seq_pause") {
        err = seq_->pause(slot, now_ms);
    } else if (cmd == "seq_resume") {
        err = seq_->resume(slot, now_ms, /*from_host=*/true);
    } else {
        err = seq_->stop(slot, seq::StopReason::UserStop);
    }

    if (err != seq::SeqError::None) {
        ndjson_send_err(has_id, id, seq::seq_error_name(err));
        return;
    }

    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,\"ch\":");
    w.put_u32(ch);
    w.put_sv(",\"state\":\"");
    w.put_sv(seq::state_name(seq_->channel(slot).state));
    w.put_sv("\"}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_seq_status(std::string_view line, bool has_id, int32_t id,
                                        uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch"};
    if (!seq_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }

    if (!js.has("ch")) {
        begin_seq_status_emit(has_id, id, now_ms);
        return;
    }

    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    const uint8_t slot = static_cast<uint8_t>(ch - 1u);
    const seq::ChannelSequence& cs = seq_->channel(slot);

    BufWriter w{};
    w.reset(tx_buf_, kTxBufSize);
    w.put_char('{');
    if (has_id) {
        w.put_sv("\"id\":");
        w.put_i32(id);
        w.put_char(',');
    }
    w.put_sv("\"ok\":true,");
    append_seq_channel_fields(w, slot, cs, now_ms);
    w.put_sv("}\n");
    tx_head_ = 0;
    tx_len_ = w.len;
    if (drain_tx() && usb_) {
        usb_->flush();
    }
}

void ProtoEngine::ndjson_cmd_seq_steps(std::string_view line, bool has_id, int32_t id,
                                       uint32_t now_ms) noexcept {
    static constexpr std::string_view kAllowed[] = {"cmd", "id", "ch"};
    if (!seq_) {
        ndjson_send_err(has_id, id, "UNAVAILABLE");
        return;
    }
    const JsonScanner js(line);
    if (!js.all_keys_in(kAllowed)) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    uint32_t ch = 0;
    if (!js.get_u32("ch", ch) || ch < 1u || ch > radio::kNumSlots) {
        ndjson_send_err(has_id, id, "INVALID_ARG");
        return;
    }
    (void)now_ms;
    begin_seq_steps_emit(has_id, id, static_cast<uint8_t>(ch));
}

void ProtoEngine::push_seq_err_to_scpi(seq::SeqError err) noexcept {
    if (err == seq::SeqError::None) {
        return;
    }
    esr_ |= 0x10u;  // Execution error
    switch (err) {
        case seq::SeqError::Busy:
        case seq::SeqError::NotRunning:
        case seq::SeqError::NotPaused:
        case seq::SeqError::Empty:
        case seq::SeqError::Unsupported:
            push_scpi_err(-221, "Settings conflict");
            break;
        case seq::SeqError::LimitExceeded:
            push_scpi_err(-222, "Limit exceeded");
            break;
        case seq::SeqError::TableFull:
        case seq::SeqError::InvalidDwell:
        case seq::SeqError::InvalidStep:
            push_scpi_err(-222, "Data out of range");
            break;
        case seq::SeqError::InvalidChannel:
            push_scpi_err(-241, "Hardware missing");
            break;
        case seq::SeqError::Offline:
            push_scpi_err(-240, "Hardware offline");
            break;
        case seq::SeqError::Locked:
            push_scpi_err(-203, "Channel locked");
            break;
        case seq::SeqError::ReadOnly:
            push_scpi_err(-203, "Command protected");
            break;
        case seq::SeqError::ModuleError:
            push_scpi_err(-310, "Module error");
            break;
        case seq::SeqError::Tripped:
            push_scpi_err(-310, "Supervisory trip");
            break;
        case seq::SeqError::RemoteLocked:
            push_scpi_err(-203, "Remote locked");
            break;
        case seq::SeqError::None:
        default:
            break;
    }
}

bool ProtoEngine::handle_scpi_list(const std::string_view seg[4], uint8_t nseg, bool is_query,
                                   std::string_view arg, uint32_t now_ms) noexcept {
    // --- INIT / INITIATE [(@ch)] ---
    if (scpi_tok(seg[0], "INIT", "INITIATE") &&
        (nseg == 1u || (nseg == 2u && scpi_tok(seg[1], "IMM", "IMMEDIATE")))) {
        if (is_query) {
            esr_ |= 0x20u;
            push_scpi_err(-113, "Undefined header");
            return true;
        }
        if (!seq_) {
            esr_ |= 0x10u;
            push_scpi_err(-241, "Hardware missing");
            return true;
        }
        uint8_t ch_mask = 0;
        if (!parse_opt_ch_mask(arg, scpi_ch_, ch_mask)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        touch_watchdog(now_ms);
        for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
            if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                push_seq_err_to_scpi(seq_->start(i, now_ms, /*from_host=*/true));
            }
        }
        return true;
    }

    // --- ABOR / ABORT [(@list)] | ABOR:ALL ---
    if (scpi_tok(seg[0], "ABOR", "ABORT")) {
        if (is_query) {
            esr_ |= 0x20u;
            push_scpi_err(-113, "Undefined header");
            return true;
        }
        if (!seq_) {
            esr_ |= 0x10u;
            push_scpi_err(-241, "Hardware missing");
            return true;
        }
        if (nseg == 2u && iequals(seg[1], "ALL")) {
            touch_watchdog(now_ms);
            seq_->abort_all(seq::StopReason::UserStop);
            return true;
        }
        if (nseg == 1u) {
            uint8_t ch_mask = 0;
            if (!parse_opt_ch_mask(arg, scpi_ch_, ch_mask)) {
                esr_ |= 0x10u;
                push_scpi_err(-222, "Data out of range");
                return true;
            }
            touch_watchdog(now_ms);
            for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
                if ((ch_mask & static_cast<uint8_t>(1u << i)) != 0u) {
                    push_seq_err_to_scpi(seq_->stop(i, seq::StopReason::UserStop));
                }
            }
            return true;
        }
        return false;
    }

    // --- LIST:* ---
    if (!iequals(seg[0], "LIST") || nseg < 2u) {
        return false;
    }
    if (!seq_) {
        esr_ |= 0x10u;
        push_scpi_err(-241, "Hardware missing");
        return true;
    }

    const uint8_t slot = static_cast<uint8_t>(scpi_ch_ - 1u);

    // LIST:CLE / LIST:CLEAR
    if (nseg == 2u && scpi_tok(seg[1], "CLE", "CLEAR") && !is_query) {
        if (slots_->remote_locked()) {
            push_control_err_to_scpi(radio::ControlError::RemoteLocked);
            return true;
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->clear(slot));
        return true;
    }

    // LIST:PAUS / LIST:PAUSE
    if (nseg == 2u && scpi_tok(seg[1], "PAUS", "PAUSE") && !is_query) {
        uint8_t ch = scpi_ch_;
        if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->pause(static_cast<uint8_t>(ch - 1u), now_ms));
        return true;
    }

    // LIST:CONT / LIST:CONTINUE / LIST:RES / LIST:RESUME
    if (nseg == 2u && !is_query &&
        (scpi_tok(seg[1], "CONT", "CONTINUE") || scpi_tok(seg[1], "RES", "RESUME"))) {
        uint8_t ch = scpi_ch_;
        if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->resume(static_cast<uint8_t>(ch - 1u), now_ms, /*from_host=*/true));
        return true;
    }

    // LIST:COUN / LIST:COUNT
    if (nseg == 2u && scpi_tok(seg[1], "COUN", "COUNT")) {
        if (is_query) {
            char tmp[16];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            w.put_u32(seq_->channel(slot).repeat_count);
            w.put_char('\n');
            queue_tx(w.data, w.len);
            return true;
        }
        if (slots_->remote_locked()) {
            push_control_err_to_scpi(radio::ControlError::RemoteLocked);
            return true;
        }
        uint32_t rep = 0;
        if (scpi_tok(arg, "INF", "INFINITY")) {
            rep = 0u;
        } else if (!parse_u32(arg, rep) || rep > 65535u) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->set_repeat(slot, static_cast<uint16_t>(rep)));
        return true;
    }

    // LIST:POIN? / LIST:POINTS? / LIST:STEP:COUN? / LIST:<COL>:POIN?
    if (is_query &&
        ((nseg == 2u && scpi_tok(seg[1], "POIN", "POINTS")) ||
         (nseg == 3u && scpi_tok(seg[1], "STEP", "STEPS") && scpi_tok(seg[2], "COUN", "COUNT")) ||
         (nseg == 3u && scpi_tok(seg[2], "POIN", "POINTS") &&
          (scpi_tok(seg[1], "VOLT", "VOLTAGE") || scpi_tok(seg[1], "CURR", "CURRENT") ||
           scpi_tok(seg[1], "DWEL", "DWELL"))))) {
        char tmp[16];
        BufWriter w{};
        w.reset(tmp, sizeof(tmp));
        w.put_u32(seq_->channel(slot).step_count);
        w.put_char('\n');
        queue_tx(w.data, w.len);
        return true;
    }

    // LIST:STAT? / LIST:STATE? [(@ch)]
    if (nseg == 2u && scpi_tok(seg[1], "STAT", "STATE") && is_query) {
        uint8_t ch = scpi_ch_;
        if (!parse_query_opt_ch(arg, scpi_ch_, ch)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        const seq::ChannelSequence& cs = seq_->channel(static_cast<uint8_t>(ch - 1u));
        char tmp[96];
        BufWriter w{};
        w.reset(tmp, sizeof(tmp));
        w.put_sv(seq::state_name(cs.state));
        w.put_char(',');
        w.put_u32(cs.step_count > 0u ? static_cast<uint32_t>(cs.current_step) + 1u : 0u);
        w.put_char('/');
        w.put_u32(cs.step_count);
        w.put_char(',');
        w.put_u32(cs.current_loop());
        w.put_char('/');
        w.put_u32(cs.repeat_count);
        w.put_char(',');
        w.put_u32(cs.remaining_ms(now_ms));
        w.put_char(',');
        w.put_sv(seq::stop_reason_name(cs.stop_reason));
        w.put_char('\n');
        if (!w.overflow) {
            queue_tx(w.data, w.len);
        }
        return true;
    }

    // Helper for comma-separated SCPI numeric lists (up to kMaxSteps items).
    auto parse_csv_u32 = [](std::string_view list_arg, uint32_t default_scale, UnitKind unit,
                            uint32_t out_vals[seq::kMaxSteps], uint8_t& out_count) noexcept -> bool {
        out_count = 0;
        list_arg = trim_ws(list_arg);
        if (list_arg.empty()) {
            return false;
        }
        std::string_view rem = list_arg;
        while (!rem.empty()) {
            if (out_count >= seq::kMaxSteps) {
                return false;
            }
            const size_t comma = rem.find(',');
            std::string_view item{};
            if (comma == std::string_view::npos) {
                item = trim_ws(rem);
                rem = {};
            } else {
                item = trim_ws(sv_take(rem, comma));
                rem = trim_ws(sv_drop(rem, comma + 1u));
                if (rem.empty()) {
                    return false;  // Trailing comma
                }
            }
            uint32_t val = 0;
            if (!parse_scaled_u32(item, default_scale, val, unit)) {
                return false;
            }
            out_vals[out_count++] = val;
        }
        return out_count > 0u;
    };

    // LIST:VOLT / LIST:VOLTAGE
    if (nseg == 2u && scpi_tok(seg[1], "VOLT", "VOLTAGE")) {
        if (is_query) {
            const seq::ChannelSequence& cs = seq_->channel(slot);
            if (cs.step_count == 0u) {
                queue_tx_line("NONE");
                return true;
            }
            char tmp[280];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            for (uint8_t i = 0; i < cs.step_count; ++i) {
                if (i > 0u) {
                    w.put_char(',');
                }
                w.put_milli(cs.steps[i].v_mv);
            }
            w.put_char('\n');
            if (!w.overflow) {
                queue_tx(w.data, w.len);
            }
            return true;
        }
        if (slots_->remote_locked()) {
            push_control_err_to_scpi(radio::ControlError::RemoteLocked);
            return true;
        }
        uint32_t vals[seq::kMaxSteps]{};
        uint8_t cnt = 0;
        if (!parse_csv_u32(arg, 1000u, UnitKind::Volt, vals, cnt)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        uint16_t mv[seq::kMaxSteps]{};
        for (uint8_t i = 0; i < cnt; ++i) {
            mv[i] = clamp_u32_for_limit_check(vals[i]);
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->set_volt_list(slot, mv, cnt));
        return true;
    }

    // LIST:CURR / LIST:CURRENT
    if (nseg == 2u && scpi_tok(seg[1], "CURR", "CURRENT")) {
        if (is_query) {
            const seq::ChannelSequence& cs = seq_->channel(slot);
            if (cs.step_count == 0u) {
                queue_tx_line("NONE");
                return true;
            }
            char tmp[280];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            for (uint8_t i = 0; i < cs.step_count; ++i) {
                if (i > 0u) {
                    w.put_char(',');
                }
                w.put_milli(cs.steps[i].i_ma);
            }
            w.put_char('\n');
            if (!w.overflow) {
                queue_tx(w.data, w.len);
            }
            return true;
        }
        if (slots_->remote_locked()) {
            push_control_err_to_scpi(radio::ControlError::RemoteLocked);
            return true;
        }
        uint32_t vals[seq::kMaxSteps]{};
        uint8_t cnt = 0;
        if (!parse_csv_u32(arg, 1000u, UnitKind::Amp, vals, cnt)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        uint16_t ma[seq::kMaxSteps]{};
        for (uint8_t i = 0; i < cnt; ++i) {
            ma[i] = clamp_u32_for_limit_check(vals[i]);
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->set_curr_list(slot, ma, cnt));
        return true;
    }

    // LIST:DWEL / LIST:DWELL (seconds by default; accepts s or ms suffix)
    if (nseg == 2u && scpi_tok(seg[1], "DWEL", "DWELL")) {
        if (is_query) {
            const seq::ChannelSequence& cs = seq_->channel(slot);
            if (cs.step_count == 0u) {
                queue_tx_line("NONE");
                return true;
            }
            char tmp[280];
            BufWriter w{};
            w.reset(tmp, sizeof(tmp));
            for (uint8_t i = 0; i < cs.step_count; ++i) {
                if (i > 0u) {
                    w.put_char(',');
                }
                w.put_milli(cs.steps[i].dwell_ms);
            }
            w.put_char('\n');
            if (!w.overflow) {
                queue_tx(w.data, w.len);
            }
            return true;
        }
        if (slots_->remote_locked()) {
            push_control_err_to_scpi(radio::ControlError::RemoteLocked);
            return true;
        }
        uint32_t vals[seq::kMaxSteps]{};
        uint8_t cnt = 0;
        if (!parse_csv_u32(arg, 1000u, UnitKind::Time, vals, cnt)) {
            esr_ |= 0x10u;
            push_scpi_err(-222, "Data out of range");
            return true;
        }
        touch_watchdog(now_ms);
        push_seq_err_to_scpi(seq_->set_dwell_list(slot, vals, cnt));
        return true;
    }

    return false;
}

}  // namespace proto
