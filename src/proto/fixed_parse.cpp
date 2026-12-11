// SPDX-License-Identifier: MIT
// OpenMDP — Zero-heap, zero-float fixed-point decimal parser and std::to_chars formatters.

#include "proto/fixed_parse.hpp"

#include <charconv>
#include <cstring>
#include <limits>

namespace proto {

namespace {

[[nodiscard]] bool match_unit_suffix(std::string_view suffix, UnitKind expected,
                                     uint32_t& scale_out) noexcept {
    if (suffix.empty()) {
        return false;
    }
    if (expected == UnitKind::None) {
        return false;
    }

    auto allow = [expected](UnitKind actual) noexcept -> bool {
        return expected == UnitKind::Any || expected == actual;
    };

    if (iequals(suffix, "mV")) {
        if (!allow(UnitKind::Volt)) return false;
        scale_out = 1u;
        return true;
    }
    if (iequals(suffix, "V")) {
        if (!allow(UnitKind::Volt)) return false;
        scale_out = 1000u;
        return true;
    }
    if (iequals(suffix, "mA")) {
        if (!allow(UnitKind::Amp)) return false;
        scale_out = 1u;
        return true;
    }
    if (iequals(suffix, "A")) {
        if (!allow(UnitKind::Amp)) return false;
        scale_out = 1000u;
        return true;
    }
    if (iequals(suffix, "mW")) {
        if (!allow(UnitKind::Watt)) return false;
        scale_out = 1u;
        return true;
    }
    if (iequals(suffix, "W")) {
        if (!allow(UnitKind::Watt)) return false;
        scale_out = 1000u;
        return true;
    }
    // SCPI-99 / IEEE 488.2: uppercase 'M' + OHM means Megaohm (out of 4 kOhm L1060 range -> reject!).
    // Only explicit lowercase leading 'm' ("mOhm"/"mohm") denotes milliohm.
    if (iequals(suffix, "mOhm")) {
        if (!allow(UnitKind::Ohm) || suffix.front() == 'M') return false;
        scale_out = 1u;
        return true;
    }
    if (iequals(suffix, "Ohm")) {
        if (!allow(UnitKind::Ohm)) return false;
        scale_out = 1000u;
        return true;
    }
    if (iequals(suffix, "kOhm")) {
        if (!allow(UnitKind::Ohm)) return false;
        scale_out = 1000000u;
        return true;
    }
    if (iequals(suffix, "ms")) {
        if (!allow(UnitKind::Time)) return false;
        scale_out = 1u;
        return true;
    }
    if (iequals(suffix, "s")) {
        if (!allow(UnitKind::Time)) return false;
        scale_out = 1000u;
        return true;
    }
    return false;
}

}  // namespace

std::string_view trim_ws(std::string_view sv) noexcept {
    while (!sv.empty() && is_ascii_space(sv.front())) {
        sv.remove_prefix(1u);
    }
    while (!sv.empty() && is_ascii_space(sv.back())) {
        sv.remove_suffix(1u);
    }
    return sv;
}

bool iequals(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (ascii_upper(a[i]) != ascii_upper(b[i])) {
            return false;
        }
    }
    return true;
}

bool istarts_with(std::string_view s, std::string_view prefix) noexcept {
    if (s.size() < prefix.size()) {
        return false;
    }
    for (size_t i = 0; i < prefix.size(); ++i) {
        if (ascii_upper(s[i]) != ascii_upper(prefix[i])) {
            return false;
        }
    }
    return true;
}

bool parse_scaled_u32(std::string_view sv, uint32_t default_scale,
                      uint32_t& out, UnitKind expected_unit) noexcept {
    sv = trim_ws(sv);
    if (sv.empty() || default_scale == 0u) {
        return false;
    }

    // Reject negative values; allow optional leading '+'.
    if (sv.front() == '-') {
        return false;
    }
    if (sv.front() == '+') {
        sv.remove_prefix(1u);
        if (sv.empty()) {
            return false;
        }
    }

    // Split numeric prefix (digits and at most one '.') from optional unit suffix.
    size_t num_end = 0;
    size_t dot_pos = std::string_view::npos;
    size_t digit_count = 0;
    while (num_end < sv.size()) {
        const char c = sv[num_end];
        if (is_ascii_digit(c)) {
            ++digit_count;
            ++num_end;
        } else if (c == '.') {
            if (dot_pos != std::string_view::npos) {
                return false;  // Multiple decimal points
            }
            dot_pos = num_end;
            ++num_end;
        } else {
            break;
        }
    }

    if (digit_count == 0u) {
        return false;
    }

    std::string_view suffix = sv;
    suffix.remove_prefix(num_end);
    suffix = trim_ws(suffix);

    uint32_t scale = default_scale;
    if (!suffix.empty()) {
        if (!match_unit_suffix(suffix, expected_unit, scale)) {
            return false;
        }
    }

    // Parse integer part in uint64_t with overflow check.
    constexpr uint64_t kMaxU32 = static_cast<uint64_t>(std::numeric_limits<uint32_t>::max());
    const size_t int_end = (dot_pos == std::string_view::npos) ? num_end : dot_pos;
    uint64_t int_part = 0;
    for (size_t i = 0; i < int_end; ++i) {
        const uint64_t d = static_cast<uint64_t>(sv[i] - '0');
        if (int_part > (kMaxU32 - d) / 10u) {
            return false;
        }
        int_part = int_part * 10u + d;
    }

    // Scale integer part.
    if (int_part > kMaxU32 / static_cast<uint64_t>(scale)) {
        return false;
    }
    uint64_t total = int_part * static_cast<uint64_t>(scale);

    // Parse fractional digits: exact integer scaling for any scale, half-up rounding on extra digits.
    if (dot_pos != std::string_view::npos) {
        uint64_t rem_weight = static_cast<uint64_t>(scale);
        bool rounded = false;
        for (size_t i = dot_pos + 1u; i < num_end; ++i) {
            const uint64_t d = static_cast<uint64_t>(sv[i] - '0');
            if (rem_weight >= 10u && (rem_weight % 10u) == 0u) {
                rem_weight /= 10u;
                const uint64_t add = d * rem_weight;
                if (total > kMaxU32 - add) {
                    return false;
                }
                total += add;
            } else if (!rounded) {
                // First digit beyond unit resolution: round half-up.
                rounded = true;
                if (d >= 5u) {
                    if (total == kMaxU32) {
                        return false;
                    }
                    total += 1u;
                }
            }
            // Remaining digits were already verified as ASCII digits above.
        }
    }

    if (total > kMaxU32) {
        return false;
    }
    out = static_cast<uint32_t>(total);
    return true;
}

bool parse_u32(std::string_view sv, uint32_t& out) noexcept {
    sv = trim_ws(sv);
    if (sv.empty()) {
        return false;
    }
    if (sv.front() == '+') {
        sv.remove_prefix(1u);
        if (sv.empty()) {
            return false;
        }
    }
    if (sv.front() == '-') {
        return false;
    }

    uint64_t val = 0;
    constexpr uint64_t kMaxU32 = static_cast<uint64_t>(std::numeric_limits<uint32_t>::max());
    for (char c : sv) {
        if (!is_ascii_digit(c)) {
            return false;
        }
        const uint64_t d = static_cast<uint64_t>(c - '0');
        if (val > (kMaxU32 - d) / 10u) {
            return false;
        }
        val = val * 10u + d;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

bool parse_i32(std::string_view sv, int32_t& out) noexcept {
    sv = trim_ws(sv);
    if (sv.empty()) {
        return false;
    }

    bool neg = false;
    if (sv.front() == '-') {
        neg = true;
        sv.remove_prefix(1u);
    } else if (sv.front() == '+') {
        sv.remove_prefix(1u);
    }
    if (sv.empty()) {
        return false;
    }

    constexpr uint64_t kMaxPos = static_cast<uint64_t>(std::numeric_limits<int32_t>::max());
    constexpr uint64_t kMaxNeg = kMaxPos + 1u;
    const uint64_t limit = neg ? kMaxNeg : kMaxPos;

    uint64_t val = 0;
    for (char c : sv) {
        if (!is_ascii_digit(c)) {
            return false;
        }
        const uint64_t d = static_cast<uint64_t>(c - '0');
        if (val > (limit - d) / 10u) {
            return false;
        }
        val = val * 10u + d;
    }

    if (neg) {
        if (val == kMaxNeg) {
            out = std::numeric_limits<int32_t>::min();
        } else {
            out = -static_cast<int32_t>(val);
        }
    } else {
        out = static_cast<int32_t>(val);
    }
    return true;
}

size_t fmt_u32(char* dst, size_t cap, uint32_t v) noexcept {
    if (!dst || cap == 0u) {
        return 0u;
    }
    const auto res = std::to_chars(dst, dst + cap, v);
    if (res.ec != std::errc{}) {
        return 0u;
    }
    return static_cast<size_t>(res.ptr - dst);
}

size_t fmt_i32(char* dst, size_t cap, int32_t v) noexcept {
    if (!dst || cap == 0u) {
        return 0u;
    }
    const auto res = std::to_chars(dst, dst + cap, v);
    if (res.ec != std::errc{}) {
        return 0u;
    }
    return static_cast<size_t>(res.ptr - dst);
}

size_t fmt_u64(char* dst, size_t cap, uint64_t v) noexcept {
    if (!dst || cap == 0u) {
        return 0u;
    }
    const auto res = std::to_chars(dst, dst + cap, v);
    if (res.ec != std::errc{}) {
        return 0u;
    }
    return static_cast<size_t>(res.ptr - dst);
}

size_t fmt_hex32_upper(char* dst, size_t cap, uint32_t v) noexcept {
    if (!dst || cap < 8u) {
        return 0u;
    }
    static constexpr char kHex[16] = {
        '0', '1', '2', '3', '4', '5', '6', '7',
        '8', '9', 'A', 'B', 'C', 'D', 'E', 'F',
    };
    for (int i = 7; i >= 0; --i) {
        dst[i] = kHex[v & 0xFu];
        v >>= 4u;
    }
    return 8u;
}

size_t fmt_milli_decimal(char* dst, size_t cap, uint32_t milli) noexcept {
    if (!dst || cap < 5u) {
        return 0u;
    }
    const uint32_t whole = milli / 1000u;
    const uint32_t frac = milli % 1000u;
    const size_t n = fmt_u32(dst, cap - 4u, whole);
    if (n == 0u) {
        return 0u;
    }
    dst[n + 0u] = '.';
    dst[n + 1u] = static_cast<char>('0' + (frac / 100u));
    dst[n + 2u] = static_cast<char>('0' + ((frac / 10u) % 10u));
    dst[n + 3u] = static_cast<char>('0' + (frac % 10u));
    return n + 4u;
}

size_t fmt_milli_decimal_u64(char* dst, size_t cap, uint64_t milli) noexcept {
    if (!dst || cap < 5u) {
        return 0u;
    }
    const uint64_t whole = milli / 1000ull;
    const uint32_t frac = static_cast<uint32_t>(milli % 1000ull);
    const size_t n = fmt_u64(dst, cap - 4u, whole);
    if (n == 0u) {
        return 0u;
    }
    dst[n + 0u] = '.';
    dst[n + 1u] = static_cast<char>('0' + (frac / 100u));
    dst[n + 2u] = static_cast<char>('0' + ((frac / 10u) % 10u));
    dst[n + 3u] = static_cast<char>('0' + (frac % 10u));
    return n + 4u;
}

size_t fmt_deci_decimal(char* dst, size_t cap, uint32_t deci) noexcept {
    if (!dst || cap < 3u) {
        return 0u;
    }
    const uint32_t whole = deci / 10u;
    const uint32_t frac = deci % 10u;
    const size_t n = fmt_u32(dst, cap - 2u, whole);
    if (n == 0u) {
        return 0u;
    }
    dst[n + 0u] = '.';
    dst[n + 1u] = static_cast<char>('0' + frac);
    return n + 2u;
}

void BufWriter::put_char(char c) noexcept {
    if (!data || len >= cap) {
        overflow = true;
        return;
    }
    data[len++] = c;
}

void BufWriter::put_sv(std::string_view sv) noexcept {
    if (sv.empty()) {
        return;
    }
    if (!data || sv.size() > remaining()) {
        overflow = true;
        return;
    }
    std::memcpy(data + len, sv.data(), sv.size());
    len += sv.size();
}

void BufWriter::put_u32(uint32_t v) noexcept {
    const size_t n = fmt_u32(data ? (data + len) : nullptr, remaining(), v);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_i32(int32_t v) noexcept {
    const size_t n = fmt_i32(data ? (data + len) : nullptr, remaining(), v);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_u64(uint64_t v) noexcept {
    const size_t n = fmt_u64(data ? (data + len) : nullptr, remaining(), v);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_hex32_upper(uint32_t v) noexcept {
    const size_t n = fmt_hex32_upper(data ? (data + len) : nullptr, remaining(), v);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_milli(uint32_t milli) noexcept {
    const size_t n = fmt_milli_decimal(data ? (data + len) : nullptr, remaining(), milli);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_milli_u64(uint64_t milli) noexcept {
    const size_t n = fmt_milli_decimal_u64(data ? (data + len) : nullptr, remaining(), milli);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_deci(uint32_t deci) noexcept {
    const size_t n = fmt_deci_decimal(data ? (data + len) : nullptr, remaining(), deci);
    if (n == 0u) {
        overflow = true;
        return;
    }
    len += n;
}

void BufWriter::put_bool(bool b) noexcept {
    put_sv(b ? "true" : "false");
}

}  // namespace proto
