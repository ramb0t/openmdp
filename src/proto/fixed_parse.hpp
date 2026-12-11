// SPDX-License-Identifier: MIT
// OpenMDP — Zero-heap, zero-float fixed-point decimal parser and std::to_chars formatters.
// Never uses strtod, sscanf, snprintf, float/double, or std::string_view::substr().

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace proto {

// Optional physical unit constraint for parse_scaled_u32().
enum class UnitKind : uint8_t {
    Any = 0,   // Accept bare number or any known V/A/W/Ohm suffix
    None = 1,  // Bare number only (no suffix allowed)
    Volt = 2,  // Bare number (default scale), V (1000), mV (1)
    Amp = 3,   // Bare number (default scale), A (1000), mA (1)
    Watt = 4,  // Bare number (default scale), W (1000), mW (1)
    Ohm = 5,   // Bare number (default scale), Ohm (1000), mOhm (1), kOhm (1000000)
    Time = 6,  // Bare number (default scale), s (1000), ms (1)
};

// ASCII helpers (locale-independent, zero libc ctype tables).
[[nodiscard]] constexpr bool is_ascii_space(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

[[nodiscard]] constexpr bool is_ascii_digit(char c) noexcept {
    return c >= '0' && c <= '9';
}

[[nodiscard]] constexpr char ascii_upper(char c) noexcept {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - ('a' - 'A')) : c;
}

[[nodiscard]] constexpr char ascii_lower(char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c;
}

// Trim leading and trailing ASCII whitespace using remove_prefix/remove_suffix (never substr).
[[nodiscard]] std::string_view trim_ws(std::string_view sv) noexcept;

// Case-insensitive ASCII comparisons.
[[nodiscard]] bool iequals(std::string_view a, std::string_view b) noexcept;
[[nodiscard]] bool istarts_with(std::string_view s, std::string_view prefix) noexcept;

// Exact zero-float unsigned decimal parser with optional unit suffix.
// Converts strings like "5", "5.0", "12.345", "0.05", "500mV", "1.2kOhm" into exact integer
// milli-units (when default_scale == 1000).
// - Rejects negative numbers, empty strings, malformed numbers, unknown/mismatched suffixes,
//   or uint32_t overflow.
// - If a recognized unit suffix is present, its multiplier (1 / 1000 / 1000000) overrides
//   default_scale so the output is always in milli-units (mV, mA, mW, mOhm).
[[nodiscard]] bool parse_scaled_u32(std::string_view sv, uint32_t default_scale,
                                    uint32_t& out,
                                    UnitKind expected_unit = UnitKind::Any) noexcept;

// Exact integer parsers (base 10, trims ASCII whitespace, rejects overflow or trailing garbage).
[[nodiscard]] bool parse_u32(std::string_view sv, uint32_t& out) noexcept;
[[nodiscard]] bool parse_i32(std::string_view sv, int32_t& out) noexcept;

// Zero-float formatters backed by std::to_chars.
// Each writes into [dst, dst + cap) without null-terminating and returns the number of bytes
// written, or 0 if cap is insufficient (leaving no out-of-bounds writes).
[[nodiscard]] size_t fmt_u32(char* dst, size_t cap, uint32_t v) noexcept;
[[nodiscard]] size_t fmt_i32(char* dst, size_t cap, int32_t v) noexcept;
[[nodiscard]] size_t fmt_u64(char* dst, size_t cap, uint64_t v) noexcept;
[[nodiscard]] size_t fmt_hex32_upper(char* dst, size_t cap, uint32_t v) noexcept;
[[nodiscard]] size_t fmt_milli_decimal(char* dst, size_t cap, uint32_t milli) noexcept;
[[nodiscard]] size_t fmt_milli_decimal_u64(char* dst, size_t cap, uint64_t milli) noexcept;
[[nodiscard]] size_t fmt_deci_decimal(char* dst, size_t cap, uint32_t deci) noexcept;

// Bounded non-owning text buffer writer for constructing SCPI/NDJSON responses without heap.
struct BufWriter {
    char* data = nullptr;
    size_t cap = 0;
    size_t len = 0;
    bool overflow = false;

    void reset(char* buf, size_t capacity) noexcept {
        data = buf;
        cap = capacity;
        len = 0;
        overflow = false;
    }

    [[nodiscard]] size_t remaining() const noexcept {
        return (len < cap) ? (cap - len) : 0u;
    }

    [[nodiscard]] std::string_view view() const noexcept {
        return std::string_view(data, len);
    }

    void put_char(char c) noexcept;
    void put_sv(std::string_view sv) noexcept;
    void put_u32(uint32_t v) noexcept;
    void put_i32(int32_t v) noexcept;
    void put_u64(uint64_t v) noexcept;
    void put_hex32_upper(uint32_t v) noexcept;
    void put_milli(uint32_t milli) noexcept;
    void put_milli_u64(uint64_t milli) noexcept;
    void put_deci(uint32_t deci) noexcept;
    void put_bool(bool b) noexcept;
};

}  // namespace proto
