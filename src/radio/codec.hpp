// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room Si24R1 2.4 GHz radio protocol codec (P905, P906, L1060).
// Pure integer arithmetic (zero float/double, zero heap, zero RTTI/exceptions).

#pragma once

#include <cstddef>
#include <cstdint>

#include "radio/slot_state.hpp"

namespace radio {

inline constexpr size_t kPacketSize = 32;
inline constexpr uint8_t kMaxPayloadLen = 29;
inline constexpr uint8_t kMinRfChannel = 5;
inline constexpr uint8_t kMaxRfChannel = 78;
inline constexpr uint8_t kPairRfChannel = 78;  // 0x4E (2478 MHz) broadcast pairing channel
inline constexpr uint8_t kPairBroadcastAddr[5] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};

// Wire command bytes (packet byte [0]).
inline constexpr uint8_t kCmdPairBeacon = 0x05;
inline constexpr uint8_t kCmdPairAssign = 0x06;
inline constexpr uint8_t kCmdPsuPoll    = 0x07;
inline constexpr uint8_t kCmdPsuWave    = 0x08;
inline constexpr uint8_t kCmdInfoQuery  = 0x09;
inline constexpr uint8_t kCmdLoadPoll   = 0x0A;

// Supported control registers (packet byte [8]).
// Registers 0x0F..0x13 (stock L1060 test triggers) are intentionally excluded and rejected.
enum class CtrlReg : uint8_t {
    Current    = 0x02,  // P905 BCD4 mA; P906/L1060 BCD5 mA
    Voltage    = 0x03,  // P905/P906/L1060 BCD5 mV
    LoadMode   = 0x0B,  // L1060 u8: 0=CC, 1=CV, 2=CR, 3=CP
    Output     = 0x0C,  // All u8: 0=OFF, 1=ON
    Resistance = 0x0D,  // L1060 24-bit BE mOhm
    Power      = 0x0E,  // L1060 BCD6 mW
};

struct SampleVI {
    uint16_t v_mv = 0;
    uint16_t i_ma = 0;
};

struct PsuCal {
    uint16_t v_off = 0;
    uint16_t v_gain = 0;
    uint16_t i_off = 0;
    uint16_t i_gain = 0;
};

struct InfoReply09 {
    uint8_t uid[4]{};
    uint8_t error_flag = 0;
    ModuleType type = ModuleType::Unknown;
    bool has_cal = false;
    PsuCal cal{};
};

struct PairRequest05 {
    uint8_t uid[4]{};
};

struct PairAck06 {
    uint8_t status[2]{};
    ModuleType type = ModuleType::Unknown;
    bool legacy_p905 = false;  // True when len == 0x02 (no explicit type byte)
};

struct PsuTelemetry07 {
    uint8_t error_flag = 0;
    bool locked = false;
    uint16_t temp_dc = 0;  // 0.1 degC
    uint8_t raw_mode = 0;
    OperatingMode mode = OperatingMode::Off;
    bool output_on = false;
    uint16_t vin_mv = 0;
    uint16_t iin_ma = 0;
    SampleVI samples[4]{};  // Chronological; samples[3] is newest
    bool has_echo = false;
    bool is_p906_echo = false;  // True when len == 0x1C (BCD5 current)
    uint16_t set_mv = 0;
    uint16_t set_ma = 0;
};

struct L1060Telemetry0A {
    uint8_t error_flag = 0;
    bool locked = false;
    uint16_t temp_dc = 0;  // 0.1 degC
    LoadMode load_mode = LoadMode::CC;
    OperatingMode mode = OperatingMode::Off;
    bool output_on = false;
    uint16_t vin_mv = 0;
    uint16_t aux_ma = 0;   // Bytes [10..11] (compat alias for max_ma)
    uint16_t aux_mv = 0;   // Bytes [12..14] (compat alias for max_mv)
    uint16_t max_ma = 0;   // L1060 hardware max current limit (bytes [10..11], BCD4, mA)
    uint16_t max_mv = 0;   // L1060 hardware max voltage limit (bytes [12..14], BCD5, mV)
    SampleVI samples[2]{}; // Chronological; samples[1] is newest
    bool has_echo = false;
    uint8_t echo_reg = 0;     // 0x02, 0x03, 0x0D, or 0x0E
    uint32_t echo_value = 0;  // mA / mV / mOhm / mW per echo_reg
};

// Frame checksum: XOR(buf[0..count-1]) ^ 0x88.
[[nodiscard]] uint8_t xor88(const uint8_t* buf, size_t count) noexcept;

// True iff pkt[1] <= 29 and xor88(pkt, pkt[1] + 2) == pkt[pkt[1] + 2].
[[nodiscard]] bool validate_frame(const uint8_t pkt[kPacketSize]) noexcept;

// Packed big-endian BCD helpers.
void encode_bcd4(uint16_t value, uint8_t out[2]) noexcept;
void encode_bcd5(uint32_t value, uint8_t out[3]) noexcept;
void encode_bcd6(uint32_t value, uint8_t out[3]) noexcept;

[[nodiscard]] uint16_t decode_bcd4(uint8_t b0, uint8_t b1) noexcept;
[[nodiscard]] uint32_t decode_bcd5(uint8_t b0, uint8_t b1, uint8_t b2) noexcept;
[[nodiscard]] uint32_t decode_bcd6(uint8_t b0, uint8_t b1, uint8_t b2) noexcept;

// Exact integer 64-bit fixed-point PSU raw 12-bit ADC conversion.
// v_mv = round(((v12 << 4) - v_off) * v_gain / 100000)
// i_ma = round(((i12 << 2) - i_off) * i_gain * (type==P906 ? 2 : 1) / 100000)
[[nodiscard]] SampleVI convert_psu_raw_sample(uint16_t v12, uint16_t i12,
                                              const PsuCal& cal,
                                              ModuleType type) noexcept;

// TX frame builders (always zero-pad unused bytes to 32 bytes and append xor88).
void build_pair_beacon_05(uint8_t out_pkt[kPacketSize]) noexcept;

[[nodiscard]] bool build_pair_assign_06(uint8_t out_pkt[kPacketSize],
                                        const uint8_t slot_addr[5],
                                        uint8_t rf_ch) noexcept;

void build_info_query_09(uint8_t out_pkt[kPacketSize], const uint8_t uid[4],
                         uint8_t slot, bool selected, uint16_t color_rgb565) noexcept;

void build_poll_07_0a(uint8_t out_pkt[kPacketSize], ModuleType type,
                      const uint8_t uid[4], uint8_t slot, bool selected) noexcept;

// Builds a control TLV frame for registers 0x02/0x03/0x0B/0x0C/0x0D/0x0E only.
// Returns false (and leaves out_pkt zeroed) for disallowed registers (0x0F..0x13),
// unsupported module/register combinations, or out-of-range values.
[[nodiscard]] bool build_ctrl_frame(uint8_t out_pkt[kPacketSize], ModuleType type,
                                    const uint8_t uid[4], uint8_t slot, bool selected,
                                    CtrlReg reg, uint32_t value) noexcept;

// RX frame parsers (validate cmd, len, and xor88 checksum).
[[nodiscard]] bool parse_pair_request_05(const uint8_t pkt[kPacketSize],
                                         PairRequest05& out) noexcept;

[[nodiscard]] bool parse_pair_ack_06(const uint8_t pkt[kPacketSize],
                                     PairAck06& out) noexcept;

[[nodiscard]] bool parse_info_09(const uint8_t pkt[kPacketSize], InfoReply09& out) noexcept;

[[nodiscard]] bool parse_psu_07(const uint8_t pkt[kPacketSize], const PsuCal& cal,
                                ModuleType type, PsuTelemetry07& out) noexcept;

[[nodiscard]] bool parse_l1060_0a(const uint8_t pkt[kPacketSize],
                                  L1060Telemetry0A& out) noexcept;

}  // namespace radio
