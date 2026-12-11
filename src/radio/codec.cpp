// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room Si24R1 2.4 GHz radio protocol codec implementation.

#include "radio/codec.hpp"

#include <cstring>

namespace radio {

namespace {

[[nodiscard]] constexpr ModuleType module_type_from_u8(uint8_t raw) noexcept {
    switch (raw) {
        case 1u:  return ModuleType::P905;
        case 2u:  return ModuleType::P906;
        case 3u:  return ModuleType::L1060;
        default:  return ModuleType::Unknown;
    }
}

[[nodiscard]] constexpr uint16_t read_u16_be(const uint8_t* p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

[[nodiscard]] constexpr uint16_t clamp_u16(uint64_t v) noexcept {
    return (v > 65535u) ? 65535u : static_cast<uint16_t>(v);
}

[[nodiscard]] constexpr OperatingMode load_mode_to_operating(LoadMode lm) noexcept {
    switch (lm) {
        case LoadMode::CC: return OperatingMode::CC;
        case LoadMode::CV: return OperatingMode::CV;
        case LoadMode::CR: return OperatingMode::CR;
        case LoadMode::CP: return OperatingMode::CP;
        default:           return OperatingMode::CC;
    }
}

}  // namespace

uint8_t xor88(const uint8_t* buf, size_t count) noexcept {
    uint8_t acc = 0;
    for (size_t i = 0; i < count; ++i) {
        acc ^= buf[i];
    }
    return static_cast<uint8_t>(acc ^ 0x88u);
}

bool validate_frame(const uint8_t pkt[kPacketSize]) noexcept {
    const uint8_t len = pkt[1];
    if (len > kMaxPayloadLen) {
        return false;
    }
    const size_t chk_idx = static_cast<size_t>(len) + 2u;
    return xor88(pkt, chk_idx) == pkt[chk_idx];
}

void encode_bcd4(uint16_t value, uint8_t out[2]) noexcept {
    if (value > 9999u) {
        value = 9999u;
    }
    const uint8_t d3 = static_cast<uint8_t>((value / 1000u) % 10u);
    const uint8_t d2 = static_cast<uint8_t>((value / 100u) % 10u);
    const uint8_t d1 = static_cast<uint8_t>((value / 10u) % 10u);
    const uint8_t d0 = static_cast<uint8_t>(value % 10u);
    out[0] = static_cast<uint8_t>((d3 << 4) | d2);
    out[1] = static_cast<uint8_t>((d1 << 4) | d0);
}

void encode_bcd5(uint32_t value, uint8_t out[3]) noexcept {
    if (value > 99999u) {
        value = 99999u;
    }
    const uint8_t d4 = static_cast<uint8_t>((value / 10000u) % 10u);
    const uint8_t d3 = static_cast<uint8_t>((value / 1000u) % 10u);
    const uint8_t d2 = static_cast<uint8_t>((value / 100u) % 10u);
    const uint8_t d1 = static_cast<uint8_t>((value / 10u) % 10u);
    const uint8_t d0 = static_cast<uint8_t>(value % 10u);
    out[0] = d4;
    out[1] = static_cast<uint8_t>((d3 << 4) | d2);
    out[2] = static_cast<uint8_t>((d1 << 4) | d0);
}

void encode_bcd6(uint32_t value, uint8_t out[3]) noexcept {
    if (value > 999999u) {
        value = 999999u;
    }
    const uint8_t d5 = static_cast<uint8_t>((value / 100000u) % 10u);
    const uint8_t d4 = static_cast<uint8_t>((value / 10000u) % 10u);
    const uint8_t d3 = static_cast<uint8_t>((value / 1000u) % 10u);
    const uint8_t d2 = static_cast<uint8_t>((value / 100u) % 10u);
    const uint8_t d1 = static_cast<uint8_t>((value / 10u) % 10u);
    const uint8_t d0 = static_cast<uint8_t>(value % 10u);
    out[0] = static_cast<uint8_t>((d5 << 4) | d4);
    out[1] = static_cast<uint8_t>((d3 << 4) | d2);
    out[2] = static_cast<uint8_t>((d1 << 4) | d0);
}

uint16_t decode_bcd4(uint8_t b0, uint8_t b1) noexcept {
    return static_cast<uint16_t>(
        static_cast<uint32_t>(b0 >> 4) * 1000u +
        static_cast<uint32_t>(b0 & 0x0Fu) * 100u +
        static_cast<uint32_t>(b1 >> 4) * 10u +
        static_cast<uint32_t>(b1 & 0x0Fu));
}

uint32_t decode_bcd5(uint8_t b0, uint8_t b1, uint8_t b2) noexcept {
    return static_cast<uint32_t>(b0) * 10000u +
           static_cast<uint32_t>(b1 >> 4) * 1000u +
           static_cast<uint32_t>(b1 & 0x0Fu) * 100u +
           static_cast<uint32_t>(b2 >> 4) * 10u +
           static_cast<uint32_t>(b2 & 0x0Fu);
}

uint32_t decode_bcd6(uint8_t b0, uint8_t b1, uint8_t b2) noexcept {
    return static_cast<uint32_t>(b0 >> 4) * 100000u +
           static_cast<uint32_t>(b0 & 0x0Fu) * 10000u +
           static_cast<uint32_t>(b1 >> 4) * 1000u +
           static_cast<uint32_t>(b1 & 0x0Fu) * 100u +
           static_cast<uint32_t>(b2 >> 4) * 10u +
           static_cast<uint32_t>(b2 & 0x0Fu);
}

SampleVI convert_psu_raw_sample(uint16_t v12, uint16_t i12,
                                const PsuCal& cal,
                                ModuleType type) noexcept {
    SampleVI out{};

    const uint32_t v_scaled = static_cast<uint32_t>(v12) << 4;
    if (v_scaled > cal.v_off) {
        const uint64_t num =
            static_cast<uint64_t>(v_scaled - cal.v_off) * static_cast<uint64_t>(cal.v_gain) +
            50000u;
        out.v_mv = clamp_u16(num / 100000u);
    }

    const uint32_t i_scaled = static_cast<uint32_t>(i12) << 2;
    if (i_scaled > cal.i_off) {
        uint64_t prod =
            static_cast<uint64_t>(i_scaled - cal.i_off) * static_cast<uint64_t>(cal.i_gain);
        if (type == ModuleType::P906) {
            prod *= 2u;
        }
        out.i_ma = clamp_u16((prod + 50000u) / 100000u);
    }

    return out;
}

void build_pair_beacon_05(uint8_t out_pkt[kPacketSize]) noexcept {
    std::memset(out_pkt, 0, kPacketSize);
    out_pkt[0] = kCmdPairBeacon;
    out_pkt[1] = 0x01u;
    out_pkt[2] = 0x4Du;  // 'M'
    out_pkt[3] = xor88(out_pkt, 3u);  // 0xC1
}

bool build_pair_assign_06(uint8_t out_pkt[kPacketSize], const uint8_t slot_addr[5],
                          uint8_t rf_ch) noexcept {
    std::memset(out_pkt, 0, kPacketSize);
    if (slot_addr == nullptr || rf_ch < kMinRfChannel || rf_ch > kMaxRfChannel) {
        return false;
    }
    bool all_zero = true;
    bool all_ff = true;
    for (size_t i = 0; i < 5u; ++i) {
        if (slot_addr[i] != 0x00u) {
            all_zero = false;
        }
        if (slot_addr[i] != 0xFFu) {
            all_ff = false;
        }
    }
    if (all_zero || all_ff) {
        return false;
    }

    out_pkt[0] = kCmdPairAssign;
    out_pkt[1] = 0x06u;
    std::memcpy(&out_pkt[2], slot_addr, 5u);
    out_pkt[7] = rf_ch;
    out_pkt[8] = xor88(out_pkt, 8u);
    return true;
}

void build_info_query_09(uint8_t out_pkt[kPacketSize], const uint8_t uid[4],
                         uint8_t slot, bool selected, uint16_t color_rgb565) noexcept {
    std::memset(out_pkt, 0, kPacketSize);
    out_pkt[0] = kCmdInfoQuery;
    out_pkt[1] = 0x08u;
    out_pkt[2] = uid[0];
    out_pkt[3] = uid[1];
    out_pkt[4] = uid[2];
    out_pkt[5] = uid[3];
    out_pkt[6] = slot;
    out_pkt[7] = selected ? 1u : 0u;
    out_pkt[8] = static_cast<uint8_t>((color_rgb565 >> 8) & 0xFFu);
    out_pkt[9] = static_cast<uint8_t>(color_rgb565 & 0xFFu);
    out_pkt[10] = xor88(out_pkt, 10u);
}

void build_poll_07_0a(uint8_t out_pkt[kPacketSize], ModuleType type,
                      const uint8_t uid[4], uint8_t slot, bool selected) noexcept {
    std::memset(out_pkt, 0, kPacketSize);
    out_pkt[0] = (type == ModuleType::L1060) ? kCmdLoadPoll : kCmdPsuPoll;
    out_pkt[1] = 0x06u;
    out_pkt[2] = uid[0];
    out_pkt[3] = uid[1];
    out_pkt[4] = uid[2];
    out_pkt[5] = uid[3];
    out_pkt[6] = slot;
    out_pkt[7] = selected ? 1u : 0u;
    out_pkt[8] = xor88(out_pkt, 8u);
}

bool build_ctrl_frame(uint8_t out_pkt[kPacketSize], ModuleType type,
                      const uint8_t uid[4], uint8_t slot, bool selected,
                      CtrlReg reg, uint32_t value) noexcept {
    std::memset(out_pkt, 0, kPacketSize);
    if (type == ModuleType::Unknown || slot >= kNumSlots) {
        return false;
    }

    const uint8_t cmd = (type == ModuleType::L1060) ? kCmdLoadPoll : kCmdPsuPoll;
    uint8_t vlen = 0;

    switch (reg) {
        case CtrlReg::Current:
            if (type == ModuleType::P905) {
                if (value > 5000u) {
                    return false;
                }
                vlen = 0x02u;
                encode_bcd4(static_cast<uint16_t>(value), &out_pkt[10]);
            } else if (type == ModuleType::P906) {
                if (value > 10000u) {
                    return false;
                }
                vlen = 0x03u;
                encode_bcd5(value, &out_pkt[10]);
            } else {
                // L1060: 15..10000 mA
                if (value < 15u || value > 10000u) {
                    return false;
                }
                vlen = 0x03u;
                encode_bcd5(value, &out_pkt[10]);
            }
            break;

        case CtrlReg::Voltage:
            if (type == ModuleType::L1060) {
                if (value < 100u || value > 60000u) {
                    return false;
                }
            } else {
                // P905 / P906: 10..30000 mV
                if (value < 10u || value > 30000u) {
                    return false;
                }
            }
            vlen = 0x03u;
            encode_bcd5(value, &out_pkt[10]);
            break;

        case CtrlReg::LoadMode:
            if (type != ModuleType::L1060 || value > 3u) {
                return false;
            }
            vlen = 0x01u;
            out_pkt[10] = static_cast<uint8_t>(value);
            break;

        case CtrlReg::Output:
            if (value > 1u) {
                return false;
            }
            vlen = 0x01u;
            out_pkt[10] = static_cast<uint8_t>(value);
            break;

        case CtrlReg::Resistance:
            if (type != ModuleType::L1060 || value < 10u || value > 4000000u) {
                return false;
            }
            vlen = 0x03u;
            out_pkt[10] = static_cast<uint8_t>((value >> 16) & 0xFFu);
            out_pkt[11] = static_cast<uint8_t>((value >> 8) & 0xFFu);
            out_pkt[12] = static_cast<uint8_t>(value & 0xFFu);
            break;

        case CtrlReg::Power:
            if (type != ModuleType::L1060 || value < 3u || value > 100000u) {
                return false;
            }
            vlen = 0x03u;
            encode_bcd6(value, &out_pkt[10]);
            break;

        default:
            // Strictly refuse any other register (including stock L1060 test 0x0F..0x13).
            return false;
    }

    const uint8_t len = static_cast<uint8_t>(8u + vlen);
    out_pkt[0] = cmd;
    out_pkt[1] = len;
    out_pkt[2] = uid[0];
    out_pkt[3] = uid[1];
    out_pkt[4] = uid[2];
    out_pkt[5] = uid[3];
    out_pkt[6] = slot;
    out_pkt[7] = selected ? 1u : 0u;
    out_pkt[8] = static_cast<uint8_t>(reg);
    out_pkt[9] = vlen;

    const size_t chk_idx = static_cast<size_t>(len) + 2u;
    out_pkt[chk_idx] = xor88(out_pkt, chk_idx);
    return true;
}

bool parse_pair_request_05(const uint8_t pkt[kPacketSize], PairRequest05& out) noexcept {
    if (pkt[0] != kCmdPairBeacon || !validate_frame(pkt)) {
        return false;
    }
    // Module -> M01 Pair Request carries at least the 4-byte module UID at bytes [2..5].
    if (pkt[1] < 4u) {
        return false;
    }
    bool all_zero = true;
    bool all_ff = true;
    for (size_t i = 0; i < 4u; ++i) {
        if (pkt[2u + i] != 0x00u) {
            all_zero = false;
        }
        if (pkt[2u + i] != 0xFFu) {
            all_ff = false;
        }
    }
    if (all_zero || all_ff) {
        return false;
    }
    std::memcpy(out.uid, &pkt[2], 4u);
    return true;
}

bool parse_pair_ack_06(const uint8_t pkt[kPacketSize], PairAck06& out) noexcept {
    if (pkt[0] != kCmdPairAssign || !validate_frame(pkt)) {
        return false;
    }
    const uint8_t len = pkt[1];
    PairAck06 tmp{};
    if (len == 0x02u) {
        tmp.status[0] = pkt[2];
        tmp.status[1] = pkt[3];
        tmp.type = ModuleType::P905;
        tmp.legacy_p905 = true;
    } else if (len >= 0x03u) {
        tmp.status[0] = pkt[2];
        tmp.status[1] = pkt[3];
        tmp.type = module_type_from_u8(pkt[4]);
        tmp.legacy_p905 = false;
    } else {
        return false;
    }
    out = tmp;
    return true;
}

bool parse_info_09(const uint8_t pkt[kPacketSize], InfoReply09& out) noexcept {
    if (pkt[0] != kCmdInfoQuery || !validate_frame(pkt)) {
        return false;
    }

    InfoReply09 tmp{};
    tmp.uid[0] = pkt[2];
    tmp.uid[1] = pkt[3];
    tmp.uid[2] = pkt[4];
    tmp.uid[3] = pkt[5];
    tmp.error_flag = pkt[6];

    const uint8_t len = pkt[1];
    switch (len) {
        case 0x05u:
            // Legacy P905 (no cal)
            tmp.type = ModuleType::P905;
            tmp.has_cal = false;
            break;

        case 0x06u:
            // L1060 (no ADC cal)
            tmp.type = module_type_from_u8(pkt[7]);
            tmp.has_cal = false;
            break;

        case 0x0Du:
            // Legacy P905 (with cal)
            tmp.type = ModuleType::P905;
            tmp.has_cal = true;
            tmp.cal.v_off = read_u16_be(&pkt[7]);
            tmp.cal.v_gain = read_u16_be(&pkt[9]);
            tmp.cal.i_off = read_u16_be(&pkt[11]);
            tmp.cal.i_gain = read_u16_be(&pkt[13]);
            break;

        case 0x0Eu:
            // P905 / P906 (with cal + explicit type byte)
            tmp.has_cal = true;
            tmp.cal.v_off = read_u16_be(&pkt[7]);
            tmp.cal.v_gain = read_u16_be(&pkt[9]);
            tmp.cal.i_off = read_u16_be(&pkt[11]);
            tmp.cal.i_gain = read_u16_be(&pkt[13]);
            tmp.type = module_type_from_u8(pkt[15]);
            break;

        default:
            return false;
    }

    out = tmp;
    return true;
}

bool parse_psu_07(const uint8_t pkt[kPacketSize], const PsuCal& cal,
                  ModuleType type, PsuTelemetry07& out) noexcept {
    if (pkt[0] != kCmdPsuPoll || !validate_frame(pkt)) {
        return false;
    }
    const uint8_t len = pkt[1];
    if (len < 0x16u) {
        return false;
    }

    PsuTelemetry07 tmp{};
    tmp.error_flag = pkt[2];
    tmp.locked = (pkt[3] != 0u);
    tmp.temp_dc = decode_bcd4(pkt[4], pkt[5]);
    tmp.raw_mode = pkt[6];

    switch (tmp.raw_mode) {
        case 0x00u:
            tmp.mode = OperatingMode::Off;
            tmp.output_on = false;
            break;
        case 0x01u:
            tmp.mode = OperatingMode::CC;
            tmp.output_on = true;
            break;
        case 0x02u:
            tmp.mode = OperatingMode::CV;
            tmp.output_on = true;
            break;
        case 0x03u:
            tmp.mode = OperatingMode::On;
            tmp.output_on = true;
            break;
        case 0xFFu:
            tmp.mode = OperatingMode::Error;
            tmp.output_on = false;
            break;
        default:
            tmp.mode = OperatingMode::On;
            tmp.output_on = true;
            break;
    }

    tmp.vin_mv = clamp_u16(decode_bcd5(pkt[7], pkt[8], pkt[9]));
    tmp.iin_ma = decode_bcd4(pkt[10], pkt[11]);

    // Determine effective type for P906 x2 current scaling if caller passed Unknown.
    const ModuleType eff_type =
        (type == ModuleType::Unknown && len == 0x1Cu) ? ModuleType::P906 : type;

    // 4 packed 3-byte 12-bit (v_raw, i_raw) samples at bytes 0x0C..0x17.
    for (size_t k = 0; k < 4u; ++k) {
        const uint8_t* s = &pkt[12u + k * 3u];
        const uint16_t v12 = static_cast<uint16_t>((static_cast<uint16_t>(s[0]) << 4) |
                                                   static_cast<uint16_t>(s[1] >> 4));
        const uint16_t i12 = static_cast<uint16_t>((static_cast<uint16_t>(s[1] & 0x0Fu) << 8) |
                                                   static_cast<uint16_t>(s[2]));
        tmp.samples[k] = convert_psu_raw_sample(v12, i12, cal, eff_type);
    }

    if (len >= 0x1Bu) {
        tmp.has_echo = true;
        tmp.set_mv = clamp_u16(decode_bcd5(pkt[24], pkt[25], pkt[26]));
        if (len == 0x1Cu) {
            tmp.is_p906_echo = true;
            tmp.set_ma = clamp_u16(decode_bcd5(pkt[27], pkt[28], pkt[29]));
        } else {
            tmp.is_p906_echo = false;
            tmp.set_ma = decode_bcd4(pkt[27], pkt[28]);
        }
    }

    out = tmp;
    return true;
}

bool parse_l1060_0a(const uint8_t pkt[kPacketSize], L1060Telemetry0A& out) noexcept {
    if (pkt[0] != kCmdLoadPoll || !validate_frame(pkt)) {
        return false;
    }
    const uint8_t len = pkt[1];
    if (len < 0x17u) {
        return false;
    }

    L1060Telemetry0A tmp{};
    tmp.error_flag = pkt[2];
    tmp.locked = (pkt[3] != 0u);
    tmp.temp_dc = decode_bcd4(pkt[4], pkt[5]);

    const uint8_t mode_nib = static_cast<uint8_t>((pkt[6] >> 4) & 0x0Fu);
    const uint8_t out_nib = static_cast<uint8_t>(pkt[6] & 0x0Fu);
    tmp.load_mode = (mode_nib <= 3u) ? static_cast<LoadMode>(mode_nib) : LoadMode::CC;
    tmp.output_on = (out_nib != 0u);
    tmp.mode = tmp.output_on ? load_mode_to_operating(tmp.load_mode) : OperatingMode::Off;

    tmp.vin_mv = clamp_u16(decode_bcd5(pkt[7], pkt[8], pkt[9]));
    tmp.aux_ma = decode_bcd4(pkt[10], pkt[11]);
    tmp.aux_mv = clamp_u16(decode_bcd5(pkt[12], pkt[13], pkt[14]));
    tmp.max_ma = tmp.aux_ma;
    tmp.max_mv = tmp.aux_mv;

    // 2 x 5-byte pre-calibrated binary-decimal samples at 0x0F..0x18.
    for (size_t k = 0; k < 2u; ++k) {
        const uint8_t* s = &pkt[15u + k * 5u];
        const uint32_t v_mv = static_cast<uint32_t>(s[0]) * 1000u +
                              static_cast<uint32_t>(s[1]) * 10u +
                              static_cast<uint32_t>(s[2] / 10u);
        const uint32_t i_ma = static_cast<uint32_t>(s[2] % 10u) * 10000u +
                              static_cast<uint32_t>(s[3]) * 100u +
                              static_cast<uint32_t>(s[4]);
        tmp.samples[k].v_mv = clamp_u16(v_mv);
        tmp.samples[k].i_ma = clamp_u16(i_ma);
    }

    // Optional cycling setpoint echo TLV at bytes [25..29] when len >= 0x1C.
    if (len >= 0x1Cu && pkt[26] == 0x03u) {
        const uint8_t reg = pkt[25];
        switch (reg) {
            case static_cast<uint8_t>(CtrlReg::Current):
                tmp.has_echo = true;
                tmp.echo_reg = reg;
                tmp.echo_value = decode_bcd5(pkt[27], pkt[28], pkt[29]);
                break;
            case static_cast<uint8_t>(CtrlReg::Voltage):
                tmp.has_echo = true;
                tmp.echo_reg = reg;
                tmp.echo_value = decode_bcd5(pkt[27], pkt[28], pkt[29]);
                break;
            case static_cast<uint8_t>(CtrlReg::Resistance):
                tmp.has_echo = true;
                tmp.echo_reg = reg;
                tmp.echo_value = (static_cast<uint32_t>(pkt[27]) << 16) |
                                 (static_cast<uint32_t>(pkt[28]) << 8) |
                                 static_cast<uint32_t>(pkt[29]);
                break;
            case static_cast<uint8_t>(CtrlReg::Power):
                tmp.has_echo = true;
                tmp.echo_reg = reg;
                tmp.echo_value = decode_bcd6(pkt[27], pkt[28], pkt[29]);
                break;
            default:
                break;
        }
    }

    out = tmp;
    return true;
}

}  // namespace radio
