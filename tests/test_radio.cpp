// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit tests for Si24R1 codec, read-only FAT/pairing loader,
// SlotManager poll lifecycle, and desired-state reconciler.

#include "radio/codec.hpp"
#include "radio/pairing.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_radio.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>
#include <vector>

namespace {

int g_radio_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_radio_failures;
    }
}

#define RCHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

void test_xor88_and_bcd() {
    // Pairing beacon 0x05, len=0x01, 'M'(0x4D) -> chk = 0x05^0x01^0x4D^0x88 = 0xC1
    uint8_t pkt[32]{};
    pkt[0] = 0x05u;
    pkt[1] = 0x01u;
    pkt[2] = 0x4Du;
    pkt[3] = radio::xor88(pkt, 3u);
    RCHECK(pkt[3] == 0xC1u);
    RCHECK(radio::validate_frame(pkt));

    // Corrupted checksum fails
    pkt[3] ^= 0x01u;
    RCHECK(!radio::validate_frame(pkt));

    // Oversized length (> 29) fails
    pkt[1] = 30u;
    RCHECK(!radio::validate_frame(pkt));

    // BCD4 round-trips
    uint8_t b2[2]{};
    for (uint16_t v : {uint16_t{0}, uint16_t{7}, uint16_t{275}, uint16_t{5000}, uint16_t{9999}}) {
        radio::encode_bcd4(v, b2);
        RCHECK(radio::decode_bcd4(b2[0], b2[1]) == v);
    }
    radio::encode_bcd4(275u, b2);
    RCHECK(b2[0] == 0x02u && b2[1] == 0x75u);

    // BCD5 round-trips
    uint8_t b3[3]{};
    for (uint32_t v : {0u, 10u, 5000u, 12050u, 30000u, 60000u, 99999u}) {
        radio::encode_bcd5(v, b3);
        RCHECK(radio::decode_bcd5(b3[0], b3[1], b3[2]) == v);
    }
    radio::encode_bcd5(12050u, b3);
    RCHECK(b3[0] == 0x01u && b3[1] == 0x20u && b3[2] == 0x50u);

    // BCD6 round-trips
    for (uint32_t v : {0u, 3u, 15000u, 100000u, 999999u}) {
        radio::encode_bcd6(v, b3);
        RCHECK(radio::decode_bcd6(b3[0], b3[1], b3[2]) == v);
    }
    radio::encode_bcd6(100000u, b3);
    RCHECK(b3[0] == 0x10u && b3[1] == 0x00u && b3[2] == 0x00u);
}

void test_info_09_and_psu_07_codec() {
    // 1. Parse 0x09 (len=0x0E) for P906 with cal
    uint8_t info_pkt[32]{};
    info_pkt[0] = 0x09u;
    info_pkt[1] = 0x0Eu;
    info_pkt[2] = 0xAAu; info_pkt[3] = 0xBBu; info_pkt[4] = 0xCCu; info_pkt[5] = 0xDDu;
    info_pkt[6] = 0x00u;
    info_pkt[7] = 0x00u; info_pkt[8] = 0xC8u;   // v_off = 200
    info_pkt[9] = 0xC3u; info_pkt[10] = 0x50u;  // v_gain = 50000
    info_pkt[11] = 0x00u; info_pkt[12] = 0x28u; // i_off = 40
    info_pkt[13] = 0x9Cu; info_pkt[14] = 0x40u; // i_gain = 40000
    info_pkt[15] = 0x02u;                       // P906
    info_pkt[16] = radio::xor88(info_pkt, 16u);

    radio::InfoReply09 info{};
    RCHECK(radio::parse_info_09(info_pkt, info));
    RCHECK(info.type == radio::ModuleType::P906);
    RCHECK(info.has_cal);
    RCHECK(info.uid[0] == 0xAAu && info.uid[3] == 0xDDu);
    RCHECK(info.cal.v_off == 200u && info.cal.v_gain == 50000u);
    RCHECK(info.cal.i_off == 40u && info.cal.i_gain == 40000u);

    // 2. Parse 0x09 (len=0x06) for L1060
    uint8_t l_info[32]{};
    l_info[0] = 0x09u;
    l_info[1] = 0x06u;
    l_info[2] = 0x01u; l_info[3] = 0x02u; l_info[4] = 0x03u; l_info[5] = 0x04u;
    l_info[6] = 0x00u;
    l_info[7] = 0x03u;  // L1060
    l_info[8] = radio::xor88(l_info, 8u);
    radio::InfoReply09 l_parsed{};
    RCHECK(radio::parse_info_09(l_info, l_parsed));
    RCHECK(l_parsed.type == radio::ModuleType::L1060);
    RCHECK(!l_parsed.has_cal);

    // 3. PSU 12-bit ADC conversion: P905 vs P906 (I * 2) and clamp-to-zero
    const radio::PsuCal cal{200u, 50000u, 40u, 40000u};
    // v12 = 638 -> v_scaled = 10208 -> (10208 - 200)*50000 / 100000 = 5004 mV
    // i12 = 760 -> i_scaled = 3040 -> (3040 - 40)*40000 / 100000 = 1200 mA (P905), 2400 mA (P906)
    const auto s_p905 = radio::convert_psu_raw_sample(638u, 760u, cal, radio::ModuleType::P905);
    const auto s_p906 = radio::convert_psu_raw_sample(638u, 760u, cal, radio::ModuleType::P906);
    RCHECK(s_p905.v_mv == 5004u);
    RCHECK(s_p905.i_ma == 1200u);
    RCHECK(s_p906.v_mv == 5004u);
    RCHECK(s_p906.i_ma == 2400u);  // Exact x2 current scale on P906!

    // High P906 current near 10 A: i12 = 3135 -> i_scaled=12540 -> (12500*40000*2)/100000 = 10000 mA
    const auto s_p906_10a = radio::convert_psu_raw_sample(1000u, 3135u, cal, radio::ModuleType::P906);
    RCHECK(s_p906_10a.i_ma == 10000u);

    // Below offset clamps to 0 (no unsigned underflow!)
    const auto s_zero = radio::convert_psu_raw_sample(5u, 5u, cal, radio::ModuleType::P905);
    RCHECK(s_zero.v_mv == 0u && s_zero.i_ma == 0u);

    // 4. Parse full 0x07 P905 (len=0x1B) and P906 (len=0x1C) telemetry frames
    auto build_and_check_07 = [&](radio::ModuleType type, uint8_t len, uint16_t set_ma) {
        uint8_t p[32]{};
        p[0] = 0x07u;
        p[1] = len;
        p[2] = 0u;      // ok
        p[3] = 1u;      // locked
        radio::encode_bcd4(325u, &p[4]);     // 32.5 C
        p[6] = 0x02u;                        // CV
        radio::encode_bcd5(19850u, &p[7]);   // Vin 19.85V
        radio::encode_bcd4(610u, &p[10]);    // Iin 610mA
        // Put sample (v12=638, i12=760) in slot 3 (newest, bytes 21..23)
        p[21] = static_cast<uint8_t>(638u >> 4);
        p[22] = static_cast<uint8_t>(((638u & 0xFu) << 4) | (760u >> 8));
        p[23] = static_cast<uint8_t>(760u & 0xFFu);
        radio::encode_bcd5(5000u, &p[24]);
        if (len == 0x1Cu) {
            radio::encode_bcd5(set_ma, &p[27]);
        } else {
            radio::encode_bcd4(set_ma, &p[27]);
        }
        p[len + 2u] = radio::xor88(p, static_cast<size_t>(len) + 2u);

        radio::PsuTelemetry07 tel{};
        RCHECK(radio::parse_psu_07(p, cal, type, tel));
        RCHECK(tel.locked);
        RCHECK(tel.output_on);
        RCHECK(tel.mode == radio::OperatingMode::CV);
        RCHECK(tel.temp_dc == 325u);
        RCHECK(tel.vin_mv == 19850u);
        RCHECK(tel.iin_ma == 610u);
        RCHECK(tel.samples[3].v_mv == 5004u);
        RCHECK(tel.samples[3].i_ma == (type == radio::ModuleType::P906 ? 2400u : 1200u));
        RCHECK(tel.has_echo);
        RCHECK(tel.is_p906_echo == (len == 0x1Cu));
        RCHECK(tel.set_mv == 5000u);
        RCHECK(tel.set_ma == set_ma);
    };

    build_and_check_07(radio::ModuleType::P905, 0x1Bu, 2500u);
    build_and_check_07(radio::ModuleType::P906, 0x1Cu, 10000u);
}

void test_l1060_0a_and_ctrl_frames() {
    // Test 0x0A 5-byte decimal samples + all 4 cycling TLV echoes
    auto make_0a = [](uint8_t echo_reg, uint32_t echo_val) {
        uint8_t p[32]{};
        p[0] = 0x0Au;
        p[1] = 0x1Cu;
        p[2] = 0u;
        p[3] = 0u;
        radio::encode_bcd4(348u, &p[4]);
        p[6] = static_cast<uint8_t>((2u << 4) | 1u);  // CR + ON
        radio::encode_bcd5(5020u, &p[7]);
        radio::encode_bcd4(120u, &p[10]);
        radio::encode_bcd5(11985u, &p[12]);

        // Sample 1 (newest) at bytes 20..24: V = 12345 mV, I = 10543 mA (10.543 A!)
        p[20] = 12u;              // 12 * 1000
        p[21] = 34u;              // 34 * 10
        p[22] = 5u * 10u + 1u;    // 5 mV + 10000 mA
        p[23] = 5u;               // 5 * 100 mA
        p[24] = 43u;              // 43 mA

        p[25] = echo_reg;
        p[26] = 0x03u;
        if (echo_reg == 0x02u || echo_reg == 0x03u) {
            radio::encode_bcd5(echo_val, &p[27]);
        } else if (echo_reg == 0x0Du) {
            p[27] = static_cast<uint8_t>((echo_val >> 16) & 0xFFu);
            p[28] = static_cast<uint8_t>((echo_val >> 8) & 0xFFu);
            p[29] = static_cast<uint8_t>(echo_val & 0xFFu);
        } else {
            radio::encode_bcd6(echo_val, &p[27]);
        }
        p[30] = radio::xor88(p, 30u);

        radio::L1060Telemetry0A tel{};
        RCHECK(radio::parse_l1060_0a(p, tel));
        RCHECK(tel.output_on);
        RCHECK(tel.load_mode == radio::LoadMode::CR);
        RCHECK(tel.mode == radio::OperatingMode::CR);
        RCHECK(tel.temp_dc == 348u);
        RCHECK(tel.vin_mv == 5020u);
        RCHECK(tel.aux_ma == 120u);
        RCHECK(tel.aux_mv == 11985u);
        RCHECK(tel.samples[1].v_mv == 12345u);
        RCHECK(tel.samples[1].i_ma == 10543u);
        RCHECK(tel.has_echo);
        RCHECK(tel.echo_reg == echo_reg);
        RCHECK(tel.echo_value == echo_val);
    };

    make_0a(0x02u, 2500u);
    make_0a(0x03u, 15000u);
    make_0a(0x0Du, 250000u);  // 250.0 Ohm
    make_0a(0x0Eu, 85000u);   // 85.0 W

    // Control frame builder checks + safety rejections
    const uint8_t uid[4]{0x11, 0x22, 0x33, 0x44};
    uint8_t ctrl[32]{};

    // Valid P905 current (BCD4, len=0x0A, vlen=2)
    RCHECK(radio::build_ctrl_frame(ctrl, radio::ModuleType::P905, uid, 0, true,
                                   radio::CtrlReg::Current, 2500u));
    RCHECK(ctrl[0] == 0x07u && ctrl[1] == 0x0Au && ctrl[8] == 0x02u && ctrl[9] == 0x02u);
    RCHECK(radio::validate_frame(ctrl));

    // P905 out-of-range current (> 5000 mA) rejected
    RCHECK(!radio::build_ctrl_frame(ctrl, radio::ModuleType::P905, uid, 0, true,
                                    radio::CtrlReg::Current, 5001u));

    // Valid P906 current (BCD5, len=0x0B, vlen=3) up to 10000 mA
    RCHECK(radio::build_ctrl_frame(ctrl, radio::ModuleType::P906, uid, 2, false,
                                   radio::CtrlReg::Current, 10000u));
    RCHECK(ctrl[0] == 0x07u && ctrl[1] == 0x0Bu && ctrl[8] == 0x02u && ctrl[9] == 0x03u);
    RCHECK(radio::validate_frame(ctrl));

    // Disallowed L1060 test registers 0x0F..0x13 MUST be rejected
    for (uint8_t bad_reg = 0x0Fu; bad_reg <= 0x13u; ++bad_reg) {
        RCHECK(!radio::build_ctrl_frame(ctrl, radio::ModuleType::L1060, uid, 3, true,
                                        static_cast<radio::CtrlReg>(bad_reg), 1u));
    }

    // L1060 resistance & power valid bounds
    RCHECK(radio::build_ctrl_frame(ctrl, radio::ModuleType::L1060, uid, 3, true,
                                   radio::CtrlReg::Resistance, 4000000u));
    RCHECK(radio::validate_frame(ctrl));
    RCHECK(!radio::build_ctrl_frame(ctrl, radio::ModuleType::L1060, uid, 3, true,
                                    radio::CtrlReg::Resistance, 4000001u));
    RCHECK(radio::build_ctrl_frame(ctrl, radio::ModuleType::L1060, uid, 3, true,
                                   radio::CtrlReg::Power, 100000u));
    RCHECK(radio::validate_frame(ctrl));
    RCHECK(!radio::build_ctrl_frame(ctrl, radio::ModuleType::L1060, uid, 3, true,
                                    radio::CtrlReg::Power, 100001u));
}

void test_fat_and_pairing_loader() {
    // 1. Standard RX_ADDR.TXT format (synthetic 0x4BAA43EE vector)
    constexpr std::string_view kRealRxAddr =
        "Addr1=4b:aa:43:ee:e1\r\n"
        "Freq1[2405,2478]MHz=2473\r\n"
        "Addr2=4b:aa:43:ee:e2\r\n"
        "Freq2[2405,2478]MHz=2473\r\n"
        "Addr3=4b:aa:43:ee:e3\r\n"
        "Freq3[2405,2478]MHz=2473\r\n"
        "Addr4=4b:aa:43:ee:e4\r\n"
        "Freq4[2405,2478]MHz=2473\r\n";

    radio::RxAddrTable tbl{};
    RCHECK(radio::parse_rx_addr_txt(kRealRxAddr.data(), kRealRxAddr.size(), tbl));
    RCHECK(tbl.count == 4u);
    RCHECK(tbl.slots[0].has_addr && tbl.slots[0].has_freq);
    RCHECK(tbl.slots[0].rf_ch == 73u);
    RCHECK(tbl.slots[0].addr[0] == 0xE1u && tbl.slots[0].addr[1] == 0xEEu &&
           tbl.slots[0].addr[2] == 0x43u && tbl.slots[0].addr[3] == 0xAAu &&
           tbl.slots[0].addr[4] == 0x4Bu);
    RCHECK(tbl.slots[3].addr[0] == 0xE4u && tbl.slots[3].rf_ch == 73u);

    // 2. Superfloppy FAT12 image via MockRadioSim
    sim::MockRadioSim mock;
    auto pairing = mock.pairing_source();
    char fat_buf[1024]{};
    size_t fat_len = 0;
    RCHECK(radio::read_fat_rx_addr_txt(pairing, fat_buf, sizeof(fat_buf), fat_len));
    RCHECK(fat_len > 60u);
    radio::RxAddrTable fat_tbl{};
    RCHECK(radio::parse_rx_addr_txt(fat_buf, fat_len, fat_tbl));
    RCHECK(fat_tbl.count == 4u);
    RCHECK(fat_tbl.slots[0].addr[0] == 0xE1u && fat_tbl.slots[3].addr[0] == 0xE4u);

    // 3. MBR-partitioned FAT12 image (partition starts at LBA 1)
    {
        auto vbr_img = sim::MockRadioSim::build_fat12_rx_addr_image(kRealRxAddr);
        std::vector<uint8_t> mbr_img(512u + vbr_img.size(), 0u);
        // Partition entry 0 at offset 446: type 0x01 (FAT12), LBA start = 1, sector count = 64
        mbr_img[446 + 4] = 0x01u;
        mbr_img[446 + 8] = 1u;   // LBA start = 1 (LE)
        mbr_img[446 + 12] = 64u; // sector count = 64 (LE)
        mbr_img[510] = 0x55u;
        mbr_img[511] = 0xAAu;
        std::memcpy(mbr_img.data() + 512u, vbr_img.data(), vbr_img.size());

        static constexpr hal::PairingOps kMbrOps{
            .read_stock_settings = nullptr,
            .read_spi_flash = [](void* raw, uint32_t off, uint8_t* dst, size_t len) {
                const auto& vec = *static_cast<const std::vector<uint8_t>*>(raw);
                for (size_t i = 0; i < len; ++i) {
                    const size_t pos = static_cast<size_t>(off) + i;
                    dst[i] = (pos < vec.size()) ? vec[pos] : 0xFFu;
                }
                return true;
            },
            .spi_flash_id = [](void*) { return 0xEF16u; },
        };
        hal::PairingSource mbr_src{&kMbrOps, &mbr_img};
        char out[1024]{};
        size_t out_len = 0;
        RCHECK(radio::read_fat_rx_addr_txt(mbr_src, out, sizeof(out), out_len));
        RCHECK(out_len == kRealRxAddr.size());
        RCHECK(std::string_view(out, out_len) == kRealRxAddr);
    }

    // 4. High-level load_pairing combines stock settings + RX_ADDR.TXT
    radio::SlotState slots[radio::kNumSlots]{};
    const auto summary = radio::load_pairing(pairing, 0x4BAA43EEu, slots);
    RCHECK(summary.stock_settings_ok);
    RCHECK(summary.rx_addr_found);
    RCHECK(!summary.used_fallback);
    RCHECK(summary.spi_flash_id == 0xEF16u);
    RCHECK(summary.paired_mask == 0x0Fu);
    RCHECK(slots[0].type == radio::ModuleType::P905);
    RCHECK(slots[2].type == radio::ModuleType::P906);
    RCHECK(slots[3].type == radio::ModuleType::L1060);
    RCHECK(!slots[4].paired && !slots[5].paired);

    // 5. BKDR-131 fallback when SPI flash is blank (0xFF)
    {
        uint8_t stock96[96]{};
        RCHECK(pairing.read_stock_settings(stock96));
        static constexpr hal::PairingOps kBlankFlashOps{
            .read_stock_settings = [](void* raw, uint8_t out[96]) {
                std::memcpy(out, raw, 96);
                return true;
            },
            .read_spi_flash = [](void*, uint32_t, uint8_t* dst, size_t len) {
                std::memset(dst, 0xFF, len);
                return true;
            },
            .spi_flash_id = [](void*) { return 0xEF16u; },
        };
        hal::PairingSource blank_src{&kBlankFlashOps, stock96};
        radio::SlotState fb_slots[radio::kNumSlots]{};
        const auto fb = radio::load_pairing(blank_src, 0x4BAA43EEu, fb_slots);
        RCHECK(fb.stock_settings_ok);
        RCHECK(!fb.rx_addr_found);
        RCHECK(fb.used_fallback);
        RCHECK(fb.paired_mask == 0x0Fu);
        RCHECK(fb_slots[0].rf_ch == 73u);
        RCHECK(fb_slots[0].addr[0] == 0xE1u && fb_slots[0].addr[4] == 0x4Bu);
    }
}

void test_slot_manager_and_reconciler() {
    sim::MockRadioSim mock;
    mock.set_rx_delay_polls(1);  // Exercise async WaitRx + InfoQuery state transitions
    auto drv = mock.radio_driver();
    auto pair = mock.pairing_source();

    radio::SlotManager mgr;
    mgr.init(pair, 0x4BAA43EEu, drv);  // read_only defaults to true!

    RCHECK(mgr.rf_ok());
    RCHECK(mgr.read_only());
    RCHECK(mgr.paired_count() == 4u);
    RCHECK(mgr.paired_mask() == 0x0Fu);

    // Verify full poll lifecycle: Offline -> InfoQuery (on 0x09) -> Online (on 0x07/0x0A)
    RCHECK(mgr.slot(0).link == radio::LinkStatus::Offline);
    uint32_t now = 0u;
    bool saw_info_query = false;
    for (int i = 0; i < 300; ++i) {
        now += 10u;
        mgr.tick(now);
        if (mgr.slot(0).link == radio::LinkStatus::InfoQuery) {
            saw_info_query = true;
        }
    }
    RCHECK(saw_info_query);

    RCHECK(mgr.online_count() == 4u);
    RCHECK(mgr.online_mask() == 0x0Fu);

    // CH1 P905 telemetry & sparkline populated
    const auto& s0 = mgr.slot(0);
    RCHECK(s0.link == radio::LinkStatus::Online);
    RCHECK(s0.cal_valid && s0.info_synced);
    RCHECK(s0.output_on && s0.mode == radio::OperatingMode::CV);
    RCHECK(s0.out_mv >= 4900u && s0.out_mv <= 5100u);
    RCHECK(s0.out_ma >= 700u && s0.out_ma <= 1000u);
    RCHECK(s0.set_mv == 5000u && s0.set_ma == 2000u);
    RCHECK(s0.sparkline.count > 20u);
    RCHECK(s0.energy_mwh_x1000 > 0u);
    RCHECK(s0.charge_mah_x1000 > 0u);
    RCHECK(s0.ack_percent() == 100u);

    // CH4 L1060 telemetry + all 4 cycling TLV echoes received
    const auto& s3 = mgr.slot(3);
    RCHECK(s3.link == radio::LinkStatus::Online);
    RCHECK(s3.output_on && s3.mode == radio::OperatingMode::CR);
    RCHECK(s3.set_r_mohm == 10000u);
    RCHECK(s3.set_p_mw == 15000u);
    RCHECK((s3.echo_valid_mask & radio::kEchoVoltage) != 0u);
    RCHECK((s3.echo_valid_mask & radio::kEchoCurrent) != 0u);
    RCHECK((s3.echo_valid_mask & radio::kEchoResistance) != 0u);
    RCHECK((s3.echo_valid_mask & radio::kEchoPower) != 0u);

    // Read-only mode MUST refuse all control writes!
    RCHECK(mgr.set_desired_voltage(0, 6000u) == radio::ControlError::ReadOnly);
    RCHECK(mgr.set_desired_output(0, false) == radio::ControlError::ReadOnly);

    // Enable write mode to unit-test desired-state reconciler
    mgr.set_read_only(false);

    // Hard rating violations return OutOfRange (never silently clamped)
    RCHECK(mgr.set_desired_voltage(0, 35000u) == radio::ControlError::OutOfRange);
    RCHECK(mgr.set_desired_voltage(0, 5u) == radio::ControlError::OutOfRange);
    RCHECK(mgr.set_desired_current(0, 6000u) == radio::ControlError::OutOfRange);
    RCHECK(mgr.set_desired_resistance(3, 5000000u) == radio::ControlError::OutOfRange);
    RCHECK(mgr.set_desired_resistance(3, 5u) == radio::ControlError::OutOfRange);

    // Valid PSU V+I update on CH1 confirms end-to-end
    RCHECK(mgr.set_desired_vi(0, 7500u, 1500u) == radio::ControlError::None);
    RCHECK(mgr.slot(0).confirm_state == radio::ConfirmState::Pending);
    for (int i = 0; i < 120; ++i) {
        now += 10u;
        mgr.tick(now);
    }
    RCHECK(mgr.slot(0).confirm_state == radio::ConfirmState::Confirmed);
    RCHECK(mgr.slot(0).set_mv == 7500u);
    RCHECK(mgr.slot(0).set_ma == 1500u);

    // Valid L1060 resistance update confirms across cycling TLV replies
    RCHECK(mgr.set_desired_resistance(3, 25000u) == radio::ControlError::None);
    for (int i = 0; i < 160; ++i) {
        now += 10u;
        mgr.tick(now);
    }
    RCHECK(mgr.slot(3).confirm_state == radio::ConfirmState::Confirmed);
    RCHECK(mgr.slot(3).set_r_mohm == 25000u);

    // Output OFF on CH1 confirms
    RCHECK(mgr.set_desired_output(0, false) == radio::ControlError::None);
    for (int i = 0; i < 100; ++i) {
        now += 10u;
        mgr.tick(now);
    }
    RCHECK(mgr.slot(0).confirm_state == radio::ConfirmState::Confirmed);
    RCHECK(!mgr.slot(0).output_on);

    // Offline transition: take CH2 offline -> Stale -> Offline
    mock.module(1).online = false;
    bool saw_stale = false;
    for (int i = 0; i < 400; ++i) {
        now += 10u;
        mgr.tick(now);
        if (mgr.slot(1).link == radio::LinkStatus::Stale) {
            saw_stale = true;
        }
        if (mgr.slot(1).link == radio::LinkStatus::Offline) {
            break;
        }
    }
    RCHECK(saw_stale);
    RCHECK(mgr.slot(1).link == radio::LinkStatus::Offline);
    RCHECK(mgr.online_count() == 3u);

    // Setting voltage on offline slot is refused immediately with ControlError::Offline,
    // while OFF is still accepted/attempted!
    RCHECK(mgr.set_desired_voltage(1, 5000u) == radio::ControlError::Offline);
    RCHECK(mgr.set_desired_output(1, false) == radio::ControlError::None);
}

void test_0c_no_reply_and_rf_resilience() {
    sim::MockRadioSim mock;
    mock.set_no_reply_on_0c(true);  // Realistic hardware: 0x0C ACKs with TX_DS, no reply payload
    auto drv = mock.radio_driver();
    auto pair = mock.pairing_source();

    radio::SlotManager mgr;
    mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);

    uint32_t now = 0u;
    auto step = [&](uint32_t total_ms) {
        const uint32_t end = now + total_ms;
        while (now < end) {
            now += 10u;
            mgr.tick(now);
        }
    };

    // Bring all 4 channels online
    step(2000u);
    RCHECK(mgr.online_count() == 4u);

    // Toggle output ON/OFF across P905 (CH1), P906 (CH3), and L1060 (CH4) with no_reply_on_0c:
    // MUST confirm via subsequent plain 0x07/0x0A poll with ZERO Failed/NotConfirmed/Stale/misses!
    auto check_toggle = [&](uint8_t slot, bool target_on) {
        RCHECK(mgr.set_desired_output(slot, target_on) == radio::ControlError::None);
        bool confirmed = false;
        for (int i = 0; i < 200; ++i) {
            now += 10u;
            mgr.tick(now);
            const auto& s = mgr.slot(slot);
            RCHECK(s.confirm_state != radio::ConfirmState::Failed);
            RCHECK(s.last_error == radio::ControlError::None);
            RCHECK(s.link == radio::LinkStatus::Online);
            RCHECK(s.missed_consecutive == 0u);
            if (s.confirm_state == radio::ConfirmState::Confirmed && s.output_on == target_on) {
                confirmed = true;
                break;
            }
        }
        RCHECK(confirmed);
    };

    check_toggle(0u, false);  // P905 OFF
    check_toggle(0u, true);   // P905 ON
    check_toggle(2u, true);   // P906 ON
    check_toggle(2u, false);  // P906 OFF
    check_toggle(3u, false);  // L1060 OFF
    check_toggle(3u, true);   // L1060 ON

    // Offline slot backoff: powered-off CH1 must not starve online CH2/CH3/CH4,
    // and must reconnect promptly when powered back on.
    mock.set_slot_online(0u, false);
    for (int i = 0; i < 600; ++i) {
        now += 10u;
        mgr.tick(now);
        if (mgr.slot(0u).link == radio::LinkStatus::Offline) {
            break;
        }
    }
    RCHECK(mgr.slot(0u).link == radio::LinkStatus::Offline);
    RCHECK(mgr.slot(1u).link == radio::LinkStatus::Online);

    const uint32_t ch1_tx0 = mgr.slot(0u).tx_count;
    const uint32_t ch2_tx0 = mgr.slot(1u).tx_count;
    step(2000u);
    const uint32_t ch1_dtx = mgr.slot(0u).tx_count - ch1_tx0;
    const uint32_t ch2_dtx = mgr.slot(1u).tx_count - ch2_tx0;
    RCHECK(ch1_dtx > 0u && ch1_dtx <= 10u);  // Backed off (~350 ms interval -> ~5-6 polls in 2 s)
    RCHECK(ch2_dtx > ch1_dtx * 3u);          // Online slots get majority of RF airtime
    RCHECK(mgr.slot(1u).missed_consecutive == 0u);

    // Power CH1 back on -> reconnects cleanly within < 1 s
    mock.set_slot_online(0u, true);
    step(1000u);
    RCHECK(mgr.slot(0u).link == radio::LinkStatus::Online);
    RCHECK(mgr.online_count() == 4u);
}

void test_p906_busy_burst_retry_pacing() {
    // Reproduce real bench scenario: CH1 & CH2 offline (backed off), CH3 (P906) & CH4 (L1060)
    // online, and CH3 experiences a ~180 ms RF deafness (MAX_RT) burst right as an output toggle
    // (0x0C) is requested. Retry pacing + kMaxConfirmRetries must survive the burst and confirm
    // cleanly without raising ConfirmState::Failed (TIMEOUT toast).
    sim::MockRadioSim mock;
    mock.set_no_reply_on_0c(true);
    auto drv = mock.radio_driver();
    auto pair = mock.pairing_source();

    radio::SlotManager mgr;
    mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);

    mock.set_slot_online(0u, false);
    mock.set_slot_online(1u, false);

    uint32_t now = 0u;
    auto step_1ms = [&](uint32_t ms) {
        for (uint32_t i = 0; i < ms; ++i) {
            now += 1u;
            mgr.tick(now);
        }
    };

    // Bring CH3 & CH4 online and settle CH1/CH2 into offline backoff.
    step_1ms(1200u);
    RCHECK(mgr.slot(2u).link == radio::LinkStatus::Online);
    RCHECK(mgr.slot(3u).link == radio::LinkStatus::Online);
    RCHECK(mgr.slot(0u).link == radio::LinkStatus::Offline);
    RCHECK(mgr.slot(1u).link == radio::LinkStatus::Offline);

    // Trigger 0x0C output toggle on CH3 (P906) while CH3 is RF-deaf for 180 ms!
    const bool target_on = !mgr.slot(2u).output_on;
    mock.set_slot_online(2u, false);
    RCHECK(mgr.set_desired_output(2u, target_on) == radio::ControlError::None);
    step_1ms(180u);
    // Must still be Pending (not prematurely Failed!) during the 180 ms busy burst.
    RCHECK(mgr.slot(2u).confirm_state == radio::ConfirmState::Pending);

    // CH3 finishes its busy window and answers RF again -> confirms cleanly!
    mock.set_slot_online(2u, true);
    bool confirmed = false;
    for (uint32_t i = 0; i < 600u; ++i) {
        now += 1u;
        mgr.tick(now);
        const auto& s = mgr.slot(2u);
        RCHECK(s.confirm_state != radio::ConfirmState::Failed);
        if (s.confirm_state == radio::ConfirmState::Confirmed && s.output_on == target_on) {
            confirmed = true;
            break;
        }
    }
    RCHECK(confirmed);
    RCHECK(mgr.slot(2u).last_error == radio::ControlError::None);
}

struct LoggedTxFrame {
    uint8_t slot = 0;
    uint8_t cmd = 0;
    uint8_t len = 0;
    uint8_t byte7 = 0;
    uint8_t reg = 0;
    uint8_t val0 = 0;
    bool acked = false;
};

struct LoggingRadioWrapper {
    hal::RadioDriver inner{};
    std::vector<LoggedTxFrame> log;

    static bool ops_probe(void* ctx) {
        auto* self = static_cast<LoggingRadioWrapper*>(ctx);
        return self->inner.probe();
    }
    static bool ops_tx(void* ctx, uint8_t rf_ch, const uint8_t addr[5], const uint8_t pkt[32]) {
        auto* self = static_cast<LoggingRadioWrapper*>(ctx);
        const bool ack = self->inner.tx_packet(rf_ch, addr, pkt);
        LoggedTxFrame f{};
        f.cmd = pkt[0];
        f.len = pkt[1];
        f.slot = pkt[6];
        f.byte7 = pkt[7];
        if ((pkt[0] == radio::kCmdPsuPoll || pkt[0] == radio::kCmdLoadPoll) && pkt[1] > 6u) {
            f.reg = pkt[8];
            f.val0 = pkt[10];
        }
        f.acked = ack;
        self->log.push_back(f);
        return ack;
    }
    static void ops_start_rx(void* ctx, uint8_t rf_ch, const uint8_t addr[5]) {
        static_cast<LoggingRadioWrapper*>(ctx)->inner.start_rx(rf_ch, addr);
    }
    static bool ops_poll_rx(void* ctx, uint8_t out_pkt[32]) {
        return static_cast<LoggingRadioWrapper*>(ctx)->inner.poll_rx(out_pkt);
    }
    static void ops_standby(void* ctx) {
        static_cast<LoggingRadioWrapper*>(ctx)->inner.standby();
    }

    hal::RadioDriver driver() noexcept {
        static const hal::RadioOps kOps{
            &ops_probe, &ops_tx, &ops_start_rx, &ops_poll_rx, &ops_standby,
        };
        return hal::RadioDriver{&kOps, this};
    }
};

void test_dependable_off_and_never_re_enable_on() {
    // 1. Dependable OFF across offline period & long RF dropout (Defect #3 / REVIEW #5)
    {
        sim::MockRadioSim mock;
        mock.set_no_reply_on_0c(true);
        LoggingRadioWrapper wrap{mock.radio_driver(), {}};
        auto drv = wrap.driver();
        auto pair = mock.pairing_source();

        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);
        RCHECK(mgr.slot(0u).output_on);

        // Take CH1 offline while output is physically ON
        mock.set_slot_online(0u, false);
        step(3000u);
        RCHECK(mgr.slot(0u).link == radio::LinkStatus::Offline);
        RCHECK(mock.module(0u).output_on);

        // Issue ALL-OFF while CH1 is offline -> must latch force_off_latched!
        mgr.request_all_off();
        RCHECK(mgr.slot(0u).force_off_latched);
        step(1500u);
        RCHECK(mgr.slot(0u).force_off_latched);  // Survives failed offline tries!

        // Module returns in range still ON -> MUST immediately be forced OFF!
        mock.set_slot_online(0u, true);
        step(2000u);
        RCHECK(!mock.module(0u).output_on);
        RCHECK(!mgr.slot(0u).output_on);
        RCHECK(!mgr.slot(0u).force_off_latched);
    }

    // 2. Watchdog OFF during a 2 s RF dropout (exhausts retries, then reconnects -> forced OFF!)
    {
        sim::MockRadioSim mock;
        mock.set_no_reply_on_0c(true);
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);

        // Host enables CH3 (P906)
        radio::SetRequest on_req{};
        on_req.has_on = true;
        on_req.on = true;
        RCHECK(mgr.request_set(2u, on_req, /*from_host=*/true) == radio::ControlError::None);
        step(1000u);
        RCHECK(mock.module(2u).output_on);

        // Radio drops out on CH3 for 2 seconds right as watchdog fires
        mock.set_slot_online(2u, false);
        mgr.trigger_host_watchdog_off();
        RCHECK(mgr.slot(2u).force_off_latched);
        step(2000u);
        RCHECK(mgr.slot(2u).force_off_latched);

        // Radio returns -> CH3 is immediately driven OFF!
        mock.set_slot_online(2u, true);
        step(2000u);
        RCHECK(!mock.module(2u).output_on);
        RCHECK(!mgr.slot(2u).output_on);
        RCHECK(!mgr.slot(2u).force_off_latched);
    }

    // 3. OFF to a zero-gain (!info_synced) PSU still transmits 0x0C=0 and turns module OFF!
    {
        sim::MockRadioSim mock;
        mock.module(0u).v_gain = 0u;  // Forces info_synced == false
        mock.module(0u).output_on = true;
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        for (int i = 0; i < 100; ++i) {
            now += 10u;
            mgr.tick(now);
        }
        RCHECK(!mgr.slot(0u).info_synced);
        mgr.request_all_off();
        for (int i = 0; i < 150; ++i) {
            now += 10u;
            mgr.tick(now);
        }
        RCHECK(!mock.module(0u).output_on);
    }

    // 4. Combined {v_mv, on:false} on locked/error slot STILL turns OFF while returning error!
    // And OFF after queued VOLT does NOT discard queued VOLT (REVIEW #7)!
    {
        sim::MockRadioSim mock;
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);

        // Queue VOLT 9000 then immediately OFF on CH1 -> BOTH OFF and 9000 mV must confirm!
        RCHECK(mgr.set_desired_voltage(0u, 9000u) == radio::ControlError::None);
        RCHECK(mgr.set_desired_output(0u, false) == radio::ControlError::None);
        step(1500u);
        RCHECK(!mock.module(0u).output_on);
        RCHECK(mock.module(0u).set_mv == 9000u);

        // Locked CH2 with combined {v_mv: 6000, on: false} -> returns Locked, STILL turns OFF!
        mock.set_slot_locked(1u, true);
        step(400u);
        RCHECK(mgr.slot(1u).locked && mock.module(1u).output_on);
        radio::SetRequest comb{};
        comb.has_v = true;
        comb.v_mv = 6000u;
        comb.has_on = true;
        comb.on = false;
        RCHECK(mgr.request_set(1u, comb, true) == radio::ControlError::Locked);
        step(1000u);
        RCHECK(!mock.module(1u).output_on);

        // Error-flagged CH1 with combined {v_mv: 6000, on: false} -> returns ModuleError, STILL turns OFF!
        mock.module(0u).output_on = true;
        mock.set_slot_error(0u, 1u);
        step(400u);
        RCHECK(mgr.request_set(0u, comb, true) == radio::ControlError::ModuleError);
        step(1000u);
        RCHECK(!mock.module(0u).output_on);
    }

    // 5. Never re-send ON after module ACKs 0x0C=1 and turns itself OFF (REVIEW #6)
    {
        sim::MockRadioSim mock;
        mock.set_no_reply_on_0c(true);
        mock.set_slot_ignore_ctrl(2u, true);  // ACKs 0x0C=1 but stays OFF (simulates instant OCP trip)
        LoggingRadioWrapper wrap{mock.radio_driver(), {}};
        auto drv = wrap.driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);
        wrap.log.clear();

        RCHECK(mgr.set_desired_output(2u, true) == radio::ControlError::None);
        step(2000u);

        uint32_t on_frames = 0u;
        for (const auto& f : wrap.log) {
            if (f.slot == 2u && f.reg == static_cast<uint8_t>(radio::CtrlReg::Output) && f.val0 == 1u) {
                ++on_frames;
                // Control frames always set byte[7] == 1 even for non-focused slot 2!
                RCHECK(f.byte7 == 1u);
            }
        }
        RCHECK(on_frames == 1u);  // Strictly ONE ON frame, NEVER retried after TX_DS!
        RCHECK(mgr.slot(2u).confirm_state == radio::ConfirmState::Failed);
        RCHECK(!mgr.slot(2u).desired_on);
        radio::SlotManager::AsyncEvent ev{};
        RCHECK(mgr.pop_async_event(ev) && ev.slot_idx == 2u &&
               ev.error == radio::ControlError::NotConfirmed);
    }

    // 6. P1: request_all_off() & trigger_host_watchdog_off() auto-unpause SlotManager
    {
        sim::MockRadioSim mock;
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        for (int i = 0; i < 150; ++i) {
            now += 10u;
            mgr.tick(now);
        }
        RCHECK(mgr.any_output_on());
        mgr.set_paused(true);
        RCHECK(mgr.paused());
        mgr.request_all_off();
        RCHECK(!mgr.paused());
        for (int i = 0; i < 150; ++i) {
            now += 10u;
            mgr.tick(now);
        }
        RCHECK(!mock.module(0u).output_on && !mock.module(1u).output_on);
    }
}

void test_limits_cal_trim_power_l1060_and_supervisory() {
    sim::MockRadioSim mock;
    LoggingRadioWrapper wrap{mock.radio_driver(), {}};
    auto drv = wrap.driver();
    auto pair = mock.pairing_source();

    radio::SlotManager mgr;
    mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
    uint32_t now = 0u;
    auto step = [&](uint32_t ms) {
        for (uint32_t i = 0; i < ms; i += 10u) {
            now += 10u;
            mgr.tick(now);
        }
    };
    step(1500u);

    // 1. Soft limits: USB can only tighten; front panel can raise/clear (Defect #4)
    RCHECK(mgr.set_soft_limit_mv(0u, 10000u, /*from_host=*/true) == radio::ControlError::None);
    RCHECK(mgr.set_soft_limit_mv(0u, 5000u, /*from_host=*/true) == radio::ControlError::None);
    RCHECK(mgr.set_soft_limit_mv(0u, 8000u, /*from_host=*/true) == radio::ControlError::ReadOnly);
    RCHECK(mgr.set_soft_limit_mv(0u, 0u, /*from_host=*/true) == radio::ControlError::ReadOnly);
    RCHECK(mgr.slot(0u).eff_max_mv() == 5000u);
    // Panel raises & clears
    RCHECK(mgr.set_soft_limit_mv(0u, 12000u, /*from_host=*/false) == radio::ControlError::None);
    RCHECK(mgr.set_soft_limit_mv(0u, 0u, /*from_host=*/false) == radio::ControlError::None);
    RCHECK(mgr.slot(0u).eff_max_mv() == 30000u);

    // 2. cal_trim bounds & wire-side soft limit check (Defect #5)
    radio::CalTrim bad_off{};
    bad_off.v_off_mv = -18000;
    RCHECK(mgr.set_cal_trim(2u, bad_off, /*from_host=*/true) == radio::ControlError::OutOfRange);
    radio::CalTrim bad_gain{};
    bad_gain.v_gain_ppm = -500000;
    RCHECK(mgr.set_cal_trim(2u, bad_gain, /*from_host=*/true) == radio::ControlError::OutOfRange);

    // Tight 5 V soft limit + bounded -400 mV offset on CH3 (P906):
    // requesting 4.8 V -> raw 5.2 V > 5.0 V soft limit -> MUST be refused CLAMPED!
    RCHECK(mgr.set_soft_limit_mv(2u, 5000u, /*from_host=*/false) == radio::ControlError::None);
    radio::CalTrim small_off{};
    small_off.v_off_mv = -400;
    RCHECK(mgr.set_cal_trim(2u, small_off, /*from_host=*/true) == radio::ControlError::None);
    radio::SetRequest v48{};
    v48.has_v = true;
    v48.v_mv = 4800u;
    RCHECK(mgr.request_set(2u, v48, true) == radio::ControlError::Clamped);
    radio::SetRequest v45{};
    v45.has_v = true;
    v45.v_mv = 4500u;  // raw = 4900 <= 5000 -> allowed!
    RCHECK(mgr.request_set(2u, v45, true) == radio::ControlError::None);
    // Reset CH3 trim & limit
    RCHECK(mgr.set_cal_trim(2u, radio::CalTrim{}, false) == radio::ControlError::None);
    RCHECK(mgr.set_soft_limit_mv(2u, 0u, false) == radio::ControlError::None);

    // 3. PSU hard power rating P905 90 W & ON limit re-check (REVIEW #8 & #6)
    RCHECK(mgr.set_desired_vi(0u, 30000u, 5000u) == radio::ControlError::Clamped);  // 150 W > 90 W
    RCHECK(mgr.set_desired_vi(0u, 30000u, 3001u) == radio::ControlError::Clamped);  // 90.03 W > 90 W
    RCHECK(mgr.set_desired_vi(0u, 30000u, 3000u) == radio::ControlError::None);     // 90.00 W OK
    step(1000u);
    // Lower soft limit below 30 V while CH1 is ON -> forces CH1 OFF; then OUTP ON refused!
    RCHECK(mgr.set_soft_limit_mv(0u, 5000u, false) == radio::ControlError::None);
    step(1000u);
    RCHECK(!mock.module(0u).output_on);
    RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::Clamped);  // 30 V > 5 V limit!
    RCHECK(mgr.set_soft_limit_mv(0u, 0u, false) == radio::ControlError::None);

    // 4. Send order: decreasing I goes BEFORE increasing V (Safety bullet 6)
    RCHECK(mgr.set_desired_vi(0u, 5000u, 2000u) == radio::ControlError::None);
    step(1000u);
    wrap.log.clear();
    RCHECK(mgr.set_desired_vi(0u, 7500u, 1500u) == radio::ControlError::None);
    step(1000u);
    uint8_t first_reg = 0u;
    for (const auto& f : wrap.log) {
        if (f.slot == 0u && f.reg != 0u) {
            first_reg = f.reg;
            break;
        }
    }
    RCHECK(first_reg == static_cast<uint8_t>(radio::CtrlReg::Current));  // I decreased -> sent first!

    // 5. L1060 mode-aware limits, no mode change while ON, setpoint before mode, tracked-V excludes L1060
    RCHECK(mgr.set_soft_limits(3u, 30000u, 2000u, 20000u, false) == radio::ControlError::None);
    // Mode change while ON -> refused!
    RCHECK(mgr.set_desired_load_mode(3u, radio::LoadMode::CC) == radio::ControlError::Unsupported);
    // CR 10 mOhm at 12 V terminal voltage -> 1200 A > 2 A limit -> refused!
    RCHECK(mgr.set_desired_resistance(3u, 10u) == radio::ControlError::Clamped);
    // CP 20 W at 12 V -> 1.67 A <= 2 A, try CP 25 W > 20 W -> refused!
    RCHECK(mgr.set_desired_power(3u, 25000u) == radio::ControlError::Clamped);
    // CC 5 A at 12 V -> 60 W > 20 W limit -> refused!
    RCHECK(mgr.set_desired_current(3u, 5000u) == radio::ControlError::Clamped);
    // Tracked voltage over mask 0x09 (CH1 + CH4 L1060) must NOT write CH4 CV register!
    const uint16_t l1060_v_before = mock.module(3u).set_mv;
    RCHECK(mgr.set_tracked_voltage(0x09u, 4200u, false) == radio::ControlError::None);
    step(1000u);
    RCHECK(mock.module(0u).set_mv == 4200u);
    RCHECK(mock.module(3u).set_mv == l1060_v_before);

    // L1060 mode + setpoint while turning OFF -> sends OFF, then setpoint, then 0x0B mode!
    wrap.log.clear();
    radio::SetRequest load_sw{};
    load_sw.has_on = true;
    load_sw.on = false;
    load_sw.has_mode = true;
    load_sw.mode = radio::LoadMode::CC;
    load_sw.has_i = true;
    load_sw.i_ma = 500u;
    RCHECK(mgr.request_set(3u, load_sw, false) == radio::ControlError::None);
    step(1500u);
    int idx_off = -1, idx_i = -1, idx_mode = -1;
    for (size_t k = 0; k < wrap.log.size(); ++k) {
        const auto& f = wrap.log[k];
        if (f.slot != 3u || f.reg == 0u) continue;
        if (f.reg == static_cast<uint8_t>(radio::CtrlReg::Output) && idx_off < 0) idx_off = static_cast<int>(k);
        if (f.reg == static_cast<uint8_t>(radio::CtrlReg::Current) && idx_i < 0) idx_i = static_cast<int>(k);
        if (f.reg == static_cast<uint8_t>(radio::CtrlReg::LoadMode) && idx_mode < 0) idx_mode = static_cast<int>(k);
    }
    RCHECK(idx_off >= 0 && idx_i > idx_off && idx_mode > idx_i);

    // 6. Supervisory OVP/OTP trips, mismatch flag, and Remote Lock (Defect #6)
    // Turn CH1 ON at 5 V with 6 V soft limit, then inject 7.5 V measured output -> OVP trip!
    RCHECK(mgr.set_desired_vi(0u, 5000u, 1000u) == radio::ControlError::None);
    RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::None);
    step(1000u);
    RCHECK(mgr.set_soft_limit_mv(0u, 6000u, false) == radio::ControlError::None);
    mock.module(0u).base_out_mv = 7500u;
    mock.module(0u).ripple_mv = 0u;
    step(600u);
    RCHECK(mgr.slot(0u).trip_reason == radio::TripReason::Ovp);
    RCHECK(!mock.module(0u).output_on);
    // Blocked from re-enabling while tripped
    RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::Tripped);
    // Clear once OFF -> succeeds!
    mock.module(0u).base_out_mv = 0u;
    step(300u);
    RCHECK(mgr.clear_trip(0u, false) == radio::ControlError::None);
    RCHECK(!mgr.slot(0u).is_tripped());

    // OTP trip on CH2
    mock.module(1u).temp_dc = 900u;  // 90.0 C > 85.0 C default OTP
    step(600u);
    RCHECK(mgr.slot(1u).trip_reason == radio::TripReason::Otp);
    RCHECK(!mock.module(1u).output_on);
    mock.module(1u).temp_dc = 320u;
    step(300u);
    RCHECK(mgr.clear_trip(1u, false) == radio::ControlError::None);

    // Mismatch flag on CH1: ON in CV at 5 V while input collapses to 2 V & output droops to 1.8 V
    RCHECK(mgr.set_soft_limit_mv(0u, 0u, false) == radio::ControlError::None);
    RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::None);
    step(800u);
    mock.module(0u).psu_mode_byte = 0x02u;  // CV
    mock.module(0u).in_mv = 2000u;
    mock.module(0u).base_out_mv = 1800u;
    step(1000u);
    RCHECK(mgr.slot(0u).mismatch);
    RCHECK(mgr.set_desired_output(0u, false) == radio::ControlError::None);
    step(600u);
    RCHECK(!mgr.slot(0u).mismatch);

    // Remote lock blocks host writes while allowing host OFF & front-panel writes
    mgr.set_remote_locked(true);
    RCHECK(mgr.remote_locked());
    radio::SetRequest host_v{};
    host_v.has_v = true;
    host_v.v_mv = 3300u;
    RCHECK(mgr.request_set(0u, host_v, /*from_host=*/true) == radio::ControlError::RemoteLocked);
    RCHECK(mgr.request_set(0u, host_v, /*from_host=*/false) == radio::ControlError::None);
    radio::SetRequest host_off{};
    host_off.has_on = true;
    host_off.on = false;
    RCHECK(mgr.request_set(0u, host_off, /*from_host=*/true) == radio::ControlError::None);
    mgr.set_remote_locked(false);
}

void test_passive_acked_on_confirm_resilience() {
    struct PassiveOnWrapper {
        sim::MockRadioSim* mock = nullptr;
        hal::RadioDriver inner{};
        bool drop_first_poll = true;
        uint32_t enable_on_poll = 0u;  // 0 = stays OFF (trip/front-panel OFF)
        bool armed = false;
        uint32_t on_frames_tx = 0u;
        uint32_t polls_after_on = 0u;

        static bool ops_probe(void* ctx) {
            return static_cast<PassiveOnWrapper*>(ctx)->inner.probe();
        }
        static bool ops_tx(void* ctx, uint8_t rf_ch, const uint8_t addr[5], const uint8_t pkt[32]) {
            auto* self = static_cast<PassiveOnWrapper*>(ctx);
            const bool is_slot2_ctrl_on =
                (pkt[0] == radio::kCmdPsuPoll && pkt[1] > 6u && pkt[6] == 2u &&
                 pkt[8] == static_cast<uint8_t>(radio::CtrlReg::Output) && pkt[10] == 1u);
            if (is_slot2_ctrl_on) {
                ++self->on_frames_tx;
                self->armed = true;
                self->polls_after_on = 0u;
                // ACK 0x0C=1 without immediately latching output_on (simulates P906 settle / trip).
                self->mock->set_slot_ignore_ctrl(2u, true);
                const bool ack = self->inner.tx_packet(rf_ch, addr, pkt);
                self->mock->set_slot_ignore_ctrl(2u, false);
                return ack;
            }
            const bool is_slot2_poll =
                (pkt[0] == radio::kCmdPsuPoll && pkt[1] == 6u && pkt[6] == 2u);
            if (self->armed && is_slot2_poll) {
                ++self->polls_after_on;
                if (self->drop_first_poll && self->polls_after_on == 1u) {
                    return false;  // Simulate single transient P906 MAX_RT on follow-up 0x07 poll.
                }
                if (self->enable_on_poll > 0u && self->polls_after_on == self->enable_on_poll) {
                    auto& m = self->mock->module(2u);
                    m.output_on = true;
                    m.psu_mode_byte = 0x02u;
                    m.base_out_mv = m.set_mv;
                }
            }
            return self->inner.tx_packet(rf_ch, addr, pkt);
        }
        static void ops_start_rx(void* ctx, uint8_t rf_ch, const uint8_t addr[5]) {
            static_cast<PassiveOnWrapper*>(ctx)->inner.start_rx(rf_ch, addr);
        }
        static bool ops_poll_rx(void* ctx, uint8_t out_pkt[32]) {
            return static_cast<PassiveOnWrapper*>(ctx)->inner.poll_rx(out_pkt);
        }
        static void ops_standby(void* ctx) {
            static_cast<PassiveOnWrapper*>(ctx)->inner.standby();
        }
        hal::RadioDriver driver() noexcept {
            static const hal::RadioOps kOps{
                &ops_probe, &ops_tx, &ops_start_rx, &ops_poll_rx, &ops_standby,
            };
            return hal::RadioDriver{&kOps, this};
        }
    };

    // 1. Single missed follow-up 0x07 poll + 3-poll settle after ESB-ACKed ON:
    //    MUST confirm ON cleanly with strictly ONE 0x0C=1 packet transmitted!
    {
        sim::MockRadioSim mock;
        mock.set_no_reply_on_0c(true);
        PassiveOnWrapper wrap{&mock, mock.radio_driver(), /*drop_first_poll=*/true, /*enable_on_poll=*/4u};
        auto drv = wrap.driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);
        RCHECK(mgr.slot(2u).link == radio::LinkStatus::Online);
        RCHECK(!mgr.slot(2u).output_on);

        RCHECK(mgr.set_desired_output(2u, true) == radio::ControlError::None);
        step(2000u);

        RCHECK(wrap.on_frames_tx == 1u);
        RCHECK(wrap.polls_after_on >= 4u);
        RCHECK(mgr.slot(2u).confirm_state == radio::ConfirmState::Confirmed);
        RCHECK(mgr.slot(2u).output_on);
        radio::SlotManager::AsyncEvent ev{};
        RCHECK(!mgr.pop_async_event(ev));
    }

    // 2. Module that trips / stays OFF after ESB-ACKed ON (even with a missed follow-up poll):
    //    MUST still fail ConfirmState::Failed (NotConfirmed) after passive polls with strictly ONE 0x0C=1!
    {
        sim::MockRadioSim mock;
        mock.set_no_reply_on_0c(true);
        PassiveOnWrapper wrap{&mock, mock.radio_driver(), /*drop_first_poll=*/true, /*enable_on_poll=*/0u};
        auto drv = wrap.driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);
        RCHECK(mgr.slot(2u).link == radio::LinkStatus::Online);

        RCHECK(mgr.set_desired_output(2u, true) == radio::ControlError::None);
        step(2500u);

        RCHECK(wrap.on_frames_tx == 1u);
        RCHECK(mgr.slot(2u).confirm_state == radio::ConfirmState::Failed);
        RCHECK(!mgr.slot(2u).desired_on);
        RCHECK(!mgr.slot(2u).output_on);
        radio::SlotManager::AsyncEvent ev{};
        RCHECK(mgr.pop_async_event(ev) && ev.slot_idx == 2u &&
               ev.error == radio::ControlError::NotConfirmed);
    }
}

void test_recheck_radio_remediations() {
    // 1. RECHECK #1: Watchdog MUST NOT forget an ACKed-ON slot whose confirm failed due to
    //    missed follow-up polls / dropout!
    {
        sim::MockRadioSim mock;
        mock.set_no_reply_on_0c(true);
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);
        RCHECK(!mock.module(2u).output_on);

        // Host enables CH3 -> wait just enough for 0x0C=1 to be ESB-ACKed (module turns ON),
        // then immediately inject a dropout so confirming polls fail & confirm_state -> Failed!
        radio::SetRequest on_req{};
        on_req.has_on = true;
        on_req.on = true;
        RCHECK(mgr.request_set(2u, on_req, /*from_host=*/true) == radio::ControlError::None);
        for (int i = 0; i < 60 && !mock.module(2u).output_on; ++i) {
            now += 10u;
            mgr.tick(now);
        }
        RCHECK(mock.module(2u).output_on);  // Module physically ON!

        // Drop radio on CH3 until confirm fails!
        mock.set_slot_online(2u, false);
        step(2500u);
        RCHECK(mgr.slot(2u).confirm_state == radio::ConfirmState::Failed);
        RCHECK((mgr.host_enabled_mask() & (1u << 2)) != 0u);  // Still latched!

        // Link returns -> telemetry shows module physically ON.
        mock.set_slot_online(2u, true);
        step(1000u);
        RCHECK(mgr.slot(2u).output_on);
        RCHECK((mgr.host_enabled_mask() & (1u << 2)) != 0u);

        // Host watchdog fires -> CH3 MUST be forced OFF!
        mgr.trigger_host_watchdog_off();
        step(1500u);
        RCHECK(!mock.module(2u).output_on);
        RCHECK(!mgr.slot(2u).output_on);
    }

    // 2. RECHECK #4: Zero-calibration-gain PSU (!info_synced) MUST still turn OFF after a
    //    dropout exhausts the initial 10 OFF retries!
    {
        sim::MockRadioSim mock;
        mock.module(0u).v_gain = 0u;  // Keeps info_synced == false forever
        mock.module(0u).output_on = true;
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1000u);
        RCHECK(!mgr.slot(0u).info_synced);

        // Drop link during all_off for 2.5 s so all 10 OFF retries exhaust and slot goes Offline.
        mock.set_slot_online(0u, false);
        mgr.request_all_off();
        step(2500u);
        RCHECK(mgr.slot(0u).force_off_latched);
        RCHECK(mgr.slot(0u).desired_dirty_mask == 0u);
        RCHECK(mock.module(0u).output_on);  // Still physically ON during dropout

        // Link returns -> 0x09 reply re-queues 0x0C=0 -> module turns OFF and latch clears!
        mock.set_slot_online(0u, true);
        step(2500u);
        RCHECK(!mock.module(0u).output_on);
        RCHECK(!mgr.slot(0u).force_off_latched);
    }

    // 3. RECHECK #5: Unbounded ON re-TX on lost ACK while host streams setpoints / on=true!
    {
        struct DropOnAckWrapper {
            sim::MockRadioSim* sim = nullptr;
            hal::RadioDriver inner{};
            uint32_t on_tx_count = 0u;

            static bool probe(void* ctx) {
                auto* s = static_cast<DropOnAckWrapper*>(ctx);
                return s->inner.probe();
            }
            static bool tx_packet(void* ctx, uint8_t ch, const uint8_t addr[5],
                                  const uint8_t pkt[32]) {
                auto* s = static_cast<DropOnAckWrapper*>(ctx);
                if (pkt[0] == 0x07u && pkt[1] >= 0x09u && pkt[6] == 2u &&
                    pkt[8] == static_cast<uint8_t>(radio::CtrlReg::Output) && pkt[10] == 1u) {
                    ++s->on_tx_count;
                    // Module takes ON (and instantly trips back OFF), but ACK is lost!
                    return false;
                }
                return s->inner.tx_packet(ch, addr, pkt);
            }
            static void start_rx(void* ctx, uint8_t ch, const uint8_t addr[5]) {
                auto* s = static_cast<DropOnAckWrapper*>(ctx);
                s->inner.start_rx(ch, addr);
            }
            static bool poll_rx(void* ctx, uint8_t out_pkt[32]) {
                auto* s = static_cast<DropOnAckWrapper*>(ctx);
                return s->inner.poll_rx(out_pkt);
            }
            static void standby(void* ctx) {
                auto* s = static_cast<DropOnAckWrapper*>(ctx);
                s->inner.standby();
            }
            hal::RadioDriver driver() noexcept {
                static constexpr hal::RadioOps kOps{
                    .probe = probe,
                    .tx_packet = tx_packet,
                    .start_rx = start_rx,
                    .poll_rx = poll_rx,
                    .standby = standby,
                };
                return hal::RadioDriver{&kOps, this};
            }
        };

        sim::MockRadioSim mock;
        DropOnAckWrapper wrap{&mock, mock.radio_driver(), 0u};
        auto drv = wrap.driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        for (uint32_t t = 0; t < 1500u; t += 10u) {
            now += 10u;
            mgr.tick(now);
        }
        RCHECK(mgr.slot(2u).link == radio::LinkStatus::Online);

        // Request ON once, then stream VOLT every 100 ms for 4 s while 0x0C=1 ACKs are lost!
        radio::SetRequest on_req{};
        on_req.has_on = true;
        on_req.on = true;
        RCHECK(mgr.request_set(2u, on_req, /*from_host=*/true) == radio::ControlError::None);

        uint16_t v_mv = 5000u;
        for (uint32_t t = 0; t < 4000u; t += 10u) {
            now += 10u;
            mgr.tick(now);
            if (t > 0u && (t % 100u) == 0u) {
                v_mv = (v_mv == 5000u) ? 5100u : 5000u;
                radio::SetRequest v_req{};
                v_req.has_v = true;
                v_req.v_mv = v_mv;
                (void)mgr.request_set(2u, v_req, /*from_host=*/true);
            }
        }
        // Strictly capped at kMaxConfirmRetries (10), NEVER unbounded (101 frames)!
        RCHECK(wrap.on_tx_count > 0u && wrap.on_tx_count <= radio::SlotManager::kMaxConfirmRetries);
        RCHECK(!mgr.slot(2u).desired_on);
    }

    // 4. RECHECK #6: L1060 0 V loophole (10 mOhm CR, 0.2 V CV, 100 W CP) + CV 0.6 V @ 12 V +
    //    lowering soft limit turns OFF a running CR load!
    {
        sim::MockRadioSim mock;
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);

        // Turn L1060 (slot 3) OFF so mock reports 0 V at terminals (source not yet connected).
        RCHECK(mgr.set_desired_output(3u, false) == radio::ControlError::None);
        step(800u);
        RCHECK(!mgr.slot(3u).output_on);
        RCHECK(mgr.slot(3u).out_mv == 0u);

        // Set 1 A soft current limit with NO voltage soft limit.
        RCHECK(mgr.set_soft_limits(3u, 0u, 1000u, 0u, /*from_host=*/false) ==
               radio::ControlError::None);

        // 10 mOhm CR at 0 V MUST be refused!
        RCHECK(mgr.set_desired_resistance(3u, 10u) == radio::ControlError::Clamped);

        // 0.2 V CV + on:true at 0 V MUST be refused!
        radio::SetRequest cv_req{};
        cv_req.has_mode = true;
        cv_req.mode = radio::LoadMode::CV;
        cv_req.has_v = true;
        cv_req.v_mv = 200u;
        cv_req.has_on = true;
        cv_req.on = true;
        RCHECK(mgr.request_set(3u, cv_req, /*from_host=*/true) == radio::ControlError::Clamped);

        // 100 W CP + on:true at 0 V MUST be refused!
        radio::SetRequest cp_req{};
        cp_req.has_mode = true;
        cp_req.mode = radio::LoadMode::CP;
        cp_req.has_p = true;
        cp_req.p_mw = 100000u;
        cp_req.has_on = true;
        cp_req.on = true;
        RCHECK(mgr.request_set(3u, cp_req, /*from_host=*/true) == radio::ControlError::Clamped);

        // Clear soft limits, run L1060 ON in CR 10 Ohm @ 12 V (1.2 A), then tighten I limit to 1.0 A
        // -> enforce_live_soft_limits MUST force the running CR load OFF!
        RCHECK(mgr.set_soft_limits(3u, 0u, 0u, 0u, /*from_host=*/false) ==
               radio::ControlError::None);
        radio::SetRequest cr_on{};
        cr_on.has_mode = true;
        cr_on.mode = radio::LoadMode::CR;
        cr_on.has_r = true;
        cr_on.r_mohm = 10000u;  // 10 Ohm -> 1.2 A @ 12 V
        cr_on.has_on = true;
        cr_on.on = true;
        RCHECK(mgr.request_set(3u, cr_on, /*from_host=*/false) == radio::ControlError::None);
        step(1000u);
        RCHECK(mgr.slot(3u).output_on && mgr.slot(3u).out_mv >= 10000u);

        // CV 0.6 V across 12 V with 2 A soft limit -> refused! (Do not pass on:false here so L1060 stays live!)
        RCHECK(mgr.set_soft_limit_ma(3u, 2000u, /*from_host=*/false) == radio::ControlError::None);
        // First lower soft limit to 1.0 A while CR 10 Ohm @ 12 V (1.2 A) is running -> forces L1060 OFF!
        RCHECK(mgr.set_soft_limit_ma(3u, 1000u, /*from_host=*/false) == radio::ControlError::None);
        step(1000u);
        RCHECK(!mock.module(3u).output_on);
        RCHECK(!mgr.slot(3u).output_on);

        // Verify CV 0.6 V across a live 12 V source under a 2 A soft limit is also refused!
        RCHECK(mgr.set_soft_limit_ma(3u, 2000u, /*from_host=*/false) == radio::ControlError::None);
        mock.module(3u).base_out_mv = 12000u;
        mgr.slot_mut(3u).out_mv = 12000u;
        radio::SetRequest cv06{};
        cv06.has_mode = true;
        cv06.mode = radio::LoadMode::CV;
        cv06.has_v = true;
        cv06.v_mv = 600u;
        RCHECK(mgr.request_set(3u, cv06, /*from_host=*/false) == radio::ControlError::Clamped);
    }

    // 5. Supervisory OCP, OPP, Timer trips + trip cancels pending setpoints!
    {
        sim::MockRadioSim mock;
        auto drv = mock.radio_driver();
        auto pair = mock.pairing_source();
        radio::SlotManager mgr;
        mgr.init(pair, 0x4BAA43EEu, drv, /*read_only=*/false);
        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t i = 0; i < ms; i += 10u) {
                now += 10u;
                mgr.tick(now);
            }
        };
        step(1500u);

        // OCP trip on CH1 + queued setpoint cancelled on trip (must NOT fire after clear_trip)!
        RCHECK(mgr.set_soft_limits(0u, 15000u, 1000u, 15000u, /*from_host=*/false) ==
               radio::ControlError::None);
        step(600u);
        RCHECK(mgr.set_desired_vi(0u, 5000u, 500u) == radio::ControlError::None);
        step(800u);
        RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::None);
        step(1000u);
        RCHECK(mgr.slot(0u).output_on);

        // Queue a voltage setpoint (8 V) while module ignores ctrl writes and reports over-current:
        // OCP trip MUST cancel the queued 8 V so it NEVER fires after clear_trip()!
        mock.set_slot_ignore_ctrl(0u, true);
        RCHECK(mgr.set_desired_voltage(0u, 8000u) == radio::ControlError::None);
        mock.module(0u).base_out_ma = 1500u;  // > 1000 mA + margin -> OCP!
        mock.module(0u).ripple_ma = 0u;
        step(200u);
        RCHECK(mgr.slot(0u).trip_reason == radio::TripReason::Ocp);
        RCHECK((mgr.slot(0u).desired_dirty_mask & radio::kDesiredVoltage) == 0u);
        mock.set_slot_ignore_ctrl(0u, false);
        step(600u);
        RCHECK(!mock.module(0u).output_on);
        mock.module(0u).base_out_ma = 0u;
        step(300u);
        RCHECK(mgr.clear_trip(0u, /*from_host=*/false) == radio::ControlError::None);
        step(600u);
        RCHECK(mock.module(0u).set_mv == 5000u);  // Stale 8 V was NOT sent after clear_trip!

        // OPP trip on CH1 (soft_max_mw = 4000 mW -> 5 V * 1 A = 5 W > 4 W + margin)
        RCHECK(mgr.set_soft_limits(0u, 15000u, 2000u, 4000u, /*from_host=*/false) ==
               radio::ControlError::None);
        RCHECK(mgr.set_desired_vi(0u, 5000u, 500u) == radio::ControlError::None);
        RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::None);
        step(1000u);
        mock.module(0u).base_out_mv = 5000u;
        mock.module(0u).base_out_ma = 1200u;  // 6 W > 4 W + margin (<= 2 A I limit!)
        step(600u);
        RCHECK(mgr.slot(0u).trip_reason == radio::TripReason::Opp);
        RCHECK(!mock.module(0u).output_on);
        mock.module(0u).base_out_mv = 0u;
        mock.module(0u).base_out_ma = 0u;
        step(300u);
        RCHECK(mgr.clear_trip(0u, /*from_host=*/false) == radio::ControlError::None);

        // Timer trip on CH1 (trip_timer_s = 1 s)
        RCHECK(mgr.set_soft_limits(0u, 0u, 0u, 0u, /*from_host=*/false) ==
               radio::ControlError::None);
        mgr.reset_energy(0u);
        RCHECK(mgr.set_trip_limits(0u, 850u, 1u, /*from_host=*/false) == radio::ControlError::None);
        RCHECK(mgr.set_desired_output(0u, true) == radio::ControlError::None);
        step(2500u);
        RCHECK(mgr.slot(0u).trip_reason == radio::TripReason::Timer);
        RCHECK(!mock.module(0u).output_on);
    }
}

}  // namespace

int run_radio_tests() {
    g_radio_failures = 0;
    test_xor88_and_bcd();
    test_info_09_and_psu_07_codec();
    test_l1060_0a_and_ctrl_frames();
    test_fat_and_pairing_loader();
    test_slot_manager_and_reconciler();
    test_0c_no_reply_and_rf_resilience();
    test_p906_busy_burst_retry_pacing();
    test_dependable_off_and_never_re_enable_on();
    test_limits_cal_trim_power_l1060_and_supervisory();
    test_passive_acked_on_confirm_resilience();
    test_recheck_radio_remediations();
    return g_radio_failures;
}
