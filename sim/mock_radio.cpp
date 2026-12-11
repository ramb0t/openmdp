// SPDX-License-Identifier: MIT
// OpenMDP — Wire-level Si24R1 / W25Q64 / stock-settings simulator.

#include "sim/mock_radio.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

namespace sim {

namespace {

constexpr uint32_t kW25Q64Id = 0xEF16u;

uint8_t xor88(const uint8_t* buf, size_t count) {
    uint8_t x = 0u;
    for (size_t i = 0; i < count; ++i) {
        x ^= buf[i];
    }
    return static_cast<uint8_t>(x ^ 0x88u);
}

bool valid_xor88_frame(const uint8_t pkt[32]) {
    const uint8_t len = pkt[1];
    if (len > 29u) {
        return false;
    }
    return xor88(pkt, static_cast<size_t>(len) + 2u) == pkt[static_cast<size_t>(len) + 2u];
}

void put_u16_le(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

void put_u32_le(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void put_u16_be(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[1] = static_cast<uint8_t>(v & 0xFFu);
}

void encode_bcd4(uint8_t out[2], uint32_t v) {
    v = std::min<uint32_t>(v, 9999u);
    const uint8_t d3 = static_cast<uint8_t>((v / 1000u) % 10u);
    const uint8_t d2 = static_cast<uint8_t>((v / 100u) % 10u);
    const uint8_t d1 = static_cast<uint8_t>((v / 10u) % 10u);
    const uint8_t d0 = static_cast<uint8_t>(v % 10u);
    out[0] = static_cast<uint8_t>((d3 << 4) | d2);
    out[1] = static_cast<uint8_t>((d1 << 4) | d0);
}

void encode_bcd5(uint8_t out[3], uint32_t v) {
    v = std::min<uint32_t>(v, 99999u);
    const uint8_t d4 = static_cast<uint8_t>((v / 10000u) % 10u);
    const uint8_t d3 = static_cast<uint8_t>((v / 1000u) % 10u);
    const uint8_t d2 = static_cast<uint8_t>((v / 100u) % 10u);
    const uint8_t d1 = static_cast<uint8_t>((v / 10u) % 10u);
    const uint8_t d0 = static_cast<uint8_t>(v % 10u);
    out[0] = d4;
    out[1] = static_cast<uint8_t>((d3 << 4) | d2);
    out[2] = static_cast<uint8_t>((d1 << 4) | d0);
}

void encode_bcd6(uint8_t out[3], uint32_t v) {
    v = std::min<uint32_t>(v, 999999u);
    const uint8_t d5 = static_cast<uint8_t>((v / 100000u) % 10u);
    const uint8_t d4 = static_cast<uint8_t>((v / 10000u) % 10u);
    const uint8_t d3 = static_cast<uint8_t>((v / 1000u) % 10u);
    const uint8_t d2 = static_cast<uint8_t>((v / 100u) % 10u);
    const uint8_t d1 = static_cast<uint8_t>((v / 10u) % 10u);
    const uint8_t d0 = static_cast<uint8_t>(v % 10u);
    out[0] = static_cast<uint8_t>((d5 << 4) | d4);
    out[1] = static_cast<uint8_t>((d3 << 4) | d2);
    out[2] = static_cast<uint8_t>((d1 << 4) | d0);
}

uint32_t decode_bcd4(const uint8_t in[2]) {
    return static_cast<uint32_t>(in[0] >> 4) * 1000u +
           static_cast<uint32_t>(in[0] & 0x0Fu) * 100u +
           static_cast<uint32_t>(in[1] >> 4) * 10u +
           static_cast<uint32_t>(in[1] & 0x0Fu);
}

uint32_t decode_bcd5(const uint8_t in[3]) {
    return static_cast<uint32_t>(in[0]) * 10000u +
           static_cast<uint32_t>(in[1] >> 4) * 1000u +
           static_cast<uint32_t>(in[1] & 0x0Fu) * 100u +
           static_cast<uint32_t>(in[2] >> 4) * 10u +
           static_cast<uint32_t>(in[2] & 0x0Fu);
}

uint32_t decode_bcd6(const uint8_t in[3]) {
    return static_cast<uint32_t>(in[0] >> 4) * 100000u +
           static_cast<uint32_t>(in[0] & 0x0Fu) * 10000u +
           static_cast<uint32_t>(in[1] >> 4) * 1000u +
           static_cast<uint32_t>(in[1] & 0x0Fu) * 100u +
           static_cast<uint32_t>(in[2] >> 4) * 10u +
           static_cast<uint32_t>(in[2] & 0x0Fu);
}

uint16_t encode_psu_v12(uint16_t mv, uint16_t v_off, uint16_t v_gain) {
    if (mv == 0u || v_gain == 0u) {
        return 0u;
    }
    const uint64_t v_scaled =
        (static_cast<uint64_t>(mv) * 100000u + v_gain / 2u) / v_gain + v_off;
    const uint64_t v12 = (v_scaled + 8u) >> 4;
    return static_cast<uint16_t>(std::min<uint64_t>(v12, 4095u));
}

uint16_t encode_psu_i12(uint16_t ma, uint16_t i_off, uint16_t i_gain, bool is_p906) {
    if (ma == 0u || i_gain == 0u) {
        return 0u;
    }
    const uint64_t eff_gain = is_p906 ? (static_cast<uint64_t>(i_gain) * 2u) : i_gain;
    const uint64_t i_scaled =
        (static_cast<uint64_t>(ma) * 100000u + eff_gain / 2u) / eff_gain + i_off;
    const uint64_t i12 = (i_scaled + 2u) >> 2;
    return static_cast<uint16_t>(std::min<uint64_t>(i12, 4095u));
}

void pack_psu_sample(uint8_t out[3], uint16_t v12, uint16_t i12) {
    out[0] = static_cast<uint8_t>((v12 >> 4) & 0xFFu);
    out[1] = static_cast<uint8_t>(((v12 & 0x0Fu) << 4) | ((i12 >> 8) & 0x0Fu));
    out[2] = static_cast<uint8_t>(i12 & 0xFFu);
}

void pack_l1060_sample(uint8_t out[5], uint16_t v_mv, uint16_t i_ma) {
    v_mv = std::min<uint16_t>(v_mv, 65000u);
    i_ma = std::min<uint16_t>(i_ma, 19999u);
    out[0] = static_cast<uint8_t>(v_mv / 1000u);
    out[1] = static_cast<uint8_t>((v_mv % 1000u) / 10u);
    out[2] = static_cast<uint8_t>((v_mv % 10u) * 10u + (i_ma / 10000u));
    out[3] = static_cast<uint8_t>((i_ma % 10000u) / 100u);
    out[4] = static_cast<uint8_t>(i_ma % 100u);
}

uint16_t apply_wave(uint16_t base, uint16_t amp, uint32_t sample_idx, uint32_t period) {
    if (amp == 0u || base == 0u) {
        return base;
    }
    const double phase =
        2.0 * 3.14159265358979323846 * static_cast<double>(sample_idx % period) /
        static_cast<double>(period);
    const int delta = static_cast<int>(std::lround(std::sin(phase) * static_cast<double>(amp)));
    const int val = static_cast<int>(base) + delta;
    return static_cast<uint16_t>(std::clamp(val, 0, 60000));
}

}  // namespace

MockRadioSim::MockRadioSim() {
    reset_default_bench();
}

void MockRadioSim::reset_default_bench() {
    modules_ = {};
    pair_candidate_ = {};
    probe_ok_ = true;
    tx_total_ = 0;
    rx_active_ = false;
    reply_pending_ = false;

    // CH1: P905 in CV mode (5.00V / 0.850A, gentle ripple for Focus sparkline)
    {
        auto& m = modules_[0];
        m.configured = true;
        m.online = true;
        m.addr[0] = 0xE1; m.addr[1] = 0xEE; m.addr[2] = 0x43; m.addr[3] = 0xAA; m.addr[4] = 0x4B;
        m.rf_ch = 73;
        m.uid[0] = 0x10; m.uid[1] = 0xA1; m.uid[2] = 0x90; m.uid[3] = 0x05;
        m.color_rgb565 = 0xFD20u;  // Warm amber
        m.type = radio::ModuleType::P905;
        m.output_on = true;
        m.psu_mode_byte = 0x02;  // CV
        m.set_mv = 5000;
        m.set_ma = 2000;
        m.base_out_mv = 5000;
        m.base_out_ma = 850;
        m.ripple_mv = 35;
        m.ripple_ma = 90;
        m.in_mv = 12120;
        m.in_ma = 415;
        m.temp_dc = 314;
    }

    // CH2: P905 in CC mode (11.84V / 1.250A)
    {
        auto& m = modules_[1];
        m.configured = true;
        m.online = true;
        m.addr[0] = 0xE2; m.addr[1] = 0xEE; m.addr[2] = 0x43; m.addr[3] = 0xAA; m.addr[4] = 0x4B;
        m.rf_ch = 73;
        m.uid[0] = 0x10; m.uid[1] = 0xA2; m.uid[2] = 0x90; m.uid[3] = 0x05;
        m.color_rgb565 = 0x06FFu;  // Cyan
        m.type = radio::ModuleType::P905;
        m.output_on = true;
        m.psu_mode_byte = 0x01;  // CC
        m.set_mv = 12000;
        m.set_ma = 1250;
        m.base_out_mv = 11840;
        m.base_out_ma = 1250;
        m.ripple_mv = 60;
        m.ripple_ma = 18;
        m.in_mv = 19950;
        m.in_ma = 820;
        m.temp_dc = 362;
    }

    // CH3: P906 OFF (0.00V / 0.000A, SET 24.00V / 5.000A)
    {
        auto& m = modules_[2];
        m.configured = true;
        m.online = true;
        m.addr[0] = 0xE3; m.addr[1] = 0xEE; m.addr[2] = 0x43; m.addr[3] = 0xAA; m.addr[4] = 0x4B;
        m.rf_ch = 73;
        m.uid[0] = 0x20; m.uid[1] = 0xB3; m.uid[2] = 0x90; m.uid[3] = 0x06;
        m.color_rgb565 = 0x2E8Bu;  // Emerald
        m.type = radio::ModuleType::P906;
        m.output_on = false;
        m.psu_mode_byte = 0x00;  // OFF
        m.set_mv = 24000;
        m.set_ma = 5000;
        m.base_out_mv = 0;
        m.base_out_ma = 0;
        m.ripple_mv = 0;
        m.ripple_ma = 0;
        m.in_mv = 24050;
        m.in_ma = 25;
        m.temp_dc = 280;
    }

    // CH4: L1060 Electronic Load in CR mode (12.00V / 1.200A, SET 10.0R)
    {
        auto& m = modules_[3];
        m.configured = true;
        m.online = true;
        m.addr[0] = 0xE4; m.addr[1] = 0xEE; m.addr[2] = 0x43; m.addr[3] = 0xAA; m.addr[4] = 0x4B;
        m.rf_ch = 73;
        m.uid[0] = 0x30; m.uid[1] = 0xC4; m.uid[2] = 0x10; m.uid[3] = 0x60;
        m.color_rgb565 = 0xF293u;  // Rose/magenta
        m.type = radio::ModuleType::L1060;
        m.output_on = true;
        m.load_mode = radio::LoadMode::CR;
        m.set_mv = 12000;
        m.set_ma = 1200;
        m.set_r_mohm = 10000;  // 10.0 Ohm
        m.set_p_mw = 15000;    // 15.0 W
        m.base_out_mv = 12000;
        m.base_out_ma = 1200;
        m.ripple_mv = 45;
        m.ripple_ma = 40;
        m.in_mv = 5020;   // USB-C supply
        m.in_ma = 10000;  // L1060 max current rating (10 A)
        m.aux_mv = 60000; // L1060 max voltage rating (60 V)
        m.temp_dc = 348;
    }

    rebuild_storage();
}

std::vector<uint8_t> MockRadioSim::build_fat12_rx_addr_image(std::string_view rx_addr_txt) {
    constexpr size_t kSectorSize = 512;
    constexpr size_t kTotalSectors = 64;  // 32 KiB superfloppy FAT12 volume
    std::vector<uint8_t> img(kSectorSize * kTotalSectors, 0u);

    // Sector 0: FAT12 Boot Sector / BPB
    uint8_t* bpb = img.data();
    bpb[0] = 0xEB; bpb[1] = 0x3C; bpb[2] = 0x90;
    std::memcpy(bpb + 3, "OPENMDP ", 8);
    put_u16_le(bpb + 11, static_cast<uint16_t>(kSectorSize));  // BPB_BytsPerSec = 512
    bpb[13] = 1;                                               // BPB_SecPerClus = 1
    put_u16_le(bpb + 14, 1);                                   // BPB_RsvdSecCnt = 1
    bpb[16] = 1;                                               // BPB_NumFATs = 1
    put_u16_le(bpb + 17, 16);                                  // BPB_RootEntCnt = 16 (1 sector)
    put_u16_le(bpb + 19, static_cast<uint16_t>(kTotalSectors));
    bpb[21] = 0xF8;                                            // BPB_Media
    put_u16_le(bpb + 22, 1);                                   // BPB_FATSz16 = 1
    put_u16_le(bpb + 24, 1);                                   // BPB_SecPerTrk
    put_u16_le(bpb + 26, 1);                                   // BPB_NumHeads
    std::memcpy(bpb + 54, "FAT12   ", 8);
    bpb[510] = 0x55;
    bpb[511] = 0xAA;

    // Sector 1: FAT12 table (clusters 0..1 reserved, cluster 2..N chain for RX_ADDR.TXT)
    uint8_t* fat = img.data() + 1 * kSectorSize;
    fat[0] = 0xF8;
    fat[1] = 0xFF;
    fat[2] = 0xFF;

    const size_t max_file_bytes = (kTotalSectors - 3) * kSectorSize;
    const size_t file_size = std::min(rx_addr_txt.size(), max_file_bytes);
    const size_t num_clusters = std::max<size_t>(1, (file_size + kSectorSize - 1) / kSectorSize);

    auto set_fat12 = [&](uint16_t clus, uint16_t val) {
        const size_t off = (static_cast<size_t>(clus) * 3u) / 2u;
        if ((clus & 1u) == 0u) {
            fat[off] = static_cast<uint8_t>(val & 0xFFu);
            fat[off + 1] = static_cast<uint8_t>((fat[off + 1] & 0xF0u) | ((val >> 8) & 0x0Fu));
        } else {
            fat[off] = static_cast<uint8_t>((fat[off] & 0x0Fu) | ((val & 0x0Fu) << 4));
            fat[off + 1] = static_cast<uint8_t>((val >> 4) & 0xFFu);
        }
    };

    for (size_t i = 0; i < num_clusters; ++i) {
        const uint16_t clus = static_cast<uint16_t>(2u + i);
        const uint16_t next = (i + 1 < num_clusters) ? static_cast<uint16_t>(clus + 1u) : 0x0FFFu;
        set_fat12(clus, next);
    }

    // Sector 2: Root directory entry 0 = "RX_ADDR TXT"
    uint8_t* root = img.data() + 2 * kSectorSize;
    std::memcpy(root + 0, "RX_ADDR TXT", 11);
    root[11] = 0x20;  // Archive
    put_u16_le(root + 26, 2);  // FstClusLO = 2
    put_u32_le(root + 28, static_cast<uint32_t>(file_size));

    // Sector 3+: Cluster 2 data
    if (file_size > 0) {
        std::memcpy(img.data() + 3 * kSectorSize, rx_addr_txt.data(), file_size);
    }

    return img;
}

void MockRadioSim::rebuild_storage() {
    // 1. Build 96-byte stock settings page (0x0803C000 layout, §3.1)
    stock_settings_.fill(0xFFu);
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const auto& m = modules_[s];
        if (!m.configured) {
            continue;
        }
        for (uint8_t b = 0; b < 4; ++b) {
            put_u16_le(&stock_settings_[static_cast<size_t>(s) * 8u + b * 2u], m.uid[b]);
        }
        put_u16_le(&stock_settings_[0x30u + static_cast<size_t>(s) * 2u], m.color_rgb565);
        put_u16_le(&stock_settings_[0x48u + static_cast<size_t>(s) * 2u],
                   static_cast<uint16_t>(m.type));
    }
    put_u16_le(&stock_settings_[0x3Cu], 3u);  // Buzzer volume default = 3

    // 2. Build RX_ADDR.TXT matching exact factory format
    std::string txt;
    char line[64];
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const auto& m = modules_[s];
        if (!m.configured) {
            continue;
        }
        std::snprintf(line, sizeof(line),
                      "Addr%u=%02x:%02x:%02x:%02x:%02x\r\n"
                      "Freq%u[2405,2478]MHz=%u\r\n",
                      static_cast<unsigned>(s + 1u),
                      m.addr[4], m.addr[3], m.addr[2], m.addr[1], m.addr[0],
                      static_cast<unsigned>(s + 1u),
                      static_cast<unsigned>(2400u + m.rf_ch));
        txt += line;
    }

    spi_flash_ = build_fat12_rx_addr_image(txt);
}

hal::RadioDriver MockRadioSim::radio_driver() noexcept {
    static constexpr hal::RadioOps kOps{
        .probe = &MockRadioSim::ops_probe,
        .tx_packet = &MockRadioSim::ops_tx_packet,
        .start_rx = &MockRadioSim::ops_start_rx,
        .poll_rx = &MockRadioSim::ops_poll_rx,
        .standby = &MockRadioSim::ops_standby,
    };
    return hal::RadioDriver{&kOps, this};
}

hal::PairingSource MockRadioSim::pairing_source() noexcept {
    static constexpr hal::PairingOps kOps{
        .read_stock_settings = &MockRadioSim::ops_read_stock_settings,
        .read_spi_flash = &MockRadioSim::ops_read_spi_flash,
        .spi_flash_id = &MockRadioSim::ops_spi_flash_id,
    };
    return hal::PairingSource{&kOps, this};
}

bool MockRadioSim::ops_probe(void* ctx) {
    return ctx ? static_cast<MockRadioSim*>(ctx)->probe_ok_ : false;
}

bool MockRadioSim::ops_tx_packet(void* ctx, uint8_t rf_ch, const uint8_t addr[5],
                                 const uint8_t pkt[32]) {
    if (!ctx || !addr || !pkt) {
        return false;
    }
    return static_cast<MockRadioSim*>(ctx)->handle_tx(rf_ch, addr, pkt);
}

void MockRadioSim::ops_start_rx(void* ctx, uint8_t rf_ch, const uint8_t addr[5]) {
    if (!ctx || !addr) {
        return;
    }
    auto& self = *static_cast<MockRadioSim*>(ctx);
    self.rx_active_ = true;
    self.rx_ch_ = rf_ch;
    std::memcpy(self.rx_addr_, addr, 5);
}

bool MockRadioSim::ops_poll_rx(void* ctx, uint8_t out_pkt[32]) {
    if (!ctx || !out_pkt) {
        return false;
    }
    auto& self = *static_cast<MockRadioSim*>(ctx);
    if (!self.rx_active_ || !self.reply_pending_) {
        return false;
    }
    if (self.rx_ch_ != self.reply_ch_ || std::memcmp(self.rx_addr_, self.reply_addr_, 5) != 0) {
        return false;
    }
    if (self.reply_delay_left_ > 0u) {
        --self.reply_delay_left_;
        return false;
    }
    std::memcpy(out_pkt, self.reply_pkt_, 32);
    self.reply_pending_ = false;
    return true;
}

void MockRadioSim::ops_standby(void* ctx) {
    if (!ctx) {
        return;
    }
    static_cast<MockRadioSim*>(ctx)->rx_active_ = false;
}

bool MockRadioSim::ops_read_stock_settings(void* ctx, uint8_t out_96b[96]) {
    if (!ctx || !out_96b) {
        return false;
    }
    auto& self = *static_cast<MockRadioSim*>(ctx);
    std::memcpy(out_96b, self.stock_settings_.data(), hal::kStockSettingsLen);
    return true;
}

bool MockRadioSim::ops_read_spi_flash(void* ctx, uint32_t offset, uint8_t* buf, size_t len) {
    if (!ctx || (!buf && len > 0)) {
        return false;
    }
    auto& self = *static_cast<MockRadioSim*>(ctx);
    for (size_t i = 0; i < len; ++i) {
        const size_t pos = static_cast<size_t>(offset) + i;
        buf[i] = (pos < self.spi_flash_.size()) ? self.spi_flash_[pos] : 0xFFu;
    }
    return true;
}

uint32_t MockRadioSim::ops_spi_flash_id(void* ctx) {
    return ctx ? kW25Q64Id : 0u;
}

bool MockRadioSim::handle_tx(uint8_t rf_ch, const uint8_t addr[5], const uint8_t pkt[32]) {
    ++tx_total_;
    reply_pending_ = false;

    if (!probe_ok_ || !valid_xor88_frame(pkt)) {
        return false;
    }

    // Broadcast pairing channel 78 (0x4E) / FF:FF:FF:FF:FF
    static constexpr uint8_t kBroadcastAddr[5] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    if (rf_ch == 78u && std::memcmp(addr, kBroadcastAddr, 5u) == 0) {
        if (!pair_candidate_.active) {
            return false;
        }
        std::memset(reply_pkt_, 0, sizeof(reply_pkt_));
        if (pkt[0] == 0x05u && pkt[1] == 0x01u && pkt[2] == 0x4Du) {
            ++pair_candidate_.beacons_seen;
            if (pair_candidate_.beacons_seen <= pair_candidate_.respond_after_beacons) {
                return false;
            }
            reply_pkt_[0] = 0x05u;
            reply_pkt_[1] = 0x04u;
            std::memcpy(&reply_pkt_[2], pair_candidate_.uid, 4u);
            reply_pkt_[6] = xor88(reply_pkt_, 6u);
            reply_ch_ = rf_ch;
            std::memcpy(reply_addr_, addr, 5u);
            reply_pending_ = true;
            reply_delay_left_ = rx_delay_polls_;
            return true;
        }
        if (pkt[0] == 0x06u && pkt[1] == 0x06u) {
            if (pair_candidate_.drop_assign) {
                return false;
            }
            const uint8_t new_rf_ch = pkt[7];
            uint8_t new_addr[5]{};
            std::memcpy(new_addr, &pkt[2], 5u);

            // Bind/move simulated module to its newly assigned (addr, rf_ch).
            MockModule* dst = nullptr;
            for (auto& m : modules_) {
                if (m.configured && std::memcmp(m.uid, pair_candidate_.uid, 4u) == 0) {
                    dst = &m;
                    break;
                }
            }
            if (!dst) {
                for (auto& m : modules_) {
                    if (!m.configured) {
                        dst = &m;
                        break;
                    }
                }
            }
            if (!dst) {
                for (auto& m : modules_) {
                    if (std::memcmp(m.addr, new_addr, 5u) == 0) {
                        dst = &m;
                        break;
                    }
                }
            }
            if (dst) {
                dst->configured = true;
                dst->online = true;
                std::memcpy(dst->addr, new_addr, 5u);
                dst->rf_ch = new_rf_ch;
                std::memcpy(dst->uid, pair_candidate_.uid, 4u);
                dst->type = pair_candidate_.legacy_p905_ack ? radio::ModuleType::P905
                                                            : pair_candidate_.type;
                dst->output_on = false;
                dst->psu_mode_byte = 0x00u;
                dst->base_out_mv = 0u;
                dst->base_out_ma = 0u;
                dst->set_mv = 5000u;
                dst->set_ma = 1000u;
                dst->in_mv = (dst->type == radio::ModuleType::L1060) ? 5010u : 20000u;
                dst->temp_dc = 295u;
            }

            reply_pkt_[0] = 0x06u;
            if (pair_candidate_.legacy_p905_ack) {
                reply_pkt_[1] = 0x02u;
                reply_pkt_[2] = 0x00u;
                reply_pkt_[3] = 0x01u;
                reply_pkt_[4] = xor88(reply_pkt_, 4u);
            } else {
                reply_pkt_[1] = 0x03u;
                reply_pkt_[2] = 0x00u;
                reply_pkt_[3] = 0x01u;
                reply_pkt_[4] = static_cast<uint8_t>(pair_candidate_.type);
                reply_pkt_[5] = xor88(reply_pkt_, 5u);
            }
            pair_candidate_.active = false;
            reply_ch_ = rf_ch;
            std::memcpy(reply_addr_, addr, 5u);
            reply_pending_ = true;
            reply_delay_left_ = rx_delay_polls_;
            return true;
        }
        return false;
    }

    MockModule* target = nullptr;
    for (auto& m : modules_) {
        if (m.configured && m.online && m.rf_ch == rf_ch && std::memcmp(m.addr, addr, 5) == 0) {
            target = &m;
            break;
        }
    }
    if (!target) {
        return false;  // MAX_RT (no auto-ACK)
    }

    const uint8_t cmd = pkt[0];
    std::memset(reply_pkt_, 0, sizeof(reply_pkt_));

    if (cmd == 0x09u) {
        target->last_rx_wire_slot = pkt[6];
        build_info_reply(*target, reply_pkt_);
    } else if (cmd == 0x07u && radio::is_psu(target->type)) {
        target->last_rx_wire_slot = pkt[6];
        const bool is_0c_ctrl = (pkt[1] > 0x06u && pkt[8] == 0x0Cu);
        if (pkt[1] > 0x06u) {
            target->last_ctrl_wire_slot = pkt[6];
            apply_ctrl_tlv(*target, pkt);
        }
        if (is_0c_ctrl && no_reply_on_0c_) {
            // Match real P905/P906 hardware: ESB TX_DS ACK succeeds and output toggles,
            // but module sends no telemetry reply payload until the following 0x07 poll.
            return true;
        }
        build_psu_reply(*target, reply_pkt_);
    } else if (cmd == 0x0Au && radio::is_load(target->type)) {
        target->last_rx_wire_slot = pkt[6];
        const bool is_0c_ctrl = (pkt[1] > 0x06u && pkt[8] == 0x0Cu);
        if (pkt[1] > 0x06u) {
            target->last_ctrl_wire_slot = pkt[6];
            apply_ctrl_tlv(*target, pkt);
        }
        if (is_0c_ctrl && no_reply_on_0c_) {
            // Match real L1060 hardware: ESB TX_DS ACK succeeds, no reply payload on 0x0C.
            return true;
        }
        build_l1060_reply(*target, reply_pkt_);
    } else {
        // Auto-ACKed at ESB layer, but unknown command -> no reply payload
        return true;
    }

    reply_ch_ = rf_ch;
    std::memcpy(reply_addr_, addr, 5);
    reply_pending_ = true;
    reply_delay_left_ = rx_delay_polls_;
    return true;
}

void MockRadioSim::apply_ctrl_tlv(MockModule& mod, const uint8_t pkt[32]) {
    if (mod.ignore_ctrl) {
        return;
    }
    const uint8_t reg = pkt[8];
    const uint8_t vlen = pkt[9];
    // Locked module refuses control writes except Output OFF (0x0C = 0)
    if (mod.locked && !(reg == 0x0Cu && vlen == 1u && pkt[10] == 0u)) {
        return;
    }
    switch (reg) {
        case 0x02u:  // Current setpoint
            if (vlen == 2u) {
                mod.set_ma = static_cast<uint16_t>(decode_bcd4(&pkt[10]));
            } else if (vlen == 3u) {
                mod.set_ma = static_cast<uint16_t>(decode_bcd5(&pkt[10]));
            }
            if (radio::is_psu(mod.type) && mod.output_on) {
                if (mod.base_out_ma > mod.set_ma) {
                    mod.base_out_ma = mod.set_ma;
                    mod.psu_mode_byte = 0x01u;  // CC
                }
            }
            break;
        case 0x03u:  // Voltage setpoint
            if (vlen == 3u) {
                mod.set_mv = static_cast<uint16_t>(decode_bcd5(&pkt[10]));
                if (radio::is_psu(mod.type) && mod.output_on) {
                    mod.base_out_mv = mod.set_mv;
                }
            }
            break;
        case 0x0Bu:  // L1060 load mode
            if (vlen == 1u && pkt[10] <= 3u) {
                mod.load_mode = static_cast<radio::LoadMode>(pkt[10]);
            }
            break;
        case 0x0Cu:  // Output enable
            if (vlen == 1u) {
                mod.output_on = (pkt[10] != 0u);
                if (radio::is_psu(mod.type)) {
                    mod.psu_mode_byte = mod.output_on ? 0x02u : 0x00u;
                    if (mod.output_on) {
                        mod.base_out_mv = mod.set_mv;
                        if (mod.base_out_ma == 0u) {
                            mod.base_out_ma = std::min<uint16_t>(mod.set_ma, 500u);
                        }
                    } else {
                        mod.base_out_mv = 0u;
                        mod.base_out_ma = 0u;
                    }
                } else if (radio::is_load(mod.type)) {
                    if (mod.output_on && mod.base_out_mv == 0u) {
                        mod.base_out_mv = 12000u;
                        mod.base_out_ma = 1000u;
                    }
                }
            }
            break;
        case 0x0Du:  // L1060 resistance (24-bit BE mOhm)
            if (vlen == 3u) {
                mod.set_r_mohm = (static_cast<uint32_t>(pkt[10]) << 16) |
                                 (static_cast<uint32_t>(pkt[11]) << 8) |
                                 static_cast<uint32_t>(pkt[12]);
            }
            break;
        case 0x0Eu:  // L1060 power (BCD6 mW)
            if (vlen == 3u) {
                mod.set_p_mw = decode_bcd6(&pkt[10]);
            }
            break;
        default:
            break;
    }
}

void MockRadioSim::build_info_reply(const MockModule& mod, uint8_t out[32]) {
    out[0] = 0x09u;
    std::memcpy(&out[2], mod.uid, 4);
    out[6] = mod.error_flag;

    if (mod.type == radio::ModuleType::L1060) {
        out[1] = 0x06u;
        out[7] = static_cast<uint8_t>(mod.type);
        out[8] = xor88(out, 8u);
    } else {
        out[1] = 0x0Eu;
        put_u16_be(&out[7], mod.v_off);
        put_u16_be(&out[9], mod.v_gain);
        put_u16_be(&out[11], mod.i_off);
        put_u16_be(&out[13], mod.i_gain);
        out[15] = static_cast<uint8_t>(mod.type);
        out[16] = xor88(out, 16u);
    }
}

void MockRadioSim::build_psu_reply(MockModule& mod, uint8_t out[32]) {
    const bool is_p906 = (mod.type == radio::ModuleType::P906);
    const uint8_t len = is_p906 ? 0x1Cu : 0x1Bu;

    out[0] = 0x07u;
    out[1] = len;
    out[2] = mod.error_flag;
    out[3] = mod.locked ? 1u : 0u;
    encode_bcd4(&out[4], mod.temp_dc);
    out[6] = mod.psu_mode_byte;
    encode_bcd5(&out[7], mod.in_mv);
    encode_bcd4(&out[10], mod.in_ma);

    for (uint32_t s = 0; s < 4u; ++s) {
        const uint32_t idx = mod.poll_counter * 4u + s;
        const uint16_t v_mv = mod.output_on
                                  ? apply_wave(mod.base_out_mv, mod.ripple_mv, idx, 48u)
                                  : 0u;
        const uint16_t i_ma = mod.output_on
                                  ? apply_wave(mod.base_out_ma, mod.ripple_ma, idx + 12u, 36u)
                                  : 0u;
        const uint16_t v12 = encode_psu_v12(v_mv, mod.v_off, mod.v_gain);
        const uint16_t i12 = encode_psu_i12(i_ma, mod.i_off, mod.i_gain, is_p906);
        pack_psu_sample(&out[12u + s * 3u], v12, i12);
    }

    encode_bcd5(&out[24], mod.set_mv);
    if (is_p906) {
        encode_bcd5(&out[27], mod.set_ma);
        out[30] = xor88(out, 30u);
    } else {
        encode_bcd4(&out[27], mod.set_ma);
        out[29] = xor88(out, 29u);
    }

    ++mod.poll_counter;
}

void MockRadioSim::build_l1060_reply(MockModule& mod, uint8_t out[32]) {
    out[0] = 0x0Au;
    out[1] = 0x1Cu;
    out[2] = mod.error_flag;
    out[3] = mod.locked ? 1u : 0u;
    encode_bcd4(&out[4], mod.temp_dc);
    out[6] = static_cast<uint8_t>((static_cast<uint8_t>(mod.load_mode) << 4) |
                                  (mod.output_on ? 1u : 0u));
    encode_bcd5(&out[7], mod.in_mv);
    encode_bcd4(&out[10], mod.in_ma);
    encode_bcd5(&out[12], mod.aux_mv);

    for (uint32_t s = 0; s < 2u; ++s) {
        const uint32_t idx = mod.poll_counter * 2u + s;
        const uint16_t v_mv = mod.output_on
                                  ? apply_wave(mod.base_out_mv, mod.ripple_mv, idx, 32u)
                                  : 0u;
        const uint16_t i_ma = mod.output_on
                                  ? apply_wave(mod.base_out_ma, mod.ripple_ma, idx + 8u, 24u)
                                  : 0u;
        pack_l1060_sample(&out[15u + s * 5u], v_mv, i_ma);
    }

    // Cycling setpoint echo TLV (0x02 I, 0x03 V, 0x0D R, 0x0E P)
    out[26] = 0x03u;
    switch (mod.poll_counter % 4u) {
        case 0u:
            out[25] = 0x02u;
            encode_bcd5(&out[27], mod.set_ma);
            break;
        case 1u:
            out[25] = 0x03u;
            encode_bcd5(&out[27], mod.set_mv);
            break;
        case 2u:
            out[25] = 0x0Du;
            out[27] = static_cast<uint8_t>((mod.set_r_mohm >> 16) & 0xFFu);
            out[28] = static_cast<uint8_t>((mod.set_r_mohm >> 8) & 0xFFu);
            out[29] = static_cast<uint8_t>(mod.set_r_mohm & 0xFFu);
            break;
        case 3u:
        default:
            out[25] = 0x0Eu;
            encode_bcd6(&out[27], mod.set_p_mw);
            break;
    }

    out[30] = xor88(out, 30u);
    ++mod.poll_counter;
}

}  // namespace sim
