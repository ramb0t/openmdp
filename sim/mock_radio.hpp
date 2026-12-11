// SPDX-License-Identifier: MIT
// OpenMDP — Wire-level Si24R1 / W25Q64 / stock-settings simulator for host SDL2 & tests.

#pragma once

#include "hal/radio_hal.hpp"
#include "radio/slot_state.hpp"

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace sim {

struct MockModule {
    bool configured = false;
    bool online = true;
    uint8_t addr[5]{};          // LSB-first nRF24 address
    uint8_t rf_ch = 27;         // 2427 MHz
    uint8_t uid[4]{};           // 4-byte module UID
    uint16_t color_rgb565 = 0;  // Stock settings RGB565 color
    radio::ModuleType type = radio::ModuleType::Unknown;

    // Factory calibration (PSU only)
    uint16_t v_off = 200;
    uint16_t v_gain = 50000;
    uint16_t i_off = 40;
    uint16_t i_gain = 40000;

    // Live operating state
    bool output_on = false;
    bool locked = false;
    bool ignore_ctrl = false;      // Test hook: ACK/reply without applying control TLV
    uint8_t error_flag = 0;
    uint8_t psu_mode_byte = 0x00;  // 0x00 OFF, 0x01 CC, 0x02 CV, 0x03 ON, 0xFF ERR
    radio::LoadMode load_mode = radio::LoadMode::CR;

    uint16_t base_out_mv = 0;
    uint16_t base_out_ma = 0;
    uint16_t ripple_mv = 0;
    uint16_t ripple_ma = 0;
    uint16_t in_mv = 12000;
    uint16_t in_ma = 0;
    uint16_t aux_mv = 0;
    uint16_t temp_dc = 280;

    uint16_t set_mv = 0;
    uint16_t set_ma = 0;
    uint32_t set_r_mohm = 10000;
    uint32_t set_p_mw = 15000;

    uint32_t poll_counter = 0;
    uint8_t last_rx_wire_slot = 0xFFu;    // Last pkt[6] received by this module (0..5)
    uint8_t last_ctrl_wire_slot = 0xFFu;  // Last pkt[6] received in a control TLV frame (0..5)
};

// Simulated un-paired (or re-pairing) module listening on broadcast ch 78 (FF:FF:FF:FF:FF).
struct MockPairCandidate {
    bool active = false;
    uint8_t uid[4]{0x40, 0xD5, 0x90, 0x06};
    radio::ModuleType type = radio::ModuleType::P906;
    bool legacy_p905_ack = false;       // Emit len==0x02 legacy P905 0x06 ACK
    bool drop_assign = false;           // Drop 0x06 assignment to test ACK timeout
    uint8_t respond_after_beacons = 0;  // Ignore first N beacons before responding
    uint8_t beacons_seen = 0;
};

class MockRadioSim {
public:
    MockRadioSim();

    // Reset to default 4-channel bench setup (CH1 P905, CH2 P905, CH3 P906, CH4 L1060).
    void reset_default_bench();

    // Rebuild virtual stock settings (96 B) and FAT12 SPI flash image from current modules.
    void rebuild_storage();

    // Build a valid superfloppy FAT12 image containing RX_ADDR.TXT with the given content.
    static std::vector<uint8_t> build_fat12_rx_addr_image(std::string_view rx_addr_txt);

    [[nodiscard]] hal::RadioDriver radio_driver() noexcept;
    [[nodiscard]] hal::PairingSource pairing_source() noexcept;

    [[nodiscard]] MockModule& module(uint8_t slot) noexcept { return modules_[slot]; }
    [[nodiscard]] const MockModule& module(uint8_t slot) const noexcept { return modules_[slot]; }

    void set_probe_ok(bool ok) noexcept { probe_ok_ = ok; }
    void set_rx_delay_polls(uint8_t polls) noexcept { rx_delay_polls_ = polls; }
    void set_no_reply_on_0c(bool enabled) noexcept { no_reply_on_0c_ = enabled; }
    void set_slot_online(uint8_t slot, bool online) noexcept {
        if (slot < radio::kNumSlots) {
            modules_[slot].online = online;
        }
    }
    void set_slot_locked(uint8_t slot, bool locked) noexcept {
        if (slot < radio::kNumSlots) {
            modules_[slot].locked = locked;
        }
    }
    void set_slot_error(uint8_t slot, uint8_t err_flag) noexcept {
        if (slot < radio::kNumSlots) {
            modules_[slot].error_flag = err_flag;
        }
    }
    void set_slot_ignore_ctrl(uint8_t slot, bool ignore) noexcept {
        if (slot < radio::kNumSlots) {
            modules_[slot].ignore_ctrl = ignore;
        }
    }
    void set_pair_candidate(const MockPairCandidate& cand) noexcept {
        pair_candidate_ = cand;
    }
    void clear_pair_candidate() noexcept { pair_candidate_.active = false; }
    [[nodiscard]] const MockPairCandidate& pair_candidate() const noexcept {
        return pair_candidate_;
    }
    [[nodiscard]] uint32_t tx_total() const noexcept { return tx_total_; }

private:
    static bool ops_probe(void* ctx);
    static bool ops_tx_packet(void* ctx, uint8_t rf_ch, const uint8_t addr[5],
                              const uint8_t pkt[32]);
    static void ops_start_rx(void* ctx, uint8_t rf_ch, const uint8_t addr[5]);
    static bool ops_poll_rx(void* ctx, uint8_t out_pkt[32]);
    static void ops_standby(void* ctx);

    static bool ops_read_stock_settings(void* ctx, uint8_t out_96b[96]);
    static bool ops_read_spi_flash(void* ctx, uint32_t offset, uint8_t* buf, size_t len);
    static uint32_t ops_spi_flash_id(void* ctx);

    bool handle_tx(uint8_t rf_ch, const uint8_t addr[5], const uint8_t pkt[32]);
    void build_info_reply(const MockModule& mod, uint8_t out[32]);
    void build_psu_reply(MockModule& mod, uint8_t out[32]);
    void build_l1060_reply(MockModule& mod, uint8_t out[32]);
    void apply_ctrl_tlv(MockModule& mod, const uint8_t pkt[32]);

    std::array<MockModule, radio::kNumSlots> modules_{};
    MockPairCandidate pair_candidate_{};
    std::array<uint8_t, hal::kStockSettingsLen> stock_settings_{};
    std::vector<uint8_t> spi_flash_{};

    bool probe_ok_ = true;
    uint32_t tx_total_ = 0;

    bool rx_active_ = false;
    uint8_t rx_ch_ = 0;
    uint8_t rx_addr_[5]{};

    bool reply_pending_ = false;
    bool no_reply_on_0c_ = false;
    uint8_t rx_delay_polls_ = 0;
    uint8_t reply_delay_left_ = 0;
    uint8_t reply_ch_ = 0;
    uint8_t reply_addr_[5]{};
    uint8_t reply_pkt_[32]{};
};

}  // namespace sim
