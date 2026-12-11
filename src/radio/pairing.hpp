// SPDX-License-Identifier: MIT
// OpenMDP — Read-only pairing loader (stock 0x0803C000 settings, minimal FAT12/16/32
// RX_ADDR.TXT reader over W25Q64 SPI flash, and BKDR-131 UID-hash fallback).

#pragma once

#include <cstddef>
#include <cstdint>

#include "hal/radio_hal.hpp"
#include "radio/slot_state.hpp"

namespace radio {

inline constexpr size_t kMaxRxAddrTxtLen = 1024;

struct StockSettingsSlot {
    bool has_uid = false;
    uint8_t uid[4]{};
    uint16_t color_rgb565 = 0;
    ModuleType type = ModuleType::Unknown;
};

struct StockSettings {
    StockSettingsSlot slots[kNumSlots]{};
    uint8_t buzzer_volume = 3;
    bool valid = false;
};

struct RxAddrSlot {
    bool has_addr = false;
    bool has_freq = false;
    uint8_t addr[hal::kRadioAddrLen]{};  // nRF24 LSB-first wire order
    uint8_t rf_ch = 27;                  // 5..78 (2400 + rf_ch MHz)
};

struct RxAddrTable {
    RxAddrSlot slots[kNumSlots]{};
    uint8_t count = 0;  // Number of slots with valid addresses
};

struct PairingLoadSummary {
    bool stock_settings_ok = false;
    bool rx_addr_found = false;
    bool used_fallback = false;
    uint32_t spi_flash_id = 0;
    uint8_t paired_mask = 0;
    uint8_t buzzer_volume = 3;
};

// Default sane RGB565 channel accent colors when stock flash has 0x0000 or 0xFFFF.
[[nodiscard]] constexpr uint16_t default_slot_color(uint8_t slot) noexcept {
    switch (slot) {
        case 0:  return 0x05E8u;  // Emerald green
        case 1:  return 0x4B5Eu;  // Sky blue
        case 2:  return 0xB81Cu;  // Violet / magenta
        case 3:  return 0xF9A6u;  // Coral / orange
        case 4:  return 0x3EEFu;  // Teal / cyan
        case 5:  return 0xFEA0u;  // Amber / yellow
        default: return 0xFFFFu;
    }
}

// BKDR-131 hash over 12-byte STM32 Unique Device ID (0x1FFFF7E8..0x1FFFF7F3).
[[nodiscard]] uint32_t bkdr131_hash(const uint8_t uid12[12]) noexcept;

// Default RF channel (5..78) derived from BKDR-131 hash: ((h & 0xFF) * 73) / 255 + 5.
[[nodiscard]] uint8_t derive_default_rf_ch(uint32_t uid_hash) noexcept;

// Default 5-byte nRF24 LSB-first slot address derived from BKDR-131 hash and slot 0..5.
void derive_slot_addr(uint32_t uid_hash, uint8_t slot,
                      uint8_t out_addr[hal::kRadioAddrLen]) noexcept;

// Parse the 96-byte stock settings header read from 0x0803C000..0x0803C05F.
[[nodiscard]] bool parse_stock_settings_96b(const uint8_t raw[hal::kStockSettingsLen],
                                            StockSettings& out) noexcept;

// Parse RX_ADDR.TXT text (e.g. "Addr1=4b:aa:43:ee:e1\r\nFreq1[2405,2478]MHz=2473\r\n").
// Returns true iff at least one valid slot address was parsed.
[[nodiscard]] bool parse_rx_addr_txt(const char* text, size_t len,
                                     RxAddrTable& out) noexcept;

// Read-only minimal FAT12/16/32 root-directory lookup for RX_ADDR.TXT over PairingSource.
// Handles 512 B..4096 B sectors and both MBR and superfloppy VBR layouts.
// Reads up to `max_len` bytes into `out_buf` and stores byte count in `out_len`.
[[nodiscard]] bool read_fat_rx_addr_txt(const hal::PairingSource& src,
                                        char* out_buf, size_t max_len,
                                        size_t& out_len) noexcept;

// High-level read-only pairing loader: combines 0x0803C000 stock settings + W25Q64
// RX_ADDR.TXT (with BKDR-131 fallback if RX_ADDR.TXT is absent) into `slots[0..5]`.
[[nodiscard]] PairingLoadSummary load_pairing(const hal::PairingSource& src,
                                              uint32_t uid_hash,
                                              SlotState slots[kNumSlots]) noexcept;

}  // namespace radio
