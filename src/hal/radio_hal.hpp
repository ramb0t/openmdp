// SPDX-License-Identifier: MIT
// OpenMDP — Hardware Abstraction Layer interfaces for Si24R1 2.4 GHz radio
// and read-only stock pairing storage (STM32 internal flash 0x0803C000 + W25Q64 SPI flash).

#pragma once

#include <cstddef>
#include <cstdint>

namespace hal {

inline constexpr size_t kRadioAddrLen = 5;
inline constexpr size_t kRadioPacketLen = 32;
inline constexpr size_t kStockSettingsLen = 96;

// Virtual-free function table for the Si24R1 / nRF24L01+ radio driver.
// Backends supply a static constexpr RadioOps instance and an optional ctx pointer.
struct RadioOps {
    // SPI connectivity / presence self-test (e.g., 5x 0xA5 TX_ADDR write/readback).
    bool (*probe)(void* ctx) = nullptr;

    // Transmit one 32-byte ESB packet on `rf_ch` (5..78) to 5-byte LSB-first `addr`.
    // Returns true iff hardware Enhanced ShockBurst auto-ACK (TX_DS) succeeded.
    bool (*tx_packet)(void* ctx, uint8_t rf_ch, const uint8_t addr[kRadioAddrLen],
                      const uint8_t pkt[kRadioPacketLen]) = nullptr;

    // Switch transceiver into PRX mode listening on `rf_ch` and 5-byte LSB-first `addr`.
    void (*start_rx)(void* ctx, uint8_t rf_ch, const uint8_t addr[kRadioAddrLen]) = nullptr;

    // Non-blocking poll for a received 32-byte packet.
    // Returns true and populates `out_pkt` when a payload was received.
    bool (*poll_rx)(void* ctx, uint8_t out_pkt[kRadioPacketLen]) = nullptr;

    // De-assert CE and place transceiver into standby.
    void (*standby)(void* ctx) = nullptr;
};

struct RadioDriver {
    const RadioOps* ops = nullptr;
    void* ctx = nullptr;

    [[nodiscard]] bool valid() const noexcept { return ops != nullptr; }

    [[nodiscard]] bool probe() const noexcept {
        return (ops && ops->probe) ? ops->probe(ctx) : false;
    }

    [[nodiscard]] bool tx_packet(uint8_t rf_ch, const uint8_t addr[kRadioAddrLen],
                                 const uint8_t pkt[kRadioPacketLen]) const noexcept {
        return (ops && ops->tx_packet) ? ops->tx_packet(ctx, rf_ch, addr, pkt) : false;
    }

    void start_rx(uint8_t rf_ch, const uint8_t addr[kRadioAddrLen]) const noexcept {
        if (ops && ops->start_rx) {
            ops->start_rx(ctx, rf_ch, addr);
        }
    }

    [[nodiscard]] bool poll_rx(uint8_t out_pkt[kRadioPacketLen]) const noexcept {
        return (ops && ops->poll_rx) ? ops->poll_rx(ctx, out_pkt) : false;
    }

    void standby() const noexcept {
        if (ops && ops->standby) {
            ops->standby(ctx);
        }
    }
};

// Virtual-free function table for read-only pairing storage.
// Strictly read-only: OpenMDP never erases or writes stock 0x0803C000 or W25Q64 in M1.
struct PairingOps {
    // Read the 96-byte stock settings header at 0x0803C000..0x0803C05F.
    bool (*read_stock_settings)(void* ctx, uint8_t out_96b[kStockSettingsLen]) = nullptr;

    // Read `len` bytes from external W25Q64 SPI flash starting at byte `offset`.
    bool (*read_spi_flash)(void* ctx, uint32_t offset, uint8_t* buf, size_t len) = nullptr;

    // Read W25Q64 manufacturer/device ID (e.g., 0xEF16 for W25Q64) for diagnostics.
    uint32_t (*spi_flash_id)(void* ctx) = nullptr;
};

struct PairingSource {
    const PairingOps* ops = nullptr;
    void* ctx = nullptr;

    [[nodiscard]] bool valid() const noexcept { return ops != nullptr; }

    [[nodiscard]] bool read_stock_settings(uint8_t out_96b[kStockSettingsLen]) const noexcept {
        return (ops && ops->read_stock_settings) ? ops->read_stock_settings(ctx, out_96b) : false;
    }

    [[nodiscard]] bool read_spi_flash(uint32_t offset, uint8_t* buf, size_t len) const noexcept {
        return (ops && ops->read_spi_flash) ? ops->read_spi_flash(ctx, offset, buf, len) : false;
    }

    [[nodiscard]] uint32_t spi_flash_id() const noexcept {
        return (ops && ops->spi_flash_id) ? ops->spi_flash_id(ctx) : 0u;
    }
};

}  // namespace hal
