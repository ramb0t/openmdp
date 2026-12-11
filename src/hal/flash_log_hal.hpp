// SPDX-License-Identifier: MIT
// OpenMDP — Hardware Abstraction Layer interface for non-blocking W25Q64 SPI NOR
// telemetry ring-buffer storage.
//
// CRITICAL SAFETY CONTRACT:
// - W25Q64 is 8 MiB (0x000000..0x7FFFFF, 2048 x 4 KiB sectors, 256 B program pages).
// - Lower flash hosts the stock FAT filesystem containing RX_ADDR.TXT.
// - Writes and erases are STRICTLY hard-bounded to the top 1 MiB reserved log region:
//     [0x700000, 0x800000) (256 sectors x 4 KiB = 1,048,576 B)
// - Backends MUST reject any erase or program outside [kW25q64LogBase, kW25q64SizeBytes),
//   and upper layers MUST additionally verify via runtime FAT BPB/MBR parsing that the
//   stock FAT volume does not overlap the log region before enabling any write.
// - Erase and program operations MUST be non-blocking: start the SPI command and return
//   immediately; completion is polled via is_busy() (W25Q64 SR1 WIP bit).

#pragma once

#include <cstddef>
#include <cstdint>

namespace hal {

inline constexpr uint32_t kW25q64TotalSize   = 8u * 1024u * 1024u;  // 8 MiB (0x800000)
inline constexpr uint32_t kW25q64SectorSize  = 4096u;               // 4 KiB erase sector
inline constexpr uint32_t kW25q64PageSize    = 256u;                // 256 B program page

// Reserved top 1 MiB region for OpenMDP telemetry ring buffer.
inline constexpr uint32_t kW25q64LogBase     = 0x700000u;           // 7 MiB mark
inline constexpr uint32_t kW25q64LogSize     = 0x100000u;           // 1 MiB
inline constexpr uint32_t kW25q64LogEnd      = kW25q64LogBase + kW25q64LogSize;
inline constexpr uint32_t kW25q64LogSectors  = kW25q64LogSize / kW25q64SectorSize;  // 256

static_assert(kW25q64LogEnd == kW25q64TotalSize, "Log region must end at 8 MiB");
static_assert((kW25q64LogBase % kW25q64SectorSize) == 0u, "Log base must be 4 KiB aligned");
static_assert((kW25q64LogSize % kW25q64SectorSize) == 0u, "Log size must be multiple of 4 KiB");

// Virtual-free function table for non-blocking W25Q64 telemetry flash operations.
struct SpiFlashLogOps {
    // Read W25Q64 Manufacturer/Device ID (0x90 00 00 00; expected 0xEF16 for Winbond W25Q64
    // or 0xC816 for GigaDevice GD25Q64).
    uint32_t (*read_id)(void* ctx) = nullptr;

    // Non-blocking poll of Status Register-1 WIP/BUSY bit (opcode 0x05, bit 0).
    // Returns true while an erase or program cycle is in progress.
    bool (*is_busy)(void* ctx) = nullptr;

    // Read `len` bytes from anywhere in [0, kW25q64TotalSize) (used for sector 0 FAT BPB
    // verification and log region reads). Fails if flash is currently busy.
    bool (*read)(void* ctx, uint32_t offset, uint8_t* dst, size_t len) = nullptr;

    // Start non-blocking 4 KiB sector erase (0x06 + 0x20) at 4 KiB-aligned `offset`.
    // MUST refuse if busy, unaligned, or outside [kW25q64LogBase, kW25q64LogEnd).
    bool (*erase_sector_start)(void* ctx, uint32_t offset) = nullptr;

    // Start non-blocking page program (0x06 + 0x02) of `len` bytes (1..256 B) that MUST NOT
    // cross a 256-byte page boundary.
    // MUST refuse if busy or outside [kW25q64LogBase, kW25q64LogEnd).
    bool (*program_page_start)(void* ctx, uint32_t offset,
                               const uint8_t* data, size_t len) = nullptr;
};

struct SpiFlashLog {
    const SpiFlashLogOps* ops = nullptr;
    void* ctx = nullptr;

    [[nodiscard]] bool valid() const noexcept {
        return ops != nullptr && ops->read_id != nullptr && ops->is_busy != nullptr &&
               ops->read != nullptr && ops->erase_sector_start != nullptr &&
               ops->program_page_start != nullptr;
    }

    [[nodiscard]] uint32_t read_id() const noexcept {
        return (ops && ops->read_id) ? ops->read_id(ctx) : 0u;
    }

    [[nodiscard]] bool is_busy() const noexcept {
        return (ops && ops->is_busy) ? ops->is_busy(ctx) : false;
    }

    [[nodiscard]] bool read(uint32_t offset, uint8_t* dst, size_t len) const noexcept {
        if (!ops || !ops->read || (dst == nullptr && len > 0u)) {
            return false;
        }
        if (offset > kW25q64TotalSize || len > (kW25q64TotalSize - offset)) {
            return false;
        }
        return ops->read(ctx, offset, dst, len);
    }

    [[nodiscard]] bool erase_sector_start(uint32_t offset) const noexcept {
        if (!ops || !ops->erase_sector_start) {
            return false;
        }
        if ((offset & (kW25q64SectorSize - 1u)) != 0u) {
            return false;
        }
        if (offset < kW25q64LogBase || offset > (kW25q64LogEnd - kW25q64SectorSize)) {
            return false;
        }
        return ops->erase_sector_start(ctx, offset);
    }

    [[nodiscard]] bool program_page_start(uint32_t offset, const uint8_t* data,
                                          size_t len) const noexcept {
        if (!ops || !ops->program_page_start || data == nullptr || len == 0u ||
            len > kW25q64PageSize) {
            return false;
        }
        if (offset < kW25q64LogBase || offset >= kW25q64LogEnd ||
            len > (kW25q64LogEnd - offset)) {
            return false;
        }
        // W25Q64 0x02 Page Program wraps within a 256-byte page; reject cross-page writes.
        const uint32_t page_off = offset & (kW25q64PageSize - 1u);
        if (page_off + len > kW25q64PageSize) {
            return false;
        }
        return ops->program_page_start(ctx, offset, data, len);
    }
};

}  // namespace hal
