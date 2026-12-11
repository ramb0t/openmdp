// SPDX-License-Identifier: MIT
// OpenMDP — Hardware Abstraction Layer interface for persistent OpenMDP flash config
// (STM32F103HD internal flash pages 121..122: 0x0803C800..0x0803D7FF, 2 x 2 KiB).

#pragma once

#include <cstddef>
#include <cstdint>

namespace hal {

inline constexpr uint32_t kConfigPageSize = 2048u;
inline constexpr uint8_t kConfigPageCount = 2u;

// Virtual-free function table for 2-page ping-pong NOR flash config storage.
// Page 0 = 0x0803C800..0x0803CFFF, Page 1 = 0x0803D000..0x0803D7FF.
// Backends MUST enforce strict bounds and NEVER access outside those two pages.
struct ConfigStoreOps {
    // Read `len` bytes (<= kConfigPageSize) from start of `page_idx` (0 or 1).
    bool (*read_page)(void* ctx, uint8_t page_idx, uint8_t* dst, size_t len) = nullptr;

    // Erase the full 2048-byte flash page `page_idx` (0 or 1) to 0xFF.
    bool (*erase_page)(void* ctx, uint8_t page_idx) = nullptr;

    // Program `count` aligned 16-bit halfwords at byte `offset` (must be even) within `page_idx`.
    bool (*write_halfwords)(void* ctx, uint8_t page_idx, uint16_t offset,
                            const uint16_t* data, size_t count) = nullptr;
};

struct ConfigStore {
    static constexpr uint32_t kConfigPageSize = hal::kConfigPageSize;
    static constexpr uint8_t kConfigPageCount = hal::kConfigPageCount;

    const ConfigStoreOps* ops = nullptr;
    void* ctx = nullptr;

    [[nodiscard]] bool valid() const noexcept { return ops != nullptr; }

    [[nodiscard]] bool read_page(uint8_t page_idx, uint8_t* dst, size_t len) const noexcept {
        if (!ops || !ops->read_page || page_idx >= kConfigPageCount || dst == nullptr ||
            len > kConfigPageSize) {
            return false;
        }
        return ops->read_page(ctx, page_idx, dst, len);
    }

    [[nodiscard]] bool erase_page(uint8_t page_idx) const noexcept {
        if (!ops || !ops->erase_page || page_idx >= kConfigPageCount) {
            return false;
        }
        return ops->erase_page(ctx, page_idx);
    }

    [[nodiscard]] bool write_halfwords(uint8_t page_idx, uint16_t offset,
                                       const uint16_t* data, size_t count) const noexcept {
        if (!ops || !ops->write_halfwords || page_idx >= kConfigPageCount ||
            (offset & 1u) != 0u || (data == nullptr && count > 0u)) {
            return false;
        }
        const uint32_t end_byte = static_cast<uint32_t>(offset) + static_cast<uint32_t>(count) * 2u;
        if (end_byte > kConfigPageSize) {
            return false;
        }
        return ops->write_halfwords(ctx, page_idx, offset, data, count);
    }
};

}  // namespace hal
