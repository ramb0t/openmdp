// SPDX-License-Identifier: MIT
// OpenMDP — Simulated 2x2048 B NOR flash ConfigStore (with optional file backing & test hooks).

#pragma once

#include "hal/config_hal.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace sim {

class MockConfigStore {
public:
    MockConfigStore();

    [[nodiscard]] hal::ConfigStore config_store() noexcept;

    // Optional file persistence (4096-byte raw 2-page flash image).
    bool attach_file(const std::string& path);

    // Reset both pages to erased 0xFF state and zero counters.
    void reset_erased();

    // Test hooks for torn-write / corruption / wear verification.
    void corrupt_byte(uint8_t page_idx, uint16_t offset, uint8_t xor_mask) noexcept;
    void set_fail_writes(bool fail) noexcept { fail_writes_ = fail; }
    [[nodiscard]] uint32_t erase_count(uint8_t page_idx) const noexcept {
        return (page_idx < hal::kConfigPageCount) ? erase_counts_[page_idx] : 0u;
    }
    [[nodiscard]] uint32_t write_count(uint8_t page_idx) const noexcept {
        return (page_idx < hal::kConfigPageCount) ? write_counts_[page_idx] : 0u;
    }
    [[nodiscard]] const uint8_t* raw_page(uint8_t page_idx) const noexcept {
        return (page_idx < hal::kConfigPageCount) ? pages_[page_idx].data() : nullptr;
    }

private:
    static bool ops_read_page(void* ctx, uint8_t page_idx, uint8_t* dst, size_t len);
    static bool ops_erase_page(void* ctx, uint8_t page_idx);
    static bool ops_write_halfwords(void* ctx, uint8_t page_idx, uint16_t offset,
                                    const uint16_t* data, size_t count);

    void persist_file() const;

    std::array<std::array<uint8_t, hal::kConfigPageSize>, hal::kConfigPageCount> pages_{};
    std::array<uint32_t, hal::kConfigPageCount> erase_counts_{};
    std::array<uint32_t, hal::kConfigPageCount> write_counts_{};
    std::string backing_path_{};
    bool fail_writes_ = false;
};

}  // namespace sim
