// SPDX-License-Identifier: MIT
// OpenMDP — Simulated 2x2048 B NOR flash ConfigStore (STM32F103HD flash semantics).

#include "sim/mock_config.hpp"

#include <cstring>
#include <fstream>

namespace sim {

MockConfigStore::MockConfigStore() {
    reset_erased();
}

void MockConfigStore::reset_erased() {
    for (auto& page : pages_) {
        page.fill(0xFFu);
    }
    erase_counts_.fill(0u);
    write_counts_.fill(0u);
    fail_writes_ = false;
}

bool MockConfigStore::attach_file(const std::string& path) {
    backing_path_ = path;
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        // File does not exist yet: keep erased 0xFF pages until first save.
        return true;
    }
    for (auto& page : pages_) {
        page.fill(0xFFu);
        in.read(reinterpret_cast<char*>(page.data()),
                static_cast<std::streamsize>(page.size()));
    }
    return true;
}

void MockConfigStore::persist_file() const {
    if (backing_path_.empty()) {
        return;
    }
    std::ofstream out(backing_path_, std::ios::binary | std::ios::trunc);
    if (!out) {
        return;
    }
    for (const auto& page : pages_) {
        out.write(reinterpret_cast<const char*>(page.data()),
                  static_cast<std::streamsize>(page.size()));
    }
}

void MockConfigStore::corrupt_byte(uint8_t page_idx, uint16_t offset, uint8_t xor_mask) noexcept {
    if (page_idx < hal::kConfigPageCount && offset < hal::kConfigPageSize) {
        pages_[page_idx][offset] ^= xor_mask;
    }
}

hal::ConfigStore MockConfigStore::config_store() noexcept {
    static constexpr hal::ConfigStoreOps kOps{
        .read_page = &MockConfigStore::ops_read_page,
        .erase_page = &MockConfigStore::ops_erase_page,
        .write_halfwords = &MockConfigStore::ops_write_halfwords,
    };
    return hal::ConfigStore{&kOps, this};
}

bool MockConfigStore::ops_read_page(void* ctx, uint8_t page_idx, uint8_t* dst, size_t len) {
    if (!ctx || !dst || page_idx >= hal::kConfigPageCount || len > hal::kConfigPageSize) {
        return false;
    }
    const auto& self = *static_cast<const MockConfigStore*>(ctx);
    std::memcpy(dst, self.pages_[page_idx].data(), len);
    return true;
}

bool MockConfigStore::ops_erase_page(void* ctx, uint8_t page_idx) {
    if (!ctx || page_idx >= hal::kConfigPageCount) {
        return false;
    }
    auto& self = *static_cast<MockConfigStore*>(ctx);
    if (self.fail_writes_) {
        return false;
    }
    self.pages_[page_idx].fill(0xFFu);
    ++self.erase_counts_[page_idx];
    self.persist_file();
    return true;
}

bool MockConfigStore::ops_write_halfwords(void* ctx, uint8_t page_idx, uint16_t offset,
                                          const uint16_t* data, size_t count) {
    if (!ctx || page_idx >= hal::kConfigPageCount || (offset & 1u) != 0u ||
        (!data && count > 0u)) {
        return false;
    }
    const uint32_t end = static_cast<uint32_t>(offset) + static_cast<uint32_t>(count) * 2u;
    if (end > hal::kConfigPageSize) {
        return false;
    }
    auto& self = *static_cast<MockConfigStore*>(ctx);
    if (self.fail_writes_) {
        return false;
    }

    auto& page = self.pages_[page_idx];
    // Enforce STM32F103 NOR flash semantics: target halfword must be erased (0xFFFF)
    // before programming, and bits can only transition 1 -> 0.
    for (size_t i = 0; i < count; ++i) {
        const size_t pos = static_cast<size_t>(offset) + i * 2u;
        const uint16_t existing = static_cast<uint16_t>(page[pos]) |
                                  static_cast<uint16_t>(static_cast<uint16_t>(page[pos + 1u]) << 8);
        if (existing != 0xFFFFu) {
            return false;
        }
        const uint16_t programmed = static_cast<uint16_t>(existing & data[i]);
        page[pos] = static_cast<uint8_t>(programmed & 0xFFu);
        page[pos + 1u] = static_cast<uint8_t>((programmed >> 8) & 0xFFu);
    }

    ++self.write_counts_[page_idx];
    self.persist_file();
    return true;
}

}  // namespace sim
