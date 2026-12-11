// SPDX-License-Identifier: MIT
// OpenMDP — Simulated W25Q64 8 MiB SPI NOR flash backend for host SDL2 & unit tests.
// Models exact W25Q64 NOR bit-AND programming, 4 KiB sector erase, non-blocking WIP
// busy polling, read-only lower FAT region audit, torn writes, and optional file backing.

#pragma once

#include "hal/flash_log_hal.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace sim {

class MockFlashLog {
public:
    MockFlashLog();

    [[nodiscard]] hal::SpiFlashLog spi_flash_log() noexcept;

    // Optional file persistence for the 1 MiB log region [0x700000, 0x800000).
    bool attach_file(const std::string& path);

    // Reset log region to erased 0xFF, clear counters, and install a safe 32 KiB FAT12 at offset 0.
    void reset();

    // Reset ONLY the 1 MiB log region to erased 0xFF (preserves lower FAT image).
    void erase_log_region_all();

    // --- FAT / MBR Lower Region Image Builders (for safety verification tests) ---
    void clear_low_region();
    void write_low_region_raw(uint32_t offset, const uint8_t* data, size_t len);
    void install_fat12_superfloppy(uint32_t total_bytes = 32768u);
    void install_fat16_superfloppy(uint32_t total_bytes);
    void install_fat32_superfloppy(uint32_t total_bytes);
    void install_mbr_fat16(uint32_t part_lba, uint32_t part_sectors,
                           uint32_t lba_unit_bytes, uint32_t vbr_bytes);

    // --- Timing & Fault Injection Hooks ---
    void set_flash_id(uint32_t id) noexcept { flash_id_ = id; }
    void set_erase_busy_polls(uint32_t polls) noexcept { erase_busy_polls_ = polls; }
    void set_program_busy_polls(uint32_t polls) noexcept { program_busy_polls_ = polls; }
    void set_stuck_busy(bool stuck) noexcept { stuck_busy_ = stuck; }
    void set_fail_reads(bool fail) noexcept { fail_reads_ = fail; }
    void set_fail_writes(bool fail) noexcept { fail_writes_ = fail; }

    // Inject a torn write on the next program_page_start: only the first `n` bytes are
    // written (rest remain 0xFF), simulating sudden power loss mid-program.
    void inject_next_torn_write(size_t partial_bytes) noexcept {
        torn_write_armed_ = true;
        torn_write_bytes_ = partial_bytes;
    }

    // Corrupt a single byte directly in the log region [0x700000, 0x800000).
    void corrupt_log_byte(uint32_t offset, uint8_t xor_mask) noexcept;

    // Directly overwrite raw bytes in the log region (for simulating mid-erase power loss).
    void force_log_bytes(uint32_t offset, const uint8_t* data, size_t len) noexcept;

    // Read raw byte from log region [0x700000, 0x800000).
    [[nodiscard]] uint8_t raw_log_byte(uint32_t offset) const noexcept;

    // --- Audit & Wear-Leveling Counters ---
    [[nodiscard]] uint32_t total_erases() const noexcept { return total_erases_; }
    [[nodiscard]] uint32_t total_programs() const noexcept { return total_programs_; }
    [[nodiscard]] uint32_t protected_write_attempts() const noexcept {
        return protected_write_attempts_;
    }
    [[nodiscard]] uint32_t nor_violation_count() const noexcept { return nor_violation_count_; }
    [[nodiscard]] uint32_t sector_erase_count(uint32_t sec_idx) const noexcept {
        return (sec_idx < hal::kW25q64LogSectors) ? sector_erases_[sec_idx] : 0u;
    }

private:
    static uint32_t ops_read_id(void* ctx);
    static bool ops_is_busy(void* ctx);
    static bool ops_read(void* ctx, uint32_t offset, uint8_t* dst, size_t len);
    static bool ops_erase_sector_start(void* ctx, uint32_t offset);
    static bool ops_program_page_start(void* ctx, uint32_t offset,
                                       const uint8_t* data, size_t len);

    void finish_pending_op();
    void persist_file() const;

    enum class PendingOp : uint8_t { None = 0, Erase = 1, Program = 2 };

    // Sparse segments for lower flash [0x000000, 0x700000) (FAT BPB / MBR / VBR).
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> low_segments_{};

    // Contiguous 1 MiB backing store for reserved log region [0x700000, 0x800000).
    std::vector<uint8_t> log_mem_{};

    std::array<uint32_t, hal::kW25q64LogSectors> sector_erases_{};
    uint32_t flash_id_ = 0xEF16u;  // Winbond W25Q64
    uint32_t erase_busy_polls_ = 0u;
    uint32_t program_busy_polls_ = 0u;
    uint32_t busy_polls_left_ = 0u;

    PendingOp pending_op_ = PendingOp::None;
    uint32_t pending_offset_ = 0u;
    std::vector<uint8_t> pending_data_{};

    bool stuck_busy_ = false;
    bool fail_reads_ = false;
    bool fail_writes_ = false;
    bool torn_write_armed_ = false;
    size_t torn_write_bytes_ = 0u;

    uint32_t total_erases_ = 0u;
    uint32_t total_programs_ = 0u;
    uint32_t protected_write_attempts_ = 0u;
    uint32_t nor_violation_count_ = 0u;

    std::string backing_path_{};
};

}  // namespace sim
