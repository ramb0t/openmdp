// SPDX-License-Identifier: MIT
// OpenMDP — Simulated W25Q64 8 MiB SPI NOR flash backend implementation.

#include "sim/mock_flash_log.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>

namespace sim {

namespace {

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

std::array<uint8_t, 512> make_fat_bpb(uint16_t bps, uint8_t spc, uint16_t rsvd,
                                      uint8_t num_fats, uint16_t root_ent,
                                      uint32_t total_secs, uint32_t fat_sz,
                                      bool is_fat32) {
    std::array<uint8_t, 512> bpb{};
    bpb[0] = 0xEBu;
    bpb[1] = 0x3Cu;
    bpb[2] = 0x90u;
    std::memcpy(bpb.data() + 3, "OPENMDP ", 8);
    put_u16_le(bpb.data() + 11, bps);
    bpb[13] = spc;
    put_u16_le(bpb.data() + 14, rsvd);
    bpb[16] = num_fats;
    put_u16_le(bpb.data() + 17, is_fat32 ? 0u : root_ent);
    if (total_secs <= 0xFFFFu && !is_fat32) {
        put_u16_le(bpb.data() + 19, static_cast<uint16_t>(total_secs));
    } else {
        put_u16_le(bpb.data() + 19, 0u);
        put_u32_le(bpb.data() + 32, total_secs);
    }
    bpb[21] = 0xF8u;
    if (is_fat32) {
        put_u16_le(bpb.data() + 22, 0u);
        put_u32_le(bpb.data() + 36, fat_sz);
        put_u32_le(bpb.data() + 44, 2u);  // RootClus = 2
        std::memcpy(bpb.data() + 82, "FAT32   ", 8);
    } else {
        put_u16_le(bpb.data() + 22, static_cast<uint16_t>(fat_sz));
        std::memcpy(bpb.data() + 54, (total_secs < 4100u) ? "FAT12   " : "FAT16   ", 8);
    }
    bpb[510] = 0x55u;
    bpb[511] = 0xAAu;
    return bpb;
}

}  // namespace

MockFlashLog::MockFlashLog() {
    reset();
}

void MockFlashLog::reset() {
    log_mem_.assign(hal::kW25q64LogSize, 0xFFu);
    sector_erases_.fill(0u);
    flash_id_ = 0xEF16u;
    erase_busy_polls_ = 0u;
    program_busy_polls_ = 0u;
    busy_polls_left_ = 0u;
    pending_op_ = PendingOp::None;
    pending_offset_ = 0u;
    pending_data_.clear();
    stuck_busy_ = false;
    fail_reads_ = false;
    fail_writes_ = false;
    torn_write_armed_ = false;
    torn_write_bytes_ = 0u;
    total_erases_ = 0u;
    total_programs_ = 0u;
    protected_write_attempts_ = 0u;
    nor_violation_count_ = 0u;
    install_fat12_superfloppy(32768u);
}

void MockFlashLog::erase_log_region_all() {
    log_mem_.assign(hal::kW25q64LogSize, 0xFFu);
    busy_polls_left_ = 0u;
    pending_op_ = PendingOp::None;
}

bool MockFlashLog::attach_file(const std::string& path) {
    backing_path_ = path;
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return true;  // File not created yet; keep erased log region until first write.
    }
    log_mem_.assign(hal::kW25q64LogSize, 0xFFu);
    in.read(reinterpret_cast<char*>(log_mem_.data()),
            static_cast<std::streamsize>(log_mem_.size()));
    return true;
}

void MockFlashLog::persist_file() const {
    if (backing_path_.empty()) {
        return;
    }
    std::ofstream out(backing_path_, std::ios::binary | std::ios::trunc);
    if (!out) {
        return;
    }
    out.write(reinterpret_cast<const char*>(log_mem_.data()),
              static_cast<std::streamsize>(log_mem_.size()));
}

void MockFlashLog::clear_low_region() {
    low_segments_.clear();
}

void MockFlashLog::write_low_region_raw(uint32_t offset, const uint8_t* data, size_t len) {
    if (!data || len == 0u || offset >= hal::kW25q64LogBase) {
        return;
    }
    const size_t clamped = std::min<size_t>(len, hal::kW25q64LogBase - offset);
    low_segments_.emplace_back(offset, std::vector<uint8_t>(data, data + clamped));
}

void MockFlashLog::install_fat12_superfloppy(uint32_t total_bytes) {
    clear_low_region();
    const uint32_t total_secs = std::max<uint32_t>(16u, total_bytes / 512u);
    const auto bpb = make_fat_bpb(512u, 1u, 1u, 1u, 16u, total_secs, 1u, false);
    write_low_region_raw(0u, bpb.data(), bpb.size());
}

void MockFlashLog::install_fat16_superfloppy(uint32_t total_bytes) {
    clear_low_region();
    const uint32_t total_secs = std::max<uint32_t>(64u, total_bytes / 512u);
    // Use 1 sector/cluster for smaller or 2 for larger so cluster count is always valid FAT16 (>= 4085).
    const uint8_t spc = (total_secs >= 8192u) ? 1u : 1u;
    const uint32_t fat_sz = std::max<uint32_t>(16u, (total_secs / spc) / 256u + 1u);
    const auto bpb = make_fat_bpb(512u, spc, 1u, 2u, 512u, total_secs, fat_sz, false);
    write_low_region_raw(0u, bpb.data(), bpb.size());
}

void MockFlashLog::install_fat32_superfloppy(uint32_t total_bytes) {
    clear_low_region();
    const uint32_t total_secs = std::max<uint32_t>(70000u, total_bytes / 512u);
    const auto bpb = make_fat_bpb(512u, 1u, 32u, 2u, 0u, total_secs, 512u, true);
    write_low_region_raw(0u, bpb.data(), bpb.size());
}

void MockFlashLog::install_mbr_fat16(uint32_t part_lba, uint32_t part_sectors,
                                     uint32_t lba_unit_bytes, uint32_t vbr_bytes) {
    clear_low_region();
    std::array<uint8_t, 512> mbr{};
    // Partition entry 0 at 0x1BE
    mbr[0x1BEu + 4u] = 0x06u;  // FAT16
    put_u32_le(mbr.data() + 0x1BEu + 8u, part_lba);
    put_u32_le(mbr.data() + 0x1BEu + 12u, part_sectors);
    mbr[510] = 0x55u;
    mbr[511] = 0xAAu;
    write_low_region_raw(0u, mbr.data(), mbr.size());

    const uint32_t vbr_off = part_lba * lba_unit_bytes;
    const uint32_t total_secs = std::max<uint32_t>(64u, vbr_bytes / 512u);
    const uint32_t fat_sz = std::max<uint32_t>(8u, total_secs / 256u + 1u);
    const auto bpb = make_fat_bpb(512u, 1u, 1u, 2u, 512u, total_secs, fat_sz, false);
    write_low_region_raw(vbr_off, bpb.data(), bpb.size());
}

void MockFlashLog::corrupt_log_byte(uint32_t offset, uint8_t xor_mask) noexcept {
    if (offset >= hal::kW25q64LogBase && offset < hal::kW25q64LogEnd) {
        log_mem_[offset - hal::kW25q64LogBase] ^= xor_mask;
    }
}

void MockFlashLog::force_log_bytes(uint32_t offset, const uint8_t* data, size_t len) noexcept {
    if (!data || offset < hal::kW25q64LogBase || offset >= hal::kW25q64LogEnd) {
        return;
    }
    const size_t n = std::min<size_t>(len, hal::kW25q64LogEnd - offset);
    std::memcpy(log_mem_.data() + (offset - hal::kW25q64LogBase), data, n);
}

uint8_t MockFlashLog::raw_log_byte(uint32_t offset) const noexcept {
    if (offset >= hal::kW25q64LogBase && offset < hal::kW25q64LogEnd) {
        return log_mem_[offset - hal::kW25q64LogBase];
    }
    return 0xFFu;
}

hal::SpiFlashLog MockFlashLog::spi_flash_log() noexcept {
    static constexpr hal::SpiFlashLogOps kOps{
        .read_id = &MockFlashLog::ops_read_id,
        .is_busy = &MockFlashLog::ops_is_busy,
        .read = &MockFlashLog::ops_read,
        .erase_sector_start = &MockFlashLog::ops_erase_sector_start,
        .program_page_start = &MockFlashLog::ops_program_page_start,
    };
    return hal::SpiFlashLog{&kOps, this};
}

void MockFlashLog::finish_pending_op() {
    if (pending_op_ == PendingOp::Erase) {
        const uint32_t rel = pending_offset_ - hal::kW25q64LogBase;
        std::memset(log_mem_.data() + rel, 0xFFu, hal::kW25q64SectorSize);
        const uint32_t sec_idx = rel / hal::kW25q64SectorSize;
        if (sec_idx < hal::kW25q64LogSectors) {
            ++sector_erases_[sec_idx];
        }
        ++total_erases_;
        persist_file();
    } else if (pending_op_ == PendingOp::Program) {
        const uint32_t rel = pending_offset_ - hal::kW25q64LogBase;
        size_t write_len = pending_data_.size();
        if (torn_write_armed_) {
            write_len = std::min(write_len, torn_write_bytes_);
            torn_write_armed_ = false;
        }
        for (size_t i = 0; i < write_len; ++i) {
            const uint8_t cur = log_mem_[rel + i];
            const uint8_t want = pending_data_[i];
            // Detect NOR flash violation: attempting to change a 0 bit back to 1 without erase.
            if ((want & static_cast<uint8_t>(~cur)) != 0u) {
                ++nor_violation_count_;
            }
            log_mem_[rel + i] = static_cast<uint8_t>(cur & want);
        }
        ++total_programs_;
        persist_file();
    }
    pending_op_ = PendingOp::None;
    pending_data_.clear();
}

uint32_t MockFlashLog::ops_read_id(void* ctx) {
    return ctx ? static_cast<MockFlashLog*>(ctx)->flash_id_ : 0u;
}

bool MockFlashLog::ops_is_busy(void* ctx) {
    if (!ctx) {
        return false;
    }
    auto& self = *static_cast<MockFlashLog*>(ctx);
    if (self.stuck_busy_) {
        return true;
    }
    if (self.pending_op_ == PendingOp::None) {
        return false;
    }
    if (self.busy_polls_left_ > 0u) {
        --self.busy_polls_left_;
        return true;
    }
    self.finish_pending_op();
    return false;
}

bool MockFlashLog::ops_read(void* ctx, uint32_t offset, uint8_t* dst, size_t len) {
    if (!ctx || (dst == nullptr && len > 0u)) {
        return false;
    }
    auto& self = *static_cast<MockFlashLog*>(ctx);
    if (self.fail_reads_ || self.stuck_busy_ || self.pending_op_ != PendingOp::None) {
        return false;
    }
    if (offset > hal::kW25q64TotalSize || len > (hal::kW25q64TotalSize - offset)) {
        return false;
    }

    for (size_t i = 0; i < len; ++i) {
        const uint32_t addr = offset + static_cast<uint32_t>(i);
        if (addr >= hal::kW25q64LogBase) {
            dst[i] = self.log_mem_[addr - hal::kW25q64LogBase];
        } else {
            uint8_t val = 0xFFu;
            for (const auto& seg : self.low_segments_) {
                if (addr >= seg.first && addr < seg.first + seg.second.size()) {
                    val = seg.second[addr - seg.first];
                }
            }
            dst[i] = val;
        }
    }
    return true;
}

bool MockFlashLog::ops_erase_sector_start(void* ctx, uint32_t offset) {
    if (!ctx) {
        return false;
    }
    auto& self = *static_cast<MockFlashLog*>(ctx);
    if (offset < hal::kW25q64LogBase) {
        ++self.protected_write_attempts_;
        return false;
    }
    if ((offset & (hal::kW25q64SectorSize - 1u)) != 0u ||
        offset > (hal::kW25q64LogEnd - hal::kW25q64SectorSize)) {
        return false;
    }
    if (self.fail_writes_ || self.stuck_busy_ || self.pending_op_ != PendingOp::None) {
        return false;
    }

    self.pending_op_ = PendingOp::Erase;
    self.pending_offset_ = offset;
    self.pending_data_.clear();
    self.busy_polls_left_ = self.erase_busy_polls_;
    if (self.busy_polls_left_ == 0u) {
        self.finish_pending_op();
    }
    return true;
}

bool MockFlashLog::ops_program_page_start(void* ctx, uint32_t offset,
                                          const uint8_t* data, size_t len) {
    if (!ctx || !data || len == 0u || len > hal::kW25q64PageSize) {
        return false;
    }
    auto& self = *static_cast<MockFlashLog*>(ctx);
    if (offset < hal::kW25q64LogBase) {
        ++self.protected_write_attempts_;
        return false;
    }
    if (offset >= hal::kW25q64LogEnd || len > (hal::kW25q64LogEnd - offset)) {
        return false;
    }
    const uint32_t page_off = offset & (hal::kW25q64PageSize - 1u);
    if (page_off + len > hal::kW25q64PageSize) {
        return false;
    }
    if (self.fail_writes_ || self.stuck_busy_ || self.pending_op_ != PendingOp::None) {
        return false;
    }

    self.pending_op_ = PendingOp::Program;
    self.pending_offset_ = offset;
    self.pending_data_.assign(data, data + len);
    self.busy_polls_left_ = self.program_busy_polls_;
    if (self.busy_polls_left_ == 0u) {
        self.finish_pending_op();
    }
    return true;
}

}  // namespace sim
