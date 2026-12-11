// SPDX-License-Identifier: MIT
// OpenMDP — Safe, power-loss-tolerant, non-blocking W25Q64 telemetry ring-buffer logger.

#include "config/telemetry_log.hpp"

#include <cstring>

#include "config/config_store.hpp"
#include "radio/slot_manager.hpp"

namespace config {

namespace {

// Known 64 Mbit (8 MiB) SPI NOR flash Mfr/Device IDs (opcode 0x90 00 00 00).
inline constexpr uint32_t kIdWinbondW25q64    = 0xEF16u;
inline constexpr uint32_t kIdGigaDevice25q64  = 0xC816u;

[[nodiscard]] constexpr uint16_t u16_le(const uint8_t* p, size_t off) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[off]) |
                                 (static_cast<uint16_t>(p[off + 1u]) << 8));
}

[[nodiscard]] constexpr uint32_t u32_le(const uint8_t* p, size_t off) noexcept {
    return static_cast<uint32_t>(p[off]) |
           (static_cast<uint32_t>(p[off + 1u]) << 8) |
           (static_cast<uint32_t>(p[off + 2u]) << 16) |
           (static_cast<uint32_t>(p[off + 3u]) << 24);
}

[[nodiscard]] bool is_all_ff(const uint8_t* buf, size_t len) noexcept {
    for (size_t i = 0; i < len; ++i) {
        if (buf[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

// Modular comparison for 32-bit sequence numbers (valid range 1..0xFFFFFFFE).
[[nodiscard]] constexpr bool seq_greater(uint32_t a, uint32_t b) noexcept {
    return static_cast<int32_t>(a - b) > 0;
}

[[nodiscard]] constexpr bool seq_less(uint32_t a, uint32_t b) noexcept {
    return static_cast<int32_t>(a - b) < 0;
}

// Parse a FAT12/16/32 Volume Boot Record BPB and return its total byte length.
[[nodiscard]] bool parse_fat_bpb_size(const uint8_t sec[512], uint64_t& volume_bytes_out) noexcept {
    const bool has_jmp = (sec[0] == 0xEBu || sec[0] == 0xE9u);
    const bool has_sig = (sec[510] == 0x55u && sec[511] == 0xAAu);
    // W3: Require valid 0x55AA boot sector signature (and standard x86 jump opcode).
    if (!has_sig || !has_jmp) {
        return false;
    }

    const uint16_t bps = u16_le(sec, 11u);
    if (bps != 512u && bps != 1024u && bps != 2048u && bps != 4096u) {
        return false;
    }

    const uint8_t spc = sec[13];
    if (spc == 0u || (spc & static_cast<uint8_t>(spc - 1u)) != 0u) {
        return false;
    }

    const uint16_t rsvd = u16_le(sec, 14u);
    const uint8_t num_fats = sec[16];
    const uint16_t root_ent = u16_le(sec, 17u);
    const uint16_t tot16 = u16_le(sec, 19u);
    const uint8_t media = sec[21];
    const uint16_t fatsz16 = u16_le(sec, 22u);
    const uint32_t tot32 = u32_le(sec, 32u);
    const uint32_t fatsz32 = u32_le(sec, 36u);

    if (rsvd == 0u || num_fats == 0u || num_fats > 2u) {
        return false;
    }
    if (media != 0xF0u && media < 0xF8u) {
        return false;
    }

    // W3: If both tot16 and tot32 are non-zero, take max(tot16, tot32) conservatively.
    uint32_t tot_sec = 0u;
    if (tot16 != 0u && tot32 != 0u) {
        tot_sec = (static_cast<uint32_t>(tot16) > tot32) ? static_cast<uint32_t>(tot16) : tot32;
    } else {
        tot_sec = (tot16 != 0u) ? static_cast<uint32_t>(tot16) : tot32;
    }
    const uint32_t fat_sz = (fatsz16 != 0u) ? static_cast<uint32_t>(fatsz16) : fatsz32;
    if (tot_sec == 0u || fat_sz == 0u) {
        return false;
    }

    const uint64_t root_dir_secs =
        ((static_cast<uint64_t>(root_ent) * 32ull) + (static_cast<uint64_t>(bps) - 1ull)) /
        static_cast<uint64_t>(bps);
    const uint64_t meta_secs = static_cast<uint64_t>(rsvd) +
                               static_cast<uint64_t>(num_fats) * static_cast<uint64_t>(fat_sz) +
                               root_dir_secs;
    if (static_cast<uint64_t>(tot_sec) <= meta_secs) {
        return false;
    }

    const uint64_t data_secs = static_cast<uint64_t>(tot_sec) - meta_secs;
    const uint64_t clus_cnt = data_secs / static_cast<uint64_t>(spc);
    if (clus_cnt == 0ull) {
        return false;
    }

    const bool is_fat32 = (root_ent == 0u && fatsz16 == 0u) || (clus_cnt >= 65525ull);
    if (is_fat32) {
        const uint32_t root_clus = u32_le(sec, 44u);
        if (root_clus < 2u) {
            return false;
        }
    } else if (root_ent == 0u) {
        return false;
    }

    volume_bytes_out = static_cast<uint64_t>(tot_sec) * static_cast<uint64_t>(bps);
    return volume_bytes_out > 0ull;
}

void build_snapshot_record(uint8_t ch_1based, const radio::SlotState& s,
                           uint32_t now_ms, LogRecord& rec) noexcept {
    std::memset(reinterpret_cast<uint8_t*>(&rec), 0, sizeof(rec));
    rec.magic = kLogRecordMagic;
    rec.version = kLogRecordVersion;
    rec.ch = ch_1based;
    rec.seq = 0u;  // Assigned when committed to flash
    rec.uptime_ms = now_ms;
    rec.out_mv = s.out_mv;
    rec.out_ma = s.out_ma;
    rec.out_mw = s.out_mw();
    rec.in_mv = s.in_mv;
    rec.temp_dc = s.temp_dc;
    rec.mode = static_cast<uint8_t>(s.mode);
    uint8_t flags = 0u;
    if (s.output_on) {
        flags |= kLogFlagOutputOn;
    }
    if (s.link == radio::LinkStatus::Online || s.link == radio::LinkStatus::Stale) {
        flags |= kLogFlagOnline;
    }
    if (s.locked) {
        flags |= kLogFlagLocked;
    }
    if (s.has_cal_trim()) {
        flags |= kLogFlagTrimmed;
    }
    flags |= static_cast<uint8_t>((s.error_flags & 0x0Fu) << 4);
    rec.flags = flags;
    rec.module_type = static_cast<uint8_t>(s.type);
    rec.reserved = 0u;
    rec.crc32 = 0u;
}

}  // namespace

uint32_t compute_log_record_crc(const LogRecord& rec) noexcept {
    const auto* raw = reinterpret_cast<const uint8_t*>(&rec);
    return crc32_ieee(raw, offsetof(LogRecord, crc32));
}

bool validate_log_record(const LogRecord& rec) noexcept {
    if (rec.magic != kLogRecordMagic || rec.version != kLogRecordVersion) {
        return false;
    }
    if (rec.ch < 1u || rec.ch > radio::kNumSlots) {
        return false;
    }
    if (rec.seq == 0u || rec.seq == 0xFFFFFFFFu) {
        return false;
    }
    return rec.crc32 == compute_log_record_crc(rec);
}

FatVolumeCheck verify_flash_log_safety(const hal::SpiFlashLog& flash,
                                       uint32_t region_base,
                                       uint32_t region_sectors) noexcept {
    FatVolumeCheck res{};

    if (!flash.valid()) {
        res.status = FlashSafetyStatus::NoFlash;
        return res;
    }

    // Validate log region geometry strictly inside top reserved area [kW25q64LogBase, 8 MiB].
    if ((region_base & (hal::kW25q64SectorSize - 1u)) != 0u ||
        region_base < hal::kW25q64LogBase ||
        region_sectors < 2u ||
        region_sectors > hal::kW25q64LogSectors) {
        res.status = FlashSafetyStatus::InvalidRegion;
        return res;
    }
    const uint64_t region_end =
        static_cast<uint64_t>(region_base) +
        static_cast<uint64_t>(region_sectors) * static_cast<uint64_t>(hal::kW25q64SectorSize);
    if (region_end > hal::kW25q64LogEnd) {
        res.status = FlashSafetyStatus::InvalidRegion;
        return res;
    }

    res.flash_id = flash.read_id();
    if (res.flash_id != kIdWinbondW25q64 && res.flash_id != kIdGigaDevice25q64) {
        res.status = FlashSafetyStatus::BadFlashId;
        return res;
    }

    if (flash.is_busy()) {
        res.status = FlashSafetyStatus::ReadError;
        return res;
    }

    uint8_t sec0[512]{};
    if (!flash.read(0u, sec0, sizeof(sec0))) {
        res.status = FlashSafetyStatus::ReadError;
        return res;
    }

    uint64_t max_used_end = 0ull;
    bool layout_verified = false;

    // 1. Try sector 0 directly as a superfloppy FAT12/16/32 Volume Boot Record.
    uint64_t vbr_bytes = 0ull;
    if (parse_fat_bpb_size(sec0, vbr_bytes)) {
        max_used_end = vbr_bytes;
        layout_verified = true;
    } else if (sec0[510] == 0x55u && sec0[511] == 0xAAu) {
        // 2. Inspect MBR partition table entries (0x1BE..0x1FD).
        bool any_partition = false;
        bool any_fat_vbr = false;
        bool malformed_entry = false;

        for (size_t p = 0; p < 4u; ++p) {
            const size_t pe = 0x1BEu + p * 16u;
            const uint8_t ptype = sec0[pe + 4u];
            const uint32_t lba = u32_le(sec0, pe + 8u);
            const uint32_t sec_cnt = u32_le(sec0, pe + 12u);

            if (ptype == 0u && lba == 0u && sec_cnt == 0u) {
                continue;
            }
            if (ptype == 0u || lba == 0u || sec_cnt == 0u) {
                malformed_entry = true;
                break;
            }
            any_partition = true;

            // Safety (RECHECK #9): stock SPI-flash disk uses 4096-byte sectors, while generic
            // MBR tools may use 512-byte LBAs. ALWAYS compute the worst-case 4 KiB partition end
            // AND probe BOTH 4 KiB-LBA and 512 B-LBA VBR offsets (never skipping 4 KiB if a
            // stale boot sector sits at lba * 512!), taking the maximum end across both readings.
            const uint64_t part_end_4k =
                (static_cast<uint64_t>(lba) + static_cast<uint64_t>(sec_cnt)) * 4096ull;
            if (part_end_4k > max_used_end) {
                max_used_end = part_end_4k;
            }

            uint8_t vbr[512]{};
            bool matched_vbr = false;

            // 1. Check 4096-byte LBA NOR flash offset FIRST (matches stock controller geometry).
            const uint64_t off4k = static_cast<uint64_t>(lba) * 4096ull;
            if (off4k + sizeof(vbr) <= hal::kW25q64TotalSize &&
                flash.read(static_cast<uint32_t>(off4k), vbr, sizeof(vbr))) {
                uint64_t vb = 0ull;
                if (parse_fat_bpb_size(vbr, vb)) {
                    const uint64_t vend = off4k + vb;
                    if (vend > max_used_end) {
                        max_used_end = vend;
                    }
                    matched_vbr = true;
                    any_fat_vbr = true;
                }
            }

            // 2. Also check 512-byte LBA offset unconditionally and keep the larger volume end.
            const uint64_t off512 = static_cast<uint64_t>(lba) * 512ull;
            if (off512 + sizeof(vbr) <= hal::kW25q64TotalSize &&
                flash.read(static_cast<uint32_t>(off512), vbr, sizeof(vbr))) {
                uint64_t vb = 0ull;
                if (parse_fat_bpb_size(vbr, vb)) {
                    const uint64_t vend = off512 + vb;
                    if (vend > max_used_end) {
                        max_used_end = vend;
                    }
                    matched_vbr = true;
                    any_fat_vbr = true;
                }
            }

            // W2: Refuse with UnknownLayout if ANY non-empty MBR partition fails FAT VBR validation
            // (prevents a second non-FAT 4 KiB-LBA partition from bypassing FAT overlap checks).
            if (!matched_vbr) {
                malformed_entry = true;
                break;
            }
        }

        if (!malformed_entry && any_partition && any_fat_vbr) {
            layout_verified = true;
        }
    }

    if (!layout_verified) {
        res.status = FlashSafetyStatus::UnknownLayout;
        return res;
    }

    res.fat_end_bytes = (max_used_end > hal::kW25q64TotalSize)
                            ? hal::kW25q64TotalSize
                            : static_cast<uint32_t>(max_used_end);

    // Round FAT volume end up to 4 KiB W25Q64 erase-sector boundary.
    const uint64_t fat_end_aligned =
        (max_used_end + (hal::kW25q64SectorSize - 1ull)) &
        ~static_cast<uint64_t>(hal::kW25q64SectorSize - 1ull);
    if (fat_end_aligned > static_cast<uint64_t>(region_base)) {
        res.status = FlashSafetyStatus::FatOverlap;
        return res;
    }

    res.status = FlashSafetyStatus::Safe;
    return res;
}

bool TelemetryLog::init(hal::SpiFlashLog flash, uint32_t region_base,
                        uint32_t region_sectors) noexcept {
    flash_ = flash;
    region_base_ = region_base;
    region_sectors_ = region_sectors;

    enabled_ = false;
    interval_ms_ = kLogDefaultIntervalMs;
    ch_mask_ = kLogDefaultChMask;
    last_sample_ms_ = 0u;

    has_data_ = false;
    head_sector_erased_ = false;
    tail_sector_ = 0u;
    head_sector_ = 0u;
    head_slot_ = 0u;

    seq_min_ = 0u;
    seq_max_ = 0u;
    record_count_ = 0u;
    dropped_count_ = 0u;
    error_count_ = 0u;

    op_state_ = OpState::Idle;
    op_start_ms_ = 0u;
    active_sector_ = 0u;
    active_slot_ = 0u;
    in_flight_rec_ = LogRecord{};

    clear_scan_idx_ = 0u;
    clear_waiting_wip_ = false;

    std::memset(dirty_bitmap_, 0, sizeof(dirty_bitmap_));
    pending_head_ = 0u;
    pending_count_ = 0u;

    const FatVolumeCheck chk = verify_flash_log_safety(flash_, region_base_, region_sectors_);
    safety_ = chk.status;
    flash_id_ = chk.flash_id;
    fat_end_bytes_ = chk.fat_end_bytes;

    if (safety_ != FlashSafetyStatus::Safe) {
        return false;
    }

    scan_existing_ring();
    return true;
}

void TelemetryLog::scan_existing_ring() noexcept {
    // Pass 1: Read ONLY slot 0 (32 bytes) of each sector in the log region.
    // Total SPI read for 256 sectors = 8 KiB (~8 ms at 9 MHz SPI2).
    // Invariant: any sector containing valid records has a valid slot 0.
    bool found_any = false;
    uint32_t min_seq = 0u;
    uint32_t max_seq = 0u;
    uint32_t min_sec = 0u;
    uint32_t max_sec = 0u;
    uint32_t valid_sectors = 0u;

    uint8_t raw[kLogRecordSize]{};
    for (uint32_t sec = 0u; sec < region_sectors_; ++sec) {
        if (!flash_.read(sector_addr(sec), raw, sizeof(raw))) {
            ++error_count_;
            continue;
        }
        if (!is_all_ff(raw, sizeof(raw))) {
            mark_sector_dirty(sec);
        }
        LogRecord rec{};
        std::memcpy(&rec, raw, sizeof(rec));
        if (!validate_log_record(rec)) {
            continue;
        }
        ++valid_sectors;
        if (!found_any) {
            found_any = true;
            min_seq = rec.seq;
            max_seq = rec.seq;
            min_sec = sec;
            max_sec = sec;
        } else {
            if (seq_less(rec.seq, min_seq)) {
                min_seq = rec.seq;
                min_sec = sec;
            }
            if (seq_greater(rec.seq, max_seq)) {
                max_seq = rec.seq;
                max_sec = sec;
            }
        }
    }

    if (!found_any) {
        has_data_ = false;
        head_sector_erased_ = false;
        tail_sector_ = 0u;
        head_sector_ = 0u;
        head_slot_ = 0u;
        seq_min_ = 0u;
        seq_max_ = 0u;
        record_count_ = 0u;
        return;
    }

    // Pass 2: Scan all 128 slots of the active head sector (4 KiB -> ~4 ms).
    // Handles torn writes cleanly: head_slot_ is placed after the highest non-0xFF slot
    // so we NEVER attempt to program over partially written NOR cells.
    uint32_t newest_seq = max_seq;
    uint32_t head_valid_count = 0u;
    uint32_t last_non_ff_slot = 0u;

    for (uint32_t slot = 0u; slot < kRecordsPerSector; ++slot) {
        if (!flash_.read(slot_addr(max_sec, slot), raw, sizeof(raw))) {
            ++error_count_;
            // Conservatively assume rest of sector unusable on read error.
            last_non_ff_slot = kRecordsPerSector - 1u;
            break;
        }
        if (!is_all_ff(raw, sizeof(raw))) {
            last_non_ff_slot = slot;
            LogRecord rec{};
            std::memcpy(&rec, raw, sizeof(rec));
            if (validate_log_record(rec)) {
                ++head_valid_count;
                if (seq_greater(rec.seq, newest_seq)) {
                    newest_seq = rec.seq;
                }
            }
        }
    }

    has_data_ = true;
    head_sector_erased_ = true;
    tail_sector_ = min_sec;
    head_sector_ = max_sec;
    head_slot_ = last_non_ff_slot + 1u;  // 1..128 (128 means advance & erase next sector)
    seq_min_ = min_seq;
    seq_max_ = newest_seq;

    const uint32_t full_sectors = (valid_sectors > 0u) ? (valid_sectors - 1u) : 0u;
    record_count_ = full_sectors * kRecordsPerSector + head_valid_count;
}

bool TelemetryLog::start(uint32_t now_ms) noexcept {
    if (!safe_to_write() || is_clearing()) {
        return false;
    }
    if (!enabled_) {
        enabled_ = true;
        // Sample immediately on next tick or after one interval: align to now_ms - interval_ms_
        // so first sample is captured promptly upon enabling.
        last_sample_ms_ = now_ms - interval_ms_;
    }
    return true;
}

bool TelemetryLog::set_interval_ms(uint32_t interval_ms) noexcept {
    if (interval_ms < kLogMinIntervalMs || interval_ms > kLogMaxIntervalMs) {
        return false;
    }
    interval_ms_ = interval_ms;
    return true;
}

bool TelemetryLog::set_ch_mask(uint8_t mask) noexcept {
    if (mask == 0u || (mask & ~0x3Fu) != 0u) {
        return false;
    }
    ch_mask_ = mask;
    return true;
}

bool TelemetryLog::enqueue_sample(uint8_t ch_1based, const radio::SlotState& slot,
                                  uint32_t now_ms) noexcept {
    if (!safe_to_write() || is_clearing() || ch_1based < 1u || ch_1based > radio::kNumSlots) {
        return false;
    }
    LogRecord rec{};
    build_snapshot_record(ch_1based, slot, now_ms, rec);
    push_pending(rec);
    return true;
}

void TelemetryLog::push_pending(const LogRecord& rec) noexcept {
    if (pending_count_ >= kPendingQueueCap) {
        ++dropped_count_;
        return;
    }
    const uint8_t tail = static_cast<uint8_t>((pending_head_ + pending_count_) % kPendingQueueCap);
    pending_q_[tail] = rec;
    ++pending_count_;
}

uint32_t TelemetryLog::alloc_next_seq() noexcept {
    uint32_t next = seq_max_ + 1u;
    if (next == 0u || next == 0xFFFFFFFFu) {
        next = 1u;
    }
    return next;
}

bool TelemetryLog::begin_clear(uint32_t now_ms) noexcept {
    if (!safe_to_write()) {
        return false;
    }
    if (op_state_ == OpState::ClearingLog) {
        return true;  // Already clearing
    }
    enabled_ = false;
    pending_head_ = 0u;
    pending_count_ = 0u;

    // Mark any currently used sectors (and any in-flight programmed sector) dirty before scan.
    if (op_state_ == OpState::ProgrammingRecord && active_sector_ < region_sectors_) {
        mark_sector_dirty(active_sector_);
    }
    if (has_data_) {
        uint32_t sec = tail_sector_;
        for (uint32_t i = 0u; i < region_sectors_; ++i) {
            mark_sector_dirty(sec);
            if (sec == head_sector_) {
                break;
            }
            sec = (sec + 1u) % region_sectors_;
        }
    }

    has_data_ = false;
    head_sector_erased_ = false;
    tail_sector_ = 0u;
    head_sector_ = 0u;
    head_slot_ = 0u;
    seq_min_ = 0u;
    seq_max_ = 0u;
    record_count_ = 0u;

    clear_scan_idx_ = 0u;
    // If an erase/program was already in progress, wait for its WIP to clear first,
    // and use sentinel active_sector_ so completion never confuses it with a clear erase.
    clear_waiting_wip_ = (op_state_ != OpState::Idle) || flash_.is_busy();
    active_sector_ = region_sectors_;
    op_state_ = OpState::ClearingLog;
    op_start_ms_ = now_ms;

    if (!clear_waiting_wip_) {
        advance_clear_step(now_ms);
    }
    return true;
}

void TelemetryLog::advance_clear_step(uint32_t now_ms) noexcept {
    // Check up to 16 clean sectors per tick (< 0.5 ms) until we find a dirty sector to erase.
    uint32_t budget = 16u;
    uint8_t probe[kLogRecordSize]{};

    while (clear_scan_idx_ < region_sectors_ && budget > 0u) {
        const uint32_t sec = clear_scan_idx_;
        bool need_erase = is_sector_dirty(sec);
        if (!need_erase) {
            if (flash_.read(sector_addr(sec), probe, sizeof(probe))) {
                need_erase = !is_all_ff(probe, sizeof(probe));
            } else {
                need_erase = true;
            }
            --budget;
        }

        if (need_erase) {
            if (!flash_.erase_sector_start(sector_addr(sec))) {
                ++error_count_;
                op_state_ = OpState::Idle;
                return;
            }
            active_sector_ = sec;
            clear_waiting_wip_ = true;
            op_start_ms_ = now_ms;
            return;
        }

        clear_sector_dirty(sec);
        ++clear_scan_idx_;
    }

    if (clear_scan_idx_ >= region_sectors_) {
        op_state_ = OpState::Idle;
        clear_waiting_wip_ = false;
    }
}

void TelemetryLog::service_active_op(uint32_t now_ms) noexcept {
    if (op_state_ == OpState::Idle) {
        return;
    }

    if (op_state_ == OpState::ClearingLog) {
        if (clear_waiting_wip_) {
            if (flash_.is_busy()) {
                if (static_cast<uint32_t>(now_ms - op_start_ms_) > kLogEraseTimeoutMs) {
                    ++error_count_;
                    op_state_ = OpState::Idle;
                    clear_waiting_wip_ = false;
                }
                return;
            }
            clear_waiting_wip_ = false;
            if (clear_scan_idx_ < region_sectors_ && active_sector_ == clear_scan_idx_) {
                clear_sector_dirty(clear_scan_idx_);
                ++clear_scan_idx_;
            }
        }
        advance_clear_step(now_ms);
        return;
    }

    // ErasingSector or ProgrammingRecord: poll WIP bit non-blockingly.
    if (flash_.is_busy()) {
        const uint32_t timeout = (op_state_ == OpState::ErasingSector)
                                     ? kLogEraseTimeoutMs
                                     : kLogProgramTimeoutMs;
        if (static_cast<uint32_t>(now_ms - op_start_ms_) > timeout) {
            ++error_count_;
            op_state_ = OpState::Idle;
            enabled_ = false;
        }
        return;
    }

    if (op_state_ == OpState::ErasingSector) {
        clear_sector_dirty(active_sector_);
        head_sector_ = active_sector_;
        head_slot_ = 0u;
        head_sector_erased_ = true;
        op_state_ = OpState::Idle;
        return;
    }

    if (op_state_ == OpState::ProgrammingRecord) {
        // Verify 32-byte readback (~30 us over SPI2) to detect any NOR write error.
        uint8_t verify[kLogRecordSize]{};
        const bool read_ok = flash_.read(slot_addr(active_sector_, active_slot_), verify, sizeof(verify));
        const bool match = read_ok && (std::memcmp(verify, &in_flight_rec_, sizeof(in_flight_rec_)) == 0);

        mark_sector_dirty(active_sector_);

        if (match) {
            if (!has_data_) {
                has_data_ = true;
                tail_sector_ = active_sector_;
                seq_min_ = in_flight_rec_.seq;
            }
            seq_max_ = in_flight_rec_.seq;
            ++record_count_;
            head_slot_ = active_slot_ + 1u;

            // Pop committed record from staging FIFO.
            if (pending_count_ > 0u) {
                pending_head_ = static_cast<uint8_t>((pending_head_ + 1u) % kPendingQueueCap);
                --pending_count_;
            }
        } else {
            ++error_count_;
            // Skip faulty slot so we never overwrite non-0xFF cells.
            // If slot 0 failed, abandon this sector to preserve the valid-slot-0 boot invariant.
            head_slot_ = (active_slot_ == 0u) ? kRecordsPerSector : (active_slot_ + 1u);
            if (pending_count_ > 0u) {
                pending_head_ = static_cast<uint8_t>((pending_head_ + 1u) % kPendingQueueCap);
                --pending_count_;
            }
        }
        op_state_ = OpState::Idle;
    }
}

void TelemetryLog::launch_next_write(uint32_t now_ms) noexcept {
    if (op_state_ != OpState::Idle || pending_count_ == 0u || !safe_to_write()) {
        return;
    }
    if (flash_.is_busy()) {
        return;
    }

    // Need a freshly erased sector before writing slot 0?
    if (!head_sector_erased_ || head_slot_ >= kRecordsPerSector) {
        const uint32_t target_sec =
            (!head_sector_erased_) ? head_sector_ : ((head_sector_ + 1u) % region_sectors_);

        // If target_sec is currently the oldest occupied sector, evict it cleanly BEFORE erase!
        if (has_data_ && target_sec == tail_sector_) {
            const uint32_t new_tail = (tail_sector_ + 1u) % region_sectors_;
            tail_sector_ = new_tail;
            if (record_count_ >= kRecordsPerSector) {
                record_count_ -= kRecordsPerSector;
            } else {
                record_count_ = 0u;
            }
            // Refresh seq_min_ from slot 0 of the new tail sector while flash is idle.
            uint8_t raw[kLogRecordSize]{};
            if (flash_.read(sector_addr(new_tail), raw, sizeof(raw))) {
                LogRecord tail_rec{};
                std::memcpy(&tail_rec, raw, sizeof(tail_rec));
                if (validate_log_record(tail_rec)) {
                    seq_min_ = tail_rec.seq;
                }
            }
        }

        if (!flash_.erase_sector_start(sector_addr(target_sec))) {
            ++error_count_;
            enabled_ = false;
            return;
        }
        active_sector_ = target_sec;
        op_state_ = OpState::ErasingSector;
        op_start_ms_ = now_ms;
        return;
    }

    // Current head sector is erased and has space at head_slot_.
    in_flight_rec_ = pending_q_[pending_head_];
    in_flight_rec_.seq = alloc_next_seq();
    in_flight_rec_.crc32 = compute_log_record_crc(in_flight_rec_);

    if (!flash_.program_page_start(slot_addr(head_sector_, head_slot_),
                                   reinterpret_cast<const uint8_t*>(&in_flight_rec_),
                                   sizeof(in_flight_rec_))) {
        ++error_count_;
        enabled_ = false;
        return;
    }
    active_sector_ = head_sector_;
    active_slot_ = head_slot_;
    op_state_ = OpState::ProgrammingRecord;
    op_start_ms_ = now_ms;
}

void TelemetryLog::tick(uint32_t now_ms, const radio::SlotManager& slots) noexcept {
    if (!safe_to_write()) {
        return;
    }

    // 1. Poll / complete any active non-blocking flash erase, program, or clear.
    service_active_op(now_ms);

    // 2. Capture periodic telemetry snapshots into the RAM staging FIFO.
    if (enabled_ && op_state_ != OpState::ClearingLog) {
        if (static_cast<uint32_t>(now_ms - last_sample_ms_) >= interval_ms_) {
            last_sample_ms_ = now_ms;
            for (uint8_t s = 0u; s < radio::kNumSlots; ++s) {
                if ((ch_mask_ & static_cast<uint8_t>(1u << s)) == 0u) {
                    continue;
                }
                const radio::SlotState& st = slots.slot(s);
                if (!st.paired) {
                    continue;
                }
                LogRecord rec{};
                build_snapshot_record(static_cast<uint8_t>(s + 1u), st, now_ms, rec);
                push_pending(rec);
            }
        }
    }

    // 3. Launch next non-blocking flash op if flash is idle and records are queued.
    if (op_state_ == OpState::Idle && pending_count_ > 0u) {
        launch_next_write(now_ms);
    }
}

void TelemetryLog::begin_read(LogReadCursor& cur, uint32_t since_seq,
                              uint8_t ch_filter) const noexcept {
    cur = LogReadCursor{};
    cur.since_seq = since_seq;
    cur.ch_filter = (ch_filter <= radio::kNumSlots) ? ch_filter : 0u;

    if (!safe_to_write() || !has_data_ || is_clearing()) {
        cur.done = true;
        return;
    }

    cur.start_sector = tail_sector_;
    cur.sectors_total =
        ((head_sector_ + region_sectors_ - tail_sector_) % region_sectors_) + 1u;
    cur.sector_offset = 0u;
    cur.slot_idx = 0u;
    cur.head_limit = (head_slot_ <= kRecordsPerSector) ? head_slot_ : kRecordsPerSector;
    cur.done = false;
}

LogReadResult TelemetryLog::read_next(LogReadCursor& cur, LogRecord& out) const noexcept {
    if (cur.done) {
        return LogReadResult::End;
    }
    if (!safe_to_write() || is_clearing()) {
        cur.done = true;
        return LogReadResult::End;
    }
    if (is_flash_busy()) {
        return LogReadResult::Busy;
    }

    // Bound reads per call so skipping filtered records never stalls RF polling.
    uint32_t budget = 16u;
    uint8_t raw[kLogRecordSize]{};

    while (budget > 0u && cur.sector_offset < cur.sectors_total) {
        const uint32_t sec = (cur.start_sector + cur.sector_offset) % region_sectors_;
        const bool is_last_sector = (cur.sector_offset + 1u == cur.sectors_total);
        const uint32_t slot_limit = is_last_sector ? cur.head_limit : kRecordsPerSector;

        // Fast sector skip when paginating by since_seq: peek next sector's slot 0.
        if (cur.since_seq > 0u && cur.slot_idx == 0u && !is_last_sector) {
            const uint32_t next_sec =
                (cur.start_sector + cur.sector_offset + 1u) % region_sectors_;
            if (flash_.read(sector_addr(next_sec), raw, sizeof(raw))) {
                --budget;
                LogRecord next_head{};
                std::memcpy(&next_head, raw, sizeof(next_head));
                if (validate_log_record(next_head) && !seq_greater(next_head.seq, cur.since_seq)) {
                    // Entire current sector has seq < next_head.seq <= since_seq; skip it!
                    ++cur.sector_offset;
                    cur.slot_idx = 0u;
                    continue;
                }
            }
        }

        if (cur.slot_idx >= slot_limit) {
            ++cur.sector_offset;
            cur.slot_idx = 0u;
            continue;
        }

        const uint8_t slot = cur.slot_idx++;
        if (!flash_.read(slot_addr(sec, slot), raw, sizeof(raw))) {
            --budget;
            continue;
        }
        --budget;

        if (is_all_ff(raw, sizeof(raw))) {
            // Reached unwritten tail of this sector.
            if (is_last_sector) {
                cur.done = true;
                return LogReadResult::End;
            }
            ++cur.sector_offset;
            cur.slot_idx = 0u;
            continue;
        }

        LogRecord rec{};
        std::memcpy(&rec, raw, sizeof(rec));
        if (!validate_log_record(rec)) {
            continue;  // Skip torn or corrupt slot cleanly
        }
        if (cur.since_seq > 0u && seq_less(rec.seq, cur.since_seq)) {
            continue;
        }
        if (cur.ch_filter != 0u && rec.ch != cur.ch_filter) {
            continue;
        }

        out = rec;
        return LogReadResult::Record;
    }

    if (cur.sector_offset >= cur.sectors_total) {
        cur.done = true;
        return LogReadResult::End;
    }
    return LogReadResult::Busy;  // Yield for next tick
}

TelemetryLogStats TelemetryLog::stats() const noexcept {
    TelemetryLogStats st{};
    st.safety = safety_;
    st.flash_id = flash_id_;
    st.fat_end_bytes = fat_end_bytes_;
    st.region_base = region_base_;
    st.region_bytes = region_sectors_ * hal::kW25q64SectorSize;
    st.interval_ms = interval_ms_;
    st.ch_mask = ch_mask_;
    st.available = available();
    st.safe = safe_to_write();
    st.enabled = enabled_;
    st.busy = is_flash_busy();
    st.clearing = is_clearing();
    st.record_count = record_count_;
    st.capacity = capacity();
    st.seq_min = has_data_ ? seq_min_ : 0u;
    st.seq_max = has_data_ ? seq_max_ : 0u;
    st.dropped_count = dropped_count_;
    st.error_count = error_count_;
    return st;
}

}  // namespace config
