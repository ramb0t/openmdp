// SPDX-License-Identifier: MIT
// OpenMDP — Safe, power-loss-tolerant, non-blocking telemetry ring-buffer logger
// backed by the upper unused region of the onboard W25Q64 8 MiB SPI2 NOR flash.
//
// Design invariants:
// - Runtime FAT BPB / MBR volume bounds verification MUST pass before any write or
//   erase is ever permitted. If the stock FAT filesystem overlaps the reserved log
//   region, or if the layout / flash ID cannot be verified, writes are refused.
// - Append-only 32-byte CRC32-protected records (8 per 256 B page, 128 per 4 KiB
//   sector) written round-robin across all sectors for uniform wear-leveling.
// - Fully non-blocking WIP/BUSY polling state machine: 4 KiB sector erases (45-400 ms)
//   and 32 B page programs never stall the RF poll loop, LCD, or USB CDC.
// - Zero heap allocation, zero floating point, zero exceptions.

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "hal/flash_log_hal.hpp"
#include "radio/slot_state.hpp"

namespace radio {
class SlotManager;
}  // namespace radio

namespace config {

inline constexpr uint16_t kLogRecordMagic   = 0x4D4Cu;  // "LM" (Log-MDP)
inline constexpr uint8_t  kLogRecordVersion = 1u;
inline constexpr uint32_t kLogRecordSize    = 32u;
inline constexpr uint32_t kRecordsPerSector = hal::kW25q64SectorSize / kLogRecordSize;  // 128

inline constexpr uint32_t kLogMinIntervalMs     = 100u;
inline constexpr uint32_t kLogMaxIntervalMs     = 60000u;
inline constexpr uint32_t kLogDefaultIntervalMs = 1000u;
inline constexpr uint8_t  kLogDefaultChMask     = 0x3Fu;  // All 6 slots

inline constexpr uint32_t kLogEraseTimeoutMs   = 1000u;  // W25Q64 max 4 KiB erase is 400 ms
inline constexpr uint32_t kLogProgramTimeoutMs = 50u;    // W25Q64 max page program is 3 ms

// Bit flags inside LogRecord::flags.
inline constexpr uint8_t kLogFlagOutputOn = 1u << 0;
inline constexpr uint8_t kLogFlagOnline   = 1u << 1;
inline constexpr uint8_t kLogFlagLocked   = 1u << 2;
inline constexpr uint8_t kLogFlagTrimmed  = 1u << 3;
// Upper nibble (bits 4..7) stores low 4 bits of SlotState::error_flags.

enum class FlashSafetyStatus : uint8_t {
    Unverified    = 0,
    Safe          = 1,  // Verified W25Q64 + verified FAT/MBR ends <= region_base
    NoFlash       = 2,  // Null/invalid HAL ops
    BadFlashId    = 3,  // Unexpected SPI flash Mfr/Device ID
    ReadError     = 4,  // SPI read failed or flash busy at init
    UnknownLayout = 5,  // Sector 0 is neither a valid FAT BPB nor valid MBR with FAT
    FatOverlap    = 6,  // Stock FAT / MBR partition overlaps reserved log region
    InvalidRegion = 7,  // Misconfigured log region geometry
};

[[nodiscard]] constexpr const char* flash_safety_name(FlashSafetyStatus s) noexcept {
    switch (s) {
        case FlashSafetyStatus::Unverified:    return "UNVERIFIED";
        case FlashSafetyStatus::Safe:          return "SAFE";
        case FlashSafetyStatus::NoFlash:       return "NO_FLASH";
        case FlashSafetyStatus::BadFlashId:    return "BAD_FLASH_ID";
        case FlashSafetyStatus::ReadError:     return "READ_ERR";
        case FlashSafetyStatus::UnknownLayout: return "UNKNOWN_LAYOUT";
        case FlashSafetyStatus::FatOverlap:    return "FAT_OVERLAP";
        case FlashSafetyStatus::InvalidRegion: return "INVALID_REGION";
        default:                               return "ERR";
    }
}

struct FatVolumeCheck {
    FlashSafetyStatus status = FlashSafetyStatus::Unverified;
    uint32_t flash_id = 0;
    uint32_t fat_end_bytes = 0;  // Max end offset of stock FAT / MBR partitions
};

// Fixed 32-byte telemetry log record stored sequentially inside 4 KiB W25Q64 sectors.
// Every record sits cleanly within a single 256-byte W25Q64 page (8 records/page).
struct LogRecord {
    uint16_t magic = 0;        // +0x00: kLogRecordMagic (0x4D4C)
    uint8_t  version = 0;      // +0x02: kLogRecordVersion (1)
    uint8_t  ch = 0;           // +0x03: 1-based channel index (1..6)
    uint32_t seq = 0;          // +0x04: strictly monotonic sequence (1..0xFFFFFFFE)
    uint32_t uptime_ms = 0;    // +0x08: controller millis()
    uint16_t out_mv = 0;       // +0x0C: output voltage (mV)
    uint16_t out_ma = 0;       // +0x0E: output current (mA)
    uint32_t out_mw = 0;       // +0x10: output power (mW)
    uint16_t in_mv = 0;        // +0x14: input voltage (mV)
    uint16_t temp_dc = 0;      // +0x16: temperature (0.1 degC)
    uint8_t  mode = 0;         // +0x18: radio::OperatingMode
    uint8_t  flags = 0;        // +0x19: kLogFlag* + error nibble
    uint8_t  module_type = 0;  // +0x1A: radio::ModuleType
    uint8_t  reserved = 0;     // +0x1B: 0
    uint32_t crc32 = 0;        // +0x1C: IEEE 802.3 CRC32 over bytes [0x00..0x1B]
};

static_assert(sizeof(LogRecord) == kLogRecordSize, "LogRecord must be exactly 32 bytes");
static_assert(offsetof(LogRecord, crc32) == 28u, "LogRecord::crc32 must be at offset 28");
static_assert((hal::kW25q64PageSize % sizeof(LogRecord)) == 0u,
              "LogRecord must divide 256 B W25Q64 page size evenly");
static_assert(std::is_trivially_copyable_v<LogRecord>,
              "LogRecord must be trivially copyable POD");

// Verify W25Q64 ID and runtime FAT BPB / MBR partition bounds against [region_base, region_end).
[[nodiscard]] FatVolumeCheck verify_flash_log_safety(
    const hal::SpiFlashLog& flash,
    uint32_t region_base = hal::kW25q64LogBase,
    uint32_t region_sectors = hal::kW25q64LogSectors) noexcept;

// Compute IEEE CRC32 over the first 28 bytes of a LogRecord.
[[nodiscard]] uint32_t compute_log_record_crc(const LogRecord& rec) noexcept;

// Validate magic, version, channel bounds, seq, and CRC32 of a raw 32-byte record.
[[nodiscard]] bool validate_log_record(const LogRecord& rec) noexcept;

struct LogReadCursor {
    uint32_t start_sector = 0;   // Snapshot of tail sector when read began
    uint32_t sectors_total = 0;  // Total sectors to traverse
    uint32_t sector_offset = 0;  // Current sector offset [0..sectors_total)
    uint32_t head_limit = 0;     // Valid slot upper bound in final sector
    uint8_t  slot_idx = 0;       // Current slot within sector [0..127]
    uint32_t since_seq = 0;      // Minimum sequence number (0 = from oldest)
    uint8_t  ch_filter = 0;      // 0 = all channels, 1..6 = single channel
    bool     done = true;
};

enum class LogReadResult : uint8_t {
    Record = 0,  // Valid matching record written to `out`
    Busy   = 1,  // Flash busy or scan budget reached; retry next tick
    End    = 2,  // Reached end of log
};

struct TelemetryLogStats {
    FlashSafetyStatus safety = FlashSafetyStatus::Unverified;
    uint32_t flash_id = 0;
    uint32_t fat_end_bytes = 0;
    uint32_t region_base = hal::kW25q64LogBase;
    uint32_t region_bytes = hal::kW25q64LogSize;
    uint32_t interval_ms = kLogDefaultIntervalMs;
    uint8_t  ch_mask = kLogDefaultChMask;
    bool     available = false;
    bool     safe = false;
    bool     enabled = false;
    bool     busy = false;
    bool     clearing = false;
    uint32_t record_count = 0;
    uint32_t capacity = 0;
    uint32_t seq_min = 0;
    uint32_t seq_max = 0;
    uint32_t dropped_count = 0;
    uint32_t error_count = 0;
};

class TelemetryLog {
public:
    static constexpr uint8_t  kPendingQueueCap = 16u;
    static constexpr uint32_t kMaxSectors      = hal::kW25q64LogSectors;  // 256
    static constexpr size_t   kDirtyBitmapLen  = (kMaxSectors + 7u) / 8u; // 32 B

    // Initialize logger, verify FAT volume safety at runtime, and scan existing ring
    // (reads only slot 0 of each sector + active head sector -> ~12 KiB total).
    // Returns true iff flash passed safety verification (writes are enabled).
    bool init(hal::SpiFlashLog flash,
              uint32_t region_base = hal::kW25q64LogBase,
              uint32_t region_sectors = hal::kW25q64LogSectors) noexcept;

    // Non-blocking service tick: polls W25Q64 WIP bit, completes pending erase/program
    // or clear steps, captures periodic telemetry snapshots, and launches next flash op.
    void tick(uint32_t now_ms, const radio::SlotManager& slots) noexcept;

    // Start/stop periodic telemetry sampling. `start()` refuses if !safe_to_write() or clearing.
    [[nodiscard]] bool start(uint32_t now_ms) noexcept;
    void stop() noexcept { enabled_ = false; }

    // Configure sampling period (100..60000 ms) and 6-bit channel mask (1..63).
    [[nodiscard]] bool set_interval_ms(uint32_t interval_ms) noexcept;
    [[nodiscard]] bool set_ch_mask(uint8_t mask) noexcept;

    // Enqueue a single snapshot manually (useful for event-driven logging & unit tests).
    // Refuses if !safe_to_write() or clearing.
    [[nodiscard]] bool enqueue_sample(uint8_t ch_1based, const radio::SlotState& slot,
                                      uint32_t now_ms) noexcept;

    // Begin non-blocking erase of all dirty/used log sectors. Refuses if !safe_to_write().
    [[nodiscard]] bool begin_clear(uint32_t now_ms) noexcept;

    // Non-blocking record reader for USB NDJSON/SCPI dump streaming.
    void begin_read(LogReadCursor& cur, uint32_t since_seq = 0u,
                    uint8_t ch_filter = 0u) const noexcept;
    [[nodiscard]] LogReadResult read_next(LogReadCursor& cur, LogRecord& out) const noexcept;

    [[nodiscard]] bool available() const noexcept { return flash_.valid(); }
    [[nodiscard]] bool safe_to_write() const noexcept {
        return safety_ == FlashSafetyStatus::Safe;
    }
    [[nodiscard]] FlashSafetyStatus safety_status() const noexcept { return safety_; }
    [[nodiscard]] bool enabled() const noexcept { return enabled_; }
    [[nodiscard]] bool is_clearing() const noexcept { return op_state_ == OpState::ClearingLog; }
    [[nodiscard]] bool is_flash_busy() const noexcept {
        return op_state_ != OpState::Idle || (flash_.valid() && flash_.is_busy());
    }
    [[nodiscard]] uint32_t interval_ms() const noexcept { return interval_ms_; }
    [[nodiscard]] uint8_t  ch_mask() const noexcept { return ch_mask_; }
    [[nodiscard]] uint32_t record_count() const noexcept { return record_count_; }
    [[nodiscard]] uint32_t capacity() const noexcept {
        return (region_sectors_ >= 2u) ? (region_sectors_ - 1u) * kRecordsPerSector : 0u;
    }
    [[nodiscard]] uint32_t pending_count() const noexcept { return pending_count_; }
    [[nodiscard]] TelemetryLogStats stats() const noexcept;

private:
    enum class OpState : uint8_t {
        Idle = 0,
        ErasingSector = 1,
        ProgrammingRecord = 2,
        ClearingLog = 3,
    };

    [[nodiscard]] uint32_t sector_addr(uint32_t sec_idx) const noexcept {
        return region_base_ + sec_idx * hal::kW25q64SectorSize;
    }
    [[nodiscard]] uint32_t slot_addr(uint32_t sec_idx, uint32_t slot_idx) const noexcept {
        return sector_addr(sec_idx) + slot_idx * kLogRecordSize;
    }

    [[nodiscard]] bool is_sector_dirty(uint32_t sec_idx) const noexcept {
        return (dirty_bitmap_[sec_idx >> 3] & static_cast<uint8_t>(1u << (sec_idx & 7u))) != 0u;
    }
    void mark_sector_dirty(uint32_t sec_idx) noexcept {
        dirty_bitmap_[sec_idx >> 3] |= static_cast<uint8_t>(1u << (sec_idx & 7u));
    }
    void clear_sector_dirty(uint32_t sec_idx) noexcept {
        dirty_bitmap_[sec_idx >> 3] &= static_cast<uint8_t>(~(1u << (sec_idx & 7u)));
    }

    void scan_existing_ring() noexcept;
    void service_active_op(uint32_t now_ms) noexcept;
    void launch_next_write(uint32_t now_ms) noexcept;
    void advance_clear_step(uint32_t now_ms) noexcept;
    [[nodiscard]] uint32_t alloc_next_seq() noexcept;
    void push_pending(const LogRecord& rec) noexcept;

    hal::SpiFlashLog flash_{};
    FlashSafetyStatus safety_ = FlashSafetyStatus::Unverified;
    uint32_t flash_id_ = 0;
    uint32_t fat_end_bytes_ = 0;

    uint32_t region_base_ = 0u;
    uint32_t region_sectors_ = 0u;

    // Sampling configuration (defaults applied in init() so static instance lives in .bss)
    bool enabled_ = false;
    uint32_t interval_ms_ = 0u;
    uint8_t ch_mask_ = 0u;
    uint32_t last_sample_ms_ = 0u;

    // Ring-buffer cursors (sector indices in [0, region_sectors_))
    bool has_data_ = false;
    bool head_sector_erased_ = false;
    uint32_t tail_sector_ = 0;
    uint32_t head_sector_ = 0;
    uint32_t head_slot_ = 0;  // Next write slot in head_sector_ [0..kRecordsPerSector]

    // Sequence & count tracking
    uint32_t seq_min_ = 0;
    uint32_t seq_max_ = 0;
    uint32_t record_count_ = 0;
    uint32_t dropped_count_ = 0;
    uint32_t error_count_ = 0;

    // Non-blocking flash operation state machine
    OpState op_state_ = OpState::Idle;
    uint32_t op_start_ms_ = 0;
    uint32_t active_sector_ = 0;
    uint32_t active_slot_ = 0;
    LogRecord in_flight_rec_{};

    // Non-blocking clear progress
    uint32_t clear_scan_idx_ = 0;
    bool clear_waiting_wip_ = false;

    // 256-bit bitmap tracking sectors known to contain non-0xFF bytes (32 B RAM)
    uint8_t dirty_bitmap_[kDirtyBitmapLen]{};

    // Static RAM staging FIFO (16 x 32 B = 512 B) absorbs samples during 45-400 ms erases
    LogRecord pending_q_[kPendingQueueCap]{};
    uint8_t pending_head_ = 0;
    uint8_t pending_count_ = 0;
};

}  // namespace config
