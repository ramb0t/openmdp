// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit & integration tests for W25Q64 telemetry ring-buffer logging:
// FAT BPB/MBR overlap refusal, hard bounds, non-blocking WIP state machine, wear-leveling
// wrap-around, power-loss / torn-write recovery, and NDJSON + SCPI protocol integration.

#include "config/telemetry_log.hpp"
#include "proto/proto_engine.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_flash_log.hpp"
#include "sim/mock_radio.hpp"
#include "sim/mock_usb.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace {

int g_flog_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_flog_failures;
    }
}

#define FCHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

// Helper: drain all records from a TelemetryLog via non-blocking read_next().
std::vector<config::LogRecord> read_all_records(const config::TelemetryLog& log,
                                                uint32_t since_seq = 0u,
                                                uint8_t ch_filter = 0u) {
    std::vector<config::LogRecord> out;
    config::LogReadCursor cur{};
    log.begin_read(cur, since_seq, ch_filter);
    for (uint32_t guard = 0u; guard < 100000u; ++guard) {
        config::LogRecord rec{};
        const config::LogReadResult r = log.read_next(cur, rec);
        if (r == config::LogReadResult::Record) {
            out.push_back(rec);
        } else if (r == config::LogReadResult::End) {
            break;
        }
        // Busy simply retries (simulating next tick yield).
    }
    return out;
}

radio::SlotState make_test_slot(uint16_t mv, uint16_t ma, uint16_t in_mv, uint16_t temp_dc,
                                radio::ModuleType type = radio::ModuleType::P905,
                                bool on = true) {
    radio::SlotState s{};
    s.paired = true;
    s.type = type;
    s.link = radio::LinkStatus::Online;
    s.out_mv = mv;
    s.out_ma = ma;
    s.in_mv = in_mv;
    s.temp_dc = temp_dc;
    s.output_on = on;
    s.mode = on ? radio::OperatingMode::CV : radio::OperatingMode::Off;
    return s;
}

// -----------------------------------------------------------------------------
// 1. FAT BPB / MBR Volume Safety Verification & Overlap Refusal
// -----------------------------------------------------------------------------

void test_fat_safety_verification() {
    sim::MockFlashLog mock;
    config::TelemetryLog log;
    radio::SlotManager dummy_slots;

    // 1a. Default 32 KiB FAT12 superfloppy -> SAFE
    {
        mock.reset();
        mock.install_fat12_superfloppy(32768u);
        FCHECK(log.init(mock.spi_flash_log()));
        FCHECK(log.safe_to_write());
        FCHECK(log.safety_status() == config::FlashSafetyStatus::Safe);
        FCHECK(log.stats().fat_end_bytes == 32768u);
    }

    // 1b. 6 MiB FAT16 superfloppy -> SAFE
    {
        mock.reset();
        mock.install_fat16_superfloppy(6u * 1024u * 1024u);
        FCHECK(log.init(mock.spi_flash_log()));
        FCHECK(log.safe_to_write());
        FCHECK(log.stats().fat_end_bytes == 6u * 1024u * 1024u);
    }

    // 1c. Exact 7 MiB FAT16 boundary (0x700000 == kW25q64LogBase) -> SAFE
    {
        mock.reset();
        mock.install_fat16_superfloppy(7u * 1024u * 1024u);
        FCHECK(log.init(mock.spi_flash_log()));
        FCHECK(log.safe_to_write());
        FCHECK(log.stats().fat_end_bytes == 7u * 1024u * 1024u);
    }

    // 1d. 7 MiB + 512 B FAT16 (overlaps log region by 1 FAT sector!) -> REFUSED (FatOverlap)
    {
        mock.reset();
        mock.install_fat16_superfloppy(7u * 1024u * 1024u + 512u);
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(!log.safe_to_write());
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
        FCHECK(!log.start(1000u));
        FCHECK(!log.begin_clear(1000u));
        FCHECK(!log.enqueue_sample(1u, make_test_slot(5000u, 500u, 12000u, 300u), 1000u));
        log.tick(2000u, dummy_slots);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);
    }

    // 1e. Full 8 MiB FAT32 superfloppy -> REFUSED (FatOverlap)
    {
        mock.reset();
        mock.install_fat32_superfloppy(8u * 1024u * 1024u);
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);
    }

    // 1f. RECHECK #9: Ambiguous MBR 512 B LBA (64 + 8128 sectors) runs past 8 MiB under
    //     stock's 4 KiB sector geometry -> MUST BE REFUSED (FatOverlap)!
    //     A small MBR safe under BOTH 512 B and 4 KiB units (64 + 1024 -> 4.25 MiB) -> SAFE.
    {
        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/64u, /*part_sectors=*/8128u,
                               /*lba_unit=*/512u, /*vbr_bytes=*/8128u * 512u);
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);

        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/64u, /*part_sectors=*/1024u,
                               /*lba_unit=*/512u, /*vbr_bytes=*/1024u * 512u);
        FCHECK(log.init(mock.spi_flash_log()));
        FCHECK(log.safe_to_write());
        FCHECK(log.stats().fat_end_bytes == (64u + 1024u) * 4096u);
    }

    // 1f-bis. RECHECK #9: Stale FAT VBR at lba*512 (63*512=0x7E00, 1 MiB) MUST NOT mask a
    //         full-chip 4 KiB-LBA FAT volume at 63*4096=0x3F000 (1985 sectors = 8 MiB)!
    //         Also verify real stock 4096-byte-sector 8 MiB superfloppy (2048 * 4096) -> FatOverlap!
    {
        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/63u, /*part_sectors=*/1985u,
                               /*lba_unit=*/4096u, /*vbr_bytes=*/1985u * 4096u);
        // Plant a stale 1 MiB FAT16 boot sector at 63 * 512 = 0x7E00 in the gap!
        uint8_t stale_vbr[512]{};
        stale_vbr[0] = 0xEBu;
        stale_vbr[1] = 0x3Cu;
        stale_vbr[2] = 0x90u;
        stale_vbr[11] = 0x00u;
        stale_vbr[12] = 0x02u;  // 512 bytes/sector
        stale_vbr[13] = 4u;     // sectors/cluster
        stale_vbr[14] = 1u;     // reserved sectors
        stale_vbr[16] = 2u;     // num FATs
        stale_vbr[17] = 0x00u;
        stale_vbr[18] = 0x02u;  // 512 root entries
        stale_vbr[19] = 0x00u;
        stale_vbr[20] = 0x08u;  // 2048 sectors * 512 = 1 MiB
        stale_vbr[21] = 0xF8u;
        stale_vbr[22] = 8u;     // FAT size
        stale_vbr[510] = 0x55u;
        stale_vbr[511] = 0xAAu;
        mock.write_low_region_raw(63u * 512u, stale_vbr, sizeof(stale_vbr));

        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);

        // Real stock bps=4096 superfloppy spanning full 8 MiB (2048 * 4096 = 8 MiB) -> FatOverlap!
        mock.reset();
        mock.clear_low_region();
        uint8_t stock_bpb[512]{};
        stock_bpb[0] = 0xEBu;
        stock_bpb[1] = 0x3Cu;
        stock_bpb[2] = 0x90u;
        stock_bpb[11] = 0x00u;
        stock_bpb[12] = 0x10u;  // 4096 bytes/sector!
        stock_bpb[13] = 1u;     // sectors/cluster
        stock_bpb[14] = 1u;     // reserved sectors
        stock_bpb[16] = 2u;     // num FATs
        stock_bpb[17] = 0x00u;
        stock_bpb[18] = 0x02u;  // 512 root entries
        stock_bpb[19] = 0x00u;
        stock_bpb[20] = 0x08u;  // 2048 sectors * 4096 = 8 MiB!
        stock_bpb[21] = 0xF8u;
        stock_bpb[22] = 4u;     // FAT size
        stock_bpb[510] = 0x55u;
        stock_bpb[511] = 0xAAu;
        mock.write_low_region_raw(0u, stock_bpb, sizeof(stock_bpb));

        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);
    }

    // 1g. MBR 512 B LBA extending into 7.5 MiB -> REFUSED (FatOverlap)
    {
        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/64u, /*part_sectors=*/15360u,
                               /*lba_unit=*/512u, /*vbr_bytes=*/15360u * 512u);
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);
    }

    // 1h. MBR 4 KiB LBA safe vs overlapping
    {
        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/1u, /*part_sectors=*/1024u,
                               /*lba_unit=*/4096u, /*vbr_bytes=*/1024u * 4096u);
        FCHECK(log.init(mock.spi_flash_log()));
        FCHECK(log.safe_to_write());

        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/1u, /*part_sectors=*/1800u,
                               /*lba_unit=*/4096u, /*vbr_bytes=*/1800u * 4096u);
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
    }

    // 1i. Blank/corrupt sector 0 -> REFUSED (UnknownLayout)
    {
        mock.reset();
        mock.clear_low_region();
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::UnknownLayout);
        FCHECK(!log.start(100u));
        FCHECK(mock.total_erases() == 0u);
    }

    // 1j. Bad flash ID (0x0000 / 0xFFFF) -> REFUSED (BadFlashId); GD25Q64 (0xC816) -> SAFE
    {
        mock.reset();
        mock.set_flash_id(0xFFFFu);
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::BadFlashId);

        mock.set_flash_id(0xC816u);
        FCHECK(log.init(mock.spi_flash_log()));
        FCHECK(log.safe_to_write());
    }

    // 1k. Null HAL -> NoFlash
    {
        hal::SpiFlashLog null_hal{};
        FCHECK(!log.init(null_hal));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::NoFlash);
    }

    // 1l. W2: MBR with valid 4 MiB FAT16 partition 1 + non-FAT partition 2 -> REFUSED (UnknownLayout)
    {
        mock.reset();
        mock.install_mbr_fat16(/*part_lba=*/64u, /*part_sectors=*/8128u,
                               /*lba_unit=*/512u, /*vbr_bytes=*/8128u * 512u);
        // Add a non-empty partition entry #2 (Linux 0x83, LBA 9000, 1024 sectors) with no FAT VBR
        uint8_t pe2[16]{};
        pe2[4] = 0x83u;
        const uint32_t lba2 = 9000u;
        const uint32_t cnt2 = 1024u;
        pe2[8] = static_cast<uint8_t>(lba2 & 0xFFu);
        pe2[9] = static_cast<uint8_t>((lba2 >> 8) & 0xFFu);
        pe2[10] = static_cast<uint8_t>((lba2 >> 16) & 0xFFu);
        pe2[11] = static_cast<uint8_t>((lba2 >> 24) & 0xFFu);
        pe2[12] = static_cast<uint8_t>(cnt2 & 0xFFu);
        pe2[13] = static_cast<uint8_t>((cnt2 >> 8) & 0xFFu);
        pe2[14] = static_cast<uint8_t>((cnt2 >> 16) & 0xFFu);
        pe2[15] = static_cast<uint8_t>((cnt2 >> 24) & 0xFFu);
        mock.write_low_region_raw(0x1BEu + 16u, pe2, sizeof(pe2));

        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::UnknownLayout);
        FCHECK(mock.total_erases() == 0u);
        FCHECK(mock.total_programs() == 0u);
    }

    // 1m. W3: Superfloppy VBR missing 0x55AA signature -> REFUSED (UnknownLayout);
    //     both tot16 (small) and tot32 (large > 7 MiB) non-zero -> takes max -> FatOverlap!
    {
        mock.reset();
        mock.install_fat16_superfloppy(4u * 1024u * 1024u);
        const uint8_t bad_sig[2] = {0x00u, 0x00u};
        mock.write_low_region_raw(510u, bad_sig, sizeof(bad_sig));
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::UnknownLayout);

        // Restore valid 4 MiB FAT16 (tot16=8192) and ALSO set tot32=16000 (~7.8 MiB)
        mock.reset();
        mock.install_fat16_superfloppy(4u * 1024u * 1024u);
        const uint32_t big_tot32 = 16000u;
        const uint8_t tot32_le[4] = {
            static_cast<uint8_t>(big_tot32 & 0xFFu),
            static_cast<uint8_t>((big_tot32 >> 8) & 0xFFu),
            static_cast<uint8_t>((big_tot32 >> 16) & 0xFFu),
            static_cast<uint8_t>((big_tot32 >> 24) & 0xFFu),
        };
        mock.write_low_region_raw(32u, tot32_le, sizeof(tot32_le));
        FCHECK(!log.init(mock.spi_flash_log()));
        FCHECK(log.safety_status() == config::FlashSafetyStatus::FatOverlap);
    }
}

// -----------------------------------------------------------------------------
// 2. Hard Low-Level Bounds Enforcement (Defense in Depth)
// -----------------------------------------------------------------------------

void test_hal_hard_bounds() {
    sim::MockFlashLog mock;
    hal::SpiFlashLog fl = mock.spi_flash_log();
    uint8_t dummy[32]{};

    // Erase/program below 0x700000 MUST fail at HAL boundary
    FCHECK(!fl.erase_sector_start(0x000000u));
    FCHECK(!fl.erase_sector_start(0x6FF000u));
    FCHECK(!fl.program_page_start(0x000000u, dummy, sizeof(dummy)));
    FCHECK(!fl.program_page_start(0x6FFFF0u, dummy, sizeof(dummy)));

    // Unaligned sector erase MUST fail
    FCHECK(!fl.erase_sector_start(hal::kW25q64LogBase + 0x100u));

    // Cross-256B-page program MUST fail
    FCHECK(!fl.program_page_start(hal::kW25q64LogBase + 240u, dummy, 32u));

    // Beyond 8 MiB end MUST fail
    FCHECK(!fl.erase_sector_start(hal::kW25q64TotalSize));
    FCHECK(!fl.program_page_start(hal::kW25q64TotalSize - 16u, dummy, 32u));

    // Direct ops call below 0x700000 also caught and audited by MockFlashLog
    FCHECK(!fl.ops->erase_sector_start(fl.ctx, 0x000000u));
    FCHECK(!fl.ops->program_page_start(fl.ctx, 0x001000u, dummy, sizeof(dummy)));
    FCHECK(mock.protected_write_attempts() == 2u);
    FCHECK(mock.total_erases() == 0u);
    FCHECK(mock.total_programs() == 0u);
}

// -----------------------------------------------------------------------------
// 3. Non-Blocking WIP State Machine & RAM Buffering During Erase
// -----------------------------------------------------------------------------

void test_nonblocking_wip_and_buffering() {
    sim::MockFlashLog mock;
    // Simulate realistic multi-tick WIP delays: 25 ticks for 4 KiB erase, 3 ticks for program.
    mock.set_erase_busy_polls(25u);
    mock.set_program_busy_polls(3u);

    config::TelemetryLog log;
    FCHECK(log.init(mock.spi_flash_log(), hal::kW25q64LogBase, 4u));
    radio::SlotManager dummy_slots;

    // Enqueue 8 samples before the initial sector erase finishes!
    for (uint32_t i = 0u; i < 8u; ++i) {
        auto s = make_test_slot(static_cast<uint16_t>(5000u + i * 100u),
                                static_cast<uint16_t>(1000u + i * 10u), 12000u, 300u);
        FCHECK(log.enqueue_sample(1u, s, 1000u + i * 10u));
    }
    FCHECK(log.pending_count() == 8u);

    // Tick 1 launches non-blocking sector erase; must immediately report busy without stalling.
    uint32_t now_ms = 1100u;
    log.tick(now_ms, dummy_slots);
    FCHECK(log.is_flash_busy());
    FCHECK(mock.total_erases() == 0u);  // Still in progress!

    // Pump non-blocking ticks until all 8 records are committed.
    for (int step = 0; step < 200; ++step) {
        now_ms += 10u;
        log.tick(now_ms, dummy_slots);
        if (!log.is_flash_busy() && log.pending_count() == 0u) {
            break;
        }
    }

    FCHECK(!log.is_flash_busy());
    FCHECK(log.pending_count() == 0u);
    FCHECK(log.record_count() == 8u);
    FCHECK(mock.total_erases() == 1u);
    FCHECK(mock.total_programs() == 8u);
    FCHECK(mock.nor_violation_count() == 0u);
    FCHECK(mock.protected_write_attempts() == 0u);

    const auto recs = read_all_records(log);
    FCHECK(recs.size() == 8u);
    for (size_t i = 0; i < recs.size(); ++i) {
        FCHECK(recs[i].seq == i + 1u);
        FCHECK(recs[i].out_mv == static_cast<uint16_t>(5000u + i * 100u));
        FCHECK(recs[i].out_ma == static_cast<uint16_t>(1000u + i * 10u));
    }

    // Test WIP timeout safety: stuck busy > kLogEraseTimeoutMs stops cleanly without hanging.
    FCHECK(log.start(now_ms));
    mock.set_stuck_busy(true);
    // Queue a record and trigger timeout during program/erase
    FCHECK(log.enqueue_sample(1u, make_test_slot(3300u, 100u, 12000u, 290u), now_ms));
    mock.set_stuck_busy(false);
    mock.set_program_busy_polls(1000u);
    log.tick(now_ms + 5u, dummy_slots);  // Starts program
    FCHECK(log.is_flash_busy());
    // Jump past kLogProgramTimeoutMs (50 ms) while flash stays busy
    log.tick(now_ms + 100u, dummy_slots);
    FCHECK(!log.enabled());
    FCHECK(log.stats().error_count >= 1u);
}

// -----------------------------------------------------------------------------
// 4. Ring-Buffer Wrap-Around, Wear-Leveling & Cold-Boot Recovery
// -----------------------------------------------------------------------------

void test_ring_wraparound_and_wear_leveling() {
    constexpr uint32_t kTestSectors = 4u;  // 4 x 128 = 512 slots; guaranteed >= 384 retained
    sim::MockFlashLog mock;
    config::TelemetryLog log;
    radio::SlotManager dummy_slots;

    FCHECK(log.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
    FCHECK(log.capacity() == (kTestSectors - 1u) * config::kRecordsPerSector);

    // Write 1,100 records (> 2 full wraps of 512 slots)
    constexpr uint32_t kTotalWrite = 1100u;
    uint32_t now_ms = 1000u;
    for (uint32_t i = 1u; i <= kTotalWrite; ++i) {
        const uint8_t ch = static_cast<uint8_t>(((i - 1u) % 4u) + 1u);
        auto s = make_test_slot(static_cast<uint16_t>(1000u + (i % 20000u)),
                                static_cast<uint16_t>(100u + (i % 4000u)),
                                12000u, 320u);
        FCHECK(log.enqueue_sample(ch, s, now_ms));
        // Drain erase + program
        for (int t = 0; t < 4; ++t) {
            now_ms += 1u;
            log.tick(now_ms, dummy_slots);
        }
    }

    FCHECK(!log.is_flash_busy());
    FCHECK(log.pending_count() == 0u);
    FCHECK(mock.nor_violation_count() == 0u);
    FCHECK(mock.protected_write_attempts() == 0u);

    // Check wear-leveling: all 4 sectors must be erased nearly identically (max - min <= 1).
    uint32_t min_e = mock.sector_erase_count(0u);
    uint32_t max_e = mock.sector_erase_count(0u);
    for (uint32_t s = 0u; s < kTestSectors; ++s) {
        const uint32_t e = mock.sector_erase_count(s);
        FCHECK(e >= 2u);
        if (e < min_e) min_e = e;
        if (e > max_e) max_e = e;
    }
    FCHECK((max_e - min_e) <= 1u);

    // Verify retained window integrity & monotonic sequence numbers.
    const auto live_recs = read_all_records(log);
    FCHECK(live_recs.size() >= (kTestSectors - 1u) * config::kRecordsPerSector);
    FCHECK(live_recs.size() <= kTestSectors * config::kRecordsPerSector);
    FCHECK(live_recs.back().seq == kTotalWrite);
    for (size_t i = 1; i < live_recs.size(); ++i) {
        FCHECK(live_recs[i].seq == live_recs[i - 1u].seq + 1u);
    }

    // Simulate cold reboot: brand new TelemetryLog instance scanning the same W25Q64.
    config::TelemetryLog rebooted;
    FCHECK(rebooted.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
    FCHECK(rebooted.record_count() == live_recs.size());
    FCHECK(rebooted.stats().seq_min == live_recs.front().seq);
    FCHECK(rebooted.stats().seq_max == live_recs.back().seq);

    const auto boot_recs = read_all_records(rebooted);
    FCHECK(boot_recs.size() == live_recs.size());
    for (size_t i = 0; i < boot_recs.size(); ++i) {
        FCHECK(boot_recs[i].seq == live_recs[i].seq);
        FCHECK(boot_recs[i].out_mv == live_recs[i].out_mv);
        FCHECK(boot_recs[i].ch == live_recs[i].ch);
    }

    // Append more records after reboot and confirm continuity (seq = 1101..1110).
    for (uint32_t i = 1u; i <= 10u; ++i) {
        FCHECK(rebooted.enqueue_sample(2u, make_test_slot(9999u, 456u, 12000u, 310u), now_ms));
        for (int t = 0; t < 4; ++t) {
            now_ms += 1u;
            rebooted.tick(now_ms, dummy_slots);
        }
    }
    const auto after_recs = read_all_records(rebooted, kTotalWrite + 1u, 0u);
    FCHECK(after_recs.size() == 10u);
    FCHECK(after_recs.front().seq == kTotalWrite + 1u);
    FCHECK(after_recs.back().seq == kTotalWrite + 10u);
    FCHECK(mock.nor_violation_count() == 0u);
}

// -----------------------------------------------------------------------------
// 5. Power-Loss / Torn-Write / Mid-Erase / Bit-Flip Recovery
// -----------------------------------------------------------------------------

void test_power_loss_and_torn_writes() {
    constexpr uint32_t kTestSectors = 4u;
    radio::SlotManager dummy_slots;

    // 5a. Torn write mid-sector (only 14 of 32 bytes programmed at slot 5)
    {
        sim::MockFlashLog mock;
        config::TelemetryLog log;
        FCHECK(log.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));

        uint32_t t = 100u;
        for (uint32_t i = 0u; i < 5u; ++i) {
            FCHECK(log.enqueue_sample(1u, make_test_slot(5000u, 100u, 12000u, 300u), t));
            for (int k = 0; k < 4; ++k) {
                log.tick(++t, dummy_slots);
            }
        }
        FCHECK(log.record_count() == 5u);

        // Inject torn write (14 bytes written -> CRC32 bytes remain 0xFF)
        mock.inject_next_torn_write(14u);
        FCHECK(log.enqueue_sample(1u, make_test_slot(6000u, 200u, 12000u, 300u), t));
        for (int k = 0; k < 4; ++k) {
            log.tick(++t, dummy_slots);
        }

        // Reboot immediately after torn write
        config::TelemetryLog recovered;
        FCHECK(recovered.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
        FCHECK(recovered.record_count() == 5u);
        FCHECK(recovered.stats().seq_max == 5u);

        // Next write must skip torn slot 5 and write cleanly at slot 6 (zero NOR violations!)
        FCHECK(recovered.enqueue_sample(1u, make_test_slot(7000u, 300u, 12000u, 300u), t));
        for (int k = 0; k < 4; ++k) {
            recovered.tick(++t, dummy_slots);
        }
        FCHECK(mock.nor_violation_count() == 0u);

        const auto recs = read_all_records(recovered);
        FCHECK(recs.size() == 6u);
        FCHECK(recs[4].seq == 5u);
        FCHECK(recs[5].seq == 6u);
        FCHECK(recs[5].out_mv == 7000u);
    }

    // 5b. Torn write at slot 0 of sector 1 (right after sector 0 filled)
    {
        sim::MockFlashLog mock;
        config::TelemetryLog log;
        FCHECK(log.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));

        uint32_t t = 100u;
        for (uint32_t i = 0u; i < config::kRecordsPerSector; ++i) {
            FCHECK(log.enqueue_sample(1u, make_test_slot(5000u, 100u, 12000u, 300u), t));
            for (int k = 0; k < 4; ++k) {
                log.tick(++t, dummy_slots);
            }
        }
        FCHECK(log.record_count() == config::kRecordsPerSector);

        // Next write erases sector 1 and then tears on slot 0 (only 10 bytes written)
        mock.inject_next_torn_write(10u);
        FCHECK(log.enqueue_sample(1u, make_test_slot(8888u, 200u, 12000u, 300u), t));
        for (int k = 0; k < 4; ++k) {
            log.tick(++t, dummy_slots);
        }

        // Reboot: must recover intact sector 0 (128 records)
        config::TelemetryLog recovered;
        FCHECK(recovered.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
        FCHECK(recovered.record_count() == config::kRecordsPerSector);
        FCHECK(recovered.stats().seq_max == config::kRecordsPerSector);

        // Next write must erase sector 1 (wiping torn slot 0!) and write cleanly
        const uint32_t erases_before = mock.sector_erase_count(1u);
        FCHECK(recovered.enqueue_sample(2u, make_test_slot(9123u, 444u, 12000u, 300u), t));
        for (int k = 0; k < 4; ++k) {
            recovered.tick(++t, dummy_slots);
        }
        FCHECK(mock.sector_erase_count(1u) == erases_before + 1u);
        FCHECK(mock.nor_violation_count() == 0u);

        const auto tail = read_all_records(recovered, config::kRecordsPerSector + 1u, 0u);
        FCHECK(tail.size() == 1u);
        FCHECK(tail[0].seq == config::kRecordsPerSector + 1u);
        FCHECK(tail[0].out_mv == 9123u);
    }

    // 5c. Mid-erase garbage in sector 1 + bit flip inside a historical record
    {
        sim::MockFlashLog mock;
        config::TelemetryLog log;
        FCHECK(log.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));

        uint32_t t = 100u;
        for (uint32_t i = 0u; i < 10u; ++i) {
            FCHECK(log.enqueue_sample(1u, make_test_slot(static_cast<uint16_t>(4000u + i),
                                                         100u, 12000u, 300u), t));
            for (int k = 0; k < 4; ++k) {
                log.tick(++t, dummy_slots);
            }
        }

        // Simulate half-erased garbage in sector 1
        uint8_t junk[64];
        std::memset(junk, 0x5Au, sizeof(junk));
        mock.force_log_bytes(hal::kW25q64LogBase + hal::kW25q64SectorSize, junk, sizeof(junk));

        // Flip 1 bit in historical record #3 (slot index 2)
        mock.corrupt_log_byte(hal::kW25q64LogBase + 2u * config::kLogRecordSize + 12u, 0x01u);

        config::TelemetryLog recovered;
        FCHECK(recovered.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
        const auto recs = read_all_records(recovered);
        // 9 of 10 intact records recovered; corrupted record #3 rejected cleanly by CRC32
        FCHECK(recs.size() == 9u);
        for (const auto& r : recs) {
            FCHECK(r.seq != 3u);
            FCHECK(config::validate_log_record(r));
        }
    }
}

// -----------------------------------------------------------------------------
// 6. Non-Blocking Log Clear
// -----------------------------------------------------------------------------

void test_nonblocking_clear() {
    constexpr uint32_t kTestSectors = 4u;
    sim::MockFlashLog mock;
    mock.set_erase_busy_polls(5u);

    config::TelemetryLog log;
    radio::SlotManager dummy_slots;
    FCHECK(log.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));

    // Fill 150 records (spans 2 sectors)
    uint32_t t = 100u;
    for (uint32_t i = 0u; i < 150u; ++i) {
        FCHECK(log.enqueue_sample(1u, make_test_slot(5000u, 500u, 12000u, 300u), t));
        for (int k = 0; k < 15; ++k) {
            log.tick(++t, dummy_slots);
        }
    }
    FCHECK(log.record_count() == 150u);

    // Initiate non-blocking clear
    FCHECK(log.begin_clear(t));
    FCHECK(log.is_clearing());

    // Pump ticks until clear completes
    for (int k = 0; k < 200; ++k) {
        log.tick(++t, dummy_slots);
        if (!log.is_clearing()) {
            break;
        }
    }
    FCHECK(!log.is_clearing());
    FCHECK(!log.is_flash_busy());
    FCHECK(log.record_count() == 0u);
    FCHECK(read_all_records(log).empty());

    // Reboot after clear: must still see 0 records
    config::TelemetryLog rebooted;
    FCHECK(rebooted.init(mock.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
    FCHECK(rebooted.record_count() == 0u);
    FCHECK(mock.nor_violation_count() == 0u);

    // Regression: calling begin_clear() while ProgrammingRecord on sector 0 is actively BUSY
    // must wait for program WIP, THEN erase sector 0 so no stale records resurrect on reboot.
    {
        sim::MockFlashLog mock2;
        mock2.set_erase_busy_polls(3u);
        mock2.set_program_busy_polls(5u);

        config::TelemetryLog log2;
        FCHECK(log2.init(mock2.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
        uint32_t t2 = 100u;

        // First commit 2 records on sector 0, then start a 3rd program on sector 0 and clear mid-WIP.
        for (int i = 0; i < 2; ++i) {
            FCHECK(log2.enqueue_sample(1u, make_test_slot(5000u, 100u, 12000u, 300u), t2));
            for (int k = 0; k < 20; ++k) {
                log2.tick(++t2, dummy_slots);
            }
        }
        FCHECK(log2.record_count() == 2u);
        const uint32_t sec0_erases_before = mock2.sector_erase_count(0u);

        // Enqueue 3rd record and tick once so ProgrammingRecord is in-flight (WIP=1) on sector 0.
        FCHECK(log2.enqueue_sample(1u, make_test_slot(5500u, 200u, 12000u, 300u), t2));
        log2.tick(++t2, dummy_slots);
        FCHECK(log2.is_flash_busy());

        // Trigger begin_clear() right in the middle of sector 0 ProgrammingRecord!
        FCHECK(log2.begin_clear(++t2));
        FCHECK(log2.is_clearing());
        for (int k = 0; k < 200; ++k) {
            log2.tick(++t2, dummy_slots);
            if (!log2.is_clearing()) {
                break;
            }
        }
        FCHECK(!log2.is_clearing());
        FCHECK(!log2.is_flash_busy());
        FCHECK(mock2.sector_erase_count(0u) == sec0_erases_before + 1u);
        FCHECK(log2.record_count() == 0u);

        // Cold boot MUST see 0 records (sector 0 truly erased, no stale resurrection).
        config::TelemetryLog boot2;
        FCHECK(boot2.init(mock2.spi_flash_log(), hal::kW25q64LogBase, kTestSectors));
        FCHECK(boot2.record_count() == 0u);
        FCHECK(read_all_records(boot2).empty());
    }
}

// -----------------------------------------------------------------------------
// 7 & 8. ProtoEngine NDJSON & SCPI Integration Tests
// -----------------------------------------------------------------------------

struct LogProtoRig {
    sim::MockRadioSim mock_radio;
    sim::MockUsbSerial mock_usb;
    sim::MockConfigStore mock_cfg;
    sim::MockFlashLog mock_flash;
    hal::RadioDriver radio_drv{};
    hal::PairingSource pairing_src{};
    hal::UsbSerial usb_drv{};
    hal::ConfigStore cfg_store{};
    hal::SpiFlashLog flash_log{};
    radio::SlotManager slots;
    config::ConfigManager cfg;
    config::TelemetryLog log;
    proto::ProtoEngine proto;
    uint32_t now_ms = 0u;

    explicit LogProtoRig(bool overlap_fat = false) {
        if (overlap_fat) {
            mock_flash.install_fat32_superfloppy(8u * 1024u * 1024u);
        }
        radio_drv = mock_radio.radio_driver();
        pairing_src = mock_radio.pairing_source();
        usb_drv = mock_usb.usb_serial();
        cfg_store = mock_cfg.config_store();
        flash_log = mock_flash.spi_flash_log();
        slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        (void)cfg.load(cfg_store);
        (void)log.init(flash_log, hal::kW25q64LogBase, 8u);
        proto.init(usb_drv, slots, 0x4BAA43EEu, cfg, cfg_store);
        proto.attach_telemetry_log(&log);
        step_ms(1500u);
    }

    void step_ms(uint32_t total_ms, uint32_t dt = 10u) {
        const uint32_t target = now_ms + total_ms;
        while (now_ms < target) {
            now_ms += dt;
            slots.tick(now_ms);
            log.tick(now_ms, slots);
            proto.tick(now_ms);
        }
    }

    std::string send_cmd(std::string_view line) {
        (void)mock_usb.drain_tx();
        mock_usb.inject_rx(line);
        mock_usb.inject_rx("\n");
        for (int i = 0; i < 64; ++i) {
            log.tick(now_ms, slots);
            proto.tick(now_ms);
        }
        std::string resp = mock_usb.drain_tx();
        while (!resp.empty() && (resp.back() == '\n' || resp.back() == '\r')) {
            resp.pop_back();
        }
        return resp;
    }
};

void test_proto_ndjson_integration() {
    // 7a. Safe flash NDJSON full lifecycle: info -> log_status -> log_start -> dump -> stop -> clear
    {
        LogProtoRig rig(/*overlap_fat=*/false);

        const std::string info = rig.send_cmd("{\"id\":1,\"cmd\":\"info\"}");
        FCHECK(info.find("\"flash_log\"") != std::string::npos);

        const std::string st0 = rig.send_cmd("{\"id\":2,\"cmd\":\"log_status\"}");
        FCHECK(st0.find("\"ok\":true") != std::string::npos);
        FCHECK(st0.find("\"safe\":true") != std::string::npos);
        FCHECK(st0.find("\"safety\":\"SAFE\"") != std::string::npos);
        FCHECK(st0.find("\"records\":0") != std::string::npos);

        // Start logging CH1 + CH2 (mask = 0x03) at 200 ms interval
        const std::string start =
            rig.send_cmd("{\"id\":3,\"cmd\":\"log_start\",\"interval_ms\":200,\"ch_mask\":3}");
        FCHECK(start.find("\"ok\":true") != std::string::npos);
        FCHECK(start.find("\"enabled\":true") != std::string::npos);
        FCHECK(start.find("\"interval_ms\":200") != std::string::npos);

        // Run for 1000 ms (~5-6 sample cycles x 2 channels = 10-12 records)
        rig.step_ms(1050u, 10u);

        const std::string stop = rig.send_cmd("{\"id\":4,\"cmd\":\"log_stop\"}");
        FCHECK(stop.find("\"ok\":true") != std::string::npos);
        FCHECK(stop.find("\"enabled\":false") != std::string::npos);
        rig.step_ms(50u, 10u);  // Drain any in-flight write

        FCHECK(rig.log.record_count() >= 10u);

        // Paginated dump: limit 4 from oldest
        const std::string d1 =
            rig.send_cmd("{\"id\":5,\"cmd\":\"log_dump\",\"since_seq\":0,\"limit\":4}");
        FCHECK(d1.find("\"ok\":true") != std::string::npos);
        FCHECK(d1.find("\"more\":true") != std::string::npos);
        FCHECK(d1.find("\"next_seq\":5") != std::string::npos);
        FCHECK(d1.find("\"seq\":1") != std::string::npos);
        FCHECK(d1.find("\"seq\":4") != std::string::npos);

        // Second page starting at seq 5, filtered to CH1 only
        const std::string d2 =
            rig.send_cmd("{\"id\":6,\"cmd\":\"log_dump\",\"since_seq\":5,\"limit\":20,\"ch\":1}");
        FCHECK(d2.find("\"ok\":true") != std::string::npos);
        FCHECK(d2.find("\"more\":false") != std::string::npos);
        FCHECK(d2.find("\"ch\":1") != std::string::npos);
        FCHECK(d2.find("\"ch\":2") == std::string::npos);

        // Clear log asynchronously
        const std::string clr = rig.send_cmd("{\"id\":7,\"cmd\":\"log_clear\"}");
        FCHECK(clr.find("\"ok\":true") != std::string::npos);
        FCHECK(clr.find("\"queued\":true") != std::string::npos);
        rig.step_ms(200u, 10u);

        const std::string st1 = rig.send_cmd("{\"id\":8,\"cmd\":\"log_status\"}");
        FCHECK(st1.find("\"records\":0") != std::string::npos);
        FCHECK(st1.find("\"busy\":false") != std::string::npos);
        FCHECK(rig.mock_flash.nor_violation_count() == 0u);
        FCHECK(rig.mock_flash.protected_write_attempts() == 0u);

        // Regression: lookahead across >16 non-matching records (multi-tick Busy yield)
        // must make progress and emit footer cleanly (never livelock).
        FCHECK(rig.log.enqueue_sample(1u, make_test_slot(5000u, 500u, 12000u, 300u), rig.now_ms));
        rig.step_ms(40u, 10u);
        for (int i = 0; i < 25; ++i) {
            FCHECK(rig.log.enqueue_sample(2u, make_test_slot(12000u, 1000u, 19000u, 350u),
                                          rig.now_ms));
            rig.step_ms(40u, 10u);
        }
        const std::string d_no_more =
            rig.send_cmd("{\"id\":9,\"cmd\":\"log_dump\",\"limit\":1,\"ch\":1}");
        FCHECK(d_no_more.find("\"ok\":true") != std::string::npos);
        FCHECK(d_no_more.find("\"more\":false") != std::string::npos);
        FCHECK(d_no_more.find("\"ch\":1") != std::string::npos);

        // Add another CH1 record after the 25 CH2 records -> lookahead must find it ("more":true)
        FCHECK(rig.log.enqueue_sample(1u, make_test_slot(5100u, 510u, 12000u, 300u), rig.now_ms));
        rig.step_ms(40u, 10u);
        const std::string d_has_more =
            rig.send_cmd("{\"id\":10,\"cmd\":\"log_dump\",\"limit\":1,\"ch\":1}");
        FCHECK(d_has_more.find("\"ok\":true") != std::string::npos);
        FCHECK(d_has_more.find("\"more\":true") != std::string::npos);
        FCHECK(d_has_more.find("\"ch\":1") != std::string::npos);
    }

    // 7b. FAT overlap refusal over NDJSON
    {
        LogProtoRig rig(/*overlap_fat=*/true);
        const std::string st = rig.send_cmd("{\"id\":10,\"cmd\":\"log_status\"}");
        FCHECK(st.find("\"safe\":false") != std::string::npos);
        FCHECK(st.find("\"safety\":\"FAT_OVERLAP\"") != std::string::npos);

        const std::string start = rig.send_cmd("{\"id\":11,\"cmd\":\"log_start\"}");
        FCHECK(start.find("\"ok\":false") != std::string::npos);
        FCHECK(start.find("\"err\":\"FAT_OVERLAP\"") != std::string::npos);

        const std::string clr = rig.send_cmd("{\"id\":12,\"cmd\":\"log_clear\"}");
        FCHECK(clr.find("\"ok\":false") != std::string::npos);
        FCHECK(clr.find("\"err\":\"FAT_OVERLAP\"") != std::string::npos);
        FCHECK(rig.mock_flash.total_erases() == 0u);
        FCHECK(rig.mock_flash.total_programs() == 0u);
    }
}

void test_proto_scpi_integration() {
    // 8a. Safe flash SCPI lifecycle
    {
        LogProtoRig rig(/*overlap_fat=*/false);
        FCHECK(rig.send_cmd("LOG:STAT?") == "0");
        FCHECK(rig.send_cmd("LOG:INT 250").empty());
        FCHECK(rig.send_cmd("LOG:INT?") == "250");
        FCHECK(rig.send_cmd("LOG:MASK 1").empty());
        FCHECK(rig.send_cmd("LOG:MASK?") == "1");
        FCHECK(rig.send_cmd("LOG:STAT ON").empty());
        FCHECK(rig.send_cmd("LOG:STAT?") == "1");

        rig.step_ms(800u, 10u);
        FCHECK(rig.send_cmd("LOG:STAT OFF").empty());
        rig.step_ms(50u, 10u);

        const std::string cnt_str = rig.send_cmd("LOG:COUN?");
        FCHECK(std::atoi(cnt_str.c_str()) >= 3);

        const std::string info = rig.send_cmd("LOG:INFO?");
        FCHECK(info.find("SAFE,0,") == 0u);

        const std::string dump = rig.send_cmd("LOG:DUMP? 2,1");
        FCHECK(dump.find("\"ok\":true") != std::string::npos);
        FCHECK(dump.find("\"seq\":1") != std::string::npos);
        FCHECK(dump.find("\"seq\":2") != std::string::npos);

        FCHECK(rig.send_cmd("LOG:CLE").empty());
        rig.step_ms(100u, 10u);
        FCHECK(rig.send_cmd("LOG:COUN?") == "0");
        FCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");
    }

    // 8b. FAT overlap refusal over SCPI pushes -203 "Flash write protected"
    {
        LogProtoRig rig(/*overlap_fat=*/true);
        const std::string info = rig.send_cmd("LOG:INFO?");
        FCHECK(info.find("FAT_OVERLAP,0,0,") == 0u);

        FCHECK(rig.send_cmd("LOG:STAT ON").empty());
        FCHECK(rig.send_cmd("SYST:ERR?") == "-203,\"Flash write protected\"");

        FCHECK(rig.send_cmd("LOG:CLE").empty());
        FCHECK(rig.send_cmd("SYST:ERR?") == "-203,\"Flash write protected\"");
        FCHECK(rig.mock_flash.total_erases() == 0u);
    }
}

}  // namespace

int run_flash_log_tests() {
    g_flog_failures = 0;
    test_fat_safety_verification();
    test_hal_hard_bounds();
    test_nonblocking_wip_and_buffering();
    test_ring_wraparound_and_wear_leveling();
    test_power_loss_and_torn_writes();
    test_nonblocking_clear();
    test_proto_ndjson_integration();
    test_proto_scpi_integration();
    return g_flog_failures;
}
