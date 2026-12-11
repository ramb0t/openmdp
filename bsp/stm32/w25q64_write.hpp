#pragma once

// SPDX-License-Identifier: MIT
// Clean-room non-blocking W25Q64 write/erase extension on SPI2 (PB12-PB15).
// Strictly hard-bounded to OpenMDP's reserved upper 1 MiB telemetry log region
// [0x700000, 0x800000). Lower flash (0x000000..0x6FFFFF, hosting stock FAT /
// RX_ADDR.TXT) is unconditionally write-protected at the driver boundary.

#include <cstddef>
#include <cstdint>

namespace bsp {

// Read W25Q64 Status Register-1 (opcode 0x05). Bit 0 = WIP/BUSY, Bit 1 = WEL.
uint8_t w25q64_read_sr1();

// Non-blocking check of W25Q64 WIP/BUSY bit (true while erase/program active).
bool w25q64_is_busy();

// Read `len` bytes from anywhere in [0, 8 MiB); returns false if flash is busy.
bool w25q64_log_read(uint32_t offset, uint8_t* buf, size_t len);

// Start a non-blocking 4 KiB sector erase (0x06 + 0x20).
// Hard-refuses if busy, unaligned, or outside [0x700000, 0x800000).
// Returns immediately after launching erase; poll w25q64_is_busy() for completion.
bool w25q64_erase_sector_start(uint32_t offset);

// Start a non-blocking page program (0x06 + 0x02) of 1..256 bytes within a single 256 B page.
// Hard-refuses if busy, crosses a 256 B page boundary, or outside [0x700000, 0x800000).
// Returns immediately after clocking data; poll w25q64_is_busy() for completion.
bool w25q64_program_page_start(uint32_t offset, const uint8_t* data, size_t len);

} // namespace bsp
