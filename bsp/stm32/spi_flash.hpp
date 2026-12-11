#pragma once

// SPDX-License-Identifier: MIT
// Clean-room read-only W25Q64 SPI NOR flash driver on SPI2 (PB12-PB15).
// Strictly READ-ONLY: zero write/erase opcodes exist in this driver.

#include <cstddef>
#include <cstdint>

namespace bsp {

inline constexpr uint32_t kW25q64SizeBytes = 8u * 1024u * 1024u; // 8 MiB

// Configures PB12 (CS), PB13 (SCK), PB14 (MISO), PB15 (MOSI) and SPI2 Mode 3 at 9 MHz.
void spi_flash_init();

// Reads W25Q64 Manufacturer/Device ID via 0x90 00 00 00 (expected 0xEF16 for W25Q64).
uint32_t spi_flash_read_id();

// Reads `len` bytes from W25Q64 starting at 24-bit `offset` via opcode 0x03.
bool spi_flash_read(uint32_t offset, uint8_t* buf, size_t len);

} // namespace bsp
