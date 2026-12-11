// SPDX-License-Identifier: MIT
// OpenMDP — Strictly-bounded STM32F103HD internal flash driver for OpenMDP's
// own 2 x 2 KiB ping-pong config pages (0x0803C800..0x0803D7FF ONLY).
// NEVER touches bootloader (<0x08008000), app (<0x0803C000), stock settings
// (0x0803C000..0x0803C7FF), or boot logo (>=0x0803D800).

#pragma once

#include <cstddef>
#include <cstdint>

namespace bsp {

inline constexpr uintptr_t kInternalFlashConfigBase  = 0x0803C800u;
inline constexpr uintptr_t kInternalFlashConfigPage0 = 0x0803C800u;
inline constexpr uintptr_t kInternalFlashConfigPage1 = 0x0803D000u;
inline constexpr uintptr_t kInternalFlashConfigEnd   = 0x0803D800u;
inline constexpr uint32_t  kInternalFlashPageSize    = 2048u;
inline constexpr uint8_t   kInternalFlashPageCount   = 2u;

bool internal_flash_read_page(uint8_t page_idx, uint8_t* dst, size_t len);
bool internal_flash_erase_page(uint8_t page_idx);
bool internal_flash_write_halfwords(uint8_t page_idx, uint16_t offset,
                                    const uint16_t* data, size_t count);

} // namespace bsp
