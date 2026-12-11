// SPDX-License-Identifier: MIT
// Clean-room non-blocking W25Q64 write/erase extension on SPI2 (PB12-PB15).
// Hard-bounded to [0x700000, 0x800000). Never blocks waiting for WIP==0.
// Never touches AFIO->MAPR, PA13/PA14, PD11, or GPIOD.

#include "w25q64_write.hpp"

#include "hal/flash_log_hal.hpp"
#include "regs.hpp"
#include "spi_flash.hpp"

namespace bsp {

// W1: Compile-time opt-in for W25Q64 flash erase/program opcodes (default OFF on stock-FAT builds
// so zero 0x20/0x02/0x06 opcodes link into the binary unless explicitly enabled).
#ifndef OPENMDP_ENABLE_W25Q64_WRITE
#define OPENMDP_ENABLE_W25Q64_WRITE 0
#endif

namespace {

inline constexpr uint8_t kOpReadSr1      = 0x05u;
inline constexpr uint8_t kSr1WipMask     = 0x01u;
#if OPENMDP_ENABLE_W25Q64_WRITE
inline constexpr uint8_t kOpPageProgram  = 0x02u;
inline constexpr uint8_t kOpWriteEnable  = 0x06u;
inline constexpr uint8_t kOpSectorErase  = 0x20u;
inline constexpr uint8_t kSr1WelMask     = 0x02u;
#endif

inline void cs_low() {
    stm32::GPIOB()->BRR = (1u << 12);
}

inline void cs_high() {
    stm32::GPIOB()->BSRR = (1u << 12);
}

uint8_t spi2_xfer(uint8_t tx) {
    auto* spi = stm32::SPI2();
    uint32_t guard = 20000u;
    while ((spi->SR & stm32::kSpiSrTxe) == 0u && --guard > 0u) {}
    spi->DR = tx;
    guard = 20000u;
    while ((spi->SR & stm32::kSpiSrRxne) == 0u && --guard > 0u) {}
    return static_cast<uint8_t>(spi->DR);
}

void spi2_wait_idle() {
    auto* spi = stm32::SPI2();
    uint32_t guard = 20000u;
    while ((spi->SR & stm32::kSpiSrBsy) != 0u && --guard > 0u) {}
}

#if OPENMDP_ENABLE_W25Q64_WRITE
bool is_in_log_region(uint32_t offset, size_t len) {
    if (len == 0u) {
        return false;
    }
    if (offset < hal::kW25q64LogBase || offset >= hal::kW25q64LogEnd) {
        return false;
    }
    return len <= static_cast<size_t>(hal::kW25q64LogEnd - offset);
}

bool send_write_enable() {
    cs_low();
    (void)spi2_xfer(kOpWriteEnable);
    spi2_wait_idle();
    cs_high();

    // Verify WEL latched and device is not busy.
    const uint8_t sr1 = w25q64_read_sr1();
    return (sr1 & kSr1WipMask) == 0u && (sr1 & kSr1WelMask) != 0u;
}
#endif

} // namespace

uint8_t w25q64_read_sr1() {
    cs_low();
    (void)spi2_xfer(kOpReadSr1);
    const uint8_t sr1 = spi2_xfer(0xFFu);
    spi2_wait_idle();
    cs_high();
    return sr1;
}

bool w25q64_is_busy() {
    return (w25q64_read_sr1() & kSr1WipMask) != 0u;
}

bool w25q64_log_read(uint32_t offset, uint8_t* buf, size_t len) {
    if (w25q64_is_busy()) {
        return false;
    }
    return spi_flash_read(offset, buf, len);
}

bool w25q64_erase_sector_start(uint32_t offset) {
#if !OPENMDP_ENABLE_W25Q64_WRITE
    (void)offset;
    return false;
#else
    // Ironclad hardware bounds: 4 KiB-aligned and strictly within [0x700000, 0x800000).
    if ((offset & (hal::kW25q64SectorSize - 1u)) != 0u) {
        return false;
    }
    if (!is_in_log_region(offset, hal::kW25q64SectorSize)) {
        return false;
    }
    if (w25q64_is_busy()) {
        return false;
    }
    if (!send_write_enable()) {
        return false;
    }

    cs_low();
    (void)spi2_xfer(kOpSectorErase);
    (void)spi2_xfer(static_cast<uint8_t>((offset >> 16) & 0xFFu));
    (void)spi2_xfer(static_cast<uint8_t>((offset >>  8) & 0xFFu));
    (void)spi2_xfer(static_cast<uint8_t>(offset & 0xFFu));
    spi2_wait_idle();
    cs_high();
    // Non-blocking: erase proceeds internally in W25Q64 (45-400 ms); caller polls w25q64_is_busy().
    return true;
#endif
}

bool w25q64_program_page_start(uint32_t offset, const uint8_t* data, size_t len) {
#if !OPENMDP_ENABLE_W25Q64_WRITE
    (void)offset;
    (void)data;
    (void)len;
    return false;
#else
    if (data == nullptr || len == 0u || len > hal::kW25q64PageSize) {
        return false;
    }
    // Ironclad hardware bounds: strictly within [0x700000, 0x800000) and single 256 B page.
    if (!is_in_log_region(offset, len)) {
        return false;
    }
    const uint32_t page_off = offset & (hal::kW25q64PageSize - 1u);
    if (page_off + len > hal::kW25q64PageSize) {
        return false;
    }
    if (w25q64_is_busy()) {
        return false;
    }
    if (!send_write_enable()) {
        return false;
    }

    cs_low();
    (void)spi2_xfer(kOpPageProgram);
    (void)spi2_xfer(static_cast<uint8_t>((offset >> 16) & 0xFFu));
    (void)spi2_xfer(static_cast<uint8_t>((offset >>  8) & 0xFFu));
    (void)spi2_xfer(static_cast<uint8_t>(offset & 0xFFu));
    for (size_t i = 0u; i < len; ++i) {
        (void)spi2_xfer(data[i]);
    }
    spi2_wait_idle();
    cs_high();
    // Non-blocking: program proceeds internally in W25Q64 (0.4-3 ms); caller polls w25q64_is_busy().
    return true;
#endif
}

} // namespace bsp
