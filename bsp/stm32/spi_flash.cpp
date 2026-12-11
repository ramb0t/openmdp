// SPDX-License-Identifier: MIT
// Clean-room read-only W25Q64 SPI NOR flash driver on SPI2 (PB12-PB15).
// Contains ONLY Read ID (0x90) and Read Data (0x03) — NO write or erase opcodes.

#include "spi_flash.hpp"
#include "regs.hpp"

namespace bsp {

namespace {

inline constexpr uint8_t kOpReadData = 0x03u;
inline constexpr uint8_t kOpReadMfId = 0x90u;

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

} // namespace

void spi_flash_init() {
    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopbEn);
    stm32::reg_set(rcc->APB1ENR, stm32::kRccApb1Spi2En);

    // PB12 = CS (Out_PP 50 MHz, idle HIGH)
    cs_high();
    stm32::gpio_config_pin(stm32::GPIOB(), 12u, stm32::kGpioOutPp50);
    // PB13 = SPI2_SCK, PB15 = SPI2_MOSI (AF_PP 50 MHz)
    stm32::gpio_config_pin(stm32::GPIOB(), 13u, stm32::kGpioAfPp50);
    stm32::gpio_config_pin(stm32::GPIOB(), 15u, stm32::kGpioAfPp50);
    // PB14 = SPI2_MISO (IN_PU)
    stm32::gpio_config_input_pu(stm32::GPIOB(), 14u);

    auto* spi = stm32::SPI2();
    spi->CR1 = 0u;
    spi->CR2 = 0u;
    // Mode 3 (CPOL=1, CPHA=1), Master, SSM+SSI, BR=/4 (36 MHz / 4 = 9 MHz), 8-bit MSB-first
    spi->CR1 = stm32::kSpiCr1Cpol
             | stm32::kSpiCr1Cpha
             | stm32::kSpiCr1Mstr
             | (1u << 3) // BR = 0b001 (/4 -> 9 MHz)
             | stm32::kSpiCr1Ssm
             | stm32::kSpiCr1Ssi
             | stm32::kSpiCr1Spe;

    // Dummy clock with CS high to clear initial state
    (void)spi2_xfer(0xFFu);
    spi2_wait_idle();
}

uint32_t spi_flash_read_id() {
    cs_low();
    (void)spi2_xfer(kOpReadMfId);
    (void)spi2_xfer(0x00u);
    (void)spi2_xfer(0x00u);
    (void)spi2_xfer(0x00u);
    const uint8_t mfr = spi2_xfer(0xFFu);
    const uint8_t dev = spi2_xfer(0xFFu);
    spi2_wait_idle();
    cs_high();
    return (static_cast<uint32_t>(mfr) << 8) | static_cast<uint32_t>(dev);
}

bool spi_flash_read(uint32_t offset, uint8_t* buf, size_t len) {
    if (len == 0u) {
        return true;
    }
    if (buf == nullptr || offset >= kW25q64SizeBytes || len > (kW25q64SizeBytes - offset)) {
        return false;
    }

    cs_low();
    (void)spi2_xfer(kOpReadData);
    (void)spi2_xfer(static_cast<uint8_t>((offset >> 16) & 0xFFu));
    (void)spi2_xfer(static_cast<uint8_t>((offset >>  8) & 0xFFu));
    (void)spi2_xfer(static_cast<uint8_t>(offset & 0xFFu));
    for (size_t i = 0u; i < len; ++i) {
        buf[i] = spi2_xfer(0xFFu);
    }
    spi2_wait_idle();
    cs_high();
    return true;
}

} // namespace bsp
