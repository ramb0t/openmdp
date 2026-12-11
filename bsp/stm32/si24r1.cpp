// SPDX-License-Identifier: MIT
// Clean-room Si24R1 / nRF24L01+ driver on remapped SPI1.
// Pins: PB3=SCK, PB4=MISO, PB5=MOSI, PA15=CSN, PD2=CE, PD6=IRQ (PD11 untouched!).

#include "si24r1.hpp"
#include "clock.hpp"
#include "regs.hpp"

namespace bsp {

namespace {

// Si24R1 / nRF24L01+ SPI commands
inline constexpr uint8_t kCmdReadReg      = 0x00u;
inline constexpr uint8_t kCmdWriteReg     = 0x20u;
inline constexpr uint8_t kCmdReadRxPl     = 0x61u;
inline constexpr uint8_t kCmdWriteTxPl    = 0xA0u;
inline constexpr uint8_t kCmdFlushTx      = 0xE1u;
inline constexpr uint8_t kCmdFlushRx      = 0xE2u;
inline constexpr uint8_t kCmdNop          = 0xFFu;

// Si24R1 / nRF24L01+ registers
inline constexpr uint8_t kRegConfig       = 0x00u;
inline constexpr uint8_t kRegEnAa         = 0x01u;
inline constexpr uint8_t kRegEnRxAddr     = 0x02u;
inline constexpr uint8_t kRegSetupAw      = 0x03u;
inline constexpr uint8_t kRegSetupRetr    = 0x04u;
inline constexpr uint8_t kRegRfCh         = 0x05u;
inline constexpr uint8_t kRegRfSetup      = 0x06u;
inline constexpr uint8_t kRegStatus       = 0x07u;
inline constexpr uint8_t kRegRxAddrP0     = 0x0Au;
inline constexpr uint8_t kRegTxAddr       = 0x10u;
inline constexpr uint8_t kRegRxPwP0       = 0x11u;
inline constexpr uint8_t kRegDynpd        = 0x1Cu;
inline constexpr uint8_t kRegFeature      = 0x1Du;

// Last configured (rf_ch, addr) cache to minimize TX->RX turnaround SPI overhead
bool    g_rf_cache_valid = false;
uint8_t g_rf_cached_ch   = 0xFFu;
uint8_t g_rf_cached_addr[5] = {};

bool rf_addr_equals(const uint8_t a[5], const uint8_t b[5]) {
    for (int i = 0; i < 5; ++i) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

void rf_cache_store(uint8_t rf_ch, const uint8_t addr[5]) {
    g_rf_cached_ch = static_cast<uint8_t>(rf_ch & 0x7Fu);
    for (int i = 0; i < 5; ++i) {
        g_rf_cached_addr[i] = addr[i];
    }
    g_rf_cache_valid = true;
}

// STATUS bits
inline constexpr uint8_t kStatusMaxRt     = 0x10u;
inline constexpr uint8_t kStatusTxDs      = 0x20u;
inline constexpr uint8_t kStatusRxDr      = 0x40u;
inline constexpr uint8_t kStatusClearAll  = 0x70u;

// Stock MDP RF link constants (docs/hardware-and-protocol.md §6.1)
inline constexpr uint8_t kCfgTx           = 0x0Eu; // EN_CRC | CRCO(16b) | PWR_UP | PTX
inline constexpr uint8_t kCfgRx           = 0x0Fu; // EN_CRC | CRCO(16b) | PWR_UP | PRX
inline constexpr uint8_t kSetupAw5B       = 0x03u; // 5-byte address width
inline constexpr uint8_t kSetupRetr500x10 = 0x1Au; // ARD=500 us, ARC=10 retries
inline constexpr uint8_t kRfSetup2Mbps    = 0x0Fu; // 2 Mbps, max TX power, LNA_HCURR=1
inline constexpr uint8_t kPayloadLen      = 32u;

inline void csn_low()  { stm32::GPIOA()->BRR  = (1u << 15); }
inline void csn_high() { stm32::GPIOA()->BSRR = (1u << 15); }
inline void ce_low()   { stm32::GPIOD()->BRR  = (1u << 2); }
inline void ce_high()  { stm32::GPIOD()->BSRR = (1u << 2); }
inline bool irq_low()  { return (stm32::GPIOD()->IDR & (1u << 6)) == 0u; }

uint8_t spi1_xfer(uint8_t tx) {
    auto* spi = stm32::SPI1();
    uint32_t guard = 20000u;
    while ((spi->SR & stm32::kSpiSrTxe) == 0u && --guard > 0u) {}
    spi->DR = tx;
    guard = 20000u;
    while ((spi->SR & stm32::kSpiSrRxne) == 0u && --guard > 0u) {}
    return static_cast<uint8_t>(spi->DR);
}

void spi1_wait_idle() {
    auto* spi = stm32::SPI1();
    uint32_t guard = 20000u;
    while ((spi->SR & stm32::kSpiSrBsy) != 0u && --guard > 0u) {}
}

uint8_t read_status() {
    csn_low();
    const uint8_t st = spi1_xfer(kCmdNop);
    spi1_wait_idle();
    csn_high();
    return st;
}

void write_reg(uint8_t reg, uint8_t val) {
    csn_low();
    (void)spi1_xfer(static_cast<uint8_t>(kCmdWriteReg | (reg & 0x1Fu)));
    (void)spi1_xfer(val);
    spi1_wait_idle();
    csn_high();
}

void write_cmd(uint8_t cmd) {
    csn_low();
    (void)spi1_xfer(cmd);
    spi1_wait_idle();
    csn_high();
}

void write_buf(uint8_t cmd, const uint8_t* data, uint8_t len) {
    csn_low();
    (void)spi1_xfer(cmd);
    for (uint8_t i = 0u; i < len; ++i) {
        (void)spi1_xfer(data[i]);
    }
    spi1_wait_idle();
    csn_high();
}

void read_buf(uint8_t cmd, uint8_t* data, uint8_t len) {
    csn_low();
    (void)spi1_xfer(cmd);
    for (uint8_t i = 0u; i < len; ++i) {
        data[i] = spi1_xfer(0xFFu);
    }
    spi1_wait_idle();
    csn_high();
}

} // namespace

void si24r1_init() {
    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB2ENR,
                   stm32::kRccApb2AfioEn
                 | stm32::kRccApb2IopaEn
                 | stm32::kRccApb2IopbEn
                 | stm32::kRccApb2IopdEn
                 | stm32::kRccApb2Spi1En);

    // Atomic AFIO->MAPR write: SWJ_CFG=0b010 (JTAG off, SWD ON), TIM2_REMAP=0b10, SPI1_REMAP=1
    stm32::AFIO()->MAPR = stm32::kAfioMaprVal;

    // PA15 = CSN (Out_PP 50 MHz, idle HIGH)
    csn_high();
    stm32::gpio_config_pin(stm32::GPIOA(), 15u, stm32::kGpioOutPp50);

    // PB3 = SPI1_SCK, PB5 = SPI1_MOSI (AF_PP 50 MHz); PB4 = SPI1_MISO (IN_PU)
    stm32::gpio_config_pin(stm32::GPIOB(), 3u, stm32::kGpioAfPp50);
    stm32::gpio_config_input_pu(stm32::GPIOB(), 4u);
    stm32::gpio_config_pin(stm32::GPIOB(), 5u, stm32::kGpioAfPp50);

    // PD2 = CE (Out_PP 50 MHz, idle LOW), PD6 = IRQ (IN_PU).
    // SAFETY: Never touch PD11 or reset GPIOD!
    ce_low();
    stm32::gpio_config_pin(stm32::GPIOD(), 2u, stm32::kGpioOutPp50);
    stm32::gpio_config_input_pu(stm32::GPIOD(), 6u);

    auto* spi = stm32::SPI1();
    spi->CR1 = 0u;
    spi->CR2 = 0u;
    // Mode 0 (CPOL=0, CPHA=0), Master, SSM+SSI, BR=/8 (72 MHz / 8 = 9 MHz), 8-bit MSB-first
    spi->CR1 = stm32::kSpiCr1Mstr
             | (2u << 3) // BR = 0b010 (/8 -> 9 MHz)
             | stm32::kSpiCr1Ssm
             | stm32::kSpiCr1Ssi
             | stm32::kSpiCr1Spe;

    // Clear initial state, force static 32-byte payloads, and power up into Standby-I
    // (Tpd2stby <= 1.5 ms)
    g_rf_cache_valid = false;
    (void)spi1_xfer(0xFFu);
    spi1_wait_idle();
    write_reg(kRegDynpd, 0x00u);
    write_reg(kRegFeature, 0x00u);
    write_reg(kRegEnAa, 0x01u);
    write_reg(kRegEnRxAddr, 0x01u);
    write_reg(kRegSetupAw, kSetupAw5B);
    write_reg(kRegSetupRetr, kSetupRetr500x10);
    write_reg(kRegRfSetup, kRfSetup2Mbps);
    write_reg(kRegRxPwP0, kPayloadLen);
    write_reg(kRegConfig, kCfgTx);
    delay_ms(2u);
    si24r1_standby();
}

bool si24r1_probe() {
    static constexpr uint8_t kPattern[5] = {0xA5u, 0xA5u, 0xA5u, 0xA5u, 0xA5u};
    uint8_t readback[5] = {};

    ce_low();
    g_rf_cache_valid = false; // TX_ADDR will be overwritten by probe pattern
    write_buf(static_cast<uint8_t>(kCmdWriteReg | kRegTxAddr), kPattern, 5u);
    read_buf(static_cast<uint8_t>(kCmdReadReg | kRegTxAddr), readback, 5u);

    for (int i = 0; i < 5; ++i) {
        if (readback[i] != 0xA5u) {
            return false;
        }
    }
    return true;
}

bool si24r1_tx_packet(uint8_t rf_ch, const uint8_t addr[5], const uint8_t pkt[32]) {
    if (addr == nullptr || pkt == nullptr) {
        return false;
    }

    const uint8_t ch = static_cast<uint8_t>(rf_ch & 0x7Fu);

    ce_low();
    write_reg(kRegStatus, kStatusClearAll);
    write_cmd(kCmdFlushRx);
    write_cmd(kCmdFlushTx);

    if (!g_rf_cache_valid || g_rf_cached_ch != ch || !rf_addr_equals(g_rf_cached_addr, addr)) {
        write_buf(static_cast<uint8_t>(kCmdWriteReg | kRegTxAddr), addr, 5u);
        write_buf(static_cast<uint8_t>(kCmdWriteReg | kRegRxAddrP0), addr, 5u);
        write_reg(kRegEnAa, 0x01u);
        write_reg(kRegEnRxAddr, 0x01u);
        write_reg(kRegSetupAw, kSetupAw5B);
        write_reg(kRegSetupRetr, kSetupRetr500x10);
        write_reg(kRegRfCh, ch);
        write_reg(kRegRxPwP0, kPayloadLen);
        write_reg(kRegRfSetup, kRfSetup2Mbps);
        rf_cache_store(ch, addr);
    }
    write_reg(kRegConfig, kCfgTx);

    write_buf(kCmdWriteTxPl, pkt, kPayloadLen);
    ce_high();

    // Poll for TX_DS or MAX_RT with bounded 12 ms timeout
    // (10 retries x 500 us + PLL lock + air time <= ~7 ms)
    const uint32_t start = millis();
    bool acked = false;
    while ((millis() - start) < 12u) {
        if (irq_low()) {
            const uint8_t st = read_status();
            if ((st & kStatusTxDs) != 0u) {
                acked = true;
                break;
            }
            if ((st & kStatusMaxRt) != 0u) {
                break;
            }
        }
    }

    // Fallback check in case IRQ line was missed on edge
    if (!acked) {
        const uint8_t st = read_status();
        if ((st & kStatusTxDs) != 0u) {
            acked = true;
        }
    }

    ce_low();
    if (!acked) {
        write_cmd(kCmdFlushTx);
    }
    write_reg(kRegStatus, kStatusClearAll);
    return acked;
}

void si24r1_start_rx(uint8_t rf_ch, const uint8_t addr[5]) {
    if (addr == nullptr) {
        return;
    }

    const uint8_t ch = static_cast<uint8_t>(rf_ch & 0x7Fu);

    ce_low();
    write_reg(kRegStatus, kStatusClearAll);
    write_cmd(kCmdFlushRx);

    // Fast path: when (rf_ch, addr) matches the just-completed TX, skip redundant
    // address/channel/RF register rewrites (~35 us faster TX->RX turnaround).
    if (!g_rf_cache_valid || g_rf_cached_ch != ch || !rf_addr_equals(g_rf_cached_addr, addr)) {
        write_cmd(kCmdFlushTx);
        write_buf(static_cast<uint8_t>(kCmdWriteReg | kRegTxAddr), addr, 5u);
        write_buf(static_cast<uint8_t>(kCmdWriteReg | kRegRxAddrP0), addr, 5u);
        write_reg(kRegEnAa, 0x01u);
        write_reg(kRegEnRxAddr, 0x01u);
        write_reg(kRegSetupAw, kSetupAw5B);
        write_reg(kRegSetupRetr, kSetupRetr500x10);
        write_reg(kRegRfCh, ch);
        write_reg(kRegRxPwP0, kPayloadLen);
        write_reg(kRegRfSetup, kRfSetup2Mbps);
        rf_cache_store(ch, addr);
    }

    write_reg(kRegConfig, kCfgRx);
    ce_high();
}

bool si24r1_poll_rx(uint8_t out_pkt[32]) {
    if (out_pkt == nullptr) {
        return false;
    }

    const uint8_t st = read_status();
    const bool rx_dr = ((st & kStatusRxDr) != 0u);
    const bool rx_fifo_nonempty = (((st >> 1) & 0x07u) != 0x07u);
    if (!rx_dr && !rx_fifo_nonempty) {
        return false;
    }

    read_buf(kCmdReadRxPl, out_pkt, kPayloadLen);
    write_cmd(kCmdFlushRx);
    write_reg(kRegStatus, kStatusClearAll);
    return true;
}

void si24r1_standby() {
    ce_low();
    write_cmd(kCmdFlushTx);
    write_cmd(kCmdFlushRx);
    write_reg(kRegStatus, kStatusClearAll);
}

} // namespace bsp
