// SPDX-License-Identifier: MIT
// OpenMDP — SWD-safe STM32F103 Independent Watchdog (IWDG) bare-metal driver.

#include "iwdg.hpp"

#include <cstdint>

#include "regs.hpp"

namespace bsp {

namespace {

// LSI nominal = 40 kHz (RM0008 range 30..60 kHz).
// Prescaler PR=3 (/32) -> 1.25 kHz nominal tick (0.8 ms/tick).
// Reload RLR=2499 (2500 ticks) -> ~2.0 s nominal (~1.33 s @ 60 kHz, ~2.67 s @ 30 kHz).
inline constexpr uint32_t kIwdgPrescalerDiv32 = 3u;
inline constexpr uint32_t kIwdgReload2s       = 2499u;
inline constexpr uint32_t kIwdgSrMaxSpin      = 100000u;

}  // namespace

void iwdg_init() {
    // Freeze IWDG whenever the Cortex-M3 core is halted via ST-Link SWD so debugging
    // never triggers reset loops. Does NOT touch AFIO->MAPR, PA13/PA14, or GPIOD.
    stm32::reg_set(stm32::DBGMCU()->CR, stm32::kDbgmcuCrIwdgStop);
    stm32::dsb();

    stm32::IwdgRegs* const iwdg = stm32::IWDG();
    iwdg->KR = stm32::kIwdgKeyUnlock;

    for (uint32_t i = 0u; i < kIwdgSrMaxSpin && (iwdg->SR & stm32::kIwdgSrPvu) != 0u; ++i) {
    }
    iwdg->PR = kIwdgPrescalerDiv32;

    for (uint32_t i = 0u; i < kIwdgSrMaxSpin && (iwdg->SR & stm32::kIwdgSrRvu) != 0u; ++i) {
    }
    iwdg->RLR = kIwdgReload2s;

    iwdg->KR = stm32::kIwdgKeyReload;
    iwdg->KR = stm32::kIwdgKeyStart;
}

void iwdg_feed() {
    stm32::IWDG()->KR = stm32::kIwdgKeyReload;
}

}  // namespace bsp
