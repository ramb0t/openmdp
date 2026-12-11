// SPDX-License-Identifier: MIT
// OpenMDP — SWD-safe STM32F103 Independent Watchdog (IWDG) bare-metal driver.

#pragma once

namespace bsp {

// Enable DBGMCU->CR.DBG_IWDG_STOP (so SWD halts never reset-loop) and start IWDG
// with ~2.0 s nominal timeout (LSI ~40 kHz, /32 prescaler, RLR=2499).
void iwdg_init();

// Reload the IWDG counter; call every main-loop iteration.
void iwdg_feed();

}  // namespace bsp
