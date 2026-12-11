// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace bsp {

inline constexpr uint32_t kSysClkHz = 72'000'000u;

// Configures 8 MHz HSE x9 = 72 MHz SYSCLK, Flash 2 WS, APB1/2=36 MHz, APB2/1=72 MHz,
// disables USB & floats PA10-PA12 (leaving PA13/PA14 SWD untouched), atomically sets
// AFIO->MAPR (SWJ_CFG=0b010, TIM2_REMAP=0b10), and starts 1 ms SysTick.
void system_init();

uint32_t millis();
void delay_ms(uint32_t ms);

// Called every 1 ms from SysTick_Handler to service encoders, buttons, and buzzer.
void input_tick_1ms();

} // namespace bsp
