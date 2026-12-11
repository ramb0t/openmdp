// SPDX-License-Identifier: MIT
#include "clock.hpp"
#include "regs.hpp"

namespace bsp {

namespace {
volatile uint32_t g_millis = 0;

void configure_pll_72mhz() {
    auto* rcc = stm32::RCC();

    // Ensure HSI is enabled and switch SYSCLK to HSI before modifying PLL
    stm32::reg_set(rcc->CR, 0x00000001u); // HSION
    while ((rcc->CR & 0x00000002u) == 0u) {} // HSIRDY

    stm32::reg_clear(rcc->CFGR, 0x00000003u); // SW = HSI
    while ((rcc->CFGR & 0x0000000Cu) != 0u) {} // SWS == HSI

    // Disable PLL before reconfiguring
    stm32::reg_clear(rcc->CR, stm32::kRccCrPllOn);
    while ((rcc->CR & stm32::kRccCrPllRdy) != 0u) {}

    // Clear clock interrupts
    rcc->CIR = 0x009F0000u;

    // Enable 8 MHz HSE crystal
    stm32::reg_set(rcc->CR, stm32::kRccCrHseOn);
    while ((rcc->CR & stm32::kRccCrHseRdy) == 0u) {}

    // Flash prefetch enable + 2 wait states for 72 MHz (compatible with GD32F303)
    auto* flash = stm32::FLASH();
    stm32::reg_modify(flash->ACR, 0x00000007u, 0x00000012u); // PRFTBE | LATENCY=2

    // Configure bus prescalers & PLL:
    // HPRE = /1 (0), PPRE2 = /1 (0), PPRE1 = /2 (0b100 << 8 = 0x400),
    // ADCPRE = /6 (0b10 << 14 = 0x8000 -> 12 MHz),
    // PLLSRC = HSE (1 << 16), PLLXTPRE = /1 (0), PLLMUL = x9 (0b0111 << 18 = 0x1C0000),
    // USBPRE = /1.5 (0 -> 48 MHz)
    stm32::reg_modify(rcc->CFGR, 0x007FFFF0u,
                      (0x4u << 8)   // PPRE1 = /2 (36 MHz; APB1 timers = 72 MHz)
                    | (0x2u << 14)  // ADCPRE = /6 (12 MHz)
                    | (0x1u << 16)  // PLLSRC = HSE
                    | (0x7u << 18)); // PLLMUL = x9 (72 MHz)

    // Enable PLL and wait for lock
    stm32::reg_set(rcc->CR, stm32::kRccCrPllOn);
    while ((rcc->CR & stm32::kRccCrPllRdy) == 0u) {}

    // Switch SYSCLK to PLL
    stm32::reg_modify(rcc->CFGR, 0x00000003u, 0x00000002u);
    while ((rcc->CFGR & 0x0000000Cu) != 0x00000008u) {}
}

void quiet_usb_preserve_swd() {
    auto* rcc = stm32::RCC();

    // Power down USB-FS peripheral cleanly so D-/D+ never fight SWD in M0
    stm32::reg_set(rcc->APB1ENR, stm32::kRccApb1UsbEn);
    stm32::USB()->CNTR = 0x0003u; // FRES | PDWN
    stm32::USB()->ISTR = 0u;
    stm32::reg_clear(rcc->APB1ENR, stm32::kRccApb1UsbEn);

    // Float PA10, PA11 (USB_DM), PA12 (USB_DP); NEVER touch PA13 (SWDIO) or PA14 (SWCLK)
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopaEn | stm32::kRccApb2AfioEn);
    stm32::gpio_config_pin(stm32::GPIOA(), 10u, stm32::kGpioInFloat);
    stm32::gpio_config_pin(stm32::GPIOA(), 11u, stm32::kGpioInFloat);
    stm32::gpio_config_pin(stm32::GPIOA(), 12u, stm32::kGpioInFloat);

    // Atomic AFIO->MAPR write (SWJ_CFG is write-only on STM32/GD32!):
    //   SWJ_CFG[26:24]  = 0b010 (JTAG-DP disabled, SW-DP ALWAYS enabled)
    //   TIM2_REMAP[9:8] = 0b10  (Partial Remap 2: CH3=PB10, CH4=PB11; NEVER 0b11!)
    //   SPI1_REMAP[0]   = 1     (Si24R1 on PB3/PB4/PB5 + PA15 CSN)
    stm32::AFIO()->MAPR = stm32::kAfioMaprVal;
}

void init_systick_1ms() {
    auto* stk = stm32::SYSTICK();
    stk->CTRL = 0u;
    stk->LOAD = (kSysClkHz / 1000u) - 1u; // 71999 -> 1.000 ms at 72 MHz HCLK
    stk->VAL  = 0u;
    stk->CTRL = 0x00000007u; // CLKSOURCE=HCLK | TICKINT | ENABLE
}

} // namespace

void system_init() {
    configure_pll_72mhz();
    quiet_usb_preserve_swd();
    init_systick_1ms();
}

uint32_t millis() {
    return g_millis;
}

void delay_ms(uint32_t ms) {
    const uint32_t start = g_millis;
    while ((g_millis - start) < ms) {
        __asm__ volatile("nop");
    }
}

} // namespace bsp

extern "C" __attribute__((used)) void SysTick_Handler() {
    bsp::g_millis = bsp::g_millis + 1u;
    bsp::input_tick_1ms();
}
