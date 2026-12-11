// SPDX-License-Identifier: MIT
// Clean-room STM32F103VCT6 vector table and C++20 startup at 0x08008000.

#include <cstdint>

#include "clock.hpp"
#include "regs.hpp"

extern "C" {
extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

using InitFn = void (*)();
extern InitFn __preinit_array_start[];
extern InitFn __preinit_array_end[];
extern InitFn __init_array_start[];
extern InitFn __init_array_end[];

int main();
void Reset_Handler();
void Default_Handler();
void HardFault_Handler();
void MemManage_Handler();
void BusFault_Handler();
void UsageFault_Handler();
void SysTick_Handler();
void USB_LP_CAN1_RX0_IRQHandler();
}

extern "C" void __cxa_pure_virtual() {
    while (true) {
        __asm__ volatile("nop");
    }
}

extern "C" __attribute__((used)) void Default_Handler() {
    while (true) {
        __asm__ volatile("nop");
    }
}

// Fault handlers halt cleanly so an SWD debugger can inspect SCB->HFSR / CFSR.
extern "C" __attribute__((used)) void HardFault_Handler()  { while (true) { __asm__ volatile("nop"); } }
extern "C" __attribute__((used)) void MemManage_Handler()  { while (true) { __asm__ volatile("nop"); } }
extern "C" __attribute__((used)) void BusFault_Handler()   { while (true) { __asm__ volatile("nop"); } }
extern "C" __attribute__((used)) void UsageFault_Handler() { while (true) { __asm__ volatile("nop"); } }

extern "C" __attribute__((used)) void Reset_Handler() {
    stm32::disable_irq();

    // Relocate vector table to application base 0x08008000
    stm32::SCB()->VTOR = 0x08008000u;
    stm32::dsb();
    stm32::isb();

    // Clear all interrupts & pending flags left behind by V3.64D bootloader
    stm32::SYSTICK()->CTRL = 0u;
    stm32::SYSTICK()->VAL  = 0u;
    for (int i = 0; i < 3; ++i) {
        stm32::NVIC()->ICER[i] = 0xFFFFFFFFu;
        stm32::NVIC()->ICPR[i] = 0xFFFFFFFFu;
    }

    // Copy .data from flash to SRAM
    uint32_t* src = &_sidata;
    uint32_t* dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    // Zero .bss
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0u;
    }

    // Configure 72 MHz clocks, safe SWJ_NOJTAG + TIM2_REMAP=0b10, and USB quiet state
    bsp::system_init();

    // Run static constructors (C++20)
    for (InitFn* fn = __preinit_array_start; fn < __preinit_array_end; ++fn) {
        (*fn)();
    }
    for (InitFn* fn = __init_array_start; fn < __init_array_end; ++fn) {
        (*fn)();
    }

    stm32::enable_irq();
    (void)main();

    while (true) {
        stm32::wfi();
    }
}

using VectorEntry = void (*)();

// STM32F103HD vector table: 16 core entries + 60 peripheral IRQs
extern "C" __attribute__((section(".isr_vector"), used))
const VectorEntry g_isr_vector[76] = {
    reinterpret_cast<VectorEntry>(&_estack), // 0: Initial MSP (0x2000C000 < 0x20010000)
    Reset_Handler,                           // 1: Reset
    Default_Handler,                         // 2: NMI
    HardFault_Handler,                       // 3: HardFault
    MemManage_Handler,                       // 4: MemManage
    BusFault_Handler,                        // 5: BusFault
    UsageFault_Handler,                      // 6: UsageFault
    nullptr, nullptr, nullptr, nullptr,      // 7-10: Reserved
    Default_Handler,                         // 11: SVCall
    Default_Handler,                         // 12: DebugMonitor
    nullptr,                                 // 13: Reserved
    Default_Handler,                         // 14: PendSV
    SysTick_Handler,                         // 15: SysTick (1 ms)
    // External IRQs 0..59 (IRQ 20 = USB_LP_CAN1_RX0_IRQHandler at vector index 36)
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 0..3
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 4..7
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 8..11
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 12..15
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 16..19
    USB_LP_CAN1_RX0_IRQHandler,                                         // 20: USB_LP
    Default_Handler, Default_Handler, Default_Handler,                  // 21..23
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 24..27
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 28..31
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 32..35
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 36..39
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 40..43
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 44..47
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 48..51
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 52..55
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, // 56..59
};
