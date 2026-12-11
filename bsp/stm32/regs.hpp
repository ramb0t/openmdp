// SPDX-License-Identifier: MIT
#pragma once

// Clean-room STM32F103VCT6 register definitions derived from ARMv7-M Architecture
// Reference Manual and STM32F10xxx RM0008. MIT licensed.

#include <cstdint>

namespace stm32 {

// --- Cortex-M3 Core Peripherals ---

struct ScbRegs {
    volatile uint32_t CPUID;
    volatile uint32_t ICSR;
    volatile uint32_t VTOR;
    volatile uint32_t AIRCR;
    volatile uint32_t SCR;
    volatile uint32_t CCR;
    volatile uint32_t SHPR[3];
    volatile uint32_t SHCSR;
    volatile uint32_t CFSR;
    volatile uint32_t HFSR;
};

struct SysTickRegs {
    volatile uint32_t CTRL;
    volatile uint32_t LOAD;
    volatile uint32_t VAL;
    volatile uint32_t CALIB;
};

struct NvicRegs {
    volatile uint32_t ISER[8];
    uint32_t reserved0[24];
    volatile uint32_t ICER[8];
    uint32_t reserved1[24];
    volatile uint32_t ISPR[8];
    uint32_t reserved2[24];
    volatile uint32_t ICPR[8];
};

// --- Debug MCU (DBGMCU, RM0008 §31.16) ---

struct DbgmcuRegs {
    volatile uint32_t IDCODE;
    volatile uint32_t CR;
};

// --- Independent Watchdog (IWDG, RM0008 §19.4) ---

struct IwdgRegs {
    volatile uint32_t KR;
    volatile uint32_t PR;
    volatile uint32_t RLR;
    volatile uint32_t SR;
};

// --- RCC & Flash ---

struct RccRegs {
    volatile uint32_t CR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t APB2RSTR;
    volatile uint32_t APB1RSTR;
    volatile uint32_t AHBENR;
    volatile uint32_t APB2ENR;
    volatile uint32_t APB1ENR;
    volatile uint32_t BDCR;
    volatile uint32_t CSR;
};

struct FlashRegs {
    volatile uint32_t ACR;
    volatile uint32_t KEYR;
    volatile uint32_t OPTKEYR;
    volatile uint32_t SR;
    volatile uint32_t CR;
    volatile uint32_t AR;
};

// --- GPIO & AFIO ---

struct GpioRegs {
    volatile uint32_t CRL;
    volatile uint32_t CRH;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
    volatile uint32_t LCKR;
};

struct AfioRegs {
    volatile uint32_t EVCR;
    volatile uint32_t MAPR;
    volatile uint32_t EXTICR[4];
    uint32_t reserved;
    volatile uint32_t MAPR2;
};

// --- Timers (TIM2..TIM5) ---

struct TimRegs {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMCR;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CCMR1;
    volatile uint32_t CCMR2;
    volatile uint32_t CCER;
    volatile uint32_t CNT;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
    uint32_t reserved0;
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
    uint32_t reserved1;
    volatile uint32_t DCR;
    volatile uint32_t DMAR;
};

// --- DMA ---

struct DmaChannelRegs {
    volatile uint32_t CCR;
    volatile uint32_t CNDTR;
    volatile uint32_t CPAR;
    volatile uint32_t CMAR;
    uint32_t reserved;
};

struct DmaRegs {
    volatile uint32_t ISR;
    volatile uint32_t IFCR;
    DmaChannelRegs CH[5];
};

// --- FSMC Bank 1 ---

struct FsmcBank1Regs {
    volatile uint32_t BTCR[8]; // [0]=BCR1, [1]=BTR1, ...
};

struct FsmcBank1ERegs {
    volatile uint32_t BWTR[7]; // [0]=BWTR1, ...
};

// --- SPI (SPI1 / SPI2) ---

struct SpiRegs {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t CRCPR;
    volatile uint32_t RXCRCR;
    volatile uint32_t TXCRCR;
    volatile uint32_t I2SCFGR;
    volatile uint32_t I2SPR;
};

// --- USB-FS ---

struct UsbRegs {
    volatile uint32_t EPR[8];
    uint32_t reserved[8];
    volatile uint32_t CNTR;
    volatile uint32_t ISTR;
    volatile uint32_t FNR;
    volatile uint32_t DADDR;
    volatile uint32_t BTABLE;
};

// --- Base Addresses ---

inline constexpr uintptr_t kScbBase       = 0xE000ED00u;
inline constexpr uintptr_t kCoreDebugDhcsr = 0xE000EDF0u;
inline constexpr uintptr_t kSysTickBase   = 0xE000E010u;
inline constexpr uintptr_t kNvicBase      = 0xE000E100u;
inline constexpr uintptr_t kDbgmcuBase    = 0xE0042000u;

inline constexpr uintptr_t kTim2Base      = 0x40000000u;
inline constexpr uintptr_t kTim4Base      = 0x40000800u;
inline constexpr uintptr_t kIwdgBase      = 0x40003000u;
inline constexpr uintptr_t kSpi2Base      = 0x40003800u;
inline constexpr uintptr_t kUsbBase       = 0x40005C00u;
inline constexpr uintptr_t kUsbPmaBase    = 0x40006000u;

inline constexpr uintptr_t kAfioBase      = 0x40010000u;
inline constexpr uintptr_t kGpioABase     = 0x40010800u;
inline constexpr uintptr_t kGpioBBase     = 0x40010C00u;
inline constexpr uintptr_t kGpioCBase     = 0x40011000u;
inline constexpr uintptr_t kGpioDBase     = 0x40011400u;
inline constexpr uintptr_t kGpioEBase     = 0x40011800u;
inline constexpr uintptr_t kSpi1Base      = 0x40013000u;

inline constexpr uintptr_t kDma2Base      = 0x40020400u;
inline constexpr uintptr_t kRccBase       = 0x40021000u;
inline constexpr uintptr_t kFlashBase     = 0x40022000u;

inline constexpr uintptr_t kFsmcBank1Base  = 0xA0000000u;
inline constexpr uintptr_t kFsmcBank1EBase = 0xA0000104u;

inline constexpr uintptr_t kUidBase       = 0x1FFFF7E8u;

inline ScbRegs*       SCB()       { return reinterpret_cast<ScbRegs*>(kScbBase); }
inline SysTickRegs*   SYSTICK()   { return reinterpret_cast<SysTickRegs*>(kSysTickBase); }
inline NvicRegs*      NVIC()      { return reinterpret_cast<NvicRegs*>(kNvicBase); }
inline DbgmcuRegs*    DBGMCU()    { return reinterpret_cast<DbgmcuRegs*>(kDbgmcuBase); }
inline IwdgRegs*      IWDG()      { return reinterpret_cast<IwdgRegs*>(kIwdgBase); }
inline RccRegs*       RCC()       { return reinterpret_cast<RccRegs*>(kRccBase); }
inline FlashRegs*     FLASH()     { return reinterpret_cast<FlashRegs*>(kFlashBase); }
inline AfioRegs*      AFIO()      { return reinterpret_cast<AfioRegs*>(kAfioBase); }
inline GpioRegs*      GPIOA()     { return reinterpret_cast<GpioRegs*>(kGpioABase); }
inline GpioRegs*      GPIOB()     { return reinterpret_cast<GpioRegs*>(kGpioBBase); }
inline GpioRegs*      GPIOC()     { return reinterpret_cast<GpioRegs*>(kGpioCBase); }
inline GpioRegs*      GPIOD()     { return reinterpret_cast<GpioRegs*>(kGpioDBase); }
inline GpioRegs*      GPIOE()     { return reinterpret_cast<GpioRegs*>(kGpioEBase); }
inline TimRegs*       TIM2()      { return reinterpret_cast<TimRegs*>(kTim2Base); }
inline TimRegs*       TIM4()      { return reinterpret_cast<TimRegs*>(kTim4Base); }
inline SpiRegs*       SPI1()      { return reinterpret_cast<SpiRegs*>(kSpi1Base); }
inline SpiRegs*       SPI2()      { return reinterpret_cast<SpiRegs*>(kSpi2Base); }
inline DmaRegs*       DMA2()      { return reinterpret_cast<DmaRegs*>(kDma2Base); }
inline FsmcBank1Regs* FSMC_B1()   { return reinterpret_cast<FsmcBank1Regs*>(kFsmcBank1Base); }
inline FsmcBank1ERegs* FSMC_B1E() { return reinterpret_cast<FsmcBank1ERegs*>(kFsmcBank1EBase); }
inline UsbRegs*       USB()       { return reinterpret_cast<UsbRegs*>(kUsbBase); }

// --- DBGMCU & IWDG Bit / Key Definitions (RM0008 §19.4, §31.16.3) ---

inline constexpr uint32_t kDbgmcuCrIwdgStop = 1u << 8;  // Freeze IWDG when core halted via SWD

inline constexpr uint32_t kIwdgKeyUnlock    = 0x5555u;
inline constexpr uint32_t kIwdgKeyReload    = 0xAAAAu;
inline constexpr uint32_t kIwdgKeyStart     = 0xCCCCu;

inline constexpr uint32_t kIwdgSrPvu        = 1u << 0;
inline constexpr uint32_t kIwdgSrRvu        = 1u << 1;

// --- RCC Bit Definitions ---

inline constexpr uint32_t kRccCrHsiOn    = 1u << 0;
inline constexpr uint32_t kRccCrHsiRdy   = 1u << 1;
inline constexpr uint32_t kRccCrHseOn    = 1u << 16;
inline constexpr uint32_t kRccCrHseRdy   = 1u << 17;
inline constexpr uint32_t kRccCrPllOn    = 1u << 24;
inline constexpr uint32_t kRccCrPllRdy   = 1u << 25;

// --- Internal Flash (FPEC, RM0008 / PM0075) Bit Definitions ---

inline constexpr uint32_t kFlashKey1       = 0x45670123u;
inline constexpr uint32_t kFlashKey2       = 0xCDEF89ABu;

inline constexpr uint32_t kFlashSrBsy      = 1u << 0;
inline constexpr uint32_t kFlashSrPgErr    = 1u << 2;
inline constexpr uint32_t kFlashSrWrPrtErr = 1u << 4;
inline constexpr uint32_t kFlashSrEop      = 1u << 5;

inline constexpr uint32_t kFlashCrPg       = 1u << 0;
inline constexpr uint32_t kFlashCrPer      = 1u << 1;
inline constexpr uint32_t kFlashCrStrt     = 1u << 6;
inline constexpr uint32_t kFlashCrLock     = 1u << 7;

inline constexpr uint32_t kRccAhbDma2En  = 1u << 1;
inline constexpr uint32_t kRccAhbFsmcEn  = 1u << 8;

inline constexpr uint32_t kRccApb2AfioEn = 1u << 0;
inline constexpr uint32_t kRccApb2IopaEn = 1u << 2;
inline constexpr uint32_t kRccApb2IopbEn = 1u << 3;
inline constexpr uint32_t kRccApb2IopcEn = 1u << 4;
inline constexpr uint32_t kRccApb2IopdEn = 1u << 5;
inline constexpr uint32_t kRccApb2IopeEn = 1u << 6;
inline constexpr uint32_t kRccApb2Spi1En = 1u << 12;

inline constexpr uint32_t kRccApb1Tim2En = 1u << 0;
inline constexpr uint32_t kRccApb1Tim4En = 1u << 2;
inline constexpr uint32_t kRccApb1Spi2En = 1u << 14;
inline constexpr uint32_t kRccApb1UsbEn  = 1u << 23;

// Atomic AFIO->MAPR value used everywhere (SWJ_CFG is write-only on STM32/GD32!):
//   SWJ_CFG[26:24]  = 0b010 (JTAG-DP disabled, SW-DP ALWAYS enabled)
//   TIM2_REMAP[9:8] = 0b10  (Partial Remap 2: CH3=PB10, CH4=PB11; NEVER 0b11!)
//   SPI1_REMAP[0]   = 1     (PB3=SCK, PB4=MISO, PB5=MOSI, PA15=CSN GPIO)
inline constexpr uint32_t kAfioMaprVal = (2u << 24) | (2u << 8) | (1u << 0);

// --- SPI Bit Definitions ---

inline constexpr uint32_t kSpiCr1Cpha = 1u << 0;
inline constexpr uint32_t kSpiCr1Cpol = 1u << 1;
inline constexpr uint32_t kSpiCr1Mstr = 1u << 2;
inline constexpr uint32_t kSpiCr1Spe  = 1u << 6;
inline constexpr uint32_t kSpiCr1Ssi  = 1u << 8;
inline constexpr uint32_t kSpiCr1Ssm  = 1u << 9;

inline constexpr uint32_t kSpiSrRxne  = 1u << 0;
inline constexpr uint32_t kSpiSrTxe   = 1u << 1;
inline constexpr uint32_t kSpiSrBsy   = 1u << 7;

// --- GPIO CRL/CRH 4-bit Pin Mode Encodings (CNF[1:0] << 2 | MODE[1:0]) ---

inline constexpr uint32_t kGpioInAnalog  = 0x0u;
inline constexpr uint32_t kGpioInFloat   = 0x4u;
inline constexpr uint32_t kGpioInPuPd    = 0x8u;
inline constexpr uint32_t kGpioOutPp50   = 0x3u;
inline constexpr uint32_t kGpioAfPp50    = 0xBu;

inline void reg_set(volatile uint32_t& reg, uint32_t mask) {
    reg = reg | mask;
}

inline void reg_clear(volatile uint32_t& reg, uint32_t mask) {
    reg = reg & ~mask;
}

inline void reg_modify(volatile uint32_t& reg, uint32_t clear_mask, uint32_t set_mask) {
    reg = (reg & ~clear_mask) | set_mask;
}

inline void gpio_config_pin(GpioRegs* port, uint8_t pin, uint32_t cfg) {
    if (pin < 8u) {
        const uint32_t shift = static_cast<uint32_t>(pin) * 4u;
        reg_modify(port->CRL, 0xFu << shift, (cfg & 0xFu) << shift);
    } else {
        const uint32_t shift = static_cast<uint32_t>(pin - 8u) * 4u;
        reg_modify(port->CRH, 0xFu << shift, (cfg & 0xFu) << shift);
    }
}

inline void gpio_config_input_pu(GpioRegs* port, uint8_t pin) {
    gpio_config_pin(port, pin, kGpioInPuPd);
    port->BSRR = 1u << pin; // pull-up
}

inline void gpio_config_input_pd(GpioRegs* port, uint8_t pin) {
    gpio_config_pin(port, pin, kGpioInPuPd);
    port->BRR = 1u << pin; // pull-down
}

inline void disable_irq() { __asm__ volatile("cpsid i" ::: "memory"); }
inline void enable_irq()  { __asm__ volatile("cpsie i" ::: "memory"); }

inline uint32_t save_and_disable_irq() {
    uint32_t primask = 0u;
    __asm__ volatile("mrs %0, primask\ncpsid i" : "=r"(primask) :: "memory");
    return primask;
}

inline void restore_irq(uint32_t primask) {
    __asm__ volatile("msr primask, %0" :: "r"(primask) : "memory");
}
inline void dsb()         { __asm__ volatile("dsb" ::: "memory"); }
inline void isb()         { __asm__ volatile("isb" ::: "memory"); }
inline void wfi()         { __asm__ volatile("wfi" ::: "memory"); }

} // namespace stm32
