// SPDX-License-Identifier: MIT
#include "lcd_ili9341.hpp"
#include "clock.hpp"
#include "regs.hpp"

namespace bsp {

namespace {

// FSMC Bank 1 NORSRAM1, RS on FSMC_A18 (HADDR[19]):
//   0x6007FFFE -> A18 = 0 (command register)
//   0x60080000 -> A18 = 1 (data / GRAM)
inline constexpr uintptr_t kLcdRegAddr = 0x6007FFFEu;
inline constexpr uintptr_t kLcdRamAddr = 0x60080000u;

inline void lcd_cmd(uint16_t cmd) {
    *reinterpret_cast<volatile uint16_t*>(kLcdRegAddr) = cmd;
}

inline void lcd_data(uint16_t data) {
    *reinterpret_cast<volatile uint16_t*>(kLcdRamAddr) = data;
}

inline void lcd_write_seq(uint8_t cmd, const uint8_t* params, uint8_t len) {
    lcd_cmd(cmd);
    for (uint8_t i = 0; i < len; ++i) {
        lcd_data(params[i]);
    }
}

void init_backlight_tim2() {
    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB1ENR, stm32::kRccApb1Tim2En);
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopbEn | stm32::kRccApb2AfioEn);

    // Ensure atomic AFIO->MAPR keeps SWJ_CFG=0b010, TIM2_REMAP=0b10, SPI1_REMAP=1
    stm32::AFIO()->MAPR = stm32::kAfioMaprVal;

    // PB11 = TIM2_CH4 (AF_PP 50 MHz)
    stm32::gpio_config_pin(stm32::GPIOB(), 11u, stm32::kGpioAfPp50);

    auto* tim2 = stm32::TIM2();
    tim2->CR1   = 0u;
    tim2->DIER  = 0u;          // No TIM2 IRQ (bootloader/stock IRQ hygiene)
    tim2->SR    = 0u;
    tim2->PSC   = 71u;         // 72 MHz / 72 = 1 MHz timer tick
    tim2->ARR   = 999u;        // 1 kHz PWM (1000 counts)
    tim2->CCR4  = 0u;          // Start OFF until panel init completes
    tim2->CCMR2 = (6u << 12)   // OC4M = 110 (PWM mode 1)
                | (1u << 11);  // OC4PE = 1 (preload enable)
    tim2->CCER  = (1u << 12);  // CC4E = 1, CC4P = 0 (active-high)
    tim2->EGR   = 1u;          // UG = 1 (latch PSC/ARR/CCR4)
    tim2->CR1   = (1u << 7)    // ARPE = 1
                | (1u << 0);   // CEN = 1
}

void init_fsmc_and_gpios() {
    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->AHBENR, stm32::kRccAhbFsmcEn | stm32::kRccAhbDma2En);
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopbEn | stm32::kRccApb2IopdEn | stm32::kRccApb2IopeEn);

    // PB1 = LCD nRST (Out_PP 50 MHz)
    stm32::gpio_config_pin(stm32::GPIOB(), 1u, stm32::kGpioOutPp50);

    // GPIOD FSMC pins: PD0, PD1, PD4(NOE), PD5(NWE), PD7(NE1), PD8, PD9, PD10,
    //                  PD13(A18), PD14, PD15.
    // SAFETY: Strictly leave PD11 (PCB v1.21 peripheral power switch) UNTOUCHED!
    constexpr uint8_t kPortDFsmcPins[] = {0, 1, 4, 5, 7, 8, 9, 10, 13, 14, 15};
    for (uint8_t pin : kPortDFsmcPins) {
        stm32::gpio_config_pin(stm32::GPIOD(), pin, stm32::kGpioAfPp50);
    }

    // GPIOE FSMC pins: PE7..PE15 (D4..D12)
    for (uint8_t pin = 7u; pin <= 15u; ++pin) {
        stm32::gpio_config_pin(stm32::GPIOE(), pin, stm32::kGpioAfPp50);
    }

    // Verified FSMC Bank 1 NORSRAM1 timing & control registers (from live SWD + V3.64D BL)
    auto* b1  = stm32::FSMC_B1();
    auto* b1e = stm32::FSMC_B1E();
    b1->BTCR[0] = 0x00005010u; // Configure with MBKEN=0 first: 16-bit, WREN=1, EXTMOD=1
    b1->BTCR[1] = 0x00000F01u; // BTR1  (Read):  ADDSET=1, DATAST=15, Mode A
    b1e->BWTR[0] = 0x00000300u; // BWTR1 (Write): ADDSET=0, DATAST=3,  Mode A
    b1->BTCR[0] = 0x00005011u; // BCR1  enable:  MBKEN=1
}

void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    // With MADCTL = 0xA8 (MY=1, MX=0, MV=1, BGR=1):
    //   0x2A (CASET) = X (0..319, fast/inner row-major counter)
    //   0x2B (PASET) = Y (0..239, slow/outer row counter)
    lcd_cmd(0x2Au);
    lcd_data(x0 >> 8);
    lcd_data(x0 & 0xFFu);
    lcd_data(x1 >> 8);
    lcd_data(x1 & 0xFFu);

    lcd_cmd(0x2Bu);
    lcd_data(y0 >> 8);
    lcd_data(y0 & 0xFFu);
    lcd_data(y1 >> 8);
    lcd_data(y1 & 0xFFu);
}

void dma2_wait_idle() {
    auto* ch1 = &stm32::DMA2()->CH[0];
    if ((ch1->CCR & 1u) != 0u) {
        while (ch1->CNDTR != 0u) {
            __asm__ volatile("nop");
        }
        stm32::reg_clear(ch1->CCR, 1u);
        stm32::DMA2()->IFCR = 0x0Fu;
    }
}

void lcd_fill_solid(uint16_t color) {
    lcd_set_window(0u, 0u, kLcdWidth - 1u, kLcdHeight - 1u);
    lcd_cmd(0x2Cu);

    // 320 * 240 = 76800 pixels > 65535 max DMA CNDTR, so send in two 38400-pixel bursts
    volatile uint16_t c = color;
    auto* ch1 = &stm32::DMA2()->CH[0];
    for (int half = 0; half < 2; ++half) {
        dma2_wait_idle();
        stm32::DMA2()->IFCR = 0x0Fu;
        ch1->CCR   = 0x00006510u; // MEM2MEM, PL=High, 16b/16b, MINC=0, PINC=0, DIR=M->P
        ch1->CPAR  = static_cast<uint32_t>(kLcdRamAddr);
        ch1->CMAR  = reinterpret_cast<uint32_t>(&c);
        ch1->CNDTR = 38400u;
        ch1->CCR   = 0x00006511u; // EN = 1
        dma2_wait_idle();
    }
}

} // namespace

void lcd_init() {
    // Keep backlight off during panel reset/init
    init_backlight_tim2();
    init_fsmc_and_gpios();

    // Hardware reset pulse on PB1: LOW 10 ms -> HIGH 10 ms -> wait 50 ms
    stm32::GPIOB()->BRR = (1u << 1);
    delay_ms(10u);
    stm32::GPIOB()->BSRR = (1u << 1);
    delay_ms(10u);
    delay_ms(50u);

    // Exact 27-step ILI9341 initialization sequence from docs/hardware-and-protocol.md §5.4
    static constexpr uint8_t p_cf[] = {0x00, 0xC1, 0x30};
    static constexpr uint8_t p_ed[] = {0x64, 0x03, 0x12, 0x81};
    static constexpr uint8_t p_e8[] = {0x85, 0x10, 0x7A};
    static constexpr uint8_t p_cb[] = {0x39, 0x2C, 0x00, 0x34, 0x02};
    static constexpr uint8_t p_f7[] = {0x20};
    static constexpr uint8_t p_ea[] = {0x00, 0x00};
    static constexpr uint8_t p_c0[] = {0x1B};
    static constexpr uint8_t p_c1[] = {0x01};
    static constexpr uint8_t p_c5[] = {0x30, 0x30};
    static constexpr uint8_t p_c7[] = {0xB7};
    static constexpr uint8_t p_36_init[] = {0x48};
    static constexpr uint8_t p_3a[] = {0x55};
    static constexpr uint8_t p_b1[] = {0x00, 0x1A};
    static constexpr uint8_t p_b6[] = {0x0A, 0xA2};
    static constexpr uint8_t p_f2[] = {0x00};
    static constexpr uint8_t p_26[] = {0x01};
    static constexpr uint8_t p_e0[] = {
        0x0F, 0x2A, 0x28, 0x08, 0x0E, 0x08, 0x54, 0xA9,
        0x43, 0x0A, 0x0F, 0x00, 0x00, 0x00, 0x00
    };
    static constexpr uint8_t p_e1[] = {
        0x00, 0x15, 0x17, 0x07, 0x11, 0x06, 0x2B, 0x56,
        0x3C, 0x05, 0x10, 0x0F, 0x3F, 0x3F, 0x0F
    };
    static constexpr uint8_t p_2b_init[] = {0x00, 0x00, 0x01, 0x3F};
    static constexpr uint8_t p_2a_init[] = {0x00, 0x00, 0x00, 0xEF};
    // Final MADCTL = 0xA8 (MY=1, MX=0, MV=1, BGR=1):
    // Identical upright 320x240 landscape orientation to stock bootloader's 0x88,
    // with MV=1 enabled so 0x2A=X (0..319), 0x2B=Y (0..239), and row-major
    // horizontal strips stream directly via zero-copy DMA2 Ch1.
    static constexpr uint8_t p_36_final[] = {0xA8};
    static constexpr uint8_t p_2a_land[]  = {0x00, 0x00, 0x01, 0x3F};
    static constexpr uint8_t p_2b_land[]  = {0x00, 0x00, 0x00, 0xEF};

    lcd_write_seq(0xCFu, p_cf, sizeof(p_cf));
    lcd_write_seq(0xEDu, p_ed, sizeof(p_ed));
    lcd_write_seq(0xE8u, p_e8, sizeof(p_e8));
    lcd_write_seq(0xCBu, p_cb, sizeof(p_cb));
    lcd_write_seq(0xF7u, p_f7, sizeof(p_f7));
    lcd_write_seq(0xEAu, p_ea, sizeof(p_ea));
    lcd_write_seq(0xC0u, p_c0, sizeof(p_c0));
    lcd_write_seq(0xC1u, p_c1, sizeof(p_c1));
    lcd_write_seq(0xC5u, p_c5, sizeof(p_c5));
    lcd_write_seq(0xC7u, p_c7, sizeof(p_c7));
    lcd_write_seq(0x36u, p_36_init, sizeof(p_36_init));
    lcd_write_seq(0x3Au, p_3a, sizeof(p_3a));
    lcd_write_seq(0xB1u, p_b1, sizeof(p_b1));
    lcd_write_seq(0xB6u, p_b6, sizeof(p_b6));
    lcd_write_seq(0xF2u, p_f2, sizeof(p_f2));
    lcd_write_seq(0x26u, p_26, sizeof(p_26));
    lcd_write_seq(0xE0u, p_e0, sizeof(p_e0));
    lcd_write_seq(0xE1u, p_e1, sizeof(p_e1));
    lcd_write_seq(0x2Bu, p_2b_init, sizeof(p_2b_init));
    lcd_write_seq(0x2Au, p_2a_init, sizeof(p_2a_init));

    lcd_cmd(0x11u); // Sleep Out (SLPOUT)
    lcd_write_seq(0x36u, p_36_final, sizeof(p_36_final));
    lcd_write_seq(0x2Au, p_2a_land, sizeof(p_2a_land));
    lcd_write_seq(0x2Bu, p_2b_land, sizeof(p_2b_land));
    delay_ms(120u); // Post-SLPOUT settle time

    lcd_cmd(0x29u); // Display On (DISPON)
    lcd_fill_solid(0x0000u);
    lcd_set_backlight(80u);
}

void lcd_blit_strip(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t* rgb565) {
    if (w == 0u || h == 0u || rgb565 == nullptr) {
        return;
    }
    if (x >= kLcdWidth || y >= kLcdHeight) {
        return;
    }
    const uint32_t count = static_cast<uint32_t>(w) * static_cast<uint32_t>(h);
    if (count > 65535u) {
        return;
    }

    dma2_wait_idle();
    lcd_set_window(x, y, static_cast<uint16_t>(x + w - 1u), static_cast<uint16_t>(y + h - 1u));
    lcd_cmd(0x2Cu);

    auto* ch1 = &stm32::DMA2()->CH[0];
    stm32::DMA2()->IFCR = 0x0Fu;
    ch1->CCR   = 0x00006590u; // MEM2MEM, PL=High, 16b/16b, MINC=1, PINC=0, DIR=M->P
    ch1->CPAR  = static_cast<uint32_t>(kLcdRamAddr);
    ch1->CMAR  = reinterpret_cast<uint32_t>(rgb565);
    ch1->CNDTR = count;
    ch1->CCR   = 0x00006591u; // EN = 1

    // Wait synchronously so caller may immediately reuse the single 10 KiB strip buffer
    dma2_wait_idle();
}

void lcd_set_backlight(uint8_t percent) {
    if (percent > 100u) {
        percent = 100u;
    }
    // ARR = 999 -> CCR4 = 0..1000 (1000 >= ARR+1 gives steady 100% ON)
    stm32::TIM2()->CCR4 = static_cast<uint32_t>(percent) * 10u;
}

} // namespace bsp
