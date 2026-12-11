// SPDX-License-Identifier: MIT
#include "input_io.hpp"
#include "clock.hpp"
#include "regs.hpp"

namespace bsp {

namespace {

inline constexpr uint8_t kNumButtons       = 5u;
inline constexpr uint8_t kBtnPollPeriodMs  = 20u;
inline constexpr uint8_t kBtnLongScans     = 25u; // 25 * 20 ms = 500 ms
inline constexpr uint16_t kDefaultPwmFreq  = 4000u;

volatile bool     g_io_ready          = false;
bool              g_is_m01p           = false;

volatile uint8_t  g_pressed_mask      = 0u;
volatile uint8_t  g_long_pressed_mask = 0u;
volatile uint8_t  g_held_mask         = 0u;
volatile int8_t   g_enc_left_delta    = 0;
volatile int8_t   g_enc_right_delta   = 0;

uint8_t           g_btn_div           = 0u;
uint8_t           g_btn_hold_cnt[kNumButtons] = {};
uint8_t           g_btn_long_fired    = 0u;

uint16_t          g_enc_left_prev     = 0u;
uint16_t          g_enc_right_prev    = 0u;

uint8_t           g_red_pct           = 0u;
uint8_t           g_blue_pct          = 0u;
volatile uint16_t g_beep_rem_ms       = 0u;

void apply_led_ccr() {
    auto* tim4 = stm32::TIM4();
    const uint32_t period = tim4->ARR + 1u;
    tim4->CCR1 = (period * g_blue_pct) / 100u; // PB6 Blue (active-low via CC1P=1)
    tim4->CCR3 = (period * g_red_pct)  / 100u; // PB8 Red  (active-low via CC3P=1)
}

void init_tim4_leds_buzzer() {
    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB1ENR, stm32::kRccApb1Tim4En);
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopbEn);

    // PB6 = TIM4_CH1 (Blue LED), PB8 = TIM4_CH3 (Red LED), PB9 = TIM4_CH4 (Buzzer)
    stm32::gpio_config_pin(stm32::GPIOB(), 6u, stm32::kGpioAfPp50);
    stm32::gpio_config_pin(stm32::GPIOB(), 8u, stm32::kGpioAfPp50);
    stm32::gpio_config_pin(stm32::GPIOB(), 9u, stm32::kGpioAfPp50);

    auto* tim4 = stm32::TIM4();
    tim4->CR1   = 0u;
    tim4->DIER  = 0u;
    tim4->SR    = 0u;
    tim4->PSC   = 71u;                         // 72 MHz / 72 = 1 MHz tick
    tim4->ARR   = (1'000'000u / kDefaultPwmFreq) - 1u; // 249 -> 4 kHz
    tim4->CCR1  = 0u;
    tim4->CCR3  = 0u;
    tim4->CCR4  = 0u;
    // CH1: PWM1 (110) + preload
    tim4->CCMR1 = (6u << 4) | (1u << 3);
    // CH3 & CH4: PWM1 (110) + preload
    tim4->CCMR2 = (6u << 4) | (1u << 3) | (6u << 12) | (1u << 11);
    // Polarity: CH1 (Blue) & CH3 (Red) active-LOW (CCxP=1); CH4 (Buzzer) active-HIGH (CC4P=0)
    tim4->CCER  = (1u << 0) | (1u << 1)        // CC1E=1, CC1P=1
                | (1u << 8) | (1u << 9)        // CC3E=1, CC3P=1
                | (1u << 12);                  // CC4E=1, CC4P=0
    tim4->EGR   = 1u;                          // UG = 1
    tim4->CR1   = (1u << 7) | (1u << 0);       // ARPE = 1, CEN = 1
}

inline int8_t clamp_add_i8(int8_t cur, int8_t delta) {
    const int sum = static_cast<int>(cur) + static_cast<int>(delta);
    if (sum > 127)  return 127;
    if (sum < -127) return -127;
    return static_cast<int8_t>(sum);
}

// Kailh EN8080 simultaneous-vs-staggered edge decoder (polled at 500 Hz / 2 ms).
inline int8_t decode_en8080(uint16_t cur, uint16_t& prev, uint16_t mask_a, uint16_t mask_b) {
    const uint16_t rise = static_cast<uint16_t>(cur & ~prev);
    const uint16_t fall = static_cast<uint16_t>(prev & ~cur);
    prev = cur;

    int8_t delta = 0;
    if ((rise & mask_a) != 0u) {
        delta = static_cast<int8_t>(delta + (((rise & mask_b) != 0u) ? -1 : +1));
    }
    if ((fall & mask_a) != 0u) {
        delta = static_cast<int8_t>(delta + (((fall & mask_b) != 0u) ? +1 : -1));
    }
    return delta;
}

void poll_encoders_2ms() {
    const uint16_t idr = static_cast<uint16_t>(stm32::GPIOC()->IDR);
    // Left wheel: A = PC15 (bit 15), B = PC13 (bit 13)
    const int8_t dl = decode_en8080(static_cast<uint16_t>(idr & 0xA000u),
                                    g_enc_left_prev, 1u << 15, 1u << 13);
    if (dl != 0) {
        g_enc_left_delta = clamp_add_i8(g_enc_left_delta, dl);
    }
    // Right wheel: A = PC0 (bit 0), B = PC1 (bit 1)
    const int8_t dr = decode_en8080(static_cast<uint16_t>(idr & 0x0003u),
                                    g_enc_right_prev, 1u << 0, 1u << 1);
    if (dr != 0) {
        g_enc_right_delta = clamp_add_i8(g_enc_right_delta, dr);
    }
}

void poll_buttons_20ms() {
    // Button A..E -> PE6, PE5, PE4, PE3, PE2
    static constexpr uint8_t kBtnPin[kNumButtons] = {6u, 5u, 4u, 3u, 2u};
    const uint32_t idr = stm32::GPIOE()->IDR;
    uint8_t held = 0u;

    for (uint8_t i = 0u; i < kNumButtons; ++i) {
        const bool raw_high = ((idr & (1u << kBtnPin[i])) != 0u);
        // PE2 is active-high on M01P (PB10 == 1); all other keys (and PE2 on M01) are active-low
        const bool active = (i == 4u && g_is_m01p) ? raw_high : !raw_high;
        const uint8_t bit = static_cast<uint8_t>(1u << i);

        if (active) {
            held |= bit;
            if (g_btn_hold_cnt[i] < 255u) {
                ++g_btn_hold_cnt[i];
            }
            if (g_btn_hold_cnt[i] == kBtnLongScans && (g_btn_long_fired & bit) == 0u) {
                g_btn_long_fired |= bit;
                g_long_pressed_mask = static_cast<uint8_t>(g_long_pressed_mask | bit);
            }
        } else {
            if (g_btn_hold_cnt[i] > 0u && (g_btn_long_fired & bit) == 0u) {
                g_pressed_mask = static_cast<uint8_t>(g_pressed_mask | bit);
            }
            g_btn_hold_cnt[i] = 0u;
            g_btn_long_fired = static_cast<uint8_t>(g_btn_long_fired & ~bit);
        }
    }

    g_held_mask = held;
}

} // namespace

void input_io_init() {
    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopbEn | stm32::kRccApb2IopcEn | stm32::kRccApb2IopeEn);

    // Detect M01P battery variant strap on PB10 (IN_PD)
    stm32::gpio_config_input_pd(stm32::GPIOB(), 10u);
    for (int i = 0; i < 64; ++i) {
        __asm__ volatile("nop");
    }
    g_is_m01p = ((stm32::GPIOB()->IDR & (1u << 10)) != 0u);

    // Front-panel buttons PE2..PE6
    for (uint8_t pin = 3u; pin <= 6u; ++pin) {
        stm32::gpio_config_input_pu(stm32::GPIOE(), pin);
    }
    if (g_is_m01p) {
        stm32::gpio_config_input_pd(stm32::GPIOE(), 2u);
    } else {
        stm32::gpio_config_input_pu(stm32::GPIOE(), 2u);
    }

    // Kailh EN8080 thumbwheel encoders: PC0, PC1, PC13, PC15 (IN_PU)
    stm32::gpio_config_input_pu(stm32::GPIOC(), 0u);
    stm32::gpio_config_input_pu(stm32::GPIOC(), 1u);
    stm32::gpio_config_input_pu(stm32::GPIOC(), 13u);
    stm32::gpio_config_input_pu(stm32::GPIOC(), 15u);

    // Seed initial encoder states to prevent spurious boot edges
    const uint16_t idr = static_cast<uint16_t>(stm32::GPIOC()->IDR);
    g_enc_left_prev  = static_cast<uint16_t>(idr & 0xA000u);
    g_enc_right_prev = static_cast<uint16_t>(idr & 0x0003u);

    init_tim4_leds_buzzer();
    g_io_ready = true;
}

void input_tick_1ms() {
    if (!g_io_ready) {
        return;
    }

    // Service non-blocking buzzer countdown
    if (g_beep_rem_ms > 0u) {
        g_beep_rem_ms = static_cast<uint16_t>(g_beep_rem_ms - 1u);
        if (g_beep_rem_ms == 0u) {
            stm32::TIM4()->CCR4 = 0u;
        }
    }

    // Poll Kailh EN8080 encoders at 500 Hz (every 2 ms)
    if ((millis() & 1u) == 0u) {
        poll_encoders_2ms();
    }

    // Poll buttons at 50 Hz (every 20 ms)
    if (++g_btn_div >= kBtnPollPeriodMs) {
        g_btn_div = 0u;
        poll_buttons_20ms();
    }
}

RawInputState input_poll() {
    stm32::disable_irq();
    const RawInputState out{
        g_pressed_mask,
        g_long_pressed_mask,
        g_held_mask,
        g_enc_left_delta,
        g_enc_right_delta,
    };
    g_pressed_mask      = 0u;
    g_long_pressed_mask = 0u;
    g_enc_left_delta    = 0;
    g_enc_right_delta   = 0;
    stm32::enable_irq();
    return out;
}

void led_set(uint8_t red_pct, uint8_t blue_pct) {
    if (red_pct > 100u)  red_pct  = 100u;
    if (blue_pct > 100u) blue_pct = 100u;
    stm32::disable_irq();
    g_red_pct  = red_pct;
    g_blue_pct = blue_pct;
    apply_led_ccr();
    stm32::enable_irq();
}

void buzzer_beep(uint16_t freq_hz, uint16_t duration_ms) {
    if (duration_ms == 0u || freq_hz == 0u) {
        stm32::disable_irq();
        g_beep_rem_ms = 0u;
        stm32::TIM4()->CCR4 = 0u;
        stm32::enable_irq();
        return;
    }
    if (freq_hz < 200u)   freq_hz = 200u;
    if (freq_hz > 10000u) freq_hz = 10000u;

    const uint32_t arr = (1'000'000u / freq_hz) - 1u;
    stm32::disable_irq();
    auto* tim4 = stm32::TIM4();
    tim4->ARR  = arr;
    apply_led_ccr();
    tim4->CCR4 = (arr + 1u) / 4u; // 25% duty cycle on piezo
    g_beep_rem_ms = duration_ms;
    stm32::enable_irq();
}

uint32_t read_uid_hash() {
    const auto* uid_words = reinterpret_cast<const volatile uint32_t*>(stm32::kUidBase);
    if (uid_words[0] == 0u) {
        return 0u;
    }
    const auto* uid_bytes = reinterpret_cast<const volatile uint8_t*>(stm32::kUidBase);
    uint32_t h = 0u;
    for (int i = 0; i < 12; ++i) {
        h = h * 131u + uid_bytes[i];
    }
    return h;
}

} // namespace bsp
