// SPDX-License-Identifier: MIT
// OpenMDP — STM32F103VCT6 Milestone 3 Platform, Radio, USB-CDC, Flash Config & SWD Diagnostics Entry Point.

#include <cstddef>
#include <cstdint>

#include "app/app.hpp"
#include "hal/config_hal.hpp"
#include "hal/flash_log_hal.hpp"
#include "hal/platform.hpp"
#include "hal/radio_hal.hpp"
#include "hal/usb_hal.hpp"
#include "proto/proto_engine.hpp"
#include "radio/slot_manager.hpp"

#include "clock.hpp"
#include "input_io.hpp"
#include "internal_flash.hpp"
#include "iwdg.hpp"
#include "lcd_ili9341.hpp"
#include "regs.hpp"
#include "si24r1.hpp"
#include "spi_flash.hpp"
#include "usb_cdc.hpp"
#include "w25q64_write.hpp"

namespace {

inline constexpr uintptr_t kStockSettingsFlashAddr = 0x0803C000u;
inline constexpr uint32_t  kDiagMagic              = 0x4D314447u; // "M1DG"

uint32_t g_cached_uid_hash = 0u;

// --- hal::Platform callbacks ---

void stm32_blit_strip(void*, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      const uint16_t* rgb565) {
    bsp::lcd_blit_strip(x, y, w, h, rgb565);
}

void stm32_set_backlight(void*, uint8_t percent) {
    bsp::lcd_set_backlight(percent);
}

hal::InputEvents stm32_poll_input(void*) {
    const bsp::RawInputState raw = bsp::input_poll();
    hal::InputEvents ev{};
    ev.pressed_mask      = raw.pressed_mask;
    ev.long_pressed_mask = raw.long_pressed_mask;
    ev.held_mask         = raw.held_mask;
    ev.enc_left_delta    = raw.enc_left_delta;
    ev.enc_right_delta   = raw.enc_right_delta;
    return ev;
}

uint32_t stm32_millis(void*) {
    return bsp::millis();
}

void stm32_set_led(void*, uint8_t red_pct, uint8_t blue_pct) {
    bsp::led_set(red_pct, blue_pct);
}

void stm32_beep(void*, uint16_t freq_hz, uint16_t duration_ms) {
    bsp::buzzer_beep(freq_hz, duration_ms);
}

uint32_t stm32_uid_hash(void*) {
    return g_cached_uid_hash;
}

const char* stm32_platform_name(void*) {
    return "STM32F103";
}

constexpr hal::PlatformOps kStm32PlatformOps{
    .blit_strip    = stm32_blit_strip,
    .set_backlight = stm32_set_backlight,
    .poll_input    = stm32_poll_input,
    .millis        = stm32_millis,
    .set_led       = stm32_set_led,
    .beep          = stm32_beep,
    .uid_hash      = stm32_uid_hash,
    .platform_name = stm32_platform_name,
};

// --- hal::RadioDriver callbacks (Si24R1 on remapped SPI1) ---

bool stm32_rf_probe(void*) {
    return bsp::si24r1_probe();
}

bool stm32_rf_tx_packet(void*, uint8_t rf_ch, const uint8_t addr[hal::kRadioAddrLen],
                        const uint8_t pkt[hal::kRadioPacketLen]) {
    return bsp::si24r1_tx_packet(rf_ch, addr, pkt);
}

void stm32_rf_start_rx(void*, uint8_t rf_ch, const uint8_t addr[hal::kRadioAddrLen]) {
    bsp::si24r1_start_rx(rf_ch, addr);
}

bool stm32_rf_poll_rx(void*, uint8_t out_pkt[hal::kRadioPacketLen]) {
    return bsp::si24r1_poll_rx(out_pkt);
}

void stm32_rf_standby(void*) {
    bsp::si24r1_standby();
}

constexpr hal::RadioOps kStm32RadioOps{
    .probe     = stm32_rf_probe,
    .tx_packet = stm32_rf_tx_packet,
    .start_rx  = stm32_rf_start_rx,
    .poll_rx   = stm32_rf_poll_rx,
    .standby   = stm32_rf_standby,
};

// --- hal::PairingSource callbacks (strictly read-only: 0x0803C000 + W25Q64 SPI2) ---

bool stm32_read_stock_settings(void*, uint8_t out_96b[hal::kStockSettingsLen]) {
    if (out_96b == nullptr) {
        return false;
    }
    const auto* src = reinterpret_cast<const volatile uint8_t*>(kStockSettingsFlashAddr);
    for (size_t i = 0u; i < hal::kStockSettingsLen; ++i) {
        out_96b[i] = src[i];
    }
    return true;
}

bool stm32_read_spi_flash(void*, uint32_t offset, uint8_t* buf, size_t len) {
    return bsp::spi_flash_read(offset, buf, len);
}

uint32_t stm32_spi_flash_id(void*) {
    return bsp::spi_flash_read_id();
}

constexpr hal::PairingOps kStm32PairingOps{
    .read_stock_settings = stm32_read_stock_settings,
    .read_spi_flash      = stm32_read_spi_flash,
    .spi_flash_id        = stm32_spi_flash_id,
};

// --- hal::UsbSerial callbacks (SWD-safe bare-metal USB-FS CDC-ACM) ---

bool stm32_usb_is_connected(void*) {
    return bsp::usb_cdc_is_connected();
}

bool stm32_usb_read_byte(void*, uint8_t& out) {
    return bsp::usb_cdc_read_byte(out);
}

size_t stm32_usb_write(void*, const uint8_t* data, size_t len) {
    return bsp::usb_cdc_write(data, len);
}

void stm32_usb_flush(void*) {
    bsp::usb_cdc_flush();
}

constexpr hal::UsbSerialOps kStm32UsbOps{
    .is_connected = stm32_usb_is_connected,
    .read_byte    = stm32_usb_read_byte,
    .write        = stm32_usb_write,
    .flush        = stm32_usb_flush,
};

// --- hal::ConfigStore callbacks (strictly bounded 0x0803C800..0x0803D7FF) ---

static_assert(bsp::kInternalFlashPageSize == hal::kConfigPageSize);
static_assert(bsp::kInternalFlashPageCount == hal::kConfigPageCount);

bool stm32_cfg_read_page(void*, uint8_t page_idx, uint8_t* dst, size_t len) {
    return bsp::internal_flash_read_page(page_idx, dst, len);
}

bool stm32_cfg_erase_page(void*, uint8_t page_idx) {
    return bsp::internal_flash_erase_page(page_idx);
}

bool stm32_cfg_write_halfwords(void*, uint8_t page_idx, uint16_t offset,
                               const uint16_t* data, size_t count) {
    return bsp::internal_flash_write_halfwords(page_idx, offset, data, count);
}

constexpr hal::ConfigStoreOps kStm32ConfigOps{
    .read_page       = stm32_cfg_read_page,
    .erase_page      = stm32_cfg_erase_page,
    .write_halfwords = stm32_cfg_write_halfwords,
};

// --- hal::SpiFlashLog callbacks (non-blocking W25Q64, hard-bounded [0x700000, 0x800000)) ---

uint32_t stm32_flog_read_id(void*) {
    return bsp::spi_flash_read_id();
}

bool stm32_flog_is_busy(void*) {
    return bsp::w25q64_is_busy();
}

bool stm32_flog_read(void*, uint32_t offset, uint8_t* dst, size_t len) {
    return bsp::w25q64_log_read(offset, dst, len);
}

bool stm32_flog_erase_sector_start(void*, uint32_t offset) {
    return bsp::w25q64_erase_sector_start(offset);
}

bool stm32_flog_program_page_start(void*, uint32_t offset, const uint8_t* data, size_t len) {
    return bsp::w25q64_program_page_start(offset, data, len);
}

constexpr hal::SpiFlashLogOps kStm32FlashLogOps{
    .read_id            = stm32_flog_read_id,
    .is_busy            = stm32_flog_is_busy,
    .read               = stm32_flog_read,
    .erase_sector_start = stm32_flog_erase_sector_start,
    .program_page_start = stm32_flog_program_page_start,
};

} // namespace

// SWD-inspectable live diagnostic block in .bss (exact symbol in openmdp.map).
// Offsets +0x00..+0x47 match M1 layout; +0x48..+0x53 append M2 USB-CDC diagnostics.
struct M1Diag {
    uint32_t magic;
    uint32_t w25q_id;
    uint8_t  rf_ok;
    uint8_t  rx_addr_found;
    uint8_t  paired_mask;
    uint8_t  online_mask;
    uint32_t rx_count[radio::kNumSlots];
    uint16_t out_mv[radio::kNumSlots];
    uint16_t out_ma[radio::kNumSlots];
    uint8_t  type[radio::kNumSlots];
    uint8_t  reserved[2];
    uint32_t tick_ms;
    uint8_t  usb_mode;      // 0=disabled_swd, 1=waiting_enum, 2=configured, 3=timed_out_swd
    uint8_t  usb_pad[3];
    uint32_t usb_rx_lines;
    uint32_t usb_tx_bytes;
};

extern "C" {
__attribute__((used)) volatile M1Diag g_m1_diag{};
}

namespace {

void update_m1_diag() {
    const auto& mgr   = app::app_slot_manager();
    const auto& proto = app::app_proto_engine();
    g_m1_diag.magic         = kDiagMagic;
    g_m1_diag.w25q_id       = mgr.spi_flash_id();
    g_m1_diag.rf_ok         = mgr.rf_ok() ? 1u : 0u;
    g_m1_diag.rx_addr_found = mgr.rx_addr_found() ? 1u : 0u;
    g_m1_diag.paired_mask   = mgr.paired_mask();
    g_m1_diag.online_mask   = mgr.online_mask();
    for (uint8_t i = 0u; i < radio::kNumSlots; ++i) {
        const auto& s       = mgr.slot(i);
        g_m1_diag.rx_count[i] = s.rx_count;
        g_m1_diag.out_mv[i]   = s.out_mv;
        g_m1_diag.out_ma[i]   = s.out_ma;
        g_m1_diag.type[i]     = static_cast<uint8_t>(s.type);
    }
    g_m1_diag.tick_ms      = bsp::millis();
    g_m1_diag.usb_mode     = static_cast<uint8_t>(bsp::usb_cdc_mode());
    g_m1_diag.usb_rx_lines = proto.rx_line_count();
    g_m1_diag.usb_tx_bytes = bsp::usb_cdc_tx_bytes();
}

} // namespace

int main() {
    g_cached_uid_hash = bsp::read_uid_hash();
    bsp::input_io_init();
    bsp::lcd_init();
    bsp::spi_flash_init();
    bsp::si24r1_init();
    bsp::usb_cdc_init(g_cached_uid_hash);

    hal::Platform      platform{&kStm32PlatformOps, nullptr};
    hal::RadioDriver   radio_drv{&kStm32RadioOps, nullptr};
    hal::PairingSource pairing_src{&kStm32PairingOps, nullptr};
    hal::UsbSerial     usb_serial{&kStm32UsbOps, nullptr};
    hal::ConfigStore   config_store{&kStm32ConfigOps, nullptr};
    hal::SpiFlashLog   flash_log{&kStm32FlashLogOps, nullptr};

    app::app_init(platform, radio_drv, pairing_src, usb_serial, config_store, flash_log);
    update_m1_diag();

    // Start SWD-safe independent hardware watchdog (~2 s) after one-time peripheral init.
    bsp::iwdg_init();

    while (true) {
        bsp::usb_cdc_tick();
        app::app_tick(platform);
        update_m1_diag();
        bsp::iwdg_feed();
        stm32::wfi(); // Wake on 1 ms SysTick or USB IRQ; keeps radio polling ~1 kHz & SWD responsive
    }
}
