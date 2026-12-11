#pragma once

// SPDX-License-Identifier: MIT
// Clean-room SWD-safe STM32F103 USB-FS CDC-ACM serial driver.
//
// SWD safety guarantees:
// - Skips USB completely if CoreDebug->DHCSR.C_DEBUGEN == 1 OR Button D (PE3) held at boot.
// - If host does not complete SET_CONFIGURATION within 2,500 ms of boot, disables USB IRQ 20,
//   powers down USB (FRES|PDWN), disables USB clock, and floats PA10-PA12 (IN_FLOATING).
// - NEVER modifies PA13/PA14 (SWDIO/SWCLK), NEVER touches PD11, NEVER resets GPIOD.

#include <cstddef>
#include <cstdint>

namespace bsp {

enum class UsbMode : uint8_t {
    DisabledSwd = 0, // Debugger attached or Button D held at boot -> USB off, PA10-12 floated
    WaitingEnum = 1, // USB active, waiting for host SET_CONFIGURATION (2.5 s watchdog)
    Configured  = 2, // Enumerated CDC-ACM (/dev/ttyACM*)
    TimedOutSwd = 3, // No host within 2.5 s -> USB powered down, PA10-12 floated for SWD
};

// Initializes SWD-safe USB-FS CDC-ACM (call after input_io_init() so PE3 IPU is active).
void usb_cdc_init(uint32_t uid_hash);

// Services the 2.5 s enumeration watchdog (call regularly from main loop).
void usb_cdc_tick();

// hal::UsbSerial backing operations
bool   usb_cdc_is_connected();
bool   usb_cdc_read_byte(uint8_t& out);
size_t usb_cdc_write(const uint8_t* data, size_t len);
void   usb_cdc_flush();

// Diagnostics for SWD inspection
UsbMode  usb_cdc_mode();
uint32_t usb_cdc_tx_bytes();

} // namespace bsp
