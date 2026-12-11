// SPDX-License-Identifier: MIT
// OpenMDP — Platform-independent application entry points (Milestone 3).

#pragma once

#include <cstdint>

#include "app/sequence.hpp"
#include "config/config_store.hpp"
#include "config/telemetry_log.hpp"
#include "hal/config_hal.hpp"
#include "hal/flash_log_hal.hpp"
#include "hal/platform.hpp"
#include "hal/radio_hal.hpp"
#include "hal/usb_hal.hpp"
#include "proto/proto_engine.hpp"
#include "radio/slot_manager.hpp"

enum class AppView : uint8_t {
    Home = 0,
    Focus = 1,
    Tools = 2,
    Pairing = 3,
};

// Full initialization: platform + radio + pairing + USB CDC + flash config + W25Q64 telemetry log.
void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing,
              hal::UsbSerial& usb, hal::ConfigStore& config_store, hal::SpiFlashLog& flash_log);

// Milestone 3 compatibility overload (no W25Q64 telemetry log attached).
void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing,
              hal::UsbSerial& usb, hal::ConfigStore& config_store);

// Compatibility overloads (pass null config store / null USB / null radio+pairing).
void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing,
              hal::UsbSerial& usb);
void app_init(hal::Platform& p, hal::RadioDriver& radio, hal::PairingSource& pairing);
void app_init(hal::Platform& p);

void app_tick(hal::Platform& p);

// Read-only accessors for STM32 SWD diagnostics & tests.
[[nodiscard]] const radio::SlotManager& app_slot_manager() noexcept;
[[nodiscard]] const proto::ProtoEngine& app_proto_engine() noexcept;
[[nodiscard]] const config::ConfigManager& app_config_manager() noexcept;
[[nodiscard]] const config::TelemetryLog& app_telemetry_log() noexcept;
[[nodiscard]] seq::SequenceEngine& app_sequence_engine() noexcept;

// Optional direct view/slot selection (e.g. simulator headless captures: --view focus / tools).
void app_set_view(AppView view) noexcept;
void app_set_focus_slot(uint8_t slot_index) noexcept;

namespace app {
using ::AppView;
using ::app_config_manager;
using ::app_init;
using ::app_proto_engine;
using ::app_sequence_engine;
using ::app_set_focus_slot;
using ::app_set_view;
using ::app_slot_manager;
using ::app_telemetry_log;
using ::app_tick;
}  // namespace app
