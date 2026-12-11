// SPDX-License-Identifier: MIT
// OpenMDP — Persistent configuration stored in 2 x 2 KiB ping-pong A/B flash pages
// (0x0803C800..0x0803D7FF) with IEEE CRC32 integrity and torn-write recovery.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

#include "hal/config_hal.hpp"
#include "radio/slot_state.hpp"

namespace radio {
class SlotManager;
}  // namespace radio

namespace config {

inline constexpr uint32_t kConfigMagic = 0x4F4D4450u;  // "OMDP"
inline constexpr uint16_t kConfigVersionV1 = 1u;
inline constexpr uint16_t kConfigVersion = 2u;         // v2 adds per-slot OpenMDP pairing overrides
inline constexpr uint8_t kNumPresets = 4u;
inline constexpr size_t kNameBufLen = radio::SlotState::kNameBufLen;  // 8 chars + NUL
inline constexpr uint8_t kNoActivePage = 0xFFu;

struct SlotConfig {
    char name[kNameBufLen]{};
    uint8_t pad0 = 0;
    uint16_t soft_max_mv = 0;
    uint16_t soft_max_ma = 0;
    uint16_t pad1 = 0;
    uint32_t soft_max_mw = 0;
    radio::CalTrim cal_trim{};
};

struct Preset {
    struct SlotPreset {
        bool active = false;
        uint8_t mode = 0;  // LoadMode value for L1060 (0=CC, 1=CV, 2=CR, 3=CP)
        uint16_t v_mv = 0;
        uint16_t i_ma = 0;
        uint16_t pad = 0;
        uint32_t r_mohm = 0;
        uint32_t p_mw = 0;
    };

    bool valid = false;
    char name[kNameBufLen]{};
    uint8_t pad[2]{};
    SlotPreset slots[radio::kNumSlots]{};
};

struct LinkGroup {
    uint8_t member_mask = 0;   // Bit i = slot i (0..5)
    bool common_on = true;     // Toggle group outputs together
    bool track_voltage = false;
    uint8_t pad = 0;
};

// Per-slot OpenMDP pairing override (stored strictly in OpenMDP ping-pong flash
// 0x0803C800..0x0803D7FF; stock 0x0803C000 and W25Q64 RX_ADDR.TXT remain read-only).
enum class PairingOverrideMode : uint8_t {
    InheritStock = 0,  // Default: use stock 0x0803C000 + RX_ADDR.TXT pairing
    Paired = 1,        // OpenMDP-paired or RF-channel-reassigned slot
    Cleared = 2,       // Explicitly unpaired in OpenMDP without touching stock flash
};

struct SlotPairingOverride {
    uint8_t mode = 0;             // PairingOverrideMode
    uint8_t rf_ch = 27u;          // 5..78 (2400 + rf_ch MHz)
    uint8_t type = 0;             // radio::ModuleType (0..3)
    uint8_t wire_slot_plus_1 = 0; // 0 = default (slot index); 1..6 = explicit wire_slot + 1
    uint8_t addr[5]{};            // nRF24 LSB-first 5-byte address
    uint8_t pad1 = 0;
    uint16_t color_rgb565 = 0;    // 0 = keep stock/default accent
    uint8_t uid[4]{};             // 4-byte module UID
};

static_assert(sizeof(SlotPairingOverride) == 16u, "SlotPairingOverride must be 16 B");

struct PersistentConfig {
    uint32_t magic = kConfigMagic;
    uint16_t version = kConfigVersion;
    uint16_t reserved = 0;
    uint32_t seq = 0;

    SlotConfig slots[radio::kNumSlots]{};

    // UI preferences
    uint8_t backlight_pct = 100u;
    bool buzzer_enabled = true;
    bool live_edit_mode = false;
    uint8_t pad_ui = 0;

    Preset presets[kNumPresets]{};
    LinkGroup group{};

    // v2 addition: per-slot OpenMDP pairing overrides (appended right before crc32
    // so bytes [0..offsetof(PersistentConfig, pairing)) remain layout-identical to v1).
    SlotPairingOverride pairing[radio::kNumSlots]{};

    // IEEE 802.3 CRC32 over bytes [0 .. offsetof(PersistentConfig, crc32)).
    uint32_t crc32 = 0;
};

static_assert(sizeof(PersistentConfig) <= 1024u, "PersistentConfig must fit in <= 1024 B");
static_assert((sizeof(PersistentConfig) % 2u) == 0u, "PersistentConfig size must be halfword-aligned");
static_assert(std::is_trivially_copyable_v<PersistentConfig>,
              "PersistentConfig must be trivially copyable POD");
static_assert((offsetof(PersistentConfig, pairing) % 4u) == 0u,
              "v1 CRC32 boundary must remain 4-byte aligned");

// Standard IEEE 802.3 CRC32 (polynomial 0xEDB88320, no lookup table bloat).
[[nodiscard]] uint32_t crc32_ieee(const uint8_t* data, size_t len) noexcept;

// Sanitize up to 8 printable ASCII chars into dst[9] (always NUL-terminated).
void copy_sanitized_name(char dst[kNameBufLen], std::string_view src) noexcept;

class ConfigManager {
public:
    ConfigManager() noexcept { reset_defaults(); }

    // Reset RAM configuration to factory defaults (does not touch flash).
    void reset_defaults() noexcept;

    // Validate both flash pages (magic + version + CRC32) and load the highest-seq valid page.
    // Falls back to defaults if both pages are blank or corrupt.
    // Returns true iff a valid configuration was loaded from flash.
    [[nodiscard]] bool load(hal::ConfigStore& store) noexcept;

    // Increment seq, compute CRC32, erase ONLY the inactive page, program halfwords,
    // and verify readback before marking the new page active (torn-write safe A/B).
    [[nodiscard]] bool save(hal::ConfigStore& store) noexcept;

    // Erase pages 0 and 1 ONLY and reset RAM config to defaults.
    [[nodiscard]] bool factory_reset(hal::ConfigStore& store) noexcept;

    // Apply persisted pairing overrides plus per-slot names, soft limits, and cal_trims.
    void apply_to(radio::SlotManager& mgr) const noexcept;

    // Capture current per-slot names, soft limits, and cal_trims from SlotManager into RAM config.
    // Preserves existing pairing override modes (untouched stock slots stay InheritStock).
    void capture_from(const radio::SlotManager& mgr) noexcept;

    // Explicit per-slot OpenMDP pairing override helpers (in RAM; call save() to persist).
    void set_pairing_override(uint8_t slot_idx, const uint8_t addr[5], uint8_t rf_ch,
                              const uint8_t uid[4], radio::ModuleType type,
                              uint16_t color_rgb565 = 0,
                              uint8_t wire_slot = radio::kNumSlots) noexcept;
    void clear_pairing_override(uint8_t slot_idx) noexcept;
    void reset_pairing_to_stock(uint8_t slot_idx) noexcept;
    // Sync both swapped slots' pairing overrides (Paired/Cleared + wire_slot) and slot config
    // (name, soft limits, cal_trim) from SlotManager into RAM config (call save() to persist).
    void sync_swapped_slots(uint8_t a, uint8_t b, const radio::SlotManager& mgr) noexcept;
    [[nodiscard]] PairingOverrideMode pairing_mode(uint8_t slot_idx) const noexcept;
    [[nodiscard]] bool has_any_pairing_override() const noexcept;

    // Capture current paired slot setpoints into preset slot 0..3.
    [[nodiscard]] bool save_preset(uint8_t preset_idx, std::string_view name,
                                   const radio::SlotManager& mgr) noexcept;

    [[nodiscard]] const Preset* preset(uint8_t preset_idx) const noexcept;

    [[nodiscard]] const PersistentConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] PersistentConfig& config_mut() noexcept { return cfg_; }

    [[nodiscard]] uint8_t active_page() const noexcept { return active_page_; }
    [[nodiscard]] bool loaded_from_flash() const noexcept { return loaded_from_flash_; }

private:
    [[nodiscard]] static bool validate_raw(const uint8_t* raw, uint16_t& version_out,
                                           uint32_t& seq_out) noexcept;
    [[nodiscard]] static uint32_t compute_crc(const PersistentConfig& c) noexcept;

    PersistentConfig cfg_{};
    uint8_t active_page_ = kNoActivePage;
    bool loaded_from_flash_ = false;
};

}  // namespace config
