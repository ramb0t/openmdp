// SPDX-License-Identifier: MIT
// OpenMDP — Persistent flash config manager (2 x 2 KiB ping-pong A/B pages + IEEE CRC32).

#include "config/config_store.hpp"

#include <cstddef>
#include <cstring>

#include "radio/slot_manager.hpp"

namespace config {

namespace {

[[nodiscard]] constexpr bool is_safe_name_char(char c) noexcept {
    // Printable ASCII excluding JSON-breaking '"' and '\\'
    return c >= 0x20 && c <= 0x7E && c != '"' && c != '\\';
}

// Build a deterministic byte image with zeroed padding (including inside CalTrim).
void pack_clean_config(const PersistentConfig& src, PersistentConfig& dst) noexcept {
    std::memset(reinterpret_cast<uint8_t*>(&dst), 0, sizeof(dst));
    dst.magic = src.magic;
    dst.version = src.version;
    dst.reserved = 0u;
    dst.seq = src.seq;

    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        std::memcpy(dst.slots[s].name, src.slots[s].name, kNameBufLen);
        dst.slots[s].name[kNameBufLen - 1u] = '\0';
        dst.slots[s].soft_max_mv = src.slots[s].soft_max_mv;
        dst.slots[s].soft_max_ma = src.slots[s].soft_max_ma;
        dst.slots[s].soft_max_mw = src.slots[s].soft_max_mw;
        dst.slots[s].cal_trim.v_off_mv = src.slots[s].cal_trim.v_off_mv;
        dst.slots[s].cal_trim.v_gain_ppm = src.slots[s].cal_trim.v_gain_ppm;
        dst.slots[s].cal_trim.i_off_ma = src.slots[s].cal_trim.i_off_ma;
        dst.slots[s].cal_trim.i_gain_ppm = src.slots[s].cal_trim.i_gain_ppm;
    }

    dst.backlight_pct = src.backlight_pct;
    dst.buzzer_enabled = src.buzzer_enabled;
    dst.live_edit_mode = src.live_edit_mode;

    for (uint8_t p = 0; p < kNumPresets; ++p) {
        dst.presets[p].valid = src.presets[p].valid;
        std::memcpy(dst.presets[p].name, src.presets[p].name, kNameBufLen);
        dst.presets[p].name[kNameBufLen - 1u] = '\0';
        for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
            dst.presets[p].slots[s].active = src.presets[p].slots[s].active;
            dst.presets[p].slots[s].mode = src.presets[p].slots[s].mode;
            dst.presets[p].slots[s].v_mv = src.presets[p].slots[s].v_mv;
            dst.presets[p].slots[s].i_ma = src.presets[p].slots[s].i_ma;
            dst.presets[p].slots[s].r_mohm = src.presets[p].slots[s].r_mohm;
            dst.presets[p].slots[s].p_mw = src.presets[p].slots[s].p_mw;
        }
    }

    dst.group.member_mask = src.group.member_mask;
    dst.group.common_on = src.group.common_on;
    dst.group.track_voltage = src.group.track_voltage;

    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const auto& sp = src.pairing[s];
        auto& dp = dst.pairing[s];
        dp.mode = (sp.mode <= static_cast<uint8_t>(PairingOverrideMode::Cleared)) ? sp.mode : 0u;
        dp.rf_ch = (sp.rf_ch >= radio::kMinRfChannel && sp.rf_ch <= radio::kMaxRfChannel)
                       ? sp.rf_ch
                       : 27u;
        dp.type = (sp.type <= static_cast<uint8_t>(radio::ModuleType::L1060)) ? sp.type : 0u;
        dp.wire_slot_plus_1 = (sp.wire_slot_plus_1 <= radio::kNumSlots) ? sp.wire_slot_plus_1 : 0u;
        std::memcpy(dp.addr, sp.addr, 5u);
        dp.color_rgb565 = sp.color_rgb565;
        std::memcpy(dp.uid, sp.uid, 4u);
    }

    dst.crc32 = 0u;
}

}  // namespace

uint32_t crc32_ieee(const uint8_t* data, size_t len) noexcept {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t bit = 0; bit < 8u; ++bit) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

void copy_sanitized_name(char dst[kNameBufLen], std::string_view src) noexcept {
    std::memset(dst, 0, kNameBufLen);
    // Trim leading/trailing spaces without using string_view::substr.
    size_t start = 0;
    size_t end = src.size();
    while (start < end && (src[start] == ' ' || src[start] == '\t')) {
        ++start;
    }
    while (end > start && (src[end - 1u] == ' ' || src[end - 1u] == '\t')) {
        --end;
    }

    size_t out_pos = 0;
    for (size_t i = start; i < end && out_pos < (kNameBufLen - 1u); ++i) {
        const char c = src[i];
        if (is_safe_name_char(c)) {
            dst[out_pos++] = c;
        }
    }
    dst[out_pos] = '\0';
}

uint32_t ConfigManager::compute_crc(const PersistentConfig& c) noexcept {
    const auto* raw = reinterpret_cast<const uint8_t*>(&c);
    return crc32_ieee(raw, offsetof(PersistentConfig, crc32));
}

bool ConfigManager::validate_raw(const uint8_t* raw, uint16_t& version_out,
                                 uint32_t& seq_out) noexcept {
    uint32_t magic = 0;
    uint16_t version = 0;
    uint32_t seq = 0;
    std::memcpy(&magic, raw + offsetof(PersistentConfig, magic), sizeof(magic));
    std::memcpy(&version, raw + offsetof(PersistentConfig, version), sizeof(version));
    std::memcpy(&seq, raw + offsetof(PersistentConfig, seq), sizeof(seq));

    if (magic != kConfigMagic || seq == 0u) {
        return false;
    }

    if (version == kConfigVersion) {
        constexpr size_t kCrcOff = offsetof(PersistentConfig, crc32);
        uint32_t stored_crc = 0;
        std::memcpy(&stored_crc, raw + kCrcOff, sizeof(stored_crc));
        if (stored_crc != crc32_ieee(raw, kCrcOff)) {
            return false;
        }
        version_out = version;
        seq_out = seq;
        return true;
    }

    if (version == kConfigVersionV1) {
        constexpr size_t kV1CrcOff = offsetof(PersistentConfig, pairing);
        uint32_t stored_crc = 0;
        std::memcpy(&stored_crc, raw + kV1CrcOff, sizeof(stored_crc));
        if (stored_crc != crc32_ieee(raw, kV1CrcOff)) {
            return false;
        }
        version_out = version;
        seq_out = seq;
        return true;
    }

    return false;
}

void ConfigManager::reset_defaults() noexcept {
    std::memset(reinterpret_cast<uint8_t*>(&cfg_), 0, sizeof(cfg_));
    cfg_.magic = kConfigMagic;
    cfg_.version = kConfigVersion;
    cfg_.seq = 0u;
    cfg_.backlight_pct = 100u;
    cfg_.buzzer_enabled = true;
    cfg_.live_edit_mode = false;
    cfg_.group.member_mask = 0u;
    cfg_.group.common_on = true;
    cfg_.group.track_voltage = false;
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        cfg_.pairing[s].mode = static_cast<uint8_t>(PairingOverrideMode::InheritStock);
        cfg_.pairing[s].rf_ch = 27u;
    }
    active_page_ = kNoActivePage;
    loaded_from_flash_ = false;
}

bool ConfigManager::load(hal::ConfigStore& store) noexcept {
    reset_defaults();
    if (!store.valid()) {
        return false;
    }

    uint8_t raw0[sizeof(PersistentConfig)]{};
    uint8_t raw1[sizeof(PersistentConfig)]{};
    uint16_t ver0 = 0;
    uint16_t ver1 = 0;
    uint32_t seq0 = 0;
    uint32_t seq1 = 0;
    const bool ok0 = store.read_page(0u, raw0, sizeof(raw0)) && validate_raw(raw0, ver0, seq0);
    const bool ok1 = store.read_page(1u, raw1, sizeof(raw1)) && validate_raw(raw1, ver1, seq1);

    if (!ok0 && !ok1) {
        return false;
    }

    uint8_t winner = 0u;
    if (ok0 && ok1) {
        winner = (static_cast<int32_t>(seq0 - seq1) >= 0) ? 0u : 1u;
    } else {
        winner = ok0 ? 0u : 1u;
    }

    const uint8_t* winner_raw = (winner == 0u) ? raw0 : raw1;
    const uint16_t winner_ver = (winner == 0u) ? ver0 : ver1;
    // Normalize every raw bool byte to 0/1 in a byte buffer BEFORE memcpy into PersistentConfig
    // so UBSan / strict-bool compilers never observe invalid bool bit patterns on a foreign page.
    uint8_t clean_raw[sizeof(PersistentConfig)]{};
    if (winner_ver == kConfigVersionV1) {
        constexpr size_t kV1BodyLen = offsetof(PersistentConfig, pairing);
        std::memcpy(clean_raw, winner_raw, kV1BodyLen);
    } else {
        std::memcpy(clean_raw, winner_raw, sizeof(clean_raw));
    }
    auto sanitize_bool_at = [&](size_t off) noexcept {
        if (off < sizeof(clean_raw)) {
            clean_raw[off] = (clean_raw[off] != 0u) ? 1u : 0u;
        }
    };
    sanitize_bool_at(offsetof(PersistentConfig, buzzer_enabled));
    sanitize_bool_at(offsetof(PersistentConfig, live_edit_mode));
    sanitize_bool_at(offsetof(PersistentConfig, group) + offsetof(LinkGroup, common_on));
    sanitize_bool_at(offsetof(PersistentConfig, group) + offsetof(LinkGroup, track_voltage));
    for (uint8_t p = 0; p < kNumPresets; ++p) {
        const size_t p_off = offsetof(PersistentConfig, presets) + p * sizeof(Preset);
        sanitize_bool_at(p_off + offsetof(Preset, valid));
        for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
            const size_t sp_off = p_off + offsetof(Preset, slots) + s * sizeof(Preset::SlotPreset);
            sanitize_bool_at(sp_off + offsetof(Preset::SlotPreset, active));
        }
    }

    if (winner_ver == kConfigVersionV1) {
        // Seamless v1 -> v2 upgrade: copy v1 fields, keep pairing[0..5] as InheritStock (0).
        constexpr size_t kV1BodyLen = offsetof(PersistentConfig, pairing);
        std::memcpy(reinterpret_cast<uint8_t*>(&cfg_), clean_raw, kV1BodyLen);
        cfg_.version = kConfigVersion;
        cfg_.crc32 = 0u;
    } else {
        std::memcpy(reinterpret_cast<uint8_t*>(&cfg_), clean_raw, sizeof(cfg_));
    }

    // Defensive NUL-termination, cal_trim bounds, and preference bounds after load.
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        cfg_.slots[s].name[kNameBufLen - 1u] = '\0';
        auto& tr = cfg_.slots[s].cal_trim;
        if (tr.v_gain_ppm > radio::kMaxCalTrimPpm || tr.v_gain_ppm < -radio::kMaxCalTrimPpm ||
            tr.i_gain_ppm > radio::kMaxCalTrimPpm || tr.i_gain_ppm < -radio::kMaxCalTrimPpm ||
            tr.v_off_mv > radio::kMaxCalTrimOffMv || tr.v_off_mv < -radio::kMaxCalTrimOffMv ||
            tr.i_off_ma > radio::kMaxCalTrimOffMa || tr.i_off_ma < -radio::kMaxCalTrimOffMa) {
            tr = radio::CalTrim{};
        }
        auto& po = cfg_.pairing[s];
        if (po.mode > static_cast<uint8_t>(PairingOverrideMode::Cleared)) {
            po.mode = static_cast<uint8_t>(PairingOverrideMode::InheritStock);
        }
        if (po.rf_ch < radio::kMinRfChannel || po.rf_ch > radio::kMaxRfChannel) {
            po.rf_ch = 27u;
        }
        if (po.type > static_cast<uint8_t>(radio::ModuleType::L1060)) {
            po.type = static_cast<uint8_t>(radio::ModuleType::Unknown);
        }
        if (po.wire_slot_plus_1 > radio::kNumSlots) {
            po.wire_slot_plus_1 = 0u;
        }
    }
    for (uint8_t p = 0; p < kNumPresets; ++p) {
        cfg_.presets[p].name[kNameBufLen - 1u] = '\0';
        for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
            if (cfg_.presets[p].slots[s].mode > 3u) {
                cfg_.presets[p].slots[s].mode = 0u;
            }
        }
    }
    if (cfg_.backlight_pct < 10u || cfg_.backlight_pct > 100u) {
        cfg_.backlight_pct = 100u;
    }
    cfg_.group.member_mask &= static_cast<uint8_t>((1u << radio::kNumSlots) - 1u);

    active_page_ = winner;
    loaded_from_flash_ = true;
    return true;
}

bool ConfigManager::save(hal::ConfigStore& store) noexcept {
    if (!store.valid()) {
        return false;
    }

    // Ping-pong A/B: NEVER erase the currently active valid page.
    const uint8_t target_page = (active_page_ == 0u) ? 1u : 0u;

    PersistentConfig image{};
    pack_clean_config(cfg_, image);
    image.magic = kConfigMagic;
    image.version = kConfigVersion;
    image.seq = (cfg_.seq + 1u == 0u) ? 1u : (cfg_.seq + 1u);
    image.crc32 = compute_crc(image);

    constexpr size_t kHalfwords = sizeof(PersistentConfig) / 2u;
    uint16_t hw[kHalfwords]{};
    std::memcpy(hw, &image, sizeof(image));

    if (!store.erase_page(target_page)) {
        return false;
    }
    if (!store.write_halfwords(target_page, 0u, hw, kHalfwords)) {
        return false;
    }

    uint8_t verify[sizeof(PersistentConfig)]{};
    if (!store.read_page(target_page, verify, sizeof(verify))) {
        return false;
    }
    uint16_t verify_ver = 0;
    uint32_t verify_seq = 0;
    if (std::memcmp(verify, &image, sizeof(image)) != 0 ||
        !validate_raw(verify, verify_ver, verify_seq)) {
        return false;
    }

    cfg_ = image;
    active_page_ = target_page;
    loaded_from_flash_ = true;
    return true;
}

bool ConfigManager::factory_reset(hal::ConfigStore& store) noexcept {
    const uint8_t prev_active = active_page_;
    reset_defaults();
    if (!store.valid()) {
        return false;
    }
    // Erase the older/inactive page first and the active page last so a power cut mid-reset
    // cannot resurrect an older stale config from the inactive page.
    const uint8_t first_page = (prev_active == 0u) ? 1u : 0u;
    const uint8_t second_page = (first_page == 0u) ? 1u : 0u;
    const bool e0 = store.erase_page(first_page);
    const bool e1 = store.erase_page(second_page);
    return e0 && e1;
}

void ConfigManager::apply_to(radio::SlotManager& mgr) const noexcept {
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const SlotPairingOverride& po = cfg_.pairing[s];
        const auto mode = static_cast<PairingOverrideMode>(po.mode);
        if (mode == PairingOverrideMode::Paired) {
            const uint8_t wire_slot =
                (po.wire_slot_plus_1 >= 1u && po.wire_slot_plus_1 <= radio::kNumSlots)
                    ? static_cast<uint8_t>(po.wire_slot_plus_1 - 1u)
                    : s;
            (void)mgr.apply_pairing_override(s, po.addr, po.rf_ch, po.uid,
                                             static_cast<radio::ModuleType>(po.type),
                                             po.color_rgb565, wire_slot);
        } else if (mode == PairingOverrideMode::Cleared) {
            mgr.clear_slot_pairing(s);
        } else {
            mgr.restore_stock_pairing(s);
        }

        const SlotConfig& sc = cfg_.slots[s];
        (void)mgr.set_slot_name(s, std::string_view{sc.name});
        if (mgr.slot(s).paired) {
            // Safety (RECHECK #3): clamp each stored soft limit individually to the module's
            // hard rating (min(stored, hard_max)) instead of rejecting all three in one call
            // when a slot is re-paired with a lower-rated module (e.g. P906 -> P905).
            const radio::ModuleRatings hard = radio::module_ratings(mgr.slot(s).type);
            const uint16_t lim_mv =
                (sc.soft_max_mv > 0u && hard.max_mv > 0u && sc.soft_max_mv > hard.max_mv)
                    ? hard.max_mv
                    : sc.soft_max_mv;
            const uint16_t lim_ma =
                (sc.soft_max_ma > 0u && hard.max_ma > 0u && sc.soft_max_ma > hard.max_ma)
                    ? hard.max_ma
                    : sc.soft_max_ma;
            const uint32_t lim_mw =
                (sc.soft_max_mw > 0u && hard.max_mw > 0u && sc.soft_max_mw > hard.max_mw)
                    ? hard.max_mw
                    : sc.soft_max_mw;
            (void)mgr.set_soft_limit_mv(s, lim_mv, /*from_host=*/false);
            (void)mgr.set_soft_limit_ma(s, lim_ma, /*from_host=*/false);
            (void)mgr.set_soft_limit_mw(s, lim_mw, /*from_host=*/false);
            (void)mgr.set_cal_trim(s, sc.cal_trim);
        }
    }
}

void ConfigManager::capture_from(const radio::SlotManager& mgr) noexcept {
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const radio::SlotState& st = mgr.slot(s);
        copy_sanitized_name(cfg_.slots[s].name, std::string_view{st.name});
        // Preserve stored soft limits & trims for slots that are unpaired on this boot.
        if (st.paired) {
            cfg_.slots[s].soft_max_mv = st.soft_max_mv;
            cfg_.slots[s].soft_max_ma = st.soft_max_ma;
            cfg_.slots[s].soft_max_mw = st.soft_max_mw;
            cfg_.slots[s].cal_trim = st.cal_trim;
        }
    }
}

void ConfigManager::set_pairing_override(uint8_t slot_idx, const uint8_t addr[5], uint8_t rf_ch,
                                         const uint8_t uid[4], radio::ModuleType type,
                                         uint16_t color_rgb565, uint8_t wire_slot) noexcept {
    if (slot_idx >= radio::kNumSlots || addr == nullptr || uid == nullptr) {
        return;
    }
    if (rf_ch < radio::kMinRfChannel || rf_ch > radio::kMaxRfChannel) {
        return;
    }
    SlotPairingOverride& po = cfg_.pairing[slot_idx];
    po.mode = static_cast<uint8_t>(PairingOverrideMode::Paired);
    po.rf_ch = rf_ch;
    po.type = static_cast<uint8_t>(type);
    po.wire_slot_plus_1 =
        (wire_slot < radio::kNumSlots && wire_slot != slot_idx)
            ? static_cast<uint8_t>(wire_slot + 1u)
            : 0u;
    std::memcpy(po.addr, addr, 5u);
    po.color_rgb565 = color_rgb565;
    std::memcpy(po.uid, uid, 4u);
}

void ConfigManager::clear_pairing_override(uint8_t slot_idx) noexcept {
    if (slot_idx >= radio::kNumSlots) {
        return;
    }
    SlotPairingOverride& po = cfg_.pairing[slot_idx];
    po = SlotPairingOverride{};
    po.mode = static_cast<uint8_t>(PairingOverrideMode::Cleared);
    po.rf_ch = 27u;
}

void ConfigManager::reset_pairing_to_stock(uint8_t slot_idx) noexcept {
    if (slot_idx >= radio::kNumSlots) {
        return;
    }
    SlotPairingOverride& po = cfg_.pairing[slot_idx];
    po = SlotPairingOverride{};
    po.mode = static_cast<uint8_t>(PairingOverrideMode::InheritStock);
    po.rf_ch = 27u;
}

void ConfigManager::sync_swapped_slots(uint8_t a, uint8_t b,
                                       const radio::SlotManager& mgr) noexcept {
    const uint8_t idxs[2] = {a, b};
    for (uint8_t s : idxs) {
        if (s >= radio::kNumSlots) {
            continue;
        }
        const radio::SlotState& st = mgr.slot(s);
        copy_sanitized_name(cfg_.slots[s].name, std::string_view{st.name});
        cfg_.slots[s].soft_max_mv = st.soft_max_mv;
        cfg_.slots[s].soft_max_ma = st.soft_max_ma;
        cfg_.slots[s].soft_max_mw = st.soft_max_mw;
        cfg_.slots[s].cal_trim = st.cal_trim;
        if (st.paired) {
            set_pairing_override(s, st.addr, st.rf_ch, st.uid, st.type, st.color_rgb565,
                                 st.wire_slot);
        } else {
            clear_pairing_override(s);
        }
    }
}

PairingOverrideMode ConfigManager::pairing_mode(uint8_t slot_idx) const noexcept {
    if (slot_idx >= radio::kNumSlots) {
        return PairingOverrideMode::InheritStock;
    }
    const uint8_t raw = cfg_.pairing[slot_idx].mode;
    if (raw <= static_cast<uint8_t>(PairingOverrideMode::Cleared)) {
        return static_cast<PairingOverrideMode>(raw);
    }
    return PairingOverrideMode::InheritStock;
}

bool ConfigManager::has_any_pairing_override() const noexcept {
    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        if (pairing_mode(s) != PairingOverrideMode::InheritStock) {
            return true;
        }
    }
    return false;
}

bool ConfigManager::save_preset(uint8_t preset_idx, std::string_view name,
                                const radio::SlotManager& mgr) noexcept {
    if (preset_idx >= kNumPresets) {
        return false;
    }

    // Copy sanitized name BEFORE zeroing Preset so callers passing cur->name don't self-alias!
    char name_copy[kNameBufLen]{};
    copy_sanitized_name(name_copy, name);

    Preset& p = cfg_.presets[preset_idx];
    std::memset(reinterpret_cast<uint8_t*>(&p), 0, sizeof(p));
    p.valid = true;

    std::memcpy(p.name, name_copy, kNameBufLen);
    if (p.name[0] == '\0') {
        p.name[0] = 'P';
        p.name[1] = 'R';
        p.name[2] = 'E';
        p.name[3] = 'S';
        p.name[4] = 'E';
        p.name[5] = 'T';
        p.name[6] = static_cast<char>('1' + preset_idx);
        p.name[7] = '\0';
    }

    for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
        const radio::SlotState& st = mgr.slot(s);
        if (!st.paired) {
            p.slots[s].active = false;
            continue;
        }
        Preset::SlotPreset& sp = p.slots[s];
        sp.active = true;
        sp.mode = static_cast<uint8_t>(st.load_mode);
        sp.v_mv = ((st.echo_valid_mask & radio::kEchoVoltage) != 0u || st.set_mv > 0u)
                      ? st.set_mv
                      : st.desired_mv;
        sp.i_ma = ((st.echo_valid_mask & radio::kEchoCurrent) != 0u || st.set_ma > 0u)
                      ? st.set_ma
                      : st.desired_ma;
        sp.r_mohm = ((st.echo_valid_mask & radio::kEchoResistance) != 0u || st.set_r_mohm > 0u)
                        ? st.set_r_mohm
                        : st.desired_r_mohm;
        sp.p_mw = ((st.echo_valid_mask & radio::kEchoPower) != 0u || st.set_p_mw > 0u)
                      ? st.set_p_mw
                      : st.desired_p_mw;
    }
    return true;
}

const Preset* ConfigManager::preset(uint8_t preset_idx) const noexcept {
    if (preset_idx >= kNumPresets) {
        return nullptr;
    }
    return &cfg_.presets[preset_idx];
}

}  // namespace config
