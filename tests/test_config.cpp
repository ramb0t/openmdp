// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit tests for persistent ping-pong A/B flash config (CRC32,
// torn-write recovery, NOR flash semantics), presets, and linked channel groups.

#include "config/config_store.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_radio.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace {

int g_cfg_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_cfg_failures;
    }
}

#define CCHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

void test_nor_flash_rules_and_crc32() {
    // Standard IEEE 802.3 CRC32 test vector: "123456789" -> 0xCBF43926
    const uint8_t vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CCHECK(config::crc32_ieee(vec, sizeof(vec)) == 0xCBF43926u);

    sim::MockConfigStore mock;
    auto store = mock.config_store();

    // Bounds & alignment rejections
    uint8_t buf[16]{};
    const uint16_t hw[2]{0x1234u, 0x5678u};
    CCHECK(!store.read_page(2, buf, sizeof(buf)));
    CCHECK(!store.erase_page(2));
    CCHECK(!store.write_halfwords(2, 0, hw, 2));
    CCHECK(!store.write_halfwords(0, 1, hw, 1));                  // odd offset
    CCHECK(!store.write_halfwords(0, hal::kConfigPageSize, hw, 1)); // out of bounds

    // Write on erased page succeeds; overwriting non-0xFFFF without erase FAILS!
    CCHECK(store.write_halfwords(0, 0, hw, 2));
    CCHECK(!store.write_halfwords(0, 0, hw, 2));  // NOR flash: cannot overwrite without erase!

    // After erase, write succeeds again
    CCHECK(store.erase_page(0));
    CCHECK(store.write_halfwords(0, 0, hw, 2));
}

void test_ping_pong_and_torn_write_recovery() {
    sim::MockConfigStore mock;
    auto store = mock.config_store();

    // 1. Blank flash loads defaults
    config::ConfigManager mgr;
    CCHECK(!mgr.load(store));
    CCHECK(!mgr.loaded_from_flash());
    CCHECK(mgr.config().backlight_pct == 100u);

    // 2. Generation 1 -> Page 0
    config::copy_sanitized_name(mgr.config_mut().slots[0].name, "3V3_DUT");
    mgr.config_mut().slots[0].soft_max_mv = 12000u;
    mgr.config_mut().slots[0].soft_max_ma = 2500u;
    mgr.config_mut().slots[1].cal_trim.v_gain_ppm = 2700;
    mgr.config_mut().backlight_pct = 75u;
    mgr.config_mut().buzzer_enabled = false;
    mgr.config_mut().group.member_mask = 0x03u;
    mgr.config_mut().group.common_on = true;
    mgr.config_mut().group.track_voltage = true;

    CCHECK(mgr.save(store));
    const uint8_t page_gen1 = mgr.active_page();
    const uint32_t seq_gen1 = mgr.config().seq;
    CCHECK(page_gen1 < hal::kConfigPageCount);
    CCHECK(seq_gen1 == 1u);

    // 3. Generation 2 -> switches to the OTHER page (ping-pong!)
    mgr.config_mut().backlight_pct = 50u;
    mgr.config_mut().live_edit_mode = true;
    config::copy_sanitized_name(mgr.config_mut().slots[0].name, "5V_RAIL");
    CCHECK(mgr.save(store));
    const uint8_t page_gen2 = mgr.active_page();
    CCHECK(page_gen2 != page_gen1);
    CCHECK(mgr.config().seq == 2u);

    // 4. Generation 3 -> ping-pongs back to page_gen1 while page_gen2 still holds seq=2!
    mgr.config_mut().backlight_pct = 25u;
    config::copy_sanitized_name(mgr.config_mut().slots[0].name, "12V_BUS");
    CCHECK(mgr.save(store));
    const uint8_t page_gen3 = mgr.active_page();
    CCHECK(page_gen3 == page_gen1);
    CCHECK(mgr.config().seq == 3u);

    // Verify fresh ConfigManager picks seq=3
    {
        config::ConfigManager fresh;
        CCHECK(fresh.load(store));
        CCHECK(fresh.loaded_from_flash());
        CCHECK(fresh.active_page() == page_gen3);
        CCHECK(fresh.config().seq == 3u);
        CCHECK(fresh.config().backlight_pct == 25u);
        CCHECK(fresh.config().live_edit_mode);
        CCHECK(std::string_view(fresh.config().slots[0].name) == "12V_BUS");
        CCHECK(fresh.config().slots[0].soft_max_mv == 12000u);
        CCHECK(fresh.config().slots[1].cal_trim.v_gain_ppm == 2700);
        CCHECK(fresh.config().group.member_mask == 0x03u);
        CCHECK(fresh.config().group.track_voltage);
    }

    // 5. Simulate torn write / bit-flip on active page (seq=3) -> MUST recover intact seq=2!
    mock.corrupt_byte(page_gen3, 40u, 0xA5u);
    {
        config::ConfigManager recovered;
        CCHECK(recovered.load(store));
        CCHECK(recovered.active_page() == page_gen2);
        CCHECK(recovered.config().seq == 2u);
        CCHECK(recovered.config().backlight_pct == 50u);
        CCHECK(std::string_view(recovered.config().slots[0].name) == "5V_RAIL");
    }

    // 6. Corrupt BOTH pages -> safely falls back to defaults
    mock.corrupt_byte(page_gen2, 40u, 0x5Au);
    {
        config::ConfigManager fallback;
        CCHECK(!fallback.load(store));
        CCHECK(fallback.config().backlight_pct == 100u);
    }

    // 7. Save again succeeds, then factory_reset erases both pages
    CCHECK(mgr.save(store));
    CCHECK(mgr.factory_reset(store));
    {
        config::ConfigManager after_reset;
        CCHECK(!after_reset.load(store));
        CCHECK(after_reset.config().backlight_pct == 100u);
    }
}

void test_presets_and_linked_groups() {
    sim::MockRadioSim mock_radio;
    auto radio_drv = mock_radio.radio_driver();
    auto pairing_src = mock_radio.pairing_source();

    radio::SlotManager slots;
    slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);

    uint32_t now_ms = 0u;
    auto step = [&](uint32_t ms) {
        const uint32_t target = now_ms + ms;
        while (now_ms < target) {
            now_ms += 10u;
            slots.tick(now_ms);
        }
    };

    step(2000u);
    CCHECK(slots.online_count() == 4u);

    // Save preset 0 ("BENCH1") capturing initial CH1=5.00V/2.00A, CH2=12.00V/1.25A, CH4=10.0R
    config::ConfigManager cfg;
    CCHECK(cfg.save_preset(0u, "BENCH1", slots));
    const auto* p0 = cfg.preset(0u);
    CCHECK(p0 != nullptr && p0->valid);
    CCHECK(std::string_view(p0->name) == "BENCH1");
    CCHECK(p0->slots[0].active && p0->slots[0].v_mv == 5000u && p0->slots[0].i_ma == 2000u);
    CCHECK(p0->slots[1].active && p0->slots[1].v_mv == 12000u && p0->slots[1].i_ma == 1250u);

    // Mutate CH1 & CH2 setpoints and ensure outputs are ON
    radio::SetRequest mod1{};
    mod1.has_v = true; mod1.v_mv = 9000u;
    mod1.has_on = true; mod1.on = true;
    CCHECK(slots.request_set(0u, mod1) == radio::ControlError::None);
    radio::SetRequest mod2{};
    mod2.has_v = true; mod2.v_mv = 15000u;
    mod2.has_on = true; mod2.on = true;
    CCHECK(slots.request_set(1u, mod2) == radio::ControlError::None);
    step(1500u);
    CCHECK(slots.slot(0u).set_mv == 9000u && slots.slot(0u).output_on);
    CCHECK(slots.slot(1u).set_mv == 15000u && slots.slot(1u).output_on);

    // Recall preset 0 -> MUST restore setpoints AND keep outputs OFF for safety!
    CCHECK(slots.apply_preset(*p0) == radio::ControlError::None);
    step(2000u);
    CCHECK(slots.slot(0u).set_mv == 5000u && !slots.slot(0u).output_on);
    CCHECK(slots.slot(1u).set_mv == 12000u && !slots.slot(1u).output_on);

    // Linked group: CH1 + CH2 (mask = 0x03) tracked voltage + common ON/OFF
    CCHECK(slots.set_tracked_voltage(0x03u, 6600u) == radio::ControlError::None);
    step(1500u);
    CCHECK(slots.slot(0u).set_mv == 6600u);
    CCHECK(slots.slot(1u).set_mv == 6600u);

    CCHECK(slots.set_group_output(0x03u, true) == radio::ControlError::None);
    step(1500u);
    CCHECK(slots.slot(0u).output_on);
    CCHECK(slots.slot(1u).output_on);

    CCHECK(slots.set_group_output(0x03u, false) == radio::ControlError::None);
    step(1500u);
    CCHECK(!slots.slot(0u).output_on);
    CCHECK(!slots.slot(1u).output_on);
}

void test_config_safety_hardening() {
    // 1. P3: Corrupt/non-0/1 raw bool bytes + extreme cal_trim + bad preset mode in a CRC-valid page
    sim::MockConfigStore mock;
    auto store = mock.config_store();
    {
        config::PersistentConfig raw_cfg{};
        raw_cfg.magic = config::kConfigMagic;
        raw_cfg.version = config::kConfigVersion;
        raw_cfg.seq = 7u;
        raw_cfg.backlight_pct = 80u;
        raw_cfg.slots[0].cal_trim.v_off_mv = 12000;
        raw_cfg.slots[0].cal_trim.v_gain_ppm = 250000;
        raw_cfg.presets[0].valid = true;
        raw_cfg.presets[0].slots[0].active = true;
        raw_cfg.presets[0].slots[0].mode = 99u;

        uint8_t page[sizeof(config::PersistentConfig)]{};
        std::memcpy(page, &raw_cfg, sizeof(page));
        // Poison bool fields with non-0/1 bit patterns (would be UB without byte-level sanitization)
        page[offsetof(config::PersistentConfig, buzzer_enabled)] = 0xFFu;
        page[offsetof(config::PersistentConfig, live_edit_mode)] = 0x42u;
        page[offsetof(config::PersistentConfig, group) +
             offsetof(config::LinkGroup, common_on)] = 0xABu;
        page[offsetof(config::PersistentConfig, presets) +
             offsetof(config::Preset, valid)] = 0x05u;
        page[offsetof(config::PersistentConfig, presets) +
             offsetof(config::Preset, slots) +
             offsetof(config::Preset::SlotPreset, active)] = 0x7Fu;

        const uint32_t crc = config::crc32_ieee(page, offsetof(config::PersistentConfig, crc32));
        std::memcpy(page + offsetof(config::PersistentConfig, crc32), &crc, sizeof(crc));

        // Write as halfwords to page 0
        uint16_t hw[(sizeof(page) + 1u) / 2u]{};
        std::memcpy(hw, page, sizeof(page));
        CCHECK(store.write_halfwords(0u, 0u, hw, sizeof(hw) / sizeof(hw[0])));
    }
    {
        config::ConfigManager loaded;
        CCHECK(loaded.load(store));
        uint8_t b_buz = 0xFFu, b_live = 0xFFu, b_com = 0xFFu, b_pv = 0xFFu, b_pa = 0xFFu;
        std::memcpy(&b_buz, &loaded.config().buzzer_enabled, 1u);
        std::memcpy(&b_live, &loaded.config().live_edit_mode, 1u);
        std::memcpy(&b_com, &loaded.config().group.common_on, 1u);
        std::memcpy(&b_pv, &loaded.config().presets[0].valid, 1u);
        std::memcpy(&b_pa, &loaded.config().presets[0].slots[0].active, 1u);
        CCHECK(b_buz == 1u && b_live == 1u && b_com == 1u && b_pv == 1u && b_pa == 1u);
        CCHECK(loaded.config().slots[0].cal_trim.v_off_mv == 0);
        CCHECK(loaded.config().slots[0].cal_trim.v_gain_ppm == 0);
        CCHECK(loaded.config().presets[0].slots[0].mode <= 3u);
    }

    // 2. capture_from() preserves saved limits/trims for unpaired slots (slot 4 & 5)
    //    and save_preset() self-aliasing preserves custom preset name!
    {
        sim::MockRadioSim mock_radio;
        auto radio_drv = mock_radio.radio_driver();
        auto pairing_src = mock_radio.pairing_source();
        radio::SlotManager slots;
        slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        for (uint32_t t = 10u; t <= 1500u; t += 10u) {
            slots.tick(t);
        }
        CCHECK(!slots.slot(4u).paired);

        config::ConfigManager cfg;
        cfg.config_mut().slots[4u].soft_max_mv = 12000u;
        cfg.config_mut().slots[4u].cal_trim.v_off_mv = 150;
        cfg.capture_from(slots);
        CCHECK(cfg.config().slots[4u].soft_max_mv == 12000u);
        CCHECK(cfg.config().slots[4u].cal_trim.v_off_mv == 150);

        CCHECK(cfg.save_preset(0u, "CUSTOMP0", slots));
        const char* alias_name = cfg.preset(0u)->name;
        CCHECK(cfg.save_preset(0u, alias_name, slots));
        CCHECK(std::string_view(cfg.preset(0u)->name) == "CUSTOMP0");
    }

    // 3. RECHECK #3: Stored soft limits clamp per-field at boot when a slot is re-paired with
    //    a lower-rated module (e.g. P906 -> P905) instead of vanishing to (0, 0, 0)!
    {
        sim::MockRadioSim mock_radio;
        auto radio_drv = mock_radio.radio_driver();
        auto pairing_src = mock_radio.pairing_source();
        radio::SlotManager slots;
        slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        for (uint32_t t = 10u; t <= 1500u; t += 10u) {
            slots.tick(t);
        }

        // Persist P906-sized limits (12 V / 8 A / 200 W) on slot 2, but pair a P905 on slot 2!
        config::ConfigManager cfg;
        cfg.config_mut().slots[2u].soft_max_mv = 12000u;
        cfg.config_mut().slots[2u].soft_max_ma = 8000u;   // > P905 5 A rating
        cfg.config_mut().slots[2u].soft_max_mw = 200000u; // > P905 90 W rating
        const uint8_t p905_addr[5] = {0x31u, 0x32u, 0x33u, 0x34u, 0x35u};
        const uint8_t p905_uid[4] = {0x11u, 0x22u, 0x33u, 0x44u};
        cfg.set_pairing_override(2u, p905_addr, 27u, p905_uid, radio::ModuleType::P905, 0u, 2u);

        sim::MockConfigStore mock_store;
        auto store = mock_store.config_store();
        CCHECK(cfg.save(store));

        // Simulate reboot: reload from flash & apply_to(fresh SlotManager)
        config::ConfigManager boot_cfg;
        CCHECK(boot_cfg.load(store));
        radio::SlotManager boot_slots;
        boot_slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        boot_cfg.apply_to(boot_slots);

        // V=12000 preserved intact; I clamped 8000 -> 5000; W clamped 200000 -> 90000 (NEVER 0!).
        CCHECK(boot_slots.slot(2u).type == radio::ModuleType::P905);
        CCHECK(boot_slots.slot(2u).soft_max_mv == 12000u);
        CCHECK(boot_slots.slot(2u).soft_max_ma == 5000u);
        CCHECK(boot_slots.slot(2u).soft_max_mw == 90000u);

        // Subsequent USB save preserves the clamped limits (never writes zeros)!
        boot_cfg.capture_from(boot_slots);
        CCHECK(boot_cfg.save(store));
        config::ConfigManager verify_cfg;
        CCHECK(verify_cfg.load(store));
        CCHECK(verify_cfg.config().slots[2u].soft_max_mv == 12000u);
        CCHECK(verify_cfg.config().slots[2u].soft_max_ma == 5000u);
        CCHECK(verify_cfg.config().slots[2u].soft_max_mw == 90000u);
    }
}

}  // namespace

int run_config_tests() {
    g_cfg_failures = 0;
    test_nor_flash_rules_and_crc32();
    test_ping_pong_and_torn_write_recovery();
    test_presets_and_linked_groups();
    test_config_safety_hardening();
    return g_cfg_failures;
}
