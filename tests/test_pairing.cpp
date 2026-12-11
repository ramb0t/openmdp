// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit tests for Guided On-Device Pairing (0x05/0x06 codec,
// non-colliding address allocation, config v1->v2 migration, end-to-end wireless pairing,
// RF channel overrides, unpair/restore-stock, emergency ALL-OFF, and strip rendering).

#include "app/canvas.hpp"
#include "app/pairing_ui.hpp"
#include "app/sequence.hpp"
#include "app/ui_m0.hpp"
#include "config/config_store.hpp"
#include "radio/codec.hpp"
#include "radio/pairing.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_radio.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace {

int g_pair_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_pair_failures;
    }
}

#define PCHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

struct DummyPlatState {
    uint32_t now_ms = 0;
    uint32_t uid_hash = 0x4BAA43EEu;
    uint32_t blits = 0;
};

constexpr hal::PlatformOps kDummyPlatOps{
    .blit_strip = [](void* raw, uint16_t, uint16_t, uint16_t, uint16_t, const uint16_t*) {
        if (raw) {
            ++static_cast<DummyPlatState*>(raw)->blits;
        }
    },
    .set_backlight = [](void*, uint8_t) {},
    .poll_input = [](void*) { return hal::InputEvents{}; },
    .millis = [](void* raw) { return raw ? static_cast<DummyPlatState*>(raw)->now_ms : 0u; },
    .set_led = [](void*, uint8_t, uint8_t) {},
    .beep = [](void*, uint16_t, uint16_t) {},
    .uid_hash = [](void* raw) {
        return raw ? static_cast<DummyPlatState*>(raw)->uid_hash : 0x4BAA43EEu;
    },
    .platform_name = [](void*) { return "TEST"; },
};

void test_pairing_wire_codec() {
    // 1. 0x05 Beacon: [05, 01, 4D, C1, 00...]
    uint8_t pkt[radio::kPacketSize]{};
    radio::build_pair_beacon_05(pkt);
    PCHECK(pkt[0] == 0x05u);
    PCHECK(pkt[1] == 0x01u);
    PCHECK(pkt[2] == 0x4Du);
    PCHECK(pkt[3] == 0xC1u);
    PCHECK(radio::validate_frame(pkt));
    for (size_t i = 4u; i < radio::kPacketSize; ++i) {
        PCHECK(pkt[i] == 0x00u);
    }

    // 2. 0x05 Pair Request from module
    std::memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x05u;
    pkt[1] = 0x04u;
    pkt[2] = 0x40u; pkt[3] = 0xD5u; pkt[4] = 0x90u; pkt[5] = 0x06u;
    pkt[6] = radio::xor88(pkt, 6u);

    radio::PairRequest05 req{};
    PCHECK(radio::parse_pair_request_05(pkt, req));
    PCHECK(req.uid[0] == 0x40u && req.uid[1] == 0xD5u && req.uid[2] == 0x90u && req.uid[3] == 0x06u);

    // Reject bad checksum, short len, all-0x00 UID, all-0xFF UID
    pkt[6] ^= 0x01u;
    PCHECK(!radio::parse_pair_request_05(pkt, req));
    std::memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x05u; pkt[1] = 0x04u; pkt[6] = radio::xor88(pkt, 6u);
    PCHECK(!radio::parse_pair_request_05(pkt, req));  // all-zero UID rejected
    pkt[2] = pkt[3] = pkt[4] = pkt[5] = 0xFFu;
    pkt[6] = radio::xor88(pkt, 6u);
    PCHECK(!radio::parse_pair_request_05(pkt, req));  // all-FF UID rejected

    // 3. 0x06 Address Assignment
    const uint8_t good_addr[5] = {0xE5u, 0xEEu, 0x43u, 0xAAu, 0x4Bu};
    PCHECK(radio::build_pair_assign_06(pkt, good_addr, 42u));
    PCHECK(pkt[0] == 0x06u);
    PCHECK(pkt[1] == 0x06u);
    PCHECK(std::memcmp(&pkt[2], good_addr, 5u) == 0);
    PCHECK(pkt[7] == 42u);
    PCHECK(radio::validate_frame(pkt));

    // Reject invalid channels and broadcast/zero addresses
    PCHECK(!radio::build_pair_assign_06(pkt, good_addr, 4u));
    PCHECK(!radio::build_pair_assign_06(pkt, good_addr, 79u));
    const uint8_t zero_addr[5]{};
    const uint8_t ff_addr[5]{0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    PCHECK(!radio::build_pair_assign_06(pkt, zero_addr, 27u));
    PCHECK(!radio::build_pair_assign_06(pkt, ff_addr, 27u));

    // 4. 0x06 Assignment ACK (modern len=3 for P905/P906/L1060 + legacy len=2 P905)
    radio::PairAck06 ack{};
    std::memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x06u; pkt[1] = 0x03u; pkt[2] = 0x00u; pkt[3] = 0x01u; pkt[4] = 0x02u;
    pkt[5] = radio::xor88(pkt, 5u);
    PCHECK(radio::parse_pair_ack_06(pkt, ack));
    PCHECK(ack.type == radio::ModuleType::P906 && !ack.legacy_p905);

    pkt[4] = 0x03u;
    pkt[5] = radio::xor88(pkt, 5u);
    PCHECK(radio::parse_pair_ack_06(pkt, ack));
    PCHECK(ack.type == radio::ModuleType::L1060 && !ack.legacy_p905);

    // Legacy P905 (len == 0x02)
    std::memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x06u; pkt[1] = 0x02u; pkt[2] = 0x00u; pkt[3] = 0x01u;
    pkt[4] = radio::xor88(pkt, 4u);
    PCHECK(radio::parse_pair_ack_06(pkt, ack));
    PCHECK(ack.type == radio::ModuleType::P905 && ack.legacy_p905);
}

void test_slot_addr_allocation() {
    radio::SlotState slots[radio::kNumSlots]{};
    const uint32_t uid_hash = 0x4BAA43EEu;

    // Populate slots 0..3 with standard derived addresses (0xE1..0xE4)
    for (uint8_t s = 0; s < 4u; ++s) {
        slots[s].paired = true;
        radio::derive_slot_addr(uid_hash, s, slots[s].addr);
    }

    // Slot 4 should get 0xE5 (non-colliding)
    uint8_t a4[5]{};
    ui::pairing_allocate_slot_addr(uid_hash, 4u, slots, a4);
    PCHECK(a4[0] == 0xE5u && a4[1] == 0xEEu && a4[4] == 0x4Bu);

    // Force collision: put 0xE5 into slot 0; slot 4 must skip to 0xE6
    slots[0].addr[0] = 0xE5u;
    ui::pairing_allocate_slot_addr(uid_hash, 4u, slots, a4);
    PCHECK(a4[0] == 0xE6u);

    // Re-pairing slot 1 keeps its existing stable address 0xE2
    uint8_t a1[5]{};
    ui::pairing_allocate_slot_addr(uid_hash, 1u, slots, a1);
    PCHECK(std::memcmp(a1, slots[1].addr, 5u) == 0);
}

void test_config_v1_backward_compat_migration() {
    sim::MockConfigStore mock_cfg;
    auto store = mock_cfg.config_store();

    // Synthesize a byte-exact v1 flash page (version=1, CRC32 over [0..offsetof(pairing))).
    config::PersistentConfig v1_src{};
    std::memset(reinterpret_cast<uint8_t*>(&v1_src), 0, sizeof(v1_src));
    v1_src.magic = config::kConfigMagic;
    v1_src.version = config::kConfigVersionV1;
    v1_src.seq = 7u;
    config::copy_sanitized_name(v1_src.slots[0].name, "3V3_RAIL");
    v1_src.slots[0].soft_max_mv = 15000u;
    v1_src.slots[1].cal_trim.v_gain_ppm = 2700;
    v1_src.backlight_pct = 75u;
    v1_src.buzzer_enabled = false;
    v1_src.live_edit_mode = true;
    v1_src.group.member_mask = 0x03u;

    constexpr size_t kV1CrcOff = offsetof(config::PersistentConfig, pairing);
    uint8_t raw_v1[kV1CrcOff + sizeof(uint32_t)]{};
    std::memcpy(raw_v1, reinterpret_cast<const uint8_t*>(&v1_src), kV1CrcOff);
    const uint32_t v1_crc = config::crc32_ieee(raw_v1, kV1CrcOff);
    std::memcpy(raw_v1 + kV1CrcOff, &v1_crc, sizeof(v1_crc));

    constexpr size_t kV1Halfwords = sizeof(raw_v1) / 2u;
    uint16_t hw[kV1Halfwords]{};
    std::memcpy(hw, raw_v1, sizeof(raw_v1));
    PCHECK(store.write_halfwords(0u, 0u, hw, kV1Halfwords));

    // Load v1 page -> seamlessly upgrades in RAM to v2 with InheritStock pairing!
    config::ConfigManager mgr;
    PCHECK(mgr.load(store));
    PCHECK(mgr.active_page() == 0u);
    PCHECK(mgr.config().version == config::kConfigVersion);
    PCHECK(mgr.config().seq == 7u);
    PCHECK(std::string_view(mgr.config().slots[0].name) == "3V3_RAIL");
    PCHECK(mgr.config().slots[0].soft_max_mv == 15000u);
    PCHECK(mgr.config().slots[1].cal_trim.v_gain_ppm == 2700);
    PCHECK(mgr.config().backlight_pct == 75u);
    PCHECK(!mgr.config().buzzer_enabled);
    PCHECK(mgr.config().live_edit_mode);
    PCHECK(mgr.config().group.member_mask == 0x03u);
    PCHECK(!mgr.has_any_pairing_override());

    // Add pairing override and save -> writes v2 to page 1 (seq=8) while page 0 holds v1 (seq=7)
    const uint8_t addr5[5] = {0xE5u, 0xEEu, 0x43u, 0xAAu, 0x4Bu};
    const uint8_t uid5[4] = {0x40u, 0xD5u, 0x90u, 0x06u};
    mgr.set_pairing_override(4u, addr5, 42u, uid5, radio::ModuleType::P906);
    PCHECK(mgr.save(store));
    PCHECK(mgr.active_page() == 1u);
    PCHECK(mgr.config().seq == 8u);

    // Fresh load picks v2 page 1 with CH5 pairing override intact
    {
        config::ConfigManager fresh;
        PCHECK(fresh.load(store));
        PCHECK(fresh.active_page() == 1u);
        PCHECK(fresh.config().seq == 8u);
        PCHECK(fresh.pairing_mode(4u) == config::PairingOverrideMode::Paired);
        PCHECK(fresh.config().pairing[4].rf_ch == 42u);
        PCHECK(fresh.config().pairing[4].type == static_cast<uint8_t>(radio::ModuleType::P906));
        PCHECK(std::memcmp(fresh.config().pairing[4].addr, addr5, 5u) == 0);
    }

    // Corrupt v2 page 1 -> torn-write recovery MUST fall back to intact v1 page 0!
    mock_cfg.corrupt_byte(1u, 20u, 0xFFu);
    {
        config::ConfigManager recovered;
        PCHECK(recovered.load(store));
        PCHECK(recovered.active_page() == 0u);
        PCHECK(recovered.config().seq == 7u);
        PCHECK(recovered.config().slots[1].cal_trim.v_gain_ppm == 2700);
        PCHECK(!recovered.has_any_pairing_override());
    }
}

void test_end_to_end_guided_pairing_and_safety() {
    DummyPlatState pstate{};
    hal::Platform plat{&kDummyPlatOps, &pstate};

    sim::MockRadioSim mock_radio;
    sim::MockConfigStore mock_cfg;
    auto radio_drv = mock_radio.radio_driver();
    auto pairing_src = mock_radio.pairing_source();
    auto cfg_store = mock_cfg.config_store();

    // Snapshot stock 0x0803C000 & W25Q64 bytes BEFORE any pairing operations.
    uint8_t stock_before[hal::kStockSettingsLen]{};
    PCHECK(pairing_src.read_stock_settings(stock_before));
    uint8_t spi_before[2048]{};
    PCHECK(pairing_src.read_spi_flash(0u, spi_before, sizeof(spi_before)));

    radio::SlotManager slots;
    slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
    config::ConfigManager cfg;
    (void)cfg.load(cfg_store);
    cfg.apply_to(slots);

    auto step_slots = [&](uint32_t ms) {
        const uint32_t end = pstate.now_ms + ms;
        while (pstate.now_ms < end) {
            pstate.now_ms += 10u;
            slots.tick(pstate.now_ms);
        }
    };

    step_slots(1500u);
    PCHECK(slots.online_count() == 4u);
    PCHECK(!slots.slot(4u).paired);
    PCHECK(slots.slot(0u).output_on && slots.slot(1u).output_on);

    // 0. Safety invariants (P1/P2): refuse scan, RF channel override, and unpair while outputs are ON!
    {
        ui::PairingUiState guard_pst{};
        ui::pairing_ui_enter(guard_pst, pstate.uid_hash, 0u, slots);
        hal::InputEvents gev{};
        bool gdirty = false;

        // P1: Short C (scan) refused when any output is ON — SlotManager must NOT pause!
        gev.pressed_mask = hal::button_bit(hal::Button::C);
        (void)ui::pairing_ui_handle_input(guard_pst, plat, gev, slots, cfg, cfg_store, false,
                                          pstate.now_ms, gdirty);
        PCHECK(guard_pst.phase == ui::PairingPhase::Idle);
        PCHECK(!slots.paused());

        // P2: Long C (RF ch change) refused on live CH1
        gev = {};
        gev.enc_right_delta = 5;
        (void)ui::pairing_ui_handle_input(guard_pst, plat, gev, slots, cfg, cfg_store, false,
                                          pstate.now_ms, gdirty);
        gev = {};
        gev.long_pressed_mask = hal::button_bit(hal::Button::C);
        (void)ui::pairing_ui_handle_input(guard_pst, plat, gev, slots, cfg, cfg_store, false,
                                          pstate.now_ms, gdirty);
        PCHECK(slots.slot(0u).rf_ch == 73u);

        // P2: Short D (unpair) refused on live CH1
        gev = {};
        gev.pressed_mask = hal::button_bit(hal::Button::D);
        (void)ui::pairing_ui_handle_input(guard_pst, plat, gev, slots, cfg, cfg_store, false,
                                          pstate.now_ms, gdirty);
        PCHECK(slots.slot(0u).paired);
    }

    // Turn all outputs OFF safely before starting guided pairing workflow.
    slots.request_all_off();
    step_slots(1500u);
    PCHECK(!slots.slot(0u).output_on && !slots.slot(1u).output_on && !slots.slot(3u).output_on);

    // 1. Enter Guided Pairing UI on empty CH5 (index 4), set RF channel to 42 (2442 MHz)
    ui::PairingUiState pst{};
    ui::pairing_ui_enter(pst, pstate.uid_hash, 4u, slots);
    PCHECK(pst.phase == ui::PairingPhase::Idle);
    PCHECK(pst.selected_slot == 4u);
    PCHECK(pst.target_rf_ch == 73u);

    hal::InputEvents ev{};
    bool dirty = false;
    ev.enc_right_delta = -31;  // 73 - 31 = 42
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(dirty && pst.target_rf_ch == 42u);

    // 2. Attach simulated P906 candidate in pairing mode (respond after 2 beacons)
    sim::MockPairCandidate cand{};
    cand.active = true;
    cand.uid[0] = 0x40u; cand.uid[1] = 0xD5u; cand.uid[2] = 0x90u; cand.uid[3] = 0x06u;
    cand.type = radio::ModuleType::P906;
    cand.respond_after_beacons = 2u;
    mock_radio.set_pair_candidate(cand);

    // Press C to start scanning
    ev = {};
    ev.pressed_mask = hal::button_bit(hal::Button::C);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(pst.phase == ui::PairingPhase::Scanning);
    PCHECK(slots.paused());

    // Tick until module is discovered -> Confirm
    for (int i = 0; i < 100 && pst.phase == ui::PairingPhase::Scanning; ++i) {
        pstate.now_ms += 20u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    }
    PCHECK(pst.phase == ui::PairingPhase::Confirm);
    PCHECK(pst.beacon_count >= 3u);
    PCHECK(std::memcmp(pst.found_uid, cand.uid, 4u) == 0);
    PCHECK(pst.duplicate_slot == -1);

    // 3. Press C in Confirm -> Assigning -> Done + saved to OpenMDP ping-pong flash!
    ev = {};
    ev.pressed_mask = hal::button_bit(hal::Button::C);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(pst.phase == ui::PairingPhase::Assigning);

    for (int i = 0; i < 60 && pst.phase == ui::PairingPhase::Assigning; ++i) {
        pstate.now_ms += 20u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    }
    PCHECK(pst.phase == ui::PairingPhase::Done);
    PCHECK(pst.assigned_type == radio::ModuleType::P906);
    PCHECK(pst.saved_to_flash);
    PCHECK(!slots.paused());
    PCHECK(slots.slot(4u).paired);
    PCHECK(slots.slot(4u).rf_ch == 42u);
    PCHECK(slots.slot(4u).type == radio::ModuleType::P906);
    PCHECK(!slots.slot(4u).output_on);  // Safety: never auto-turn ON!

    // 4. SlotManager polls newly paired CH5 on RF ch 42 and brings it ONLINE!
    step_slots(2000u);
    PCHECK(slots.slot(4u).link == radio::LinkStatus::Online);
    PCHECK(slots.online_count() == 5u);

    // 5. Verify stock 0x0803C000 and W25Q64 flash are 100% UNTOUCHED!
    uint8_t stock_after[hal::kStockSettingsLen]{};
    PCHECK(pairing_src.read_stock_settings(stock_after));
    PCHECK(std::memcmp(stock_before, stock_after, sizeof(stock_before)) == 0);
    uint8_t spi_after[2048]{};
    PCHECK(pairing_src.read_spi_flash(0u, spi_after, sizeof(spi_after)));
    PCHECK(std::memcmp(spi_before, spi_after, sizeof(spi_before)) == 0);

    // 6. Simulate full power-cycle reboot: CH5 P906 on RF ch 42 restores from ping-pong flash!
    {
        radio::SlotManager reboot_slots;
        reboot_slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
        config::ConfigManager reboot_cfg;
        PCHECK(reboot_cfg.load(cfg_store));
        reboot_cfg.apply_to(reboot_slots);

        PCHECK(reboot_slots.slot(4u).paired);
        PCHECK(reboot_slots.slot(4u).rf_ch == 42u);
        PCHECK(reboot_slots.slot(4u).type == radio::ModuleType::P906);
        PCHECK(std::memcmp(reboot_slots.slot(4u).uid, cand.uid, 4u) == 0);
        // Stock slots CH1..CH4 remain intact!
        PCHECK(reboot_slots.slot(0u).paired && reboot_slots.slot(0u).rf_ch == 73u);
        PCHECK(reboot_slots.slot(3u).paired && reboot_slots.slot(3u).type == radio::ModuleType::L1060);

        for (int i = 0; i < 200; ++i) {
            pstate.now_ms += 10u;
            reboot_slots.tick(pstate.now_ms);
        }
        PCHECK(reboot_slots.online_count() == 5u);
    }

    // 7. Pair legacy P905 (len == 0x02 ACK) into CH6 (slot 5)
    ui::pairing_ui_enter(pst, pstate.uid_hash, 5u, slots);
    sim::MockPairCandidate leg{};
    leg.active = true;
    leg.uid[0] = 0x55u; leg.uid[1] = 0x11u; leg.uid[2] = 0x22u; leg.uid[3] = 0x33u;
    leg.type = radio::ModuleType::P905;
    leg.legacy_p905_ack = true;
    mock_radio.set_pair_candidate(leg);

    ev = {};
    ev.pressed_mask = hal::button_bit(hal::Button::C);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    for (int i = 0; i < 40 && pst.phase == ui::PairingPhase::Scanning; ++i) {
        pstate.now_ms += 20u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    }
    PCHECK(pst.phase == ui::PairingPhase::Confirm);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    for (int i = 0; i < 40 && pst.phase == ui::PairingPhase::Assigning; ++i) {
        pstate.now_ms += 20u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    }
    PCHECK(pst.phase == ui::PairingPhase::Done);
    PCHECK(slots.slot(5u).paired && slots.slot(5u).type == radio::ModuleType::P905);

    // 8. Direct RF channel override via Long C + Unpair (D) + Restore Stock (D) on CH1
    ui::pairing_ui_enter(pst, pstate.uid_hash, 0u, slots);
    ev = {};
    ev.enc_right_delta = -5;  // 73 -> 68
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(pst.target_rf_ch == 68u);

    ev = {};
    ev.long_pressed_mask = hal::button_bit(hal::Button::C);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(slots.slot(0u).rf_ch == 68u);
    PCHECK(cfg.pairing_mode(0u) == config::PairingOverrideMode::Paired);

    // Press D on overridden slot -> restores stock CH1 (rf_ch 73)!
    ev = {};
    ev.pressed_mask = hal::button_bit(hal::Button::D);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(cfg.pairing_mode(0u) == config::PairingOverrideMode::InheritStock);
    PCHECK(slots.slot(0u).paired && slots.slot(0u).rf_ch == 73u);

    // Press D again on stock slot -> sets Cleared override (unpaired in OpenMDP, stock untouched!)
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(cfg.pairing_mode(0u) == config::PairingOverrideMode::Cleared);
    PCHECK(!slots.slot(0u).paired);

    // Press D again -> restores stock CH1 back!
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(cfg.pairing_mode(0u) == config::PairingOverrideMode::InheritStock);
    PCHECK(slots.slot(0u).paired && slots.slot(0u).rf_ch == 73u);

    // 9. Failure path: scan timeout with no candidate -> Failed + SlotManager unpaused
    mock_radio.clear_pair_candidate();
    ui::pairing_ui_enter(pst, pstate.uid_hash, 4u, slots);
    ui::pairing_ui_start_scan(pst, plat, slots, false, pstate.now_ms);
    PCHECK(pst.phase == ui::PairingPhase::Scanning && slots.paused());
    pstate.now_ms += ui::PairingUiState::kScanTimeoutMs + 100u;
    (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    PCHECK(pst.phase == ui::PairingPhase::Failed);
    PCHECK(!slots.paused());

    // 10. Failure path: 0x06 assignment dropped -> Failed + SlotManager unpaused
    sim::MockPairCandidate drop{};
    drop.active = true;
    drop.uid[0] = 0x66u; drop.uid[1] = 0x77u; drop.uid[2] = 0x88u; drop.uid[3] = 0x99u;
    drop.type = radio::ModuleType::L1060;
    drop.drop_assign = true;
    mock_radio.set_pair_candidate(drop);
    ui::pairing_ui_start_scan(pst, plat, slots, false, pstate.now_ms);
    for (int i = 0; i < 20 && pst.phase == ui::PairingPhase::Scanning; ++i) {
        pstate.now_ms += 20u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    }
    PCHECK(pst.phase == ui::PairingPhase::Confirm);
    ev = {};
    ev.pressed_mask = hal::button_bit(hal::Button::C);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false,
                                      pstate.now_ms, dirty);
    PCHECK(pst.phase == ui::PairingPhase::Assigning);
    for (int i = 0; i < 400 && pst.phase == ui::PairingPhase::Assigning; ++i) {
        pstate.now_ms += 50u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
    }
    PCHECK(pst.phase == ui::PairingPhase::Failed);
    PCHECK(!slots.paused());

    // 11. Safety invariants (P1): Confirm 30 s timeout, external unpause abort, and
    // Long-press D (Emergency ALL-OFF) during active Pairing Scan via full ui_update()!
    {
        // Confirm 30 s timeout unpauses SlotManager so RF can never stay stuck paused.
        sim::MockPairCandidate tout{};
        tout.active = true;
        tout.uid[0] = 0x77u; tout.uid[1] = 0x88u; tout.uid[2] = 0x99u; tout.uid[3] = 0xAAu;
        tout.type = radio::ModuleType::P906;
        mock_radio.set_pair_candidate(tout);
        ui::pairing_ui_enter(pst, pstate.uid_hash, 4u, slots);
        ui::pairing_ui_start_scan(pst, plat, slots, false, pstate.now_ms);
        for (int i = 0; i < 20 && pst.phase == ui::PairingPhase::Scanning; ++i) {
            pstate.now_ms += 20u;
            (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
        }
        PCHECK(pst.phase == ui::PairingPhase::Confirm && slots.paused());
        pstate.now_ms += ui::PairingUiState::kConfirmTimeoutMs + 100u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
        PCHECK(pst.phase == ui::PairingPhase::Failed);
        PCHECK(!slots.paused());

        // External unpause (e.g. USB ALL-OFF or host watchdog) aborts active scan immediately.
        mock_radio.clear_pair_candidate();
        ui::pairing_ui_enter(pst, pstate.uid_hash, 4u, slots);
        ui::pairing_ui_start_scan(pst, plat, slots, false, pstate.now_ms);
        PCHECK(pst.phase == ui::PairingPhase::Scanning && slots.paused());
        slots.set_paused(false);
        pstate.now_ms += 20u;
        (void)ui::pairing_ui_tick(pst, plat, slots, cfg, cfg_store, false, pstate.now_ms);
        PCHECK(pst.phase == ui::PairingPhase::Idle);
    }

    ui::UiState uist{};
    ui::DashboardViewData vdata{
        .slots = &slots.slot(0),
        .cfg = &cfg,
        .rf_ok = slots.rf_ok(),
        .usb_connected = false,
        .wdt_armed = false,
        .wdt_tripped = false,
        .rx_addr_found = slots.rx_addr_found(),
        .spi_flash_id = slots.spi_flash_id(),
    };
    ui::ui_init(uist, plat, vdata);
    uist.view = AppView::Pairing;
    ui::pairing_ui_enter(uist.pairing, pstate.uid_hash, 4u, slots);
    ui::pairing_ui_start_scan(uist.pairing, plat, slots, false, pstate.now_ms);
    PCHECK(slots.paused() && uist.pairing.phase == ui::PairingPhase::Scanning);

    // Even if a module unexpectedly turns ON externally, Long-press D aborts scan & forces OFF!
    mock_radio.module(0u).output_on = true;
    hal::InputEvents kill_ev{};
    kill_ev.long_pressed_mask = hal::button_bit(hal::Button::D);
    ui::ui_update(uist, plat, kill_ev, slots, cfg, cfg_store, vdata, pstate.now_ms);
    PCHECK(!slots.paused());
    PCHECK(uist.pairing.phase == ui::PairingPhase::Idle);
    step_slots(2000u);
    PCHECK(!slots.slot(0u).output_on);
    PCHECK(!slots.slot(1u).output_on);
}

void test_pairing_ui_strip_rendering() {
    DummyPlatState pstate{};
    hal::Platform plat{&kDummyPlatOps, &pstate};

    sim::MockRadioSim mock_radio;
    auto radio_drv = mock_radio.radio_driver();
    auto pairing_src = mock_radio.pairing_source();
    radio::SlotManager slots;
    slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
    config::ConfigManager cfg;

    std::array<uint16_t, hal::kScreenW * hal::kStripH> strip_buf{};
    ui::Canvas canvas(strip_buf, hal::kScreenW, hal::kStripH);

    ui::PairingUiState pst{};
    ui::pairing_ui_enter(pst, pstate.uid_hash, 4u, slots);
    pst.found_uid[0] = 0x40u; pst.found_uid[1] = 0xD5u;
    pst.found_uid[2] = 0x90u; pst.found_uid[3] = 0x06u;
    pst.assigned_type = radio::ModuleType::P906;
    pst.saved_to_flash = true;
    pst.fail_reason = "NO MODULE FOUND";

    const ui::PairingPhase phases[] = {
        ui::PairingPhase::Idle,
        ui::PairingPhase::Scanning,
        ui::PairingPhase::Confirm,
        ui::PairingPhase::Assigning,
        ui::PairingPhase::Done,
        ui::PairingPhase::Failed,
    };

    for (auto ph : phases) {
        pst.phase = ph;
        pst.swap_active = false;
        uint32_t non_bg_pixels = 0;
        for (uint16_t s = 0; s < hal::kNumStrips; ++s) {
            const auto sy = static_cast<int16_t>(s * hal::kStripH);
            canvas.begin_strip(sy, 0x0000u);
            ui::pairing_ui_draw_strip(canvas, pst, &slots.slot(0), &cfg, 5000u);
            ui::pairing_ui_draw_bottom_bar(canvas, pst, &slots.slot(0), &cfg);
            canvas.flush_strip(plat);
            for (uint16_t px : strip_buf) {
                if (px != 0x0000u) {
                    ++non_bg_pixels;
                }
            }
        }
        PCHECK(non_bg_pixels > 5000u);
    }

    // Also render Swap mode overlay inside PairingPhase::Idle
    pst.phase = ui::PairingPhase::Idle;
    pst.swap_active = true;
    pst.swap_src_slot = 2u;
    pst.selected_slot = 0u;
    uint32_t swap_pixels = 0;
    for (uint16_t s = 0; s < hal::kNumStrips; ++s) {
        const auto sy = static_cast<int16_t>(s * hal::kStripH);
        canvas.begin_strip(sy, 0x0000u);
        ui::pairing_ui_draw_strip(canvas, pst, &slots.slot(0), &cfg, 5000u);
        ui::pairing_ui_draw_bottom_bar(canvas, pst, &slots.slot(0), &cfg);
        canvas.flush_strip(plat);
        for (uint16_t px : strip_buf) {
            if (px != 0x0000u) {
                ++swap_pixels;
            }
        }
    }
    PCHECK(swap_pixels > 5000u);
}

void test_slot_swap_offline_wire_slot_flash_and_restore() {
    DummyPlatState pstate{};
    hal::Platform plat{&kDummyPlatOps, &pstate};

    sim::MockRadioSim mock_radio;
    sim::MockConfigStore mock_cfg;
    auto radio_drv = mock_radio.radio_driver();
    auto pairing_src = mock_radio.pairing_source();
    auto cfg_store = mock_cfg.config_store();

    // Snapshot stock 0x0803C000 & W25Q64 bytes BEFORE any swaps.
    uint8_t stock_before[hal::kStockSettingsLen]{};
    PCHECK(pairing_src.read_stock_settings(stock_before));
    uint8_t spi_before[2048]{};
    PCHECK(pairing_src.read_spi_flash(0u, spi_before, sizeof(spi_before)));

    radio::SlotManager slots;
    slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
    config::ConfigManager cfg;
    (void)cfg.load(cfg_store);
    cfg.apply_to(slots);

    auto step_slots = [&](uint32_t ms) {
        const uint32_t end = pstate.now_ms + ms;
        while (pstate.now_ms < end) {
            pstate.now_ms += 10u;
            slots.tick(pstate.now_ms);
        }
    };

    step_slots(1500u);
    PCHECK(slots.online_count() == 4u);
    PCHECK(slots.slot(0u).type == radio::ModuleType::P905 && slots.slot(0u).wire_slot == 0u);
    PCHECK(slots.slot(1u).type == radio::ModuleType::P905 && slots.slot(1u).wire_slot == 1u);
    PCHECK(slots.slot(2u).type == radio::ModuleType::P906 && slots.slot(2u).wire_slot == 2u);
    PCHECK(slots.slot(3u).type == radio::ModuleType::L1060 && slots.slot(3u).wire_slot == 3u);

    // Turn all outputs OFF safely before swapping.
    slots.request_all_off();
    step_slots(1500u);
    PCHECK(!slots.any_output_on());

    // Configure distinct names, soft limits, cal_trim, and trip limits on CH3 (P906) & CH4 (L1060).
    PCHECK(slots.set_slot_name(2u, "P906_HI") == radio::ControlError::None);
    PCHECK(slots.set_soft_limits(2u, 20000u, 8000u, 150000u) == radio::ControlError::None);
    radio::CalTrim p906_trim{12, 1500, -8, -750};
    PCHECK(slots.set_cal_trim(2u, p906_trim) == radio::ControlError::None);
    PCHECK(slots.set_trip_limits(2u, 720u, 600u) == radio::ControlError::None);

    PCHECK(slots.set_slot_name(3u, "LOAD_100") == radio::ControlError::None);
    PCHECK(slots.set_soft_limits(3u, 45000u, 6000u, 80000u) == radio::ControlError::None);
    radio::CalTrim l1060_trim{-5, -400, 9, 600};
    PCHECK(slots.set_cal_trim(3u, l1060_trim) == radio::ControlError::None);
    PCHECK(slots.set_trip_limits(3u, 680u, 300u) == radio::ControlError::None);

    uint8_t p906_addr[5]{};
    uint8_t p906_uid[4]{};
    uint8_t l1060_addr[5]{};
    uint8_t l1060_uid[4]{};
    std::memcpy(p906_addr, slots.slot(2u).addr, 5u);
    std::memcpy(p906_uid, slots.slot(2u).uid, 4u);
    std::memcpy(l1060_addr, slots.slot(3u).addr, 5u);
    std::memcpy(l1060_uid, slots.slot(3u).uid, 4u);

    // Power OFF both P905s (CH1 & CH2) and let them go OFFLINE — swap must still work!
    mock_radio.set_slot_online(0u, false);
    mock_radio.set_slot_online(1u, false);
    step_slots(6000u);
    PCHECK(slots.slot(0u).link == radio::LinkStatus::Offline);
    PCHECK(slots.slot(1u).link == radio::LinkStatus::Offline);
    PCHECK(slots.slot(2u).link == radio::LinkStatus::Online);
    PCHECK(slots.slot(3u).link == radio::LinkStatus::Online);

    // 1. Swap CH3 (P906) <-> CH1 (offline P905) via Front-Panel Guided Pairing UI (Long B -> nav -> C)
    ui::PairingUiState pst{};
    ui::pairing_ui_enter(pst, pstate.uid_hash, 2u, slots);
    hal::InputEvents ev{};
    bool dirty = false;

    ev.long_pressed_mask = hal::button_bit(hal::Button::B);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false, pstate.now_ms, dirty);
    PCHECK(dirty && pst.swap_active && pst.swap_src_slot == 2u);

    ev = {};
    ev.enc_left_delta = -2;  // 2 -> 0 (CH1)
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false, pstate.now_ms, dirty);
    PCHECK(dirty && pst.selected_slot == 0u);

    ev = {};
    ev.pressed_mask = hal::button_bit(hal::Button::C);
    (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false, pstate.now_ms, dirty);
    PCHECK(dirty && !pst.swap_active);
    PCHECK(std::string_view(pst.toast_msg, pst.toast_len).find("SAVED") != std::string_view::npos);

    // 2. Swap CH4 (L1060) <-> CH2 (offline P905) via SlotManager + ConfigManager + save()
    PCHECK(slots.swap_slots(3u, 1u, /*from_host=*/false) == radio::ControlError::None);
    cfg.sync_swapped_slots(3u, 1u, slots);
    PCHECK(cfg.save(cfg_store));

    // Verify immediate post-swap metadata & transient runtime reset
    PCHECK(slots.slot(0u).type == radio::ModuleType::P906);
    PCHECK(slots.slot(0u).wire_slot == 2u);
    PCHECK(std::memcmp(slots.slot(0u).addr, p906_addr, 5u) == 0);
    PCHECK(std::memcmp(slots.slot(0u).uid, p906_uid, 4u) == 0);
    PCHECK(std::string_view(slots.slot(0u).name) == "P906_HI");
    PCHECK(slots.slot(0u).soft_max_mv == 20000u && slots.slot(0u).soft_max_ma == 8000u &&
           slots.slot(0u).soft_max_mw == 150000u);
    PCHECK(slots.slot(0u).cal_trim.v_off_mv == 12 && slots.slot(0u).cal_trim.v_gain_ppm == 1500);
    PCHECK(slots.slot(0u).trip_temp_dc == 720u && slots.slot(0u).trip_timer_s == 600u);
    PCHECK(!slots.slot(0u).output_on && !slots.slot(0u).info_synced);
    PCHECK(slots.slot(0u).sparkline.count == 0u);

    PCHECK(slots.slot(1u).type == radio::ModuleType::L1060);
    PCHECK(slots.slot(1u).wire_slot == 3u);
    PCHECK(std::memcmp(slots.slot(1u).addr, l1060_addr, 5u) == 0);
    PCHECK(std::memcmp(slots.slot(1u).uid, l1060_uid, 4u) == 0);
    PCHECK(std::string_view(slots.slot(1u).name) == "LOAD_100");
    PCHECK(slots.slot(1u).soft_max_mv == 45000u && slots.slot(1u).soft_max_ma == 6000u &&
           slots.slot(1u).soft_max_mw == 80000u);
    PCHECK(slots.slot(1u).cal_trim.i_off_ma == 9 && slots.slot(1u).cal_trim.i_gain_ppm == 600);
    PCHECK(slots.slot(1u).trip_temp_dc == 680u && slots.slot(1u).trip_timer_s == 300u);
    PCHECK(!slots.slot(1u).output_on && !slots.slot(1u).info_synced);

    // Offline P905s moved cleanly to CH3 & CH4 with original wire slots 0 & 1!
    PCHECK(slots.slot(2u).type == radio::ModuleType::P905 && slots.slot(2u).wire_slot == 0u);
    PCHECK(slots.slot(3u).type == radio::ModuleType::P905 && slots.slot(3u).wire_slot == 1u);

    // Reset mock wire-slot trackers and poll -> verify moved modules come ONLINE & keep pkt[6] wire_slot!
    mock_radio.module(2u).last_rx_wire_slot = 0xFFu;
    mock_radio.module(2u).last_ctrl_wire_slot = 0xFFu;
    mock_radio.module(3u).last_rx_wire_slot = 0xFFu;
    mock_radio.module(3u).last_ctrl_wire_slot = 0xFFu;
    step_slots(2000u);
    PCHECK(slots.slot(0u).link == radio::LinkStatus::Online && slots.slot(0u).info_synced);
    PCHECK(slots.slot(1u).link == radio::LinkStatus::Online && slots.slot(1u).info_synced);
    PCHECK(slots.slot(2u).link == radio::LinkStatus::Offline);
    PCHECK(slots.slot(3u).link == radio::LinkStatus::Offline);
    PCHECK(mock_radio.module(2u).last_rx_wire_slot == 2u);
    PCHECK(mock_radio.module(3u).last_rx_wire_slot == 3u);

    // Send control setpoints to moved CH1 (P906) and CH2 (L1060) -> verify control frame pkt[6] preserves wire_slot!
    PCHECK(slots.set_desired_voltage(0u, 12000u) == radio::ControlError::None);
    PCHECK(slots.set_desired_current(1u, 1500u) == radio::ControlError::None);
    step_slots(2000u);
    PCHECK(slots.slot(0u).confirm_state == radio::ConfirmState::Confirmed);
    PCHECK(slots.slot(1u).confirm_state == radio::ConfirmState::Confirmed);
    PCHECK(mock_radio.module(2u).last_ctrl_wire_slot == 2u);
    PCHECK(mock_radio.module(3u).last_ctrl_wire_slot == 3u);

    // Verify stock 0x0803C000 and W25Q64 RX_ADDR.TXT remain 100% untouched!
    uint8_t stock_after[hal::kStockSettingsLen]{};
    PCHECK(pairing_src.read_stock_settings(stock_after));
    PCHECK(std::memcmp(stock_before, stock_after, sizeof(stock_before)) == 0);
    uint8_t spi_after[2048]{};
    PCHECK(pairing_src.read_spi_flash(0u, spi_after, sizeof(spi_after)));
    PCHECK(std::memcmp(spi_before, spi_after, sizeof(spi_before)) == 0);

    // 3. Cold-boot reload from ping-pong flash: preserves swapped order, wire_slot, limits, cal_trim!
    {
        radio::SlotManager boot_slots;
        boot_slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
        config::ConfigManager boot_cfg;
        PCHECK(boot_cfg.load(cfg_store));
        boot_cfg.apply_to(boot_slots);

        PCHECK(boot_slots.slot(0u).paired && boot_slots.slot(0u).type == radio::ModuleType::P906);
        PCHECK(boot_slots.slot(0u).wire_slot == 2u);
        PCHECK(std::string_view(boot_slots.slot(0u).name) == "P906_HI");
        PCHECK(boot_slots.slot(0u).soft_max_mv == 20000u && boot_slots.slot(0u).cal_trim.v_gain_ppm == 1500);

        PCHECK(boot_slots.slot(1u).paired && boot_slots.slot(1u).type == radio::ModuleType::L1060);
        PCHECK(boot_slots.slot(1u).wire_slot == 3u);
        PCHECK(std::string_view(boot_slots.slot(1u).name) == "LOAD_100");
        PCHECK(boot_slots.slot(1u).soft_max_mw == 80000u && boot_slots.slot(1u).cal_trim.i_gain_ppm == 600);

        PCHECK(boot_slots.slot(2u).paired && boot_slots.slot(2u).type == radio::ModuleType::P905);
        PCHECK(boot_slots.slot(2u).wire_slot == 0u);
        PCHECK(boot_slots.slot(3u).paired && boot_slots.slot(3u).type == radio::ModuleType::P905);
        PCHECK(boot_slots.slot(3u).wire_slot == 1u);

        mock_radio.module(2u).last_rx_wire_slot = 0xFFu;
        mock_radio.module(3u).last_rx_wire_slot = 0xFFu;
        for (int i = 0; i < 200; ++i) {
            pstate.now_ms += 10u;
            boot_slots.tick(pstate.now_ms);
        }
        PCHECK(boot_slots.slot(0u).link == radio::LinkStatus::Online);
        PCHECK(boot_slots.slot(1u).link == radio::LinkStatus::Online);
        PCHECK(mock_radio.module(2u).last_rx_wire_slot == 2u);
        PCHECK(mock_radio.module(3u).last_rx_wire_slot == 3u);

        // 4. Swap paired CH1 <-> empty CH5 -> CH1 becomes Cleared, CH5 becomes Paired with wire_slot 2
        PCHECK(boot_slots.swap_slots(0u, 4u, /*from_host=*/false) == radio::ControlError::None);
        boot_cfg.sync_swapped_slots(0u, 4u, boot_slots);
        PCHECK(boot_cfg.pairing_mode(0u) == config::PairingOverrideMode::Cleared);
        PCHECK(boot_cfg.pairing_mode(4u) == config::PairingOverrideMode::Paired);
        PCHECK(boot_cfg.save(cfg_store));

        // 5. restore_stock_pairing() reverts every slot cleanly back to 0x0803C000 order & wire_slot == idx!
        for (uint8_t s = 0; s < radio::kNumSlots; ++s) {
            boot_cfg.reset_pairing_to_stock(s);
            boot_slots.restore_stock_pairing(s);
        }
        PCHECK(boot_slots.slot(0u).paired && boot_slots.slot(0u).type == radio::ModuleType::P905 &&
               boot_slots.slot(0u).wire_slot == 0u);
        PCHECK(boot_slots.slot(1u).paired && boot_slots.slot(1u).type == radio::ModuleType::P905 &&
               boot_slots.slot(1u).wire_slot == 1u);
        PCHECK(boot_slots.slot(2u).paired && boot_slots.slot(2u).type == radio::ModuleType::P906 &&
               boot_slots.slot(2u).wire_slot == 2u);
        PCHECK(boot_slots.slot(3u).paired && boot_slots.slot(3u).type == radio::ModuleType::L1060 &&
               boot_slots.slot(3u).wire_slot == 3u);
        PCHECK(!boot_slots.slot(4u).paired && boot_slots.slot(4u).wire_slot == 4u);
    }
}

void test_slot_swap_safety_refusals() {
    DummyPlatState pstate{};
    hal::Platform plat{&kDummyPlatOps, &pstate};

    sim::MockRadioSim mock_radio;
    sim::MockConfigStore mock_cfg;
    auto radio_drv = mock_radio.radio_driver();
    auto pairing_src = mock_radio.pairing_source();
    auto cfg_store = mock_cfg.config_store();

    radio::SlotManager slots;
    slots.init(pairing_src, pstate.uid_hash, radio_drv, /*read_only=*/false);
    config::ConfigManager cfg;
    seq::SequenceEngine seq_eng;
    seq_eng.init(slots);

    auto step_slots = [&](uint32_t ms) {
        const uint32_t end = pstate.now_ms + ms;
        while (pstate.now_ms < end) {
            pstate.now_ms += 10u;
            slots.tick(pstate.now_ms);
            seq_eng.tick(pstate.now_ms);
        }
    };

    step_slots(1500u);
    PCHECK(slots.any_output_on());

    // 1. Invalid indices -> OutOfRange
    PCHECK(slots.swap_slots(0u, 0u, false) == radio::ControlError::OutOfRange);
    PCHECK(slots.swap_slots(6u, 0u, false) == radio::ControlError::OutOfRange);
    PCHECK(slots.swap_slots(0u, 6u, false) == radio::ControlError::OutOfRange);

    // 2. Refuse while ANY output is ON (both SlotManager & front-panel UI)
    PCHECK(slots.swap_slots(0u, 2u, false) == radio::ControlError::Busy);
    PCHECK(slots.swap_slots(0u, 2u, true) == radio::ControlError::Busy);
    {
        ui::PairingUiState pst{};
        ui::pairing_ui_enter(pst, pstate.uid_hash, 2u, slots);
        hal::InputEvents ev{};
        ev.long_pressed_mask = hal::button_bit(hal::Button::B);
        bool dirty = false;
        (void)ui::pairing_ui_handle_input(pst, plat, ev, slots, cfg, cfg_store, false, pstate.now_ms, dirty);
        PCHECK(!pst.swap_active);
    }

    // Turn all outputs OFF
    slots.request_all_off();
    step_slots(1500u);
    PCHECK(!slots.any_output_on());

    // 3. Refuse when remote_locked() from host (front-panel allowed)
    slots.set_remote_locked(true);
    PCHECK(slots.swap_slots(0u, 2u, /*from_host=*/true) == radio::ControlError::RemoteLocked);
    slots.set_remote_locked(false);

    // 4. Refuse when paused() (active pairing scan)
    slots.set_paused(true);
    PCHECK(slots.swap_slots(0u, 2u, false) == radio::ControlError::Busy);
    slots.set_paused(false);

    // 5. Refuse when any slot has force_off_latched
    slots.slot_mut(3u).force_off_latched = true;
    PCHECK(slots.swap_slots(0u, 2u, false) == radio::ControlError::Busy);
    slots.slot_mut(3u).force_off_latched = false;

    // 6. Refuse when any slot has ConfirmState::Pending
    slots.slot_mut(1u).confirm_state = radio::ConfirmState::Pending;
    PCHECK(slots.swap_slots(0u, 2u, false) == radio::ControlError::Busy);
    slots.slot_mut(1u).confirm_state = radio::ConfirmState::Idle;

    // 7. Refuse when either slot has a latched supervisory trip
    slots.slot_mut(2u).trip_reason = radio::TripReason::Ovp;
    PCHECK(slots.swap_slots(0u, 2u, false) == radio::ControlError::Tripped);
    PCHECK(slots.swap_slots(2u, 0u, false) == radio::ControlError::Tripped);
    slots.slot_mut(2u).trip_reason = radio::TripReason::None;

    // 8. Refuse front-panel swap via ui_update while a sequence is Running OR Paused
    PCHECK(seq_eng.append_step(2u, seq::Step{5000u, 1000u, 5000u, 0u, 0u, {}}) == seq::SeqError::None);
    PCHECK(seq_eng.start(2u, pstate.now_ms, false) == seq::SeqError::None);
    PCHECK(seq_eng.any_active());

    ui::UiState uist{};
    ui::DashboardViewData vdata{
        .slots = &slots.slot(0),
        .cfg = &cfg,
        .seq = &seq_eng,
        .rf_ok = slots.rf_ok(),
        .usb_connected = false,
        .wdt_armed = false,
        .wdt_tripped = false,
        .rx_addr_found = slots.rx_addr_found(),
        .spi_flash_id = slots.spi_flash_id(),
    };
    ui::ui_init(uist, plat, vdata);
    uist.view = AppView::Pairing;
    ui::pairing_ui_enter(uist.pairing, pstate.uid_hash, 2u, slots);

    hal::InputEvents swap_ev{};
    swap_ev.long_pressed_mask = hal::button_bit(hal::Button::B);
    ui::ui_update(uist, plat, swap_ev, slots, cfg, cfg_store, vdata, pstate.now_ms, &seq_eng);
    PCHECK(!uist.pairing.swap_active);

    // Pause the sequence -> STILL refused because seq->any_active() covers Paused!
    PCHECK(seq_eng.pause(2u, pstate.now_ms) == seq::SeqError::None);
    PCHECK(seq_eng.any_active());
    ui::ui_update(uist, plat, swap_ev, slots, cfg, cfg_store, vdata, pstate.now_ms, &seq_eng);
    PCHECK(!uist.pairing.swap_active);

    PCHECK(seq_eng.stop(2u) == seq::SeqError::None);
    step_slots(800u);
    PCHECK(!seq_eng.any_active());
    ui::ui_update(uist, plat, swap_ev, slots, cfg, cfg_store, vdata, pstate.now_ms, &seq_eng);
    PCHECK(uist.pairing.swap_active);
}

}  // namespace

int run_pairing_tests() {
    g_pair_failures = 0;
    test_pairing_wire_codec();
    test_slot_addr_allocation();
    test_config_v1_backward_compat_migration();
    test_end_to_end_guided_pairing_and_safety();
    test_pairing_ui_strip_rendering();
    test_slot_swap_offline_wire_slot_flash_and_restore();
    test_slot_swap_safety_refusals();
    return g_pair_failures;
}
