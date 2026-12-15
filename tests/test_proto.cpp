// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit & end-to-end integration tests for SCPI + NDJSON ProtoEngine,
// fixed_parse, soft limits, cal_trim, host watchdog, streaming, and safety rules.

#include "app/sequence.hpp"
#include "config/config_store.hpp"
#include "proto/fixed_parse.hpp"
#include "proto/proto_engine.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_radio.hpp"
#include "sim/mock_usb.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>

namespace {

int g_proto_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_proto_failures;
    }
}

#define PCHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

struct TestRig {
    sim::MockRadioSim mock_radio;
    sim::MockUsbSerial mock_usb;
    sim::MockConfigStore mock_cfg;
    hal::RadioDriver radio_drv{};
    hal::PairingSource pairing_src{};
    hal::UsbSerial usb_drv{};
    hal::ConfigStore cfg_store{};
    radio::SlotManager slots;
    config::ConfigManager cfg;
    proto::ProtoEngine proto;
    uint32_t now_ms = 0;

    TestRig() {
        radio_drv = mock_radio.radio_driver();
        pairing_src = mock_radio.pairing_source();
        usb_drv = mock_usb.usb_serial();
        cfg_store = mock_cfg.config_store();
        slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        (void)cfg.load(cfg_store);
        proto.init(usb_drv, slots, 0x4BAA43EEu, cfg, cfg_store);
        step_ms(2000u);  // Bring all 4 channels online with synced cal & echoes
    }

    void step_ms(uint32_t total_ms, uint32_t dt = 10u) {
        const uint32_t target = now_ms + total_ms;
        while (now_ms < target) {
            now_ms += dt;
            slots.tick(now_ms);
            proto.tick(now_ms);
        }
    }

    // Send one command line, tick protocol until response drains, and return trimmed output.
    std::string send_cmd(std::string_view line) {
        (void)mock_usb.drain_tx();
        mock_usb.inject_rx(line);
        mock_usb.inject_rx("\n");
        // Pump enough ticks to drain chunked multi-slot JSON responses (up to 6 slots).
        for (int i = 0; i < 20; ++i) {
            proto.tick(now_ms);
        }
        std::string resp = mock_usb.drain_tx();
        while (!resp.empty() && (resp.back() == '\n' || resp.back() == '\r')) {
            resp.pop_back();
        }
        return resp;
    }
};

void test_fixed_parse() {
    uint32_t v = 0;

    // Bare decimals scaled by 1000
    PCHECK(proto::parse_scaled_u32("5", 1000u, v, proto::UnitKind::Volt) && v == 5000u);
    PCHECK(proto::parse_scaled_u32("5.0", 1000u, v, proto::UnitKind::Volt) && v == 5000u);
    PCHECK(proto::parse_scaled_u32("12.345", 1000u, v, proto::UnitKind::Volt) && v == 12345u);
    PCHECK(proto::parse_scaled_u32("0.05", 1000u, v, proto::UnitKind::Volt) && v == 50u);
    PCHECK(proto::parse_scaled_u32("  0.001 ", 1000u, v, proto::UnitKind::Amp) && v == 1u);

    // Explicit suffixes
    PCHECK(proto::parse_scaled_u32("500mV", 1000u, v, proto::UnitKind::Volt) && v == 500u);
    PCHECK(proto::parse_scaled_u32("12.5V", 1000u, v, proto::UnitKind::Volt) && v == 12500u);
    PCHECK(proto::parse_scaled_u32("750mA", 1000u, v, proto::UnitKind::Amp) && v == 750u);
    PCHECK(proto::parse_scaled_u32("2.5A", 1000u, v, proto::UnitKind::Amp) && v == 2500u);
    PCHECK(proto::parse_scaled_u32("250mOhm", 1000u, v, proto::UnitKind::Ohm) && v == 250u);
    PCHECK(proto::parse_scaled_u32("12.5Ohm", 1000u, v, proto::UnitKind::Ohm) && v == 12500u);
    PCHECK(proto::parse_scaled_u32("1.2kOhm", 1000u, v, proto::UnitKind::Ohm) && v == 1200000u);
    PCHECK(proto::parse_scaled_u32("25.5W", 1000u, v, proto::UnitKind::Watt) && v == 25500u);

    // Rejections: negative, malformed, overflow, mismatched suffix
    PCHECK(!proto::parse_scaled_u32("-1.0", 1000u, v, proto::UnitKind::Volt));
    PCHECK(!proto::parse_scaled_u32("", 1000u, v, proto::UnitKind::Volt));
    PCHECK(!proto::parse_scaled_u32("abc", 1000u, v, proto::UnitKind::Volt));
    PCHECK(!proto::parse_scaled_u32("9999999999", 1000u, v, proto::UnitKind::Volt));
    PCHECK(!proto::parse_scaled_u32("5A", 1000u, v, proto::UnitKind::Volt));

    // Fixed-point formatter (zero float)
    char buf[32]{};
    size_t n = proto::fmt_milli_decimal(buf, sizeof(buf), 5000u);
    PCHECK(std::string_view(buf, n) == "5.000");
    n = proto::fmt_milli_decimal(buf, sizeof(buf), 50u);
    PCHECK(std::string_view(buf, n) == "0.050");
    n = proto::fmt_milli_decimal(buf, sizeof(buf), 0u);
    PCHECK(std::string_view(buf, n) == "0.000");
}

void test_scpi_end_to_end() {
    TestRig rig;
    PCHECK(rig.slots.online_count() == 4u);
    PCHECK(rig.slots.focused_slot() == 0u);

    // Identity & system queries
    PCHECK(rig.send_cmd("*IDN?") == "OpenMDP,MDP-M01,4BAA43EE,0.4.0");
    PCHECK(rig.send_cmd("SYST:VERS?") == "1999.0");
    PCHECK(rig.send_cmd("SYST:CHAN:COUN?") == "4");
    PCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");

    const std::string cat = rig.send_cmd("INST:CAT?");
    PCHECK(cat.find("P905") != std::string::npos);
    PCHECK(cat.find("P906") != std::string::npos);
    PCHECK(cat.find("L1060") != std::string::npos);

    // INST:NSEL selects protocol channel WITHOUT hijacking UI focused_slot!
    PCHECK(rig.send_cmd("INST:NSEL 2").empty());
    PCHECK(rig.send_cmd("INST:NSEL?") == "2");
    PCHECK(rig.slots.focused_slot() == 0u);  // UI focus untouched!

    // Setpoint + *OPC? deferred pending -> confirmed lifecycle (IEEE 488.2)
    PCHECK(rig.send_cmd("APPL 7.25,1.20").empty());
    PCHECK(rig.send_cmd("*OPC?").empty());  // Deferred while pending confirmation!
    rig.step_ms(1200u);
    {
        std::string opc_done = rig.mock_usb.drain_tx();
        while (!opc_done.empty() && (opc_done.back() == '\n' || opc_done.back() == '\r')) {
            opc_done.pop_back();
        }
        PCHECK(opc_done == "1");  // Emitted once confirmed over simulated RF!
    }
    PCHECK(rig.send_cmd("*OPC?") == "1");  // Immediate "1" when already idle
    PCHECK(rig.send_cmd("VOLT?") == "7.250");
    PCHECK(rig.send_cmd("CURR?") == "1.200");

    // Measurements
    const std::string mv = rig.send_cmd("MEAS:VOLT?");
    const std::string ma = rig.send_cmd("MEAS:CURR?");
    const std::string mw = rig.send_cmd("MEAS:POW?");
    const std::string mall = rig.send_cmd("MEAS:ALL?");
    PCHECK(!mv.empty() && mv.find('.') != std::string::npos);
    PCHECK(!ma.empty() && ma.find('.') != std::string::npos);
    PCHECK(!mw.empty() && mw.find('.') != std::string::npos);
    PCHECK(mall.find(',') != std::string::npos);

    // L1060 SCPI control (CH4): FUNC RES (or CR), RES 12.5, POW 25.0
    PCHECK(rig.send_cmd("INST:NSEL 4").empty());
    PCHECK(rig.send_cmd("FUNC CR").empty());
    PCHECK(rig.send_cmd("RES 12.5").empty());
    PCHECK(rig.send_cmd("POW 25.0").empty());
    rig.step_ms(2500u);
    PCHECK(rig.send_cmd("*OPC?") == "1");
    PCHECK(rig.send_cmd("FUNC?") == "RES");
    PCHECK(rig.send_cmd("RES?") == "12.500");
    PCHECK(rig.send_cmd("POW?") == "25.000");

    // STAT:JSON? returns full JSON snapshot
    const std::string json = rig.send_cmd("STAT:JSON?");
    PCHECK(!json.empty() && json.front() == '{' && json.back() == '}');
    PCHECK(json.find("\"P906\"") != std::string::npos);
    PCHECK(json.find("\"L1060\"") != std::string::npos);

    // *RST turns ALL outputs OFF while preserving setpoints!
    PCHECK(rig.send_cmd("*RST").empty());
    rig.step_ms(1500u);
    PCHECK(rig.send_cmd("*OPC?") == "1");
    for (uint8_t s = 0; s < 4u; ++s) {
        PCHECK(!rig.slots.slot(s).output_on);
    }
    PCHECK(rig.slots.slot(1).set_mv == 7250u);  // Setpoint preserved!

    // Invalid SCPI command pushes FIFO error queue
    PCHECK(rig.send_cmd("FOO:BAR 123").empty());
    const std::string err1 = rig.send_cmd("SYST:ERR?");
    PCHECK(err1.rfind("0,", 0) != 0);  // Non-zero error code
    PCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");
}

void test_ndjson_control_limits_cal_trim() {
    TestRig rig;
    rig.slots.set_focused_slot(0u);

    // 1. info & status
    const std::string info = rig.send_cmd("{\"id\":1,\"cmd\":\"info\"}");
    PCHECK(info.find("\"id\":1") != std::string::npos);
    PCHECK(info.find("\"0.4.0\"") != std::string::npos);
    PCHECK(info.find("4BAA43EE") != std::string::npos);

    const std::string st = rig.send_cmd("{\"id\":2,\"cmd\":\"status\",\"ch\":4}");
    PCHECK(st.find("\"id\":2") != std::string::npos);
    PCHECK(st.find("\"ch\":4") != std::string::npos);
    PCHECK(st.find("\"L1060\"") != std::string::npos);
    PCHECK(st.find("\"set_r_mohm\":10000") != std::string::npos);

    // 2. Atomic set across P905 (CH1), P906 (CH3 @ 6.5A!), and L1060 (CH4)
    const std::string r1 = rig.send_cmd(
        "{\"id\":3,\"cmd\":\"set\",\"ch\":1,\"v_mv\":8400,\"i_ma\":1600,\"on\":true}");
    PCHECK(r1.find("\"ok\":true") != std::string::npos);
    PCHECK(r1.find("\"queued\":true") != std::string::npos);

    const std::string r3 = rig.send_cmd(
        "{\"id\":4,\"cmd\":\"set\",\"ch\":3,\"v_mv\":15000,\"i_ma\":6500,\"on\":true}");
    PCHECK(r3.find("\"ok\":true") != std::string::npos);

    const std::string r4 = rig.send_cmd(
        "{\"id\":5,\"cmd\":\"set\",\"ch\":4,\"mode\":\"CR\",\"r_mohm\":15000,\"on\":true}");
    PCHECK(r4.find("\"ok\":true") != std::string::npos);

    // USB commands NEVER hijack UI focused slot!
    PCHECK(rig.slots.focused_slot() == 0u);

    rig.step_ms(2500u);
    PCHECK(!rig.slots.any_pending());
    PCHECK(rig.slots.slot(0).set_mv == 8400u && rig.slots.slot(0).set_ma == 1600u);
    PCHECK(rig.slots.slot(2).set_mv == 15000u && rig.slots.slot(2).set_ma == 6500u &&
           rig.slots.slot(2).output_on);
    PCHECK(rig.slots.slot(3).set_r_mohm == 15000u &&
           rig.slots.slot(3).load_mode == radio::LoadMode::CR);

    // 3. Soft limits enforcement (CLAMPED rejection, never silently clamped)
    const std::string rlim = rig.send_cmd(
        "{\"id\":6,\"cmd\":\"limits\",\"ch\":1,\"max_mv\":12000,\"max_ma\":2000,\"max_mw\":20000}");
    PCHECK(rlim.find("\"ok\":true") != std::string::npos);

    const std::string rclamp_v = rig.send_cmd(
        "{\"id\":7,\"cmd\":\"set\",\"ch\":1,\"v_mv\":15000}");
    PCHECK(rclamp_v.find("\"ok\":false") != std::string::npos);
    PCHECK(rclamp_v.find("CLAMPED") != std::string::npos);

    // Power soft limit: 12 V * 2 A = 24 W > 20 W soft_max_mw -> CLAMPED!
    const std::string rclamp_p = rig.send_cmd(
        "{\"id\":8,\"cmd\":\"set\",\"ch\":1,\"v_mv\":12000,\"i_ma\":2000}");
    PCHECK(rclamp_p.find("\"ok\":false") != std::string::npos);
    PCHECK(rclamp_p.find("CLAMPED") != std::string::npos);

    // 4. Software calibration trim: CH2 P905 +2700 ppm (-0.27% gain error correction)
    rig.mock_radio.module(1).ripple_mv = 0;
    rig.mock_radio.module(1).ripple_ma = 0;
    rig.mock_radio.module(1).base_out_mv = 10000;
    rig.mock_radio.module(1).set_mv = 10000;
    rig.step_ms(600u);
    const uint16_t raw_v_before = rig.slots.slot(1).raw_out_mv;

    const std::string rtrim = rig.send_cmd(
        "{\"id\":9,\"cmd\":\"cal_trim\",\"ch\":2,\"v_off_mv\":0,\"v_gain_ppm\":2700,"
        "\"i_off_ma\":0,\"i_gain_ppm\":0}");
    PCHECK(rtrim.find("\"ok\":true") != std::string::npos);
    rig.step_ms(600u);

    // Readback should be ~raw_v_before * 1.0027 (+27 mV at 10.000 V)
    const int expected_readback =
        static_cast<int>((static_cast<int64_t>(raw_v_before) * 1002700LL + 500000LL) / 1000000LL);
    PCHECK(std::abs(static_cast<int>(rig.slots.slot(1).out_mv) - expected_readback) <= 2);

    // Outgoing setpoint 10000 mV inverse-trims to ~9973 mV raw and confirms cleanly!
    const std::string rset_trim = rig.send_cmd(
        "{\"id\":10,\"cmd\":\"set\",\"ch\":2,\"v_mv\":10000}");
    PCHECK(rset_trim.find("\"ok\":true") != std::string::npos);
    rig.step_ms(1200u);
    PCHECK(rig.slots.slot(1).confirm_state == radio::ConfirmState::Confirmed);
    PCHECK(rig.mock_radio.module(1).set_mv >= 9971u && rig.mock_radio.module(1).set_mv <= 9975u);
    PCHECK(std::abs(static_cast<int>(rig.slots.slot(1).set_mv) - 10000) <= 2);

    // 5. all_off turns every channel OFF
    const std::string rall = rig.send_cmd("{\"id\":11,\"cmd\":\"all_off\"}");
    PCHECK(rall.find("\"ok\":true") != std::string::npos);
    rig.step_ms(1500u);
    for (uint8_t s = 0; s < 4u; ++s) {
        PCHECK(!rig.slots.slot(s).output_on);
    }
}

void test_watchdog_stream_and_safety() {
    TestRig rig;

    // 1. Host watchdog: enable CH3 via host, arm 500 ms watchdog, ping at 300 ms, then expire
    PCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"set\",\"ch\":3,\"on\":true}").find("\"ok\":true") !=
           std::string::npos);
    rig.step_ms(1000u);
    PCHECK(rig.slots.slot(2).output_on);
    PCHECK((rig.slots.host_enabled_mask() & (1u << 2)) != 0u);

    PCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"watchdog\",\"timeout_ms\":500}").find("\"ok\":true") !=
           std::string::npos);
    PCHECK(rig.proto.is_watchdog_armed());
    PCHECK(!rig.proto.watchdog_tripped());

    // Heartbeat ping before timeout keeps output ON
    rig.step_ms(300u);
    PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"ping\"}").find("\"ok\":true") != std::string::npos);
    rig.step_ms(300u);
    PCHECK(!rig.proto.watchdog_tripped());
    PCHECK(rig.slots.slot(2).output_on);

    // Silence > 500 ms trips watchdog and turns OFF host-enabled CH3
    rig.step_ms(1500u);
    PCHECK(rig.proto.watchdog_tripped());
    PCHECK(!rig.slots.slot(2).output_on);

    // Disarm watchdog
    PCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"watchdog\",\"timeout_ms\":0}").find("\"ok\":true") !=
           std::string::npos);
    PCHECK(!rig.proto.is_watchdog_armed());

    // 2. Periodic NDJSON status streaming
    PCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"stream\",\"hz\":5}").find("\"ok\":true") !=
           std::string::npos);
    (void)rig.mock_usb.drain_tx();
    rig.step_ms(450u);  // Should emit at least 1-2 status events at 5 Hz (200 ms period)
    const std::string streamed = rig.mock_usb.drain_tx();
    PCHECK(streamed.find("\"event\":\"status\"") != std::string::npos);
    PCHECK(rig.send_cmd("{\"id\":6,\"cmd\":\"stream\",\"hz\":0}").find("\"ok\":true") !=
           std::string::npos);

    // 3. Locked slot refusal (while pure OFF is STILL allowed!)
    rig.mock_radio.set_slot_locked(1, true);
    rig.step_ms(600u);
    PCHECK(rig.slots.slot(1).locked);
    const std::string rlock = rig.send_cmd("{\"id\":7,\"cmd\":\"set\",\"ch\":2,\"v_mv\":6000}");
    PCHECK(rlock.find("\"ok\":false") != std::string::npos);
    PCHECK(rlock.find("LOCKED") != std::string::npos);

    // Pure OFF on locked slot MUST still be accepted and turn output OFF
    const std::string rlock_off =
        rig.send_cmd("{\"id\":8,\"cmd\":\"set\",\"ch\":2,\"on\":false}");
    PCHECK(rlock_off.find("\"ok\":true") != std::string::npos);
    rig.step_ms(1000u);
    PCHECK(!rig.slots.slot(1).output_on);
    rig.mock_radio.set_slot_locked(1, false);

    // 4. Offline slot refusal (while pure OFF is still attempted!)
    rig.mock_radio.set_slot_online(1, false);
    rig.step_ms(4000u);
    PCHECK(rig.slots.slot(1).link == radio::LinkStatus::Offline);
    const std::string roffline =
        rig.send_cmd("{\"id\":9,\"cmd\":\"set\",\"ch\":2,\"v_mv\":6000}");
    PCHECK(roffline.find("\"ok\":false") != std::string::npos);
    PCHECK(roffline.find("OFFLINE") != std::string::npos);
    const std::string roffline_off =
        rig.send_cmd("{\"id\":10,\"cmd\":\"set\",\"ch\":2,\"on\":false}");
    PCHECK(roffline_off.find("\"ok\":true") != std::string::npos);

    // 5. Line-too-long rejection without buffer overflow (both NDJSON and SCPI)
    std::string long_json = "{\"id\":99,\"cmd\":\"";
    long_json.append(300u, 'x');
    long_json += "\"}";
    const std::string rlong_j = rig.send_cmd(long_json);
    PCHECK(rlong_j.find("LINE_TOO_LONG") != std::string::npos);

    std::string long_scpi = "VOLT ";
    long_scpi.append(300u, '1');
    rig.send_cmd(long_scpi);
    const std::string err_ovf = rig.send_cmd("SYST:ERR?");
    PCHECK(err_ovf.find("-363") != std::string::npos || err_ovf.rfind("0,", 0) != 0);

    // Engine stays completely healthy after oversized lines
    PCHECK(rig.send_cmd("*IDN?") == "OpenMDP,MDP-M01,4BAA43EE,0.4.0");
}

void test_m3_presets_groups_and_config_proto() {
    TestRig rig;

    // 1. Rename slot + verify "name" and "trimmed" fields in status JSON
    PCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"rename\",\"ch\":1,\"name\":\"3V3_RAIL\"}")
               .find("\"ok\":true") != std::string::npos);
    const std::string st1 = rig.send_cmd("{\"id\":2,\"cmd\":\"status\",\"ch\":1}");
    PCHECK(st1.find("\"name\":\"3V3_RAIL\"") != std::string::npos);
    PCHECK(st1.find("\"trimmed\":false") != std::string::npos);

    PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"cal_trim\",\"ch\":1,\"v_off_mv\":0,"
                        "\"v_gain_ppm\":1500,\"i_off_ma\":0,\"i_gain_ppm\":0}")
               .find("\"ok\":true") != std::string::npos);
    const std::string st1_trimmed = rig.send_cmd("{\"id\":4,\"cmd\":\"status\",\"ch\":1}");
    PCHECK(st1_trimmed.find("\"trimmed\":true") != std::string::npos);

    // 2. Preset save, list, mutate + ON, then recall safely (outputs OFF!)
    rig.step_ms(400u);
    const uint16_t saved_ch1_mv = rig.slots.slot(0).set_mv;
    PCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"preset_save\",\"slot\":0,\"name\":\"BENCH1\"}")
               .find("\"ok\":true") != std::string::npos);
    const std::string plist = rig.send_cmd("{\"id\":6,\"cmd\":\"presets\"}");
    PCHECK(plist.find("\"BENCH1\"") != std::string::npos);
    PCHECK(plist.find("\"valid\":true") != std::string::npos);

    PCHECK(rig.send_cmd("{\"id\":7,\"cmd\":\"set\",\"ch\":1,\"v_mv\":9000,\"on\":true}")
               .find("\"ok\":true") != std::string::npos);
    rig.step_ms(1200u);
    PCHECK(rig.slots.slot(0).output_on);

    PCHECK(rig.send_cmd("{\"id\":8,\"cmd\":\"preset_load\",\"slot\":0}")
               .find("\"ok\":true") != std::string::npos);
    rig.step_ms(1500u);
    PCHECK(!rig.slots.slot(0).output_on);  // Preset recall keeps outputs OFF!
    PCHECK(std::abs(static_cast<int>(rig.slots.slot(0).set_mv) -
                    static_cast<int>(saved_ch1_mv)) <= 2);

    // 3. Linked group config + group_set tracked voltage & common ON
    const std::string rgrp = rig.send_cmd(
        "{\"id\":9,\"cmd\":\"group\",\"mask\":3,\"common_on\":true,\"track_v\":true}");
    PCHECK(rgrp.find("\"ok\":true") != std::string::npos);
    PCHECK(rgrp.find("\"mask\":3") != std::string::npos);

    const std::string rqgrp = rig.send_cmd("{\"id\":10,\"cmd\":\"group\"}");
    PCHECK(rqgrp.find("\"mask\":3") != std::string::npos);
    PCHECK(rqgrp.find("\"track_v\":true") != std::string::npos);

    PCHECK(rig.send_cmd("{\"id\":11,\"cmd\":\"group_set\",\"v_mv\":6200,\"on\":true}")
               .find("\"ok\":true") != std::string::npos);
    rig.step_ms(1800u);
    PCHECK(rig.slots.slot(0).output_on && rig.slots.slot(1).output_on);
    PCHECK(std::abs(static_cast<int>(rig.slots.slot(0).set_mv) - 6200) <= 5);
    PCHECK(rig.slots.slot(1).set_mv == 6200u);

    // 4. NDJSON save -> verify flash persistence
    const std::string rsave = rig.send_cmd("{\"id\":12,\"cmd\":\"save\"}");
    PCHECK(rsave.find("\"ok\":true") != std::string::npos);
    PCHECK(rsave.find("\"seq\":1") != std::string::npos);
    {
        config::ConfigManager reload;
        PCHECK(reload.load(rig.cfg_store));
        PCHECK(std::string_view(reload.config().slots[0].name) == "3V3_RAIL");
        PCHECK(reload.config().presets[0].valid);
        PCHECK(std::string_view(reload.config().presets[0].name) == "BENCH1");
        PCHECK(reload.config().group.member_mask == 3u);
    }

    // 5. SCPI M3 commands: *SAV, *RCL, SYST:CONF:SAVE, OUTP:SYNC
    PCHECK(rig.send_cmd("*SAV 1").empty());
    PCHECK(rig.send_cmd("SYST:CONF:SAVE").empty());
    PCHECK(rig.cfg.config().seq == 2u);

    PCHECK(rig.send_cmd("OUTP:SYNC OFF").empty());
    rig.step_ms(1200u);
    PCHECK(rig.send_cmd("OUTP:SYNC?") == "0");
    PCHECK(!rig.slots.slot(0).output_on && !rig.slots.slot(1).output_on);

    PCHECK(rig.send_cmd("OUTP:SYNC ON").empty());
    rig.step_ms(1200u);
    PCHECK(rig.send_cmd("OUTP:SYNC?") == "1");
    PCHECK(rig.slots.slot(0).output_on && rig.slots.slot(1).output_on);

    PCHECK(rig.send_cmd("*RCL 1").empty());
    rig.step_ms(1500u);
    PCHECK(!rig.slots.slot(0).output_on && !rig.slots.slot(1).output_on);

    // 6. factory_reset_config erases flash pages 0 & 1 (when no soft limits are active)
    PCHECK(rig.send_cmd("{\"id\":13,\"cmd\":\"factory_reset_config\"}")
               .find("\"ok\":true") != std::string::npos);
    {
        config::ConfigManager after;
        PCHECK(!after.load(rig.cfg_store));
    }
}

struct ThrottledUsbWrapper {
    sim::MockUsbSerial* inner = nullptr;
    size_t max_write_per_call = 16u;

    static bool is_connected(void* ctx) {
        auto* self = static_cast<ThrottledUsbWrapper*>(ctx);
        return self->inner->usb_serial().is_connected();
    }
    static bool read_byte(void* ctx, uint8_t& out) {
        auto* self = static_cast<ThrottledUsbWrapper*>(ctx);
        return self->inner->usb_serial().read_byte(out);
    }
    static size_t write(void* ctx, const uint8_t* data, size_t len) {
        auto* self = static_cast<ThrottledUsbWrapper*>(ctx);
        const size_t n = (len > self->max_write_per_call) ? self->max_write_per_call : len;
        return self->inner->usb_serial().write(data, n);
    }
    static void flush(void* ctx) {
        auto* self = static_cast<ThrottledUsbWrapper*>(ctx);
        self->inner->usb_serial().flush();
    }

    hal::UsbSerial usb_serial() noexcept {
        static constexpr hal::UsbSerialOps kOps{
            &ThrottledUsbWrapper::is_connected,
            &ThrottledUsbWrapper::read_byte,
            &ThrottledUsbWrapper::write,
            &ThrottledUsbWrapper::flush,
        };
        return hal::UsbSerial{&kOps, this};
    }
};

void test_safety_remediation_proto() {
    // 1. Defect #4: USB may ONLY tighten soft limits, never raise or clear;
    //    factory_reset_config over USB refused while soft limits exist in RAM or flash.
    {
        TestRig rig;
        PCHECK(rig.send_cmd("INST:NSEL 1").empty());
        PCHECK(rig.send_cmd("VOLT:LIM 12.0").empty());
        PCHECK(rig.send_cmd("CURR:LIM 2.0").empty());
        PCHECK(rig.send_cmd("POW:LIM 20.0").empty());
        PCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");
        PCHECK(rig.slots.slot(0).soft_max_mv == 12000u);
        PCHECK(rig.slots.slot(0).soft_max_ma == 2000u);
        PCHECK(rig.slots.slot(0).soft_max_mw == 20000u);

        // Tightening further over SCPI succeeds
        PCHECK(rig.send_cmd("VOLT:LIM 10.0").empty());
        PCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");
        PCHECK(rig.slots.slot(0).soft_max_mv == 10000u);

        // Raising or clearing (0) over SCPI MUST be rejected with -203
        PCHECK(rig.send_cmd("VOLT:LIM 15.0").empty());
        PCHECK(rig.send_cmd("SYST:ERR?").find("-203") != std::string::npos);
        PCHECK(rig.slots.slot(0).soft_max_mv == 10000u);

        PCHECK(rig.send_cmd("VOLT:LIM 0").empty());
        PCHECK(rig.send_cmd("SYST:ERR?").find("-203") != std::string::npos);
        PCHECK(rig.slots.slot(0).soft_max_mv == 10000u);

        // Raising or clearing over NDJSON MUST be rejected with READ_ONLY & atomic rollback
        const std::string r_raise = rig.send_cmd(
            "{\"id\":1,\"cmd\":\"limits\",\"ch\":1,\"max_mv\":9000,\"max_ma\":3000}");
        PCHECK(r_raise.find("\"ok\":false") != std::string::npos);
        PCHECK(r_raise.find("READ_ONLY") != std::string::npos);
        PCHECK(rig.slots.slot(0).soft_max_mv == 10000u);  // Rolled back!
        PCHECK(rig.slots.slot(0).soft_max_ma == 2000u);

        const std::string r_clear = rig.send_cmd(
            "{\"id\":2,\"cmd\":\"limits\",\"ch\":1,\"max_mw\":0}");
        PCHECK(r_clear.find("\"ok\":false") != std::string::npos);
        PCHECK(r_clear.find("READ_ONLY") != std::string::npos);
        PCHECK(rig.slots.slot(0).soft_max_mw == 20000u);

        // Save config with active soft limits, then attempt USB factory_reset_config -> REFUSED!
        PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"save\"}").find("\"ok\":true") != std::string::npos);
        const std::string r_fr = rig.send_cmd("{\"id\":4,\"cmd\":\"factory_reset_config\"}");
        PCHECK(r_fr.find("\"ok\":false") != std::string::npos);
        PCHECK(r_fr.find("READ_ONLY") != std::string::npos);
        PCHECK(rig.slots.slot(0).soft_max_mv == 10000u);
        {
            config::ConfigManager reload;
            PCHECK(reload.load(rig.cfg_store));
            PCHECK(reload.config().slots[0].soft_max_mv == 10000u);
        }

        // Even if RAM limits are cleared on-device, saved flash soft limits still block USB factory_reset_config
        PCHECK(rig.slots.set_soft_limits(0u, 0u, 0u, 0u, /*from_host=*/false) ==
               radio::ControlError::None);
        const std::string r_fr2 = rig.send_cmd("{\"id\":5,\"cmd\":\"factory_reset_config\"}");
        PCHECK(r_fr2.find("\"ok\":false") != std::string::npos);
        PCHECK(r_fr2.find("READ_ONLY") != std::string::npos);
    }

    // 2. Defect #5: cal_trim bounds & post-trim wire limit enforcement over NDJSON
    {
        TestRig rig;
        // Out-of-range offset (>500 mV) or gain (>50000 ppm) rejected
        PCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"cal_trim\",\"ch\":1,\"v_off_mv\":-2000,"
                            "\"v_gain_ppm\":0,\"i_off_ma\":0,\"i_gain_ppm\":0}")
                   .find("INVALID_ARG") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"cal_trim\",\"ch\":1,\"v_off_mv\":0,"
                            "\"v_gain_ppm\":60000,\"i_off_ma\":0,\"i_gain_ppm\":0}")
                   .find("INVALID_ARG") != std::string::npos);

        // Bounded -500 mV trim + 5000 mV soft limit: user request 4800 mV -> wire 5300 mV -> CLAMPED!
        PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"limits\",\"ch\":1,\"max_mv\":5000}")
                   .find("\"ok\":true") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"cal_trim\",\"ch\":1,\"v_off_mv\":-500,"
                            "\"v_gain_ppm\":0,\"i_off_ma\":0,\"i_gain_ppm\":0}")
                   .find("\"ok\":true") != std::string::npos);
        const std::string r_over = rig.send_cmd("{\"id\":5,\"cmd\":\"set\",\"ch\":1,\"v_mv\":4800}");
        PCHECK(r_over.find("\"ok\":false") != std::string::npos);
        PCHECK(r_over.find("CLAMPED") != std::string::npos);
    }

    // 3. Defect #6: Supervisory trips, STAT:QUES:COND?, OUTP:PROT:CLE, clear_trip, and Remote Lock
    {
        TestRig rig;
        // Turn CH1 ON, set OTP limit to 45.0 C (450 dC), inject 50.0 C temp -> OTP trip!
        PCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"set\",\"ch\":1,\"v_mv\":5000,\"i_ma\":1000,\"on\":true}")
                   .find("\"ok\":true") != std::string::npos);
        rig.step_ms(1200u);
        PCHECK(rig.slots.slot(0).output_on);

        PCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"trip_limits\",\"ch\":1,\"otp_dc\":450}")
                   .find("\"ok\":true") != std::string::npos);
        rig.mock_radio.module(0).temp_dc = 500u;
        rig.step_ms(1200u);
        PCHECK(rig.slots.slot(0).trip_reason == radio::TripReason::Otp);
        PCHECK(!rig.slots.slot(0).output_on);

        // JSON status reports "trip":"OTP" and STAT:QUES:COND? (@1) sets bit 4 (16)
        const std::string st = rig.send_cmd("{\"id\":3,\"cmd\":\"status\",\"ch\":1}");
        PCHECK(st.find("\"trip\":\"OTP\"") != std::string::npos);
        const int ques = std::atoi(rig.send_cmd("STAT:QUES:COND? (@1)").c_str());
        PCHECK((ques & (1 << 4)) != 0);

        // USB write blocked with TRIPPED
        const std::string r_trip = rig.send_cmd("{\"id\":4,\"cmd\":\"set\",\"ch\":1,\"on\":true}");
        PCHECK(r_trip.find("TRIPPED") != std::string::npos);

        // Async OTP trip error was pushed to SCPI SYST:ERR? queue!
        const std::string trip_err = rig.send_cmd("SYST:ERR?");
        PCHECK(trip_err.find("-310") != std::string::npos);

        // Cool down and clear trip via SCPI OUTP:PROT:CLE (@1)
        rig.mock_radio.module(0).temp_dc = 300u;
        rig.step_ms(400u);
        PCHECK(rig.send_cmd("OUTP:PROT:CLE (@1)").empty());
        PCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");
        PCHECK(!rig.slots.slot(0).is_tripped());

        // Remote Lock: blocks all USB writes while allowing read-only queries & ALL-OFF/OFF
        PCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"set\",\"ch\":1,\"on\":true}")
                   .find("\"ok\":true") != std::string::npos);
        rig.step_ms(1000u);
        PCHECK(rig.slots.slot(0).output_on);

        rig.slots.set_remote_locked(true);
        PCHECK(rig.send_cmd("SYST:LOC?") == "1");
        const int ques_loc = std::atoi(rig.send_cmd("STAT:QUES:COND? (@1)").c_str());
        PCHECK((ques_loc & (1 << 6)) != 0);

        // SYST:RWL cannot unlock over USB (-203)
        PCHECK(rig.send_cmd("SYST:RWL").empty());
        PCHECK(rig.send_cmd("SYST:ERR?").find("-203") != std::string::npos);
        PCHECK(rig.slots.remote_locked());

        // USB writes blocked under Remote Lock
        PCHECK(rig.send_cmd("{\"id\":6,\"cmd\":\"set\",\"ch\":1,\"v_mv\":6000}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":7,\"cmd\":\"limits\",\"ch\":1,\"max_mv\":8000}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":8,\"cmd\":\"save\"}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        PCHECK(rig.send_cmd("VOLT 6.0,(@1)").empty());
        PCHECK(rig.send_cmd("SYST:ERR?").find("-203") != std::string::npos);

        // Read-only queries & OFF commands STILL succeed under Remote Lock!
        PCHECK(rig.send_cmd("*IDN?") == "OpenMDP,MDP-M01,4BAA43EE,0.4.0");
        PCHECK(rig.send_cmd("{\"id\":9,\"cmd\":\"info\"}").find("\"remote_locked\":true") !=
               std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":10,\"cmd\":\"all_off\"}").find("\"ok\":true") !=
               std::string::npos);
        rig.step_ms(1200u);
        PCHECK(!rig.slots.slot(0).output_on);
        rig.slots.set_remote_locked(false);
    }

    // 4. Defect #7 / REVIEW #10: Async RF confirm timeout pushes SYST:ERR? + *ESR? before *OPC? returns "1";
    //    *OPC, *WAI, *ESE, *SRE, *STB? conform to IEEE 488.2.
    {
        TestRig rig;
        rig.mock_radio.set_slot_ignore_ctrl(0u, true);
        PCHECK(rig.send_cmd("*CLS").empty());
        PCHECK(rig.send_cmd("*ESE 255").empty());
        PCHECK(rig.send_cmd("*ESE?") == "255");
        PCHECK(rig.send_cmd("*SRE 32").empty());
        PCHECK(rig.send_cmd("*SRE?") == "32");

        // Compound VOLT + *OPC? defers until confirm timeout, then records error + emits "1"
        PCHECK(rig.send_cmd("VOLT 7.5,(@1);*OPC?").empty());
        rig.step_ms(5000u);
        std::string opc_resp = rig.mock_usb.drain_tx();
        while (!opc_resp.empty() && (opc_resp.back() == '\n' || opc_resp.back() == '\r')) {
            opc_resp.pop_back();
        }
        PCHECK(opc_resp == "1");
        const std::string err = rig.send_cmd("SYST:ERR?");
        PCHECK(err.find("-310") != std::string::npos);
        const int esr = std::atoi(rig.send_cmd("*ESR?").c_str());
        PCHECK((esr & 0x08) != 0);  // Device-dependent error bit set

        // *OPC sets ESR bit 0 once settled on a healthy channel
        rig.mock_radio.set_slot_ignore_ctrl(0u, false);
        PCHECK(rig.send_cmd("*CLS").empty());
        PCHECK(rig.send_cmd("VOLT 6.0,(@1);*OPC").empty());
        PCHECK((std::atoi(rig.send_cmd("*ESR?").c_str()) & 0x01) == 0);  // Not yet complete
        rig.step_ms(1500u);
        const int stb = std::atoi(rig.send_cmd("*STB?").c_str());
        PCHECK((stb & 0x20) != 0);  // ESB set
        PCHECK((stb & 0x40) != 0);  // MSS set (since SRE=32 & ESB=32)
        const int esr_done = std::atoi(rig.send_cmd("*ESR?").c_str());
        PCHECK((esr_done & 0x01) != 0);  // OPC bit 0 set!
    }

    // 5. REVIEW #11: Compound SCPI under TX backpressure NEVER drops trailing OUTP:ALL OFF or tears lines
    {
        sim::MockRadioSim mock_radio;
        sim::MockUsbSerial mock_usb;
        sim::MockConfigStore mock_cfg;
        ThrottledUsbWrapper throttled{&mock_usb, 16u};
        radio::SlotManager slots;
        config::ConfigManager cfg;
        proto::ProtoEngine proto;
        auto radio_drv = mock_radio.radio_driver();
        auto pairing_src = mock_radio.pairing_source();
        auto usb_drv = throttled.usb_serial();
        auto cfg_store = mock_cfg.config_store();
        slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        (void)cfg.load(cfg_store);
        proto.init(usb_drv, slots, 0x4BAA43EEu, cfg, cfg_store);

        uint32_t now_ms = 0u;
        auto step = [&](uint32_t total_ms) {
            const uint32_t target = now_ms + total_ms;
            while (now_ms < target) {
                now_ms += 10u;
                slots.tick(now_ms);
                proto.tick(now_ms);
            }
        };
        step(2000u);

        // Turn CH1 and CH3 ON
        radio::SetRequest on_req{};
        on_req.has_on = true;
        on_req.on = true;
        PCHECK(slots.request_set(0u, on_req) == radio::ControlError::None);
        PCHECK(slots.request_set(2u, on_req) == radio::ControlError::None);
        step(1500u);
        PCHECK(slots.slot(0).output_on && slots.slot(2).output_on);

        // Send compound STAT:JSON?;OUTP:ALL OFF over 16 B/tick throttled USB!
        (void)mock_usb.drain_tx();
        mock_usb.inject_rx("STAT:JSON?;OUTP:ALL OFF\n");
        step(2000u);
        const std::string out = mock_usb.drain_tx();
        PCHECK(!out.empty() && out.front() == '{');
        PCHECK(out.find("}\n") != std::string::npos);
        PCHECK(!slots.slot(0).output_on);  // Trailing OUTP:ALL OFF MUST NOT be dropped!
        PCHECK(!slots.slot(2).output_on);

        // Compound MEAS:ALL?;STAT:JSON? under 10 B/tick -> two intact newline-delimited lines
        throttled.max_write_per_call = 10u;
        mock_usb.inject_rx("MEAS:ALL?;STAT:JSON?\n");
        step(2000u);
        const std::string two = mock_usb.drain_tx();
        const size_t nl1 = two.find('\n');
        PCHECK(nl1 != std::string::npos);
        const std::string line1 = two.substr(0, nl1);
        const std::string line2 = two.substr(nl1 + 1u);
        PCHECK(line1.find(',') != std::string::npos && line1.find('{') == std::string::npos);
        PCHECK(!line2.empty() && line2.front() == '{' && line2.find("}\n") != std::string::npos);
    }

    // 6. REVIEW #12 & SCPI polish: strict NDJSON keys/numbers, MOHM rejection, (@1,2)/(@1:3),
    //    trailing colon rejection, and *SAV preserving custom preset name.
    {
        TestRig rig;
        // Ensure CH1 starts OFF so we can verify malformed JSON never enables it
        PCHECK(rig.send_cmd("OUTP OFF,(@1)").empty());
        rig.step_ms(800u);
        PCHECK(!rig.slots.slot(0).output_on);

        // Unknown key "v" rejected -> CH1 MUST NOT turn ON!
        const std::string r_unk = rig.send_cmd(
            "{\"id\":1,\"cmd\":\"set\",\"ch\":1,\"v\":5000,\"on\":true}");
        PCHECK(r_unk.find("\"ok\":false") != std::string::npos);
        PCHECK(r_unk.find("INVALID_ARG") != std::string::npos);
        rig.step_ms(600u);
        PCHECK(!rig.slots.slot(0).output_on);

        // Duplicate key rejected
        const std::string r_dup = rig.send_cmd(
            "{\"id\":2,\"cmd\":\"set\",\"ch\":1,\"on\":false,\"on\":true}");
        PCHECK(r_dup.find("\"ok\":false") != std::string::npos);
        PCHECK(!rig.slots.slot(0).output_on);

        // Leading '+' number rejected per RFC 8259
        const std::string r_plus = rig.send_cmd(
            "{\"id\":3,\"cmd\":\"set\",\"ch\":1,\"v_mv\":+5000}");
        PCHECK(r_plus.find("\"ok\":false") != std::string::npos);

        // Uppercase MOHM rejected as Megaohm (-222), lowercase mOhm accepted
        PCHECK(rig.send_cmd("INST:NSEL 4").empty());
        PCHECK(rig.send_cmd("RES 100MOHM").empty());
        PCHECK(rig.send_cmd("SYST:ERR?").find("-222") != std::string::npos);
        uint32_t parsed = 0u;
        PCHECK(!proto::parse_scaled_u32("100MOHM", 1000u, parsed, proto::UnitKind::Ohm));
        PCHECK(proto::parse_scaled_u32("250mOhm", 1000u, parsed, proto::UnitKind::Ohm) &&
               parsed == 250u);

        // Trailing colon rejected with -113
        PCHECK(rig.send_cmd("VOLT: 5.0").empty());
        PCHECK(rig.send_cmd("SYST:ERR?").find("-113") != std::string::npos);

        // Multi-channel (@1,2) and range (@1:3) OUTP OFF
        PCHECK(rig.send_cmd("OUTP ON,(@1:3)").empty());
        rig.step_ms(1500u);
        PCHECK(rig.slots.slot(0).output_on && rig.slots.slot(1).output_on &&
               rig.slots.slot(2).output_on);
        PCHECK(rig.send_cmd("OUTP OFF,(@1,3)").empty());
        rig.step_ms(1500u);
        PCHECK(!rig.slots.slot(0).output_on && rig.slots.slot(1).output_on &&
               !rig.slots.slot(2).output_on);
        PCHECK(rig.send_cmd("OUTP OFF,(@1:3)").empty());
        rig.step_ms(1200u);
        PCHECK(!rig.slots.slot(1).output_on);

        // *SAV 0 preserves custom preset name
        PCHECK(rig.send_cmd("{\"id\":10,\"cmd\":\"preset_save\",\"slot\":0,\"name\":\"MYBENCH\"}")
                   .find("\"ok\":true") != std::string::npos);
        PCHECK(rig.send_cmd("*SAV 0").empty());
        PCHECK(std::string_view(rig.cfg.preset(0u)->name) == "MYBENCH");
    }
}

void test_ndjson_slot_swap() {
    TestRig rig;
    seq::SequenceEngine seq_eng;
    seq_eng.init(rig.slots);
    rig.proto.attach_sequence(seq_eng);

    // Info advertises slot_swap capability
    const std::string info_r = rig.send_cmd("{\"id\":1,\"cmd\":\"info\"}");
    PCHECK(info_r.find("\"slot_swap\"") != std::string::npos);

    // 1. Refused with BUSY while outputs are ON
    PCHECK(rig.slots.any_output_on());
    const std::string r_on = rig.send_cmd("{\"id\":2,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}");
    PCHECK(r_on.find("\"ok\":false") != std::string::npos);
    PCHECK(r_on.find("BUSY") != std::string::npos);

    // Turn all outputs OFF
    PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"all_off\"}").find("\"ok\":true") != std::string::npos);
    rig.step_ms(1500u);
    PCHECK(!rig.slots.any_output_on());

    // 2. Strict allowlist: unknown key (e.g. RF addr injection), duplicate key, same ch, out-of-range
    PCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3,\"addr\":\"4b:aa:43:ee:e1\"}")
               .find("INVALID_ARG") != std::string::npos);
    PCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_a\":2,\"ch_b\":3}")
               .find("INVALID_ARG") != std::string::npos);
    PCHECK(rig.send_cmd("{\"id\":6,\"cmd\":\"slot_swap\",\"ch_a\":2,\"ch_b\":2}")
               .find("INVALID_ARG") != std::string::npos);
    PCHECK(rig.send_cmd("{\"id\":7,\"cmd\":\"slot_swap\",\"ch_a\":0,\"ch_b\":3}")
               .find("INVALID_ARG") != std::string::npos);
    PCHECK(rig.send_cmd("{\"id\":8,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":7}")
               .find("INVALID_ARG") != std::string::npos);

    // 3. Refused when remote_locked()
    rig.slots.set_remote_locked(true);
    PCHECK(rig.send_cmd("{\"id\":9,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}")
               .find("REMOTE_LOCKED") != std::string::npos);
    rig.slots.set_remote_locked(false);

    // 4. Refused when a sequence is Running OR Paused
    PCHECK(seq_eng.append_step(2u, seq::Step{5000u, 1000u, 5000u, 0u, 0u, {}}) == seq::SeqError::None);
    PCHECK(seq_eng.start(2u, rig.now_ms, true) == seq::SeqError::None);
    PCHECK(rig.send_cmd("{\"id\":10,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}")
               .find("BUSY") != std::string::npos);
    PCHECK(seq_eng.pause(2u, rig.now_ms) == seq::SeqError::None);
    PCHECK(rig.send_cmd("{\"id\":11,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}")
               .find("BUSY") != std::string::npos);
    PCHECK(seq_eng.stop(2u) == seq::SeqError::None);
    rig.step_ms(800u);

    // 5. Refused when target slot is tripped or any slot has force_off_latched
    rig.slots.slot_mut(2u).trip_reason = radio::TripReason::Ocp;
    PCHECK(rig.send_cmd("{\"id\":12,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}")
               .find("TRIPPED") != std::string::npos);
    rig.slots.slot_mut(2u).trip_reason = radio::TripReason::None;

    rig.slots.slot_mut(3u).force_off_latched = true;
    PCHECK(rig.send_cmd("{\"id\":13,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}")
               .find("BUSY") != std::string::npos);
    rig.slots.slot_mut(3u).force_off_latched = false;

    // 6. Succeeds when safe & idle, does NOT auto-write flash until explicit save!
    const uint32_t seq_before = rig.cfg.config().seq;
    const std::string r_ok = rig.send_cmd("{\"id\":14,\"cmd\":\"slot_swap\",\"ch_a\":1,\"ch_b\":3}");
    PCHECK(r_ok.find("\"id\":14") != std::string::npos);
    PCHECK(r_ok.find("\"ok\":true") != std::string::npos);
    PCHECK(rig.cfg.config().seq == seq_before);  // Must NOT auto-write flash!
    PCHECK(rig.slots.slot(0u).type == radio::ModuleType::P906 && rig.slots.slot(0u).wire_slot == 2u);
    PCHECK(rig.slots.slot(2u).type == radio::ModuleType::P905 && rig.slots.slot(2u).wire_slot == 0u);
    PCHECK(rig.cfg.pairing_mode(0u) == config::PairingOverrideMode::Paired);
    PCHECK(rig.cfg.pairing_mode(2u) == config::PairingOverrideMode::Paired);

    // Explicit save persists swapped mapping + wire_slot to ping-pong flash!
    const std::string r_save = rig.send_cmd("{\"id\":15,\"cmd\":\"save\"}");
    PCHECK(r_save.find("\"ok\":true") != std::string::npos);
    PCHECK(rig.cfg.config().seq == seq_before + 1u);

    config::ConfigManager reload_cfg;
    PCHECK(reload_cfg.load(rig.cfg_store));
    PCHECK(reload_cfg.config().pairing[0].wire_slot_plus_1 == 3u);
    PCHECK(reload_cfg.config().pairing[2].wire_slot_plus_1 == 1u);
}

void test_recheck_proto_remediations() {
    // 1. RECHECK #2: USB factory_reset_config refused while outputs are ON, force_off_latched,
    //    ConfirmState::Pending, pairing paused, or sequence active (even with NO soft limits)!
    {
        TestRig rig;
        seq::SequenceEngine seq_eng;
        seq_eng.init(rig.slots);
        rig.proto.attach_sequence(seq_eng);
        // Apply a front-panel pairing override on slot 0 (no soft limits set!)
        const uint8_t custom_addr[5] = {0x11u, 0x22u, 0x33u, 0x44u, 0x55u};
        const uint8_t custom_uid[4] = {0xAAu, 0xBBu, 0xCCu, 0xDDu};
        rig.cfg.set_pairing_override(0u, custom_addr, 35u, custom_uid, radio::ModuleType::P905, 0u, 0u);
        PCHECK(rig.cfg.save(rig.cfg_store));

        // CH1/CH2 are ON -> MUST refuse with OUTPUT_ON!
        PCHECK(rig.slots.any_output_on());
        const std::string r_on = rig.send_cmd("{\"id\":1,\"cmd\":\"factory_reset_config\"}");
        PCHECK(r_on.find("\"ok\":false") != std::string::npos);
        PCHECK(r_on.find("OUTPUT_ON") != std::string::npos);

        // Turn all outputs OFF and let confirm settle.
        PCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"all_off\"}").find("\"ok\":true") != std::string::npos);
        rig.step_ms(1200u);
        PCHECK(!rig.slots.any_output_on());

        // force_off_latched -> refused with BUSY!
        rig.slots.slot_mut(0u).force_off_latched = true;
        PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"factory_reset_config\"}")
                   .find("BUSY") != std::string::npos);
        rig.slots.slot_mut(0u).force_off_latched = false;

        // ConfirmState::Pending -> refused with BUSY!
        rig.slots.slot_mut(0u).confirm_state = radio::ConfirmState::Pending;
        PCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"factory_reset_config\"}")
                   .find("BUSY") != std::string::npos);
        rig.slots.slot_mut(0u).confirm_state = radio::ConfirmState::Confirmed;

        // Pairing paused -> refused with BUSY!
        rig.slots.set_paused(true);
        PCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"factory_reset_config\"}")
                   .find("BUSY") != std::string::npos);
        rig.slots.set_paused(false);

        // Active (paused) sequence -> refused with BUSY!
        PCHECK(seq_eng.append_step(0u, seq::Step{5000u, 1000u, 5000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        PCHECK(seq_eng.start(0u, rig.now_ms, /*from_host=*/false) == seq::SeqError::None);
        PCHECK(seq_eng.pause(0u, rig.now_ms) == seq::SeqError::None);
        rig.step_ms(600u);
        PCHECK(!rig.slots.any_output_on());
        PCHECK(rig.send_cmd("{\"id\":6,\"cmd\":\"factory_reset_config\"}")
                   .find("BUSY") != std::string::npos);
        PCHECK(seq_eng.stop(0u) == seq::SeqError::None);
        rig.step_ms(600u);

        // Once completely idle, OFF, unpaused, no sequences, no soft limits -> succeeds!
        PCHECK(rig.send_cmd("{\"id\":7,\"cmd\":\"factory_reset_config\"}")
                   .find("\"ok\":true") != std::string::npos);
    }

    // 2. RECHECK #7: Stalled USB TX (host not reading) AND pending *OPC? MUST NEVER block
    //    OUTP OFF, OUTP:ALL OFF, all_off, *RST, ABOR, or watchdog ping!
    {
        sim::MockRadioSim mock_radio;
        sim::MockUsbSerial mock_usb;
        sim::MockConfigStore cfg_store;
        config::ConfigManager cfg;
        radio::SlotManager slots;
        proto::ProtoEngine proto;
        seq::SequenceEngine seq_eng;

        ThrottledUsbWrapper throttle{&mock_usb, /*max_write_per_call=*/0u};  // TX completely stalled!
        auto radio_drv = mock_radio.radio_driver();
        auto pair_src = mock_radio.pairing_source();
        auto usb_drv = throttle.usb_serial();
        auto store_hal = cfg_store.config_store();
        slots.init(pair_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        seq_eng.init(slots);
        proto.init(usb_drv, slots, 0x4BAA43EEu, cfg, store_hal);
        proto.attach_sequence(seq_eng);

        uint32_t now = 0u;
        auto step = [&](uint32_t ms) {
            for (uint32_t t = 0; t < ms; t += 10u) {
                now += 10u;
                slots.tick(now);
                seq_eng.tick(now);
                proto.tick(now);
            }
        };
        step(1500u);
        PCHECK(mock_radio.module(0u).output_on && mock_radio.module(1u).output_on);

        // 2a. Stall TX with STAT:JSON? (0 bytes/call!), then send OUTP OFF,(@1) on its own line.
        mock_usb.inject_rx("STAT:JSON?\n");
        step(50u);
        mock_usb.inject_rx("OUTP OFF,(@1)\n");
        step(1200u);
        PCHECK(!mock_radio.module(0u).output_on);  // CH1 turned OFF while TX is STILL stalled!

        // 2b. While TX is STILL stalled, send NDJSON all_off -> CH2 & CH4 turn OFF immediately!
        mock_usb.inject_rx("{\"id\":99,\"cmd\":\"all_off\"}\n");
        step(1200u);
        PCHECK(!mock_radio.module(1u).output_on);
        PCHECK(!mock_radio.module(3u).output_on);

        // Unstall TX and verify STAT:JSON? completes cleanly without corruption.
        throttle.max_write_per_call = 64u;
        step(1000u);
        const std::string drained = mock_usb.drain_tx();
        PCHECK(drained.find("\"slots\":[") != std::string::npos);

        // 2c. Pending *OPC? (slot ignoring control writes) MUST NOT block all_off or wdog_ping!
        mock_usb.inject_rx("OUTP ON,(@1)\n");
        step(1000u);
        PCHECK(mock_radio.module(0u).output_on);
        mock_usb.inject_rx("{\"id\":10,\"cmd\":\"watchdog\",\"timeout_ms\":500}\n");
        step(50u);
        (void)mock_usb.drain_tx();

        mock_radio.set_slot_ignore_ctrl(2u, true);
        mock_usb.inject_rx("VOLT 7.0,(@3);*OPC?\n");
        step(100u);
        PCHECK(slots.any_pending());
        PCHECK(mock_usb.drain_tx().empty());  // *OPC? is pending!

        // While *OPC? is pending, send wdog_ping at 250 ms -> watchdog must NOT trip!
        step(200u);
        mock_usb.inject_rx("{\"id\":11,\"cmd\":\"wdog_ping\"}\n");
        step(300u);
        PCHECK(!proto.watchdog_tripped());

        // While *OPC? is STILL pending, send OUTP:ALL OFF -> CH1 MUST turn OFF immediately!
        mock_usb.inject_rx("OUTP:ALL OFF\n");
        step(1000u);
        PCHECK(!mock_radio.module(0u).output_on);
        mock_radio.set_slot_ignore_ctrl(2u, false);
        step(1500u);
        (void)mock_usb.drain_tx();
    }

    // 3. RECHECK #8: Read-only queries MUST NOT feed host watchdog; explicit wdog_ping /
    //    SYST:WDOG:FEED DO feed; remote_locked blocks disarming armed watchdog!
    {
        TestRig rig;
        PCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"set\",\"ch\":3,\"on\":true}")
                   .find("\"ok\":true") != std::string::npos);
        rig.step_ms(1000u);
        PCHECK(rig.slots.slot(2u).output_on);

        // Arm 500 ms watchdog, then hammer read-only queries every 150 ms for 800 ms -> MUST TRIP!
        PCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"watchdog\",\"timeout_ms\":500}")
                   .find("\"ok\":true") != std::string::npos);
        for (int i = 0; i < 6; ++i) {
            rig.step_ms(150u);
            (void)rig.send_cmd("{\"id\":10,\"cmd\":\"status\"}");
            (void)rig.send_cmd("{\"id\":11,\"cmd\":\"info\"}");
            (void)rig.send_cmd("*IDN?");
            (void)rig.send_cmd("MEAS:VOLT? (@3)");
            (void)rig.send_cmd("SYST:ERR?");
        }
        rig.step_ms(1000u);
        PCHECK(rig.proto.watchdog_tripped());
        PCHECK(!rig.slots.slot(2u).output_on);

        // Disarm while bringing CH3 back ON, then arm 500 ms watchdog and feed via wdog_ping & SYST:WDOG:FEED -> stays ON!
        PCHECK(rig.send_cmd("{\"id\":20,\"cmd\":\"watchdog\",\"timeout_ms\":0}")
                   .find("\"ok\":true") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"set\",\"ch\":3,\"on\":true}")
                   .find("\"ok\":true") != std::string::npos);
        rig.step_ms(1000u);
        PCHECK(rig.slots.slot(2u).output_on);
        PCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"watchdog\",\"timeout_ms\":500}")
                   .find("\"ok\":true") != std::string::npos);
        rig.step_ms(300u);
        PCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"wdog_ping\"}").find("\"ok\":true") !=
               std::string::npos);
        rig.step_ms(300u);
        PCHECK(rig.send_cmd("SYST:WDOG:FEED").empty());
        rig.step_ms(300u);
        PCHECK(!rig.proto.watchdog_tripped());
        PCHECK(rig.slots.slot(2u).output_on);

        // Under remote_locked(), disarming or loosening armed watchdog is refused; wdog_ping still works!
        rig.slots.set_remote_locked(true);
        PCHECK(rig.send_cmd("{\"id\":6,\"cmd\":\"watchdog\",\"timeout_ms\":0}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":7,\"cmd\":\"watchdog\",\"timeout_ms\":5000}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        PCHECK(rig.send_cmd("{\"id\":8,\"cmd\":\"wdog_ping\"}").find("\"ok\":true") !=
               std::string::npos);
        PCHECK(rig.proto.is_watchdog_armed());
        rig.slots.set_remote_locked(false);
        PCHECK(rig.send_cmd("{\"id\":9,\"cmd\":\"watchdog\",\"timeout_ms\":0}")
                   .find("\"ok\":true") != std::string::npos);
    }

    // 4. OUTP OFF,(@1,9) reports -222 AND still turns valid CH1 OFF; ABOR (@1,2) aborts both!
    {
        TestRig rig;
        seq::SequenceEngine seq_eng;
        seq_eng.init(rig.slots);
        rig.proto.attach_sequence(seq_eng);
        PCHECK(rig.slots.slot(0u).output_on);

        PCHECK(rig.send_cmd("OUTP OFF,(@1,9)").empty());
        const std::string err = rig.send_cmd("SYST:ERR?");
        PCHECK(err.find("-222") != std::string::npos);
        rig.step_ms(1000u);
        PCHECK(!rig.slots.slot(0u).output_on);  // Valid CH1 still turned OFF!

        // Start sequences on CH1 and CH2, then abort BOTH with ABOR (@1,2)!
        PCHECK(seq_eng.append_step(0u, seq::Step{5000u, 1000u, 5000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        PCHECK(seq_eng.append_step(1u, seq::Step{5000u, 1000u, 5000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        PCHECK(rig.send_cmd("INIT (@1,2)").empty());
        PCHECK(seq_eng.channel(0u).state == seq::State::Running);
        PCHECK(seq_eng.channel(1u).state == seq::State::Running);
        PCHECK(rig.send_cmd("ABOR (@1,2)").empty());
        PCHECK(seq_eng.channel(0u).state == seq::State::Aborted);
        PCHECK(seq_eng.channel(1u).state == seq::State::Aborted);
    }
}

}  // namespace

int run_proto_tests() {
    g_proto_failures = 0;
    test_fixed_parse();
    test_scpi_end_to_end();
    test_ndjson_control_limits_cal_trim();
    test_watchdog_stream_and_safety();
    test_m3_presets_groups_and_config_proto();
    test_safety_remediation_proto();
    test_ndjson_slot_swap();
    test_recheck_proto_remediations();
    return g_proto_failures;
}
