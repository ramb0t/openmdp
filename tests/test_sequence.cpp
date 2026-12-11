// SPDX-License-Identifier: MIT
// OpenMDP — Host C++20 unit & integration tests for List / Sequence Mode
// (state machine, repeat loops, pause/resume, hard/soft limits, RF/fault/timeout
// safe-OFF invariants, L1060 CC mode, and SCPI + NDJSON protocol handlers).

#include "app/sequence.hpp"
#include "config/config_store.hpp"
#include "proto/proto_engine.hpp"
#include "radio/slot_manager.hpp"
#include "sim/mock_config.hpp"
#include "sim/mock_radio.hpp"
#include "sim/mock_usb.hpp"

#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

namespace {

int g_seq_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        ++g_seq_failures;
    }
}

#define SCHECK(expr) check_impl(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

struct SeqTestRig {
    sim::MockRadioSim mock_radio;
    sim::MockUsbSerial mock_usb;
    sim::MockConfigStore mock_cfg;
    hal::RadioDriver radio_drv{};
    hal::PairingSource pairing_src{};
    hal::UsbSerial usb_drv{};
    hal::ConfigStore cfg_store{};
    radio::SlotManager slots;
    config::ConfigManager cfg;
    seq::SequenceEngine seq_eng;
    proto::ProtoEngine proto;
    uint32_t now_ms = 0;

    SeqTestRig() {
        radio_drv = mock_radio.radio_driver();
        pairing_src = mock_radio.pairing_source();
        usb_drv = mock_usb.usb_serial();
        cfg_store = mock_cfg.config_store();
        slots.init(pairing_src, 0x4BAA43EEu, radio_drv, /*read_only=*/false);
        (void)cfg.load(cfg_store);
        seq_eng.init(slots);
        proto.init(usb_drv, slots, 0x4BAA43EEu, cfg, cfg_store);
        proto.attach_sequence(seq_eng);
        step_ms(2000u);  // Bring all 4 simulated channels online
    }

    void step_ms(uint32_t total_ms, uint32_t dt = 10u) {
        const uint32_t target = now_ms + total_ms;
        while (now_ms < target) {
            now_ms += dt;
            slots.tick(now_ms);
            seq_eng.tick(now_ms);
            proto.tick(now_ms);
        }
    }

    std::string send_cmd(std::string_view line) {
        (void)mock_usb.drain_tx();
        mock_usb.inject_rx(line);
        mock_usb.inject_rx("\n");
        for (int i = 0; i < 64; ++i) {
            proto.tick(now_ms);
        }
        std::string resp = mock_usb.drain_tx();
        while (!resp.empty() && (resp.back() == '\n' || resp.back() == '\r')) {
            resp.pop_back();
        }
        return resp;
    }
};

void test_basic_finite_sequence_and_safe_off() {
    SeqTestRig rig;

    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{3300u, 1000u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1200u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{9000u, 800u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.set_repeat(0u, 2u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.channel(0u).step_count == 3u);

    // Start sequence
    SCHECK(rig.seq_eng.start(0u, rig.now_ms, /*from_host=*/false) == seq::SeqError::None);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
    SCHECK(rig.seq_eng.any_running());

    // Wait for step 0 confirmation
    bool saw_step0 = false;
    bool saw_step1 = false;
    bool saw_step2 = false;
    for (int i = 0; i < 600; ++i) {
        rig.step_ms(10u, 10u);
        const auto& cs = rig.seq_eng.channel(0u);
        const auto& s = rig.slots.slot(0u);
        if (cs.state == seq::State::Running && cs.phase == seq::StepPhase::Dwelling) {
            if (cs.current_step == 0u && s.set_mv == 3300u && s.set_ma == 1000u && s.output_on) {
                saw_step0 = true;
            }
            if (cs.current_step == 1u && s.set_mv == 5000u && s.set_ma == 1200u && s.output_on) {
                saw_step1 = true;
            }
            if (cs.current_step == 2u && s.set_mv == 9000u && s.set_ma == 800u && s.output_on) {
                saw_step2 = true;
            }
        }
        if (cs.state == seq::State::Completed) {
            break;
        }
    }

    SCHECK(saw_step0);
    SCHECK(saw_step1);
    SCHECK(saw_step2);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Completed);
    SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::Completed);
    SCHECK(rig.seq_eng.channel(0u).completed_loops == 2u);

    // Confirm safe output-OFF settled over RF
    rig.step_ms(500u);
    SCHECK(!rig.slots.slot(0u).output_on);
    SCHECK(!rig.seq_eng.any_running());
}

void test_infinite_loop_pause_resume_stop_and_rest_step() {
    SeqTestRig rig;

    // Pulse train with pure OFF rest step (0V/0A/OFF)
    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 250u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{0u, 0u, 150u, 0u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.set_repeat(0u, 0u) == seq::SeqError::None);  // Infinite loop

    SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);

    // Editing while running MUST be rejected with Busy
    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::Busy);
    SCHECK(rig.seq_eng.set_repeat(0u, 1u) == seq::SeqError::Busy);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{3300u, 500u, 100u, 1u, 0u, {}}) ==
           seq::SeqError::Busy);

    // Run until at least 2 loops complete and step 0 is dwelling again
    bool saw_off_step = false;
    for (int i = 0; i < 600; ++i) {
        rig.step_ms(10u, 10u);
        const auto& cs = rig.seq_eng.channel(0u);
        if (cs.current_step == 1u && cs.phase == seq::StepPhase::Dwelling &&
            !rig.slots.slot(0u).output_on) {
            saw_off_step = true;
        }
        if (cs.completed_loops >= 2u && cs.current_step == 0u &&
            cs.phase == seq::StepPhase::Dwelling) {
            break;
        }
    }
    SCHECK(saw_off_step);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
    SCHECK(rig.seq_eng.channel(0u).completed_loops >= 2u);
    SCHECK(rig.slots.slot(0u).output_on);

    // Pause -> output immediately forced OFF!
    SCHECK(rig.seq_eng.pause(0u, rig.now_ms) == seq::SeqError::None);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Paused);
    rig.step_ms(500u);
    SCHECK(!rig.slots.slot(0u).output_on);
    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::Busy);  // Still busy while paused

    // Resume -> output re-enabled and continues looping
    SCHECK(rig.seq_eng.resume(0u, rig.now_ms) == seq::SeqError::None);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
    rig.step_ms(400u);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);

    // Stop -> Aborted + output forced OFF
    SCHECK(rig.seq_eng.stop(0u, seq::StopReason::UserStop) == seq::SeqError::None);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
    SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::UserStop);
    rig.step_ms(500u);
    SCHECK(!rig.slots.slot(0u).output_on);
}

void test_hard_and_soft_limit_enforcement() {
    SeqTestRig rig;
    rig.slots.request_all_off();
    rig.step_ms(500u);
    SCHECK(!rig.slots.slot(0u).output_on);

    // P905 (CH1) hard max is 30000 mV / 5000 mA
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{31000u, 1000u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::LimitExceeded);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 6000u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::LimitExceeded);
    // Dwell bounds
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 49u, 1u, 0u, {}}) ==
           seq::SeqError::InvalidDwell);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, seq::kMaxDwellMs + 1u, 1u, 0u, {}}) ==
           seq::SeqError::InvalidDwell);

    // Soft limits enforced at load time
    SCHECK(rig.slots.set_soft_limits(0u, 10000u, 2000u, 15000u) == radio::ControlError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{12000u, 1000u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::LimitExceeded);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 2500u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::LimitExceeded);
    // 10V * 2A = 20W > 15W soft power limit
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{10000u, 2000u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::LimitExceeded);

    // Atomic pre-start check: load valid steps, then tighten soft limit before start()
    SCHECK(rig.slots.set_soft_limits(0u, 0u, 0u, 0u) == radio::ControlError::None);
    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{3300u, 1000u, 500u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{15000u, 1000u, 500u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.slots.set_soft_limit_mv(0u, 12000u) == radio::ControlError::None);
    SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::LimitExceeded);
    SCHECK(!rig.slots.slot(0u).output_on);
    SCHECK(rig.seq_eng.channel(0u).state != seq::State::Running);

    // Mid-run soft-limit lowering immediately faults and forces output OFF!
    SCHECK(rig.slots.set_soft_limit_mv(0u, 20000u) == radio::ControlError::None);
    SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
    rig.step_ms(300u);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
    SCHECK(rig.slots.slot(0u).output_on);

    SCHECK(rig.slots.set_soft_limit_mv(0u, 2000u) == radio::ControlError::None);
    rig.step_ms(50u);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
    SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::LimitExceeded);
    rig.step_ms(400u);
    SCHECK(!rig.slots.slot(0u).output_on);
}

void test_safety_faults_and_aborts() {
    // 1. RF Offline mid-sequence -> Faulted(RfOffline) + desired OFF
    {
        SeqTestRig rig;
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 2000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
        rig.step_ms(400u);
        SCHECK(rig.slots.slot(0u).output_on);

        rig.mock_radio.set_slot_online(0u, false);
        rig.step_ms(4000u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::RfOffline);
        SCHECK(!rig.slots.slot(0u).desired_on);
    }

    // 2. Channel locked mid-sequence -> Faulted(ChannelLocked) + output OFF
    {
        SeqTestRig rig;
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 2000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
        rig.step_ms(400u);
        SCHECK(rig.slots.slot(0u).output_on);

        rig.mock_radio.set_slot_locked(0u, true);
        rig.step_ms(500u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::ChannelLocked);
        SCHECK(!rig.slots.slot(0u).output_on);
    }

    // 3. Module error flag mid-sequence -> Faulted(ModuleError) + output OFF
    {
        SeqTestRig rig;
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 2000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
        rig.step_ms(400u);
        SCHECK(rig.slots.slot(0u).output_on);

        rig.mock_radio.set_slot_error(0u, 0x02u);
        rig.step_ms(500u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::ModuleError);
        SCHECK(!rig.slots.slot(0u).output_on);
    }

    // 4. Confirmation timeout -> Faulted(ConfirmTimeout) + desired OFF
    {
        SeqTestRig rig;
        rig.mock_radio.set_slot_ignore_ctrl(0u, true);
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 500u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
        rig.step_ms(4000u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::ConfirmTimeout);
        SCHECK(!rig.slots.slot(0u).desired_on);
    }

    // 5. Host watchdog aborts host-started sequence + turns output OFF
    {
        SeqTestRig rig;
        SCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"watchdog\",\"timeout_ms\":400}")
                   .find("\"ok\":true") != std::string::npos);
        SCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"seq_step\",\"ch\":1,\"v_mv\":5000,\"i_ma\":1000,\"dwell_ms\":5000}")
                   .find("\"ok\":true") != std::string::npos);
        SCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"seq_start\",\"ch\":1}")
                   .find("\"RUNNING\"") != std::string::npos);
        rig.step_ms(250u);
        SCHECK(rig.slots.slot(0u).output_on);
        // Stay silent past watchdog timeout
        rig.step_ms(500u);
        SCHECK(rig.proto.watchdog_tripped());
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::Watchdog);
        rig.step_ms(400u);
        SCHECK(!rig.slots.slot(0u).output_on);
    }

    // 6. RECHECK: Sequence started on front panel, paused, then resumed over USB MUST be
    //    tracked by the host watchdog (aborted + output OFF on watchdog trip)!
    {
        SeqTestRig rig;
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 5000u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        // Start on front panel (from_host=false), then pause.
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, /*from_host=*/false) == seq::SeqError::None);
        SCHECK(!rig.seq_eng.channel(0u).started_by_host);
        SCHECK(rig.seq_eng.pause(0u, rig.now_ms) == seq::SeqError::None);
        rig.step_ms(400u);

        // Arm host watchdog and resume via USB seq_resume -> started_by_host MUST become true!
        SCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"watchdog\",\"timeout_ms\":400}")
                   .find("\"ok\":true") != std::string::npos);
        SCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"seq_resume\",\"ch\":1}")
                   .find("\"RUNNING\"") != std::string::npos);
        SCHECK(rig.seq_eng.channel(0u).started_by_host);
        rig.step_ms(250u);
        SCHECK(rig.slots.slot(0u).output_on);

        // Stay silent past watchdog timeout -> sequence aborts with Watchdog and output turns OFF!
        rig.step_ms(500u);
        SCHECK(rig.proto.watchdog_tripped());
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::Watchdog);
        rig.step_ms(400u);
        SCHECK(!rig.slots.slot(0u).output_on);
    }
}

void test_capacity_and_l1060_load_sequence() {
    SeqTestRig rig;

    // Fill all kMaxSteps (32); 33rd step must return TableFull
    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::None);
    for (uint8_t i = 0; i < seq::kMaxSteps; ++i) {
        SCHECK(rig.seq_eng.append_step(
                   0u, seq::Step{static_cast<uint16_t>(1000u + i * 100u), 500u, 100u, 1u, 0u, {}}) ==
               seq::SeqError::None);
    }
    SCHECK(rig.seq_eng.channel(0u).step_count == seq::kMaxSteps);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 500u, 100u, 1u, 0u, {}}) ==
           seq::SeqError::TableFull);

    // L1060 (CH4, slot 3) defaults to CR in MockRadioSim -> rejected with Unsupported
    SCHECK(rig.seq_eng.append_step(3u, seq::Step{0u, 500u, 200u, 1u, 0u, {}}) ==
           seq::SeqError::Unsupported);

    // Switch L1060 to CC mode: MUST be refused while output is ON, then succeed when OFF!
    radio::SetRequest mode_req{};
    mode_req.has_mode = true;
    mode_req.mode = radio::LoadMode::CC;
    SCHECK(rig.slots.slot(3u).output_on);
    SCHECK(rig.slots.request_set(3u, mode_req, false) == radio::ControlError::Unsupported);
    mode_req.has_on = true;
    mode_req.on = false;
    SCHECK(rig.slots.request_set(3u, mode_req, false) == radio::ControlError::None);
    rig.step_ms(1200u);
    SCHECK(!rig.slots.slot(3u).output_on);
    SCHECK(rig.slots.slot(3u).load_mode == radio::LoadMode::CC);

    SCHECK(rig.seq_eng.append_step(3u, seq::Step{0u, 500u, 150u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(3u, seq::Step{0u, 1500u, 150u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.start(3u, rig.now_ms, false) == seq::SeqError::None);

    bool saw_1500ma = false;
    for (int i = 0; i < 400; ++i) {
        rig.step_ms(10u, 10u);
        if (rig.slots.slot(3u).output_on && rig.slots.slot(3u).set_ma == 1500u) {
            saw_1500ma = true;
        }
        if (rig.seq_eng.channel(3u).state == seq::State::Completed) {
            break;
        }
    }
    SCHECK(saw_1500ma);
    SCHECK(rig.seq_eng.channel(3u).state == seq::State::Completed);
    rig.step_ms(500u);
    SCHECK(!rig.slots.slot(3u).output_on);
}

void test_scpi_and_ndjson_sequence_protocol() {
    SeqTestRig rig;

    // Verify "sequence" capability advertised in NDJSON info
    const std::string info = rig.send_cmd("{\"id\":1,\"cmd\":\"info\"}");
    SCHECK(info.find("\"sequence\"") != std::string::npos);

    // SCPI LIST:* workflow on CH2
    SCHECK(rig.send_cmd("INST:NSEL 2").empty());
    SCHECK(rig.send_cmd("LIST:CLE").empty());
    SCHECK(rig.send_cmd("LIST:VOLT?").find("NONE") != std::string::npos);
    SCHECK(rig.send_cmd("LIST:VOLT 3.3,5.0,7.5").empty());
    SCHECK(rig.send_cmd("LIST:CURR 1.0").empty());  // Broadcast to all 3 steps
    SCHECK(rig.send_cmd("LIST:DWEL 0.15,200ms,0.15s").empty());
    SCHECK(rig.send_cmd("LIST:COUN 1").empty());
    SCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");

    SCHECK(rig.send_cmd("LIST:POIN?") == "3");
    SCHECK(rig.send_cmd("LIST:VOLT?") == "3.300,5.000,7.500");
    SCHECK(rig.send_cmd("LIST:CURR?") == "1.000,1.000,1.000");
    SCHECK(rig.send_cmd("LIST:DWEL?") == "0.150,0.200,0.150");
    SCHECK(rig.send_cmd("LIST:COUN?") == "1");

    // Start via SCPI INIT
    SCHECK(rig.send_cmd("INIT").empty());
    SCHECK(rig.send_cmd("SYST:ERR?") == "0,\"No error\"");
    const std::string st_run = rig.send_cmd("LIST:STAT?");
    SCHECK(st_run.rfind("RUNNING,", 0) == 0);

    // Pause / Resume / Abort via SCPI
    SCHECK(rig.send_cmd("LIST:PAUS").empty());
    SCHECK(rig.send_cmd("LIST:STAT?").rfind("PAUSED,", 0) == 0);
    SCHECK(rig.send_cmd("LIST:CONT").empty());
    SCHECK(rig.send_cmd("LIST:STAT?").rfind("RUNNING,", 0) == 0);
    SCHECK(rig.send_cmd("ABOR").empty());
    SCHECK(rig.send_cmd("LIST:STAT?").rfind("ABORTED,", 0) == 0);
    rig.step_ms(400u);
    SCHECK(!rig.slots.slot(1u).output_on);

    // NDJSON seq_* workflow on CH3 (P906)
    SCHECK(rig.send_cmd("{\"id\":10,\"cmd\":\"seq_clear\",\"ch\":3}")
               .find("\"ok\":true") != std::string::npos);
    SCHECK(rig.send_cmd("{\"id\":11,\"cmd\":\"seq_step\",\"ch\":3,\"v_mv\":4000,\"i_ma\":1000,\"dwell_ms\":150}")
               .find("\"count\":1") != std::string::npos);
    SCHECK(rig.send_cmd("{\"id\":12,\"cmd\":\"seq_step\",\"ch\":3,\"v_mv\":8000,\"i_ma\":1500,\"dwell_ms\":150}")
               .find("\"count\":2") != std::string::npos);
    SCHECK(rig.send_cmd("{\"id\":13,\"cmd\":\"seq_config\",\"ch\":3,\"repeat\":1}")
               .find("\"repeat\":1") != std::string::npos);

    const std::string steps_json = rig.send_cmd("{\"id\":14,\"cmd\":\"seq_steps\",\"ch\":3}");
    SCHECK(steps_json.find("\"ok\":true") != std::string::npos);
    SCHECK(steps_json.find("\"v_mv\":4000") != std::string::npos);
    SCHECK(steps_json.find("\"v_mv\":8000") != std::string::npos);

    SCHECK(rig.send_cmd("{\"id\":15,\"cmd\":\"seq_start\",\"ch\":3}")
               .find("\"RUNNING\"") != std::string::npos);

    // Multi-channel seq_status without "ch"
    const std::string all_st = rig.send_cmd("{\"id\":16,\"cmd\":\"seq_status\"}");
    SCHECK(all_st.find("\"sequences\":[") != std::string::npos);
    SCHECK(all_st.find("\"RUNNING\"") != std::string::npos);

    // Run to completion
    for (int i = 0; i < 300; ++i) {
        rig.step_ms(10u, 10u);
        if (rig.seq_eng.channel(2u).state == seq::State::Completed) {
            break;
        }
    }
    const std::string done_st = rig.send_cmd("{\"id\":17,\"cmd\":\"seq_status\",\"ch\":3}");
    SCHECK(done_st.find("\"COMPLETED\"") != std::string::npos);
    rig.step_ms(400u);
    SCHECK(!rig.slots.slot(2u).output_on);

    // *RST aborts active sequence safely
    SCHECK(rig.send_cmd("{\"id\":18,\"cmd\":\"seq_start\",\"ch\":3}")
               .find("\"RUNNING\"") != std::string::npos);
    SCHECK(rig.send_cmd("*RST").empty());
    SCHECK(rig.seq_eng.channel(2u).state == seq::State::Aborted);
    SCHECK(rig.seq_eng.channel(2u).stop_reason == seq::StopReason::AllOff);
}

void test_preset_recall_and_group_off_abort_rest_step() {
    SeqTestRig rig;

    // Save preset 0 with CH1 at 3.30V / 1.00A
    SCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"set\",\"ch\":1,\"v_mv\":3300,\"i_ma\":1000,\"on\":false}")
               .find("\"ok\":true") != std::string::npos);
    rig.step_ms(600u);
    SCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"preset_save\",\"slot\":0,\"name\":\"SAFE3V3\"}")
               .find("\"ok\":true") != std::string::npos);

    // 1. NDJSON preset_load during an OFF/rest step MUST abort sequence and keep output OFF
    SCHECK(rig.seq_eng.clear(0u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{0u, 0u, 200u, 0u, 0u, {}}) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(0u, seq::Step{9000u, 1000u, 500u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.start(0u, rig.now_ms, /*from_host=*/true) == seq::SeqError::None);
    rig.step_ms(120u);  // Actively in rest step 0 (OFF)
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
    SCHECK(rig.seq_eng.channel(0u).current_step == 0u);

    SCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"preset_load\",\"slot\":0}")
               .find("\"ok\":true") != std::string::npos);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
    SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::AllOff);

    // Advance well past rest step 0 dwell: step 1 (9V ON) MUST NEVER fire!
    rig.step_ms(800u);
    SCHECK(!rig.slots.slot(0u).output_on);
    SCHECK(rig.slots.slot(0u).set_mv == 3300u);

    // 2. SCPI *RCL during rest step MUST also abort sequence and preserve preset
    SCHECK(rig.seq_eng.start(0u, rig.now_ms, /*from_host=*/true) == seq::SeqError::None);
    rig.step_ms(120u);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
    SCHECK(rig.send_cmd("*RCL 0").empty());
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
    SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::AllOff);
    rig.step_ms(800u);
    SCHECK(!rig.slots.slot(0u).output_on);
    SCHECK(rig.slots.slot(0u).set_mv == 3300u);

    // 3. NDJSON group_set on=false during rest step aborts ONLY masked channels (CH1+CH2),
    //    leaving unmasked CH3 running!
    SCHECK(rig.seq_eng.clear(1u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(1u, seq::Step{0u, 0u, 200u, 0u, 0u, {}}) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(1u, seq::Step{8000u, 1000u, 500u, 1u, 0u, {}}) ==
           seq::SeqError::None);
    SCHECK(rig.seq_eng.clear(2u) == seq::SeqError::None);
    SCHECK(rig.seq_eng.append_step(2u, seq::Step{5000u, 1000u, 1500u, 1u, 0u, {}}) ==
           seq::SeqError::None);

    SCHECK(rig.seq_eng.start(0u, rig.now_ms, true) == seq::SeqError::None);
    SCHECK(rig.seq_eng.start(1u, rig.now_ms, true) == seq::SeqError::None);
    SCHECK(rig.seq_eng.start(2u, rig.now_ms, true) == seq::SeqError::None);
    rig.step_ms(120u);

    SCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"group_set\",\"mask\":3,\"on\":false}")
               .find("\"ok\":true") != std::string::npos);
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
    SCHECK(rig.seq_eng.channel(1u).state == seq::State::Aborted);
    SCHECK(rig.seq_eng.channel(2u).state == seq::State::Running);  // Unmasked CH3 untouched

    rig.step_ms(600u);
    SCHECK(!rig.slots.slot(0u).output_on);
    SCHECK(!rig.slots.slot(1u).output_on);

    // 4. SCPI OUTP:SYNC OFF during rest step aborts masked channels
    SCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"group\",\"mask\":3,\"common_on\":true}")
               .find("\"ok\":true") != std::string::npos);
    SCHECK(rig.seq_eng.start(0u, rig.now_ms, true) == seq::SeqError::None);
    rig.step_ms(120u);
    SCHECK(rig.send_cmd("OUTP:SYNC OFF").empty());
    SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
    rig.step_ms(600u);
    SCHECK(!rig.slots.slot(0u).output_on);
}

void test_sequence_safety_remediation() {
    // S1: Post-cal_trim wire limits, P905 90 W hard power limit, and L1060 power limit
    {
        SeqTestRig rig;
        // Bounded -400 mV offset + 5000 mV soft limit: user 4800 mV -> wire 5200 mV -> LimitExceeded!
        SCHECK(rig.slots.set_soft_limits(0u, 5000u, 0u, 0u, false) == radio::ControlError::None);
        SCHECK(rig.slots.set_cal_trim(0u, radio::CalTrim{-400, 0, 0, 0}, false) ==
               radio::ControlError::None);
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{4800u, 1000u, 200u, 1u, 0u, {}}) ==
               seq::SeqError::LimitExceeded);
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{4400u, 1000u, 200u, 1u, 0u, {}}) ==
               seq::SeqError::None);

        // P905 hard 90 W power limit: 30 V * 4 A = 120 W > 90 W -> LimitExceeded!
        SCHECK(rig.seq_eng.append_step(1u, seq::Step{30000u, 4000u, 200u, 1u, 0u, {}}) ==
               seq::SeqError::LimitExceeded);
        SCHECK(rig.seq_eng.append_step(1u, seq::Step{30000u, 3000u, 200u, 1u, 0u, {}}) ==
               seq::SeqError::None);

        // L1060 (CH4) in CC mode with live 12 V terminal voltage: soft power limit 20 W
        // rejects 3 A step (12 V * 3 A = 36 W > 20 W) -> LimitExceeded!
        radio::SetRequest off_cc{};
        off_cc.has_on = true;
        off_cc.on = false;
        off_cc.has_mode = true;
        off_cc.mode = radio::LoadMode::CC;
        off_cc.has_i = true;
        off_cc.i_ma = 500u;
        SCHECK(rig.slots.request_set(3u, off_cc, false) == radio::ControlError::None);
        rig.step_ms(1000u);
        SCHECK(rig.slots.set_desired_output(3u, true) == radio::ControlError::None);
        rig.step_ms(800u);
        SCHECK(rig.slots.slot(3u).out_mv >= 10000u);
        SCHECK(rig.slots.set_soft_limits(3u, 0u, 0u, 20000u, false) == radio::ControlError::None);
        SCHECK(rig.seq_eng.append_step(3u, seq::Step{0u, 3000u, 200u, 1u, 0u, {}}) ==
               seq::SeqError::LimitExceeded);
    }

    // S2: ON->ON step transition MUST NEVER re-enable an externally turned-OFF module
    {
        SeqTestRig rig;
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{5000u, 1000u, 400u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        SCHECK(rig.seq_eng.append_step(0u, seq::Step{8000u, 1000u, 500u, 1u, 0u, {}}) ==
               seq::SeqError::None);
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
        rig.step_ms(300u);
        SCHECK(rig.slots.slot(0u).output_on);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);

        // External / front-panel OFF on the module itself during ON step
        rig.mock_radio.module(0u).output_on = false;
        rig.mock_radio.module(0u).psu_mode_byte = 0x00u;
        rig.step_ms(600u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::ModuleError);
        // Advance well past step 1 dwell -> output MUST stay OFF (never re-enabled!)
        rig.step_ms(1000u);
        SCHECK(!rig.mock_radio.module(0u).output_on);
        SCHECK(!rig.slots.slot(0u).output_on);
    }

    // S3: Remote Lock & Supervisory Trip integration + strict NDJSON key allowlist
    {
        SeqTestRig rig;
        // Unknown key in seq_step rejected
        SCHECK(rig.send_cmd("{\"id\":1,\"cmd\":\"seq_step\",\"ch\":1,\"v\":5000,\"dwell_ms\":200}")
                   .find("INVALID_ARG") != std::string::npos);

        SCHECK(rig.send_cmd("{\"id\":2,\"cmd\":\"seq_step\",\"ch\":1,\"v_mv\":5000,"
                            "\"i_ma\":1000,\"dwell_ms\":2000}")
                   .find("\"ok\":true") != std::string::npos);

        // Remote Lock blocks seq_start / seq_step / LIST:VOLT / INIT over USB
        rig.slots.set_remote_locked(true);
        SCHECK(rig.send_cmd("{\"id\":3,\"cmd\":\"seq_start\",\"ch\":1}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        SCHECK(rig.send_cmd("{\"id\":4,\"cmd\":\"seq_step\",\"ch\":1,\"v_mv\":6000,"
                            "\"i_ma\":1000,\"dwell_ms\":200}")
                   .find("REMOTE_LOCKED") != std::string::npos);
        SCHECK(rig.send_cmd("INST:NSEL 1").empty());
        SCHECK(rig.send_cmd("INIT").empty());
        SCHECK(rig.send_cmd("SYST:ERR?").find("-203") != std::string::npos);

        // Start from on-device panel while Remote Lock is active -> USB seq_stop / ABOR still allowed!
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, /*from_host=*/false) == seq::SeqError::None);
        rig.step_ms(300u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
        SCHECK(rig.send_cmd("{\"id\":5,\"cmd\":\"seq_stop\",\"ch\":1}")
                   .find("\"ok\":true") != std::string::npos);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Aborted);
        rig.slots.set_remote_locked(false);

        // Supervisory OTP trip immediately faults an active sequence with SupervisoryTrip
        SCHECK(rig.slots.set_trip_limits(0u, 450u, 0u, false) == radio::ControlError::None);
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::None);
        rig.step_ms(400u);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Running);
        SCHECK(rig.slots.slot(0u).output_on);

        rig.mock_radio.module(0u).temp_dc = 500u;
        rig.step_ms(1200u);
        SCHECK(rig.slots.slot(0u).trip_reason == radio::TripReason::Otp);
        SCHECK(rig.seq_eng.channel(0u).state == seq::State::Faulted);
        SCHECK(rig.seq_eng.channel(0u).stop_reason == seq::StopReason::SupervisoryTrip);
        SCHECK(!rig.slots.slot(0u).output_on);
        // Cannot restart while tripped
        SCHECK(rig.seq_eng.start(0u, rig.now_ms, false) == seq::SeqError::Tripped);
    }
}

}  // namespace

int run_sequence_tests() {
    g_seq_failures = 0;
    test_basic_finite_sequence_and_safe_off();
    test_infinite_loop_pause_resume_stop_and_rest_step();
    test_hard_and_soft_limit_enforcement();
    test_safety_faults_and_aborts();
    test_capacity_and_l1060_load_sequence();
    test_scpi_and_ndjson_sequence_protocol();
    test_preset_recall_and_group_off_abort_rest_step();
    test_sequence_safety_remediation();
    return g_seq_failures;
}
