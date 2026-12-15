// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room, zero-heap, zero-float dual SCPI + NDJSON protocol engine.
// Auto-dispatches on byte 0 of each incoming line:
//   '{'           -> NDJSON command handler
//   '*' or A-Z/a-z -> SCPI command handler

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "config/config_store.hpp"
#include "config/telemetry_log.hpp"
#include "hal/config_hal.hpp"
#include "hal/usb_hal.hpp"
#include "radio/slot_manager.hpp"

namespace seq {
class SequenceEngine;
enum class SeqError : uint8_t;
}  // namespace seq

namespace proto {

class ProtoEngine {
public:
    static constexpr size_t kRxLineBufSize = 256u;
    static constexpr size_t kDeferredRxBufSize = 512u;
    static constexpr size_t kTxBufSize = 512u;
    static constexpr uint8_t kErrQueueCap = 8u;
    static constexpr uint8_t kMaxStreamHz = 10u;
    static constexpr const char* kFwVersion = "0.4.0";

    // M2 compatibility overload (no persistent config store attached).
    void init(hal::UsbSerial& usb, radio::SlotManager& slots, uint32_t uid_hash) noexcept;

    // M3 full init with persistent ConfigManager and ConfigStore.
    void init(hal::UsbSerial& usb, radio::SlotManager& slots, uint32_t uid_hash,
              config::ConfigManager& cfg, hal::ConfigStore& store) noexcept;

    void attach_config(config::ConfigManager& cfg, hal::ConfigStore& store) noexcept {
        cfg_ = &cfg;
        store_ = &store;
    }

    void attach_telemetry_log(config::TelemetryLog* log) noexcept {
        log_ = log;
    }

    void attach_sequence(seq::SequenceEngine& seq) noexcept {
        seq_ = &seq;
    }

    // Non-blocking protocol poll: drains pending TX, consumes RX bytes, dispatches lines,
    // drives periodic NDJSON status streaming, and enforces the host watchdog timeout.
    void tick(uint32_t now_ms) noexcept;

    // Diagnostics & status accessors (used by UI status bar and STM32 diagnostics).
    [[nodiscard]] bool is_watchdog_armed() const noexcept { return wdt_timeout_ms_ > 0u; }
    [[nodiscard]] bool watchdog_tripped() const noexcept { return wdt_tripped_; }
    [[nodiscard]] uint32_t watchdog_timeout_ms() const noexcept { return wdt_timeout_ms_; }
    [[nodiscard]] uint32_t rx_line_count() const noexcept { return rx_line_count_; }
    [[nodiscard]] uint32_t tx_byte_count() const noexcept { return tx_byte_count_; }
    [[nodiscard]] uint8_t selected_scpi_channel() const noexcept { return scpi_ch_; }
    [[nodiscard]] uint8_t stream_hz() const noexcept { return stream_hz_; }

private:
    struct ScpiError {
        int16_t code = 0;
        const char* msg = "No error";
    };

    enum class MultiEmitKind : uint8_t {
        None = 0,
        StatusJson = 1,     // NDJSON status / SCPI STAT:JSON? / NDJSON stream event
        InfoJson = 2,       // NDJSON info
        LogDumpJson = 3,    // NDJSON log_dump / SCPI LOG:DUMP?
        SeqStatusJson = 4,  // NDJSON seq_status (all channels)
        SeqStepsJson = 5,   // NDJSON seq_steps (0..32 steps)
    };

    // TX helpers (backed by static 512 B tx_buf_ with non-blocking drain).
    [[nodiscard]] bool drain_tx() noexcept;
    void queue_tx(const char* data, size_t len) noexcept;
    void queue_tx_line(std::string_view line) noexcept;
    void advance_multi_emit() noexcept;

    // Line dispatchers.
    void handle_line(std::string_view line, uint32_t now_ms) noexcept;
    void handle_ndjson(std::string_view line, uint32_t now_ms) noexcept;
    void handle_scpi(std::string_view line, uint32_t now_ms) noexcept;
    void process_scpi_pending(uint32_t now_ms) noexcept;
    void handle_scpi_single(std::string_view cmd_line, uint32_t now_ms) noexcept;
    void drain_slot_async_events() noexcept;

    // NDJSON sub-handlers.
    void ndjson_cmd_info(bool has_id, int32_t id) noexcept;
    void ndjson_cmd_status(bool has_id, int32_t id, uint8_t ch_filter) noexcept;
    void ndjson_cmd_set(std::string_view line, bool has_id, int32_t id,
                        uint32_t now_ms) noexcept;
    void ndjson_cmd_limits(std::string_view line, bool has_id, int32_t id,
                           uint32_t now_ms) noexcept;
    void ndjson_cmd_cal_trim(std::string_view line, bool has_id, int32_t id,
                             uint32_t now_ms) noexcept;
    void ndjson_cmd_watchdog(std::string_view line, bool has_id, int32_t id,
                             uint32_t now_ms) noexcept;
    void ndjson_cmd_stream(std::string_view line, bool has_id, int32_t id,
                           uint32_t now_ms) noexcept;
    void ndjson_cmd_rename(std::string_view line, bool has_id, int32_t id,
                           uint32_t now_ms) noexcept;
    void ndjson_cmd_slot_swap(std::string_view line, bool has_id, int32_t id,
                              uint32_t now_ms) noexcept;
    void ndjson_cmd_presets(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_preset_save(std::string_view line, bool has_id, int32_t id,
                                uint32_t now_ms) noexcept;
    void ndjson_cmd_preset_load(std::string_view line, bool has_id, int32_t id,
                                uint32_t now_ms) noexcept;
    void ndjson_cmd_group(std::string_view line, bool has_id, int32_t id,
                          uint32_t now_ms) noexcept;
    void ndjson_cmd_group_set(std::string_view line, bool has_id, int32_t id,
                              uint32_t now_ms) noexcept;
    void ndjson_cmd_save(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_factory_reset(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_clear_trip(std::string_view line, bool has_id, int32_t id,
                               uint32_t now_ms) noexcept;
    void ndjson_cmd_trip_limits(std::string_view line, bool has_id, int32_t id,
                                uint32_t now_ms) noexcept;
    void ndjson_cmd_log_status(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_log_start(std::string_view line, bool has_id, int32_t id,
                              uint32_t now_ms) noexcept;
    void ndjson_cmd_log_stop(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_log_clear(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_log_dump(std::string_view line, bool has_id, int32_t id,
                             uint32_t now_ms) noexcept;
    void ndjson_cmd_seq_clear(std::string_view line, bool has_id, int32_t id,
                              uint32_t now_ms) noexcept;
    void ndjson_cmd_seq_step(std::string_view line, bool has_id, int32_t id,
                             uint32_t now_ms) noexcept;
    void ndjson_cmd_seq_config(std::string_view line, bool has_id, int32_t id,
                               uint32_t now_ms) noexcept;
    void ndjson_cmd_seq_ctrl(std::string_view cmd, std::string_view line, bool has_id,
                             int32_t id, uint32_t now_ms) noexcept;
    void ndjson_cmd_seq_status(std::string_view line, bool has_id, int32_t id,
                               uint32_t now_ms) noexcept;
    void ndjson_cmd_seq_steps(std::string_view line, bool has_id, int32_t id,
                              uint32_t now_ms) noexcept;
    void ndjson_send_ok(bool has_id, int32_t id, bool with_queued) noexcept;
    void ndjson_send_err(bool has_id, int32_t id, const char* err_code) noexcept;

    // Multi-slot JSON emitters (chunked through 512 B tx_buf_ so 6 slots never overflow).
    void begin_status_emit(bool is_event, bool has_id, int32_t id,
                           uint8_t ch_filter, uint32_t now_ms) noexcept;
    void begin_info_emit(bool has_id, int32_t id) noexcept;
    void begin_log_dump_emit(bool has_id, int32_t id, uint32_t since_seq,
                             uint32_t limit, uint8_t ch_filter) noexcept;
    void begin_seq_status_emit(bool has_id, int32_t id, uint32_t now_ms) noexcept;
    void begin_seq_steps_emit(bool has_id, int32_t id, uint8_t ch) noexcept;
    void format_slot_json(uint8_t idx) noexcept;
    void format_log_record_json(const config::LogRecord& rec) noexcept;
    void format_seq_channel_json(uint8_t idx, uint32_t now_ms) noexcept;

    // SCPI error queue (8-entry FIFO, IEEE 488.2 / SCPI-99).
    void push_scpi_err(int16_t code, const char* msg) noexcept;
    [[nodiscard]] ScpiError pop_scpi_err() noexcept;
    void clear_scpi_err() noexcept;
    void push_control_err_to_scpi(radio::ControlError err) noexcept;
    void push_seq_err_to_scpi(seq::SeqError err) noexcept;
    [[nodiscard]] bool handle_scpi_list(const std::string_view seg[4], uint8_t nseg,
                                        bool is_query, std::string_view arg,
                                        uint32_t now_ms) noexcept;

    // Watchdog refresh helper.
    void touch_watchdog(uint32_t now_ms) noexcept;

    // Urgent safety/OFF/watchdog-feed bypass during TX backpressure or pending *OPC?/*WAI.
    [[nodiscard]] bool is_urgent_safety_scpi_cmd(std::string_view cmd_line) const noexcept;
    [[nodiscard]] bool is_urgent_safety_line(std::string_view line) const noexcept;
    void handle_urgent_safety_line(std::string_view line, uint32_t now_ms) noexcept;
    void execute_scpi_rem_urgent_safety(uint32_t now_ms) noexcept;
    void enqueue_deferred_rx_line(std::string_view line) noexcept;
    [[nodiscard]] bool pop_deferred_rx_line(char* dst, size_t dst_cap,
                                            size_t& len_out) noexcept;

    hal::UsbSerial* usb_ = nullptr;
    radio::SlotManager* slots_ = nullptr;
    config::ConfigManager* cfg_ = nullptr;
    hal::ConfigStore* store_ = nullptr;
    config::TelemetryLog* log_ = nullptr;
    seq::SequenceEngine* seq_ = nullptr;
    uint32_t uid_hash_ = 0;

    // Static RX line accumulator (256 B).
    char rx_buf_[kRxLineBufSize]{};
    size_t rx_len_ = 0;
    bool rx_overflow_ = false;
    bool rx_overflow_is_json_ = false;

    // Static TX buffer (512 B) + non-blocking drain cursors.
    char tx_buf_[kTxBufSize]{};
    size_t tx_head_ = 0;
    size_t tx_len_ = 0;

    // Pending SCPI compound-line buffer (resumes safely after TX drain / multi-emit / *WAI / *OPC?).
    char scpi_rem_buf_[kRxLineBufSize]{};
    size_t scpi_rem_head_ = 0;
    size_t scpi_rem_len_ = 0;
    bool scpi_rem_safety_ran_ = false;

    // Packed '\n'-delimited queue for non-urgent lines received while TX or *OPC?/*WAI is busy,
    // allowing RX to keep draining so urgent safety OFF / all_off / *RST / ping ALWAYS run at once.
    char deferred_rx_buf_[kDeferredRxBufSize]{};
    size_t deferred_rx_head_ = 0;
    size_t deferred_rx_len_ = 0;
    bool suppress_tx_reply_ = false;

    // Chunked multi-slot JSON emit state (reuses tx_buf_).
    MultiEmitKind emit_kind_ = MultiEmitKind::None;
    uint8_t emit_next_idx_ = 0;
    uint8_t emit_ch_filter_ = 0;  // 0 = all paired slots; 1..6 = single slot
    uint32_t emit_now_ms_ = 0;
    bool emit_first_item_ = true;
    bool emit_footer_pending_ = false;

    // Chunked flash-log dump cursor & pagination state (reuses tx_buf_).
    config::LogReadCursor dump_cursor_{};
    uint32_t dump_limit_ = 0;
    uint32_t dump_emitted_ = 0;
    uint32_t dump_last_seq_ = 0;
    bool dump_more_ = false;

    // Protocol-local SCPI channel selection (1..6). NEVER changes UI focused slot!
    uint8_t scpi_ch_ = 1;

    // IEEE 488.2 status registers + 8-entry FIFO error queue + deferred *OPC/*OPC?/*WAI.
    uint8_t esr_ = 0;
    uint8_t ese_ = 0xFFu;
    uint8_t sre_ = 0;
    bool opc_query_pending_ = false;
    bool opc_cmd_pending_ = false;
    bool wai_pending_ = false;
    uint32_t opc_start_ms_ = 0;
    ScpiError err_q_[kErrQueueCap]{};
    uint8_t err_head_ = 0;
    uint8_t err_count_ = 0;

    // USB connection edge tracking (clears stale partial RX/stream on reconnect).
    bool was_connected_ = false;

    // Host watchdog state.
    uint32_t wdt_timeout_ms_ = 0;
    uint32_t wdt_last_rx_ms_ = 0;
    bool wdt_tripped_ = false;

    // Periodic NDJSON status streaming state (0 = off, 1..10 Hz).
    uint8_t stream_hz_ = 0;
    uint32_t stream_last_ms_ = 0;

    // Counters for diagnostics.
    uint32_t rx_line_count_ = 0;
    uint32_t tx_byte_count_ = 0;
};

}  // namespace proto
