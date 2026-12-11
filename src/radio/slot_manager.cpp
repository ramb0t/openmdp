// SPDX-License-Identifier: MIT
// OpenMDP — 6-slot non-blocking Si24R1 poll scheduler, hard/soft limits,
// software calibration trim, host watchdog, and desired-state reconciler.

#include "radio/slot_manager.hpp"

#include <cstring>

#include "config/config_store.hpp"

namespace radio {

namespace {

[[nodiscard]] bool uid_is_zero(const uint8_t uid[4]) noexcept {
    return uid[0] == 0u && uid[1] == 0u && uid[2] == 0u && uid[3] == 0u;
}

[[nodiscard]] uint8_t dirty_bit_for_reg(CtrlReg reg) noexcept {
    switch (reg) {
        case CtrlReg::Voltage:    return kDesiredVoltage;
        case CtrlReg::Current:    return kDesiredCurrent;
        case CtrlReg::Resistance: return kDesiredResistance;
        case CtrlReg::Power:      return kDesiredPower;
        case CtrlReg::LoadMode:   return kDesiredMode;
        case CtrlReg::Output:     return kDesiredOutput;
        default:                  return 0u;
    }
}

[[nodiscard]] bool exceeds_power_limit(const SlotState& s, uint32_t eff_v_mv,
                                       uint32_t eff_i_ma) noexcept {
    if (!is_psu(s.type) || eff_v_mv == 0u || eff_i_ma == 0u) {
        return false;
    }
    const uint32_t max_mw = s.eff_max_mw();
    if (max_mw == 0u) {
        return false;
    }
    // Exact integer check: (mV * mA) > (max_mw * 1000) enforces P905 90W / P906 300W / soft limit.
    const uint64_t prod_uw = static_cast<uint64_t>(eff_v_mv) * static_cast<uint64_t>(eff_i_ma);
    return prod_uw > static_cast<uint64_t>(max_mw) * 1000ull;
}

[[nodiscard]] uint32_t conservative_v_mv(const SlotState& s) noexcept {
    const uint32_t echoed = ((s.echo_valid_mask & kEchoVoltage) != 0u) ? s.set_mv : 0u;
    const uint32_t pending = ((s.desired_dirty_mask & kDesiredVoltage) != 0u) ? s.desired_mv : 0u;
    if (echoed > 0u || pending > 0u) {
        return (pending > echoed) ? pending : echoed;
    }
    return (s.desired_valid && s.confirm_state == ConfirmState::Confirmed) ? s.desired_mv : s.set_mv;
}

[[nodiscard]] uint32_t conservative_raw_v_mv(const SlotState& s) noexcept {
    const uint32_t echoed = ((s.echo_valid_mask & kEchoVoltage) != 0u) ? s.raw_set_mv : 0u;
    const uint32_t pending = ((s.desired_dirty_mask & kDesiredVoltage) != 0u) ? s.desired_raw_mv : 0u;
    if (echoed > 0u || pending > 0u) {
        return (pending > echoed) ? pending : echoed;
    }
    return (s.desired_valid && s.confirm_state == ConfirmState::Confirmed) ? s.desired_raw_mv
                                                                           : s.raw_set_mv;
}

[[nodiscard]] uint32_t conservative_i_ma(const SlotState& s) noexcept {
    const uint32_t echoed = ((s.echo_valid_mask & kEchoCurrent) != 0u) ? s.set_ma : 0u;
    const uint32_t pending = ((s.desired_dirty_mask & kDesiredCurrent) != 0u) ? s.desired_ma : 0u;
    if (echoed > 0u || pending > 0u) {
        return (pending > echoed) ? pending : echoed;
    }
    return (s.desired_valid && s.confirm_state == ConfirmState::Confirmed) ? s.desired_ma : s.set_ma;
}

[[nodiscard]] uint32_t conservative_raw_i_ma(const SlotState& s) noexcept {
    const uint32_t echoed = ((s.echo_valid_mask & kEchoCurrent) != 0u) ? s.raw_set_ma : 0u;
    const uint32_t pending = ((s.desired_dirty_mask & kDesiredCurrent) != 0u) ? s.desired_raw_ma : 0u;
    if (echoed > 0u || pending > 0u) {
        return (pending > echoed) ? pending : echoed;
    }
    return (s.desired_valid && s.confirm_state == ConfirmState::Confirmed) ? s.desired_raw_ma
                                                                           : s.raw_set_ma;
}

[[nodiscard]] uint32_t abs_diff_u32(uint32_t a, uint32_t b) noexcept {
    return (a >= b) ? (a - b) : (b - a);
}

[[nodiscard]] bool is_valid_cal_trim(const CalTrim& trim) noexcept {
    if (trim.v_gain_ppm > kMaxCalTrimPpm || trim.v_gain_ppm < -kMaxCalTrimPpm ||
        trim.i_gain_ppm > kMaxCalTrimPpm || trim.i_gain_ppm < -kMaxCalTrimPpm) {
        return false;
    }
    if (trim.v_off_mv > kMaxCalTrimOffMv || trim.v_off_mv < -kMaxCalTrimOffMv ||
        trim.i_off_ma > kMaxCalTrimOffMa || trim.i_off_ma < -kMaxCalTrimOffMa) {
        return false;
    }
    return true;
}

}  // namespace

void SlotManager::init(hal::PairingSource& pairing, uint32_t uid_hash,
                       hal::RadioDriver& radio, bool read_only) noexcept {
    radio_ = radio;
    read_only_ = read_only;
    paused_ = false;
    remote_locked_ = false;
    host_enabled_mask_ = 0;
    phase_ = PollPhase::Idle;
    poll_cursor_ = 0;
    active_slot_ = 0;
    active_is_info_ = false;
    active_is_ctrl_ = false;
    active_ctrl_reg_ = CtrlReg::Output;
    has_polled_ = false;
    skip_next_gap_ = false;
    rx_start_pending_ = false;
    rx_start_ms_ = 0;
    last_done_ms_ = 0;
    async_head_ = 0;
    async_count_ = 0;

    for (uint8_t i = 0; i < kNumSlots; ++i) {
        charge_rem_[i] = 0;
        energy_rem_[i] = 0;
        ctrl_awaiting_reply_[i] = false;
        ctrl_on_acked_[i] = false;
        ctrl_on_tx_attempts_[i] = 0;
        ctrl_target_reg_[i] = CtrlReg::Output;
        ctrl_retry_not_before_ms_[i] = 0;
        offline_polled_[i] = false;
        last_offline_poll_ms_[i] = 0;
        last_miss_was_rx_timeout_[i] = false;
    }

    pairing_summary_ = load_pairing(pairing, uid_hash, slots_);

    for (uint8_t i = 0; i < kNumSlots; ++i) {
        stock_baseline_[i].paired = slots_[i].paired;
        stock_baseline_[i].rf_ch = slots_[i].rf_ch;
        stock_baseline_[i].type = slots_[i].type;
        std::memcpy(stock_baseline_[i].addr, slots_[i].addr, 5u);
        stock_baseline_[i].color_rgb565 = slots_[i].color_rgb565;
        std::memcpy(stock_baseline_[i].uid, slots_[i].uid, 4u);
    }

    focused_slot_ = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired) {
            focused_slot_ = i;
            break;
        }
    }

    rf_ok_ = radio_.probe();
    if (rf_ok_) {
        radio_.standby();
    }
}

const SlotState& SlotManager::slot(uint8_t idx) const noexcept {
    return slots_[(idx < kNumSlots) ? idx : 0u];
}

SlotState& SlotManager::slot_mut(uint8_t idx) noexcept {
    return slots_[(idx < kNumSlots) ? idx : 0u];
}

void SlotManager::set_focused_slot(uint8_t idx) noexcept {
    if (idx < kNumSlots) {
        focused_slot_ = idx;
    }
}

void SlotManager::set_paused(bool paused) noexcept {
    if (paused_ == paused) {
        return;
    }
    paused_ = paused;
    phase_ = PollPhase::Idle;
    rx_start_pending_ = false;
    skip_next_gap_ = true;
    if (rf_ok_) {
        radio_.standby();
    }
}

const SlotManager::StockSlotBaseline& SlotManager::stock_baseline(uint8_t idx) const noexcept {
    return stock_baseline_[(idx < kNumSlots) ? idx : 0u];
}

void SlotManager::reset_slot_runtime_state(uint8_t idx) noexcept {
    SlotState& s = slots_[idx];
    s.link = LinkStatus::Offline;
    s.tx_count = 0;
    s.ack_count = 0;
    s.rx_count = 0;
    s.missed_consecutive = 0;
    s.last_rx_ms = 0;

    s.v_off = 0;
    s.v_gain = 0;
    s.i_off = 0;
    s.i_gain = 0;
    s.cal_valid = false;
    s.info_synced = false;

    s.out_mv = 0;
    s.out_ma = 0;
    s.raw_out_mv = 0;
    s.raw_out_ma = 0;
    s.in_mv = 0;
    s.in_ma = 0;
    s.aux_mv = 0;
    s.max_ma = 0;
    s.max_mv = 0;
    s.set_mv = 0;
    s.set_ma = 0;
    s.raw_set_mv = 0;
    s.raw_set_ma = 0;
    s.set_r_mohm = 0;
    s.set_p_mw = 0;
    s.temp_dc = 0;
    s.mode = OperatingMode::Off;
    s.load_mode = LoadMode::CC;
    s.output_on = false;
    s.locked = false;
    s.error_flags = 0;
    s.echo_valid_mask = 0;

    s.sparkline.clear();
    reset_energy(idx);

    s.desired_valid = false;
    s.desired_mv = 0;
    s.desired_ma = 0;
    s.desired_raw_mv = 0;
    s.desired_raw_ma = 0;
    s.desired_r_mohm = 0;
    s.desired_p_mw = 0;
    s.desired_mode = LoadMode::CC;
    s.desired_on = false;
    s.desired_dirty_mask = 0;
    s.confirm_state = ConfirmState::Idle;
    s.last_error = ControlError::None;
    s.confirm_retries = 0;
    s.confirm_polls_waited = 0;
    s.trip_reason = TripReason::None;
    s.mismatch = false;
    s.mismatch_polls = 0;
    s.force_off_latched = false;

    ctrl_awaiting_reply_[idx] = false;
    ctrl_on_acked_[idx] = false;
    ctrl_on_tx_attempts_[idx] = 0;
    ctrl_retry_not_before_ms_[idx] = 0;
    offline_polled_[idx] = false;
    last_offline_poll_ms_[idx] = 0;
    last_miss_was_rx_timeout_[idx] = false;
    host_enabled_mask_ =
        static_cast<uint8_t>(host_enabled_mask_ & ~static_cast<uint8_t>(1u << idx));
}

bool SlotManager::apply_pairing_override(uint8_t idx, const uint8_t addr[5], uint8_t rf_ch,
                                         const uint8_t uid[4], ModuleType type,
                                         uint16_t color_rgb565, uint8_t wire_slot) noexcept {
    if (idx >= kNumSlots || addr == nullptr || uid == nullptr) {
        return false;
    }
    if (rf_ch < kMinRfChannel || rf_ch > kMaxRfChannel) {
        return false;
    }
    bool all_zero = true;
    bool all_ff = true;
    for (size_t i = 0; i < 5u; ++i) {
        if (addr[i] != 0x00u) all_zero = false;
        if (addr[i] != 0xFFu) all_ff = false;
    }
    if (all_zero || all_ff) {
        return false;
    }

    SlotState& s = slots_[idx];
    const uint8_t eff_wire_slot = (wire_slot < kNumSlots) ? wire_slot : idx;
    const uint16_t eff_color =
        (color_rgb565 != 0u && color_rgb565 != 0xFFFFu)
            ? color_rgb565
            : ((stock_baseline_[idx].color_rgb565 != 0u &&
                stock_baseline_[idx].color_rgb565 != 0xFFFFu)
                   ? stock_baseline_[idx].color_rgb565
                   : default_slot_color(idx));

    const bool module_changed = (s.type != type) || (std::memcmp(s.uid, uid, 4u) != 0);
    const bool unchanged = s.paired && s.rf_ch == rf_ch && s.wire_slot == eff_wire_slot &&
                           !module_changed && std::memcmp(s.addr, addr, 5u) == 0;
    s.paired = true;
    std::memcpy(s.addr, addr, 5u);
    s.rf_ch = rf_ch;
    s.wire_slot = eff_wire_slot;
    std::memcpy(s.uid, uid, 4u);
    s.type = type;
    s.color_rgb565 = eff_color;

    if (module_changed) {
        // Safety (P3): never carry a previous module's cal_trim onto a different module.
        s.cal_trim = CalTrim{};
        clamp_soft_limits_to_ratings(idx);
    }
    if (!unchanged) {
        reset_slot_runtime_state(idx);
    }
    return true;
}

bool SlotManager::set_slot_rf_channel(uint8_t idx, uint8_t rf_ch) noexcept {
    if (idx >= kNumSlots || !slots_[idx].paired) {
        return false;
    }
    if (rf_ch < kMinRfChannel || rf_ch > kMaxRfChannel) {
        return false;
    }
    if (slots_[idx].rf_ch == rf_ch) {
        return true;
    }
    slots_[idx].rf_ch = rf_ch;
    reset_slot_runtime_state(idx);
    return true;
}

void SlotManager::clear_slot_pairing(uint8_t idx) noexcept {
    if (idx >= kNumSlots) {
        return;
    }
    SlotState& s = slots_[idx];
    const bool was_paired = s.paired;
    s.paired = false;
    std::memset(s.addr, 0, 5u);
    std::memset(s.uid, 0, 4u);
    s.type = ModuleType::Unknown;
    s.rf_ch = 27u;
    s.wire_slot = idx;
    s.cal_trim = CalTrim{};
    if (was_paired) {
        reset_slot_runtime_state(idx);
    }
}

void SlotManager::restore_stock_pairing(uint8_t idx) noexcept {
    if (idx >= kNumSlots) {
        return;
    }
    const StockSlotBaseline& base = stock_baseline_[idx];
    SlotState& s = slots_[idx];
    const bool module_changed = (s.type != base.type) || (std::memcmp(s.uid, base.uid, 4u) != 0);
    const bool unchanged = (s.paired == base.paired) && (s.rf_ch == base.rf_ch) &&
                           (s.wire_slot == idx) && !module_changed &&
                           (std::memcmp(s.addr, base.addr, 5u) == 0);
    s.paired = base.paired;
    s.rf_ch = base.rf_ch;
    s.wire_slot = idx;
    s.type = base.type;
    std::memcpy(s.addr, base.addr, 5u);
    s.color_rgb565 = base.color_rgb565;
    std::memcpy(s.uid, base.uid, 4u);
    if (module_changed) {
        s.cal_trim = CalTrim{};
        clamp_soft_limits_to_ratings(idx);
    }
    if (!unchanged) {
        reset_slot_runtime_state(idx);
    }
}

ControlError SlotManager::swap_slots(uint8_t a, uint8_t b, bool from_host) noexcept {
    if (a >= kNumSlots || b >= kNumSlots || a == b) {
        return ControlError::OutOfRange;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    if (paused_) {
        return ControlError::Busy;
    }
    if (any_output_on()) {
        return ControlError::Busy;
    }
    if (slots_[a].is_tripped() || slots_[b].is_tripped()) {
        return ControlError::Tripped;
    }
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].force_off_latched ||
            slots_[i].confirm_state == ConfirmState::Pending ||
            slots_[i].desired_dirty_mask != 0u) {
            return ControlError::Busy;
        }
    }

    // Abort any in-flight RX wait on either swapped slot so replies cannot cross slots.
    if (phase_ == PollPhase::WaitRx && (active_slot_ == a || active_slot_ == b)) {
        if (rf_ok_) {
            radio_.standby();
        }
        phase_ = PollPhase::Idle;
        rx_start_pending_ = false;
    }

    struct SwappableFields {
        bool paired = false;
        uint8_t addr[5]{};
        uint8_t rf_ch = 27u;
        uint8_t wire_slot = 0u;
        uint8_t uid[4]{};
        ModuleType type = ModuleType::Unknown;
        char name[SlotState::kNameBufLen]{};
        CalTrim cal_trim{};
        uint16_t soft_max_mv = 0u;
        uint16_t soft_max_ma = 0u;
        uint32_t soft_max_mw = 0u;
        uint16_t trip_temp_dc = 0u;
        uint32_t trip_timer_s = 0u;
    };

    auto extract = [](const SlotState& s) noexcept -> SwappableFields {
        SwappableFields f{};
        f.paired = s.paired;
        std::memcpy(f.addr, s.addr, 5u);
        f.rf_ch = s.rf_ch;
        f.wire_slot = s.wire_slot;
        std::memcpy(f.uid, s.uid, 4u);
        f.type = s.type;
        std::memcpy(f.name, s.name, SlotState::kNameBufLen);
        f.cal_trim = s.cal_trim;
        f.soft_max_mv = s.soft_max_mv;
        f.soft_max_ma = s.soft_max_ma;
        f.soft_max_mw = s.soft_max_mw;
        f.trip_temp_dc = s.trip_temp_dc;
        f.trip_timer_s = s.trip_timer_s;
        return f;
    };

    auto apply = [](SlotState& dst, uint8_t dst_idx, const SwappableFields& f) noexcept {
        dst.paired = f.paired;
        if (f.paired) {
            std::memcpy(dst.addr, f.addr, 5u);
            dst.rf_ch = f.rf_ch;
            dst.wire_slot = (f.wire_slot < kNumSlots) ? f.wire_slot : dst_idx;
            std::memcpy(dst.uid, f.uid, 4u);
            dst.type = f.type;
            std::memcpy(dst.name, f.name, SlotState::kNameBufLen);
            dst.name[SlotState::kNameBufLen - 1u] = '\0';
            dst.cal_trim = f.cal_trim;
            dst.soft_max_mv = f.soft_max_mv;
            dst.soft_max_ma = f.soft_max_ma;
            dst.soft_max_mw = f.soft_max_mw;
            dst.trip_temp_dc = f.trip_temp_dc;
            dst.trip_timer_s = f.trip_timer_s;
        } else {
            std::memset(dst.addr, 0, 5u);
            dst.rf_ch = 27u;
            dst.wire_slot = dst_idx;
            std::memset(dst.uid, 0, 4u);
            dst.type = ModuleType::Unknown;
            std::memset(dst.name, 0, SlotState::kNameBufLen);
            dst.cal_trim = CalTrim{};
            dst.soft_max_mv = 0u;
            dst.soft_max_ma = 0u;
            dst.soft_max_mw = 0u;
            dst.trip_temp_dc = 0u;
            dst.trip_timer_s = 0u;
        }
    };

    const SwappableFields fa = extract(slots_[a]);
    const SwappableFields fb = extract(slots_[b]);
    apply(slots_[a], a, fb);
    apply(slots_[b], b, fa);

    reset_slot_runtime_state(a);
    reset_slot_runtime_state(b);
    skip_next_gap_ = true;
    return ControlError::None;
}

uint8_t SlotManager::paired_mask() const noexcept {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired) {
            mask |= static_cast<uint8_t>(1u << i);
        }
    }
    return mask;
}

uint8_t SlotManager::online_mask() const noexcept {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired &&
            (slots_[i].link == LinkStatus::Online || slots_[i].link == LinkStatus::Stale)) {
            mask |= static_cast<uint8_t>(1u << i);
        }
    }
    return mask;
}

uint8_t SlotManager::paired_count() const noexcept {
    uint8_t n = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired) {
            ++n;
        }
    }
    return n;
}

uint8_t SlotManager::online_count() const noexcept {
    uint8_t n = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired &&
            (slots_[i].link == LinkStatus::Online || slots_[i].link == LinkStatus::Stale)) {
            ++n;
        }
    }
    return n;
}

bool SlotManager::any_pending() const noexcept {
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired && slots_[i].confirm_state == ConfirmState::Pending) {
            return true;
        }
    }
    return false;
}

bool SlotManager::any_output_on() const noexcept {
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired && (slots_[i].output_on || slots_[i].desired_on)) {
            return true;
        }
    }
    return false;
}

bool SlotManager::any_force_off_latched() const noexcept {
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        if (slots_[i].paired && slots_[i].force_off_latched) {
            return true;
        }
    }
    return false;
}

void SlotManager::clamp_soft_limits_to_ratings(uint8_t idx) noexcept {
    if (idx >= kNumSlots) {
        return;
    }
    SlotState& s = slots_[idx];
    const ModuleRatings hard = module_ratings(s.type);
    if (s.soft_max_mv > 0u && hard.max_mv > 0u && s.soft_max_mv > hard.max_mv) {
        s.soft_max_mv = hard.max_mv;
    }
    if (s.soft_max_ma > 0u && hard.max_ma > 0u && s.soft_max_ma > hard.max_ma) {
        s.soft_max_ma = hard.max_ma;
    }
    if (s.soft_max_mw > 0u && hard.max_mw > 0u && s.soft_max_mw > hard.max_mw) {
        s.soft_max_mw = hard.max_mw;
    }
}

void SlotManager::push_async_event(uint8_t idx, ControlError err, TripReason trip) noexcept {
    if (err == ControlError::None && trip == TripReason::None) {
        return;
    }
    if (async_count_ >= kAsyncEventCap) {
        // Keep newest event by advancing head if queue is full.
        async_head_ = static_cast<uint8_t>((async_head_ + 1u) % kAsyncEventCap);
        --async_count_;
    }
    const uint8_t tail = static_cast<uint8_t>((async_head_ + async_count_) % kAsyncEventCap);
    async_q_[tail] = AsyncEvent{idx, err, trip};
    ++async_count_;
}

bool SlotManager::pop_async_event(AsyncEvent& out) noexcept {
    if (async_count_ == 0u) {
        return false;
    }
    out = async_q_[async_head_];
    async_head_ = static_cast<uint8_t>((async_head_ + 1u) % kAsyncEventCap);
    --async_count_;
    return true;
}

void SlotManager::reset_energy(uint8_t idx) noexcept {
    if (idx >= kNumSlots) {
        return;
    }
    slots_[idx].energy_mwh_x1000 = 0;
    slots_[idx].charge_mah_x1000 = 0;
    slots_[idx].on_ms = 0;
    slots_[idx].energy_has_prev = false;
    charge_rem_[idx] = 0;
    energy_rem_[idx] = 0;
}

ControlError SlotManager::set_slot_name(uint8_t idx, std::string_view name) noexcept {
    if (idx >= kNumSlots) {
        return ControlError::NotPaired;
    }
    config::copy_sanitized_name(slots_[idx].name, name);
    return ControlError::None;
}

ControlError SlotManager::validate_soft_limit_change(uint8_t idx, bool has_mv, uint16_t max_mv,
                                                     bool has_ma, uint16_t max_ma,
                                                     bool has_mw, uint32_t max_mw,
                                                     bool from_host) const noexcept {
    if (idx >= kNumSlots || !slots_[idx].paired) {
        return ControlError::NotPaired;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }

    const SlotState& s = slots_[idx];
    const ModuleRatings hard = module_ratings(s.type);

    if (has_mv) {
        if (hard.max_mv > 0u && max_mv > hard.max_mv) {
            return ControlError::OutOfRange;
        }
        if (from_host) {
            const uint16_t cur_eff = s.eff_max_mv();
            // USB may ONLY tighten soft limits: never clear to 0, never raise above current limit.
            if (max_mv == 0u) {
                return ControlError::ReadOnly;
            }
            if (cur_eff > 0u && max_mv > cur_eff) {
                return ControlError::ReadOnly;
            }
            if (s.soft_max_mv > 0u && max_mv > s.soft_max_mv) {
                return ControlError::ReadOnly;
            }
        }
    }

    if (has_ma) {
        if (hard.max_ma > 0u && max_ma > hard.max_ma) {
            return ControlError::OutOfRange;
        }
        if (from_host) {
            const uint16_t cur_eff = s.eff_max_ma();
            if (max_ma == 0u) {
                return ControlError::ReadOnly;
            }
            if (cur_eff > 0u && max_ma > cur_eff) {
                return ControlError::ReadOnly;
            }
            if (s.soft_max_ma > 0u && max_ma > s.soft_max_ma) {
                return ControlError::ReadOnly;
            }
        }
    }

    if (has_mw) {
        if (hard.max_mw > 0u && max_mw > hard.max_mw) {
            return ControlError::OutOfRange;
        }
        if (from_host) {
            const uint32_t cur_eff = s.eff_max_mw();
            if (max_mw == 0u) {
                return ControlError::ReadOnly;
            }
            if (cur_eff > 0u && max_mw > cur_eff) {
                return ControlError::ReadOnly;
            }
            if (s.soft_max_mw > 0u && max_mw > s.soft_max_mw) {
                return ControlError::ReadOnly;
            }
        }
    }

    return ControlError::None;
}

void SlotManager::enforce_live_soft_limits(uint8_t idx) noexcept {
    if (read_only_ || idx >= kNumSlots || !slots_[idx].paired) {
        return;
    }
    const SlotState& s = slots_[idx];
    if (!s.output_on && !s.desired_on) {
        return;
    }

    const uint16_t max_mv = s.eff_max_mv();
    const uint16_t max_ma = s.eff_max_ma();
    const uint32_t max_mw = s.eff_max_mw();
    bool violated = false;

    if (is_psu(s.type)) {
        const uint32_t v = conservative_v_mv(s);
        const uint32_t raw_v = conservative_raw_v_mv(s);
        const uint32_t i = conservative_i_ma(s);
        const uint32_t raw_i = conservative_raw_i_ma(s);
        if ((max_mv > 0u && (v > max_mv || raw_v > max_mv)) ||
            (max_ma > 0u && (i > max_ma || raw_i > max_ma)) ||
            exceeds_power_limit(s, v, i) || exceeds_power_limit(s, raw_v, raw_i)) {
            violated = true;
        }
    } else if (s.type == ModuleType::L1060) {
        const ModuleRatings hard = module_ratings(s.type);
        if (s.load_mode == LoadMode::CC) {
            const uint32_t i = conservative_i_ma(s);
            const uint32_t raw_i = conservative_raw_i_ma(s);
            const uint32_t worst_i = (raw_i > i) ? raw_i : i;
            if ((max_ma > 0u && worst_i > max_ma) ||
                (s.out_mv > 0u && max_mw > 0u &&
                 static_cast<uint64_t>(s.out_mv) * static_cast<uint64_t>(worst_i) >
                     static_cast<uint64_t>(max_mw) * 1000ull)) {
                violated = true;
            }
        } else if (s.load_mode == LoadMode::CV) {
            const uint32_t v = conservative_v_mv(s);
            const uint32_t raw_v = conservative_raw_v_mv(s);
            const uint32_t min_v = (raw_v > 0u && raw_v < v) ? raw_v : v;
            if (max_mv > 0u && (v > max_mv || raw_v > max_mv)) {
                violated = true;
            }
            if (s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma && min_v > 0u) {
                if (min_v < 500u || s.out_mv > min_v ||
                    (s.out_mv < 100u && (s.soft_max_mv == 0u || min_v < s.soft_max_mv))) {
                    violated = true;
                }
            }
        } else if (s.load_mode == LoadMode::CR) {
            const uint32_t eff_r =
                ((s.desired_dirty_mask & kDesiredResistance) != 0u) ? s.desired_r_mohm
                                                                    : s.set_r_mohm;
            const uint32_t ref_v_mv =
                (s.out_mv >= 100u)
                    ? ((s.out_mv > s.soft_max_mv) ? static_cast<uint32_t>(s.out_mv)
                                                  : static_cast<uint32_t>(s.soft_max_mv))
                    : ((s.soft_max_ma > 0u || s.soft_max_mw > 0u)
                           ? static_cast<uint32_t>(s.eff_max_mv())
                           : static_cast<uint32_t>(s.soft_max_mv));
            if (eff_r > 0u && ref_v_mv > 0u) {
                if ((max_ma > 0u &&
                     static_cast<uint64_t>(ref_v_mv) * 1000ull >
                         static_cast<uint64_t>(max_ma) * static_cast<uint64_t>(eff_r)) ||
                    (max_mw > 0u &&
                     static_cast<uint64_t>(ref_v_mv) * static_cast<uint64_t>(ref_v_mv) >
                         static_cast<uint64_t>(max_mw) * static_cast<uint64_t>(eff_r))) {
                    violated = true;
                }
            }
        } else if (s.load_mode == LoadMode::CP) {
            const uint32_t eff_p =
                ((s.desired_dirty_mask & kDesiredPower) != 0u) ? s.desired_p_mw : s.set_p_mw;
            if (max_mw > 0u && eff_p > max_mw) {
                violated = true;
            }
            if (!violated && max_ma > 0u && eff_p > 0u) {
                const uint32_t v_ref_cp =
                    (s.out_mv >= 100u)
                        ? static_cast<uint32_t>(s.out_mv)
                        : ((s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma) ? 1000u : 0u);
                if (v_ref_cp > 0u &&
                    static_cast<uint64_t>(eff_p) * 1000ull >
                        static_cast<uint64_t>(max_ma) * static_cast<uint64_t>(v_ref_cp)) {
                    violated = true;
                }
            }
        }
    }

    if (violated) {
        queue_output_off_unchecked(idx);
    }
}

ControlError SlotManager::set_soft_limits(uint8_t idx, uint16_t max_mv,
                                          uint16_t max_ma, uint32_t max_mw,
                                          bool from_host) noexcept {
    const ControlError err =
        validate_soft_limit_change(idx, true, max_mv, true, max_ma, true, max_mw, from_host);
    if (err != ControlError::None) {
        return err;
    }
    SlotState& s = slots_[idx];
    s.soft_max_mv = max_mv;
    s.soft_max_ma = max_ma;
    s.soft_max_mw = max_mw;
    enforce_live_soft_limits(idx);
    return ControlError::None;
}

ControlError SlotManager::set_soft_limit_mv(uint8_t idx, uint16_t max_mv,
                                            bool from_host) noexcept {
    const ControlError err =
        validate_soft_limit_change(idx, true, max_mv, false, 0u, false, 0u, from_host);
    if (err != ControlError::None) {
        return err;
    }
    slots_[idx].soft_max_mv = max_mv;
    enforce_live_soft_limits(idx);
    return ControlError::None;
}

ControlError SlotManager::set_soft_limit_ma(uint8_t idx, uint16_t max_ma,
                                            bool from_host) noexcept {
    const ControlError err =
        validate_soft_limit_change(idx, false, 0u, true, max_ma, false, 0u, from_host);
    if (err != ControlError::None) {
        return err;
    }
    slots_[idx].soft_max_ma = max_ma;
    enforce_live_soft_limits(idx);
    return ControlError::None;
}

ControlError SlotManager::set_soft_limit_mw(uint8_t idx, uint32_t max_mw,
                                            bool from_host) noexcept {
    const ControlError err =
        validate_soft_limit_change(idx, false, 0u, false, 0u, true, max_mw, from_host);
    if (err != ControlError::None) {
        return err;
    }
    slots_[idx].soft_max_mw = max_mw;
    enforce_live_soft_limits(idx);
    return ControlError::None;
}

ControlError SlotManager::set_cal_trim(uint8_t idx, const CalTrim& trim,
                                       bool from_host) noexcept {
    if (idx >= kNumSlots || !slots_[idx].paired) {
        return ControlError::NotPaired;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    if (!is_valid_cal_trim(trim)) {
        return ControlError::OutOfRange;
    }
    SlotState& s = slots_[idx];
    s.cal_trim = trim;
    // Refresh trimmed displayed telemetry/setpoints immediately from latest raw values.
    if (s.rx_count > 0u) {
        s.out_mv = apply_trim_u16(s.raw_out_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
        s.out_ma = apply_trim_u16(s.raw_out_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
        if ((s.echo_valid_mask & kEchoVoltage) != 0u) {
            s.set_mv = apply_trim_u16(s.raw_set_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
        }
        if ((s.echo_valid_mask & kEchoCurrent) != 0u) {
            s.set_ma = apply_trim_u16(s.raw_set_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
        }
    }
    enforce_live_soft_limits(idx);
    return ControlError::None;
}

ControlError SlotManager::clear_trip(uint8_t idx, bool from_host) noexcept {
    if (idx >= kNumSlots || !slots_[idx].paired) {
        return ControlError::NotPaired;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    SlotState& s = slots_[idx];
    if (s.output_on || s.force_off_latched) {
        return ControlError::ModuleError;
    }
    if (s.trip_reason == TripReason::Timer) {
        // Reset on-time counter so re-enabling after clearing a timer trip doesn't re-trip at once.
        s.on_ms = 0u;
    }
    s.trip_reason = TripReason::None;
    if (s.last_error == ControlError::Tripped) {
        s.last_error = ControlError::None;
    }
    return ControlError::None;
}

ControlError SlotManager::set_trip_limits(uint8_t idx, uint16_t otp_dc,
                                          uint32_t timer_s, bool from_host) noexcept {
    if (idx >= kNumSlots || !slots_[idx].paired) {
        return ControlError::NotPaired;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    if (otp_dc != 0u && (otp_dc < 300u || otp_dc > 1200u)) {
        return ControlError::OutOfRange;
    }
    SlotState& s = slots_[idx];
    if (from_host) {
        if (otp_dc == 0u || otp_dc > s.eff_otp_dc()) {
            return ControlError::ReadOnly;
        }
        if (s.trip_timer_s > 0u && (timer_s == 0u || timer_s > s.trip_timer_s)) {
            return ControlError::ReadOnly;
        }
    }
    s.trip_temp_dc = otp_dc;
    s.trip_timer_s = timer_s;
    return ControlError::None;
}

ControlError SlotManager::check_writable(uint8_t idx, bool allow_off_bypass,
                                         bool from_host) const noexcept {
    if (read_only_) {
        return ControlError::ReadOnly;
    }
    if (idx >= kNumSlots || !slots_[idx].paired) {
        return ControlError::NotPaired;
    }
    if (!allow_off_bypass) {
        if (from_host && remote_locked_) {
            return ControlError::RemoteLocked;
        }
        const SlotState& s = slots_[idx];
        if (s.link == LinkStatus::Offline || !s.info_synced) {
            return ControlError::Offline;
        }
        if (s.locked) {
            return ControlError::Locked;
        }
        if (s.error_flags != 0u) {
            return ControlError::ModuleError;
        }
        if (s.is_tripped()) {
            return ControlError::Tripped;
        }
    }
    return ControlError::None;
}

void SlotManager::queue_output_off_unchecked(uint8_t idx) noexcept {
    SlotState& s = slots_[idx];
    s.force_off_latched = true;
    s.desired_valid = true;
    s.desired_on = false;
    // OR kDesiredOutput into the dirty mask so pending setpoints are NOT silently discarded.
    s.desired_dirty_mask |= kDesiredOutput;
    s.confirm_state = ConfirmState::Pending;
    if (s.last_error != ControlError::Tripped) {
        s.last_error = ControlError::None;
    }
    s.confirm_retries = 0;
    s.confirm_polls_waited = 0;
    ctrl_on_acked_[idx] = false;
    ctrl_on_tx_attempts_[idx] = 0;
    // Preempt any non-Output in-flight wait so OFF transmits immediately on next poll.
    if (!ctrl_awaiting_reply_[idx] || ctrl_target_reg_[idx] != CtrlReg::Output) {
        ctrl_awaiting_reply_[idx] = false;
    }
    ctrl_retry_not_before_ms_[idx] = 0;
    host_enabled_mask_ = static_cast<uint8_t>(host_enabled_mask_ & ~static_cast<uint8_t>(1u << idx));
}

ControlError SlotManager::validate_set_request(uint8_t idx, const SetRequest& req,
                                               uint16_t& raw_v_out,
                                               uint16_t& raw_i_out,
                                               bool from_host) const noexcept {
    const bool pure_off = req.has_on && !req.on &&
                          !req.has_v && !req.has_i && !req.has_r &&
                          !req.has_p && !req.has_mode;
    const ControlError err = check_writable(idx, pure_off, from_host);
    if (err != ControlError::None || pure_off) {
        return err;
    }

    const SlotState& s = slots_[idx];
    const ModuleRatings hard = module_ratings(s.type);
    const uint16_t max_mv = s.eff_max_mv();
    const uint16_t max_ma = s.eff_max_ma();
    const uint32_t max_mw = s.eff_max_mw();

    const bool turning_off = req.has_on && !req.on;
    const bool will_be_on = req.has_on ? req.on : (s.output_on || s.desired_on);
    const LoadMode eff_load_mode =
        req.has_mode ? req.mode
                     : (((s.desired_dirty_mask & kDesiredMode) != 0u) ? s.desired_mode
                                                                      : s.load_mode);

    if (req.has_mode) {
        if (s.type != ModuleType::L1060) {
            return ControlError::Unsupported;
        }
        if (static_cast<uint8_t>(req.mode) > 3u) {
            return ControlError::OutOfRange;
        }
        // Safety (REVIEW #9 / stock rule): refuse switching L1060 mode while output is ON
        // unless OFF is explicitly requested in the same command.
        if (req.mode != s.load_mode && (s.output_on || s.desired_on) && !turning_off) {
            return ControlError::Unsupported;
        }
    }

    if (req.has_r) {
        if (s.type != ModuleType::L1060) {
            return ControlError::Unsupported;
        }
        if (req.r_mohm < hard.min_r_mohm || req.r_mohm > hard.max_r_mohm) {
            return ControlError::OutOfRange;
        }
        // Mode-aware L1060 CR limit check against soft/hard current & power limits.
        // Safety (RECHECK #6): when terminal voltage reads 0 V (<100 mV) and a soft current or
        // power limit is active, assume worst-case eff_max_mv() (soft_max_mv or 60 V hard rating)
        // so 10 mOhm can never slip past a 1 A limit before a source is connected!
        const uint32_t ref_v_mv =
            (s.out_mv >= 100u)
                ? ((s.out_mv > s.soft_max_mv) ? static_cast<uint32_t>(s.out_mv)
                                              : static_cast<uint32_t>(s.soft_max_mv))
                : ((s.soft_max_ma > 0u || s.soft_max_mw > 0u)
                       ? static_cast<uint32_t>(s.eff_max_mv())
                       : static_cast<uint32_t>(s.soft_max_mv));
        if (ref_v_mv > 0u) {
            // I_ma = V_mv * 1000 / R_mohm; check V_mv * 1000 > max_ma * R_mohm
            if (max_ma > 0u &&
                static_cast<uint64_t>(ref_v_mv) * 1000ull >
                    static_cast<uint64_t>(max_ma) * static_cast<uint64_t>(req.r_mohm)) {
                return ControlError::Clamped;
            }
            // P_mw = V_mv^2 / R_mohm; check V_mv^2 > max_mw * R_mohm
            if (max_mw > 0u &&
                static_cast<uint64_t>(ref_v_mv) * static_cast<uint64_t>(ref_v_mv) >
                    static_cast<uint64_t>(max_mw) * static_cast<uint64_t>(req.r_mohm)) {
                return ControlError::Clamped;
            }
        }
    }

    if (req.has_p) {
        if (s.type != ModuleType::L1060) {
            return ControlError::Unsupported;
        }
        if (req.p_mw < hard.min_p_mw || req.p_mw > hard.max_p_mw) {
            return ControlError::OutOfRange;
        }
        if (s.soft_max_mw > 0u && req.p_mw > s.soft_max_mw) {
            return ControlError::Clamped;
        }
        // Mode-aware L1060 CP check against soft/hard current limit.
        // Safety (RECHECK #6): when terminal voltage reads 0 V (<100 mV) and a soft current
        // limit below hard rating is active, use a conservative 1 V floor so high CP (e.g. 100 W)
        // cannot bypass soft_max_ma before the source is connected!
        const uint32_t v_ref_cp =
            (s.out_mv >= 100u)
                ? static_cast<uint32_t>(s.out_mv)
                : ((s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma) ? 1000u : 0u);
        if (v_ref_cp > 0u && max_ma > 0u) {
            // I_ma = P_mw * 1000 / V_mv
            if (static_cast<uint64_t>(req.p_mw) * 1000ull >
                static_cast<uint64_t>(max_ma) * static_cast<uint64_t>(v_ref_cp)) {
                return ControlError::Clamped;
            }
        }
    }

    raw_v_out = 0;
    if (req.has_v) {
        if (hard.max_mv == 0u) {
            return ControlError::Unsupported;
        }
        if (s.soft_max_mv > 0u && req.v_mv > s.soft_max_mv) {
            return ControlError::Clamped;
        }
        if (req.v_mv < hard.min_mv || req.v_mv > hard.max_mv) {
            return ControlError::OutOfRange;
        }
        raw_v_out = inverse_trim_u16(req.v_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
        // Safety (REVIEW #4): enforce BOTH soft and hard limits on the post-cal_trim wire value!
        if (s.soft_max_mv > 0u && raw_v_out > s.soft_max_mv) {
            return ControlError::Clamped;
        }
        if (raw_v_out < hard.min_mv || raw_v_out > hard.max_mv) {
            return ControlError::OutOfRange;
        }
        // L1060 CV guard (RECHECK #6): in CV mode L1060 sinks up to full 10 A whenever
        // V_source > V_set, so under a soft current limit below hard rating reject near-short
        // CV (< 0.5 V), any CV below measured source voltage, or unverified CV at 0 V without a
        // covering soft_max_mv.
        if (s.type == ModuleType::L1060 && eff_load_mode == LoadMode::CV &&
            s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma) {
            const uint32_t min_v = (raw_v_out < req.v_mv) ? raw_v_out : req.v_mv;
            if (min_v < 500u || s.out_mv > min_v ||
                (s.out_mv < 100u && (s.soft_max_mv == 0u || min_v < s.soft_max_mv))) {
                return ControlError::Clamped;
            }
        }
    }

    raw_i_out = 0;
    if (req.has_i) {
        if (hard.max_ma == 0u) {
            return ControlError::Unsupported;
        }
        if (s.soft_max_ma > 0u && req.i_ma > s.soft_max_ma) {
            return ControlError::Clamped;
        }
        if (req.i_ma < hard.min_ma || req.i_ma > hard.max_ma) {
            return ControlError::OutOfRange;
        }
        raw_i_out = inverse_trim_u16(req.i_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
        // Safety (REVIEW #4): enforce BOTH soft and hard limits on the post-cal_trim wire value!
        if (s.soft_max_ma > 0u && raw_i_out > s.soft_max_ma) {
            return ControlError::Clamped;
        }
        if (raw_i_out < hard.min_ma || raw_i_out > hard.max_ma) {
            return ControlError::OutOfRange;
        }
        // L1060 CC check against effective power limit when terminal voltage is present.
        if (s.type == ModuleType::L1060 && s.out_mv > 0u && max_mw > 0u) {
            const uint32_t worst_i = (raw_i_out > req.i_ma) ? raw_i_out : req.i_ma;
            if (static_cast<uint64_t>(s.out_mv) * static_cast<uint64_t>(worst_i) >
                static_cast<uint64_t>(max_mw) * 1000ull) {
                return ControlError::Clamped;
            }
        }
    }

    // PSU power rating & soft power limit check (enforces P905 90 W, P906 300 W, and soft_max_mw)
    // using conservative max(echoed, pending-dirty) for the unspecified axis and BOTH user & wire values.
    if (is_psu(s.type) && (req.has_v || req.has_i)) {
        const uint32_t eff_v = req.has_v ? static_cast<uint32_t>(req.v_mv) : conservative_v_mv(s);
        const uint32_t eff_i = req.has_i ? static_cast<uint32_t>(req.i_ma) : conservative_i_ma(s);
        const uint32_t eff_raw_v =
            req.has_v ? static_cast<uint32_t>(raw_v_out) : conservative_raw_v_mv(s);
        const uint32_t eff_raw_i =
            req.has_i ? static_cast<uint32_t>(raw_i_out) : conservative_raw_i_ma(s);
        if (exceeds_power_limit(s, eff_v, eff_i) || exceeds_power_limit(s, eff_raw_v, eff_raw_i)) {
            return ControlError::Clamped;
        }
    }

    // Safety (REVIEW #6 & #9): whenever enabling output (or switching L1060 mode), validate the
    // existing/target setpoints against current effective V/I/W limits so stale or pre-limit
    // setpoints can never be energized!
    if ((req.has_on && req.on) || (req.has_mode && s.type == ModuleType::L1060 && !turning_off)) {
        if (is_psu(s.type)) {
            const uint32_t eff_v =
                req.has_v ? static_cast<uint32_t>(req.v_mv) : conservative_v_mv(s);
            const uint32_t eff_i =
                req.has_i ? static_cast<uint32_t>(req.i_ma) : conservative_i_ma(s);
            const uint32_t eff_raw_v =
                req.has_v ? static_cast<uint32_t>(raw_v_out) : conservative_raw_v_mv(s);
            const uint32_t eff_raw_i =
                req.has_i ? static_cast<uint32_t>(raw_i_out) : conservative_raw_i_ma(s);
            if ((max_mv > 0u && (eff_v > max_mv || eff_raw_v > max_mv)) ||
                (max_ma > 0u && (eff_i > max_ma || eff_raw_i > max_ma)) ||
                exceeds_power_limit(s, eff_v, eff_i) ||
                exceeds_power_limit(s, eff_raw_v, eff_raw_i)) {
                return ControlError::Clamped;
            }
        } else if (s.type == ModuleType::L1060) {
            switch (eff_load_mode) {
                case LoadMode::CC: {
                    const uint32_t eff_i =
                        req.has_i ? static_cast<uint32_t>(req.i_ma) : conservative_i_ma(s);
                    const uint32_t eff_raw_i =
                        req.has_i ? static_cast<uint32_t>(raw_i_out) : conservative_raw_i_ma(s);
                    if (max_ma > 0u && (eff_i > max_ma || eff_raw_i > max_ma)) {
                        return ControlError::Clamped;
                    }
                    const uint32_t worst_i = (eff_raw_i > eff_i) ? eff_raw_i : eff_i;
                    if (s.out_mv > 0u && max_mw > 0u &&
                        static_cast<uint64_t>(s.out_mv) * static_cast<uint64_t>(worst_i) >
                            static_cast<uint64_t>(max_mw) * 1000ull) {
                        return ControlError::Clamped;
                    }
                    break;
                }
                case LoadMode::CV: {
                    const uint32_t eff_v =
                        req.has_v ? static_cast<uint32_t>(req.v_mv) : conservative_v_mv(s);
                    const uint32_t eff_raw_v =
                        req.has_v ? static_cast<uint32_t>(raw_v_out) : conservative_raw_v_mv(s);
                    if (max_mv > 0u && (eff_v > max_mv || eff_raw_v > max_mv)) {
                        return ControlError::Clamped;
                    }
                    if (s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma) {
                        const uint32_t min_v =
                            (eff_raw_v > 0u && eff_raw_v < eff_v) ? eff_raw_v : eff_v;
                        if (min_v < 500u || s.out_mv > min_v ||
                            (s.out_mv < 100u && (s.soft_max_mv == 0u || min_v < s.soft_max_mv))) {
                            return ControlError::Clamped;
                        }
                    }
                    break;
                }
                case LoadMode::CR: {
                    const uint32_t eff_r =
                        req.has_r ? req.r_mohm
                                  : (((s.desired_dirty_mask & kDesiredResistance) != 0u)
                                         ? s.desired_r_mohm
                                         : s.set_r_mohm);
                    const uint32_t ref_v_mv =
                        (s.out_mv >= 100u)
                            ? ((s.out_mv > s.soft_max_mv) ? static_cast<uint32_t>(s.out_mv)
                                                          : static_cast<uint32_t>(s.soft_max_mv))
                            : ((s.soft_max_ma > 0u || s.soft_max_mw > 0u)
                                   ? static_cast<uint32_t>(s.eff_max_mv())
                                   : static_cast<uint32_t>(s.soft_max_mv));
                    if (eff_r > 0u && ref_v_mv > 0u) {
                        if (max_ma > 0u &&
                            static_cast<uint64_t>(ref_v_mv) * 1000ull >
                                static_cast<uint64_t>(max_ma) * static_cast<uint64_t>(eff_r)) {
                            return ControlError::Clamped;
                        }
                        if (max_mw > 0u &&
                            static_cast<uint64_t>(ref_v_mv) * static_cast<uint64_t>(ref_v_mv) >
                                static_cast<uint64_t>(max_mw) * static_cast<uint64_t>(eff_r)) {
                            return ControlError::Clamped;
                        }
                    }
                    break;
                }
                case LoadMode::CP: {
                    const uint32_t eff_p =
                        req.has_p ? req.p_mw
                                  : (((s.desired_dirty_mask & kDesiredPower) != 0u)
                                         ? s.desired_p_mw
                                         : s.set_p_mw);
                    if (max_mw > 0u && eff_p > max_mw) {
                        return ControlError::Clamped;
                    }
                    const uint32_t v_ref_cp =
                        (s.out_mv >= 100u)
                            ? static_cast<uint32_t>(s.out_mv)
                            : ((s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma) ? 1000u : 0u);
                    if (v_ref_cp > 0u && max_ma > 0u &&
                        static_cast<uint64_t>(eff_p) * 1000ull >
                            static_cast<uint64_t>(max_ma) * static_cast<uint64_t>(v_ref_cp)) {
                        return ControlError::Clamped;
                    }
                    break;
                }
                default:
                    break;
            }
        }
    }

    (void)will_be_on;
    return ControlError::None;
}

ControlError SlotManager::request_set(uint8_t idx, const SetRequest& req,
                                      bool from_host) noexcept {
    if (req.empty()) {
        return ControlError::None;
    }

    // Safety (REVIEW #5 / spec Radio link): OFF is ALWAYS attempted — even when combined with
    // other fields on a locked, offline, error-flagged, remote-locked, or out-of-range slot!
    const bool wants_off = req.has_on && !req.on;
    const bool pure_off = wants_off &&
                          !req.has_v && !req.has_i && !req.has_r &&
                          !req.has_p && !req.has_mode;
    if (wants_off) {
        const ControlError off_err = check_writable(idx, /*allow_off_bypass=*/true, from_host);
        if (off_err != ControlError::None) {
            return off_err;
        }
        queue_output_off_unchecked(idx);
        if (pure_off) {
            return ControlError::None;
        }
    }

    uint16_t raw_v = 0;
    uint16_t raw_i = 0;
    const ControlError err = validate_set_request(idx, req, raw_v, raw_i, from_host);
    if (err != ControlError::None) {
        if (idx < kNumSlots && !wants_off) {
            slots_[idx].last_error = err;
        }
        return err;
    }

    SlotState& s = slots_[idx];
    const uint8_t prev_dirty = s.desired_dirty_mask;
    const bool was_pending_on = ((prev_dirty & kDesiredOutput) != 0u) && s.desired_on;
    // All checks passed: commit fields atomically.
    s.desired_valid = true;
    uint8_t new_dirty = 0;
    if (req.has_v) {
        s.desired_mv = req.v_mv;
        s.desired_raw_mv = raw_v;
        new_dirty |= kDesiredVoltage;
    }
    if (req.has_i) {
        s.desired_ma = req.i_ma;
        s.desired_raw_ma = raw_i;
        new_dirty |= kDesiredCurrent;
    }
    if (req.has_r) {
        s.desired_r_mohm = req.r_mohm;
        new_dirty |= kDesiredResistance;
    }
    if (req.has_p) {
        s.desired_p_mw = req.p_mw;
        new_dirty |= kDesiredPower;
    }
    if (req.has_mode) {
        s.desired_mode = req.mode;
        new_dirty |= kDesiredMode;
    }
    if (req.has_on) {
        s.desired_on = req.on;
        new_dirty |= kDesiredOutput;
        if (req.on) {
            // Explicit validated ON clears any prior force_off_latched intent.
            s.force_off_latched = false;
            // Safety (RECHECK #5): if an ON is ALREADY pending, do NOT reset ctrl_on_acked_
            // or ctrl_on_tx_attempts_ on redundant on=true updates!
            if (!was_pending_on) {
                ctrl_on_acked_[idx] = false;
                ctrl_on_tx_attempts_[idx] = 0u;
            }
            if (from_host) {
                host_enabled_mask_ |= static_cast<uint8_t>(1u << idx);
            }
        } else {
            s.force_off_latched = true;
            ctrl_on_acked_[idx] = false;
            ctrl_on_tx_attempts_[idx] = 0u;
            host_enabled_mask_ =
                static_cast<uint8_t>(host_enabled_mask_ & ~static_cast<uint8_t>(1u << idx));
        }
    }

    const uint8_t target_bit = dirty_bit_for_reg(ctrl_target_reg_[idx]);
    s.desired_dirty_mask |= new_dirty;
    s.confirm_state = ConfirmState::Pending;
    s.last_error = ControlError::None;

    // Safety (REVIEW #6 / RECHECK #5): never reset an in-flight or backing-off ON's retry
    // budget when unrelated V/I setters or redundant on=true updates arrive!
    const bool redundant_on_only = was_pending_on && (new_dirty == kDesiredOutput) && req.has_on && req.on;
    const bool touches_inflight =
        !redundant_on_only &&
        ((prev_dirty == 0u) ||
         (!ctrl_awaiting_reply_[idx] &&
          !(was_pending_on && ctrl_target_reg_[idx] == CtrlReg::Output &&
            (new_dirty & static_cast<uint8_t>(~kDesiredOutput)) == 0u)) ||
         ((new_dirty & target_bit) != 0u && !(was_pending_on && target_bit == kDesiredOutput)));
    if (touches_inflight) {
        s.confirm_retries = 0;
        s.confirm_polls_waited = 0;
        ctrl_awaiting_reply_[idx] = false;
        ctrl_retry_not_before_ms_[idx] = 0;
    }
    return ControlError::None;
}

ControlError SlotManager::apply_preset(const config::Preset& preset, bool from_host) noexcept {
    if (read_only_) {
        return ControlError::ReadOnly;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    if (!preset.valid) {
        return ControlError::OutOfRange;
    }

    uint8_t applied = 0;
    ControlError first_err = ControlError::None;

    for (uint8_t s = 0; s < kNumSlots; ++s) {
        const config::Preset::SlotPreset& sp = preset.slots[s];
        if (!sp.active || !slots_[s].paired) {
            continue;
        }

        const SlotState& st = slots_[s];
        // Safety: preset recall ALWAYS forces outputs OFF on every active slot first,
        // including slots with a pending desired_on or offline slots.
        if (st.output_on || st.desired_on) {
            queue_output_off_unchecked(s);
        }

        if (st.link == LinkStatus::Offline || !st.info_synced) {
            if (first_err == ControlError::None) {
                first_err = ControlError::Offline;
            }
            continue;
        }

        SetRequest req{};
        req.has_on = true;
        req.on = false;

        if (is_psu(st.type)) {
            if (sp.v_mv > 0u) {
                req.has_v = true;
                req.v_mv = sp.v_mv;
            }
            req.has_i = true;
            req.i_ma = sp.i_ma;
        } else if (st.type == ModuleType::L1060) {
            const LoadMode lm = (sp.mode <= 3u) ? static_cast<LoadMode>(sp.mode) : LoadMode::CC;
            req.has_mode = true;
            req.mode = lm;
            bool has_mode_sp = false;
            switch (lm) {
                case LoadMode::CC:
                    if (sp.i_ma > 0u) {
                        req.has_i = true;
                        req.i_ma = sp.i_ma;
                        has_mode_sp = true;
                    }
                    break;
                case LoadMode::CV:
                    if (sp.v_mv > 0u) {
                        req.has_v = true;
                        req.v_mv = sp.v_mv;
                        has_mode_sp = true;
                    }
                    break;
                case LoadMode::CR:
                    if (sp.r_mohm > 0u) {
                        req.has_r = true;
                        req.r_mohm = sp.r_mohm;
                        has_mode_sp = true;
                    }
                    break;
                case LoadMode::CP:
                    if (sp.p_mw > 0u) {
                        req.has_p = true;
                        req.p_mw = sp.p_mw;
                        has_mode_sp = true;
                    }
                    break;
                default:
                    break;
            }
            if (!has_mode_sp) {
                // Refuse sending L1060 mode alone without a known active-mode setpoint.
                if (first_err == ControlError::None || first_err == ControlError::Offline) {
                    first_err = ControlError::OutOfRange;
                }
                continue;
            }
        }

        const ControlError e = request_set(s, req, from_host);
        if (e == ControlError::None) {
            ++applied;
        } else {
            if (st.output_on || st.desired_on) {
                queue_output_off_unchecked(s);
            }
            if (first_err == ControlError::None || first_err == ControlError::Offline) {
                first_err = e;
            }
        }
    }

    if (applied > 0u && (first_err == ControlError::None || first_err == ControlError::Offline)) {
        return ControlError::None;
    }
    return (first_err != ControlError::None) ? first_err : ControlError::NotPaired;
}

ControlError SlotManager::set_group_output(uint8_t member_mask, bool on, bool from_host) noexcept {
    if (read_only_) {
        return ControlError::ReadOnly;
    }
    if (on && from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    const uint8_t mask = static_cast<uint8_t>(member_mask & paired_mask());
    if (mask == 0u) {
        return ControlError::NotPaired;
    }

    SetRequest req{};
    req.has_on = true;
    req.on = on;

    if (on) {
        // Atomic validation: verify link, lock, error, trip, AND current soft/hard limits
        // for EVERY group member before enabling ANY member.
        for (uint8_t s = 0; s < kNumSlots; ++s) {
            if ((mask & static_cast<uint8_t>(1u << s)) == 0u) {
                continue;
            }
            uint16_t dummy_v = 0;
            uint16_t dummy_i = 0;
            const ControlError e = validate_set_request(s, req, dummy_v, dummy_i, from_host);
            if (e != ControlError::None) {
                slots_[s].last_error = e;
                return e;
            }
        }
    }

    for (uint8_t s = 0; s < kNumSlots; ++s) {
        if ((mask & static_cast<uint8_t>(1u << s)) != 0u) {
            (void)request_set(s, req, from_host);
        }
    }
    return ControlError::None;
}

ControlError SlotManager::set_tracked_voltage(uint8_t member_mask, uint16_t v_mv,
                                              bool from_host) noexcept {
    if (read_only_) {
        return ControlError::ReadOnly;
    }
    if (from_host && remote_locked_) {
        return ControlError::RemoteLocked;
    }
    // Safety (ui-logic#3): limit tracked voltage to PSU slots only (never overwrite L1060 CV reg).
    uint8_t mask = 0u;
    for (uint8_t s = 0; s < kNumSlots; ++s) {
        if ((member_mask & static_cast<uint8_t>(1u << s)) != 0u &&
            slots_[s].paired && is_psu(slots_[s].type)) {
            mask |= static_cast<uint8_t>(1u << s);
        }
    }
    if (mask == 0u) {
        return ControlError::NotPaired;
    }

    SetRequest req{};
    req.has_v = true;
    req.v_mv = v_mv;

    // Atomic validation across all PSU group members before queuing any write.
    for (uint8_t s = 0; s < kNumSlots; ++s) {
        if ((mask & static_cast<uint8_t>(1u << s)) == 0u) {
            continue;
        }
        uint16_t dummy_v = 0;
        uint16_t dummy_i = 0;
        const ControlError e = validate_set_request(s, req, dummy_v, dummy_i, from_host);
        if (e != ControlError::None) {
            slots_[s].last_error = e;
            return e;
        }
    }

    for (uint8_t s = 0; s < kNumSlots; ++s) {
        if ((mask & static_cast<uint8_t>(1u << s)) != 0u) {
            (void)request_set(s, req, from_host);
        }
    }
    return ControlError::None;
}

void SlotManager::request_all_off() noexcept {
    if (read_only_) {
        return;
    }
    // Safety (P1): emergency ALL-OFF immediately resumes RF if paused for Guided Pairing.
    if (paused_) {
        set_paused(false);
    }
    host_enabled_mask_ = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        SlotState& s = slots_[i];
        if (!s.paired) {
            continue;
        }
        // Latch persistent force_off on EVERY paired slot so even an offline slot that
        // comes back online still ON is forced OFF on its very first reply!
        if (s.link != LinkStatus::Offline || s.output_on || s.desired_on) {
            queue_output_off_unchecked(i);
        } else {
            s.force_off_latched = true;
            s.desired_on = false;
            s.desired_dirty_mask =
                static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredOutput);
            ctrl_awaiting_reply_[i] = false;
            ctrl_on_acked_[i] = false;
            ctrl_retry_not_before_ms_[i] = 0;
            // Do not leave confirm_state stuck Pending when dirty mask becomes empty (*OPC? fix).
            if (s.desired_dirty_mask == 0u && s.confirm_state == ConfirmState::Pending) {
                s.confirm_state = ConfirmState::Idle;
            }
        }
    }
}

void SlotManager::trigger_host_watchdog_off() noexcept {
    if (read_only_) {
        return;
    }
    // Safety (P1): watchdog trip immediately resumes RF if paused for Guided Pairing.
    if (paused_) {
        set_paused(false);
    }
    const uint8_t mask = host_enabled_mask_;
    host_enabled_mask_ = 0;
    for (uint8_t i = 0; i < kNumSlots; ++i) {
        const SlotState& s = slots_[i];
        if (!s.paired) {
            continue;
        }
        // Safety (RECHECK #1): force-OFF any slot that was host_enabled OR currently reports
        // output_on OR has desired_on so a missed/failed confirm can NEVER leave a module ON!
        if ((mask & static_cast<uint8_t>(1u << i)) != 0u || s.output_on || s.desired_on) {
            queue_output_off_unchecked(i);
        }
    }
}

ControlError SlotManager::set_desired_voltage(uint8_t idx, uint16_t mv) noexcept {
    SetRequest req{};
    req.has_v = true;
    req.v_mv = mv;
    return request_set(idx, req, /*from_host=*/false);
}

ControlError SlotManager::set_desired_current(uint8_t idx, uint16_t ma) noexcept {
    SetRequest req{};
    req.has_i = true;
    req.i_ma = ma;
    return request_set(idx, req, /*from_host=*/false);
}

ControlError SlotManager::set_desired_vi(uint8_t idx, uint16_t mv, uint16_t ma) noexcept {
    SetRequest req{};
    req.has_v = true;
    req.v_mv = mv;
    req.has_i = true;
    req.i_ma = ma;
    return request_set(idx, req, /*from_host=*/false);
}

ControlError SlotManager::set_desired_resistance(uint8_t idx, uint32_t mohm) noexcept {
    SetRequest req{};
    req.has_r = true;
    req.r_mohm = mohm;
    return request_set(idx, req, /*from_host=*/false);
}

ControlError SlotManager::set_desired_power(uint8_t idx, uint32_t mw) noexcept {
    SetRequest req{};
    req.has_p = true;
    req.p_mw = mw;
    return request_set(idx, req, /*from_host=*/false);
}

ControlError SlotManager::set_desired_load_mode(uint8_t idx, LoadMode mode) noexcept {
    SetRequest req{};
    req.has_mode = true;
    req.mode = mode;
    return request_set(idx, req, /*from_host=*/false);
}

ControlError SlotManager::set_desired_output(uint8_t idx, bool on) noexcept {
    SetRequest req{};
    req.has_on = true;
    req.on = on;
    return request_set(idx, req, /*from_host=*/false);
}

bool SlotManager::find_next_paired_slot(uint8_t& out_idx, uint32_t now_ms) noexcept {
    for (uint8_t step = 0; step < kNumSlots; ++step) {
        const uint8_t cand = static_cast<uint8_t>((poll_cursor_ + step) % kNumSlots);
        const SlotState& s = slots_[cand];
        if (!s.paired) {
            continue;
        }
        if (s.link == LinkStatus::Offline && offline_polled_[cand] &&
            s.desired_dirty_mask == 0u &&
            (now_ms - last_offline_poll_ms_[cand]) < kOfflinePollIntervalMs) {
            continue;
        }
        out_idx = cand;
        poll_cursor_ = static_cast<uint8_t>((cand + 1u) % kNumSlots);
        return true;
    }
    return false;
}

bool SlotManager::pick_next_ctrl_field(const SlotState& s, CtrlReg& reg_out,
                                       uint32_t& val_out) const noexcept {
    const uint8_t dirty = s.desired_dirty_mask;
    if (dirty == 0u) {
        return false;
    }

    // 1. Turning OFF always has highest safety priority.
    if ((dirty & kDesiredOutput) != 0u && !s.desired_on) {
        reg_out = CtrlReg::Output;
        val_out = 0u;
        return true;
    }

    // Never transmit non-OFF control frames to locked, error-flagged, or tripped slots.
    if (s.locked || s.error_flags != 0u || s.is_tripped()) {
        return false;
    }

    // 2. When both voltage and current are changing, send whichever decreases first.
    const bool v_dirty = (dirty & kDesiredVoltage) != 0u;
    const bool i_dirty = (dirty & kDesiredCurrent) != 0u;
    if (v_dirty && i_dirty) {
        const bool v_dec = s.desired_raw_mv < s.raw_set_mv;
        const bool i_dec = s.desired_raw_ma < s.raw_set_ma;
        if (i_dec && !v_dec) {
            reg_out = CtrlReg::Current;
            val_out = s.desired_raw_ma;
            return true;
        }
        reg_out = CtrlReg::Voltage;
        val_out = s.desired_raw_mv;
        return true;
    }
    if (v_dirty) {
        reg_out = CtrlReg::Voltage;
        val_out = s.desired_raw_mv;
        return true;
    }
    if (i_dirty) {
        reg_out = CtrlReg::Current;
        val_out = s.desired_raw_ma;
        return true;
    }

    // 3. L1060 resistance & power setpoints BEFORE switching mode (0x0B) so the new mode
    // never runs briefly on a stale setpoint.
    if ((dirty & kDesiredResistance) != 0u) {
        reg_out = CtrlReg::Resistance;
        val_out = s.desired_r_mohm;
        return true;
    }
    if ((dirty & kDesiredPower) != 0u) {
        reg_out = CtrlReg::Power;
        val_out = s.desired_p_mw;
        return true;
    }

    // 4. L1060 load mode change (0x0B) after setpoints, before Output ON.
    if ((dirty & kDesiredMode) != 0u) {
        reg_out = CtrlReg::LoadMode;
        val_out = static_cast<uint32_t>(s.desired_mode);
        return true;
    }

    // 5. Turning ON is always sent last (after setpoints/mode are confirmed).
    if ((dirty & kDesiredOutput) != 0u && s.desired_on) {
        reg_out = CtrlReg::Output;
        val_out = 1u;
        return true;
    }

    return false;
}

void SlotManager::latch_supervisory_trip(uint8_t idx, TripReason reason) noexcept {
    SlotState& s = slots_[idx];
    const bool new_trip = (s.trip_reason == TripReason::None);
    if (new_trip) {
        s.trip_reason = reason;
    }
    s.last_error = ControlError::Tripped;
    // Safety (RECHECK): cancel queued non-OFF setpoints so they do not stall *OPC? or fire
    // automatically after clear_trip().
    cancel_non_off_pending(idx, ControlError::Tripped, /*emit_event=*/!new_trip);
    if (!read_only_) {
        // Do NOT reset confirm_polls_waited / confirm_retries if OFF is already actively pending,
        // otherwise repeated fault-condition polls would prevent OFF re-transmission!
        if ((s.desired_dirty_mask & kDesiredOutput) == 0u || s.desired_on) {
            queue_output_off_unchecked(idx);
        } else {
            s.force_off_latched = true;
        }
    } else {
        s.force_off_latched = true;
    }
    if (new_trip) {
        push_async_event(idx, ControlError::Tripped, reason);
    }
}

void SlotManager::evaluate_supervisory(uint8_t idx) noexcept {
    SlotState& s = slots_[idx];

    // 1. Supervisory trips (OVP / OCP / OPP / OTP / Timer) at the poll rate while ON.
    if (s.output_on) {
        const uint16_t max_mv = s.eff_max_mv();
        const uint16_t max_ma = s.eff_max_ma();
        const uint32_t max_mw = s.eff_max_mw();
        const uint32_t raw_out_mw = static_cast<uint32_t>(
            (static_cast<uint64_t>(s.raw_out_mv) * static_cast<uint64_t>(s.raw_out_ma) + 500ull) /
            1000ull);
        const uint32_t trimmed_out_mw = s.out_mw();

        TripReason trig = TripReason::None;
        if (max_mv > 0u) {
            const uint32_t margin_mv = (max_mv / 50u > 100u) ? (max_mv / 50u) : 100u;
            if (static_cast<uint32_t>(s.out_mv) > static_cast<uint32_t>(max_mv) + margin_mv ||
                static_cast<uint32_t>(s.raw_out_mv) > static_cast<uint32_t>(max_mv) + margin_mv) {
                trig = TripReason::Ovp;
            }
        }
        if (trig == TripReason::None && max_ma > 0u) {
            const uint32_t margin_ma = (max_ma / 50u > 50u) ? (max_ma / 50u) : 50u;
            if (static_cast<uint32_t>(s.out_ma) > static_cast<uint32_t>(max_ma) + margin_ma ||
                static_cast<uint32_t>(s.raw_out_ma) > static_cast<uint32_t>(max_ma) + margin_ma) {
                trig = TripReason::Ocp;
            }
        }
        if (trig == TripReason::None && max_mw > 0u) {
            const uint32_t margin_mw = (max_mw / 50u > 200u) ? (max_mw / 50u) : 200u;
            if (trimmed_out_mw > max_mw + margin_mw || raw_out_mw > max_mw + margin_mw) {
                trig = TripReason::Opp;
            }
        }
        if (trig == TripReason::None && s.temp_dc > s.eff_otp_dc()) {
            trig = TripReason::Otp;
        }
        if (trig == TripReason::None && s.trip_timer_s > 0u &&
            (s.on_ms / 1000u) >= s.trip_timer_s) {
            trig = TripReason::Timer;
        }
        if (trig != TripReason::None) {
            latch_supervisory_trip(idx, trig);
        }
    }

    // 2. Measurement-vs-setting mismatch detection (debounced over kMismatchDebouncePolls).
    if (!s.output_on || s.desired_dirty_mask != 0u) {
        s.mismatch_polls = 0u;
        s.mismatch = false;
        return;
    }

    bool raw_mismatch = false;
    if (is_psu(s.type)) {
        if (s.mode == OperatingMode::CV && (s.echo_valid_mask & kEchoVoltage) != 0u) {
            const uint32_t tol_mv = (s.set_mv / 10u > 250u) ? (s.set_mv / 10u) : 250u;
            if (abs_diff_u32(s.out_mv, s.set_mv) > tol_mv) {
                raw_mismatch = true;
            }
            // Input collapse under CV on a buck PSU (spec example).
            if (s.in_mv > 0u && s.set_mv > 500u &&
                static_cast<uint32_t>(s.in_mv) + 500u < static_cast<uint32_t>(s.set_mv)) {
                raw_mismatch = true;
            }
        } else if (s.mode == OperatingMode::CC && (s.echo_valid_mask & kEchoCurrent) != 0u) {
            const uint32_t tol_ma = (s.set_ma / 10u > 100u) ? (s.set_ma / 10u) : 100u;
            if (abs_diff_u32(s.out_ma, s.set_ma) > tol_ma) {
                raw_mismatch = true;
            }
        }
    } else if (s.type == ModuleType::L1060) {
        if (s.load_mode == LoadMode::CC && (s.echo_valid_mask & kEchoCurrent) != 0u &&
            s.out_mv >= 500u) {
            const uint32_t tol_ma = (s.set_ma / 10u > 100u) ? (s.set_ma / 10u) : 100u;
            if (abs_diff_u32(s.out_ma, s.set_ma) > tol_ma) {
                raw_mismatch = true;
            }
        } else if (s.load_mode == LoadMode::CV && (s.echo_valid_mask & kEchoVoltage) != 0u &&
                   s.out_ma >= 50u) {
            const uint32_t tol_mv = (s.set_mv / 10u > 250u) ? (s.set_mv / 10u) : 250u;
            if (abs_diff_u32(s.out_mv, s.set_mv) > tol_mv) {
                raw_mismatch = true;
            }
        } else if (s.load_mode == LoadMode::CP && (s.echo_valid_mask & kEchoPower) != 0u &&
                   s.out_mv >= 500u) {
            const uint32_t tol_mw = (s.set_p_mw / 10u > 500u) ? (s.set_p_mw / 10u) : 500u;
            if (abs_diff_u32(s.out_mw(), s.set_p_mw) > tol_mw) {
                raw_mismatch = true;
            }
        } else if (s.load_mode == LoadMode::CR && (s.echo_valid_mask & kEchoResistance) != 0u &&
                   s.set_r_mohm > 0u && s.out_mv >= 500u && s.out_ma >= 50u) {
            const uint32_t exp_ma = static_cast<uint32_t>(
                (static_cast<uint64_t>(s.out_mv) * 1000ull) / static_cast<uint64_t>(s.set_r_mohm));
            const uint32_t hard_ma = module_ratings(s.type).max_ma;
            const uint32_t clamped_exp = (exp_ma > hard_ma) ? hard_ma : exp_ma;
            const uint32_t tol_ma = (clamped_exp / 10u > 100u) ? (clamped_exp / 10u) : 100u;
            if (abs_diff_u32(s.out_ma, clamped_exp) > tol_ma) {
                raw_mismatch = true;
            }
        }
    }

    if (raw_mismatch) {
        if (s.mismatch_polls < kMismatchDebouncePolls) {
            ++s.mismatch_polls;
        }
        if (s.mismatch_polls >= kMismatchDebouncePolls) {
            s.mismatch = true;
        }
    } else {
        s.mismatch_polls = 0u;
        s.mismatch = false;
    }
}

void SlotManager::cancel_non_off_pending(uint8_t idx, ControlError reason,
                                         bool emit_event) noexcept {
    SlotState& s = slots_[idx];
    const uint8_t keep_off =
        ((s.desired_dirty_mask & kDesiredOutput) != 0u && !s.desired_on) ? kDesiredOutput : 0u;
    const uint8_t dropped = static_cast<uint8_t>(s.desired_dirty_mask & ~keep_off);
    if (dropped == 0u) {
        return;
    }
    s.desired_dirty_mask = keep_off;
    if ((dropped & kDesiredOutput) != 0u && s.desired_on) {
        s.desired_on = false;
        ctrl_on_acked_[idx] = false;
        ctrl_on_tx_attempts_[idx] = 0u;
        // Safety (RECHECK #1): keep host_enabled_mask_ latched until telemetry confirms output_on == false.
    }
    if (keep_off == 0u) {
        s.confirm_state = ConfirmState::Failed;
        s.last_error = reason;
        ctrl_awaiting_reply_[idx] = false;
        ctrl_retry_not_before_ms_[idx] = 0;
    } else if (ctrl_target_reg_[idx] != CtrlReg::Output) {
        ctrl_awaiting_reply_[idx] = false;
        ctrl_retry_not_before_ms_[idx] = 0;
    }
    if (emit_event) {
        push_async_event(idx, reason);
    }
}

void SlotManager::start_poll_slot(uint8_t idx, uint32_t now_ms) noexcept {
    SlotState& s = slots_[idx];
    const bool selected = (idx == focused_slot_);
    uint8_t tx_pkt[kPacketSize]{};

    active_slot_ = idx;
    active_is_info_ = false;
    active_is_ctrl_ = false;
    active_ctrl_reg_ = CtrlReg::Output;

    const bool ctrl_retry_ready =
        (ctrl_retry_not_before_ms_[idx] == 0u) ||
        (static_cast<int32_t>(now_ms - ctrl_retry_not_before_ms_[idx]) >= 0);

    const bool pending_off =
        !read_only_ && s.type != ModuleType::Unknown &&
        ((s.desired_dirty_mask & kDesiredOutput) != 0u && !s.desired_on);

    const uint8_t wire_slot = (s.wire_slot < kNumSlots) ? s.wire_slot : idx;

    // Safety (REVIEW #5 / reconciler#8): transmit OFF even if !info_synced (0x0C needs no cal!).
    if (pending_off && !ctrl_awaiting_reply_[idx] && ctrl_retry_ready) {
        // Control frames always use byte[7]=1 (matching stock wire format regardless of UI focus).
        if (build_ctrl_frame(tx_pkt, s.type, s.uid, wire_slot, /*selected=*/true, CtrlReg::Output, 0u)) {
            active_is_ctrl_ = true;
            active_ctrl_reg_ = CtrlReg::Output;
            ctrl_target_reg_[idx] = CtrlReg::Output;
            ctrl_awaiting_reply_[idx] = true;
            ctrl_retry_not_before_ms_[idx] = 0;
            s.confirm_polls_waited = 0;
        } else {
            build_info_query_09(tx_pkt, s.uid, wire_slot, selected, s.color_rgb565);
            active_is_info_ = true;
        }
    } else if (!s.info_synced) {
        // If we just sent OFF to a slot whose info_synced is still false, poll 0x07/0x0A once
        // to read output_on status and confirm OFF without stalling forever on zero-cal PSUs.
        if (pending_off && ctrl_awaiting_reply_[idx]) {
            build_poll_07_0a(tx_pkt, s.type, s.uid, wire_slot, selected);
        } else {
            build_info_query_09(tx_pkt, s.uid, wire_slot, selected, s.color_rgb565);
            active_is_info_ = true;
        }
    } else if (!read_only_ && s.desired_dirty_mask != 0u && !ctrl_awaiting_reply_[idx] &&
               ctrl_retry_ready) {
        CtrlReg reg = CtrlReg::Output;
        uint32_t val = 0;
        const bool picked = pick_next_ctrl_field(s, reg, val);
        const bool is_on_tx = picked && reg == CtrlReg::Output && val == 1u;
        if (is_on_tx && ctrl_on_acked_[idx]) {
            // Safety (RECHECK #5): ON was already ESB-ACKed earlier (e.g., before an interleaved
            // V/I setter confirmed) — NEVER re-transmit 0x0C=1; passively poll to confirm!
            ctrl_target_reg_[idx] = CtrlReg::Output;
            ctrl_awaiting_reply_[idx] = true;
            ctrl_retry_not_before_ms_[idx] = 0;
            s.confirm_polls_waited = 0;
            build_poll_07_0a(tx_pkt, s.type, s.uid, wire_slot, selected);
        } else if (is_on_tx && ctrl_on_tx_attempts_[idx] >= kMaxConfirmRetries) {
            // Safety (RECHECK #5): hard cap ON TX attempts across interleaved setter streams.
            // Safety (RECHECK #1): keep host_enabled_mask_ latched until telemetry confirms OFF.
            s.desired_on = false;
            s.desired_dirty_mask = 0u;
            s.confirm_state = ConfirmState::Failed;
            s.last_error = ControlError::NotConfirmed;
            ctrl_awaiting_reply_[idx] = false;
            ctrl_on_acked_[idx] = false;
            ctrl_on_tx_attempts_[idx] = 0u;
            ctrl_retry_not_before_ms_[idx] = 0;
            push_async_event(idx, ControlError::NotConfirmed);
            build_poll_07_0a(tx_pkt, s.type, s.uid, wire_slot, selected);
        } else if (picked &&
                   build_ctrl_frame(tx_pkt, s.type, s.uid, wire_slot, /*selected=*/true, reg, val)) {
            if (is_on_tx && ctrl_on_tx_attempts_[idx] < 255u) {
                ++ctrl_on_tx_attempts_[idx];
            }
            active_is_ctrl_ = true;
            active_ctrl_reg_ = reg;
            ctrl_target_reg_[idx] = reg;
            ctrl_awaiting_reply_[idx] = true;
            ctrl_retry_not_before_ms_[idx] = 0;
            s.confirm_polls_waited = 0;
        } else {
            build_poll_07_0a(tx_pkt, s.type, s.uid, wire_slot, selected);
        }
    } else {
        build_poll_07_0a(tx_pkt, s.type, s.uid, wire_slot, selected);
    }

    ++s.tx_count;
    const bool acked = radio_.tx_packet(s.rf_ch, s.addr, tx_pkt);
    if (acked) {
        ++s.ack_count;
        offline_polled_[idx] = false;
        if (active_is_ctrl_ && active_ctrl_reg_ == CtrlReg::Output && s.desired_on) {
            // Safety (REVIEW #6): mark ON frame ESB-acknowledged so it is NEVER re-transmitted
            // if the module turns itself off (OCP/OPP trip or front-panel OFF).
            ctrl_on_acked_[idx] = true;
        }
        // Only clear MAX_RT miss streak when recovering from Offline; while Online, only valid
        // RX replies clear missed_consecutive so frozen/reply-less links still transition Stale/Offline.
        if (active_is_info_ && s.link == LinkStatus::Offline) {
            s.link = LinkStatus::InfoQuery;
            s.missed_consecutive = 0;
        }
        radio_.start_rx(s.rf_ch, s.addr);
        phase_ = PollPhase::WaitRx;
        rx_start_pending_ = true;
        rx_start_ms_ = now_ms;
    } else {
        radio_.standby();
        record_miss(idx, now_ms, /*is_rx_timeout=*/false);
        if (s.link == LinkStatus::Offline) {
            offline_polled_[idx] = true;
            last_offline_poll_ms_[idx] = now_ms;
            skip_next_gap_ = true;  // Immediately advance past offline backoff probe MAX_RT
        } else {
            // Online/syncing slot transient MAX_RT: keep normal inter-slot pacing so we don't
            // hammer a momentarily busy P906 back-to-back and exhaust retries in <100 ms.
            skip_next_gap_ = false;
        }
        has_polled_ = true;
        last_done_ms_ = now_ms;
    }
}

void SlotManager::tick(uint32_t now_ms) noexcept {
    if (!rf_ok_ || paused_) {
        return;
    }

    bool just_started_tx = false;
    if (phase_ == PollPhase::Idle) {
        if (has_polled_ && !skip_next_gap_ && (now_ms - last_done_ms_) < kInterSlotGapMs) {
            return;
        }
        uint8_t next_idx = 0;
        if (!find_next_paired_slot(next_idx, now_ms)) {
            return;
        }
        skip_next_gap_ = false;
        start_poll_slot(next_idx, now_ms);
        just_started_tx = true;
    }

    if (phase_ == PollPhase::WaitRx) {
        uint8_t rx_pkt[kPacketSize]{};
        // Always drain an already-received FIFO packet BEFORE checking timeout!
        if (radio_.poll_rx(rx_pkt)) {
            radio_.standby();
            phase_ = PollPhase::Idle;
            rx_start_pending_ = false;
            has_polled_ = true;
            last_done_ms_ = now_ms;

            if (handle_rx_packet(active_slot_, rx_pkt, now_ms)) {
                SlotState& s = slots_[active_slot_];
                ++s.rx_count;
                s.missed_consecutive = 0;
                last_miss_was_rx_timeout_[active_slot_] = false;
                offline_polled_[active_slot_] = false;
                s.last_rx_ms = now_ms;
            } else {
                record_miss(active_slot_, now_ms, /*is_rx_timeout=*/true);
            }
            return;
        }

        // Wait for the next tick() call so now_ms is sampled strictly AFTER tx_packet() returns.
        if (just_started_tx) {
            return;
        }

        // Latch fresh post-TX timestamp on the first post-TX WaitRx poll so blocking ESB
        // auto-retries never eat into the RX timeout window.
        if (rx_start_pending_) {
            rx_start_ms_ = now_ms;
            rx_start_pending_ = false;
            return;
        }

        const uint32_t rx_window =
            (active_is_ctrl_ && active_ctrl_reg_ == CtrlReg::Output)
                ? kCtrlOutputRxWaitMs
                : kRxTimeoutMs;
        if ((now_ms - rx_start_ms_) >= rx_window) {
            radio_.standby();
            phase_ = PollPhase::Idle;
            has_polled_ = true;
            last_done_ms_ = now_ms;

            if (active_is_ctrl_) {
                // Module hardware-ACKed (TX_DS) our control frame (e.g. 0x0C) but sent no
                // telemetry reply packet (normal on P905/P906/L1060). Keep ctrl_awaiting_reply_
                // true so the VERY NEXT turn sends a plain 0x07/0x0A poll to confirm it.
                // Do NOT zero missed_consecutive here so frozen/reply-less links still go Stale/Offline!
                skip_next_gap_ = true;
            } else {
                record_miss(active_slot_, now_ms, /*is_rx_timeout=*/true);
            }
        }
    }
}

void SlotManager::record_miss(uint8_t idx, uint32_t now_ms, bool is_rx_timeout) noexcept {
    SlotState& s = slots_[idx];
    last_miss_was_rx_timeout_[idx] = is_rx_timeout;
    if (s.missed_consecutive < 65535u) {
        ++s.missed_consecutive;
    }

    if (s.missed_consecutive >= kOfflineMissThreshold) {
        s.link = LinkStatus::Offline;
        s.info_synced = false;
        s.cal_valid = false;
        s.energy_has_prev = false;
        s.mismatch = false;
        s.mismatch_polls = 0u;
        offline_polled_[idx] = true;
        last_offline_poll_ms_[idx] = now_ms;
        if (s.desired_dirty_mask != 0u) {
            // Note: s.force_off_latched AND host_enabled_mask_ are intentionally PRESERVED across
            // Offline so the module is forced OFF on return (or when host watchdog fires)!
            if ((s.desired_dirty_mask & kDesiredOutput) != 0u && s.desired_on) {
                s.desired_on = false;
            }
            s.desired_dirty_mask = 0;
            s.confirm_state = ConfirmState::Failed;
            s.last_error = ControlError::Offline;
            ctrl_awaiting_reply_[idx] = false;
            ctrl_on_acked_[idx] = false;
            ctrl_on_tx_attempts_[idx] = 0u;
            ctrl_retry_not_before_ms_[idx] = 0;
            push_async_event(idx, ControlError::Offline);
        }
    } else if (s.link == LinkStatus::Online && s.missed_consecutive >= kStaleMissThreshold) {
        s.link = LinkStatus::Stale;
    }

    // Only count a failed control TX (MAX_RT) or missed follow-up poll toward control retries.
    if (s.desired_dirty_mask != 0u && ctrl_awaiting_reply_[idx]) {
        const bool passive_acked_on =
            (ctrl_target_reg_[idx] == CtrlReg::Output && s.desired_on && ctrl_on_acked_[idx]);
        if (!passive_acked_on) {
            ctrl_awaiting_reply_[idx] = false;
        }
        // Safety (REVIEW #6): if an ON frame was already ESB-ACKed (TX_DS) and a follow-up
        // telemetry poll hits a transient MAX_RT/timeout, keep ctrl_awaiting_reply_ true so
        // subsequent turns send passive 0x07/0x0A polls only (NEVER re-transmitting 0x0C ON),
        // failing cleanly only once retries exhaust or the link goes Offline.
        ++s.confirm_retries;
        const bool on_attempts_exhausted =
            (ctrl_target_reg_[idx] == CtrlReg::Output && s.desired_on && !ctrl_on_acked_[idx] &&
             ctrl_on_tx_attempts_[idx] >= kMaxConfirmRetries);
        if (s.confirm_retries >= kMaxConfirmRetries || on_attempts_exhausted) {
            // Note: s.force_off_latched AND host_enabled_mask_ are preserved across retry timeout
            // so a physically-ON module is STILL turned OFF by host watchdog or force_off_latched!
            if ((s.desired_dirty_mask & kDesiredOutput) != 0u && s.desired_on) {
                s.desired_on = false;
            }
            s.desired_dirty_mask = 0;
            s.confirm_state = ConfirmState::Failed;
            s.last_error = ControlError::NotConfirmed;
            ctrl_awaiting_reply_[idx] = false;
            ctrl_on_acked_[idx] = false;
            ctrl_on_tx_attempts_[idx] = 0u;
            ctrl_retry_not_before_ms_[idx] = 0;
            push_async_event(idx, ControlError::NotConfirmed);
        } else if (!passive_acked_on) {
            ctrl_retry_not_before_ms_[idx] = now_ms + kCtrlRetryBackoffMs;
        }
    }
}

void SlotManager::integrate_energy(uint8_t idx, uint32_t now_ms) noexcept {
    SlotState& s = slots_[idx];
    if (!s.output_on) {
        s.energy_has_prev = false;
        s.last_energy_ms = now_ms;
        return;
    }

    if (!s.energy_has_prev) {
        s.energy_has_prev = true;
        s.last_energy_ms = now_ms;
        return;
    }

    uint32_t dt_ms = now_ms - s.last_energy_ms;
    s.last_energy_ms = now_ms;
    if (dt_ms == 0u || dt_ms > 2000u) {
        return;
    }

    s.on_ms += dt_ms;

    // Exact integer uAh accumulation: (mA * ms) / 3600 = mAh * 1000 = uAh.
    const uint64_t charge_num =
        static_cast<uint64_t>(s.out_ma) * static_cast<uint64_t>(dt_ms) + charge_rem_[idx];
    s.charge_mah_x1000 += charge_num / 3600u;
    charge_rem_[idx] = static_cast<uint32_t>(charge_num % 3600u);

    // Exact integer uWh accumulation: (mW * ms) / 3600 = mWh * 1000 = uWh.
    const uint64_t energy_num =
        static_cast<uint64_t>(s.out_mw()) * static_cast<uint64_t>(dt_ms) + energy_rem_[idx];
    s.energy_mwh_x1000 += energy_num / 3600u;
    energy_rem_[idx] = static_cast<uint32_t>(energy_num % 3600u);
}

bool SlotManager::handle_rx_packet(uint8_t idx, const uint8_t pkt[kPacketSize],
                                   uint32_t now_ms) noexcept {
    SlotState& s = slots_[idx];

    if (pkt[0] == kCmdInfoQuery) {
        InfoReply09 info{};
        if (!parse_info_09(pkt, info)) {
            return false;
        }
        if (uid_is_zero(s.uid)) {
            std::memcpy(s.uid, info.uid, 4u);
        } else if (std::memcmp(s.uid, info.uid, 4u) != 0) {
            return false;
        }

        s.error_flags = info.error_flag;
        if (info.type != ModuleType::Unknown) {
            s.type = info.type;
            clamp_soft_limits_to_ratings(idx);
        }
        if (info.has_cal) {
            s.v_off = info.cal.v_off;
            s.v_gain = info.cal.v_gain;
            s.i_off = info.cal.i_off;
            s.i_gain = info.cal.i_gain;
            s.cal_valid = (s.v_gain != 0u && s.i_gain != 0u);
        }

        if (s.type == ModuleType::L1060) {
            s.info_synced = true;
            s.link = LinkStatus::Online;
        } else if (is_psu(s.type)) {
            if (s.cal_valid) {
                s.info_synced = true;
                s.link = LinkStatus::Online;
            } else {
                s.info_synced = false;
                s.link = LinkStatus::InfoQuery;
            }
        } else {
            s.link = LinkStatus::InfoQuery;
        }
        if (s.error_flags != 0u) {
            cancel_non_off_pending(idx, ControlError::ModuleError);
        }
        // Safety (RECHECK #4): a PSU reporting zero calibration gain stays in InfoQuery (!info_synced)
        // and only receives 0x09 replies. Re-assert OFF immediately on any 0x09 reply while
        // force_off_latched is set so a dropout can NEVER strand a zero-cal module ON!
        if (s.force_off_latched && !read_only_ && s.type != ModuleType::Unknown &&
            ((s.desired_dirty_mask & kDesiredOutput) == 0u || s.desired_on)) {
            queue_output_off_unchecked(idx);
        }
        return true;
    }

    if (pkt[0] == kCmdPsuPoll) {
        const PsuCal cal{s.v_off, s.v_gain, s.i_off, s.i_gain};
        PsuTelemetry07 tel{};
        if (!parse_psu_07(pkt, cal, s.type, tel)) {
            return false;
        }
        if (s.type == ModuleType::Unknown) {
            s.type = tel.is_p906_echo ? ModuleType::P906 : ModuleType::P905;
        }

        s.error_flags = tel.error_flag;
        s.locked = tel.locked;
        s.temp_dc = tel.temp_dc;
        s.mode = tel.mode;
        s.output_on = tel.output_on;
        s.in_mv = tel.vin_mv;
        s.in_ma = tel.iin_ma;
        s.raw_out_mv = tel.samples[3].v_mv;
        s.raw_out_ma = tel.samples[3].i_ma;
        s.out_mv = apply_trim_u16(s.raw_out_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
        s.out_ma = apply_trim_u16(s.raw_out_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
        s.sparkline.push(s.out_mv, s.out_ma);

        if (tel.has_echo) {
            s.raw_set_mv = tel.set_mv;
            s.raw_set_ma = tel.set_ma;
            s.set_mv = apply_trim_u16(s.raw_set_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
            s.set_ma = apply_trim_u16(s.raw_set_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
            s.echo_valid_mask |= static_cast<uint8_t>(kEchoVoltage | kEchoCurrent);
        }

        if (s.info_synced) {
            s.link = LinkStatus::Online;
        }
        integrate_energy(idx, now_ms);

        // Safety (REVIEW #5): persistent force_off_latched survives offline/dropouts until
        // telemetry confirms output_on == false!
        if (!tel.output_on) {
            s.force_off_latched = false;
            if ((s.desired_dirty_mask & kDesiredOutput) == 0u) {
                s.desired_on = false;
                host_enabled_mask_ =
                    static_cast<uint8_t>(host_enabled_mask_ & ~static_cast<uint8_t>(1u << idx));
            }
        } else if (s.force_off_latched && !read_only_ &&
                   ((s.desired_dirty_mask & kDesiredOutput) == 0u || s.desired_on)) {
            queue_output_off_unchecked(idx);
        }

        // Cancel pending non-OFF fields if module reports locked or error_flags != 0.
        if (s.error_flags != 0u) {
            cancel_non_off_pending(idx, ControlError::ModuleError);
        } else if (s.locked) {
            cancel_non_off_pending(idx, ControlError::Locked);
        }

        // Supervisory trips & measurement-vs-setting mismatch detection.
        evaluate_supervisory(idx);

        if (s.desired_dirty_mask != 0u) {
            reconcile_on_psu_reply(idx, tel, now_ms);
        }
        return true;
    }

    if (pkt[0] == kCmdLoadPoll) {
        L1060Telemetry0A tel{};
        if (!parse_l1060_0a(pkt, tel)) {
            return false;
        }
        if (s.type == ModuleType::Unknown) {
            s.type = ModuleType::L1060;
        }

        s.error_flags = tel.error_flag;
        s.locked = tel.locked;
        s.temp_dc = tel.temp_dc;
        s.load_mode = tel.load_mode;
        s.mode = tel.mode;
        s.output_on = tel.output_on;
        s.in_mv = tel.vin_mv;
        s.in_ma = tel.aux_ma;
        s.aux_mv = tel.aux_mv;
        s.max_ma = tel.max_ma;
        s.max_mv = tel.max_mv;
        s.raw_out_mv = tel.samples[1].v_mv;
        s.raw_out_ma = tel.samples[1].i_ma;
        s.out_mv = apply_trim_u16(s.raw_out_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
        s.out_ma = apply_trim_u16(s.raw_out_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
        s.sparkline.push(s.out_mv, s.out_ma);

        if (tel.has_echo) {
            switch (tel.echo_reg) {
                case static_cast<uint8_t>(CtrlReg::Current):
                    s.raw_set_ma = static_cast<uint16_t>(tel.echo_value);
                    s.set_ma =
                        apply_trim_u16(s.raw_set_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
                    s.echo_valid_mask |= kEchoCurrent;
                    break;
                case static_cast<uint8_t>(CtrlReg::Voltage):
                    s.raw_set_mv = static_cast<uint16_t>(tel.echo_value);
                    s.set_mv =
                        apply_trim_u16(s.raw_set_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
                    s.echo_valid_mask |= kEchoVoltage;
                    break;
                case static_cast<uint8_t>(CtrlReg::Resistance):
                    s.set_r_mohm = tel.echo_value;
                    s.echo_valid_mask |= kEchoResistance;
                    break;
                case static_cast<uint8_t>(CtrlReg::Power):
                    s.set_p_mw = tel.echo_value;
                    s.echo_valid_mask |= kEchoPower;
                    break;
                default:
                    break;
            }
        }

        if (s.info_synced) {
            s.link = LinkStatus::Online;
        }
        integrate_energy(idx, now_ms);

        // Safety (REVIEW #5): persistent force_off_latched survives offline/dropouts until
        // telemetry confirms output_on == false!
        if (!tel.output_on) {
            s.force_off_latched = false;
            if ((s.desired_dirty_mask & kDesiredOutput) == 0u) {
                s.desired_on = false;
                host_enabled_mask_ =
                    static_cast<uint8_t>(host_enabled_mask_ & ~static_cast<uint8_t>(1u << idx));
            }
        } else if (s.force_off_latched && !read_only_ &&
                   ((s.desired_dirty_mask & kDesiredOutput) == 0u || s.desired_on)) {
            queue_output_off_unchecked(idx);
        }

        if (s.error_flags != 0u) {
            cancel_non_off_pending(idx, ControlError::ModuleError);
        } else if (s.locked) {
            cancel_non_off_pending(idx, ControlError::Locked);
        }

        evaluate_supervisory(idx);

        if (s.desired_dirty_mask != 0u) {
            reconcile_on_l1060_reply(idx, tel, now_ms);
        }
        return true;
    }

    return false;
}

void SlotManager::reconcile_on_psu_reply(uint8_t idx, const PsuTelemetry07& tel,
                                         uint32_t now_ms) noexcept {
    SlotState& s = slots_[idx];

    if (tel.has_echo) {
        if ((s.desired_dirty_mask & kDesiredVoltage) != 0u && tel.set_mv == s.desired_raw_mv) {
            s.desired_dirty_mask = static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredVoltage);
        }
        if ((s.desired_dirty_mask & kDesiredCurrent) != 0u && tel.set_ma == s.desired_raw_ma) {
            s.desired_dirty_mask = static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredCurrent);
        }
    }
    if ((s.desired_dirty_mask & kDesiredOutput) != 0u && tel.output_on == s.desired_on) {
        s.desired_dirty_mask = static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredOutput);
        ctrl_on_acked_[idx] = false;
        ctrl_on_tx_attempts_[idx] = 0u;
        if (!tel.output_on) {
            s.force_off_latched = false;
        }
    }

    if (s.desired_dirty_mask == 0u) {
        s.confirm_state = ConfirmState::Confirmed;
        if (s.last_error != ControlError::Tripped) {
            s.last_error = ControlError::None;
        }
        s.confirm_retries = 0;
        s.confirm_polls_waited = 0;
        ctrl_awaiting_reply_[idx] = false;
        ctrl_on_acked_[idx] = false;
        ctrl_on_tx_attempts_[idx] = 0u;
        ctrl_retry_not_before_ms_[idx] = 0;
        return;
    }

    if (ctrl_awaiting_reply_[idx]) {
        const uint8_t target_bit = dirty_bit_for_reg(ctrl_target_reg_[idx]);
        if ((s.desired_dirty_mask & target_bit) == 0u) {
            // Active target confirmed; move immediately to next dirty field on next poll.
            ctrl_awaiting_reply_[idx] = false;
            ctrl_retry_not_before_ms_[idx] = 0;
            s.confirm_retries = 0;
            s.confirm_polls_waited = 0;
        } else {
            advance_confirm_wait(idx, kPsuConfirmWaitPolls, now_ms);
        }
    }
}

void SlotManager::reconcile_on_l1060_reply(uint8_t idx, const L1060Telemetry0A& tel,
                                           uint32_t now_ms) noexcept {
    SlotState& s = slots_[idx];

    if (tel.has_echo) {
        switch (tel.echo_reg) {
            case static_cast<uint8_t>(CtrlReg::Current):
                if ((s.desired_dirty_mask & kDesiredCurrent) != 0u &&
                    tel.echo_value == s.desired_raw_ma) {
                    s.desired_dirty_mask =
                        static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredCurrent);
                }
                break;
            case static_cast<uint8_t>(CtrlReg::Voltage):
                if ((s.desired_dirty_mask & kDesiredVoltage) != 0u &&
                    tel.echo_value == s.desired_raw_mv) {
                    s.desired_dirty_mask =
                        static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredVoltage);
                }
                break;
            case static_cast<uint8_t>(CtrlReg::Resistance):
                if ((s.desired_dirty_mask & kDesiredResistance) != 0u &&
                    tel.echo_value == s.desired_r_mohm) {
                    s.desired_dirty_mask =
                        static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredResistance);
                }
                break;
            case static_cast<uint8_t>(CtrlReg::Power):
                if ((s.desired_dirty_mask & kDesiredPower) != 0u &&
                    tel.echo_value == s.desired_p_mw) {
                    s.desired_dirty_mask =
                        static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredPower);
                }
                break;
            default:
                break;
        }
    }

    if ((s.desired_dirty_mask & kDesiredMode) != 0u && tel.load_mode == s.desired_mode) {
        s.desired_dirty_mask = static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredMode);
    }
    if ((s.desired_dirty_mask & kDesiredOutput) != 0u && tel.output_on == s.desired_on) {
        s.desired_dirty_mask = static_cast<uint8_t>(s.desired_dirty_mask & ~kDesiredOutput);
        ctrl_on_acked_[idx] = false;
        ctrl_on_tx_attempts_[idx] = 0u;
        if (!tel.output_on) {
            s.force_off_latched = false;
        }
    }

    if (s.desired_dirty_mask == 0u) {
        s.confirm_state = ConfirmState::Confirmed;
        if (s.last_error != ControlError::Tripped) {
            s.last_error = ControlError::None;
        }
        s.confirm_retries = 0;
        s.confirm_polls_waited = 0;
        ctrl_awaiting_reply_[idx] = false;
        ctrl_on_acked_[idx] = false;
        ctrl_on_tx_attempts_[idx] = 0u;
        ctrl_retry_not_before_ms_[idx] = 0;
        return;
    }

    if (ctrl_awaiting_reply_[idx]) {
        const CtrlReg target = ctrl_target_reg_[idx];
        const uint8_t target_bit = dirty_bit_for_reg(target);
        if ((s.desired_dirty_mask & target_bit) == 0u) {
            ctrl_awaiting_reply_[idx] = false;
            ctrl_retry_not_before_ms_[idx] = 0;
            s.confirm_retries = 0;
            s.confirm_polls_waited = 0;
        } else {
            // Mode & Output appear in every 0x0A reply (allow 2 polls to settle); setpoint echoes cycle across 4 registers.
            const uint8_t wait_limit =
                (target == CtrlReg::Output || target == CtrlReg::LoadMode)
                    ? kPsuConfirmWaitPolls
                    : kL1060EchoWaitPolls;
            advance_confirm_wait(idx, wait_limit, now_ms);
        }
    }
}

void SlotManager::advance_confirm_wait(uint8_t idx, uint8_t wait_limit,
                                       uint32_t now_ms) noexcept {
    SlotState& s = slots_[idx];
    const bool passive_acked_on =
        (ctrl_target_reg_[idx] == CtrlReg::Output && s.desired_on && ctrl_on_acked_[idx]);
    const uint8_t eff_wait_limit =
        (passive_acked_on && kAckedOnConfirmWaitPolls > wait_limit)
            ? kAckedOnConfirmWaitPolls
            : wait_limit;
    ++s.confirm_polls_waited;
    if (s.confirm_polls_waited >= eff_wait_limit) {
        s.confirm_polls_waited = 0;
        ctrl_awaiting_reply_[idx] = false;

        // Safety (REVIEW #6): NEVER re-transmit ON once the ON frame was ESB-ACKed (TX_DS).
        // After waiting kAckedOnConfirmWaitPolls passive telemetry polls, if the module still
        // reports output_on == false it likely tripped OCP/OPP or was turned off on its front
        // panel — fail safely and leave it OFF!
        if (passive_acked_on) {
            s.desired_dirty_mask = 0;
            s.desired_on = false;
            ctrl_on_acked_[idx] = false;
            ctrl_on_tx_attempts_[idx] = 0u;
            // Safety (RECHECK #1): do NOT clear host_enabled_mask_ here; only clear when
            // telemetry confirms output_on == false with no pending ON!
            s.confirm_state = ConfirmState::Failed;
            s.last_error = ControlError::NotConfirmed;
            ctrl_retry_not_before_ms_[idx] = 0;
            push_async_event(idx, ControlError::NotConfirmed);
            return;
        }

        ++s.confirm_retries;
        const bool on_attempts_exhausted =
            (ctrl_target_reg_[idx] == CtrlReg::Output && s.desired_on &&
             ctrl_on_tx_attempts_[idx] >= kMaxConfirmRetries);
        if (s.confirm_retries >= kMaxConfirmRetries || on_attempts_exhausted) {
            // Note: s.force_off_latched AND host_enabled_mask_ are preserved across retry expiry!
            if ((s.desired_dirty_mask & kDesiredOutput) != 0u && s.desired_on) {
                s.desired_on = false;
            }
            s.desired_dirty_mask = 0;
            s.confirm_state = ConfirmState::Failed;
            s.last_error = ControlError::NotConfirmed;
            ctrl_on_acked_[idx] = false;
            ctrl_on_tx_attempts_[idx] = 0u;
            ctrl_retry_not_before_ms_[idx] = 0;
            push_async_event(idx, ControlError::NotConfirmed);
        } else {
            ctrl_retry_not_before_ms_[idx] = now_ms + kCtrlRetryBackoffMs;
        }
    }
}

}  // namespace radio
