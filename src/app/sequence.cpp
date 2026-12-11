// SPDX-License-Identifier: MIT
// OpenMDP — Programmable List / Sequence Mode engine (zero-heap, zero-float).

#include "app/sequence.hpp"

namespace seq {

namespace {

[[nodiscard]] SeqError map_control_err(radio::ControlError err) noexcept {
    switch (err) {
        case radio::ControlError::None:         return SeqError::None;
        case radio::ControlError::ReadOnly:     return SeqError::ReadOnly;
        case radio::ControlError::NotPaired:    return SeqError::InvalidChannel;
        case radio::ControlError::Offline:      return SeqError::Offline;
        case radio::ControlError::Locked:       return SeqError::Locked;
        case radio::ControlError::ModuleError:  return SeqError::ModuleError;
        case radio::ControlError::Clamped:      return SeqError::LimitExceeded;
        case radio::ControlError::OutOfRange:   return SeqError::LimitExceeded;
        case radio::ControlError::Unsupported:  return SeqError::Unsupported;
        case radio::ControlError::NotConfirmed: return SeqError::Offline;
        case radio::ControlError::Tripped:      return SeqError::Tripped;
        case radio::ControlError::RemoteLocked: return SeqError::RemoteLocked;
        default:                                return SeqError::InvalidStep;
    }
}

[[nodiscard]] StopReason map_err_to_stop_reason(SeqError err) noexcept {
    switch (err) {
        case SeqError::LimitExceeded: return StopReason::LimitExceeded;
        case SeqError::Offline:       return StopReason::RfOffline;
        case SeqError::Locked:        return StopReason::ChannelLocked;
        case SeqError::ModuleError:   return StopReason::ModuleError;
        case SeqError::Tripped:       return StopReason::SupervisoryTrip;
        default:                      return StopReason::InvalidConfig;
    }
}

[[nodiscard]] bool is_pure_off_step(const Step& st) noexcept {
    return st.output_on == 0u && st.v_mv == 0u && st.i_ma == 0u;
}

}  // namespace

void SequenceEngine::init(radio::SlotManager& slots) noexcept {
    slots_ = &slots;
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        ch_[i] = ChannelSequence{};
        ch_[i].repeat_count = 1u;
    }
    revision_ = 1u;
}

const ChannelSequence& SequenceEngine::channel(uint8_t slot) const noexcept {
    return ch_[(slot < radio::kNumSlots) ? slot : 0u];
}

bool SequenceEngine::any_running() const noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (ch_[i].state == State::Running) {
            return true;
        }
    }
    return false;
}

bool SequenceEngine::any_active() const noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (ch_[i].is_active()) {
            return true;
        }
    }
    return false;
}

uint8_t SequenceEngine::active_mask() const noexcept {
    uint8_t mask = 0u;
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (ch_[i].is_active()) {
            mask |= static_cast<uint8_t>(1u << i);
        }
    }
    return mask;
}

void SequenceEngine::force_slot_off(uint8_t slot) noexcept {
    if (!slots_ || slot >= radio::kNumSlots) {
        return;
    }
    if (!slots_->slot(slot).paired) {
        return;
    }
    radio::SetRequest off_req{};
    off_req.has_on = true;
    off_req.on = false;
    (void)slots_->request_set(slot, off_req, ch_[slot].started_by_host);
}

void SequenceEngine::enter_fault(uint8_t slot, StopReason reason,
                                 radio::ControlError ctrl_err) noexcept {
    if (slot >= radio::kNumSlots) {
        return;
    }
    ChannelSequence& c = ch_[slot];
    c.state = State::Faulted;
    c.phase = StepPhase::Idle;
    c.stop_reason = reason;
    c.last_error = ctrl_err;
    c.paused_rem_ms = 0u;
    c.expect_output_on = false;
    force_slot_off(slot);
    ++revision_;
}

SeqError SequenceEngine::validate_slot_ready(uint8_t slot, bool from_host) const noexcept {
    if (!slots_ || slot >= radio::kNumSlots) {
        return SeqError::InvalidChannel;
    }
    if (slots_->read_only()) {
        return SeqError::ReadOnly;
    }
    if (from_host && slots_->remote_locked()) {
        return SeqError::RemoteLocked;
    }
    const radio::SlotState& s = slots_->slot(slot);
    if (!s.paired) {
        return SeqError::InvalidChannel;
    }
    if (s.link == radio::LinkStatus::Offline || !s.info_synced) {
        return SeqError::Offline;
    }
    if (s.locked) {
        return SeqError::Locked;
    }
    if (s.is_tripped()) {
        return SeqError::Tripped;
    }
    if (s.error_flags != 0u || s.mode == radio::OperatingMode::Error) {
        return SeqError::ModuleError;
    }
    return SeqError::None;
}

SeqError SequenceEngine::validate_step(uint8_t slot, const Step& st) const noexcept {
    if (!slots_ || slot >= radio::kNumSlots) {
        return SeqError::InvalidChannel;
    }
    if (st.dwell_ms < kMinDwellMs || st.dwell_ms > kMaxDwellMs) {
        return SeqError::InvalidDwell;
    }

    const radio::SlotState& s = slots_->slot(slot);
    if (!s.paired) {
        return SeqError::InvalidChannel;
    }

    // Pure output-OFF rest step is always safe regardless of module min V/I.
    if (is_pure_off_step(st)) {
        return SeqError::None;
    }

    if (s.type == radio::ModuleType::Unknown) {
        return SeqError::Unsupported;
    }

    const radio::ModuleRatings hard = radio::module_ratings(s.type);
    const uint16_t eff_mv = s.eff_max_mv();
    const uint16_t eff_ma = s.eff_max_ma();
    const uint32_t eff_mw = s.eff_max_mw();

    if (radio::is_psu(s.type)) {
        if (st.v_mv < hard.min_mv || st.v_mv > eff_mv) {
            return SeqError::LimitExceeded;
        }
        if (st.i_ma < hard.min_ma || st.i_ma > eff_ma) {
            return SeqError::LimitExceeded;
        }
        const uint16_t raw_v =
            radio::inverse_trim_u16(st.v_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
        const uint16_t raw_i =
            radio::inverse_trim_u16(st.i_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
        // S1: Enforce BOTH soft and hard V/I limits on post-cal_trim physical wire values!
        if (raw_v < hard.min_mv || raw_v > eff_mv ||
            raw_i < hard.min_ma || raw_i > eff_ma) {
            return SeqError::LimitExceeded;
        }
        // S1: Enforce module hard power rating (P905 90 W, P906 300 W) AND soft power limit
        // on BOTH trimmed and raw wire setpoints!
        if (eff_mw > 0u) {
            const uint64_t user_uw = static_cast<uint64_t>(st.v_mv) * static_cast<uint64_t>(st.i_ma);
            const uint64_t wire_uw = static_cast<uint64_t>(raw_v) * static_cast<uint64_t>(raw_i);
            const uint64_t lim_uw = static_cast<uint64_t>(eff_mw) * 1000ull;
            if (user_uw > lim_uw || wire_uw > lim_uw) {
                return SeqError::LimitExceeded;
            }
        }
        return SeqError::None;
    }

    if (s.type == radio::ModuleType::L1060) {
        if (s.load_mode == radio::LoadMode::CC) {
            if (st.i_ma < hard.min_ma || st.i_ma > eff_ma) {
                return SeqError::LimitExceeded;
            }
            const uint16_t raw_i =
                radio::inverse_trim_u16(st.i_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
            if (raw_i < hard.min_ma || raw_i > eff_ma) {
                return SeqError::LimitExceeded;
            }
            // S1: Enforce L1060 effective power limit when terminal voltage is present.
            if (s.out_mv > 0u && eff_mw > 0u) {
                const uint32_t worst_i = (raw_i > st.i_ma) ? raw_i : st.i_ma;
                if (static_cast<uint64_t>(s.out_mv) * static_cast<uint64_t>(worst_i) >
                    static_cast<uint64_t>(eff_mw) * 1000ull) {
                    return SeqError::LimitExceeded;
                }
            }
            return SeqError::None;
        }
        if (s.load_mode == radio::LoadMode::CV) {
            if (st.v_mv < hard.min_mv || st.v_mv > eff_mv) {
                return SeqError::LimitExceeded;
            }
            const uint16_t raw_v =
                radio::inverse_trim_u16(st.v_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
            if (raw_v < hard.min_mv || raw_v > eff_mv) {
                return SeqError::LimitExceeded;
            }
            if (s.soft_max_ma > 0u && s.soft_max_ma < hard.max_ma &&
                s.out_mv > 1000u && (st.v_mv < 500u || raw_v < 500u)) {
                return SeqError::LimitExceeded;
            }
            return SeqError::None;
        }
        return SeqError::Unsupported;
    }

    return SeqError::Unsupported;
}

SeqError SequenceEngine::clear(uint8_t slot) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    c = ChannelSequence{};
    c.repeat_count = 1u;
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::set_step(uint8_t slot, uint8_t idx, const Step& step) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    if (idx >= kMaxSteps) {
        return SeqError::TableFull;
    }
    if (idx > c.step_count) {
        return SeqError::InvalidStep;
    }
    const SeqError verr = validate_step(slot, step);
    if (verr != SeqError::None) {
        return verr;
    }

    Step stored = step;
    stored.flags = static_cast<uint8_t>(kStepHasV | kStepHasI | kStepHasDwell);
    c.steps[idx] = stored;
    if (idx == c.step_count) {
        c.step_count = static_cast<uint8_t>(idx + 1u);
    }
    if (c.state != State::Idle) {
        c.state = State::Idle;
        c.stop_reason = StopReason::None;
        c.last_error = radio::ControlError::None;
        c.current_step = 0u;
        c.completed_loops = 0u;
    }
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::append_step(uint8_t slot, const Step& step) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    const uint8_t idx = ch_[slot].step_count;
    if (idx >= kMaxSteps) {
        return SeqError::TableFull;
    }
    return set_step(slot, idx, step);
}

SeqError SequenceEngine::set_repeat(uint8_t slot, uint16_t repeat_count) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    c.repeat_count = repeat_count;
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::set_volt_list(uint8_t slot, const uint16_t* mv_arr,
                                       uint8_t count) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    if (!mv_arr || count == 0u || count > kMaxSteps) {
        return SeqError::InvalidStep;
    }
    if (c.step_count > 1u && count > 1u && count != c.step_count) {
        return SeqError::InvalidStep;
    }

    const uint8_t old_count = c.step_count;
    const uint8_t target_count = (count > old_count) ? count : old_count;

    // Validate voltage range against current slot limits up front (0 mV allowed as rest step).
    const radio::SlotState& s = slots_->slot(slot);
    if (s.type != radio::ModuleType::Unknown && (radio::is_psu(s.type) || s.load_mode == radio::LoadMode::CV)) {
        const radio::ModuleRatings hard = radio::module_ratings(s.type);
        const uint16_t eff_mv = s.eff_max_mv();
        for (uint8_t i = 0; i < count; ++i) {
            if (mv_arr[i] != 0u) {
                if (mv_arr[i] < hard.min_mv || mv_arr[i] > eff_mv) {
                    return SeqError::LimitExceeded;
                }
                const uint16_t raw_v =
                    radio::inverse_trim_u16(mv_arr[i], s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
                if (raw_v < hard.min_mv || raw_v > eff_mv) {
                    return SeqError::LimitExceeded;
                }
            }
        }
    }

    // Carry forward single-entry broadcast columns when expanding from 1 -> N steps.
    if (old_count == 1u && target_count > 1u) {
        for (uint8_t i = 1u; i < target_count; ++i) {
            c.steps[i] = c.steps[0];
        }
    }

    for (uint8_t i = 0; i < target_count; ++i) {
        const uint16_t mv = (count == 1u) ? mv_arr[0] : mv_arr[i];
        c.steps[i].v_mv = mv;
        c.steps[i].flags |= kStepHasV;
        if (radio::is_psu(s.type) || s.load_mode == radio::LoadMode::CV) {
            c.steps[i].output_on = (mv > 0u) ? 1u : 0u;
            if (mv == 0u && radio::is_psu(s.type)) {
                c.steps[i].i_ma = 0u;
            }
        }
    }
    c.step_count = target_count;
    c.state = State::Idle;
    c.stop_reason = StopReason::None;
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::set_curr_list(uint8_t slot, const uint16_t* ma_arr,
                                       uint8_t count) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    if (!ma_arr || count == 0u || count > kMaxSteps) {
        return SeqError::InvalidStep;
    }
    if (c.step_count > 1u && count > 1u && count != c.step_count) {
        return SeqError::InvalidStep;
    }

    const uint8_t old_count = c.step_count;
    const uint8_t target_count = (count > old_count) ? count : old_count;

    const radio::SlotState& s = slots_->slot(slot);
    if (s.type != radio::ModuleType::Unknown && (radio::is_psu(s.type) || s.load_mode == radio::LoadMode::CC)) {
        const radio::ModuleRatings hard = radio::module_ratings(s.type);
        const uint16_t eff_ma = s.eff_max_ma();
        for (uint8_t i = 0; i < count; ++i) {
            if (ma_arr[i] != 0u) {
                if (ma_arr[i] < hard.min_ma || ma_arr[i] > eff_ma) {
                    return SeqError::LimitExceeded;
                }
                const uint16_t raw_i =
                    radio::inverse_trim_u16(ma_arr[i], s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
                if (raw_i < hard.min_ma || raw_i > eff_ma) {
                    return SeqError::LimitExceeded;
                }
            }
        }
    }

    if (old_count == 1u && target_count > 1u) {
        for (uint8_t i = 1u; i < target_count; ++i) {
            c.steps[i] = c.steps[0];
        }
    }

    for (uint8_t i = 0; i < target_count; ++i) {
        const uint16_t ma = (count == 1u) ? ma_arr[0] : ma_arr[i];
        // Keep pure OFF rest steps (v_mv==0 && output_on==0) intact on PSU when broadcasting current.
        if (radio::is_psu(s.type) && (c.steps[i].flags & kStepHasV) != 0u &&
            c.steps[i].output_on == 0u && c.steps[i].v_mv == 0u) {
            c.steps[i].i_ma = 0u;
            c.steps[i].flags |= kStepHasI;
            continue;
        }
        c.steps[i].i_ma = ma;
        c.steps[i].flags |= kStepHasI;
        if (s.type == radio::ModuleType::L1060 && s.load_mode == radio::LoadMode::CC) {
            c.steps[i].output_on = (ma > 0u) ? 1u : 0u;
        }
    }
    c.step_count = target_count;
    c.state = State::Idle;
    c.stop_reason = StopReason::None;
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::set_dwell_list(uint8_t slot, const uint32_t* ms_arr,
                                        uint8_t count) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    if (!ms_arr || count == 0u || count > kMaxSteps) {
        return SeqError::InvalidStep;
    }
    if (c.step_count > 1u && count > 1u && count != c.step_count) {
        return SeqError::InvalidStep;
    }

    for (uint8_t i = 0; i < count; ++i) {
        if (ms_arr[i] < kMinDwellMs || ms_arr[i] > kMaxDwellMs) {
            return SeqError::InvalidDwell;
        }
    }

    const uint8_t old_count = c.step_count;
    const uint8_t target_count = (count > old_count) ? count : old_count;
    if (old_count == 1u && target_count > 1u) {
        for (uint8_t i = 1u; i < target_count; ++i) {
            c.steps[i] = c.steps[0];
        }
    }

    for (uint8_t i = 0; i < target_count; ++i) {
        c.steps[i].dwell_ms = (count == 1u) ? ms_arr[0] : ms_arr[i];
        c.steps[i].flags |= kStepHasDwell;
    }
    c.step_count = target_count;
    c.state = State::Idle;
    c.stop_reason = StopReason::None;
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::apply_step(uint8_t slot, uint8_t step_idx, uint32_t dwell_ms,
                                    uint32_t now_ms) noexcept {
    ChannelSequence& c = ch_[slot];
    const Step& st = c.steps[step_idx];
    const SeqError ready_err = validate_slot_ready(slot);
    if (ready_err != SeqError::None) {
        return ready_err;
    }
    const SeqError step_err = validate_step(slot, st);
    if (step_err != SeqError::None) {
        return step_err;
    }

    const radio::SlotState& s = slots_->slot(slot);
    const bool want_on = (st.output_on != 0u);
    radio::SetRequest req{};

    // S2: NEVER re-send on=true on ON->ON step transitions! Only send on=true on OFF->ON
    // transitions; on ON->ON, verify the output is still ON or fault immediately.
    if (want_on) {
        if (c.expect_output_on) {
            if (!s.output_on) {
                c.last_error = radio::ControlError::ModuleError;
                return SeqError::ModuleError;
            }
            req.has_on = false;
        } else {
            req.has_on = true;
            req.on = true;
        }
    } else {
        req.has_on = true;
        req.on = false;
        c.expect_output_on = false;
    }

    if (!is_pure_off_step(st)) {
        if (radio::is_psu(s.type)) {
            req.has_v = true;
            req.v_mv = st.v_mv;
            req.has_i = true;
            req.i_ma = st.i_ma;
        } else if (s.type == radio::ModuleType::L1060) {
            if (s.load_mode == radio::LoadMode::CC) {
                req.has_i = true;
                req.i_ma = st.i_ma;
            } else if (s.load_mode == radio::LoadMode::CV) {
                req.has_v = true;
                req.v_mv = st.v_mv;
            } else {
                return SeqError::Unsupported;
            }
        }
    }

    const radio::ControlError cerr = slots_->request_set(slot, req, c.started_by_host);
    if (cerr != radio::ControlError::None) {
        c.last_error = cerr;
        return map_control_err(cerr);
    }

    c.current_step = step_idx;
    c.phase = StepPhase::Confirming;
    c.step_apply_ms = now_ms;
    c.dwell_start_ms = now_ms;
    c.dwell_target_ms = dwell_ms;
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::start(uint8_t slot, uint32_t now_ms, bool from_host) noexcept {
    const SeqError ready_err = validate_slot_ready(slot, from_host);
    if (ready_err != SeqError::None) {
        return ready_err;
    }
    ChannelSequence& c = ch_[slot];
    if (c.is_active()) {
        return SeqError::Busy;
    }
    if (c.step_count == 0u) {
        return SeqError::Empty;
    }

    // Atomic pre-flight check: validate EVERY step against current hard/soft limits before
    // enabling any output.
    for (uint8_t i = 0; i < c.step_count; ++i) {
        const SeqError verr = validate_step(slot, c.steps[i]);
        if (verr != SeqError::None) {
            c.stop_reason = map_err_to_stop_reason(verr);
            return verr;
        }
    }

    c.started_by_host = from_host;
    c.expect_output_on = false;
    c.completed_loops = 0u;
    c.current_step = 0u;
    c.paused_rem_ms = 0u;
    c.stop_reason = StopReason::None;
    c.last_error = radio::ControlError::None;
    c.state = State::Running;

    const SeqError apply_err = apply_step(slot, 0u, c.steps[0].dwell_ms, now_ms);
    if (apply_err != SeqError::None) {
        enter_fault(slot, map_err_to_stop_reason(apply_err), c.last_error);
        return apply_err;
    }
    return SeqError::None;
}

SeqError SequenceEngine::pause(uint8_t slot, uint32_t now_ms) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    if (c.state != State::Running) {
        return SeqError::NotRunning;
    }
    const uint32_t rem = c.remaining_ms(now_ms);
    c.paused_rem_ms = (rem > 0u) ? rem : 1u;
    c.state = State::Paused;
    c.phase = StepPhase::Idle;
    c.expect_output_on = false;
    // Safe pause policy: immediately force output OFF while paused.
    force_slot_off(slot);
    ++revision_;
    return SeqError::None;
}

SeqError SequenceEngine::resume(uint8_t slot, uint32_t now_ms, bool from_host) noexcept {
    const SeqError ready_err = validate_slot_ready(slot, from_host);
    if (ready_err != SeqError::None) {
        return ready_err;
    }
    ChannelSequence& c = ch_[slot];
    if (c.state != State::Paused) {
        return SeqError::NotPaused;
    }
    if (c.current_step >= c.step_count) {
        enter_fault(slot, StopReason::InvalidConfig);
        return SeqError::InvalidStep;
    }

    // Re-validate remaining steps in case soft limits were tightened while paused.
    for (uint8_t i = c.current_step; i < c.step_count; ++i) {
        const SeqError verr = validate_step(slot, c.steps[i]);
        if (verr != SeqError::None) {
            enter_fault(slot, map_err_to_stop_reason(verr));
            return verr;
        }
    }

    const uint32_t dwell_ms =
        (c.paused_rem_ms > 0u) ? c.paused_rem_ms : c.steps[c.current_step].dwell_ms;
    if (from_host) {
        c.started_by_host = true;
    }
    c.state = State::Running;
    c.stop_reason = StopReason::None;
    c.expect_output_on = false;
    const SeqError apply_err = apply_step(slot, c.current_step, dwell_ms, now_ms);
    if (apply_err != SeqError::None) {
        enter_fault(slot, map_err_to_stop_reason(apply_err), c.last_error);
        return apply_err;
    }
    return SeqError::None;
}

SeqError SequenceEngine::stop(uint8_t slot, StopReason reason) noexcept {
    if (!slots_ || slot >= radio::kNumSlots || !slots_->slot(slot).paired) {
        return SeqError::InvalidChannel;
    }
    ChannelSequence& c = ch_[slot];
    const bool was_active = c.is_active();
    if (was_active) {
        c.state = State::Aborted;
        c.phase = StepPhase::Idle;
        c.stop_reason = reason;
        c.paused_rem_ms = 0u;
        force_slot_off(slot);
        ++revision_;
    } else if (slots_->slot(slot).output_on) {
        // Best-effort safety OFF if caller stops explicitly while output is live.
        force_slot_off(slot);
    }
    return SeqError::None;
}

void SequenceEngine::abort_all(StopReason reason) noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (ch_[i].is_active()) {
            ch_[i].state = State::Aborted;
            ch_[i].phase = StepPhase::Idle;
            ch_[i].stop_reason = reason;
            ch_[i].paused_rem_ms = 0u;
            force_slot_off(i);
            ++revision_;
        }
    }
}

void SequenceEngine::abort_host_started(StopReason reason) noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (ch_[i].is_active() && ch_[i].started_by_host) {
            ch_[i].state = State::Aborted;
            ch_[i].phase = StepPhase::Idle;
            ch_[i].stop_reason = reason;
            ch_[i].paused_rem_ms = 0u;
            force_slot_off(i);
            ++revision_;
        }
    }
}

void SequenceEngine::notify_manual_off(uint8_t slot) noexcept {
    if (slot >= radio::kNumSlots) {
        return;
    }
    if (ch_[slot].is_active()) {
        ch_[slot].state = State::Aborted;
        ch_[slot].phase = StepPhase::Idle;
        ch_[slot].stop_reason = StopReason::UserStop;
        ch_[slot].paused_rem_ms = 0u;
        ++revision_;
    }
}

void SequenceEngine::notify_manual_off_mask(uint8_t slot_mask) noexcept {
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if ((slot_mask & static_cast<uint8_t>(1u << i)) != 0u) {
            notify_manual_off(i);
        }
    }
}

void SequenceEngine::tick(uint32_t now_ms) noexcept {
    if (!slots_) {
        return;
    }
    for (uint8_t i = 0; i < radio::kNumSlots; ++i) {
        if (ch_[i].state == State::Running) {
            tick_channel(i, now_ms);
        }
    }
}

void SequenceEngine::tick_channel(uint8_t slot, uint32_t now_ms) noexcept {
    ChannelSequence& c = ch_[slot];
    const radio::SlotState& s = slots_->slot(slot);

    // 1. Continuous safety supervision (RF-offline, lock, module error, confirm failure).
    if (!s.paired || s.link == radio::LinkStatus::Offline || !s.info_synced) {
        enter_fault(slot, StopReason::RfOffline, radio::ControlError::Offline);
        return;
    }
    if (s.locked) {
        enter_fault(slot, StopReason::ChannelLocked, radio::ControlError::Locked);
        return;
    }
    if (s.is_tripped()) {
        enter_fault(slot, StopReason::SupervisoryTrip, radio::ControlError::Tripped);
        return;
    }
    if (s.error_flags != 0u || s.mode == radio::OperatingMode::Error) {
        enter_fault(slot, StopReason::ModuleError, radio::ControlError::ModuleError);
        return;
    }
    if (s.confirm_state == radio::ConfirmState::Failed) {
        enter_fault(slot, StopReason::ConfirmTimeout,
                    s.last_error != radio::ControlError::None ? s.last_error
                                                              : radio::ControlError::NotConfirmed);
        return;
    }
    if (c.current_step >= c.step_count) {
        enter_fault(slot, StopReason::InvalidConfig);
        return;
    }

    // Re-check hard/soft limits continuously (catches soft limits lowered mid-step).
    const Step& cur_step = c.steps[c.current_step];
    if (validate_step(slot, cur_step) != SeqError::None) {
        enter_fault(slot, StopReason::LimitExceeded, radio::ControlError::Clamped);
        return;
    }

    // 2. Step confirmation phase -> dwell phase transition.
    if (c.phase == StepPhase::Confirming) {
        // S2: During an ON->ON transition, if the output turns off unexpectedly, fault immediately!
        if (c.expect_output_on && cur_step.output_on != 0u && !s.output_on) {
            enter_fault(slot, StopReason::ModuleError, radio::ControlError::ModuleError);
            return;
        }
        if (s.desired_dirty_mask == 0u && s.confirm_state != radio::ConfirmState::Pending) {
            if (cur_step.output_on != 0u && !s.output_on) {
                enter_fault(slot, StopReason::ModuleError, radio::ControlError::ModuleError);
                return;
            }
            c.expect_output_on = (cur_step.output_on != 0u);
            c.phase = StepPhase::Dwelling;
            c.dwell_start_ms = now_ms;
            ++revision_;
            return;
        }
        if (static_cast<uint32_t>(now_ms - c.step_apply_ms) >= kConfirmTimeoutMs) {
            enter_fault(slot, StopReason::ConfirmTimeout, radio::ControlError::NotConfirmed);
        }
        return;
    }

    // 3. Dwelling phase: verify output hasn't tripped off unexpectedly, then advance on expiry.
    if (c.phase == StepPhase::Dwelling) {
        // Spec safety invariant: an output that turned itself off is NEVER turned back on.
        if (cur_step.output_on != 0u && !s.output_on) {
            enter_fault(slot, StopReason::ModuleError, radio::ControlError::ModuleError);
            return;
        }

        const uint32_t elapsed = static_cast<uint32_t>(now_ms - c.dwell_start_ms);
        if (elapsed < c.dwell_target_ms) {
            return;
        }

        // Advance to next step or next loop.
        const uint8_t next_step = static_cast<uint8_t>(c.current_step + 1u);
        if (next_step < c.step_count) {
            const SeqError err = apply_step(slot, next_step, c.steps[next_step].dwell_ms, now_ms);
            if (err != SeqError::None) {
                enter_fault(slot, map_err_to_stop_reason(err), c.last_error);
            }
            return;
        }

        // End of step table -> increment completed loops.
        ++c.completed_loops;
        if (c.repeat_count > 0u && c.completed_loops >= c.repeat_count) {
            // Sequence completed cleanly -> safe output OFF!
            c.state = State::Completed;
            c.phase = StepPhase::Idle;
            c.stop_reason = StopReason::Completed;
            c.paused_rem_ms = 0u;
            force_slot_off(slot);
            ++revision_;
            return;
        }

        // Start next loop from step 0.
        const SeqError err = apply_step(slot, 0u, c.steps[0].dwell_ms, now_ms);
        if (err != SeqError::None) {
            enter_fault(slot, map_err_to_stop_reason(err), c.last_error);
        }
    }
}

}  // namespace seq
