// SPDX-License-Identifier: MIT
// OpenMDP Browser Demo / Simulator Engine
// Clean-room JavaScript replica of OpenMDP's ProtoEngine + SlotManager + 4-channel MockRadioSim
// bench (CH1 P905, CH2 P905, CH3 P906, CH4 L1060). Speaks the exact NDJSON + SCPI protocol
// defined in src/proto/proto_engine.cpp.

import {
  MAX_CAL_TRIM_PPM,
  MAX_SLOTS,
  MAX_STREAM_HZ,
  NUM_PRESETS,
  applyTrimU16,
  getModuleRatings,
  inverseTrimU16,
  isLoadType,
  isPsuType,
  sanitizeName,
} from './protocol.js';

const FW_VERSION = '0.3.0';
const DEMO_UID = '01234567';
const MAX_DEMO_TRIM_V_OFF_MV = 500;
const MAX_DEMO_TRIM_I_OFF_MA = 200;
const MAX_DEMO_TRIM_GAIN_PPM = 50000;
const CAPABILITIES = Object.freeze([
  'scpi',
  'ndjson',
  'limits',
  'cal_trim',
  'watchdog',
  'stream',
  'presets',
  'groups',
  'config',
]);

const LOAD_MODE_TO_SCPI = Object.freeze({
  CC: 'CURR',
  CV: 'VOLT',
  CR: 'RES',
  CP: 'POW',
});

function parseLoadMode(str) {
  const s = String(str ?? '').trim().toUpperCase();
  if (s === 'CC' || s === 'CURR' || s === 'CURRENT') return 'CC';
  if (s === 'CV' || s === 'VOLT' || s === 'VOLTAGE') return 'CV';
  if (s === 'CR' || s === 'RES' || s === 'RESISTANCE') return 'CR';
  if (s === 'CP' || s === 'POW' || s === 'POWER') return 'CP';
  return null;
}

function parseScpiBool(str) {
  const s = String(str ?? '').trim().toUpperCase();
  if (s === 'ON' || s === '1') return true;
  if (s === 'OFF' || s === '0') return false;
  return null;
}

function parseAtChannel(tok) {
  const t = String(tok ?? '').trim();
  const m = t.match(/^\(@(\d+)\)$/);
  if (!m) return null;
  const ch = Number(m[1]);
  return ch >= 1 && ch <= MAX_SLOTS ? ch : null;
}

function parseScaledMilli(rawStr, unitKind) {
  const s = String(rawStr ?? '').trim();
  if (!s) return null;
  const m = s.match(/^(\d+(?:\.\d+)?)\s*([a-zA-Z]*)$/);
  if (!m) return null;
  const val = Number(m[1]);
  if (!Number.isFinite(val) || val < 0) return null;
  const unit = m[2].toLowerCase();

  let mult = 1000;
  if (unit === '') {
    mult = 1000;
  } else if (unitKind === 'V') {
    if (unit === 'v') mult = 1000;
    else if (unit === 'mv') mult = 1;
    else return null;
  } else if (unitKind === 'A') {
    if (unit === 'a') mult = 1000;
    else if (unit === 'ma') mult = 1;
    else return null;
  } else if (unitKind === 'R') {
    if (unit === 'ohm' || unit === 'r') mult = 1000;
    else if (unit === 'mohm' || unit === 'mr') mult = 1;
    else if (unit === 'kohm' || unit === 'k' || unit === 'kr') mult = 1000000;
    else return null;
  } else if (unitKind === 'W') {
    if (unit === 'w') mult = 1000;
    else if (unit === 'mw') mult = 1;
    else return null;
  }
  return Math.round(val * mult);
}

function fmtMilli(v) {
  return (Number(v || 0) / 1000).toFixed(3);
}

function fmtDeci(v) {
  return (Number(v || 0) / 10).toFixed(1);
}

function createEmptySlot(ch) {
  return {
    ch,
    paired: false,
    online: false,
    name: '',
    type: '---',
    link_ack: 0,
    missed_consecutive: 0,
    locked: false,
    err: 0,
    trip: 'NONE',
    mismatch: false,
    output_on: false,
    mode: 'OFF',
    load_mode: 'CC',
    // Raw module values (pre-cal_trim)
    raw_set_mv: 0,
    raw_set_ma: 0,
    raw_out_mv: 0,
    raw_out_ma: 0,
    // Trimmed user-visible values
    set_mv: 0,
    set_ma: 0,
    set_r_mohm: 0,
    set_p_mw: 0,
    out_mv: 0,
    out_ma: 0,
    in_mv: 0,
    temp_dc: 250,
    // Simulation dynamics
    load_r_ohm: 6.0,
    source_v_mv: 12000,
    ripple_mv: 0,
    ripple_ma: 0,
    // Soft limits (0 = hard limit)
    soft_max_mv: 0,
    soft_max_ma: 0,
    soft_max_mw: 0,
    // Software cal trim
    cal_trim: { v_off_mv: 0, v_gain_ppm: 0, i_off_ma: 0, i_gain_ppm: 0 },
    // Confirmation tracking
    confirm: 'IDLE',
    confirm_until_ms: 0,
    // Energy integration
    energy_mwh_x1000: 0,
    charge_mah_x1000: 0,
    on_ms: 0,
  };
}

export class MockOpenMdpEngine {
  constructor() {
    this.reset();
  }

  reset() {
    this.startMs = 0;
    this.nowMs = 0;
    this.tickCounter = 0;
    this.scpiCh = 1;
    this.remoteLocked = false;
    this.esr = 0;
    this.errQueue = [];
    this.wdtTimeoutMs = 0;
    this.wdtLastRxMs = 0;
    this.wdtTripped = false;
    this.hostEnabledMask = 0;
    this.streamHz = 0;
    this.lastStreamMs = 0;
    this.configSeq = 1;
    this.activePage = 0;

    this.group = {
      mask: 0x03, // CH1 + CH2 linked by default for demo convenience
      common_on: true,
      track_v: false,
    };

    this.presets = [
      {
        slot: 0,
        valid: true,
        name: 'LOGIC5V',
        slots: [
          { active: true, mode: 'CC', v_mv: 5000, i_ma: 2000, r_mohm: 0, p_mw: 0 },
          { active: true, mode: 'CC', v_mv: 3300, i_ma: 1500, r_mohm: 0, p_mw: 0 },
          { active: true, mode: 'CC', v_mv: 12000, i_ma: 3000, r_mohm: 0, p_mw: 0 },
          { active: true, mode: 'CR', v_mv: 12000, i_ma: 1000, r_mohm: 10000, p_mw: 15000 },
          { active: false },
          { active: false },
        ],
      },
      {
        slot: 1,
        valid: true,
        name: 'BENCH24V',
        slots: [
          { active: true, mode: 'CC', v_mv: 5000, i_ma: 1000, r_mohm: 0, p_mw: 0 },
          { active: true, mode: 'CC', v_mv: 12000, i_ma: 2000, r_mohm: 0, p_mw: 0 },
          { active: true, mode: 'CC', v_mv: 24000, i_ma: 5000, r_mohm: 0, p_mw: 0 },
          { active: true, mode: 'CC', v_mv: 24000, i_ma: 2500, r_mohm: 20000, p_mw: 60000 },
          { active: false },
          { active: false },
        ],
      },
      { slot: 2, valid: false, name: 'PRESET3', slots: [] },
      { slot: 3, valid: false, name: 'PRESET4', slots: [] },
    ];

    this.slots = Array.from({ length: MAX_SLOTS }, (_, i) => createEmptySlot(i + 1));

    // CH1: P905 in CV mode (5.000V / ~0.850A, SET 5.00V / 2.00A)
    Object.assign(this.slots[0], {
      paired: true,
      online: true,
      name: 'LOGIC5V',
      type: 'P905',
      link_ack: 100,
      output_on: true,
      mode: 'CV',
      raw_set_mv: 5000,
      raw_set_ma: 2000,
      set_mv: 5000,
      set_ma: 2000,
      raw_out_mv: 5000,
      raw_out_ma: 850,
      out_mv: 5000,
      out_ma: 850,
      in_mv: 12120,
      temp_dc: 314,
      load_r_ohm: 5.882, // 5V / 5.882 Ohm ≈ 0.850 A (CV)
      ripple_mv: 18,
      ripple_ma: 45,
      energy_mwh_x1000: 142000,
      charge_mah_x1000: 28400,
      on_ms: 120000,
    });

    // CH2: P905 in CC mode (11.840V / 1.250A, SET 12.00V / 1.25A)
    Object.assign(this.slots[1], {
      paired: true,
      online: true,
      name: 'RAIL12V',
      type: 'P905',
      link_ack: 99,
      output_on: true,
      mode: 'CC',
      raw_set_mv: 12000,
      raw_set_ma: 1250,
      set_mv: 12000,
      set_ma: 1250,
      raw_out_mv: 11840,
      raw_out_ma: 1250,
      out_mv: 11840,
      out_ma: 1250,
      in_mv: 19950,
      temp_dc: 362,
      load_r_ohm: 9.472, // 1.25A * 9.472 Ohm = 11.84V < 12.00V (CC)
      ripple_mv: 42,
      ripple_ma: 14,
      energy_mwh_x1000: 493000,
      charge_mah_x1000: 41600,
      on_ms: 120000,
    });

    // CH3: P906 OFF (0.000V / 0.000A, SET 24.00V / 5.00A)
    Object.assign(this.slots[2], {
      paired: true,
      online: true,
      name: 'MOTOR24',
      type: 'P906',
      link_ack: 100,
      output_on: false,
      mode: 'OFF',
      raw_set_mv: 24000,
      raw_set_ma: 5000,
      set_mv: 24000,
      set_ma: 5000,
      raw_out_mv: 0,
      raw_out_ma: 0,
      out_mv: 0,
      out_ma: 0,
      in_mv: 24050,
      temp_dc: 280,
      load_r_ohm: 8.0,
      ripple_mv: 22,
      ripple_ma: 35,
    });

    // CH4: L1060 Electronic Load in CR mode (12.000V / 1.200A, SET 10.0 Ohm)
    Object.assign(this.slots[3], {
      paired: true,
      online: true,
      name: 'LOAD_CR',
      type: 'L1060',
      link_ack: 98,
      output_on: true,
      mode: 'CR',
      load_mode: 'CR',
      raw_set_mv: 12000,
      raw_set_ma: 1200,
      set_mv: 12000,
      set_ma: 1200,
      set_r_mohm: 10000,
      set_p_mw: 15000,
      raw_out_mv: 12000,
      raw_out_ma: 1200,
      out_mv: 12000,
      out_ma: 1200,
      in_mv: 5020,
      temp_dc: 348,
      source_v_mv: 12000,
      ripple_mv: 30,
      ripple_ma: 28,
      energy_mwh_x1000: 480000,
      charge_mah_x1000: 40000,
      on_ms: 120000,
    });
  }

  effMaxMv(s) {
    const hard = getModuleRatings(s.type).max_mv;
    if (s.soft_max_mv > 0 && (hard === 0 || s.soft_max_mv < hard)) {
      return s.soft_max_mv;
    }
    return hard;
  }

  effMaxMa(s) {
    const hard = getModuleRatings(s.type).max_ma;
    if (s.soft_max_ma > 0 && (hard === 0 || s.soft_max_ma < hard)) {
      return s.soft_max_ma;
    }
    return hard;
  }

  effMaxMw(s) {
    const hard = getModuleRatings(s.type).max_mw;
    if (s.soft_max_mw > 0 && (hard === 0 || s.soft_max_mw < hard)) {
      return s.soft_max_mw;
    }
    return hard;
  }

  hasCalTrim(s) {
    const t = s.cal_trim;
    return t.v_off_mv !== 0 || t.v_gain_ppm !== 0 || t.i_off_ma !== 0 || t.i_gain_ppm !== 0;
  }

  outMw(s) {
    return Math.round((s.out_mv * s.out_ma) / 1000);
  }

  _touchWatchdog() {
    this.wdtLastRxMs = this.nowMs;
    this.wdtTripped = false;
  }

  _pushScpiErr(code, msg) {
    if (this.errQueue.length >= 8) {
      this.errQueue[this.errQueue.length - 1] = { code: -350, msg: 'Queue overflow' };
      return;
    }
    this.errQueue.push({ code, msg });
  }

  _popScpiErr() {
    if (this.errQueue.length === 0) return { code: 0, msg: 'No error' };
    return this.errQueue.shift();
  }

  _pushControlErrToScpi(errCode) {
    if (!errCode) return;
    this.esr |= 0x10;
    const map = {
      READ_ONLY: [-203, 'Command protected'],
      NOT_PAIRED: [-241, 'Hardware missing'],
      OFFLINE: [-240, 'Hardware offline'],
      LOCKED: [-203, 'Channel locked'],
      MODULE_ERR: [-310, 'Module error'],
      TRIPPED: [-310, 'Supervisory trip active'],
      REMOTE_LOCKED: [-203, 'Remote lock active'],
      CLAMPED: [-222, 'Limit exceeded'],
      INVALID_ARG: [-222, 'Data out of range'],
      TIMEOUT: [-310, 'Confirm timeout'],
    };
    const [c, m] = map[errCode] || [-310, 'Error'];
    this._pushScpiErr(c, m);
  }

  /**
   * Advance simulated time by dtMs (physics, ripple, confirmation settle, energy integration,
   * watchdog, and optional stream event emission).
   * Returns an array of emitted NDJSON event lines (usually 0 or 1).
   */
  tick(dtMs) {
    const dt = Math.max(0, Math.trunc(dtMs));
    this.nowMs += dt;
    this.tickCounter += 1;

    // 1. Update each paired slot
    for (const s of this.slots) {
      if (!s.paired) continue;

      // Settle pending confirmations after realistic ~120ms RF round-trip
      if (s.confirm === 'PENDING' && this.nowMs >= s.confirm_until_ms) {
        s.confirm = 'CONFIRMED';
      }

      if (!s.online) {
        s.out_mv = 0;
        s.out_ma = 0;
        s.mode = 'OFF';
        continue;
      }

      const phase = this.nowMs / 1000;
      const waveV = Math.sin(phase * 1.45 + s.ch * 1.3) * 0.65 + Math.sin(phase * 4.1 + s.ch) * 0.35;
      const waveI = Math.cos(phase * 1.15 + s.ch * 0.9) * 0.7 + Math.sin(phase * 3.3 + s.ch * 2.1) * 0.3;

      if (isPsuType(s.type)) {
        if (!s.output_on) {
          s.raw_out_mv = 0;
          s.raw_out_ma = 0;
          s.mode = s.err ? 'ERR' : 'OFF';
          // Cool down gently toward 26.5 C
          if (s.temp_dc > 265 && this.tickCounter % 4 === 0) s.temp_dc -= 1;
        } else {
          // Simple Ohm's law + CC/CV transition against virtual bench load
          const rOhm = Math.max(0.5, s.load_r_ohm);
          const wantedI = Math.round(s.raw_set_mv / rOhm);
          let baseV = s.raw_set_mv;
          let baseI = wantedI;
          if (wantedI >= s.raw_set_ma) {
            baseI = s.raw_set_ma;
            baseV = Math.min(s.raw_set_mv, Math.round(baseI * rOhm));
            s.mode = 'CC';
          } else {
            s.mode = 'CV';
          }
          const dv = Math.round(waveV * s.ripple_mv);
          const di = Math.round(waveI * s.ripple_ma);
          s.raw_out_mv = Math.max(0, Math.min(60000, baseV + dv));
          s.raw_out_ma = Math.max(0, Math.min(15000, baseI + di));

          const targetTemp = Math.min(650, Math.round(270 + (baseV * baseI) / 160000));
          if (this.tickCounter % 5 === 0) {
            if (s.temp_dc < targetTemp) s.temp_dc += 1;
            else if (s.temp_dc > targetTemp) s.temp_dc -= 1;
          }
        }
      } else if (isLoadType(s.type)) {
        if (!s.output_on) {
          s.raw_out_mv = 0;
          s.raw_out_ma = 0;
          s.mode = s.err ? 'ERR' : 'OFF';
          if (s.temp_dc > 270 && this.tickCounter % 4 === 0) s.temp_dc -= 1;
        } else {
          s.mode = s.load_mode;
          const srcV = s.source_v_mv || 12000;
          let baseV = srcV;
          let baseI = 1000;
          if (s.load_mode === 'CC') {
            baseI = s.raw_set_ma;
            baseV = Math.max(500, Math.round(srcV - baseI * 0.08));
          } else if (s.load_mode === 'CV') {
            baseV = Math.min(srcV, s.raw_set_mv);
            baseI = Math.max(50, Math.min(10000, Math.round((srcV - baseV + 1000) * 1.1)));
          } else if (s.load_mode === 'CR') {
            const rOhm = Math.max(0.01, s.set_r_mohm / 1000);
            baseV = srcV;
            baseI = Math.min(10000, Math.round(baseV / rOhm));
          } else if (s.load_mode === 'CP') {
            baseV = srcV;
            baseI = Math.min(10000, Math.round((s.set_p_mw * 1000) / Math.max(1000, baseV)));
          }
          const dv = Math.round(waveV * s.ripple_mv);
          const di = Math.round(waveI * s.ripple_ma);
          s.raw_out_mv = Math.max(0, Math.min(60000, baseV + dv));
          s.raw_out_ma = Math.max(0, Math.min(10000, baseI + di));

          const targetTemp = Math.min(720, Math.round(280 + (baseV * baseI) / 140000));
          if (this.tickCounter % 5 === 0) {
            if (s.temp_dc < targetTemp) s.temp_dc += 1;
            else if (s.temp_dc > targetTemp) s.temp_dc -= 1;
          }
        }
      }

      // Apply software cal_trim to telemetry (matching firmware SlotManager)
      s.out_mv = applyTrimU16(s.raw_out_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
      s.out_ma = applyTrimU16(s.raw_out_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);

      // Integrate energy/charge while output is ON
      if (s.output_on && dt > 0) {
        s.on_ms += dt;
        const pMw = this.outMw(s);
        // uWh = mW * dt_ms / 3600
        s.energy_mwh_x1000 += Math.round((pMw * dt) / 3600);
        // uAh = mA * dt_ms / 3600
        s.charge_mah_x1000 += Math.round((s.out_ma * dt) / 3600);
      }
    }

    // 2. Host watchdog check
    if (this.wdtTimeoutMs > 0 && !this.wdtTripped) {
      if (this.nowMs - this.wdtLastRxMs > this.wdtTimeoutMs) {
        this.wdtTripped = true;
        for (let i = 0; i < MAX_SLOTS; i++) {
          if ((this.hostEnabledMask & (1 << i)) !== 0) {
            this._forceSlotOff(this.slots[i]);
          }
        }
        this.hostEnabledMask = 0;
      }
    }

    // 3. Periodic status stream event
    const emitted = [];
    if (this.streamHz > 0) {
      const periodMs = Math.floor(1000 / this.streamHz);
      if (this.nowMs - this.lastStreamMs >= periodMs) {
        this.lastStreamMs = this.nowMs;
        emitted.push(
          JSON.stringify({
            event: 'status',
            ms: this.nowMs,
            slots: this._buildStatusSlots(0),
          })
        );
      }
    }
    return emitted;
  }

  _forceSlotOff(s) {
    s.output_on = false;
    s.raw_out_mv = 0;
    s.raw_out_ma = 0;
    s.out_mv = 0;
    s.out_ma = 0;
    s.mode = s.err ? 'ERR' : 'OFF';
    s.confirm = 'PENDING';
    s.confirm_until_ms = this.nowMs + 80;
  }

  _buildSlotJson(s) {
    return {
      ch: s.ch,
      name: s.name,
      type: s.type,
      online: s.paired && s.online,
      trimmed: this.hasCalTrim(s),
      link_ack: s.link_ack,
      v_mv: s.out_mv,
      i_ma: s.out_ma,
      p_mw: this.outMw(s),
      in_mv: s.in_mv,
      temp_dc: s.temp_dc,
      mode: s.mode,
      on: s.output_on,
      locked: s.locked,
      err: s.err,
      trip: s.trip,
      mismatch: s.mismatch,
      set_mv: s.set_mv,
      set_ma: s.set_ma,
      set_r_mohm: s.set_r_mohm,
      set_p_mw: s.set_p_mw,
      confirm: s.confirm,
      lim_mv: this.effMaxMv(s),
      lim_ma: this.effMaxMa(s),
      lim_mw: this.effMaxMw(s),
      wh_mwh: Math.floor(s.energy_mwh_x1000 / 1000),
      ah_mah: Math.floor(s.charge_mah_x1000 / 1000),
    };
  }

  _buildStatusSlots(chFilter) {
    if (chFilter >= 1 && chFilter <= MAX_SLOTS) {
      return [this._buildSlotJson(this.slots[chFilter - 1])];
    }
    return this.slots.filter((s) => s.paired).map((s) => this._buildSlotJson(s));
  }

  _validateSet(idx, req) {
    if (idx < 0 || idx >= MAX_SLOTS || !this.slots[idx].paired) {
      return { err: 'NOT_PAIRED' };
    }
    const s = this.slots[idx];
    const pureOff =
      req.has_on &&
      !req.on &&
      !req.has_v &&
      !req.has_i &&
      !req.has_r &&
      !req.has_p &&
      !req.has_mode;

    if (pureOff) {
      return { err: null, pureOff: true };
    }

    if (this.remoteLocked) return { err: 'REMOTE_LOCKED' };
    if (!s.online) return { err: 'OFFLINE' };
    if (s.locked) return { err: 'LOCKED' };
    if (s.err !== 0) return { err: 'MODULE_ERR' };
    if (s.trip && s.trip !== 'NONE') return { err: 'TRIPPED' };

    const hard = getModuleRatings(s.type);
    const maxMv = this.effMaxMv(s);
    const maxMa = this.effMaxMa(s);
    const maxMw = this.effMaxMw(s);

    if (req.has_mode) {
      if (!isLoadType(s.type)) return { err: 'INVALID_ARG' };
      if (!['CC', 'CV', 'CR', 'CP'].includes(req.mode)) return { err: 'INVALID_ARG' };
      const turningOff = req.has_on && !req.on;
      if (s.output_on && !turningOff && req.mode !== s.load_mode) {
        return { err: 'INVALID_ARG' };
      }
    }

    if (req.has_r) {
      if (!isLoadType(s.type)) return { err: 'INVALID_ARG' };
      if (req.r_mohm < hard.min_r_mohm) return { err: 'INVALID_ARG' };
      if (req.r_mohm > hard.max_r_mohm) return { err: 'CLAMPED' };
    }

    if (req.has_p) {
      if (!isLoadType(s.type)) return { err: 'INVALID_ARG' };
      if (req.p_mw < hard.min_p_mw) return { err: 'INVALID_ARG' };
      if (req.p_mw > maxMw) return { err: 'CLAMPED' };
    }

    let rawV = s.raw_set_mv;
    if (req.has_v) {
      if (hard.max_mv === 0) return { err: 'INVALID_ARG' };
      if (req.v_mv < hard.min_mv) return { err: 'INVALID_ARG' };
      if (req.v_mv > maxMv) return { err: 'CLAMPED' };
      rawV = inverseTrimU16(req.v_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
      if (rawV < hard.min_mv) return { err: 'INVALID_ARG' };
      if (rawV > maxMv) return { err: 'CLAMPED' };
    }

    let rawI = s.raw_set_ma;
    if (req.has_i) {
      if (hard.max_ma === 0) return { err: 'INVALID_ARG' };
      if (req.i_ma < hard.min_ma) return { err: 'INVALID_ARG' };
      if (req.i_ma > maxMa) return { err: 'CLAMPED' };
      rawI = inverseTrimU16(req.i_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
      if (rawI < hard.min_ma) return { err: 'INVALID_ARG' };
      if (rawI > maxMa) return { err: 'CLAMPED' };
    }

    // Re-check existing setpoints against effective limits before turning ON.
    if (req.has_on && req.on && isPsuType(s.type)) {
      const effV = req.has_v ? req.v_mv : s.set_mv;
      const effI = req.has_i ? req.i_ma : s.set_ma;
      if ((maxMv > 0 && (effV > maxMv || rawV > maxMv)) || (maxMa > 0 && (effI > maxMa || rawI > maxMa))) {
        return { err: 'CLAMPED' };
      }
    }

    // Enforce both hard and soft power rating for PSUs (on V/I change or ON).
    if ((req.has_v || req.has_i || (req.has_on && req.on)) && isPsuType(s.type) && maxMw > 0) {
      const effV = req.has_v ? req.v_mv : s.set_mv;
      const effI = req.has_i ? req.i_ma : s.set_ma;
      if (effV > 0 && effI > 0 && Math.floor((effV * effI) / 1000) > maxMw) {
        return { err: 'CLAMPED' };
      }
      if (rawV > 0 && rawI > 0 && Math.floor((rawV * rawI) / 1000) > maxMw) {
        return { err: 'CLAMPED' };
      }
    }

    return { err: null, pureOff: false, rawV, rawI };
  }

  _applySet(idx, req, { fromHost = true } = {}) {
    const check = this._validateSet(idx, req);
    if (check.err) return check.err;

    const s = this.slots[idx];
    if (check.pureOff) {
      this._forceSlotOff(s);
      this.hostEnabledMask &= ~(1 << idx);
      return null;
    }

    if (req.has_v) {
      s.raw_set_mv = check.rawV;
      s.set_mv = applyTrimU16(s.raw_set_mv, s.cal_trim.v_off_mv, s.cal_trim.v_gain_ppm);
    }
    if (req.has_i) {
      s.raw_set_ma = check.rawI;
      s.set_ma = applyTrimU16(s.raw_set_ma, s.cal_trim.i_off_ma, s.cal_trim.i_gain_ppm);
    }
    if (req.has_r) {
      s.set_r_mohm = req.r_mohm;
    }
    if (req.has_p) {
      s.set_p_mw = req.p_mw;
    }
    if (req.has_mode) {
      s.load_mode = req.mode;
      if (s.output_on) s.mode = s.load_mode;
    }
    if (req.has_on) {
      s.output_on = req.on;
      if (req.on && fromHost) {
        this.hostEnabledMask |= 1 << idx;
      } else if (!req.on) {
        this.hostEnabledMask &= ~(1 << idx);
        s.raw_out_mv = 0;
        s.raw_out_ma = 0;
        s.out_mv = 0;
        s.out_ma = 0;
        s.mode = 'OFF';
      }
    }

    s.confirm = 'PENDING';
    s.confirm_until_ms = this.nowMs + 120;
    return null;
  }

  /**
   * Process one incoming line (NDJSON starting with '{' or SCPI) and return
   * an array of response lines (0 or 1 lines).
   */
  handleLine(rawLine) {
    const line = String(rawLine ?? '').trim();
    if (!line) return [];
    const c0 = line[0];
    if (c0 === '{') {
      return [this._handleNdjson(line)];
    }
    if (c0 === '*' || c0 === ':' || /^[A-Za-z]/.test(c0)) {
      return this._handleScpi(line);
    }
    this.esr |= 0x20;
    this._pushScpiErr(-102, 'Syntax error');
    return [];
  }

  _ndOk(hasId, id, extra = {}) {
    const out = {};
    if (hasId) out.id = id;
    out.ok = true;
    Object.assign(out, extra);
    return JSON.stringify(out);
  }

  _ndErr(hasId, id, err) {
    const out = {};
    if (hasId) out.id = id;
    out.ok = false;
    out.err = err;
    return JSON.stringify(out);
  }

  _handleNdjson(line) {
    let msg;
    try {
      msg = JSON.parse(line);
    } catch {
      return this._ndErr(false, 0, 'INVALID_ARG');
    }
    if (!msg || typeof msg !== 'object' || Array.isArray(msg)) {
      return this._ndErr(false, 0, 'INVALID_ARG');
    }

    let hasId = false;
    let id = 0;
    if ('id' in msg) {
      if (!Number.isInteger(msg.id)) {
        return this._ndErr(false, 0, 'INVALID_ARG');
      }
      hasId = true;
      id = msg.id;
    }

    if (typeof msg.cmd !== 'string') {
      return this._ndErr(hasId, id, 'INVALID_ARG');
    }

    const cmd = msg.cmd;
    const hasOnlyKeys = (allowed) => Object.keys(msg).every((k) => allowed.includes(k));

    if (cmd === 'info') {
      if (!hasOnlyKeys(['id', 'cmd'])) return this._ndErr(hasId, id, 'INVALID_ARG');
      return this._ndOk(hasId, id, {
        fw: FW_VERSION,
        uid: DEMO_UID,
        rf_ok: true,
        remote_locked: this.remoteLocked,
        capabilities: [...CAPABILITIES],
        slots: this.slots.map((s) => ({
          ch: s.ch,
          paired: s.paired,
          type: s.type,
          online: s.paired && s.online,
        })),
      });
    }

    if (cmd === 'status') {
      if (!hasOnlyKeys(['id', 'cmd', 'ch'])) return this._ndErr(hasId, id, 'INVALID_ARG');
      let chFilter = 0;
      if ('ch' in msg) {
        if (!Number.isInteger(msg.ch) || msg.ch < 1 || msg.ch > MAX_SLOTS) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        chFilter = msg.ch;
      }
      return this._ndOk(hasId, id, { slots: this._buildStatusSlots(chFilter) });
    }

    if (cmd === 'ping' || cmd === 'wdog_ping') {
      if (!hasOnlyKeys(['id', 'cmd'])) return this._ndErr(hasId, id, 'INVALID_ARG');
      this._touchWatchdog();
      return this._ndOk(hasId, id);
    }

    if (cmd === 'all_off') {
      if (!hasOnlyKeys(['id', 'cmd'])) return this._ndErr(hasId, id, 'INVALID_ARG');
      this._touchWatchdog();
      for (const s of this.slots) {
        if (s.paired) this._forceSlotOff(s);
      }
      this.hostEnabledMask = 0;
      return this._ndOk(hasId, id);
    }

    if (cmd === 'set') {
      if (!hasOnlyKeys(['id', 'cmd', 'ch', 'v_mv', 'i_ma', 'r_mohm', 'p_mw', 'mode', 'on'])) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (!Number.isInteger(msg.ch) || msg.ch < 1 || msg.ch > MAX_SLOTS) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      const req = {};
      if ('v_mv' in msg) {
        if (!Number.isInteger(msg.v_mv) || msg.v_mv < 0) return this._ndErr(hasId, id, 'INVALID_ARG');
        req.has_v = true;
        req.v_mv = Math.min(65535, msg.v_mv);
      }
      if ('i_ma' in msg) {
        if (!Number.isInteger(msg.i_ma) || msg.i_ma < 0) return this._ndErr(hasId, id, 'INVALID_ARG');
        req.has_i = true;
        req.i_ma = Math.min(65535, msg.i_ma);
      }
      if ('r_mohm' in msg) {
        if (!Number.isInteger(msg.r_mohm) || msg.r_mohm < 0) return this._ndErr(hasId, id, 'INVALID_ARG');
        req.has_r = true;
        req.r_mohm = msg.r_mohm;
      }
      if ('p_mw' in msg) {
        if (!Number.isInteger(msg.p_mw) || msg.p_mw < 0) return this._ndErr(hasId, id, 'INVALID_ARG');
        req.has_p = true;
        req.p_mw = msg.p_mw;
      }
      if ('mode' in msg) {
        const lm = typeof msg.mode === 'string' ? parseLoadMode(msg.mode) : null;
        if (!lm) return this._ndErr(hasId, id, 'INVALID_ARG');
        req.has_mode = true;
        req.mode = lm;
      }
      if ('on' in msg) {
        if (typeof msg.on !== 'boolean') return this._ndErr(hasId, id, 'INVALID_ARG');
        req.has_on = true;
        req.on = msg.on;
      }
      if (!req.has_v && !req.has_i && !req.has_r && !req.has_p && !req.has_mode && !req.has_on) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      const err = this._applySet(msg.ch - 1, req, { fromHost: true });
      if (!err) this._touchWatchdog();
      return err ? this._ndErr(hasId, id, err) : this._ndOk(hasId, id, { queued: true });
    }

    if (cmd === 'limits') {
      if (!hasOnlyKeys(['id', 'cmd', 'ch', 'max_mv', 'max_ma', 'max_mw'])) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (!Number.isInteger(msg.ch) || msg.ch < 1 || msg.ch > MAX_SLOTS) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (this.remoteLocked) return this._ndErr(hasId, id, 'REMOTE_LOCKED');
      const s = this.slots[msg.ch - 1];
      const hasMv = 'max_mv' in msg;
      const hasMa = 'max_ma' in msg;
      const hasMw = 'max_mw' in msg;
      if (!hasMv && !hasMa && !hasMw) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (hasMv && (!Number.isInteger(msg.max_mv) || msg.max_mv < 0 || msg.max_mv > 65535)) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (hasMa && (!Number.isInteger(msg.max_ma) || msg.max_ma < 0 || msg.max_ma > 65535)) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (hasMw && (!Number.isInteger(msg.max_mw) || msg.max_mw < 0)) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (!s.paired) return this._ndErr(hasId, id, 'NOT_PAIRED');
      // Safety invariant: USB can only tighten (lower) soft limits; raising or clearing (0) requires front panel.
      const curMv = this.effMaxMv(s);
      const curMa = this.effMaxMa(s);
      const curMw = this.effMaxMw(s);
      if (hasMv && (msg.max_mv === 0 || (curMv > 0 && msg.max_mv > curMv))) {
        return this._ndErr(hasId, id, 'READ_ONLY');
      }
      if (hasMa && (msg.max_ma === 0 || (curMa > 0 && msg.max_ma > curMa))) {
        return this._ndErr(hasId, id, 'READ_ONLY');
      }
      if (hasMw && (msg.max_mw === 0 || (curMw > 0 && msg.max_mw > curMw))) {
        return this._ndErr(hasId, id, 'READ_ONLY');
      }
      if (hasMv) s.soft_max_mv = msg.max_mv;
      if (hasMa) s.soft_max_ma = msg.max_ma;
      if (hasMw) s.soft_max_mw = msg.max_mw;
      return this._ndOk(hasId, id);
    }

    if (cmd === 'cal_trim') {
      if (!hasOnlyKeys(['id', 'cmd', 'ch', 'v_off_mv', 'v_gain_ppm', 'i_off_ma', 'i_gain_ppm'])) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (!Number.isInteger(msg.ch) || msg.ch < 1 || msg.ch > MAX_SLOTS) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (this.remoteLocked) return this._ndErr(hasId, id, 'REMOTE_LOCKED');
      const s = this.slots[msg.ch - 1];
      const hasVOff = 'v_off_mv' in msg;
      const hasVGain = 'v_gain_ppm' in msg;
      const hasIOff = 'i_off_ma' in msg;
      const hasIGain = 'i_gain_ppm' in msg;
      if (!hasVOff && !hasVGain && !hasIOff && !hasIGain) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      const next = { ...s.cal_trim };
      if (hasVOff) {
        if (!Number.isInteger(msg.v_off_mv) || msg.v_off_mv < -MAX_DEMO_TRIM_V_OFF_MV || msg.v_off_mv > MAX_DEMO_TRIM_V_OFF_MV) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        next.v_off_mv = msg.v_off_mv;
      }
      if (hasVGain) {
        if (
          !Number.isInteger(msg.v_gain_ppm) ||
          msg.v_gain_ppm < -MAX_DEMO_TRIM_GAIN_PPM ||
          msg.v_gain_ppm > MAX_DEMO_TRIM_GAIN_PPM
        ) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        next.v_gain_ppm = msg.v_gain_ppm;
      }
      if (hasIOff) {
        if (!Number.isInteger(msg.i_off_ma) || msg.i_off_ma < -MAX_DEMO_TRIM_I_OFF_MA || msg.i_off_ma > MAX_DEMO_TRIM_I_OFF_MA) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        next.i_off_ma = msg.i_off_ma;
      }
      if (hasIGain) {
        if (
          !Number.isInteger(msg.i_gain_ppm) ||
          msg.i_gain_ppm < -MAX_DEMO_TRIM_GAIN_PPM ||
          msg.i_gain_ppm > MAX_DEMO_TRIM_GAIN_PPM
        ) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        next.i_gain_ppm = msg.i_gain_ppm;
      }
      if (!s.paired) return this._ndErr(hasId, id, 'NOT_PAIRED');
      s.cal_trim = next;
      s.out_mv = applyTrimU16(s.raw_out_mv, next.v_off_mv, next.v_gain_ppm);
      s.out_ma = applyTrimU16(s.raw_out_ma, next.i_off_ma, next.i_gain_ppm);
      s.set_mv = applyTrimU16(s.raw_set_mv, next.v_off_mv, next.v_gain_ppm);
      s.set_ma = applyTrimU16(s.raw_set_ma, next.i_off_ma, next.i_gain_ppm);
      return this._ndOk(hasId, id);
    }

    if (cmd === 'watchdog') {
      if (!hasOnlyKeys(['id', 'cmd', 'timeout_ms'])) return this._ndErr(hasId, id, 'INVALID_ARG');
      if (!Number.isInteger(msg.timeout_ms) || msg.timeout_ms < 0) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (this.remoteLocked && this.wdtTimeoutMs > 0 && (msg.timeout_ms === 0 || msg.timeout_ms > this.wdtTimeoutMs)) {
        return this._ndErr(hasId, id, 'REMOTE_LOCKED');
      }
      this.wdtTimeoutMs = msg.timeout_ms;
      this.wdtLastRxMs = this.nowMs;
      this.wdtTripped = false;
      return this._ndOk(hasId, id);
    }

    if (cmd === 'stream') {
      if (!Number.isInteger(msg.hz) || msg.hz < 0 || msg.hz > MAX_STREAM_HZ) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      this.streamHz = msg.hz;
      this.lastStreamMs = this.nowMs;
      return this._ndOk(hasId, id);
    }

    if (cmd === 'rename') {
      if (!Number.isInteger(msg.ch) || msg.ch < 1 || msg.ch > MAX_SLOTS || typeof msg.name !== 'string') {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      this.slots[msg.ch - 1].name = sanitizeName(msg.name);
      return this._ndOk(hasId, id);
    }

    if (cmd === 'presets') {
      return this._ndOk(hasId, id, {
        presets: this.presets.map((p) => ({ slot: p.slot, valid: p.valid, name: p.name })),
      });
    }

    if (cmd === 'preset_save') {
      if (!Number.isInteger(msg.slot) || msg.slot < 0 || msg.slot >= NUM_PRESETS) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      const p = this.presets[msg.slot];
      let name = p.name || `PRESET${msg.slot + 1}`;
      if ('name' in msg) {
        if (typeof msg.name !== 'string') return this._ndErr(hasId, id, 'INVALID_ARG');
        name = sanitizeName(msg.name) || `PRESET${msg.slot + 1}`;
      }
      p.valid = true;
      p.name = name;
      p.slots = this.slots.map((s) => ({
        active: s.paired,
        mode: s.load_mode,
        v_mv: s.set_mv,
        i_ma: s.set_ma,
        r_mohm: s.set_r_mohm,
        p_mw: s.set_p_mw,
      }));
      return this._ndOk(hasId, id);
    }

    if (cmd === 'preset_load') {
      if (!Number.isInteger(msg.slot) || msg.slot < 0 || msg.slot >= NUM_PRESETS) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      const p = this.presets[msg.slot];
      if (!p || !p.valid) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      const err = this._applyPreset(p);
      if (!err) this._touchWatchdog();
      return err ? this._ndErr(hasId, id, err) : this._ndOk(hasId, id, { queued: true });
    }

    if (cmd === 'group') {
      const next = { ...this.group };
      if ('mask' in msg) {
        if (!Number.isInteger(msg.mask) || msg.mask < 0 || msg.mask > 63) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        next.mask = msg.mask;
      }
      if ('common_on' in msg) {
        if (typeof msg.common_on !== 'boolean') return this._ndErr(hasId, id, 'INVALID_ARG');
        next.common_on = msg.common_on;
      }
      if ('track_v' in msg || 'track_voltage' in msg) {
        const v = 'track_v' in msg ? msg.track_v : msg.track_voltage;
        if (typeof v !== 'boolean') return this._ndErr(hasId, id, 'INVALID_ARG');
        next.track_v = v;
      }
      this.group = next;
      return this._ndOk(hasId, id, {
        mask: this.group.mask,
        common_on: this.group.common_on,
        track_v: this.group.track_v,
      });
    }

    if (cmd === 'group_set') {
      let mask = this.group.mask;
      if ('mask' in msg) {
        if (!Number.isInteger(msg.mask) || msg.mask < 0 || msg.mask > 63) {
          return this._ndErr(hasId, id, 'INVALID_ARG');
        }
        mask = msg.mask;
      }
      const hasOn = 'on' in msg;
      const hasV = 'v_mv' in msg;
      if (mask === 0 || (!hasOn && !hasV)) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }
      if (hasOn && typeof msg.on !== 'boolean') return this._ndErr(hasId, id, 'INVALID_ARG');
      if (hasV && (!Number.isInteger(msg.v_mv) || msg.v_mv < 0)) {
        return this._ndErr(hasId, id, 'INVALID_ARG');
      }

      const err = this._applyGroupSet(mask, hasOn ? msg.on : null, hasV ? Math.min(65535, msg.v_mv) : null);
      if (!err) this._touchWatchdog();
      return err ? this._ndErr(hasId, id, err) : this._ndOk(hasId, id, { queued: true });
    }

    if (cmd === 'save') {
      this.configSeq += 1;
      this.activePage = this.activePage === 0 ? 1 : 0;
      return this._ndOk(hasId, id, { seq: this.configSeq, page: this.activePage });
    }

    if (cmd === 'factory_reset_config') {
      if (!hasOnlyKeys(['id', 'cmd'])) return this._ndErr(hasId, id, 'INVALID_ARG');
      // Parity with firmware ProtoEngine refusal order:
      // 1) remote_locked -> REMOTE_LOCKED
      // 2) any output ON -> OUTPUT_ON
      // 3) any pending confirm -> BUSY
      // 4) any soft limit set -> READ_ONLY
      if (this.remoteLocked) return this._ndErr(hasId, id, 'REMOTE_LOCKED');
      if (this.slots.some((s) => s.paired && s.output_on)) {
        return this._ndErr(hasId, id, 'OUTPUT_ON');
      }
      if (this.slots.some((s) => s.paired && s.confirm === 'PENDING')) {
        return this._ndErr(hasId, id, 'BUSY');
      }
      if (this.slots.some((s) => s.paired && (s.soft_max_mv > 0 || s.soft_max_ma > 0 || s.soft_max_mw > 0))) {
        return this._ndErr(hasId, id, 'READ_ONLY');
      }
      for (const s of this.slots) {
        s.name = '';
        s.cal_trim = { v_off_mv: 0, v_gain_ppm: 0, i_off_ma: 0, i_gain_ppm: 0 };
        s.set_mv = s.raw_set_mv;
        s.set_ma = s.raw_set_ma;
        s.out_mv = s.raw_out_mv;
        s.out_ma = s.raw_out_ma;
      }
      this.group = { mask: 0, common_on: true, track_v: false };
      for (let i = 0; i < NUM_PRESETS; i++) {
        this.presets[i] = { slot: i, valid: false, name: `PRESET${i + 1}`, slots: [] };
      }
      return this._ndOk(hasId, id);
    }

    return this._ndErr(hasId, id, 'INVALID_ARG');
  }

  _applyPreset(preset) {
    let applied = 0;
    let firstErr = null;
    for (let i = 0; i < MAX_SLOTS; i++) {
      const sp = preset.slots[i];
      const s = this.slots[i];
      if (!sp || !sp.active || !s.paired) continue;
      if (!s.online) {
        if (s.output_on) this._forceSlotOff(s);
        if (!firstErr) firstErr = 'OFFLINE';
        continue;
      }
      // Safety: recalling a preset ALWAYS forces outputs OFF
      const req = { has_on: true, on: false };
      if (isPsuType(s.type)) {
        if (sp.v_mv > 0) {
          req.has_v = true;
          req.v_mv = sp.v_mv;
        }
        req.has_i = true;
        req.i_ma = sp.i_ma;
      } else if (isLoadType(s.type)) {
        const lm = sp.mode || 'CC';
        req.has_mode = true;
        req.mode = lm;
        if (lm === 'CC' && sp.i_ma > 0) {
          req.has_i = true;
          req.i_ma = sp.i_ma;
        } else if (lm === 'CV' && sp.v_mv > 0) {
          req.has_v = true;
          req.v_mv = sp.v_mv;
        } else if (lm === 'CR' && sp.r_mohm > 0) {
          req.has_r = true;
          req.r_mohm = sp.r_mohm;
        } else if (lm === 'CP' && sp.p_mw > 0) {
          req.has_p = true;
          req.p_mw = sp.p_mw;
        }
      }
      const err = this._applySet(i, req, { fromHost: true });
      if (!err) {
        applied += 1;
      } else {
        if (s.output_on) this._forceSlotOff(s);
        if (!firstErr || firstErr === 'OFFLINE') firstErr = err;
      }
    }
    if (applied > 0 && (!firstErr || firstErr === 'OFFLINE')) return null;
    return firstErr || 'NOT_PAIRED';
  }

  _applyGroupSet(mask, on, vMv) {
    const members = [];
    for (let i = 0; i < MAX_SLOTS; i++) {
      if ((mask & (1 << i)) !== 0 && this.slots[i].paired) {
        members.push(i);
      }
    }
    if (members.length === 0) return 'NOT_PAIRED';

    // Atomic validation before mutating any member
    if (vMv !== null) {
      for (const idx of members) {
        const c = this._validateSet(idx, { has_v: true, v_mv: vMv });
        if (c.err) return c.err;
      }
    }
    if (on === true) {
      for (const idx of members) {
        const c = this._validateSet(idx, { has_on: true, on: true });
        if (c.err) return c.err;
      }
    }

    if (on === false) {
      for (const idx of members) this._applySet(idx, { has_on: true, on: false });
      if (vMv !== null) {
        for (const idx of members) this._applySet(idx, { has_v: true, v_mv: vMv });
      }
    } else {
      if (vMv !== null) {
        for (const idx of members) this._applySet(idx, { has_v: true, v_mv: vMv });
      }
      if (on === true) {
        for (const idx of members) this._applySet(idx, { has_on: true, on: true });
      }
    }
    return null;
  }

  _handleScpi(line) {
    const replies = [];
    const parts = line.split(';').map((p) => p.trim()).filter(Boolean);
    for (const part of parts) {
      const r = this._handleScpiSingle(part);
      if (r !== null) replies.push(r);
    }
    return replies;
  }

  _handleScpiSingle(cmdLine) {
    const sp = cmdLine.search(/\s/);
    let hdr = sp === -1 ? cmdLine : cmdLine.slice(0, sp);
    const arg = sp === -1 ? '' : cmdLine.slice(sp).trim();

    if (hdr.startsWith('*')) {
      const up = hdr.toUpperCase();
      if (up === '*IDN?') {
        return `OpenMDP,MDP-M01,${DEMO_UID},${FW_VERSION}`;
      }
      if (up === '*RST') {
        this._touchWatchdog();
        for (const s of this.slots) if (s.paired) this._forceSlotOff(s);
        this.hostEnabledMask = 0;
        return null;
      }
      if (up === '*CLS') {
        this.errQueue = [];
        this.esr = 0;
        return null;
      }
      if (up === '*OPC?') {
        const pending = this.slots.some((s) => s.paired && s.confirm === 'PENDING');
        return pending ? '0' : '1';
      }
      if (up === '*OPC') {
        this.esr |= 0x01;
        return null;
      }
      if (up === '*ESR?') {
        const v = this.esr;
        this.esr = 0;
        return String(v);
      }
      if (up === '*STB?') {
        let stb = 0;
        if (this.errQueue.length > 0) stb |= 0x04;
        if (this.esr !== 0) stb |= 0x20;
        return String(stb);
      }
      if (up === '*WAI') {
        return null;
      }
      this.esr |= 0x20;
      this._pushScpiErr(-113, 'Undefined header');
      return null;
    }

    if (hdr.startsWith(':')) hdr = hdr.slice(1);
    let isQuery = false;
    if (hdr.endsWith('?')) {
      isQuery = true;
      hdr = hdr.slice(0, -1);
    }
    const seg = hdr.split(':').map((s) => s.toUpperCase());
    if (seg.length >= 2 && (seg[0] === 'SOUR' || seg[0] === 'SOURCE')) {
      seg.shift();
    }

    const tok = (idx, a, b) => seg[idx] === a || seg[idx] === b;
    const parseOptCh = (a) => {
      if (!a) return this.scpiCh;
      return parseAtChannel(a);
    };
    const splitValAndCh = (a) => {
      const idx = a.indexOf(',');
      if (idx === -1) return { val: a.trim(), ch: this.scpiCh };
      const ch = parseAtChannel(a.slice(idx + 1).trim());
      return ch === null ? null : { val: a.slice(0, idx).trim(), ch };
    };

    // SYST
    if (tok(0, 'SYST', 'SYSTEM')) {
      if (isQuery && seg.length >= 2 && tok(1, 'ERR', 'ERROR')) {
        const e = this._popScpiErr();
        return `${e.code},"${e.msg}"`;
      }
      if (isQuery && seg.length === 2 && tok(1, 'VERS', 'VERSION')) {
        return '1999.0';
      }
      if (isQuery && seg.length === 3 && tok(1, 'CHAN', 'CHANNEL') && tok(2, 'COUN', 'COUNT')) {
        return String(this.slots.filter((s) => s.paired).length);
      }
      if (isQuery && seg.length === 2 && seg[1] === 'LINK') {
        const items = this.slots
          .filter((s) => s.paired)
          .map((s) => `${s.ch}:${s.online ? 'ONLINE' : 'OFFLINE'}:${s.link_ack}:${s.missed_consecutive}`);
        return items.length ? items.join(',') : 'NONE';
      }
      if (!isQuery && seg.length === 3 && ((seg[1] === 'WDOG' && seg[2] === 'FEED') || (tok(1, 'COMM', 'COMMUNICATE') && seg[2] === 'PING'))) {
        this._touchWatchdog();
        return null;
      }
      if (seg.length === 3 && tok(1, 'COMM', 'COMMUNICATE') && tok(2, 'TIM', 'TIMEOUT')) {
        if (isQuery) {
          return String(this.wdtTimeoutMs);
        }
        if (!/^\d+$/.test(arg)) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        const nextMs = Number(arg);
        if (this.remoteLocked && this.wdtTimeoutMs > 0 && (nextMs === 0 || nextMs > this.wdtTimeoutMs)) {
          this._pushControlErrToScpi('REMOTE_LOCKED');
          return null;
        }
        this.wdtTimeoutMs = nextMs;
        this.wdtLastRxMs = this.nowMs;
        this.wdtTripped = false;
        return null;
      }
      if (!isQuery && seg.length === 2 && seg[1] === 'RWL') {
        this.remoteLocked = true;
        return null;
      }
      if (!isQuery && seg.length === 2 && (seg[1] === 'LOC' || seg[1] === 'LOCAL' || seg[1] === 'REM' || seg[1] === 'REMOTE')) {
        this.remoteLocked = false;
        return null;
      }
      if (!isQuery && seg.length === 3 && (tok(1, 'CONF', 'CONFIG') || seg[1] === 'CONFIGURATION') && seg[2] === 'SAVE') {
        this.configSeq += 1;
        this.activePage = this.activePage === 0 ? 1 : 0;
        return null;
      }
    }

    // INST
    if (tok(0, 'INST', 'INSTRUMENT')) {
      if (seg.length === 2 && tok(1, 'NSEL', 'NSELECT')) {
        if (isQuery) {
          return String(this.scpiCh);
        }
        const ch = Number(arg);
        if (!Number.isInteger(ch) || ch < 1 || ch > MAX_SLOTS) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        this.scpiCh = ch;
        return null;
      }
      if (isQuery && seg.length === 2 && tok(1, 'CAT', 'CATALOG')) {
        const items = this.slots
          .filter((s) => s.paired)
          .map((s) => `"CH${s.ch}:${s.type}:${s.online ? 'ONLINE' : 'OFFLINE'}:${s.output_on ? 'ON' : 'OFF'}"`);
        return items.length ? items.join(',') : '""';
      }
    }

    // VOLT
    if (tok(0, 'VOLT', 'VOLTAGE')) {
      if (seg.length === 1 || (seg.length === 2 && tok(1, 'LEV', 'LEVEL'))) {
        if (isQuery) {
          const ch = parseOptCh(arg);
          if (!ch) {
            this.esr |= 0x10;
            this._pushScpiErr(-222, 'Data out of range');
            return null;
          }
          return fmtMilli(this.slots[ch - 1].set_mv);
        }
        const spv = splitValAndCh(arg);
        const mv = spv ? parseScaledMilli(spv.val, 'V') : null;
        if (!spv || mv === null) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        const err = this._applySet(spv.ch - 1, { has_v: true, v_mv: Math.min(65535, mv) });
        if (!err) this._touchWatchdog();
        this._pushControlErrToScpi(err);
        return null;
      }
      if (seg.length >= 2 && tok(1, 'LIM', 'LIMIT')) {
        if (isQuery) {
          const ch = parseOptCh(arg);
          if (!ch) return null;
          return fmtMilli(this.effMaxMv(this.slots[ch - 1]));
        }
        const spv = splitValAndCh(arg);
        const mv = spv ? parseScaledMilli(spv.val, 'V') : null;
        if (!spv || mv === null || mv > 65535) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        const s = this.slots[spv.ch - 1];
        const curMv = this.effMaxMv(s);
        if (this.remoteLocked) {
          this._pushControlErrToScpi('REMOTE_LOCKED');
          return null;
        }
        if (mv === 0 || (curMv > 0 && mv > curMv)) {
          this._pushControlErrToScpi('READ_ONLY');
          return null;
        }
        s.soft_max_mv = mv;
        return null;
      }
    }

    // CURR
    if (tok(0, 'CURR', 'CURRENT')) {
      if (seg.length === 1 || (seg.length === 2 && tok(1, 'LEV', 'LEVEL'))) {
        if (isQuery) {
          const ch = parseOptCh(arg);
          if (!ch) return null;
          return fmtMilli(this.slots[ch - 1].set_ma);
        }
        const spv = splitValAndCh(arg);
        const ma = spv ? parseScaledMilli(spv.val, 'A') : null;
        if (!spv || ma === null) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        const err = this._applySet(spv.ch - 1, { has_i: true, i_ma: Math.min(65535, ma) });
        if (!err) this._touchWatchdog();
        this._pushControlErrToScpi(err);
        return null;
      }
      if (seg.length >= 2 && tok(1, 'LIM', 'LIMIT')) {
        if (isQuery) {
          const ch = parseOptCh(arg);
          if (!ch) return null;
          return fmtMilli(this.effMaxMa(this.slots[ch - 1]));
        }
        const spv = splitValAndCh(arg);
        const ma = spv ? parseScaledMilli(spv.val, 'A') : null;
        if (!spv || ma === null || ma > 65535) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        const s = this.slots[spv.ch - 1];
        const curMa = this.effMaxMa(s);
        if (this.remoteLocked) {
          this._pushControlErrToScpi('REMOTE_LOCKED');
          return null;
        }
        if (ma === 0 || (curMa > 0 && ma > curMa)) {
          this._pushControlErrToScpi('READ_ONLY');
          return null;
        }
        s.soft_max_ma = ma;
        return null;
      }
    }

    // APPL
    if (seg.length === 1 && tok(0, 'APPL', 'APPLY')) {
      if (isQuery) {
        const ch = parseOptCh(arg);
        if (!ch) return null;
        const s = this.slots[ch - 1];
        return `${fmtMilli(s.set_mv)},${fmtMilli(s.set_ma)}`;
      }
      const c1 = arg.indexOf(',');
      if (c1 === -1) {
        this.esr |= 0x20;
        this._pushScpiErr(-109, 'Missing parameter');
        return null;
      }
      const vStr = arg.slice(0, c1).trim();
      const rest = splitValAndCh(arg.slice(c1 + 1).trim());
      const mv = parseScaledMilli(vStr, 'V');
      const ma = rest ? parseScaledMilli(rest.val, 'A') : null;
      if (!rest || mv === null || ma === null) {
        this.esr |= 0x10;
        this._pushScpiErr(-222, 'Data out of range');
        return null;
      }
      const err = this._applySet(rest.ch - 1, {
        has_v: true,
        v_mv: Math.min(65535, mv),
        has_i: true,
        i_ma: Math.min(65535, ma),
      });
      if (!err) this._touchWatchdog();
      this._pushControlErrToScpi(err);
      return null;
    }

    // OUTP
    if (tok(0, 'OUTP', 'OUTPUT')) {
      if (!isQuery && seg.length >= 2 && (seg[1] === 'ALL' || (tok(1, 'STAT', 'STATE') && seg[2] === 'ALL'))) {
        const b = parseScpiBool(arg);
        if (b !== false) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        this._touchWatchdog();
        for (const s of this.slots) if (s.paired) this._forceSlotOff(s);
        this.hostEnabledMask = 0;
        return null;
      }
      if (!isQuery && seg.length >= 3 && tok(1, 'PROT', 'PROTECTION') && tok(2, 'CLE', 'CLEAR')) {
        const ch = parseOptCh(arg);
        if (!ch) return null;
        const s = this.slots[ch - 1];
        if (s.output_on) {
          this._pushControlErrToScpi('MODULE_ERR');
          return null;
        }
        this._touchWatchdog();
        s.trip = 'NONE';
        return null;
      }
      if (seg.length === 1 || (seg.length === 2 && tok(1, 'STAT', 'STATE'))) {
        if (isQuery) {
          const ch = parseOptCh(arg);
          if (!ch) return null;
          return this.slots[ch - 1].output_on ? '1' : '0';
        }
        const spv = splitValAndCh(arg);
        const on = spv ? parseScpiBool(spv.val) : null;
        if (!spv || on === null) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        const err = this._applySet(spv.ch - 1, { has_on: true, on });
        if (!err) this._touchWatchdog();
        this._pushControlErrToScpi(err);
        return null;
      }
    }

    // MEAS
    if (isQuery && tok(0, 'MEAS', 'MEASURE') && seg.length >= 2) {
      const ch = parseOptCh(arg);
      if (!ch) {
        this.esr |= 0x10;
        this._pushScpiErr(-222, 'Data out of range');
        return null;
      }
      const s = this.slots[ch - 1];
      if (tok(1, 'VOLT', 'VOLTAGE')) {
        if (seg.length === 3 && tok(2, 'INP', 'INPUT')) return fmtMilli(s.in_mv);
        return fmtMilli(s.out_mv);
      }
      if (tok(1, 'CURR', 'CURRENT')) return fmtMilli(s.out_ma);
      if (tok(1, 'POW', 'POWER')) return fmtMilli(this.outMw(s));
      if (tok(1, 'TEMP', 'TEMPERATURE')) return fmtDeci(s.temp_dc);
      if (seg[1] === 'ALL') {
        return `${fmtMilli(s.out_mv)},${fmtMilli(s.out_ma)},${fmtMilli(this.outMw(s))},${fmtMilli(s.in_mv)},${fmtDeci(s.temp_dc)}`;
      }
    }

    // SENS:ENER?
    if (isQuery && seg.length === 2 && tok(0, 'SENS', 'SENSE') && tok(1, 'ENER', 'ENERGY')) {
      const ch = parseOptCh(arg);
      if (!ch) return null;
      const s = this.slots[ch - 1];
      return `${fmtMilli(Math.floor(s.energy_mwh_x1000 / 1000))},${fmtMilli(Math.floor(s.charge_mah_x1000 / 1000))},${Math.floor(s.on_ms / 1000)}`;
    }

    // FUNC / RES / POW
    if (seg.length === 1 && (tok(0, 'FUNC', 'FUNCTION') || seg[0] === 'MODE')) {
      if (isQuery) {
        const ch = parseOptCh(arg);
        if (!ch) return null;
        return LOAD_MODE_TO_SCPI[this.slots[ch - 1].load_mode] || 'CURR';
      }
      const spv = splitValAndCh(arg);
      const lm = spv ? parseLoadMode(spv.val) : null;
      if (!spv || !lm) {
        this.esr |= 0x10;
        this._pushScpiErr(-222, 'Data out of range');
        return null;
      }
      const err = this._applySet(spv.ch - 1, { has_mode: true, mode: lm });
      if (!err) this._touchWatchdog();
      this._pushControlErrToScpi(err);
      return null;
    }

    if (seg.length === 1 && tok(0, 'RES', 'RESISTANCE')) {
      if (isQuery) {
        const ch = parseOptCh(arg);
        if (!ch) return null;
        return fmtMilli(this.slots[ch - 1].set_r_mohm);
      }
      const spv = splitValAndCh(arg);
      const mohm = spv ? parseScaledMilli(spv.val, 'R') : null;
      if (!spv || mohm === null) {
        this.esr |= 0x10;
        this._pushScpiErr(-222, 'Data out of range');
        return null;
      }
      const err = this._applySet(spv.ch - 1, { has_r: true, r_mohm: mohm });
      if (!err) this._touchWatchdog();
      this._pushControlErrToScpi(err);
      return null;
    }

    if (seg.length === 1 && tok(0, 'POW', 'POWER')) {
      if (isQuery) {
        const ch = parseOptCh(arg);
        if (!ch) return null;
        return fmtMilli(this.slots[ch - 1].set_p_mw);
      }
      const spv = splitValAndCh(arg);
      const mw = spv ? parseScaledMilli(spv.val, 'W') : null;
      if (!spv || mw === null) {
        this.esr |= 0x10;
        this._pushScpiErr(-222, 'Data out of range');
        return null;
      }
      const err = this._applySet(spv.ch - 1, { has_p: true, p_mw: mw });
      if (!err) this._touchWatchdog();
      this._pushControlErrToScpi(err);
      return null;
    }

    // STAT:JSON? / STAT:OPER:COND? / STAT:QUES:COND?
    if (isQuery && tok(0, 'STAT', 'STATUS')) {
      if (seg.length === 2 && seg[1] === 'JSON') {
        const chFilter = arg ? parseAtChannel(arg) : 0;
        if (arg && !chFilter) {
          this.esr |= 0x10;
          this._pushScpiErr(-222, 'Data out of range');
          return null;
        }
        return JSON.stringify({ ok: true, slots: this._buildStatusSlots(chFilter) });
      }
      if (seg.length === 3 && tok(1, 'OPER', 'OPERATION') && tok(2, 'COND', 'CONDITION')) {
        const s = this.slots[this.scpiCh - 1];
        let cond = 0;
        if (s.output_on) cond |= 1 << 0;
        if (s.mode === 'CV') cond |= 1 << 1;
        if (s.mode === 'CC') cond |= 1 << 2;
        if (s.confirm === 'CONFIRMED') cond |= 1 << 3;
        return String(cond);
      }
      if (seg.length === 3 && tok(1, 'QUES', 'QUESTIONABLE') && tok(2, 'COND', 'CONDITION')) {
        const s = this.slots[this.scpiCh - 1];
        let cond = 0;
        if (!(s.paired && s.online)) cond |= 1 << 0;
        if (s.locked) cond |= 1 << 1;
        if (s.err !== 0) cond |= 1 << 2;
        if (s.confirm === 'FAILED') cond |= 1 << 3;
        if (s.trip && s.trip !== 'NONE') cond |= 1 << 4;
        if (s.mismatch) cond |= 1 << 5;
        return String(cond);
      }
    }

    this.esr |= 0x20;
    this._pushScpiErr(-113, 'Undefined header');
    return null;
  }
}
