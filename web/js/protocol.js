// SPDX-License-Identifier: MIT
// OpenMDP Web Dashboard — Protocol constants, fixed-point cal_trim math,
// formatting helpers, and NDJSON/SCPI client matching src/proto/proto_engine.cpp.

export const OPENMDP_USB_VID = 0x1209;
export const OPENMDP_USB_PID = 0x0001;
export const OPENMDP_USB_PRODUCT = 'OpenMDP M01';
export const MAX_SLOTS = 6;
export const NUM_PRESETS = 4;
export const MAX_NAME_LEN = 8;
export const MAX_STREAM_HZ = 10;
export const MAX_CAL_TRIM_PPM = 500000;

export const VALID_LOAD_MODES = Object.freeze(['CC', 'CV', 'CR', 'CP']);

export const MODULE_RATINGS = Object.freeze({
  P905: Object.freeze({
    min_mv: 10,
    max_mv: 30000,
    min_ma: 0,
    max_ma: 5000,
    max_mw: 90000,
    min_r_mohm: 0,
    max_r_mohm: 0,
    min_p_mw: 0,
    max_p_mw: 0,
  }),
  P906: Object.freeze({
    min_mv: 10,
    max_mv: 30000,
    min_ma: 0,
    max_ma: 10000,
    max_mw: 300000,
    min_r_mohm: 0,
    max_r_mohm: 0,
    min_p_mw: 0,
    max_p_mw: 0,
  }),
  L1060: Object.freeze({
    min_mv: 100,
    max_mv: 60000,
    min_ma: 15,
    max_ma: 10000,
    max_mw: 100000,
    min_r_mohm: 10,
    max_r_mohm: 4000000,
    min_p_mw: 3,
    max_p_mw: 100000,
  }),
  '---': Object.freeze({
    min_mv: 0,
    max_mv: 0,
    min_ma: 0,
    max_ma: 0,
    max_mw: 0,
    min_r_mohm: 0,
    max_r_mohm: 0,
    min_p_mw: 0,
    max_p_mw: 0,
  }),
});

export function isPsuType(type) {
  return type === 'P905' || type === 'P906';
}

export function isLoadType(type) {
  return type === 'L1060';
}

export function getModuleRatings(type) {
  return MODULE_RATINGS[type] ?? MODULE_RATINGS['---'];
}

/**
 * Exact 64-bit integer software calibration trim matching radio::apply_trim_u16()
 * in src/radio/slot_state.hpp.
 */
export function applyTrimU16(raw, off, gainPpm) {
  const r = Math.max(0, Math.min(65535, Math.trunc(raw)));
  const o = Math.trunc(off);
  let g = Math.trunc(gainPpm);
  if (o === 0 && g === 0) {
    return r;
  }
  if (g > MAX_CAL_TRIM_PPM) g = MAX_CAL_TRIM_PPM;
  else if (g < -MAX_CAL_TRIM_PPM) g = -MAX_CAL_TRIM_PPM;

  const scale = 1000000n + BigInt(g);
  const val = (BigInt(r) * scale + 500000n) / 1000000n + BigInt(o);
  if (val <= 0n) return 0;
  if (val >= 65535n) return 65535;
  return Number(val);
}

/**
 * Exact 64-bit integer inverse calibration trim matching radio::inverse_trim_u16()
 * in src/radio/slot_state.hpp.
 */
export function inverseTrimU16(target, off, gainPpm) {
  const t = Math.max(0, Math.min(65535, Math.trunc(target)));
  const o = Math.trunc(off);
  let g = Math.trunc(gainPpm);
  if (o === 0 && g === 0) {
    return t;
  }
  if (g > MAX_CAL_TRIM_PPM) g = MAX_CAL_TRIM_PPM;
  else if (g < -MAX_CAL_TRIM_PPM) g = -MAX_CAL_TRIM_PPM;

  const shifted = BigInt(t) - BigInt(o);
  if (shifted <= 0n) return 0;
  const den = 1000000n + BigInt(g);
  const raw = (shifted * 1000000n + den / 2n) / den;
  if (raw <= 0n) return 0;
  if (raw >= 65535n) return 65535;
  return Number(raw);
}

/**
 * Sanitize up to 8 printable ASCII chars matching config::copy_sanitized_name().
 */
export function sanitizeName(str) {
  let out = '';
  for (const ch of String(str ?? '')) {
    const code = ch.charCodeAt(0);
    if (code >= 0x20 && code <= 0x7e && ch !== '"' && ch !== '\\') {
      out += ch;
      if (out.length >= MAX_NAME_LEN) break;
    }
  }
  return out;
}

export function toMilli(value, { allowZero = true } = {}) {
  const n = Number(value);
  if (!Number.isFinite(n) || n < 0 || (!allowZero && n === 0)) {
    return null;
  }
  return Math.round(n * 1000);
}

export function formatVolts(mv, decimals = 3) {
  return (Number(mv || 0) / 1000).toFixed(decimals);
}

export function formatAmps(ma, decimals = 3) {
  return (Number(ma || 0) / 1000).toFixed(decimals);
}

export function formatWatts(mw, decimals = 2) {
  const w = Number(mw || 0) / 1000;
  if (w >= 100) return w.toFixed(1);
  return w.toFixed(decimals);
}

export function formatOhms(mohm) {
  const r = Number(mohm || 0) / 1000;
  if (r >= 1000) return `${(r / 1000).toFixed(2)} kΩ`;
  if (r >= 100) return `${r.toFixed(1)} Ω`;
  return `${r.toFixed(2)} Ω`;
}

export function formatTemp(tempDc) {
  return `${(Number(tempDc || 0) / 10).toFixed(1)}°C`;
}

export function formatEnergyWh(mwh) {
  const v = Number(mwh || 0);
  if (v >= 1000) return `${(v / 1000).toFixed(3)} Wh`;
  return `${v} mWh`;
}

export function formatChargeAh(mah) {
  const v = Number(mah || 0);
  if (v >= 1000) return `${(v / 1000).toFixed(3)} Ah`;
  return `${v} mAh`;
}

export class OpenMdpCommandError extends Error {
  constructor(code, cmd = '', response = null) {
    super(cmd ? `OpenMDP '${cmd}' failed: ${code}` : `OpenMDP error: ${code}`);
    this.name = 'OpenMdpCommandError';
    this.code = code;
    this.cmd = cmd;
    this.response = response;
  }
}

export class OpenMdpTimeoutError extends Error {
  constructor(message) {
    super(message);
    this.name = 'OpenMdpTimeoutError';
  }
}

/**
 * Line-oriented NDJSON + SCPI client matching host/src/openmdp_host/transport.py.
 * Works identically over WebSerialTransport (real M01 hardware) or DemoTransport.
 */
export class OpenMdpClient {
  constructor({ timeoutMs = 3000 } = {}) {
    this.timeoutMs = timeoutMs;
    this.transport = null;
    this._nextId = Math.floor(Math.random() * 100000) + 1;
    this._pendingJson = new Map(); // id -> { resolve, reject, timer, cmd }
    this._pendingScpi = []; // FIFO of { resolve, reject, timer, cmd }
    this._listeners = {
      event: new Set(),
      rx: new Set(),
      tx: new Set(),
      disconnect: new Set(),
    };
    this._wdtTimeoutMs = 0;
  }

  get connected() {
    return Boolean(this.transport && this.transport.connected);
  }

  get watchdogTimeoutMs() {
    return this._wdtTimeoutMs;
  }

  on(type, fn) {
    const set = this._listeners[type];
    if (set) set.add(fn);
    return () => set?.delete(fn);
  }

  _emit(type, payload) {
    const set = this._listeners[type];
    if (!set) return;
    for (const fn of set) {
      try {
        fn(payload);
      } catch {
        // Isolate subscriber errors so protocol loop stays healthy.
      }
    }
  }

  async attach(transport) {
    await this.detach();
    this.transport = transport;
    this.transport.onLine = (line) => this._handleIncomingLine(line);
    this.transport.onDisconnect = (reason) => this._handleTransportDisconnect(reason);
    await this.transport.connect();
  }

  async detach({ disarmWatchdog = true } = {}) {
    if (disarmWatchdog && this._wdtTimeoutMs > 0 && this.connected) {
      try {
        await this.setWatchdog(0);
      } catch {
        // Ignore errors while disconnecting.
      }
    }
    this._wdtTimeoutMs = 0;

    const prev = this.transport;
    this.transport = null;
    this._rejectAllPending(new Error('Disconnected'));
    if (prev) {
      prev.onLine = null;
      prev.onDisconnect = null;
      try {
        await prev.disconnect();
      } catch {
        // Best-effort close.
      }
    }
  }

  _handleTransportDisconnect(reason) {
    this._wdtTimeoutMs = 0;
    this._rejectAllPending(new Error(reason || 'Transport disconnected'));
    this.transport = null;
    this._emit('disconnect', reason || 'Disconnected');
  }

  _rejectAllPending(err) {
    for (const entry of this._pendingJson.values()) {
      clearTimeout(entry.timer);
      entry.reject(err);
    }
    this._pendingJson.clear();
    while (this._pendingScpi.length > 0) {
      const entry = this._pendingScpi.shift();
      clearTimeout(entry.timer);
      entry.reject(err);
    }
  }

  _handleIncomingLine(rawLine) {
    const line = String(rawLine ?? '').trim();
    if (!line) return;

    let parsed = null;
    if (line.startsWith('{')) {
      try {
        parsed = JSON.parse(line);
      } catch {
        parsed = null;
      }
    }

    const isEvent = Boolean(parsed && typeof parsed === 'object' && 'event' in parsed);
    this._emit('rx', { line, parsed, isEvent, ts: Date.now() });

    if (isEvent) {
      this._emit('event', parsed);
      return;
    }

    if (parsed && typeof parsed === 'object' && !Array.isArray(parsed)) {
      if ('id' in parsed) {
        if (this._pendingJson.has(parsed.id)) {
          const entry = this._pendingJson.get(parsed.id);
          this._pendingJson.delete(parsed.id);
          clearTimeout(entry.timer);
          if (parsed.ok === true) {
            entry.resolve(parsed);
          } else {
            entry.reject(new OpenMdpCommandError(String(parsed.err || 'ERR'), entry.cmd, parsed));
          }
        }
        // Never deliver a late or unrelated id-bearing NDJSON reply to a pending SCPI query.
        return;
      }
      if (parsed.ok === false && this._pendingJson.size > 0) {
        const firstKey = this._pendingJson.keys().next().value;
        const entry = this._pendingJson.get(firstKey);
        this._pendingJson.delete(firstKey);
        clearTimeout(entry.timer);
        entry.reject(new OpenMdpCommandError(String(parsed.err || 'ERR'), entry.cmd, parsed));
        return;
      }
      if ('ok' in parsed) {
        // Only STAT:JSON? expects an id-less JSON object reply on the SCPI queue.
        if (
          this._pendingScpi.length > 0 &&
          /^:?STAT(?:US)?:JSON\?/i.test(this._pendingScpi[0].cmd)
        ) {
          const entry = this._pendingScpi.shift();
          clearTimeout(entry.timer);
          entry.resolve(line);
        }
        return;
      }
    }

    if (this._pendingScpi.length > 0) {
      const entry = this._pendingScpi.shift();
      clearTimeout(entry.timer);
      entry.resolve(line);
    }
  }

  async request(cmd, params = {}, { timeoutMs = this.timeoutMs } = {}) {
    if (!this.connected) {
      throw new Error('Not connected to OpenMDP');
    }
    const id = this._nextId++;
    const payload = { id, cmd };
    for (const [k, v] of Object.entries(params)) {
      if (v !== undefined && v !== null) {
        payload[k] = v;
      }
    }
    const encoded = JSON.stringify(payload);

    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this._pendingJson.delete(id);
        reject(new OpenMdpTimeoutError(`Timeout waiting for NDJSON '${cmd}' (id=${id})`));
      }, timeoutMs);

      this._pendingJson.set(id, { resolve, reject, timer, cmd });
      this._emit('tx', { line: encoded, kind: 'ndjson', ts: Date.now() });

      Promise.resolve(this.transport.writeLine(encoded)).catch((err) => {
        if (this._pendingJson.has(id)) {
          this._pendingJson.delete(id);
          clearTimeout(timer);
          reject(err);
        }
      });
    });
  }

  async sendRaw(line, { expectReply = null, timeoutMs = this.timeoutMs } = {}) {
    if (!this.connected) {
      throw new Error('Not connected to OpenMDP');
    }
    const cleaned = String(line ?? '').trim();
    if (!cleaned) {
      throw new Error('Command must not be empty');
    }

    if (cleaned.startsWith('{')) {
      let obj;
      try {
        obj = JSON.parse(cleaned);
      } catch {
        // Allow sending intentionally malformed JSON in raw console to inspect error handling.
        this._emit('tx', { line: cleaned, kind: 'raw', ts: Date.now() });
        await this.transport.writeLine(cleaned);
        return null;
      }
      if (obj && typeof obj === 'object' && !Array.isArray(obj) && typeof obj.cmd === 'string') {
        const { cmd, id: _ignored, ...rest } = obj;
        return this.request(cmd, rest, { timeoutMs });
      }
      this._emit('tx', { line: cleaned, kind: 'raw', ts: Date.now() });
      await this.transport.writeLine(cleaned);
      return null;
    }

    const willReply =
      expectReply !== null
        ? Boolean(expectReply)
        : cleaned
            .split(';')
            .map((p) => p.trim())
            .filter(Boolean)
            .some((part) => part.split(/\s+/)[0].includes('?'));

    if (!willReply) {
      this._emit('tx', { line: cleaned, kind: 'scpi', ts: Date.now() });
      await this.transport.writeLine(cleaned);
      return null;
    }

    return new Promise((resolve, reject) => {
      const entry = { resolve, reject, timer: null, cmd: cleaned };
      entry.timer = setTimeout(() => {
        const idx = this._pendingScpi.indexOf(entry);
        if (idx >= 0) this._pendingScpi.splice(idx, 1);
        reject(new OpenMdpTimeoutError(`Timeout waiting for SCPI '${cleaned}'`));
      }, timeoutMs);
      this._pendingScpi.push(entry);
      this._emit('tx', { line: cleaned, kind: 'scpi', ts: Date.now() });

      Promise.resolve(this.transport.writeLine(cleaned)).catch((err) => {
        const idx = this._pendingScpi.indexOf(entry);
        if (idx >= 0) {
          this._pendingScpi.splice(idx, 1);
          clearTimeout(entry.timer);
          reject(err);
        }
      });
    });
  }

  // --- Typed NDJSON API matching ProtoEngine ---

  info() {
    return this.request('info');
  }

  status(ch = null) {
    return this.request('status', ch !== null ? { ch } : {});
  }

  setChannel(ch, fields) {
    return this.request('set', { ch, ...fields });
  }

  allOff() {
    return this.request('all_off');
  }

  setLimits(ch, { max_mv, max_ma, max_mw }) {
    return this.request('limits', { ch, max_mv, max_ma, max_mw });
  }

  setCalTrim(ch, { v_off_mv, v_gain_ppm, i_off_ma, i_gain_ppm }) {
    return this.request('cal_trim', { ch, v_off_mv, v_gain_ppm, i_off_ma, i_gain_ppm });
  }

  setWatchdog(timeout_ms) {
    return this.request('watchdog', { timeout_ms });
  }

  ping() {
    return this.request('ping');
  }

  wdogPing() {
    return this.ping();
  }

  setStream(hz) {
    return this.request('stream', { hz });
  }

  rename(ch, name) {
    return this.request('rename', { ch, name: sanitizeName(name) });
  }

  listPresets() {
    return this.request('presets');
  }

  savePreset(slot, name = null) {
    return this.request('preset_save', name !== null ? { slot, name: sanitizeName(name) } : { slot });
  }

  loadPreset(slot) {
    return this.request('preset_load', { slot });
  }

  group(params = {}) {
    return this.request('group', params);
  }

  groupSet(params) {
    return this.request('group_set', params);
  }

  saveConfig() {
    return this.request('save');
  }

  factoryResetConfig() {
    return this.request('factory_reset_config');
  }

  // --- Explicit Host Watchdog Control (no automatic background keepalive timer) ---

  async configureWatchdog(timeoutMs) {
    const ms = Math.max(0, Math.trunc(timeoutMs));
    const resp = await this.setWatchdog(ms);
    this._wdtTimeoutMs = ms;
    return resp;
  }
}
