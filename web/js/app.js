// SPDX-License-Identifier: MIT
// OpenMDP WebSerial Dashboard & Interactive Demo UI Controller

import {
  MAX_SLOTS,
  NUM_PRESETS,
  OPENMDP_USB_PID,
  OPENMDP_USB_VID,
  OpenMdpClient,
  applyTrimU16,
  formatAmps,
  formatChargeAh,
  formatEnergyWh,
  formatOhms,
  formatTemp,
  formatVolts,
  formatWatts,
  getModuleRatings,
  isLoadType,
  isPsuType,
  sanitizeName,
  toMilli,
} from './protocol.js';
import { MockOpenMdpEngine } from './mock_engine.js';
import { DemoTransport, WebSerialTransport, isWebSerialSupported } from './transports.js';
import { SparklineBuffer, drawSparkline } from './sparkline.js';

const CHANNEL_ACCENTS = ['#f59e0b', '#06b6d4', '#10b981', '#f43f5e', '#a855f7', '#84cc16'];
const MAX_CONSOLE_ENTRIES = 250;

class OpenMdpDashboard {
  constructor() {
    this.client = new OpenMdpClient({ timeoutMs: 3000 });
    this.mode = 'disconnected'; // 'disconnected' | 'demo' | 'usb'
    this.demoEngine = null;
    this.deviceInfo = null;
    this.slots = new Map(); // ch (1..6) -> latest status slot object
    this.sparklines = new Map(); // ch -> SparklineBuffer
    this.cardRefs = new Map(); // ch -> DOM refs
    this.stagedEdits = new Map(); // ch -> { v, i, r, p, mode, dirty: Set<string> }
    this.pendingOutputTarget = new Map(); // ch -> boolean (last requested ON/OFF while PENDING)
    this.calTrimCache = new Map(); // ch -> { v_off_mv, v_gain_ppm, i_off_ma, i_gain_ppm }
    this.presets = [];
    this.groupState = { mask: 0, common_on: true, track_v: false };

    this.graphsPaused = false;
    this.pollTimer = null;
    this.frameTimestamps = [];
    this.consoleEntries = [];
    this.cmdHistory = [];
    this.cmdHistoryIdx = -1;

    this._bindDom();
    this._bindClientEvents();
    this._bindUiHandlers();
    this._renderBannerIfNeeded();
    this._applyUrlTab();
  }

  _bindDom() {
    this.el = {
      deviceMeta: document.getElementById('device-meta'),
      connPill: document.getElementById('conn-pill'),
      rfPill: document.getElementById('rf-pill'),
      streamSelect: document.getElementById('stream-select'),
      watchdogSelect: document.getElementById('watchdog-select'),
      btnWdtPing: document.getElementById('btn-wdt-ping'),
      btnDemoToggle: document.getElementById('btn-demo-toggle'),
      btnUsbConnect: document.getElementById('btn-usb-connect'),
      btnAllOff: document.getElementById('btn-all-off'),
      serialBanner: document.getElementById('serial-banner'),

      sumActive: document.getElementById('sum-active'),
      sumPsuPower: document.getElementById('sum-psu-power'),
      sumLoadPower: document.getElementById('sum-load-power'),
      sumRate: document.getElementById('sum-rate'),
      btnRefresh: document.getElementById('btn-refresh'),
      btnPauseGraphs: document.getElementById('btn-pause-graphs'),

      channelGrid: document.getElementById('channel-grid'),

      tabBtns: Array.from(document.querySelectorAll('.tab-btn')),
      tabPanes: Array.from(document.querySelectorAll('.tab-pane')),

      presetsGrid: document.getElementById('presets-grid'),
      btnPresetsRefresh: document.getElementById('btn-presets-refresh'),
      btnFlashSave: document.getElementById('btn-flash-save'),

      groupMaskChips: document.getElementById('group-mask-chips'),
      groupCommonOn: document.getElementById('group-common-on'),
      groupTrackV: document.getElementById('group-track-v'),
      groupMaskReadout: document.getElementById('group-mask-readout'),
      btnGroupRefresh: document.getElementById('btn-group-refresh'),
      btnGroupSave: document.getElementById('btn-group-save'),
      groupSetV: document.getElementById('group-set-v'),
      btnGroupApplyV: document.getElementById('btn-group-apply-v'),
      btnGroupOn: document.getElementById('btn-group-on'),
      btnGroupOff: document.getElementById('btn-group-off'),

      limitsChSelect: document.getElementById('limits-ch-select'),
      limitsHardInfo: document.getElementById('limits-hard-info'),
      limMaxV: document.getElementById('lim-max-v'),
      limMaxI: document.getElementById('lim-max-i'),
      limMaxW: document.getElementById('lim-max-w'),
      btnLimitsApply: document.getElementById('btn-limits-apply'),
      btnLimitsReset: document.getElementById('btn-limits-reset'),

      calTrimmedBadge: document.getElementById('cal-trimmed-badge'),
      calVOff: document.getElementById('cal-v-off'),
      calVGain: document.getElementById('cal-v-gain'),
      calIOff: document.getElementById('cal-i-off'),
      calIGain: document.getElementById('cal-i-gain'),
      calPreview: document.getElementById('cal-preview'),
      btnCalApply: document.getElementById('btn-cal-apply'),
      btnCalZero: document.getElementById('btn-cal-zero'),
      btnCalFlashSave: document.getElementById('btn-cal-flash-save'),

      consoleLog: document.getElementById('console-log'),
      consoleForm: document.getElementById('console-form'),
      consoleInput: document.getElementById('console-input'),
      consoleHideEvents: document.getElementById('console-hide-events'),
      btnConsoleClear: document.getElementById('btn-console-clear'),
      quickCmdBtns: Array.from(document.querySelectorAll('.chip-cmd')),

      toastStack: document.getElementById('toast-stack'),
    };
  }

  _bindClientEvents() {
    this.client.on('event', (msg) => {
      if (msg.event === 'status' && Array.isArray(msg.slots)) {
        this._ingestStatusSlots(msg.slots);
      }
    });

    this.client.on('tx', ({ line, ts }) => {
      this._appendConsole('TX', line, ts, false);
    });

    this.client.on('rx', ({ line, isEvent, ts }) => {
      this._appendConsole(isEvent ? 'EVT' : 'RX', line, ts, isEvent);
    });

    this.client.on('disconnect', (reason) => {
      this._stopPollFallback();
      this.mode = 'disconnected';
      this._updateConnectionChrome();
      this._toast(`Disconnected: ${reason}`, 'warn');
    });
  }

  _bindUiHandlers() {
    this.el.btnDemoToggle.addEventListener('click', () => {
      if (this.mode === 'demo') {
        this.disconnect();
      } else {
        this.connectDemo();
      }
    });

    this.el.btnUsbConnect.addEventListener('click', () => {
      if (this.mode === 'usb') {
        this.disconnect();
      } else {
        this.connectUsb();
      }
    });

    this.el.btnAllOff.addEventListener('click', () => this.triggerAllOff());

    // Global emergency ALL OFF shortcut (Ctrl+Shift+O)
    window.addEventListener('keydown', (e) => {
      if (e.ctrlKey && e.shiftKey && e.key.toLowerCase() === 'o') {
        e.preventDefault();
        this.triggerAllOff();
      }
    });

    this.el.streamSelect.addEventListener('change', () => this._applyStreamSetting());
    this.el.watchdogSelect.addEventListener('change', () => this._applyWatchdogSetting());
    if (this.el.btnWdtPing) {
      this.el.btnWdtPing.addEventListener('click', () => this.pingWatchdog());
    }
    this.el.btnRefresh.addEventListener('click', () => this.pollStatusOnce());

    this.el.btnPauseGraphs.addEventListener('click', () => {
      this.graphsPaused = !this.graphsPaused;
      this.el.btnPauseGraphs.textContent = this.graphsPaused ? 'Resume Graphs' : 'Pause Graphs';
      this.el.btnPauseGraphs.classList.toggle('btn-primary', this.graphsPaused);
    });

    // Tabs
    for (const btn of this.el.tabBtns) {
      btn.addEventListener('click', () => this._selectTab(btn.dataset.tab));
    }

    // Presets
    this.el.btnPresetsRefresh.addEventListener('click', () => this.refreshPresets());
    this.el.btnFlashSave.addEventListener('click', () => this.saveFlashConfig());

    // Groups
    this.el.btnGroupRefresh.addEventListener('click', () => this.refreshGroup());
    this.el.btnGroupSave.addEventListener('click', () => this.saveGroupConfig());
    this.el.btnGroupApplyV.addEventListener('click', () => this.applyGroupVoltage());
    this.el.btnGroupOn.addEventListener('click', () => this.setGroupOutput(true));
    this.el.btnGroupOff.addEventListener('click', () => this.setGroupOutput(false));

    // Limits & Cal Trim
    this.el.limitsChSelect.addEventListener('change', () => this._syncLimitsAndCalForm());
    this.el.btnLimitsApply.addEventListener('click', () => this.applySoftLimits());
    if (this.el.btnLimitsReset) {
      this.el.btnLimitsReset.addEventListener('click', () => {
        this._toast('Raising or clearing soft limits is only allowed from the M01 front panel.', 'warn');
      });
    }
    for (const inp of [this.el.calVOff, this.el.calVGain, this.el.calIOff, this.el.calIGain]) {
      inp.addEventListener('input', () => this._updateCalPreview());
    }
    this.el.btnCalApply.addEventListener('click', () => this.applyCalTrim(false));
    this.el.btnCalZero.addEventListener('click', () => this.applyCalTrim(true));
    this.el.btnCalFlashSave.addEventListener('click', () => this.saveFlashConfig());

    // Console
    this.el.consoleHideEvents.addEventListener('change', () => this._renderConsole());
    this.el.btnConsoleClear.addEventListener('click', () => {
      this.consoleEntries = [];
      this._renderConsole();
    });
    for (const chip of this.el.quickCmdBtns) {
      chip.addEventListener('click', () => {
        const cmd = chip.dataset.cmd;
        if (cmd) this._executeConsoleCommand(cmd);
      });
    }
    this.el.consoleForm.addEventListener('submit', (e) => {
      e.preventDefault();
      const cmd = this.el.consoleInput.value.trim();
      if (!cmd) return;
      this.el.consoleInput.value = '';
      this._executeConsoleCommand(cmd);
    });
    this.el.consoleInput.addEventListener('keydown', (e) => {
      if (e.key === 'ArrowUp' && this.cmdHistory.length > 0) {
        e.preventDefault();
        this.cmdHistoryIdx = Math.min(this.cmdHistory.length - 1, this.cmdHistoryIdx + 1);
        this.el.consoleInput.value = this.cmdHistory[this.cmdHistory.length - 1 - this.cmdHistoryIdx];
      } else if (e.key === 'ArrowDown') {
        e.preventDefault();
        if (this.cmdHistoryIdx > 0) {
          this.cmdHistoryIdx -= 1;
          this.el.consoleInput.value = this.cmdHistory[this.cmdHistory.length - 1 - this.cmdHistoryIdx];
        } else {
          this.cmdHistoryIdx = -1;
          this.el.consoleInput.value = '';
        }
      }
    });

    // Resize sparklines cleanly
    window.addEventListener('resize', () => this._redrawAllSparklines());
  }

  _renderBannerIfNeeded() {
    if (!isWebSerialSupported()) {
      this.el.serialBanner.textContent =
        'WebSerial API is unavailable in this browser (use Chromium, Chrome, Edge, or Opera over HTTPS/localhost for USB M01 hardware). Interactive 4-channel Demo Mode is ready below.';
      this.el.serialBanner.classList.remove('hidden');
    }
  }

  _applyUrlTab() {
    const params = new URLSearchParams(window.location.search);
    const tab = params.get('tab');
    if (tab && ['presets', 'groups', 'limits', 'console'].includes(tab)) {
      this._selectTab(tab);
    }
  }

  _selectTab(tabName) {
    for (const btn of this.el.tabBtns) {
      const active = btn.dataset.tab === tabName;
      btn.classList.toggle('active', active);
      btn.setAttribute('aria-selected', String(active));
    }
    for (const pane of this.el.tabPanes) {
      pane.classList.toggle('active', pane.id === `tab-${tabName}`);
    }
  }

  async connectDemo() {
    try {
      await this.disconnect({ silent: true });
      const engine = new MockOpenMdpEngine();
      this.demoEngine = engine;
      this.sparklines.clear();
      this.stagedEdits.clear();
      this.calTrimCache.clear();
      this.frameTimestamps = [];

      // Pre-seed 120 realistic rolling telemetry ticks so sparklines fill edge-to-edge on launch.
      for (let k = 0; k < 120; k++) {
        engine.tick(200);
        for (const s of engine.slots) {
          if (!s.paired) continue;
          let buf = this.sparklines.get(s.ch);
          if (!buf) {
            buf = new SparklineBuffer();
            this.sparklines.set(s.ch, buf);
          }
          buf.push(s.out_mv, s.out_ma);
        }
      }

      const transport = new DemoTransport({ engine, tickIntervalMs: 100 });
      await this.client.attach(transport);
      this.mode = 'demo';
      await this._bootstrapSession();
      this._toast('Demo Mode active — simulated 4-channel bench (P905, P905, P906, L1060)', 'ok');
    } catch (err) {
      this._toast(`Failed to start Demo Mode: ${err.message}`, 'err');
    }
  }

  async connectUsb() {
    if (!isWebSerialSupported()) {
      this._toast('WebSerial requires Chromium/Chrome/Edge over HTTPS or localhost.', 'warn');
      return;
    }
    try {
      await this.disconnect({ silent: true });
      this.demoEngine = null;
      this.sparklines.clear();
      this.stagedEdits.clear();
      this.calTrimCache.clear();
      this.frameTimestamps = [];

      const transport = new WebSerialTransport({ baudRate: 115200, filterOpenMdp: true });
      await this.client.attach(transport);
      this.mode = 'usb';
      await this._bootstrapSession();
      this._toast(`Connected to OpenMDP M01 (${transport.label})`, 'ok');
    } catch (err) {
      if (err && err.name === 'NotFoundError') {
        // User canceled WebSerial device picker
        return;
      }
      this.mode = 'disconnected';
      this._updateConnectionChrome();
      this._toast(`USB connection failed: ${err.message}`, 'err');
    }
  }

  async disconnect({ silent = false } = {}) {
    this._stopPollFallback();
    if (this.client.connected) {
      try {
        await this.client.setStream(0);
      } catch {
        // Best-effort stop stream before close.
      }
      // Keep firmware watchdog armed on disconnect if any channel is still ON.
      const anyOn = [...this.slots.values()].some((s) => Boolean(s.on));
      await this.client.detach({ disarmWatchdog: !anyOn });
    }
    this.mode = 'disconnected';
    this.demoEngine = null;
    this.pendingOutputTarget.clear();
    this.el.watchdogSelect.value = '0';
    this._updateConnectionChrome();
    if (!silent) {
      this._toast('Disconnected', 'warn');
    }
  }

  async _bootstrapSession() {
    this._updateConnectionChrome();
    const info = await this.client.info();
    this.deviceInfo = info;
    this._updateConnectionChrome();

    const st = await this.client.status();
    if (Array.isArray(st.slots)) {
      this._ingestStatusSlots(st.slots, { pushSparkline: false });
    }

    await Promise.allSettled([this.refreshPresets(), this.refreshGroup()]);
    await this._applyStreamSetting();
  }

  _updateConnectionChrome() {
    const connected = this.client.connected;
    this.el.btnDemoToggle.classList.toggle('active', this.mode === 'demo');
    this.el.btnDemoToggle.textContent = this.mode === 'demo' ? 'Exit Demo' : 'Demo Mode';
    this.el.btnUsbConnect.textContent = this.mode === 'usb' ? 'Disconnect USB' : 'Connect USB';
    this.el.btnUsbConnect.classList.toggle('btn-danger', this.mode === 'usb');
    this.el.btnUsbConnect.classList.toggle('btn-primary', this.mode !== 'usb');
    if (this.el.btnWdtPing) {
      this.el.btnWdtPing.disabled = !connected || this.client.watchdogTimeoutMs <= 0;
    }

    this.el.connPill.className = 'pill';
    if (this.mode === 'demo') {
      this.el.connPill.textContent = 'DEMO BENCH';
      this.el.connPill.classList.add('pill-demo');
    } else if (this.mode === 'usb') {
      const vidHex = OPENMDP_USB_VID.toString(16).padStart(4, '0');
      const pidHex = OPENMDP_USB_PID.toString(16).padStart(4, '0');
      this.el.connPill.textContent = `USB ${vidHex}:${pidHex}`;
      this.el.connPill.classList.add('pill-usb');
    } else {
      this.el.connPill.textContent = 'OFFLINE';
    }

    this.el.rfPill.className = 'pill';
    if (connected && this.deviceInfo) {
      this.el.deviceMeta.textContent = `FW v${this.deviceInfo.fw} • UID ${this.deviceInfo.uid}`;
      if (this.deviceInfo.rf_ok) {
        this.el.rfPill.textContent = 'RF OK';
        this.el.rfPill.classList.add('pill-rf-ok');
      } else {
        this.el.rfPill.textContent = 'RF FAULT';
        this.el.rfPill.classList.add('pill-err');
      }
    } else {
      this.el.deviceMeta.textContent = 'Not connected';
      this.el.rfPill.textContent = 'RF —';
    }
  }

  async _applyStreamSetting() {
    this._stopPollFallback();
    if (!this.client.connected) return;
    const hz = Number(this.el.streamSelect.value) || 0;
    try {
      await this.client.setStream(hz);
      if (hz === 0) {
        this.pollTimer = setInterval(() => {
          if (this.client.connected) this.pollStatusOnce();
        }, 1000);
      }
    } catch (err) {
      this._toast(`Stream setting failed: ${err.message}`, 'err');
    }
  }

  _stopPollFallback() {
    if (this.pollTimer !== null) {
      clearInterval(this.pollTimer);
      this.pollTimer = null;
    }
  }

  async _applyWatchdogSetting() {
    if (!this.client.connected) return;
    const ms = Number(this.el.watchdogSelect.value) || 0;
    try {
      await this.client.configureWatchdog(ms);
      if (this.el.btnWdtPing) {
        this.el.btnWdtPing.disabled = !this.client.connected || ms <= 0;
      }
      this._toast(
        ms > 0
          ? `Host watchdog armed (${ms / 1000}s — explicit actions / WDT Ping only)`
          : 'Host watchdog disarmed',
        'ok'
      );
    } catch (err) {
      this._toast(`Watchdog failed: ${err.message}`, 'err');
    }
  }

  async pingWatchdog() {
    if (!this.client.connected) return;
    try {
      await this.client.wdogPing();
      this._toast('Host watchdog fed (explicit ping)', 'ok');
    } catch (err) {
      this._toast(`Watchdog ping failed: ${err.message}`, 'err');
    }
  }

  async pollStatusOnce() {
    if (!this.client.connected) return;
    try {
      const resp = await this.client.status();
      if (Array.isArray(resp.slots)) {
        this._ingestStatusSlots(resp.slots);
      }
    } catch (err) {
      this._toast(`Status poll failed: ${err.message}`, 'err');
    }
  }

  async triggerAllOff() {
    if (!this.client.connected) return;
    try {
      await this.client.allOff();
      this._toast('ALL OFF sent — every paired channel disabled', 'warn');
      await this.pollStatusOnce();
    } catch (err) {
      this._toast(`ALL OFF failed: ${err.message}`, 'err');
    }
  }

  _ingestStatusSlots(slotList, { pushSparkline = true } = {}) {
    const now = performance.now();
    this.frameTimestamps.push(now);
    while (this.frameTimestamps.length > 0 && now - this.frameTimestamps[0] > 3000) {
      this.frameTimestamps.shift();
    }

    const incomingChs = new Set();
    for (const s of slotList) {
      incomingChs.add(s.ch);
      this.slots.set(s.ch, s);

      let buf = this.sparklines.get(s.ch);
      if (!buf) {
        buf = new SparklineBuffer();
        this.sparklines.set(s.ch, buf);
      }
      if (pushSparkline && !this.graphsPaused) {
        buf.push(s.v_mv, s.i_ma);
      }
    }

    this._syncChannelCards(slotList);
    this._updateSummaryStrip();
    this._syncLimitsChannelDropdown();
    this._renderGroupMaskChips();
  }

  _updateSummaryStrip() {
    let total = 0;
    let active = 0;
    let psuMw = 0;
    let loadMw = 0;
    for (const s of this.slots.values()) {
      total += 1;
      if (s.on) active += 1;
      if (isPsuType(s.type)) psuMw += s.p_mw || 0;
      else if (isLoadType(s.type)) loadMw += s.p_mw || 0;
    }
    this.el.sumActive.textContent = `${active} / ${total}`;
    this.el.sumPsuPower.textContent = `${formatWatts(psuMw)} W`;
    this.el.sumLoadPower.textContent = `${formatWatts(loadMw)} W`;

    if (this.frameTimestamps.length >= 2) {
      const spanS = (this.frameTimestamps[this.frameTimestamps.length - 1] - this.frameTimestamps[0]) / 1000;
      const hz = spanS > 0.1 ? (this.frameTimestamps.length - 1) / spanS : Number(this.el.streamSelect.value || 1);
      this.el.sumRate.textContent = `${hz.toFixed(1)} Hz`;
    } else if (this.client.connected) {
      const targetHz = Number(this.el.streamSelect.value) || 1;
      this.el.sumRate.textContent = `${targetHz.toFixed(1)} Hz`;
    } else {
      this.el.sumRate.textContent = '—';
    }
  }

  _syncChannelCards(slotList) {
    const sorted = [...slotList].sort((a, b) => a.ch - b.ch);
    const currentKeys = [...this.cardRefs.keys()].sort((a, b) => a - b);
    const nextKeys = sorted.map((s) => s.ch);

    // Rebuild grid only if the set of paired channels or module types changed.
    const needsRebuild =
      currentKeys.length !== nextKeys.length ||
      currentKeys.some((ch, idx) => ch !== nextKeys[idx] || this.cardRefs.get(ch)?.type !== sorted[idx].type);

    if (needsRebuild) {
      this.el.channelGrid.innerHTML = '';
      this.cardRefs.clear();
      for (const s of sorted) {
        const ref = this._createChannelCard(s);
        this.cardRefs.set(s.ch, ref);
        this.el.channelGrid.appendChild(ref.root);
      }
    }

    for (const s of sorted) {
      this._updateChannelCard(s);
    }
  }

  _createChannelCard(s) {
    const accent = CHANNEL_ACCENTS[(s.ch - 1) % CHANNEL_ACCENTS.length];
    const isLoad = isLoadType(s.type);

    const card = document.createElement('article');
    card.className = 'ch-card';
    card.dataset.ch = String(s.ch);
    card.style.setProperty('--ch-accent', accent);

    card.innerHTML = `
      <div class="ch-head">
        <div class="ch-identity">
          <span class="ch-num">CH${s.ch}</span>
          <span class="ch-type">${s.type}</span>
          <button type="button" class="ch-name-btn" title="Click to rename channel (max 8 chars)"></button>
        </div>
        <div class="ch-badges">
          <span class="badge badge-off" data-role="mode-badge">OFF</span>
          <span class="badge badge-trim hidden" data-role="trim-badge">TRIM</span>
          <span class="badge badge-err hidden" data-role="err-badge">ERR</span>
          <span class="badge badge-confirm" data-role="confirm-badge">IDLE</span>
        </div>
      </div>

      <div class="ch-readouts">
        <div class="readout-box">
          <span class="readout-label">VOLTAGE</span>
          <div class="readout-value readout-v"><span data-role="val-v">0.000</span><span class="unit">V</span></div>
          <div class="readout-sub" data-role="sub-v">SET 0.000 V</div>
        </div>
        <div class="readout-box">
          <span class="readout-label">CURRENT</span>
          <div class="readout-value readout-i"><span data-role="val-i">0.000</span><span class="unit">A</span></div>
          <div class="readout-sub" data-role="sub-i">SET 0.000 A</div>
        </div>
        <div class="readout-box">
          <span class="readout-label">POWER</span>
          <div class="readout-value readout-p"><span data-role="val-p">0.00</span><span class="unit">W</span></div>
          <div class="readout-sub" data-role="sub-p">LIM 0 W</div>
        </div>
      </div>

      <div class="ch-meta-strip">
        <span>VIN <strong data-role="meta-in">0.00 V</strong></span>
        <span>TEMP <strong data-role="meta-temp">0.0°C</strong></span>
        <span>RF ACK <strong data-role="meta-ack">0%</strong></span>
        <span>ENERGY <strong data-role="meta-energy">0 mWh • 0 mAh</strong></span>
      </div>

      <div class="sparkline-wrap">
        <canvas class="sparkline-canvas" data-role="canvas"></canvas>
      </div>

      <div class="ch-controls">
        <div class="setpoint-row">
          ${
            isLoad
              ? `
                <div class="sp-field">
                  <label>Load Mode</label>
                  <select data-role="inp-mode">
                    <option value="CC">CC (A)</option>
                    <option value="CV">CV (V)</option>
                    <option value="CR">CR (Ω)</option>
                    <option value="CP">CP (W)</option>
                  </select>
                </div>
                <div class="sp-field" data-role="wrap-v">
                  <label>Set V (V)</label>
                  <input type="number" step="0.001" min="0.1" max="60" data-role="inp-v">
                </div>
                <div class="sp-field" data-role="wrap-i">
                  <label>Set I (A)</label>
                  <input type="number" step="0.001" min="0.015" max="10" data-role="inp-i">
                </div>
                <div class="sp-field" data-role="wrap-r">
                  <label>Set R (Ω)</label>
                  <input type="number" step="0.01" min="0.01" max="4000" data-role="inp-r">
                </div>
                <div class="sp-field" data-role="wrap-p">
                  <label>Set P (W)</label>
                  <input type="number" step="0.01" min="0.003" max="100" data-role="inp-p">
                </div>
              `
              : `
                <div class="sp-field">
                  <label>Voltage Setpoint (V)</label>
                  <input type="number" step="0.001" min="0.01" max="30" data-role="inp-v">
                </div>
                <div class="sp-field">
                  <label>Current Limit (A)</label>
                  <input type="number" step="0.001" min="0" max="10" data-role="inp-i">
                </div>
              `
          }
        </div>
        <div class="ch-action-row">
          <div class="staged-bar">
            <span class="staged-hint hidden" data-role="staged-hint">UNAPPLIED</span>
            <button type="button" class="btn btn-primary btn-sm" data-role="btn-apply" disabled>Apply</button>
            <button type="button" class="btn btn-ghost btn-sm hidden" data-role="btn-cancel">Cancel</button>
          </div>
          <button type="button" class="btn btn-output-toggle ${s.on ? 'is-on' : 'is-off'}" data-role="btn-output">${s.on ? 'OUTPUT ON' : 'OUTPUT OFF'}</button>
        </div>
      </div>
    `;

    const q = (role) => card.querySelector(`[data-role="${role}"]`);
    const ref = {
      ch: s.ch,
      type: s.type,
      accent,
      root: card,
      nameBtn: card.querySelector('.ch-name-btn'),
      modeBadge: q('mode-badge'),
      trimBadge: q('trim-badge'),
      errBadge: q('err-badge'),
      confirmBadge: q('confirm-badge'),
      valV: q('val-v'),
      valI: q('val-i'),
      valP: q('val-p'),
      subV: q('sub-v'),
      subI: q('sub-i'),
      subP: q('sub-p'),
      metaIn: q('meta-in'),
      metaTemp: q('meta-temp'),
      metaAck: q('meta-ack'),
      metaEnergy: q('meta-energy'),
      canvas: q('canvas'),
      inpMode: q('inp-mode'),
      inpV: q('inp-v'),
      inpI: q('inp-i'),
      inpR: q('inp-r'),
      inpP: q('inp-p'),
      stagedHint: q('staged-hint'),
      btnApply: q('btn-apply'),
      btnCancel: q('btn-cancel'),
      btnOutput: q('btn-output'),
    };

    // Inline channel rename
    ref.nameBtn.addEventListener('click', async () => {
      const cur = this.slots.get(s.ch)?.name || '';
      const next = window.prompt(`Rename CH${s.ch} (up to 8 ASCII chars):`, cur);
      if (next === null) return;
      try {
        await this.client.rename(s.ch, sanitizeName(next));
        this._toast(`CH${s.ch} renamed to "${sanitizeName(next) || '(cleared)'}"`, 'ok');
        await this.pollStatusOnce();
      } catch (err) {
        this._toast(`Rename failed: ${err.message}`, 'err');
      }
    });

    // Confirm-before-apply per-field dirty tracking (never overwrite unedited fields).
    const stageField = (fieldKey) => {
      const prev = this.stagedEdits.get(s.ch);
      const dirty = prev ? new Set(prev.dirty) : new Set();
      dirty.add(fieldKey);
      const edit = {
        v: ref.inpV ? ref.inpV.value : '',
        i: ref.inpI ? ref.inpI.value : '',
        r: ref.inpR ? ref.inpR.value : '',
        p: ref.inpP ? ref.inpP.value : '',
        mode: ref.inpMode ? ref.inpMode.value : '',
        dirty,
      };
      this.stagedEdits.set(s.ch, edit);
      this._renderStagedState(ref, true, dirty);
    };

    const fieldBindings = [
      ['v', ref.inpV],
      ['i', ref.inpI],
      ['r', ref.inpR],
      ['p', ref.inpP],
      ['mode', ref.inpMode],
    ].filter(([, inp]) => Boolean(inp));
    for (const [fieldKey, inp] of fieldBindings) {
      inp.addEventListener('input', () => stageField(fieldKey));
      inp.addEventListener('change', () => stageField(fieldKey));
      inp.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') {
          e.preventDefault();
          this._applyStagedForChannel(ref);
        } else if (e.key === 'Escape') {
          e.preventDefault();
          this._cancelStagedForChannel(ref);
        }
      });
    }

    ref.btnApply.addEventListener('click', () => this._applyStagedForChannel(ref));
    ref.btnCancel.addEventListener('click', () => this._cancelStagedForChannel(ref));
    ref.btnOutput.addEventListener('click', () => this._toggleChannelOutput(s.ch));

    return ref;
  }

  _renderStagedState(ref, isDirty, dirtyFields = null) {
    ref.root.classList.toggle('is-dirty', isDirty);
    ref.stagedHint.classList.toggle('hidden', !isDirty);
    ref.btnCancel.classList.toggle('hidden', !isDirty);
    ref.btnApply.disabled = !isDirty;
    const map = [
      ['v', ref.inpV],
      ['i', ref.inpI],
      ['r', ref.inpR],
      ['p', ref.inpP],
      ['mode', ref.inpMode],
    ];
    for (const [key, inp] of map) {
      if (inp) inp.classList.toggle('edited', isDirty && (!dirtyFields || dirtyFields.has(key)));
    }
  }

  _cancelStagedForChannel(ref) {
    this.stagedEdits.delete(ref.ch);
    this._renderStagedState(ref, false);
    const s = this.slots.get(ref.ch);
    if (s) this._syncCardInputsFromSlot(ref, s);
  }

  async _applyStagedForChannel(ref) {
    if (!this.client.connected) return;
    const s = this.slots.get(ref.ch);
    const edit = this.stagedEdits.get(ref.ch);
    if (!s || !edit || !edit.dirty || edit.dirty.size === 0) return;

    const fields = {};
    if (isLoadType(s.type)) {
      const currentMode = ['CC', 'CV', 'CR', 'CP'].includes(s.mode) ? s.mode : 'CC';
      const targetMode = edit.dirty.has('mode') && edit.mode ? edit.mode : currentMode;
      if (edit.dirty.has('mode') && targetMode !== currentMode) {
        if (s.on) {
          return this._toast('Turn load OFF before switching L1060 operating mode', 'err');
        }
        fields.mode = targetMode;
      }
      if (targetMode === 'CV' && (edit.dirty.has('v') || edit.dirty.has('mode'))) {
        const mv = toMilli(edit.v, { allowZero: false });
        if (mv === null) return this._toast('Invalid voltage setpoint', 'err');
        fields.v_mv = mv;
      } else if (targetMode === 'CC' && (edit.dirty.has('i') || edit.dirty.has('mode'))) {
        const ma = toMilli(edit.i, { allowZero: false });
        if (ma === null) return this._toast('Invalid current setpoint', 'err');
        fields.i_ma = ma;
      } else if (targetMode === 'CR' && (edit.dirty.has('r') || edit.dirty.has('mode'))) {
        const r = toMilli(edit.r, { allowZero: false });
        if (r === null) return this._toast('Invalid resistance setpoint', 'err');
        fields.r_mohm = r;
      } else if (targetMode === 'CP' && (edit.dirty.has('p') || edit.dirty.has('mode'))) {
        const p = toMilli(edit.p, { allowZero: false });
        if (p === null) return this._toast('Invalid power setpoint', 'err');
        fields.p_mw = p;
      }
      if (Object.keys(fields).length === 0) {
        return this._toast('Edit the active load mode setpoint before applying', 'warn');
      }
    } else {
      // PSU: send ONLY the explicitly edited field(s) so concurrent edits to the other field are never overwritten.
      if (edit.dirty.has('v')) {
        const mv = toMilli(edit.v, { allowZero: false });
        if (mv === null) return this._toast('Enter a valid positive voltage setpoint', 'err');
        fields.v_mv = mv;
      }
      if (edit.dirty.has('i')) {
        const ma = toMilli(edit.i, { allowZero: true });
        if (ma === null) return this._toast('Enter a valid non-negative current limit', 'err');
        fields.i_ma = ma;
      }
      if (Object.keys(fields).length === 0) {
        return;
      }
    }

    try {
      await this.client.setChannel(ref.ch, fields);
      this.stagedEdits.delete(ref.ch);
      this._renderStagedState(ref, false);
      this._toast(`CH${ref.ch} setpoint queued for RF confirmation`, 'ok');
      await this.pollStatusOnce();
    } catch (err) {
      this._toast(`CH${ref.ch} rejected: ${err.code || err.message}`, 'err');
    }
  }

  async _toggleChannelOutput(ch) {
    if (!this.client.connected) return;
    const s = this.slots.get(ch);
    if (!s) return;
    // Safety: if currently ON, or if a PENDING ON request is in flight, pressing output always sends OFF.
    const pendingOn = s.confirm === 'PENDING' && this.pendingOutputTarget.get(ch) === true;
    const targetOn = !(s.on || pendingOn);
    this.pendingOutputTarget.set(ch, targetOn);
    try {
      await this.client.setChannel(ch, { on: targetOn });
      this._toast(`CH${ch} output ${targetOn ? 'ON' : 'OFF'} queued`, targetOn ? 'ok' : 'warn');
      await this.pollStatusOnce();
    } catch (err) {
      this.pendingOutputTarget.delete(ch);
      this._toast(`CH${ch} output failed: ${err.code || err.message}`, 'err');
    }
  }

  _syncCardInputsFromSlot(ref, s) {
    if (ref.inpV) ref.inpV.value = formatVolts(s.set_mv, 3);
    if (ref.inpI) ref.inpI.value = formatAmps(s.set_ma, 3);
    if (ref.inpR) ref.inpR.value = (Number(s.set_r_mohm || 0) / 1000).toFixed(3);
    if (ref.inpP) ref.inpP.value = (Number(s.set_p_mw || 0) / 1000).toFixed(3);
    if (ref.inpMode && ['CC', 'CV', 'CR', 'CP'].includes(s.mode)) {
      ref.inpMode.value = s.mode;
    }
  }

  _updateChannelCard(s) {
    const ref = this.cardRefs.get(s.ch);
    if (!ref) return;

    ref.root.classList.toggle('is-offline', !s.online);
    ref.nameBtn.textContent = s.name || `Slot ${s.ch}`;

    // Mode badge
    ref.modeBadge.className = 'badge';
    if (!s.online) {
      ref.modeBadge.textContent = 'OFFLINE';
      ref.modeBadge.classList.add('badge-err');
    } else if (s.mode === 'CV') {
      ref.modeBadge.textContent = 'CV';
      ref.modeBadge.classList.add('badge-cv');
    } else if (s.mode === 'CC') {
      ref.modeBadge.textContent = 'CC';
      ref.modeBadge.classList.add('badge-cc');
    } else if (s.mode === 'CR' || s.mode === 'CP') {
      ref.modeBadge.textContent = s.mode;
      ref.modeBadge.classList.add('badge-load');
    } else if (s.mode === 'ERR') {
      ref.modeBadge.textContent = 'ERR';
      ref.modeBadge.classList.add('badge-err');
    } else {
      ref.modeBadge.textContent = s.mode || 'OFF';
      ref.modeBadge.classList.add('badge-off');
    }

    ref.trimBadge.classList.toggle('hidden', !s.trimmed);
    const tripStr = s.trip && s.trip !== 'NONE' ? String(s.trip).toUpperCase() : '';
    const hasErr = Boolean(s.err || s.locked || tripStr || s.mismatch);
    ref.errBadge.classList.toggle('hidden', !hasErr);
    if (hasErr) {
      if (tripStr) ref.errBadge.textContent = `TRIP:${tripStr}`;
      else if (s.mismatch) ref.errBadge.textContent = 'MISMATCH';
      else if (s.locked) ref.errBadge.textContent = 'LOCKED';
      else ref.errBadge.textContent = `ERR 0x${Number(s.err).toString(16).toUpperCase()}`;
    }

    if (s.confirm !== 'PENDING') {
      this.pendingOutputTarget.delete(s.ch);
    }

    ref.confirmBadge.textContent = s.confirm || 'IDLE';
    ref.confirmBadge.className = 'badge badge-confirm';
    if (s.confirm === 'PENDING') ref.confirmBadge.classList.add('is-pending');
    else if (s.confirm === 'CONFIRMED') ref.confirmBadge.classList.add('is-confirmed');
    else if (s.confirm === 'FAILED') ref.confirmBadge.classList.add('is-failed');

    // Primary readouts
    ref.valV.textContent = formatVolts(s.v_mv, 3);
    ref.valI.textContent = formatAmps(s.i_ma, 3);
    ref.valP.textContent = formatWatts(s.p_mw, 2);

    if (isLoadType(s.type)) {
      ref.subV.textContent = `SET ${formatVolts(s.set_mv, 2)} V`;
      ref.subI.textContent = `SET ${formatAmps(s.set_ma, 2)} A`;
      ref.subP.textContent =
        s.mode === 'CR' || s.set_r_mohm
          ? `R ${formatOhms(s.set_r_mohm)} • P ${(s.set_p_mw / 1000).toFixed(1)}W`
          : `LIM ${(s.lim_mw / 1000).toFixed(0)} W`;
    } else {
      ref.subV.textContent = `SET ${formatVolts(s.set_mv, 2)} V (max ${(s.lim_mv / 1000).toFixed(1)}V)`;
      ref.subI.textContent = `SET ${formatAmps(s.set_ma, 3)} A (max ${(s.lim_ma / 1000).toFixed(1)}A)`;
      ref.subP.textContent = `LIM ${(s.lim_mw / 1000).toFixed(0)} W`;
    }

    // Secondary telemetry
    ref.metaIn.textContent = `${formatVolts(s.in_mv, 2)} V`;
    ref.metaTemp.textContent = formatTemp(s.temp_dc);
    ref.metaAck.textContent = `${s.link_ack}%`;
    ref.metaEnergy.textContent = `${formatEnergyWh(s.wh_mwh)} • ${formatChargeAh(s.ah_mah)}`;

    // Output button
    ref.btnOutput.textContent = s.on ? 'OUTPUT ON' : 'OUTPUT OFF';
    ref.btnOutput.classList.toggle('is-on', Boolean(s.on));
    ref.btnOutput.classList.toggle('is-off', !s.on);

    // Sync inputs only when not being edited by the user
    if (!this.stagedEdits.has(s.ch)) {
      this._syncCardInputsFromSlot(ref, s);
    }

    // Draw sparkline
    drawSparkline(ref.canvas, this.sparklines.get(s.ch), {
      accentColor: ref.accent,
      online: s.online,
    });
  }

  _redrawAllSparklines() {
    for (const [ch, ref] of this.cardRefs.entries()) {
      const s = this.slots.get(ch);
      drawSparkline(ref.canvas, this.sparklines.get(ch), {
        accentColor: ref.accent,
        online: Boolean(s?.online),
      });
    }
  }

  // --- Presets & Flash ---

  async refreshPresets() {
    if (!this.client.connected) return;
    try {
      const resp = await this.client.listPresets();
      this.presets = Array.isArray(resp.presets) ? resp.presets : [];
      this._renderPresets();
    } catch (err) {
      this._toast(`Could not load presets: ${err.message}`, 'warn');
    }
  }

  _renderPresets() {
    this.el.presetsGrid.innerHTML = '';
    for (let i = 0; i < NUM_PRESETS; i++) {
      const p = this.presets.find((x) => x.slot === i) || { slot: i, valid: false, name: `PRESET${i + 1}` };
      const card = document.createElement('div');
      card.className = 'preset-card';
      card.innerHTML = `
        <div class="preset-head">
          <strong>SLOT ${i}</strong>
          <span class="badge ${p.valid ? 'badge-cv' : 'badge-off'}">${p.valid ? 'SAVED' : 'EMPTY'}</span>
        </div>
        <input type="text" class="preset-name-input" maxlength="8" value="${p.name || `PRESET${i + 1}`}" aria-label="Preset ${i} name">
        <div class="preset-btns">
          <button type="button" class="btn btn-secondary btn-sm" data-act="save">Save</button>
          <button type="button" class="btn btn-primary btn-sm" data-act="load" ${p.valid ? '' : 'disabled'}>Load</button>
        </div>
      `;
      const nameInput = card.querySelector('.preset-name-input');
      card.querySelector('[data-act="save"]').addEventListener('click', async () => {
        try {
          const clean = sanitizeName(nameInput.value) || `PRESET${i + 1}`;
          await this.client.savePreset(i, clean);
          this._toast(`Saved current bench setpoints to Preset ${i} ("${clean}")`, 'ok');
          await this.refreshPresets();
        } catch (err) {
          this._toast(`Preset save failed: ${err.message}`, 'err');
        }
      });
      card.querySelector('[data-act="load"]').addEventListener('click', async () => {
        try {
          await this.client.loadPreset(i);
          this._toast(`Preset ${i} ("${p.name}") loaded — outputs forced OFF for safety`, 'warn');
          await this.pollStatusOnce();
        } catch (err) {
          this._toast(`Preset load failed: ${err.message}`, 'err');
        }
      });
      this.el.presetsGrid.appendChild(card);
    }
  }

  async saveFlashConfig() {
    if (!this.client.connected) return;
    try {
      const resp = await this.client.saveConfig();
      this._toast(`Saved to M01 ping-pong flash (seq=${resp.seq}, page=${resp.page})`, 'ok');
    } catch (err) {
      this._toast(`Flash save failed: ${err.message}`, 'err');
    }
  }

  // --- Linked Groups ---

  async refreshGroup() {
    if (!this.client.connected) return;
    try {
      const resp = await this.client.group();
      this.groupState = {
        mask: Number(resp.mask || 0),
        common_on: Boolean(resp.common_on),
        track_v: Boolean(resp.track_v),
      };
      this.el.groupCommonOn.checked = this.groupState.common_on;
      this.el.groupTrackV.checked = this.groupState.track_v;
      this._renderGroupMaskChips();
    } catch (err) {
      this._toast(`Group query failed: ${err.message}`, 'warn');
    }
  }

  _renderGroupMaskChips() {
    const mask = this.groupState.mask;
    this.el.groupMaskReadout.textContent = `mask: 0x${mask.toString(16).padStart(2, '0').toUpperCase()} (${mask})`;
    const container = this.el.groupMaskChips;
    container.innerHTML = '';

    const chList = [...this.slots.keys()].sort((a, b) => a - b);
    const channels = chList.length > 0 ? chList : [1, 2, 3, 4];
    for (const ch of channels) {
      const s = this.slots.get(ch);
      const checked = (mask & (1 << (ch - 1))) !== 0;
      const label = document.createElement('label');
      label.className = `mask-chip${checked ? ' selected' : ''}`;
      const cb = document.createElement('input');
      cb.type = 'checkbox';
      cb.checked = checked;
      cb.addEventListener('change', () => {
        if (cb.checked) this.groupState.mask |= 1 << (ch - 1);
        else this.groupState.mask &= ~(1 << (ch - 1));
        this._renderGroupMaskChips();
      });
      label.appendChild(cb);
      label.appendChild(document.createTextNode(`CH${ch} ${s ? s.type : ''}`));
      container.appendChild(label);
    }
  }

  async saveGroupConfig() {
    if (!this.client.connected) return;
    try {
      const resp = await this.client.group({
        mask: this.groupState.mask,
        common_on: this.el.groupCommonOn.checked,
        track_v: this.el.groupTrackV.checked,
      });
      this.groupState = {
        mask: Number(resp.mask || 0),
        common_on: Boolean(resp.common_on),
        track_v: Boolean(resp.track_v),
      };
      this._renderGroupMaskChips();
      this._toast(`Group updated (mask=0x${this.groupState.mask.toString(16).toUpperCase()})`, 'ok');
    } catch (err) {
      this._toast(`Group update failed: ${err.message}`, 'err');
    }
  }

  async applyGroupVoltage() {
    if (!this.client.connected) return;
    const mv = toMilli(this.el.groupSetV.value, { allowZero: false });
    if (mv === null) return this._toast('Enter a valid group voltage', 'err');
    try {
      await this.client.groupSet({ mask: this.groupState.mask, v_mv: mv });
      this._toast(`Tracked voltage ${(mv / 1000).toFixed(2)} V queued for group`, 'ok');
      await this.pollStatusOnce();
    } catch (err) {
      this._toast(`Group voltage failed: ${err.code || err.message}`, 'err');
    }
  }

  async setGroupOutput(on) {
    if (!this.client.connected) return;
    try {
      await this.client.groupSet({ mask: this.groupState.mask, on });
      this._toast(`Group output ${on ? 'ON' : 'OFF'} queued`, on ? 'ok' : 'warn');
      await this.pollStatusOnce();
    } catch (err) {
      this._toast(`Group output failed: ${err.code || err.message}`, 'err');
    }
  }

  // --- Limits & Cal Trim ---

  _syncLimitsChannelDropdown() {
    const sel = this.el.limitsChSelect;
    const chs = [...this.slots.keys()].sort((a, b) => a - b);
    const prev = Number(sel.value);
    const existing = Array.from(sel.options).map((o) => Number(o.value));
    if (existing.length !== chs.length || existing.some((v, idx) => v !== chs[idx])) {
      sel.innerHTML = '';
      for (const ch of chs) {
        const s = this.slots.get(ch);
        const opt = document.createElement('option');
        opt.value = String(ch);
        opt.textContent = `CH${ch} — ${s.type}${s.name ? ` (${s.name})` : ''}`;
        sel.appendChild(opt);
      }
      if (chs.includes(prev)) sel.value = String(prev);
      this._syncLimitsAndCalForm();
    } else {
      // Refresh read-only hard/effective info without clobbering user edits
      this._refreshLimitsSummaryOnly();
    }
  }

  _refreshLimitsSummaryOnly() {
    const ch = Number(this.el.limitsChSelect.value);
    const s = this.slots.get(ch);
    if (!s) return;
    const hard = getModuleRatings(s.type);
    this.el.limitsHardInfo.textContent =
      `${s.type} Hard Rating: ${(hard.max_mv / 1000).toFixed(1)} V / ${(hard.max_ma / 1000).toFixed(1)} A / ${(hard.max_mw / 1000).toFixed(0)} W  •  ` +
      `Effective Limit: ${(s.lim_mv / 1000).toFixed(2)} V / ${(s.lim_ma / 1000).toFixed(3)} A / ${(s.lim_mw / 1000).toFixed(1)} W`;
    this.el.calTrimmedBadge.textContent = s.trimmed ? 'TRIMMED' : 'UNTRIMMED';
    this.el.calTrimmedBadge.className = `pill ${s.trimmed ? 'pill-demo' : ''}`;
  }

  _syncLimitsAndCalForm() {
    const ch = Number(this.el.limitsChSelect.value);
    const s = this.slots.get(ch);
    if (!s) return;
    this._refreshLimitsSummaryOnly();
    this.el.limMaxV.value = (s.lim_mv / 1000).toFixed(2);
    this.el.limMaxI.value = (s.lim_ma / 1000).toFixed(3);
    this.el.limMaxW.value = (s.lim_mw / 1000).toFixed(1);

    let trim = this.calTrimCache.get(ch);
    if (!trim && this.demoEngine && ch >= 1 && ch <= MAX_SLOTS) {
      trim = { ...this.demoEngine.slots[ch - 1].cal_trim };
    }
    trim = trim || { v_off_mv: 0, v_gain_ppm: 0, i_off_ma: 0, i_gain_ppm: 0 };
    this.el.calVOff.value = String(trim.v_off_mv);
    this.el.calVGain.value = String(trim.v_gain_ppm);
    this.el.calIOff.value = String(trim.i_off_ma);
    this.el.calIGain.value = String(trim.i_gain_ppm);
    this._updateCalPreview();
  }

  _updateCalPreview() {
    const vOff = Math.trunc(Number(this.el.calVOff.value) || 0);
    const vGain = Math.trunc(Number(this.el.calVGain.value) || 0);
    const iOff = Math.trunc(Number(this.el.calIOff.value) || 0);
    const iGain = Math.trunc(Number(this.el.calIGain.value) || 0);
    const vOut = applyTrimU16(10000, vOff, vGain);
    const iOut = applyTrimU16(1000, iOff, iGain);
    this.el.calPreview.textContent =
      `Preview: 10.000 V raw → ${formatVolts(vOut, 3)} V trimmed  •  1.000 A raw → ${formatAmps(iOut, 3)} A trimmed`;
  }

  async applySoftLimits() {
    if (!this.client.connected) return;
    const ch = Number(this.el.limitsChSelect.value);
    const s = this.slots.get(ch);
    if (!ch || !s) return;
    const max_mv = toMilli(this.el.limMaxV.value, { allowZero: false });
    const max_ma = toMilli(this.el.limMaxI.value, { allowZero: false });
    const max_mw = toMilli(this.el.limMaxW.value, { allowZero: false });
    if (max_mv === null || max_ma === null || max_mw === null) {
      return this._toast('Soft limits over USB must be positive values (raising/clearing requires front panel)', 'err');
    }
    if (
      (s.lim_mv > 0 && max_mv > s.lim_mv) ||
      (s.lim_ma > 0 && max_ma > s.lim_ma) ||
      (s.lim_mw > 0 && max_mw > s.lim_mw)
    ) {
      return this._toast(
        'Refused: USB can only tighten (lower) soft limits; raise or clear limits from the M01 front panel',
        'err'
      );
    }
    try {
      await this.client.setLimits(ch, { max_mv, max_ma, max_mw });
      this._toast(`CH${ch} soft limits tightened`, 'ok');
      await this.pollStatusOnce();
      this._syncLimitsAndCalForm();
    } catch (err) {
      this._toast(`Soft limits failed: ${err.code || err.message}`, 'err');
    }
  }

  async applyCalTrim(zero) {
    if (!this.client.connected) return;
    const ch = Number(this.el.limitsChSelect.value);
    if (!ch) return;
    const payload = zero
      ? { v_off_mv: 0, v_gain_ppm: 0, i_off_ma: 0, i_gain_ppm: 0 }
      : {
          v_off_mv: Math.trunc(Number(this.el.calVOff.value) || 0),
          v_gain_ppm: Math.trunc(Number(this.el.calVGain.value) || 0),
          i_off_ma: Math.trunc(Number(this.el.calIOff.value) || 0),
          i_gain_ppm: Math.trunc(Number(this.el.calIGain.value) || 0),
        };
    try {
      await this.client.setCalTrim(ch, payload);
      this.calTrimCache.set(ch, payload);
      if (zero) {
        this.el.calVOff.value = '0';
        this.el.calVGain.value = '0';
        this.el.calIOff.value = '0';
        this.el.calIGain.value = '0';
        this._updateCalPreview();
      }
      this._toast(zero ? `CH${ch} cal_trim cleared` : `CH${ch} cal_trim applied`, 'ok');
      await this.pollStatusOnce();
    } catch (err) {
      this._toast(`cal_trim failed: ${err.code || err.message}`, 'err');
    }
  }

  // --- Console ---

  _appendConsole(dir, text, ts, isEvent) {
    this.consoleEntries.push({ dir, text, ts, isEvent });
    if (this.consoleEntries.length > MAX_CONSOLE_ENTRIES) {
      this.consoleEntries.splice(0, this.consoleEntries.length - MAX_CONSOLE_ENTRIES);
    }
    if (!isEvent || !this.el.consoleHideEvents.checked) {
      this._renderConsole();
    }
  }

  _renderConsole() {
    const hideEvents = this.el.consoleHideEvents.checked;
    const frag = document.createDocumentFragment();
    for (const entry of this.consoleEntries) {
      if (hideEvents && entry.isEvent) continue;
      const row = document.createElement('div');
      row.className = 'log-line';

      const d = new Date(entry.ts);
      const tsStr = `${String(d.getHours()).padStart(2, '0')}:${String(d.getMinutes()).padStart(2, '0')}:${String(
        d.getSeconds()
      ).padStart(2, '0')}.${String(d.getMilliseconds()).padStart(3, '0')}`;

      const tsEl = document.createElement('span');
      tsEl.className = 'log-ts';
      tsEl.textContent = tsStr;

      const dirEl = document.createElement('span');
      dirEl.className = `log-dir log-dir-${entry.dir.toLowerCase()}`;
      dirEl.textContent = entry.dir;

      const txtEl = document.createElement('span');
      txtEl.textContent = entry.text;

      row.append(tsEl, dirEl, txtEl);
      frag.appendChild(row);
    }
    this.el.consoleLog.innerHTML = '';
    this.el.consoleLog.appendChild(frag);
    this.el.consoleLog.scrollTop = this.el.consoleLog.scrollHeight;
  }

  async _executeConsoleCommand(cmd) {
    if (!this.client.connected) {
      this._toast('Connect USB or enable Demo Mode first', 'warn');
      return;
    }
    if (this.cmdHistory[this.cmdHistory.length - 1] !== cmd) {
      this.cmdHistory.push(cmd);
      if (this.cmdHistory.length > 50) this.cmdHistory.shift();
    }
    this.cmdHistoryIdx = -1;

    try {
      await this.client.sendRaw(cmd);
    } catch (err) {
      this._appendConsole('ERR', err.message, Date.now(), false);
    }
  }

  // --- Toast Notifications ---

  _toast(message, level = 'info') {
    const node = document.createElement('div');
    node.className = `toast toast-${level}`;
    node.textContent = message;
    this.el.toastStack.appendChild(node);
    setTimeout(() => {
      node.remove();
    }, 3800);
  }
}

const dashboard = new OpenMdpDashboard();
window.openmdpDashboard = dashboard;

// Auto-launch Demo Mode unless ?demo=0 is explicitly requested so visitors see a live bench immediately.
const params = new URLSearchParams(window.location.search);
if (params.get('demo') !== '0') {
  dashboard.connectDemo();
}
