// SPDX-License-Identifier: MIT
// OpenMDP Transports: WebSerialTransport (real M01 USB CDC 1209:0001) & DemoTransport.

import { OPENMDP_USB_PID, OPENMDP_USB_VID } from './protocol.js';
import { MockOpenMdpEngine } from './mock_engine.js';

export function isWebSerialSupported() {
  return typeof navigator !== 'undefined' && 'serial' in navigator && typeof navigator.serial.requestPort === 'function';
}

/**
 * Line-oriented WebSerial transport targeting OpenMDP M01 (VID 0x1209, PID 0x0001).
 */
export class WebSerialTransport {
  constructor({ baudRate = 115200, filterOpenMdp = true } = {}) {
    this.baudRate = baudRate;
    this.filterOpenMdp = filterOpenMdp;
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.connected = false;
    this.label = 'USB Serial';
    this.onLine = null;
    this.onDisconnect = null;
    this._readLoopPromise = null;
    this._closing = false;
    this._encoder = new TextEncoder();
    this._decoder = new TextDecoder();
    this._rxBuffer = '';
    this._writeChain = Promise.resolve();
  }

  async connect() {
    if (!isWebSerialSupported()) {
      throw new Error('WebSerial is not supported in this browser. Use Chromium, Chrome, Edge, or Opera over HTTPS or localhost.');
    }
    const options = this.filterOpenMdp
      ? { filters: [{ usbVendorId: OPENMDP_USB_VID, usbProductId: OPENMDP_USB_PID }] }
      : {};
    const port = await navigator.serial.requestPort(options);
    await port.open({ baudRate: this.baudRate });

    // Assert DTR/RTS so STM32 USB CDC-ACM marks the host port open (is_connected()).
    if (typeof port.setSignals === 'function') {
      try {
        await port.setSignals({ dataTerminalReady: true, requestToSend: true });
      } catch {
        // Non-fatal if OS driver does not expose control lines.
      }
    }

    this.port = port;
    const info = typeof port.getInfo === 'function' ? port.getInfo() : {};
    if (info.usbVendorId !== undefined && info.usbProductId !== undefined) {
      const vid = info.usbVendorId.toString(16).padStart(4, '0');
      const pid = info.usbProductId.toString(16).padStart(4, '0');
      this.label = `USB ${vid}:${pid}`;
    } else {
      this.label = 'USB CDC';
    }

    this._closing = false;
    this._rxBuffer = '';
    this.writer = port.writable.getWriter();
    this.reader = port.readable.getReader();
    this.connected = true;

    this._onPortDisconnect = () => {
      if (!this._closing) {
        this.disconnect('USB device disconnected');
      }
    };
    port.addEventListener?.('disconnect', this._onPortDisconnect);
    this._readLoopPromise = this._readLoop();
  }

  async _readLoop() {
    try {
      while (this.connected && this.reader) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (!value || value.length === 0) continue;
        this._rxBuffer += this._decoder.decode(value, { stream: true });
        let nlIdx = this._rxBuffer.indexOf('\n');
        while (nlIdx !== -1) {
          const line = this._rxBuffer.slice(0, nlIdx).replace(/\r$/, '');
          this._rxBuffer = this._rxBuffer.slice(nlIdx + 1);
          if (line.length > 0 && this.onLine) {
            this.onLine(line);
          }
          nlIdx = this._rxBuffer.indexOf('\n');
        }
      }
    } catch (err) {
      if (!this._closing) {
        this.disconnect(err?.message || 'Serial read error');
      }
    }
  }

  async writeLine(line) {
    if (!this.connected || !this.writer) {
      throw new Error('Serial port is not open');
    }
    const payload = this._encoder.encode(`${String(line).replace(/[\r\n]+$/, '')}\n`);
    const task = this._writeChain.then(() => this.writer.write(payload));
    this._writeChain = task.catch(() => {});
    return task;
  }

  async disconnect(reason = null) {
    if (this._closing && !this.port) return;
    this._closing = true;
    const wasConnected = this.connected;
    this.connected = false;

    const port = this.port;
    const reader = this.reader;
    const writer = this.writer;
    this.port = null;
    this.reader = null;
    this.writer = null;

    if (port && this._onPortDisconnect) {
      port.removeEventListener?.('disconnect', this._onPortDisconnect);
    }

    if (reader) {
      try {
        await reader.cancel();
      } catch {
        // Ignore cancel errors on unplugged port.
      }
      try {
        reader.releaseLock();
      } catch {
        // Ignore release errors.
      }
    }

    if (this._readLoopPromise) {
      try {
        await this._readLoopPromise;
      } catch {
        // Ignore.
      }
      this._readLoopPromise = null;
    }

    if (writer) {
      try {
        writer.releaseLock();
      } catch {
        // Ignore.
      }
    }

    if (port) {
      try {
        await port.close();
      } catch {
        // Ignore.
      }
    }

    if (wasConnected && reason && this.onDisconnect) {
      this.onDisconnect(reason);
    }
  }
}

/**
 * In-browser simulated transport backed by MockOpenMdpEngine.
 */
export class DemoTransport {
  constructor({ engine = null, tickIntervalMs = 100 } = {}) {
    this.engine = engine || new MockOpenMdpEngine();
    this.tickIntervalMs = tickIntervalMs;
    this.connected = false;
    this.label = 'Demo Bench (4-ch)';
    this.onLine = null;
    this.onDisconnect = null;
    this._timer = null;
  }

  async connect() {
    if (this.connected) return;
    this.connected = true;
    this._timer = setInterval(() => {
      if (!this.connected) return;
      const events = this.engine.tick(this.tickIntervalMs);
      for (const line of events) {
        if (this.onLine) this.onLine(line);
      }
    }, this.tickIntervalMs);
  }

  async writeLine(line) {
    if (!this.connected) {
      throw new Error('Demo transport is closed');
    }
    const replies = this.engine.handleLine(line);
    // Deliver asynchronously on next microtask so client request/response behaves identically to serial.
    queueMicrotask(() => {
      if (!this.connected || !this.onLine) return;
      for (const r of replies) {
        this.onLine(r);
      }
    });
  }

  async disconnect() {
    this.connected = false;
    if (this._timer !== null) {
      clearInterval(this._timer);
      this._timer = null;
    }
  }
}
