// SPDX-License-Identifier: MIT
// OpenMDP Web Dashboard — HiDPI HTML5 Canvas rolling V/I sparkline renderer.

export const SPARKLINE_CAPACITY = 120;

export class SparklineBuffer {
  constructor(capacity = SPARKLINE_CAPACITY) {
    this.capacity = capacity;
    this.v = new Float32Array(capacity);
    this.i = new Float32Array(capacity);
    this.head = 0;
    this.count = 0;
  }

  clear() {
    this.head = 0;
    this.count = 0;
  }

  push(vMv, iMa) {
    this.v[this.head] = vMv / 1000;
    this.i[this.head] = iMa / 1000;
    this.head = (this.head + 1) % this.capacity;
    if (this.count < this.capacity) {
      this.count += 1;
    }
  }

  getV(idxFromOldest) {
    const oldest = this.count < this.capacity ? 0 : this.head;
    return this.v[(oldest + idxFromOldest) % this.capacity];
  }

  getI(idxFromOldest) {
    const oldest = this.count < this.capacity ? 0 : this.head;
    return this.i[(oldest + idxFromOldest) % this.capacity];
  }
}

function computeBounds(buf, getter, minSpan) {
  let lo = Infinity;
  let hi = -Infinity;
  for (let k = 0; k < buf.count; k++) {
    const val = getter(k);
    if (val < lo) lo = val;
    if (val > hi) hi = val;
  }
  if (!Number.isFinite(lo) || !Number.isFinite(hi)) {
    return { min: 0, max: minSpan, lo: 0, hi: 0 };
  }
  const span = hi - lo;
  const pad = Math.max(span * 0.22, minSpan * 0.5);
  let min = lo - pad;
  let max = hi + pad;
  if (min < 0) {
    max = Math.max(max, minSpan);
    min = 0;
  }
  if (max - min < minSpan) {
    max = min + minSpan;
  }
  return { min, max, lo, hi };
}

/**
 * Render dual-trace rolling Voltage & Current sparkline onto an HTMLCanvasElement.
 */
export function drawSparkline(canvas, buf, { accentColor = '#f59e0b', currentColor = '#38bdf8', online = true } = {}) {
  if (!canvas || !canvas.getContext) return;

  const rect = canvas.getBoundingClientRect();
  const cssW = Math.max(160, Math.round(rect.width || canvas.clientWidth || 320));
  const cssH = Math.max(54, Math.round(rect.height || canvas.clientHeight || 74));
  const dpr = Math.min(window.devicePixelRatio || 1, 2);

  if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
    canvas.width = Math.round(cssW * dpr);
    canvas.height = Math.round(cssH * dpr);
  }

  const ctx = canvas.getContext('2d');
  ctx.save();
  ctx.scale(dpr, dpr);

  // Instrument scope background
  ctx.fillStyle = '#090d14';
  ctx.fillRect(0, 0, cssW, cssH);

  const padL = 6;
  const padR = 6;
  const padT = 16;
  const padB = 6;
  const plotW = cssW - padL - padR;
  const plotH = cssH - padT - padB;

  // Subtle horizontal & vertical graticule lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.10)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let row = 0; row <= 2; row++) {
    const y = Math.round(padT + (plotH * row) / 2) + 0.5;
    ctx.moveTo(padL, y);
    ctx.lineTo(cssW - padR, y);
  }
  for (let col = 1; col < 4; col++) {
    const x = Math.round(padL + (plotW * col) / 4) + 0.5;
    ctx.moveTo(x, padT);
    ctx.lineTo(x, cssH - padB);
  }
  ctx.stroke();

  if (!buf || buf.count < 2) {
    ctx.fillStyle = 'rgba(148, 163, 184, 0.45)';
    ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillText(online ? 'Waiting for samples…' : 'Offline', padL + 2, padT + plotH / 2 + 3);
    ctx.restore();
    return;
  }

  const vBounds = computeBounds(buf, (k) => buf.getV(k), 0.2);
  const iBounds = computeBounds(buf, (k) => buf.getI(k), 0.1);

  const n = buf.count;
  const xStep = plotW / Math.max(1, buf.capacity - 1);
  const xStart = padL + (buf.capacity - n) * xStep;

  const yFor = (val, bounds) => {
    const norm = (val - bounds.min) / (bounds.max - bounds.min);
    return padT + plotH - Math.max(0, Math.min(1, norm)) * plotH;
  };

  // Translucent area under Voltage trace
  ctx.beginPath();
  for (let k = 0; k < n; k++) {
    const x = xStart + k * xStep;
    const y = yFor(buf.getV(k), vBounds);
    if (k === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.lineTo(xStart + (n - 1) * xStep, padT + plotH);
  ctx.lineTo(xStart, padT + plotH);
  ctx.closePath();
  const grad = ctx.createLinearGradient(0, padT, 0, padT + plotH);
  grad.addColorStop(0, `${accentColor}30`);
  grad.addColorStop(1, `${accentColor}04`);
  ctx.fillStyle = grad;
  ctx.fill();

  // Current trace (dashed or slightly thinner cool cyan)
  ctx.beginPath();
  ctx.strokeStyle = currentColor;
  ctx.lineWidth = 1.45;
  ctx.lineJoin = 'round';
  for (let k = 0; k < n; k++) {
    const x = xStart + k * xStep;
    const y = yFor(buf.getI(k), iBounds);
    if (k === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();

  // Voltage trace (crisp primary accent)
  ctx.beginPath();
  ctx.strokeStyle = accentColor;
  ctx.lineWidth = 1.85;
  ctx.lineJoin = 'round';
  for (let k = 0; k < n; k++) {
    const x = xStart + k * xStep;
    const y = yFor(buf.getV(k), vBounds);
    if (k === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();

  // Latest sample dots
  const lastX = xStart + (n - 1) * xStep;
  const lastVy = yFor(buf.getV(n - 1), vBounds);
  const lastIy = yFor(buf.getI(n - 1), iBounds);

  ctx.fillStyle = currentColor;
  ctx.beginPath();
  ctx.arc(lastX, lastIy, 2.2, 0, Math.PI * 2);
  ctx.fill();

  ctx.fillStyle = accentColor;
  ctx.beginPath();
  ctx.arc(lastX, lastVy, 2.6, 0, Math.PI * 2);
  ctx.fill();

  // Crisp legend & min/max scale header
  ctx.font = '600 10px ui-monospace, Menlo, Consolas, monospace';
  ctx.fillStyle = accentColor;
  ctx.fillText(`V ${vBounds.lo.toFixed(2)}–${vBounds.hi.toFixed(2)}V`, padL + 2, 11);

  const iText = `I ${iBounds.lo.toFixed(2)}–${iBounds.hi.toFixed(2)}A`;
  const iWidth = ctx.measureText(iText).width;
  ctx.fillStyle = currentColor;
  ctx.fillText(iText, cssW - padR - iWidth - 2, 11);

  ctx.restore();
}
