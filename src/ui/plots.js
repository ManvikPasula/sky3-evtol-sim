// Canvas plotting for the Sky 3-1 simulator UI: fast live strip charts and static XY charts.
//
// Design notes
//  * Strip charts keep their samples in a fixed-capacity ring buffer (typed arrays, no per-sample
//    allocation). Telemetry arrives at 50 Hz (SPEC §0) and a chart window is typically 30–120 s, so
//    a chart holds a few thousand samples per series.
//  * Drawing decimates with per-pixel-column min/max buckets (the classic "M4"-style envelope):
//    for N samples and W columns the cost is O(N + W) and spikes are never lost, unlike naive
//    stride decimation. When N ≤ 1.5·W the raw polyline is drawn instead.
//  * Axis ticks use Heckbert's "nice numbers" (Graphics Gems, 1990): step ∈ {1, 2, 5}·10^k.
//  * Background bands show the flight phase of each sample (phaseColor), so the viewer can relate
//    a transient to takeoff / transition / cruise / landing at a glance.
//  * Pure helpers (niceTicks, RingBuffer, minMaxBuckets, visibleRange, phaseSegments, phaseColor)
//    have no DOM dependency and are unit-tested in tests/ui-plots.test.js. The chart factories touch
//    the DOM only when called.

import { escapeHtml } from './format.js';

// ------------------------------------------------------------------------------------------
// Phase colours (shared by charts, the phase table, the events log and the 3-D trail legend)

export const PHASE_COLORS = {
  idle: '#64748b',
  takeoff: '#22c55e',
  hover: '#14b8a6',
  front: '#f59e0b',
  cruise: '#3b82f6',
  loiter: '#6366f1',
  back: '#d946ef',
  land: '#ec4899',
  landed: '#475569',
  manual: '#eab308',
  crash: '#ef4444',
  other: '#94a3b8',
};

/** Map a phase / mode string from the controller to a colour by keyword. */
export function phaseColor(phase) {
  const p = String(phase || '').toLowerCase();
  if (!p) return PHASE_COLORS.other;
  if (p.includes('crash') || p.includes('fail') || p.includes('abort')) return PHASE_COLORS.crash;
  if (p.includes('landed') || p.includes('disarm') || p.includes('ground') || p === 'idle' || p.includes('pre')) {
    return p === 'idle' ? PHASE_COLORS.idle : PHASE_COLORS.landed;
  }
  if (p.includes('back')) return PHASE_COLORS.back;
  if (p.includes('front') || p.includes('transition') || p === 'trans') return PHASE_COLORS.front;
  if (p.includes('takeoff') || p.includes('climb')) return PHASE_COLORS.takeoff;
  if (p.includes('land') || p.includes('descent')) return PHASE_COLORS.land;
  if (p.includes('loiter') || p.includes('orbit')) return PHASE_COLORS.loiter;
  if (p.includes('cruise') || p === 'fw' || p.includes('fixed')) return PHASE_COLORS.cruise;
  if (p.includes('hover') || p === 'mc' || p.includes('hold') || p.includes('goto')) return PHASE_COLORS.hover;
  if (p.includes('manual')) return PHASE_COLORS.manual;
  return PHASE_COLORS.other;
}

/** '#rrggbb' + alpha → 'rgba(r,g,b,a)'. Accepts 'rgb(...)'/named colours unchanged. */
export function colorWithAlpha(hex, a) {
  if (typeof hex !== 'string' || hex[0] !== '#') return hex;
  let h = hex.slice(1);
  if (h.length === 3) h = h.split('').map((c) => c + c).join('');
  const n = parseInt(h, 16);
  return `rgba(${(n >> 16) & 255},${(n >> 8) & 255},${n & 255},${a})`;
}

// ------------------------------------------------------------------------------------------
// Nice axis ticks (Heckbert 1990)

export function niceNum(range, round) {
  if (!(range > 0) || !Number.isFinite(range)) return 1;
  const exp = Math.floor(Math.log10(range));
  const f = range / 10 ** exp;
  let nf;
  if (round) nf = f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10;
  else nf = f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10;
  return nf * 10 ** exp;
}

/**
 * Loose labelling: returns { min, max, step, ticks } where min ≤ lo, max ≥ hi, step = {1,2,5}·10^k
 * and the tick count is ≤ maxTicks + 1. Degenerate ranges are widened symmetrically.
 */
export function niceTicks(lo, hi, maxTicks = 6) {
  if (!Number.isFinite(lo) || !Number.isFinite(hi)) { lo = 0; hi = 1; }
  if (lo > hi) [lo, hi] = [hi, lo];
  if (hi - lo < 1e-12) {
    const d = Math.abs(lo) > 1e-9 ? Math.abs(lo) * 0.1 : 1;
    lo -= d; hi += d;
  }
  maxTicks = Math.max(2, maxTicks | 0);
  let step = niceNum(niceNum(hi - lo, false) / (maxTicks - 1), true);
  let min = Math.floor(lo / step) * step;
  let max = Math.ceil(hi / step) * step;
  // guarantee the tick-count contract (rare when the rounded step is slightly too small)
  while ((max - min) / step > maxTicks + 1e-9) {
    step = niceNum(step * 2, true); // 1→2, 2→5 (4 rounds to 5), 5→10
    min = Math.floor(lo / step) * step;
    max = Math.ceil(hi / step) * step;
  }
  const ticks = [];
  const n = Math.round((max - min) / step);
  const dec = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
  for (let i = 0; i <= n; i++) ticks.push(Number((min + i * step).toFixed(Math.min(dec + 1, 12))));
  return { min, max, step, ticks };
}

/** Tick label with just enough decimals for the step. */
export function tickLabel(v, step) {
  const dec = step >= 1 ? 0 : Math.min(6, Math.ceil(-Math.log10(step) - 1e-9));
  const s = v.toFixed(dec);
  return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;
}

// ------------------------------------------------------------------------------------------
// Ring buffer of (t, values[nSeries], phase) samples

export class RingBuffer {
  constructor(capacity, nSeries) {
    this.cap = Math.max(2, capacity | 0);
    this.n = Math.max(0, nSeries | 0);
    this.t = new Float64Array(this.cap);
    this.data = new Float64Array(this.cap * Math.max(1, this.n));
    this.ph = new Int16Array(this.cap);
    this.phaseNames = [];
    this.phaseIds = new Map();
    this.clear();
  }
  clear() { this.start = 0; this.len = 0; }
  get length() { return this.len; }
  _phys(i) { const j = this.start + i; return j >= this.cap ? j - this.cap : j; }
  phaseId(name) {
    const key = name == null ? '' : String(name);
    let id = this.phaseIds.get(key);
    if (id === undefined) {
      id = this.phaseNames.length;
      this.phaseNames.push(key);
      this.phaseIds.set(key, id);
    }
    return id;
  }
  /**
   * Append a sample. `values` is an array-like in series order. If t goes backwards (sim reset)
   * the buffer is cleared first so that time stays monotonic (binary search relies on it).
   */
  push(t, values, phase) {
    if (this.len > 0 && t < this.t[this._phys(this.len - 1)]) this.clear();
    let j;
    if (this.len < this.cap) { j = this._phys(this.len); this.len++; }
    else { j = this.start; this.start = this.start + 1 === this.cap ? 0 : this.start + 1; }
    this.t[j] = t;
    for (let s = 0; s < this.n; s++) {
      const v = values ? values[s] : NaN;
      this.data[s * this.cap + j] = typeof v === 'number' ? v : NaN;
    }
    this.ph[j] = this.phaseId(phase);
  }
  time(i) { return this.t[this._phys(i)]; }
  value(s, i) { return this.data[s * this.cap + this._phys(i)]; }
  phase(i) { return this.phaseNames[this.ph[this._phys(i)]]; }
  lastTime() { return this.len ? this.time(this.len - 1) : NaN; }
  /** First logical index with time ≥ t (len if none). */
  lowerBound(t) {
    let lo = 0, hi = this.len;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.time(mid) < t) lo = mid + 1; else hi = mid;
    }
    return lo;
  }
  /** Index of the sample nearest to time t (−1 when empty). */
  nearest(t) {
    if (!this.len) return -1;
    const i = this.lowerBound(t);
    if (i <= 0) return 0;
    if (i >= this.len) return this.len - 1;
    return t - this.time(i - 1) <= this.time(i) - t ? i - 1 : i;
  }
}

/** min/max of the given series over samples with t ∈ [t0, t1]; NaNs ignored. */
export function visibleRange(buf, seriesIdx, t0, t1) {
  let min = Infinity, max = -Infinity;
  const i0 = buf.lowerBound(t0);
  for (let i = i0; i < buf.length; i++) {
    if (buf.time(i) > t1) break;
    for (const s of seriesIdx) {
      const v = buf.value(s, i);
      if (v < min) min = v;
      if (v > max) max = v;
    }
  }
  return { min, max };
}

/**
 * Per-column envelope of one series over [t0, t1] split into nBuckets equal time columns.
 * Returns Float64Array(4·nBuckets): [min, max, first, last] per bucket, NaN for empty buckets.
 * `out` may be passed to avoid allocation.
 */
export function minMaxBuckets(buf, s, t0, t1, nBuckets, out) {
  const n = Math.max(1, nBuckets | 0);
  if (!out || out.length < 4 * n) out = new Float64Array(4 * n);
  out.fill(NaN, 0, 4 * n);
  const span = t1 - t0;
  if (!(span > 0)) return out;
  const k = n / span;
  for (let i = buf.lowerBound(t0); i < buf.length; i++) {
    const t = buf.time(i);
    if (t > t1) break;
    const v = buf.value(s, i);
    if (v !== v) continue; // NaN
    let b = Math.floor((t - t0) * k);
    if (b >= n) b = n - 1;
    const o = 4 * b;
    if (out[o] !== out[o]) { out[o] = v; out[o + 1] = v; out[o + 2] = v; out[o + 3] = v; }
    else {
      if (v < out[o]) out[o] = v;
      if (v > out[o + 1]) out[o + 1] = v;
      out[o + 3] = v;
    }
  }
  return out;
}

/** Consecutive runs of identical phase within [t0, t1] → [{ t0, t1, phase }]. */
export function phaseSegments(buf, t0, t1) {
  const segs = [];
  let i = buf.lowerBound(t0);
  if (i > 0) i--; // include the sample just before t0 so the first band starts at the edge
  let cur = null;
  for (; i < buf.length; i++) {
    const t = buf.time(i);
    const ph = buf.phase(i);
    if (!cur || cur.phase !== ph) {
      if (cur) cur.t1 = t;
      cur = { t0: Math.max(t, t0), t1: t, phase: ph };
      segs.push(cur);
    } else cur.t1 = t;
    if (t > t1) break;
  }
  for (const s of segs) { s.t0 = Math.max(s.t0, t0); s.t1 = Math.min(s.t1, t1); }
  return segs.filter((s) => s.t1 > s.t0);
}

// ------------------------------------------------------------------------------------------
// Canvas helpers

const FONT = '11px ui-sans-serif, system-ui, -apple-system, "Segoe UI", Roboto, sans-serif';
const FONT_MONO = '10.5px ui-monospace, "SF Mono", Menlo, Consolas, monospace';
const THEME = {
  bg: '#0f141b', grid: 'rgba(148,163,184,0.12)', axis: 'rgba(148,163,184,0.45)',
  text: '#94a3b8', title: '#e2e8f0', cross: 'rgba(226,232,240,0.5)',
};

function setupCanvas(canvas) {
  const dpr = (typeof window !== 'undefined' && window.devicePixelRatio) || 1;
  const w = Math.max(10, canvas.clientWidth | 0);
  const h = Math.max(10, canvas.clientHeight | 0);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h, dpr };
}

// ------------------------------------------------------------------------------------------
// Strip chart

/**
 * createStripChart(canvas, {
 *   title, series: [{ key, label, color, unit, axis?: 'y'|'y2', width?, dash? }],
 *   window: seconds (default 60), yRange: 'auto' | [min, max], y2Range: 'auto' | [min,max],
 *   minSpan: smallest auto span (default 1e-3 of |value| or 1), capacity: samples (default 50 Hz · window · 1.3)
 *   showPhases: true
 * }) -> { push(t, values, phase), clear(), resize(), draw(), setWindow(s), buffer, series }
 * `values` is either an array in series order or an object keyed by series key.
 */
export function createStripChart(canvas, opts = {}) {
  const series = (opts.series || []).map((s, i) => ({ axis: 'y', width: 1.4, ...s, index: i }));
  if (canvas.setAttribute && opts.title) { canvas.setAttribute('role', 'img'); canvas.setAttribute('aria-label', `${opts.title} strip chart: ${series.map((x) => x.label || x.key).join(', ')}`); }
  let windowS = opts.window ?? 60;
  const cap = opts.capacity ?? Math.ceil(windowS * 50 * 1.3) + 16;
  const buf = new RingBuffer(cap, series.length);
  const tmp = new Float64Array(series.length);
  let buckets = null;
  let hoverX = null;
  let dirty = true;
  const yRange = opts.yRange ?? 'auto';
  const y2Range = opts.y2Range ?? 'auto';
  const hasY2 = series.some((s) => s.axis === 'y2');
  const ySeries = series.filter((s) => s.axis !== 'y2').map((s) => s.index);
  const y2Series = series.filter((s) => s.axis === 'y2').map((s) => s.index);
  const minSpan = opts.minSpan ?? 1;
  const minSpan2 = opts.minSpan2 ?? minSpan;

  function push(t, values, phase) {
    if (Array.isArray(values) || ArrayBuffer.isView(values)) buf.push(t, values, phase);
    else {
      for (let i = 0; i < series.length; i++) {
        const v = values ? values[series[i].key] : NaN;
        tmp[i] = typeof v === 'number' ? v : NaN;
      }
      buf.push(t, tmp, phase);
    }
    dirty = true;
  }

  function axisRange(spec, idx, t0, t1, span) {
    if (Array.isArray(spec)) return niceTicks(spec[0], spec[1], 5);
    let { min, max } = visibleRange(buf, idx, t0, t1);
    if (!Number.isFinite(min)) { min = 0; max = 1; }
    if (max - min < span) { const c = (max + min) / 2; min = c - span / 2; max = c + span / 2; }
    const pad = (max - min) * 0.08;
    return niceTicks(min - pad, max + pad, 5);
  }

  function draw() {
    if (!canvas.isConnected || canvas.clientWidth === 0) return;
    const { ctx, w, h } = setupCanvas(canvas);
    const L = 40, R = hasY2 ? 40 : 10, T = 20, B = 16;
    const pw = Math.max(10, w - L - R), ph = Math.max(10, h - T - B);
    ctx.fillStyle = THEME.bg;
    ctx.fillRect(0, 0, w, h);

    const tEnd = buf.length ? Math.max(buf.lastTime(), windowS) : windowS;
    const t1 = tEnd, t0 = t1 - windowS;
    const xOf = (t) => L + ((t - t0) / windowS) * pw;

    // phase bands
    if (opts.showPhases !== false && buf.length) {
      for (const seg of phaseSegments(buf, t0, t1)) {
        const x0 = xOf(seg.t0), x1 = xOf(seg.t1);
        const c = phaseColor(seg.phase);
        ctx.fillStyle = colorWithAlpha(c, 0.09);
        ctx.fillRect(x0, T, x1 - x0, ph);
        ctx.fillStyle = colorWithAlpha(c, 0.75);
        ctx.fillRect(x0, T, x1 - x0, 2);
      }
    }

    const ax = axisRange(yRange, ySeries, t0, t1, minSpan);
    const ax2 = hasY2 ? axisRange(y2Range, y2Series, t0, t1, minSpan2) : null;
    const yOf = (v, a) => T + ph - ((v - a.min) / (a.max - a.min)) * ph;

    // grid + y labels
    ctx.font = FONT_MONO;
    ctx.textBaseline = 'middle';
    ctx.lineWidth = 1;
    ctx.strokeStyle = THEME.grid;
    ctx.fillStyle = THEME.text;
    ctx.textAlign = 'right';
    for (const v of ax.ticks) {
      const y = Math.round(yOf(v, ax)) + 0.5;
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
      ctx.fillText(tickLabel(v, ax.step), L - 4, y);
    }
    if (ax2) {
      ctx.textAlign = 'left';
      for (const v of ax2.ticks) ctx.fillText(tickLabel(v, ax2.step), L + pw + 4, yOf(v, ax2));
    }
    // x ticks: absolute sim time
    const xt = niceTicks(t0, t1, Math.max(3, Math.floor(pw / 70)));
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (const tv of xt.ticks) {
      if (tv < t0 - 1e-9 || tv > t1 + 1e-9) continue;
      const x = Math.round(xOf(tv)) + 0.5;
      ctx.strokeStyle = THEME.grid;
      ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
      if (tv >= 0) ctx.fillText(`${tickLabel(tv, xt.step)}s`, x, T + ph + 3);
    }
    // frame
    ctx.strokeStyle = THEME.axis;
    ctx.strokeRect(L + 0.5, T + 0.5, pw - 1, ph - 1);

    // series
    ctx.save();
    ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
    const i0 = buf.lowerBound(t0);
    const nVis = buf.length - i0;
    const cols = Math.max(1, Math.floor(pw));
    for (const s of series) {
      const a = s.axis === 'y2' ? ax2 : ax;
      ctx.strokeStyle = s.color || '#e2e8f0';
      ctx.lineWidth = s.width;
      ctx.setLineDash(s.dash || []);
      ctx.beginPath();
      if (nVis <= cols * 1.5) {
        let pen = false;
        for (let i = i0; i < buf.length; i++) {
          const v = buf.value(s.index, i);
          if (v !== v) { pen = false; continue; }
          const x = xOf(buf.time(i)), y = yOf(v, a);
          if (pen) ctx.lineTo(x, y); else { ctx.moveTo(x, y); pen = true; }
        }
      } else {
        buckets = minMaxBuckets(buf, s.index, t0, t1, cols, buckets);
        let pen = false;
        for (let b = 0; b < cols; b++) {
          const o = 4 * b;
          if (buckets[o] !== buckets[o]) { pen = false; continue; }
          const x = L + b + 0.5;
          const yFirst = yOf(buckets[o + 2], a), yLast = yOf(buckets[o + 3], a);
          if (pen) ctx.lineTo(x, yFirst); else { ctx.moveTo(x, yFirst); pen = true; }
          ctx.lineTo(x, yOf(buckets[o], a));
          ctx.lineTo(x, yOf(buckets[o + 1], a));
          ctx.lineTo(x, yLast);
        }
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.restore();

    // hover crosshair
    let hi = buf.length - 1;
    if (hoverX != null && hoverX >= L && hoverX <= L + pw && buf.length) {
      const th = t0 + ((hoverX - L) / pw) * windowS;
      hi = buf.nearest(th);
      const x = Math.round(xOf(buf.time(hi))) + 0.5;
      ctx.strokeStyle = THEME.cross;
      ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
      ctx.fillStyle = THEME.title;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'bottom';
      ctx.font = FONT_MONO;
      const ptxt = buf.phase(hi);
      ctx.fillText(`t=${buf.time(hi).toFixed(2)}s${ptxt ? ' · ' + ptxt : ''}`, Math.min(Math.max(x, L + 60), L + pw - 60), T + ph - 2);
    }

    // title + legend with values
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'left';
    ctx.font = `600 ${FONT}`;
    ctx.fillStyle = THEME.title;
    let x = 6;
    if (opts.title) { ctx.fillText(opts.title, x, 10); x += ctx.measureText(opts.title).width + 12; }
    ctx.font = FONT_MONO;
    for (const s of series) {
      const v = hi >= 0 && buf.length ? buf.value(s.index, hi) : NaN;
      const dec = s.decimals ?? (Math.abs(v) >= 100 ? 0 : 1);
      const txt = `${s.label} ${Number.isFinite(v) ? v.toFixed(dec) : '—'}${s.unit ? ' ' + s.unit : ''}`;
      const tw = ctx.measureText(txt).width;
      if (x + tw + 14 > w) break;
      ctx.fillStyle = s.color;
      ctx.fillRect(x, 7, 8, 3);
      ctx.fillStyle = THEME.text;
      ctx.fillText(txt, x + 11, 10);
      x += tw + 20;
    }
    dirty = false;
  }

  const onMove = (e) => { const r = canvas.getBoundingClientRect(); hoverX = e.clientX - r.left; draw(); };
  const onLeave = () => { hoverX = null; draw(); };
  canvas.addEventListener('mousemove', onMove);
  canvas.addEventListener('mouseleave', onLeave);

  return {
    push,
    clear() { buf.clear(); dirty = true; },
    resize() { dirty = true; draw(); },
    draw,
    get dirty() { return dirty; },
    setWindow(s) { windowS = s; dirty = true; },
    get window() { return windowS; },
    buffer: buf,
    series,
    destroy() { canvas.removeEventListener('mousemove', onMove); canvas.removeEventListener('mouseleave', onLeave); },
  };
}

// ------------------------------------------------------------------------------------------
// Static XY chart (analysis tab)

/**
 * createXYChart(canvas, { title, xLabel, yLabel, legend: true, legendPos: 'tr'|'tl'|'br'|'bl' }) ->
 *   { setData(data), draw(), resize(), destroy() }
 * data = {
 *   series: [{ label, color, points: [[x, y], ...], kind: 'line'|'scatter', dash, width,
 *              hollow?: bool[] (per point, drawn as open circles), yUnit?, xUnit? }],
 *   markers: [{ x, y?, label, color }]        // vertical guide + dot + label
 *   lines:   [{ points: [[x,y],[x,y]], color, dash, label }]   // annotation segments
 *   heat:    { x: [], y: [], values: [[v]], color: (v, i, j) => css | null, label, unit }   // cell grid
 *   xRange?, yRange?: [min, max]
 * }
 * The parent element must be position:relative (a tooltip div is appended to it).
 */
export function createXYChart(canvas, opts = {}) {
  let data = { series: [] };
  let layout = null;
  const parent = canvas.parentElement;
  const tip = typeof document !== 'undefined' ? document.createElement('div') : null;
  if (tip && parent) {
    tip.className = 'chart-tip';
    tip.style.display = 'none';
    parent.appendChild(tip);
  }

  function extents() {
    let xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    const acc = (x, y) => {
      if (Number.isFinite(x)) { if (x < xmin) xmin = x; if (x > xmax) xmax = x; }
      if (Number.isFinite(y)) { if (y < ymin) ymin = y; if (y > ymax) ymax = y; }
    };
    for (const s of data.series || []) for (const p of s.points || []) acc(p[0], p[1]);
    for (const l of data.lines || []) for (const p of l.points || []) acc(p[0], p[1]);
    if (data.heat) {
      const hx = data.heat.x, hy = data.heat.y;
      if (hx?.length) { acc(hx[0], NaN); acc(hx[hx.length - 1], NaN); }
      if (hy?.length) { acc(NaN, hy[0]); acc(NaN, hy[hy.length - 1]); }
    }
    for (const m of data.markers || []) acc(m.x, m.y);
    if (!Number.isFinite(xmin)) { xmin = 0; xmax = 1; }
    if (!Number.isFinite(ymin)) { ymin = 0; ymax = 1; }
    return { xmin, xmax, ymin, ymax };
  }

  function draw() {
    if (!canvas.isConnected || canvas.clientWidth === 0) return;
    const { ctx, w, h } = setupCanvas(canvas);
    const L = 54, R = 14, T = opts.title ? 26 : 12, B = 38;
    const pw = Math.max(10, w - L - R), ph = Math.max(10, h - T - B);
    ctx.fillStyle = THEME.bg;
    ctx.fillRect(0, 0, w, h);
    const e = extents();
    const xr = data.xRange || [e.xmin, e.xmax];
    const yr = data.yRange || [e.ymin, e.ymax + (e.ymax - e.ymin) * 0.06];
    const xt = niceTicks(xr[0], xr[1], Math.max(4, Math.floor(pw / 70)));
    const yt = niceTicks(yr[0], yr[1], Math.max(4, Math.floor(ph / 40)));
    if (data.xRange) { xt.min = xr[0]; xt.max = xr[1]; xt.ticks = xt.ticks.filter((v) => v >= xr[0] - 1e-9 && v <= xr[1] + 1e-9); }
    if (data.yRange) { yt.min = yr[0]; yt.max = yr[1]; yt.ticks = yt.ticks.filter((v) => v >= yr[0] - 1e-9 && v <= yr[1] + 1e-9); }
    const xOf = (x) => L + ((x - xt.min) / (xt.max - xt.min)) * pw;
    const yOf = (y) => T + ph - ((y - yt.min) / (yt.max - yt.min)) * ph;
    layout = { L, T, pw, ph, xOf, yOf, xt, yt };

    // heat cells
    if (data.heat && data.heat.x?.length && data.heat.y?.length) {
      const { x: hx, y: hy, values, color } = data.heat;
      const edges = (arr) => {
        const ed = new Array(arr.length + 1);
        for (let i = 0; i <= arr.length; i++) {
          if (i === 0) ed[i] = arr[0] - (arr.length > 1 ? (arr[1] - arr[0]) / 2 : 0.5);
          else if (i === arr.length) ed[i] = arr[i - 1] + (arr.length > 1 ? (arr[i - 1] - arr[i - 2]) / 2 : 0.5);
          else ed[i] = (arr[i - 1] + arr[i]) / 2;
        }
        return ed;
      };
      const ex = edges(hx), ey = edges(hy);
      for (let i = 0; i < hx.length; i++) {
        for (let j = 0; j < hy.length; j++) {
          const v = values?.[i]?.[j];
          const c = color ? color(v, i, j) : null;
          if (!c) continue;
          ctx.fillStyle = c;
          const x0 = xOf(ex[i]), x1 = xOf(ex[i + 1]), y0 = yOf(ey[j + 1]), y1 = yOf(ey[j]);
          ctx.fillRect(Math.floor(x0), Math.floor(y0), Math.ceil(x1 - x0) + 0.5, Math.ceil(y1 - y0) + 0.5);
        }
      }
    }

    // grid
    ctx.lineWidth = 1;
    ctx.font = FONT_MONO;
    ctx.fillStyle = THEME.text;
    ctx.strokeStyle = THEME.grid;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of yt.ticks) {
      const y = Math.round(yOf(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
      ctx.fillText(tickLabel(v, yt.step), L - 5, y);
    }
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (const v of xt.ticks) {
      const x = Math.round(xOf(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
      ctx.fillText(tickLabel(v, xt.step), x, T + ph + 4);
    }
    ctx.strokeStyle = THEME.axis;
    ctx.strokeRect(L + 0.5, T + 0.5, pw - 1, ph - 1);
    // axis labels
    ctx.font = FONT;
    ctx.fillStyle = THEME.text;
    if (opts.xLabel) ctx.fillText(opts.xLabel, L + pw / 2, T + ph + 20);
    if (opts.yLabel) {
      ctx.save();
      ctx.translate(12, T + ph / 2);
      ctx.rotate(-Math.PI / 2);
      ctx.textBaseline = 'middle';
      ctx.fillText(opts.yLabel, 0, 0);
      ctx.restore();
    }
    if (opts.title) {
      ctx.font = `600 ${FONT}`;
      ctx.fillStyle = THEME.title;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(opts.title, L, 13);
    }

    ctx.save();
    ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
    // annotation lines
    for (const l of data.lines || []) {
      if (!l.points || l.points.length < 2) continue;
      ctx.strokeStyle = l.color || THEME.axis;
      ctx.lineWidth = l.width || 1;
      ctx.setLineDash(l.dash || [4, 4]);
      ctx.beginPath();
      l.points.forEach((p, i) => (i ? ctx.lineTo(xOf(p[0]), yOf(p[1])) : ctx.moveTo(xOf(p[0]), yOf(p[1]))));
      ctx.stroke();
    }
    ctx.setLineDash([]);
    // series
    for (const s of data.series || []) {
      const pts = s.points || [];
      ctx.strokeStyle = s.color || '#e2e8f0';
      ctx.fillStyle = s.color || '#e2e8f0';
      ctx.lineWidth = s.width || 2;
      if (s.kind !== 'scatter') {
        ctx.setLineDash(s.dash || []);
        ctx.beginPath();
        let pen = false;
        for (const p of pts) {
          if (!Number.isFinite(p[0]) || !Number.isFinite(p[1])) { pen = false; continue; }
          if (pen) ctx.lineTo(xOf(p[0]), yOf(p[1])); else { ctx.moveTo(xOf(p[0]), yOf(p[1])); pen = true; }
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }
      if (s.kind === 'scatter' || s.dots) {
        pts.forEach((p, i) => {
          if (!Number.isFinite(p[0]) || !Number.isFinite(p[1])) return;
          ctx.beginPath();
          ctx.arc(xOf(p[0]), yOf(p[1]), s.radius || 3, 0, Math.PI * 2);
          if (s.hollow?.[i]) { ctx.lineWidth = 1.2; ctx.stroke(); } else ctx.fill();
        });
      }
    }
    // markers
    for (const m of data.markers || []) {
      const x = xOf(m.x);
      ctx.strokeStyle = m.color || THEME.title;
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
      ctx.setLineDash([]);
      if (Number.isFinite(m.y)) {
        ctx.fillStyle = m.color || THEME.title;
        ctx.beginPath(); ctx.arc(x, yOf(m.y), 4.5, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = THEME.bg; ctx.lineWidth = 1.5; ctx.stroke();
      }
    }
    ctx.restore();
    // marker labels (outside clip so they can sit on top edge)
    ctx.font = FONT_MONO;
    ctx.textBaseline = 'top';
    let lane = 0;
    for (const m of data.markers || []) {
      if (!m.label) continue;
      const x = xOf(m.x);
      ctx.fillStyle = m.color || THEME.title;
      ctx.textAlign = x > L + pw - 80 ? 'right' : 'left';
      ctx.fillText(m.label, x + (ctx.textAlign === 'left' ? 4 : -4), T + 4 + 13 * (lane++ % 5));
    }
    // legend (top-right inside plot)
    if (opts.legend !== false) {
      const items = (data.series || []).filter((s) => s.label && !s.noLegend);
      if (data.heat?.legend) items.push(...data.heat.legend);
      if (items.length) {
        ctx.font = FONT;
        const lw = Math.max(...items.map((s) => ctx.measureText(s.label).width)) + 30;
        const lh = items.length * 15 + 8;
        // opts.legendPos: 'tr' (default) | 'tl' | 'br' | 'bl'
        const pos = data.legendPos || opts.legendPos || 'tr';
        const lx = pos[1] === 'l' ? L + 8 : L + pw - lw - 8;
        const ly = pos[0] === 'b' ? T + ph - lh - 8 : T + 8 + (data.markers?.some((m) => m.label) ? 40 : 0);
        ctx.fillStyle = 'rgba(15,20,27,0.85)';
        ctx.fillRect(lx, ly, lw, lh);
        ctx.strokeStyle = THEME.grid;
        ctx.strokeRect(lx + 0.5, ly + 0.5, lw - 1, lh - 1);
        ctx.textAlign = 'left';
        ctx.textBaseline = 'middle';
        items.forEach((s, i) => {
          const y = ly + 11 + i * 15;
          ctx.fillStyle = s.color || THEME.title;
          if (s.kind === 'scatter' || s.swatch === 'box') ctx.fillRect(lx + 7, y - 4, 12, 8);
          else ctx.fillRect(lx + 6, y - 1, 14, 3);
          ctx.fillStyle = THEME.title;
          ctx.fillText(s.label, lx + 24, y);
        });
      }
    }
  }

  function onMove(ev) {
    if (!layout || !tip) return;
    const r = canvas.getBoundingClientRect();
    const mx = ev.clientX - r.left, my = ev.clientY - r.top;
    const { L, T, pw, ph, xOf, yOf } = layout;
    if (mx < L || mx > L + pw || my < T || my > T + ph) { tip.style.display = 'none'; return; }
    let best = null, bestD = 28 * 28;
    for (const s of data.series || []) {
      if (s.noTip) continue;
      (s.points || []).forEach((p, i) => {
        const dx = xOf(p[0]) - mx, dy = yOf(p[1]) - my;
        const d = dx * dx + dy * dy;
        if (d < bestD) { bestD = d; best = { s, p, i }; }
      });
    }
    let html = null;
    if (best) {
      const fx = opts.formatX || ((x) => x.toFixed(1));
      const fy = opts.formatY || ((y) => y.toFixed(1));
      const extra = best.s.tips?.[best.i] ? `<div class="tip-extra">${escapeHtml(best.s.tips[best.i])}</div>` : '';
      html = `<b style="color:${best.s.color}">${escapeHtml(best.s.label || '')}</b><br>${escapeHtml(opts.xName || 'x')}: ${fx(best.p[0])}<br>${escapeHtml(opts.yName || 'y')}: ${fy(best.p[1])}${extra}`;
    } else if (data.heat && data.heat.tip) {
      const xv = layout.xt.min + ((mx - L) / pw) * (layout.xt.max - layout.xt.min);
      const yv = layout.yt.min + ((T + ph - my) / ph) * (layout.yt.max - layout.yt.min);
      const near = (arr, v) => arr.reduce((bi, a, i) => (Math.abs(a - v) < Math.abs(arr[bi] - v) ? i : bi), 0);
      const i = near(data.heat.x, xv), j = near(data.heat.y, yv);
      html = data.heat.tip(i, j);
    }
    if (!html) { tip.style.display = 'none'; return; }
    tip.innerHTML = html;
    tip.style.display = 'block';
    const pr = parent.getBoundingClientRect();
    const ox = r.left - pr.left, oy = r.top - pr.top;
    const tx = mx + ox + 14, ty = my + oy + 10;
    tip.style.left = `${Math.min(tx, ox + r.width - 170)}px`;
    tip.style.top = `${Math.min(ty, oy + r.height - 70)}px`;
  }
  const onLeave = () => { if (tip) tip.style.display = 'none'; };
  canvas.addEventListener('mousemove', onMove);
  canvas.addEventListener('mouseleave', onLeave);

  return {
    setData(d) { data = d || { series: [] }; draw(); },
    draw,
    resize() { draw(); },
    destroy() {
      canvas.removeEventListener('mousemove', onMove);
      canvas.removeEventListener('mouseleave', onLeave);
      tip?.remove();
    },
  };
}
