// UI formatting and small data-shaping helpers (pure functions, no DOM).
//
// Everything in the simulator core is SI (m, kg, s, N, rad, W, V, A — see docs/SPEC.md §0).
// This module is the single place where the UI converts SI values into engineering display
// units and back:
//   speed      m/s  -> km/h (×3.6), kt (÷0.514444)
//   angle      rad  -> deg (×180/π)
//   power      W    -> W / kW (auto)
//   energy     J    -> Wh (÷3600)
//   loading    N/m² (also kg/m² = N/m² ÷ g0 for the wing/disk loading readouts)
// Formatting conventions: non-finite values render as an em dash, −0 renders as 0, and numbers
// use a fixed number of decimals so that readouts do not jitter in width.
//
// Also contains: unit conversion descriptors for schema-driven inputs (unitConversion), telemetry
// flattening + CSV export (flattenFrame, framesToCSV), URL hash helpers (parseHash/buildHash) and
// HTML escaping. All of these are exercised by tests/ui-format.test.js.

import { G0, RAD, DEG } from '../core/math.js';

export const MS_TO_KMH = 3.6;
export const KT = 0.514444;            // m/s per knot
export const DASH = '\u2014';

const isNum = (x) => typeof x === 'number' && Number.isFinite(x);

/** Fixed-decimals formatting. Non-finite → '—'. Avoids '-0.0'. */
export function fmt(x, digits = 1) {
  if (!isNum(x)) return DASH;
  const s = x.toFixed(digits);
  // toFixed(-0.04, 1) === '-0.0' → strip the sign when the rounded value is zero
  return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;
}

/** Signed fixed formatting: '+1.2', '−0.5' (true minus sign), '0.0'. */
export function fmtSigned(x, digits = 1) {
  if (!isNum(x)) return DASH;
  const s = fmt(Math.abs(x), digits);
  if (Number(s) === 0) return s;
  return (x > 0 ? '+' : '\u2212') + s;
}

/** Integer with thin-space thousands separators: 12 345. */
export function fmtInt(x) {
  if (!isNum(x)) return DASH;
  const n = Math.round(x);
  const neg = n < 0;
  const digits = String(Math.abs(n)).replace(/\B(?=(\d{3})+(?!\d))/g, '\u2009');
  return (neg ? '-' : '') + digits;
}

export function fmtUnit(x, unit, digits = 1) {
  const s = fmt(x, digits);
  return s === DASH || !unit ? s : `${s} ${unit}`;
}

/** Airspeed etc.: unit 'm/s' (default), 'km/h' or 'kt'. */
export function fmtSpeed(ms, unit = 'm/s', digits = 1) {
  if (!isNum(ms)) return DASH;
  const v = unit === 'km/h' ? ms * MS_TO_KMH : unit === 'kt' ? ms / KT : ms;
  return fmtUnit(v, unit, digits);
}

/** Angle in rad → '12.3°'. */
export function fmtAngle(rad, digits = 1) {
  if (!isNum(rad)) return DASH;
  return `${fmt(rad * RAD, digits)}\u00b0`;
}

/** Power in W → '850 W' or '1.25 kW' (auto-switch at 10 kW for 2-decimal kW below that?). */
export function fmtPower(W, digits) {
  if (!isNum(W)) return DASH;
  const a = Math.abs(W);
  if (a >= 1000) return `${fmt(W / 1000, digits ?? 2)} kW`;
  return `${fmt(W, digits ?? 0)} W`;
}

export function fmtEnergy(Wh, digits = 1) {
  return fmtUnit(Wh, 'Wh', digits);
}

/** Mass in kg → '8.20 kg', below 1 kg → '850 g'. */
export function fmtMass(kg, digits = 2) {
  if (!isNum(kg)) return DASH;
  if (Math.abs(kg) < 1) return `${fmt(kg * 1000, 0)} g`;
  return `${fmt(kg, digits)} kg`;
}

/** Fraction 0..1 → '45.0 %'. */
export function fmtPercent(frac, digits = 1) {
  if (!isNum(frac)) return DASH;
  return `${fmt(frac * 100, digits)} %`;
}

/** Sim clock: seconds → 'm:ss.s' (or 'h:mm:ss' beyond an hour). Negative clamps to 0. */
export function fmtTime(s, digits = 1) {
  if (!isNum(s)) return DASH;
  s = Math.max(0, s);
  if (s >= 3600) {
    const h = Math.floor(s / 3600);
    const m = Math.floor((s - h * 3600) / 60);
    const sec = Math.floor(s - h * 3600 - m * 60);
    return `${h}:${String(m).padStart(2, '0')}:${String(sec).padStart(2, '0')}`;
  }
  // round first so that 59.96 s → '1:00.0' and not '0:60.0'
  const p = 10 ** digits;
  const r = Math.round(s * p) / p;
  const m = Math.floor(r / 60);
  const sec = r - m * 60;
  const secStr = sec.toFixed(digits).padStart(digits > 0 ? 3 + digits : 2, '0');
  return `${m}:${secStr}`;
}

/** Duration in seconds → '12.5 min' (≥ 120 s) or '45.0 s'. */
export function fmtDuration(s, digits = 1) {
  if (!isNum(s)) return DASH;
  return Math.abs(s) >= 120 ? `${fmt(s / 60, digits)} min` : `${fmt(s, digits)} s`;
}

/** Distance: < 1 km in m, else km. */
export function fmtDistance(m) {
  if (!isNum(m)) return DASH;
  return Math.abs(m) >= 1000 ? `${fmt(m / 1000, 2)} km` : `${fmt(m, 0)} m`;
}

const SI_PREFIX = [
  [1e9, 'G'], [1e6, 'M'], [1e3, 'k'], [1, ''], [1e-3, 'm'], [1e-6, '\u00b5'], [1e-9, 'n'],
];
/** SI-prefixed value with 3 significant digits: fmtSI(0.0123,'A') → '12.3 mA'. */
export function fmtSI(x, unit = '', sig = 3) {
  if (!isNum(x)) return DASH;
  if (x === 0) return `0 ${unit}`.trim();
  const a = Math.abs(x);
  let [f, p] = SI_PREFIX[SI_PREFIX.length - 1];
  for (const [ff, pp] of SI_PREFIX) if (a >= ff * 0.9995) { f = ff; p = pp; break; }
  let v = x / f;
  // significant digits → decimals
  const intDigits = Math.max(1, Math.floor(Math.log10(Math.abs(v))) + 1);
  const dec = Math.max(0, sig - intDigits);
  return `${v.toFixed(dec)} ${p}${unit}`.trim();
}

/** Wing / disk loading N/m² with kg/m² companion: '115 N/m² (11.7 kg/m²)'. */
export function fmtLoading(Nm2) {
  if (!isNum(Nm2)) return DASH;
  return `${fmt(Nm2, 0)} N/m\u00b2 (${fmt(Nm2 / G0, 1)} kg/m\u00b2)`;
}

/** Compass heading (rad, 0 = North, clockwise) → '045°'. */
export function fmtHeading(rad) {
  if (!isNum(rad)) return DASH;
  let d = Math.round(rad * RAD) % 360;
  if (d < 0) d += 360;
  return `${String(d).padStart(3, '0')}\u00b0`;
}

// ------------------------------------------------------------------------------------------
// Unit conversion descriptors for schema-driven inputs.
// The vehicle params store SI values. When a PARAM_SCHEMA entry declares an SI unit that is
// awkward to edit (rad, rad/s) the editor shows degrees instead; every other unit is shown as
// stored. min/max/step are converted with the same factor.
const CONVERSIONS = {
  rad: { label: 'deg', factor: RAD },
  'rad/s': { label: 'deg/s', factor: RAD },
  'rad/s2': { label: 'deg/s\u00b2', factor: RAD },
  'rad/s²': { label: 'deg/s\u00b2', factor: RAD },
};
export function unitConversion(unit) {
  const c = CONVERSIONS[unit];
  if (!c) {
    return { label: unit || '', factor: 1, toDisplay: (v) => v, fromDisplay: (v) => v };
  }
  const f = c.factor;
  return { label: c.label, factor: f, toDisplay: (v) => v * f, fromDisplay: (v) => v / f };
}

/** Decimal places implied by an input step (0.05 → 2, 10 → 0, 1e-4 → 4). */
export function decimalsForStep(step) {
  if (!isNum(step) || step <= 0) return 3;
  if (step >= 1) return 0;
  return Math.min(6, Math.max(0, Math.ceil(-Math.log10(step) - 1e-9)));
}

/** Round a value to the precision of `step` (avoids 0.30000000000000004 in inputs). */
export function roundToStep(v, step) {
  if (!isNum(v)) return v;
  const d = decimalsForStep(step);
  return Number(v.toFixed(d));
}

// ------------------------------------------------------------------------------------------
// Telemetry → CSV

/**
 * Flatten one TelemetryFrame into [name, value] pairs, preserving key order.
 *   scalars            → name
 *   numeric arrays     → name_0, name_1 …
 *   arrays of objects  → name0_field … (e.g. rotors0_rpm)
 *   plain objects      → name_field
 * Strings/booleans are kept (booleans as 0/1). Functions are skipped.
 */
export function flattenFrame(frame, prefix = '', out = []) {
  for (const k of Object.keys(frame)) {
    const v = frame[k];
    const name = prefix ? `${prefix}_${k}` : k;
    if (v == null) { out.push([name, '']); continue; }
    if (typeof v === 'function') continue;
    if (typeof v === 'number' || typeof v === 'string') out.push([name, v]);
    else if (typeof v === 'boolean') out.push([name, v ? 1 : 0]);
    else if (Array.isArray(v) || ArrayBuffer.isView(v)) {
      for (let i = 0; i < v.length; i++) {
        const e = v[i];
        if (e !== null && typeof e === 'object' && !ArrayBuffer.isView(e) && !Array.isArray(e)) {
          flattenFrame(e, `${name}${i}`, out);
        } else if (Array.isArray(e) || ArrayBuffer.isView(e)) {
          for (let j = 0; j < e.length; j++) out.push([`${name}_${i}_${j}`, e[j]]);
        } else {
          out.push([`${name}_${i}`, typeof e === 'boolean' ? (e ? 1 : 0) : e]);
        }
      }
    } else if (typeof v === 'object') flattenFrame(v, name, out);
  }
  return out;
}

export function csvEscape(v) {
  if (v == null) return '';
  if (typeof v === 'number') {
    if (!Number.isFinite(v)) return '';
    if (Number.isInteger(v)) return String(v);
    // 7 significant digits is enough for telemetry; trims float noise
    return String(Number(v.toPrecision(7)));
  }
  const s = String(v);
  return /[",\n\r]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
}

/**
 * Frames → CSV text. Columns are the union of flattened keys in first-seen order, so frames whose
 * rotor count differs still export correctly (missing cells are blank).
 * opts.columns: optional explicit column list. opts.angleDeg: also add *_deg columns? (no — the
 * export stays SI; a header comment documents units.)
 */
export function framesToCSV(frames, opts = {}) {
  const colIndex = new Map();
  const rows = [];
  const fixed = Array.isArray(opts.columns) ? opts.columns : null;
  if (fixed) fixed.forEach((c, i) => colIndex.set(c, i));
  for (const f of frames) {
    const flat = flattenFrame(f);
    const row = [];
    for (const [k, v] of flat) {
      let idx = colIndex.get(k);
      if (idx === undefined) {
        if (fixed) continue;
        idx = colIndex.size;
        colIndex.set(k, idx);
      }
      row[idx] = v;
    }
    rows.push(row);
  }
  const cols = [...colIndex.keys()];
  const lines = [];
  if (opts.comment) lines.push(`# ${opts.comment}`);
  lines.push(cols.map(csvEscape).join(','));
  for (const r of rows) {
    const cells = new Array(cols.length);
    for (let i = 0; i < cols.length; i++) cells[i] = csvEscape(r[i]);
    lines.push(cells.join(','));
  }
  return lines.join('\n') + '\n';
}

/** Minimal CSV parser for round-trip tests (handles quoted fields). Returns array of rows. */
export function parseCSV(text) {
  const rows = [];
  let row = [], cell = '', i = 0, q = false;
  while (i < text.length) {
    const c = text[i];
    if (q) {
      if (c === '"') {
        if (text[i + 1] === '"') { cell += '"'; i += 2; continue; }
        q = false; i++; continue;
      }
      cell += c; i++; continue;
    }
    if (c === '"') { q = true; i++; continue; }
    if (c === ',') { row.push(cell); cell = ''; i++; continue; }
    if (c === '\n' || c === '\r') {
      if (c === '\r' && text[i + 1] === '\n') i++;
      row.push(cell); rows.push(row); row = []; cell = ''; i++; continue;
    }
    cell += c; i++;
  }
  if (cell !== '' || row.length) { row.push(cell); rows.push(row); }
  return rows;
}

// ------------------------------------------------------------------------------------------
// URL hash state:  #preset=tilt-2p2&view=analysis

export function parseHash(hash) {
  const s = String(hash || '').replace(/^#/, '');
  const out = {};
  if (!s) return out;
  for (const part of s.split('&')) {
    if (!part) continue;
    const eq = part.indexOf('=');
    const k = decodeURIComponent(eq < 0 ? part : part.slice(0, eq));
    const v = eq < 0 ? '' : decodeURIComponent(part.slice(eq + 1).replace(/\+/g, ' '));
    if (k) out[k] = v;
  }
  return out;
}

export function buildHash(obj) {
  const parts = [];
  for (const [k, v] of Object.entries(obj)) {
    if (v === undefined || v === null || v === '') continue;
    parts.push(`${encodeURIComponent(k)}=${encodeURIComponent(String(v))}`);
  }
  return parts.length ? `#${parts.join('&')}` : '';
}

const HTML_ESC = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };
export function escapeHtml(s) {
  return String(s ?? '').replace(/[&<>"']/g, (c) => HTML_ESC[c]);
}

/** Convert deg ↔ rad helpers re-exported for UI code convenience. */
export const toDeg = (rad) => rad * RAD;
export const toRad = (deg) => deg * DEG;

// ------------------------------------------------------------------------------------------
// Live phase / energy table
//
// The real Simulator.summary() closes the current phase as a side effect, so the UI must not call
// it while a run is in progress. Instead the phase table is accumulated from the 50 Hz telemetry
// frames. Per phase:
//   energyWh   = usedWh(end) − usedWh(start)                  (battery energy drawn, incl. avionics)
//   avgPowerW  = time-weighted mean of Pbus (trapezoidal over frame intervals)
//   distance   = ground-track path length Σ |Δ(x,y)|           (not the straight-line displacement)
//   altLoss    = altStart − min(alt)  ≥ 0,  altGain = max(alt) − altStart ≥ 0
// A phase starts at the first frame carrying its name; the boundary interval between the last frame
// of phase A and the first frame of phase B is attributed to B (so energies add up to the total).

const _hyp2 = (a, b) => Math.hypot(a, b);

/** Incremental phase statistics from TelemetryFrames. */
export function createPhaseAccumulator() {
  const closed = [];
  let cur = null;
  let prev = null;
  function open(f) {
    const pf = prev || f;
    cur = {
      name: f.phase ?? f.mode ?? '?', t0: pf.t, t1: f.t, duration: 0,
      energyWh: 0, avgPowerW: 0, peakPowerW: 0, distance: 0,
      altStart: pf.alt, altEnd: f.alt, altMin: Math.min(pf.alt, f.alt), altMax: Math.max(pf.alt, f.alt), altLoss: 0, altGain: 0,
      maxPitchDeg: 0, maxRollDeg: 0, vMax: 0,
      _w0: pf.usedWh ?? 0, _pInt: 0,
    };
  }
  function close() {
    if (cur) closed.push(cur);
    cur = null;
  }
  return {
    push(f) {
      if (!f) return;
      if (prev && f.t < prev.t) { this.reset(); }
      const name = f.phase ?? f.mode ?? '?';
      if (!cur || cur.name !== name) { close(); open(f); }
      const c = cur;
      if (prev && f.t > prev.t) {
        const dt = f.t - prev.t;
        c._pInt += 0.5 * ((prev.Pbus || 0) + (f.Pbus || 0)) * dt;
        if (f.pos && prev.pos) c.distance += _hyp2(f.pos[0] - prev.pos[0], f.pos[1] - prev.pos[1]);
      }
      c.t1 = f.t;
      c.duration = c.t1 - c.t0;
      c.energyWh = (f.usedWh ?? 0) - c._w0;
      c.avgPowerW = c.duration > 0 ? c._pInt / c.duration : (f.Pbus || 0);
      if (f.Pbus > c.peakPowerW) c.peakPowerW = f.Pbus;
      c.altEnd = f.alt;
      if (f.alt < c.altMin) c.altMin = f.alt;
      if (f.alt > c.altMax) c.altMax = f.alt;
      c.altLoss = Math.max(0, c.altStart - c.altMin);
      c.altGain = Math.max(0, c.altMax - c.altStart);
      if (f.euler) {
        const r = Math.abs(f.euler[0]), p = Math.abs(f.euler[1]);
        if (r > c.maxRollDeg) c.maxRollDeg = r;
        if (p > c.maxPitchDeg) c.maxPitchDeg = p;
      }
      if (f.airspeed > c.vMax) c.vMax = f.airspeed;
      prev = f;
    },
    /** Copies of all phases (closed + current), internal fields stripped. */
    rows() {
      const all = cur ? [...closed, cur] : closed.slice();
      return all.map(({ _w0, _pInt, ...r }) => r);
    },
    get current() { return cur ? cur.name : null; },
    reset() { closed.length = 0; cur = null; prev = null; },
  };
}

/** Phase rows + totals for a whole frame array (non-mutating; used for mock summaries and exports). */
export function summarizeFrames(frames) {
  const acc = createPhaseAccumulator();
  for (const f of frames) acc.push(f);
  const phases = acc.rows();
  const last = frames[frames.length - 1];
  const first = frames[0];
  return {
    phases,
    totals: {
      time: last ? last.t - first.t : 0,
      energyWh: last ? (last.usedWh ?? 0) - (first.usedWh ?? 0) : 0,
      distance: phases.reduce((a, p) => a + p.distance, 0),
      peakPowerW: phases.reduce((a, p) => Math.max(a, p.peakPowerW), 0),
    },
  };
}

// ------------------------------------------------------------------------------------------
// Simulator events → human-readable log lines
//
// Real controller/simulator events are { t, type, ...fields } (src/control/controller.js,
// src/sim/simulator.js); mock events may carry a ready-made `text`. Levels drive the colour.

const MODE_NAMES = {
  ground: 'on ground', spinup: 'spin-up', takeoff: 'take-off', hover: 'hover', front: 'front transition',
  fw: 'fixed-wing', back: 'back transition', land: 'landing', landed: 'landed',
};
export function modeName(m) { return MODE_NAMES[m] || String(m ?? ''); }

export function describeEvent(e) {
  if (!e) return { text: '', level: 'info' };
  const f1 = (x) => (isNum(x) ? x.toFixed(1) : DASH);
  const f2 = (x) => (isNum(x) ? x.toFixed(2) : DASH);
  switch (e.type) {
    case 'mode': return { text: `Mode: ${modeName(e.from)} → ${modeName(e.to)}`, level: 'phase' };
    case 'takeoff-complete': return { text: 'Take-off complete, holding hover', level: 'success' };
    case 'front-transition-start': return { text: 'Front transition started', level: 'phase' };
    case 'front-transition-abort': return { text: `Front transition aborted (${e.reason ?? 'unknown'})`, level: 'warn' };
    case 'fw-mode': return { text: `Wing-borne at ${f1(e.V)} m/s${isNum(e.altLoss) ? `, altitude change ${fmtSigned(-e.altLoss, 1)} m` : ''}`, level: 'success' };
    case 'back-transition-start': return { text: `Back transition started${isNum(e.V) ? ` from ${f1(e.V)} m/s` : ''}`, level: 'phase' };
    case 'hover-mode': return { text: `Back in hover${isNum(e.gs) ? ` (ground speed ${f1(e.gs)} m/s)` : ''}`, level: 'success' };
    case 'touchdown': {
      const vz = Math.abs(e.vz ?? NaN);
      return { text: `Touchdown at ${f2(vz)} m/s`, level: isNum(vz) && vz > 1.5 ? 'warn' : 'success' };
    }
    case 'mission-item-done': return { text: `Mission item done: ${e.item ?? ''}`, level: 'info' };
    case 'mission-complete': return { text: 'Mission complete', level: 'success' };
    case 'crash': return { text: `CRASH: ${e.reason ?? 'unknown'}`, level: 'error' };
    default: {
      if (e.text) return { text: String(e.text), level: e.level || 'info' };
      const extra = Object.entries(e).filter(([k, v]) => k !== 't' && k !== 'type' && (typeof v === 'number' || typeof v === 'string'))
        .map(([k, v]) => `${k}=${typeof v === 'number' ? fmt(v, 2) : v}`).join(' ');
      return { text: `${e.type ?? 'event'}${extra ? ' ' + extra : ''}`, level: 'info' };
    }
  }
}

// ------------------------------------------------------------------------------------------
// Misc helpers used by the panels

/** Read a dot path ('wing.span', 'rotors.0.D') from an object; undefined when missing. */
export function getPath(obj, path) {
  let o = obj;
  for (const k of String(path).split('.')) {
    if (o == null || typeof o !== 'object') return undefined;
    o = o[k];
  }
  return o;
}

/** Write a dot path, creating intermediate objects (or arrays for numeric keys). Returns obj. */
export function setPath(obj, path, value) {
  const ks = String(path).split('.');
  let o = obj;
  for (let i = 0; i < ks.length - 1; i++) {
    const k = ks[i];
    if (o[k] == null || typeof o[k] !== 'object') o[k] = /^\d+$/.test(ks[i + 1]) ? [] : {};
    o = o[k];
  }
  o[ks[ks.length - 1]] = value;
  return obj;
}

/** camelCase / snake_case key → 'Title case words' for generic metric listings. */
export function humanizeKey(k) {
  const words = String(k).replace(/_/g, ' ').replace(/([a-z0-9])([A-Z])/g, '$1 $2').split(/\s+/).filter(Boolean)
    .map((w) => (w.length > 1 && w === w.toUpperCase() ? w : w.toLowerCase()));
  const s = words.join(' ');
  return s ? s[0].toUpperCase() + s.slice(1) : s;
}

/** Small deterministic string hash (FNV-1a, 32 bit) → 8 hex chars, for cache keys. */
export function hashString(str) {
  let h = 0x811c9dc5;
  const s = String(str);
  for (let i = 0; i < s.length; i++) {
    h ^= s.charCodeAt(i);
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h.toString(16).padStart(8, '0');
}

/** Normalise non-negative weights to sum 1 (all-zero → equal weights). */
export function normalizeWeights(w) {
  const keys = Object.keys(w);
  const s = keys.reduce((a, k) => a + Math.max(0, Number(w[k]) || 0), 0);
  const out = {};
  for (const k of keys) out[k] = s > 0 ? Math.max(0, Number(w[k]) || 0) / s : 1 / keys.length;
  return out;
}
