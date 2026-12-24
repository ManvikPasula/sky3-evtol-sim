#!/usr/bin/env node
/**
 * Figures and Markdown tables for the design-comparison campaign report.
 *
 *   node scripts/campaign-report.js [--in docs/campaign-updated] [--out <in>] [--uncertainty <in>/../uncertainty/results.json]
 *
 * Reads <in>/summary.json and <in>/results.jsonl, writes <out>/figures/*.svg and <out>/tables.md. campaign-3: figures for
 * G14 (servo faults), G15 (model-form sensitivity) and the uncertainty study (P(rank 1) and paired intervals); the
 * uncertainty study is read from summary.json when the campaign attached it, else from --uncertainty (default
 * <in>/../uncertainty/results.json) and attached here (src/analysis/campaign.js attachUncertainty); absent → no columns.
 * Nothing is simulated or re-scored here: every number comes from those two files (requirement thresholds are the
 * team's: SKY3-001 45 min, SKY3-009a T/W 1.8, 2 m hover hold limit of docs/campaign/README.md). A figure whose
 * data are absent is skipped. Self-contained SVG, no dependencies.
 */
import { readFileSync, writeFileSync, mkdirSync, existsSync } from 'node:fs';
import { join, resolve, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { attachUncertainty, reduceUncertainty, uncertaintyText, exposureText, statusText } from '../src/analysis/campaign.js';

// Categorical slots 1–3 of the dataviz reference palette (validated all-pairs on a white surface); marker shape is
// the secondary encoding. Order and colour follow the design in every figure.
export const STYLE = {
  'tilt-2p2': { color: '#257de0', shape: 'circle', name: 'tilt-2p2' },
  quadplane: { color: '#f47230', shape: 'square', name: 'quadplane' },
  'tailsitter-quad': { color: '#00b894', shape: 'triangle', name: 'tailsitter' },
};
const IDS = Object.keys(STYLE);
const INK = '#191919', INK2 = '#5c5c5c', GRID = '#e7e7e7', AXIS = '#b5b5b5', SURFACE = '#ffffff';
const SEQ = ['#f1effc', '#ddd8f7', '#c3b9f0', '#a596e8', '#846fdf', '#6a4ce2', '#4a30b8']; // one-hue violet (not a design colour)
const OUTCOME = { safe: '#0aac23', hard: '#fbb315', loss: '#dc3c3d' };

// ---------------------------------------------------------------- data access
const group = (s, id) => (s.groups || []).find((g) => g.id === id) || null;
const table = (s, id, prefix) => group(s, id)?.tables?.find((t) => t.title.startsWith(prefix)) || null;
const rowsOf = (s, id, metric) => (group(s, id)?.rows || []).filter((r) => !metric || r.metric === metric);
const num = (x) => { const m = /-?\d+(\.\d+)?/.exec(String(x ?? '').replace(/−/g, '-')); return m ? Number(m[0]) : null; };
const idOf = (short) => IDS.find((d) => STYLE[d].name === short || d === short) || null;
const fin = (x) => typeof x === 'number' && Number.isFinite(x);

/** Rows of a detail table as objects keyed by header. */
function objects(t) { return t ? t.rows.map((r) => Object.fromEntries(t.head.map((h, i) => [h, r[i]]))) : []; }
/** {design: [[x, y], …]} from a detail table. */
function seriesFrom(t, xCol, yCol, xOf) {
  const out = Object.fromEntries(IDS.map((d) => [d, []]));
  for (const o of objects(t)) {
    const d = idOf(o.design), x = xOf(o[xCol]), y = num(o[yCol]);
    if (d && fin(x) && fin(y)) out[d].push([x, y]);
  }
  for (const d of IDS) out[d].sort((a, b) => a[0] - b[0]);
  return out;
}

// ---------------------------------------------------------------- SVG primitives
const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
const r2 = (v) => Math.round(v * 100) / 100;
const textW = (s, size = 12) => String(s).length * size * 0.55;
function text(x, y, s, o = {}) {
  const { size = 12, anchor = 'start', fill = INK2, weight = 400, rotate = null, halo = false } = o;
  return `<text x="${r2(x)}" y="${r2(y)}" font-size="${size}" text-anchor="${anchor}" fill="${fill}" font-weight="${weight}"${rotate != null ? ` transform="rotate(${rotate} ${r2(x)} ${r2(y)})"` : ''}${halo ? ` stroke="${SURFACE}" stroke-width="3" paint-order="stroke"` : ''}>${esc(s)}</text>`;
}
const line = (x1, y1, x2, y2, o = {}) => `<line x1="${r2(x1)}" y1="${r2(y1)}" x2="${r2(x2)}" y2="${r2(y2)}" stroke="${o.stroke || GRID}" stroke-width="${o.width || 1}"${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}/>`;
const rect = (x, y, w, h, fill, o = {}) => `<rect x="${r2(x)}" y="${r2(y)}" width="${r2(Math.max(0, w))}" height="${r2(Math.max(0, h))}" fill="${fill}"${o.rx ? ` rx="${o.rx}"` : ''}${o.stroke ? ` stroke="${o.stroke}" stroke-width="${o.width || 1}"` : ''}${o.opacity != null ? ` fill-opacity="${o.opacity}"` : ''}/>`;
function marker(d, x, y, o = {}) {
  const s = STYLE[d], r = o.r || 4.5;
  const paint = o.hollow ? `fill="${SURFACE}" stroke="${s.color}" stroke-width="2"` : `fill="${s.color}" stroke="${SURFACE}" stroke-width="1.5"`;
  if (s.shape === 'circle') return `<circle cx="${r2(x)}" cy="${r2(y)}" r="${r}" ${paint}/>`;
  if (s.shape === 'square') return `<rect x="${r2(x - r * 0.9)}" y="${r2(y - r * 0.9)}" width="${r2(r * 1.8)}" height="${r2(r * 1.8)}" ${paint}/>`;
  return `<path d="M${r2(x)} ${r2(y - r * 1.25)}L${r2(x + r * 1.15)} ${r2(y + r * 0.8)}L${r2(x - r * 1.15)} ${r2(y + r * 0.8)}Z" ${paint}/>`;
}
function legend(x, y) {
  let out = '', cx = x;
  for (const d of IDS) {
    out += line(cx, y - 4, cx + 22, y - 4, { stroke: STYLE[d].color, width: 2 }) + marker(d, cx + 11, y - 4) + text(cx + 28, y, STYLE[d].name, { fill: INK });
    cx += 40 + textW(STYLE[d].name) + 14;
  }
  return out;
}
export function svgDoc(w, h, title, subtitle, body) {
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${w} ${h}" width="${w}" height="${h}" font-family="system-ui, -apple-system, 'Segoe UI', sans-serif" role="img" aria-label="${esc(title)}">\n`
    + `<title>${esc(title)}</title>\n${rect(0, 0, w, h, SURFACE)}\n${text(16, 24, title, { size: 16, fill: INK, weight: 600 })}\n${subtitle ? text(16, 42, subtitle, { size: 12 }) : ''}\n${body}\n</svg>\n`;
}
export function niceTicks(lo, hi, n = 5) {
  if (!(hi > lo)) return [lo];
  const raw = (hi - lo) / n, mag = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map((k) => k * mag).find((s) => s >= raw);
  const out = [];
  for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + step * 1e-6; v += step) out.push(Number(v.toFixed(6)));
  return out;
}
/** Push labels apart vertically (min gap), keeping order. */
function dodge(items, gap, lo, hi) {
  items.sort((a, b) => a.y - b.y);
  for (let i = 0; i < items.length; i++) items[i].ly = Math.max(items[i].y, i ? items[i - 1].ly + gap : lo);
  for (let i = items.length - 1; i >= 0; i--) items[i].ly = Math.min(items[i].ly, i < items.length - 1 ? items[i + 1].ly - gap : hi);
  return items;
}

/**
 * One line-chart panel. series: {design: [[x, y], …]}. refs: [{y, label}] / [{x, label}].
 * opts: x, y, w, h (plot box), title, xLabel, yLabel, xTicks, xFmt, yDomain, endFmt, hollow(d, x), extra(sx, sy).
 */
function linePanel(o) {
  const { x, y, w, h, series, refs = [] } = o;
  const xs = IDS.flatMap((d) => (series[d] || []).map((p) => p[0]));
  const ys = IDS.flatMap((d) => (series[d] || []).map((p) => p[1])).concat(refs.filter((r) => fin(r.y)).map((r) => r.y));
  if (!xs.length) return '';
  const xd = o.xDomain || [Math.min(...xs), Math.max(...xs)];
  let yd = o.yDomain;
  if (!yd) { const lo = Math.min(...ys), hi = Math.max(...ys), pad = (hi - lo || 1) * 0.08; yd = [lo - pad, hi + pad]; }
  const sx = (v) => x + ((v - xd[0]) / (xd[1] - xd[0] || 1)) * w;
  const sy = (v) => y + h - ((v - yd[0]) / (yd[1] - yd[0])) * h;
  let out = o.title ? text(x, y - 12, o.title, { size: 13, fill: INK, weight: 600 }) : '';
  if (o.under) out += o.under(sx, sy);
  for (const t of niceTicks(yd[0], yd[1])) out += line(x, sy(t), x + w, sy(t)) + text(x - 6, sy(t) + 4, t, { anchor: 'end', size: 11 });
  for (const t of o.xTicks || niceTicks(xd[0], xd[1], 6)) out += line(sx(t), y + h, sx(t), y + h + 4, { stroke: AXIS }) + text(sx(t), y + h + 17, o.xFmt ? o.xFmt(t) : t, { anchor: 'middle', size: 11 });
  out += line(x, y + h, x + w, y + h, { stroke: AXIS });
  out += text(x + w / 2, y + h + 34, o.xLabel, { anchor: 'middle' }) + text(x - 42, y + h / 2, o.yLabel, { anchor: 'middle', rotate: -90 });
  for (const r of refs) {
    if (fin(r.y)) out += line(x, sy(r.y), x + w, sy(r.y), { stroke: INK2, width: 1.5, dash: '6 4' }) + text(x + w - 4, sy(r.y) - 5, r.label, { anchor: 'end', size: 11, halo: true });
    else out += line(sx(r.x), y, sx(r.x), y + h, { stroke: INK2, width: 1.5, dash: '6 4' }) + text(sx(r.x) + (r.left ? -4 : 4), y + (r.dy || 11), r.label, { anchor: r.left ? 'end' : 'start', size: 11, halo: true });
  }
  const ends = [];
  for (const d of IDS) {
    const p = series[d] || [];
    if (!p.length) continue;
    out += `<path d="${p.map((q, i) => `${i ? 'L' : 'M'}${r2(sx(q[0]))} ${r2(sy(q[1]))}`).join('')}" fill="none" stroke="${STYLE[d].color}" stroke-width="2" stroke-linejoin="round"/>`;
    for (const q of p) out += marker(d, sx(q[0]), sy(q[1]), { hollow: o.hollow?.(d, q[0]) });
    const last = p[p.length - 1];
    ends.push({ d, y: sy(last[1]), x: sx(last[0]), v: last[1] });
  }
  if (o.endFmt) {
    for (const e of dodge(ends, 13, y + 4, y + h)) {
      out += line(e.x + 6, e.y, x + w + 9, e.ly, { stroke: STYLE[e.d].color, width: 1 }) + marker(e.d, x + w + 13, e.ly, { r: 3 }) + text(x + w + 20, e.ly + 4, o.endFmt(e.v), { size: 11, fill: INK });
    }
  }
  return out;
}

const twoPanels = (a, b) => linePanel({ x: 62, y: 100, w: 292, h: 290, ...a }) + linePanel({ x: 452, y: 100, w: 292, h: 290, ...b });
const chart = (title, subtitle, body, w = 800, h = 450) => svgDoc(w, h, title, subtitle, legend(16, 64) + body);

// ---------------------------------------------------------------- figures
function figPayload(s) {
  const t = table(s, 'G1', 'G1 trim detail');
  if (!t) return null;
  return chart('Payload sweep: mission energy and thrust-to-weight', 'Same motors, props and pack; trim estimates, 15 °C sea level. Labels: value at the heaviest payload.', twoPanels(
    { series: seriesFrom(t, 'scenario', 'ref. mission Wh', num), title: 'Reference 45 min mission energy', xLabel: 'payload (kg)', yLabel: 'energy (Wh)', endFmt: (v) => v.toFixed(0) },
    { series: seriesFrom(t, 'scenario', 'T/W', num), title: 'Static thrust-to-weight', xLabel: 'payload (kg)', yLabel: 'T/W', refs: [{ y: 1.8, label: 'SKY3-009a: T/W ≥ 1.8' }], endFmt: (v) => v.toFixed(2) },
  ));
}
function figGrowth(s) {
  const t = table(s, 'G2', 'G2 trim detail');
  if (!t) return null;
  return chart('Empty-mass growth: thrust margin and endurance', 'Point mass added at the CG; trim estimates, 15 °C. Labels: value at the largest growth.', twoPanels(
    { series: seriesFrom(t, 'scenario', 'T/W', num), title: 'Static thrust-to-weight', xLabel: 'airframe mass growth (%)', yLabel: 'T/W', refs: [{ y: 1.8, label: 'SKY3-009a: 1.8' }], endFmt: (v) => v.toFixed(2) },
    { series: seriesFrom(t, 'scenario', 'endurance 15 °C min', num), title: 'Cruise endurance (20 % reserve)', xLabel: 'airframe mass growth (%)', yLabel: 'endurance (min)', yDomain: [40, 75], refs: [{ y: 45, label: 'SKY3-001: 45 min' }], endFmt: (v) => v.toFixed(1) },
  ));
}
function figBattery(s) {
  const t = table(s, 'G3', 'G3 pack detail');
  if (!t) return null;
  const P = (v) => num(String(v).replace(/^\d+S/, ''));
  const panel = (col, title) => ({ series: seriesFrom(t, 'pack', col, P), title, xLabel: 'pack size', yLabel: 'endurance (min)', xFmt: (v) => `6S${v}P`, xTicks: [3, 4, 5, 6], yDomain: [30, 105], refs: [{ y: 45, label: 'SKY3-001: 45 min' }], endFmt: (v) => v.toFixed(0) });
  return chart('Battery size: cruise endurance, mild and cold', '20 % reserve, after estimated VTOL segments; pack mass, CG and sag included.', twoPanels(panel('endurance 15 °C', '15 °C'), panel('−10 °C soaked', '−10 °C, pack cold-soaked')));
}
function figScale(s) {
  const t = table(s, 'G4', 'G4 trim detail'), geo = table(s, 'G4', 'G4 geometry');
  if (!t) return null;
  const only = { ...t, rows: t.rows.filter((r) => String(r[0]).startsWith('scale')) };
  const g = objects(geo).filter((o) => String(o.variant).startsWith('scale'));
  // what each scale fails on the drawing board, listed under the plots
  const issues = IDS.map((d) => {
    const mine = g.filter((o) => idOf(o.design) === d);
    const list = (col) => mine.filter((o) => !String(o[col] ?? '✓').startsWith('✓')).map((o) => `×${num(o.variant)}`).join(', ') || 'none';
    return { d, transport: list('SKY3-014 transport'), prop: list('SKY3-012'), pack: list('packaging') };
  });
  let body = twoPanels(
    { series: seriesFrom(only, 'scenario', 'cruise W', num), title: 'Cruise electrical power', xLabel: 'airframe scale factor', yLabel: 'power (W)', xTicks: [0.85, 0.92, 1, 1.08, 1.15], endFmt: (v) => v.toFixed(0) },
    { series: seriesFrom(only, 'scenario', 'endurance 15 °C min', num), title: 'Cruise endurance, 15 °C', xLabel: 'airframe scale factor', yLabel: 'endurance (min)', xTicks: [0.85, 0.92, 1, 1.08, 1.15], endFmt: (v) => v.toFixed(1) },
  );
  if (g.length) {
    const cols = [[16, 'Scale factors that fail'], [190, 'SKY3-014 sedan transport'], [400, 'SKY3-012 prop clearance'], [590, 'internal packaging']];
    body += cols.map(([cx, h]) => text(cx, 448, h, { fill: INK, weight: 600 })).join('');
    issues.forEach((o, i) => {
      const y = 468 + i * 18;
      body += marker(o.d, 24, y - 4) + text(36, y, STYLE[o.d].name, { fill: INK }) + text(190, y, o.transport, { fill: INK }) + text(400, y, o.prop, { fill: INK }) + text(590, y, o.pack, { fill: INK });
    });
  }
  return chart('Airframe scale: cruise power and endurance', 'Wing, tail, fuselage, booms, rotor and gear positions scaled; motors, props and pack fixed.', body, 800, g.length ? 525 : 450);
}
function figSpeed(s, records) {
  const rec = records.filter((r) => r.group === 'G5' && r.method === 'trim' && r.metrics?.rows);
  if (!rec.length) return null;
  const col = (k) => Object.fromEntries(IDS.map((d) => [d, (rec.find((r) => r.design === d)?.metrics.rows || []).filter((p) => fin(p[k])).map((p) => [p.V, p[k]])]));
  const floors = Object.fromEntries(objects(table(s, 'G5', 'G5 best speeds')).map((o) => [idOf(o.design), num(o['controller floor m/s (1.25 V_s,ctrl)'])]));
  const hollow = (d, v) => fin(floors[d]) && v < floors[d];
  return chart('Cruise speed: electrical power and energy per kilometre', 'Trim, 15 °C. Hollow marker: below the autopilot’s airspeed floor. Labels: value at the top speed.', twoPanels(
    { series: col('P'), title: 'Power', xLabel: 'airspeed (m/s)', yLabel: 'power (W)', hollow, endFmt: (v) => v.toFixed(0) },
    { series: col('whPerKm'), title: 'Energy per km', xLabel: 'airspeed (m/s)', yLabel: 'Wh/km', hollow, endFmt: (v) => v.toFixed(2) },
  ));
}
function figMissions(s) {
  const rows = rowsOf(s, 'G6', 'plan energy (composed)');
  if (!rows.length) return null;
  const x = 62, y = 100, w = 722, h = 320;
  const margins = objects(table(s, 'G6', 'G6 composed'));
  const req = margins.filter((o) => rows.some((r) => r.scenario === o.plan)).map((o) => num(o.energy) * (1 + num(o['15 °C']) / 100)).filter(fin);
  const avail = req.length ? Math.min(...req) : null;
  const top = Math.max(...rows.flatMap((r) => Object.values(r.values).filter(fin)), avail || 0) * 1.1;
  const sy = (v) => y + h - (v / top) * h;
  let out = '';
  for (const t of niceTicks(0, top)) out += line(x, sy(t), x + w, sy(t)) + text(x - 6, sy(t) + 4, t, { anchor: 'end', size: 11 });
  out += text(x - 42, y + h / 2, 'plan energy (Wh)', { anchor: 'middle', rotate: -90 }) + line(x, y + h, x + w, y + h, { stroke: AXIS });
  const bw = Math.min(24, (w / rows.length - 14) / 3);
  rows.forEach((r, i) => {
    const cx = x + (i + 0.5) * (w / rows.length);
    IDS.forEach((d, k) => {
      const v = r.values[d];
      if (!fin(v)) return;
      const bx = cx + (k - 1.5) * (bw + 2) + 1, by = sy(v);
      out += `<path d="M${r2(bx)} ${y + h}V${r2(by + 4)}q0 -4 4 -4h${r2(bw - 8)}q4 0 4 4V${y + h}Z" fill="${STYLE[d].color}"/>`;
      out += text(bx + bw / 2 + 4, by - 5, v.toFixed(0), { rotate: -90, size: 11, fill: INK });
      const m = margins.find((o) => o.plan === r.scenario && idOf(o.design) === d);
      const cold = m && String(m['−10 °C cold-soaked']).startsWith('✗'), flagged = m && m.notes && m.notes !== '—';
      if (cold || flagged) out += text(bx + bw / 2, y + h - 8, `${cold ? '✗' : ''}${flagged ? '†' : ''}`, { anchor: 'middle', fill: INK, size: 14, weight: 700, halo: true });
    });
    out += text(cx, y + h + 17, r.scenario, { anchor: 'middle', fill: INK, size: 11 });
  });
  if (avail) out += line(x, sy(avail), x + w, sy(avail), { stroke: INK2, width: 1.5, dash: '6 4' }) + text(x + 4, sy(avail) - 5, `energy usable above the 20 % reserve at 15 °C: at least ${avail.toFixed(0)} Wh`, { size: 11, halo: true });
  out += text(16, 466, '✗ = fails the 20 % reserve at −10 °C cold-soaked.   † = composed from a flight that failed a pass check.', { size: 11 });
  return chart('Mission plans: energy per plan and design', 'Composed from flown segment energies plus trim cruise power, calm 15 °C.', out, 800, 480);
}
function figRangeHover(s) {
  const rows = rowsOf(s, 'G6').filter((r) => r.metric === 'range' || r.metric === 'hover endurance');
  if (!rows.length) return null;
  let out = '', y = 90;
  for (const [metric, unit, label] of [['range', 'km', 'Maximum range to the 20 % reserve'], ['hover endurance', 'min', 'Hover-only time to the 20 % reserve']]) {
    const rs = rows.filter((r) => r.metric === metric);
    if (!rs.length) continue;
    const top = Math.max(...rs.flatMap((r) => Object.values(r.values).filter(fin)));
    out += text(16, y, label, { size: 13, fill: INK, weight: 600 }); y += 10;
    for (const r of rs) {
      out += text(16, y + 30, r.scenario.includes('cold') ? '−10 °C cold-soaked' : '15 °C', { fill: INK });
      IDS.forEach((d, k) => {
        const v = r.values[d];
        if (!fin(v)) return;
        const bw = (v / top) * 520;
        out += rect(150, y + 6 + k * 17, bw, 15, STYLE[d].color, { rx: 3 }) + text(156 + bw, y + 18 + k * 17, `${v.toFixed(1)} ${unit}  ${STYLE[d].name}`, { size: 11, fill: INK });
      });
      y += 64;
    }
    y += 34;
  }
  return chart('Maximum range and hover-only endurance', 'Zero-based bars; range at each design’s best-range speed (not below its airspeed floor).', out, 800, y - 10);
}
function figCrossover(s) {
  const seg = objects(table(s, 'G6', 'G6 segment'));
  const ref = rowsOf(s, 'G6').find((r) => r.scenario === 'reference');
  if (!seg.length || !ref) return null;
  const cross = objects(table(s, 'G6', 'G6 crossovers')).filter((o) => String(o['added quantity']).startsWith('extra hover minutes'));
  const series = {};
  const energy = (d, m) => ref.values[d] + (num(seg.find((o) => idOf(o.design) === d)?.['hover W']) * m) / 60;
  for (const d of IDS) series[d] = Array.from({ length: 9 }, (_, m) => [m, energy(d, m) - energy('tilt-2p2', m)]).filter((p) => fin(p[1]));
  const sorted = cross.map((o) => ({ pair: o.pair, m: num(o.crossover) })).filter((c) => fin(c.m)).sort((a, b) => a.m - b.m);
  const body = linePanel({ x: 62, y: 90, w: 540, h: 310, series, xLabel: 'extra hover time added to the reference plan (min)', yLabel: 'plan energy minus tilt-2p2 (Wh)', endFmt: (v) => `${v > 0 ? '+' : ''}${v.toFixed(0)} Wh`,
    refs: sorted.map((c, i) => ({ x: c.m, label: `${c.m} min`, left: i === 0, dy: i === 2 ? 27 : 12 })) })
    + text(668, 90, 'Energy order flips at', { fill: INK, weight: 600 })
    + sorted.map((c, i) => text(668, 112 + i * 36, `${c.m} min`, { fill: INK }) + text(668, 126 + i * 36, String(c.pair).replace('↔', '/'), { size: 11 })).join('');
  return chart('Extra hover time: where the cheapest design changes', 'Below zero = less energy than tilt-2p2. Linear in hover minutes: reference-plan energy plus flown hover power.', body);
}

/** Three side-by-side heatmaps (one per design). cell(d, col, row) → {v: 0..1 shade | null, label, flag}. */
function heatmaps({ cols, rows, cell, xLabel, yLabel, rowFmt = String, colFmt = String, boundary = false, y = 92, rowH = 34 }) {
  const x0 = 58, pw = 232, gap = 16, cw = pw / cols.length;
  let out = '';
  IDS.forEach((d, k) => {
    const x = x0 + k * (pw + gap);
    out += marker(d, x + 6, y - 8) + text(x + 16, y - 4, STYLE[d].name, { size: 13, fill: INK, weight: 600 });
    rows.forEach((rv, j) => cols.forEach((cv, i) => {
      const c = cell(d, cv, rv), cx = x + i * cw, cy = y + 6 + j * rowH;
      if (!c) { out += text(cx + cw / 2, cy + rowH / 2 + 4, '·', { anchor: 'middle' }); return; }
      const idx = c.v == null ? 0 : Math.max(0, Math.min(SEQ.length - 1, Math.round(c.v * (SEQ.length - 1))));
      out += rect(cx + 1, cy + 1, cw - 2, rowH - 2, SEQ[idx], { rx: 2 });
      out += text(cx + cw / 2, cy + rowH / 2 + 4, c.label, { anchor: 'middle', size: 11, fill: idx >= 4 ? '#ffffff' : INK, weight: c.flag ? 700 : 400 });
    }));
    if (boundary) { // heavy line between cells on either side of the requirement
      const f = (i, j) => (i < 0 || j < 0 || i >= cols.length || j >= rows.length ? null : !!cell(d, cols[i], rows[j])?.flag);
      for (let j = 0; j < rows.length; j++) for (let i = 0; i < cols.length; i++) {
        const cx = x + i * cw, cy = y + 6 + j * rowH;
        if (f(i + 1, j) != null && f(i + 1, j) !== f(i, j)) out += line(cx + cw, cy, cx + cw, cy + rowH, { stroke: INK, width: 2.5 });
        if (f(i, j + 1) != null && f(i, j + 1) !== f(i, j)) out += line(cx, cy + rowH, cx + cw, cy + rowH, { stroke: INK, width: 2.5 });
      }
    }
    cols.forEach((cv, i) => { out += text(x + (i + 0.5) * cw, y + rows.length * rowH + 21, colFmt(cv), { anchor: 'middle', size: 11 }); });
    out += text(x + pw / 2, y + rows.length * rowH + 38, xLabel, { anchor: 'middle' });
  });
  rows.forEach((rv, j) => { out += text(x0 - 6, y + 10 + (j + 0.5) * rowH, rowFmt(rv), { anchor: 'end', size: 11 }); });
  out += text(14, y + (rows.length * rowH) / 2, yLabel, { anchor: 'middle', rotate: -90 });
  return { svg: out, height: y + rows.length * rowH + 50 };
}
const uniq = (a) => [...new Set(a)];
function atmosphere(s, col, { title, subtitle, fails, dec, name }) {
  const t = objects(table(s, 'G7', 'G7 trim detail'));
  if (!t.length) return null;
  const key = (o) => { const m = /^(-?\d+) °C (\d+) m/.exec(o.condition); return m ? [Number(m[1]), Number(m[2])] : [null, null]; };
  const vals = new Map(t.map((o) => [`${idOf(o.design)}|${key(o)}`, num(o[col])]));
  const marked = new Set(t.filter((o) => String(o[col]).includes('✗')).map((o) => `${idOf(o.design)}|${key(o)}`)); // table's own requirement mark (unrounded value)
  const all = [...vals.values()].filter(fin), lo = Math.min(...all), hi = Math.max(...all);
  const temps = uniq(t.map((o) => key(o)[0])).filter(fin).sort((a, b) => a - b), elevs = uniq(t.map((o) => key(o)[1])).filter(fin).sort((a, b) => b - a);
  const hm = heatmaps({ cols: temps, rows: elevs, xLabel: 'temperature (°C)', yLabel: 'elevation (m)', boundary: true, y: 84, rowH: 42,
    cell: (d, T, h) => { const v = vals.get(`${d}|${[T, h]}`); return fin(v) ? { v: (v - lo) / (hi - lo || 1), label: v.toFixed(dec), flag: marked.has(`${d}|${[T, h]}`) || fails(v) } : null; } });
  return svgDoc(800, hm.height + 26, title, subtitle, hm.svg + text(16, hm.height + 14, `Darker = higher ${name}. Heavy line and bold values: ${name} below the requirement.`, { size: 11 }));
}
const figTW = (s) => atmosphere(s, 'T/W', { title: 'Thrust-to-weight by temperature and elevation', subtitle: 'Static, with pack sag, pack at ambient temperature; requirement SKY3-009a: T/W ≥ 1.8.', fails: (v) => v < 1.8, dec: 2, name: 'T/W' });
const figEnd = (s) => atmosphere(s, 'endurance min', { title: 'Cruise endurance (min) by temperature and elevation', subtitle: 'Trim estimate with the pack held at ambient temperature (pessimistic in the cold); requirement SKY3-001: ≥ 45 min.', fails: (v) => v < 45, dec: 1, name: 'endurance' });

const fracCell = (str) => { const m = /^(\d+)\/(\d+)/.exec(String(str)); return m && +m[2] ? { v: +m[1] / +m[2], label: `${m[1]}/${m[2]}`, flag: +m[1] < +m[2] } : null; };
function figWind(s) {
  const t = objects(table(s, 'G8', 'G8 passes'));
  if (!t.length) return null;
  const dirs = Object.keys(t[0]).filter((k) => /^\d+°$/.test(k)).sort((a, b) => num(a) - num(b));
  const winds = uniq(t.map((o) => num(o['wind m/s']))).sort((a, b) => b - a);
  const hm = heatmaps({ cols: dirs, rows: winds, xLabel: 'wind from (0° = head)', yLabel: 'mean wind (m/s)', y: 84,
    cell: (d, dir, w) => fracCell(t.find((o) => idOf(o.design) === d && num(o['wind m/s']) === w)?.[dir]) });
  return svgDoc(800, hm.height + 26, 'Transition mission in wind: passes by speed and direction', 'Full transition mission, Dryden turbulence; passes / seeds under D-G1 (DOMAIN-only runs count as passes).',
    hm.svg + text(16, hm.height + 14, 'Darker = more seeds pass. · = not flown (calm air has no direction). Bold = at least one failure.', { size: 11 }));
}
function figHover(s, records) {
  const rec = records.filter((r) => r.group === 'G9' && r.method === 'flown');
  if (!rec.length) return null;
  const gusts = uniq(rec.map((r) => r.tags.A)).sort((a, b) => a - b), winds = uniq(rec.map((r) => r.tags.w)).sort((a, b) => a - b);
  const yd = [-1, 2.3]; // log10(m): 0.1 … 200 m
  const x0 = 62, pw = 222, gap = 22, y = 110, h = 260;
  const sx = (x, w) => x + 8 + (w / Math.max(...winds)) * (pw - 16);
  const sy = (v) => y + h - ((Math.log10(Math.max(v, 0.1)) - yd[0]) / (yd[1] - yd[0])) * h;
  let out = '';
  gusts.forEach((A, k) => {
    const x = x0 + k * (pw + gap);
    out += text(x, y - 14, A ? `with ${A} m/s gust` : 'no discrete gust', { size: 13, fill: INK, weight: 600 });
    for (const t of [0.1, 0.3, 1, 2, 5, 10, 30, 100]) { out += line(x, sy(t), x + pw, sy(t)); if (!k) out += text(x - 6, sy(t) + 4, t, { anchor: 'end', size: 11 }); }
    out += line(x, y + h, x + pw, y + h, { stroke: AXIS }) + line(x, sy(2), x + pw, sy(2), { stroke: INK2, width: 1.5, dash: '6 4' });
    if (!k) out += text(x + 4, sy(2) - 5, '2 m limit', { size: 11, halo: true });
    for (const w of winds) out += text(sx(x, w), y + h + 17, w, { anchor: 'middle', size: 10 });
    out += text(x + pw / 2, y + h + 34, 'mean wind (m/s)', { anchor: 'middle' });
    const lost = Object.fromEntries(IDS.map((d) => [d, []]));
    IDS.forEach((d, di) => {
      const pts = [];
      for (const w of winds) {
        const runs = rec.filter((r) => r.design === d && r.tags.A === A && r.tags.w === w);
        const v = runs.filter((r) => !r.metrics.crashed && fin(r.metrics.gustCtrlMaxM)).map((r) => r.metrics.gustCtrlMaxM);
        lost[d].push(`${runs.length - v.length}`);
        if (!v.length) continue;
        const px = sx(x, w) + (di - 1) * 3, mean = v.reduce((a, b) => a + b, 0) / v.length;
        out += line(px, sy(mean), px, sy(Math.max(...v)), { stroke: STYLE[d].color, width: 1.5 });
        pts.push([px, sy(mean)]);
      }
      out += `<path d="${pts.map((p, i) => `${i ? 'L' : 'M'}${r2(p[0])} ${r2(p[1])}`).join('')}" fill="none" stroke="${STYLE[d].color}" stroke-width="2"/>`;
      for (const p of pts) out += marker(d, p[0], p[1], { r: 3.8 });
    });
    IDS.forEach((d, di) => {
      const yy = y + h + 66 + di * 16;
      if (!k) out += marker(d, x0 - 14, yy - 4, { r: 3.5 });
      winds.forEach((w, i) => { out += text(sx(x, w), yy, lost[d][i], { anchor: 'middle', size: 10, fill: lost[d][i] === '0' ? INK2 : INK, weight: lost[d][i] === '0' ? 400 : 700 }); });
    });
  });
  out += text(16, y + h + 50, 'Runs without a measured hold (crash, climb-away or not finished; not in the means above), per wind speed:', { size: 11 });
  out += text(22, y + h / 2, 'hold error (m, log scale)', { anchor: 'middle', rotate: -90 });
  return chart('Hover hold error against wind', '40 s hover; controller hold error, maximum over the hold: mean (marker) and worst run (whisker).', out, 800, y + h + 122);
}
function figTurbulence(s) {
  const t = objects(table(s, 'G10', 'G10 metrics'));
  if (!t.length) return null;
  const levels = uniq(t.map((o) => o.level));
  const x = 62, y = 100, w = 722, h = 280, sy = (v) => y + h - v * h;
  let out = '';
  for (const v of [0, 0.25, 0.5, 0.75, 1]) out += line(x, sy(v), x + w, sy(v)) + text(x - 6, sy(v) + 4, `${v * 100}`, { anchor: 'end', size: 11 });
  out += line(x, y + h, x + w, y + h, { stroke: AXIS }) + text(x - 42, y + h / 2, 'runs passed (%)', { anchor: 'middle', rotate: -90 });
  levels.forEach((lv, i) => {
    const cx = x + (i + 0.5) * (w / levels.length);
    IDS.forEach((d, k) => {
      const c = fracCell(t.find((o) => o.level === lv && idOf(o.design) === d)?.passes);
      if (!c) return;
      const bx = cx + (k - 1.5) * 38 + 2;
      out += rect(bx, sy(c.v), 34, c.v * h, STYLE[d].color, { rx: 3 }) + text(bx + 17, sy(c.v) - 6, c.label, { anchor: 'middle', size: 11, fill: INK });
    });
    out += text(cx, y + h + 17, lv, { anchor: 'middle', fill: INK });
  });
  out += text(x + w / 2, y + h + 36, 'turbulence intensity at 6.5 m/s mean wind', { anchor: 'middle' });
  return chart('Transition mission success by turbulence intensity', 'Head and cross wind, three seeds each (6 runs per bar).', out);
}
/** Rows × designs matrix of pass fractions. rows: [{section, label, values:{d: 'k/n…'}}]. */
function passMatrix(title, subtitle, rows) {
  if (!rows.length) return null;
  const x = 340, cw = 148, rh = 22;
  let out = '', y = 84, section = null;
  IDS.forEach((d, k) => { out += marker(d, x + k * cw + 14, 66) + text(x + k * cw + 26, 70, STYLE[d].name, { size: 13, fill: INK, weight: 600 }); });
  for (const r of rows) {
    if (r.section !== section) { section = r.section; y += 8; out += text(16, y + 12, section, { fill: INK, weight: 600 }); y += 20; }
    out += text(28, y + 15, r.label, { fill: INK });
    IDS.forEach((d, k) => {
      const c = fracCell(r.values[d]);
      if (!c) { out += text(x + k * cw + cw / 2, y + 15, '·', { anchor: 'middle' }); return; }
      const idx = Math.round(c.v * (SEQ.length - 1));
      out += rect(x + k * cw + 2, y + 1, cw - 4, rh - 2, SEQ[idx], { rx: 3 }) + text(x + k * cw + cw / 2, y + 15, r.values[d], { anchor: 'middle', size: 11, fill: idx >= 4 ? '#ffffff' : INK });
    });
    y += rh;
  }
  return svgDoc(800, y + 34, title, subtitle, out + text(16, y + 22, 'Darker = larger share of runs pass. Cells show passes / runs.', { size: 11 }));
}
function figMismatch(s) {
  const t = objects(table(s, 'G11', 'G11 passes'));
  const rows = t.map((o) => ({
    section: String(o.case).startsWith('sensors') ? 'Sensor quality (nominal aircraft)' : String(o.case).startsWith('joint') ? 'Joint registry draws (12 paired Latin-hypercube plant draws)' : 'Real aircraft differs from the controller’s model',
    label: `${o.case}, ${o.environment}`,
    values: Object.fromEntries(IDS.map((d) => [d, fracCell(o[STYLE[d].name])?.label])),
  }));
  return passMatrix('Robustness to model mismatch and sensor quality', 'Transition mission; passes under D-G1 (DOMAIN-only runs count as passes).', rows);
}
function figVariants(s) {
  const rows = [];
  const names = { G1: 'Payload', G2: 'Empty-mass growth', G3: 'Battery pack', G4: 'Airframe size', G5: 'Cruise speed', G7: 'Temperature and elevation' };
  for (const id of Object.keys(names)) {
    for (const r of rowsOf(s, id).filter((x) => /^pass rate/.test(x.metric || ''))) {
      rows.push({ section: names[id], label: r.scenario.replace(/ flown$/, ''), values: Object.fromEntries(IDS.map((d) => [d, fin(r.values[d]) && r.n?.[d] ? `${Math.round(r.values[d] * r.n[d])}/${r.n[d]}` : null])) });
    }
  }
  return passMatrix('Flown off-design variants and conditions: passes', 'Transition mission in calm air and 6.5 m/s wind (battery and speed rows: calm only); D-G1 scoring where the summary uses it.', rows);
}
function figFailures(s) {
  const t = table(s, 'G12', 'G12 outcomes');
  if (!t) return null;
  const phases = t.head.slice(2);
  const agg = new Map();
  for (const o of objects(t)) {
    const d = idOf(o.design), role = (/\(([a-z]+)/.exec(o.rotor) || [])[1] || o.rotor;
    const key = `${d}|${role}`;
    if (!agg.has(key)) agg.set(key, { d, role, rotors: 0, c: phases.map(() => [0, 0, 0]) });
    const a = agg.get(key);
    a.rotors++;
    phases.forEach((p, i) => String(o[p]).split('/').forEach((v, k) => { a.c[i][k] += Number(v) || 0; }));
  }
  const x = 196, cw = (800 - x - 12) / phases.length, rh = 34;
  const ROLE = { tilt: 'tilt rotor', lift: 'lift rotor', cruise: 'pusher', liftcruise: 'lift-cruise rotor' };
  let out = '', y = 124, prev = null;
  [['safe', 'safe landing'], ['hard', 'hard landing'], ['loss', 'loss of aircraft']].forEach(([k, l], i) => { out += rect(16 + i * 130, 56, 14, 14, OUTCOME[k], { rx: 2 }) + text(36 + i * 130, 68, l, { fill: INK }); });
  phases.forEach((p, i) => {
    const [a, ...b] = p.replace('degrade 50%', 'half-blade').split(' ');
    out += text(x + i * cw + cw / 2, 100, a, { anchor: 'middle', fill: INK }) + text(x + i * cw + cw / 2, 114, `in ${b.join(' ')}`, { anchor: 'middle', fill: INK });
  });
  for (const a of agg.values()) {
    if (a.d !== prev) { prev = a.d; y += 6; out += marker(a.d, 22, y + 13) + text(34, y + 17, STYLE[a.d].name, { size: 13, fill: INK, weight: 600 }); y += 24; }
    out += text(34, y + 20, `${ROLE[a.role] || a.role}${a.rotors > 1 ? ` (${a.rotors} rotors)` : ''}`, { fill: INK });
    a.c.forEach((c, i) => {
      const total = c[0] + c[1] + c[2];
      let cx = x + i * cw + 3;
      if (!total) { out += text(cx + cw / 2, y + 20, '·', { anchor: 'middle' }); return; }
      ['safe', 'hard', 'loss'].forEach((k, j) => { const bw = (c[j] / total) * (cw - 6); if (bw > 0) out += rect(cx, y + 3, bw - (bw > 3 ? 2 : 0), 10, OUTCOME[k]); cx += bw; });
      out += text(x + i * cw + cw / 2, y + 28, c.join(' / '), { anchor: 'middle', size: 11, fill: INK });
    });
    y += rh + 4;
  }
  const sens = objects(table(s, 'G12', 'G12 sensitivity')).filter((o) => String(o.condition).startsWith('degrade'));
  const adjusted = IDS.map((d) => {
    const cells = sens.map((o) => /→\s*(\d+)\/(\d+)/.exec(String(o[Object.keys(o).find((k) => k.startsWith(`${STYLE[d].name}:`))]))).filter(Boolean);
    return cells.length ? `${STYLE[d].name} ${cells.map((m) => `${m[1]}/${m[2]}`).join(' and ')}` : null;
  }).filter(Boolean);
  const foot = adjusted.length ? text(16, y + 36, `Simulator artefact: if tip-overs during motor spin-down after a soft touchdown count as safe, half-blade safe landings (hover and cruise) are`, { size: 11 })
    + text(16, y + 51, `${adjusted.join('; ')}. Not scored.`, { size: 11 }) : '';
  return svgDoc(800, y + (foot ? 64 : 34), 'Single rotor failure or half blade area: outcomes', 'No design has fault-tolerant control. Calm and 6.5 m/s cross wind, two seeds; rotors of one role pooled.',
    out + text(16, y + 20, 'Numbers: safe / hard / loss runs.', { size: 11 }) + foot);
}

const GROUP_NAME = { G1: 'Payload', G2: 'Mass growth', G3: 'Battery', G4: 'Size', G5: 'Cruise speed', G6: 'Mission', G7: 'Temp./elevation', G8: 'Wind', G9: 'Hover in wind', G10: 'Turbulence', G11: 'Mismatch/sensors', G12: 'Rotor failure', G13: 'Pack temperature', G14: 'Servo faults', G15: 'Model form', G16: 'Low-charge landing', G17: 'Margins' };
const METRIC_SHORT = {
  'pass rate (validate.js criteria)': 'pass rate', 'pass rate (D-G1: mission criteria, no operational-limit violation)': 'pass rate', 'reference-mission energy': 'mission energy', 'max mean wind': 'wind envelope',
  'safe-landing rate (D-G1)': 'safe-landing rate', 'hold success rate (D-G1)': 'hold success rate',
};
/** Decided rows → scenario families with win / tie / not-best counts per design, and ne = rows not established (model domain, D-G1). */
export function families(s) {
  const out = new Map();
  for (const g of s.groups || []) {
    for (const r of g.rows || []) {
      if (r.decision?.result === 'reported') continue;   // reported rows (G17) are not decisions
      const what = g.id === 'G6' ? r.scenario : METRIC_SHORT[r.metric] || r.metric;
      const key = `${g.id}|${what}`;
      if (!out.has(key)) out.set(key, { group: g.id, label: `${GROUP_NAME[g.id] || g.id}: ${what}`, n: 0, ne: 0, counts: Object.fromEntries(IDS.map((d) => [d, { win: 0, tie: 0 }])) });
      const f = out.get(key);
      f.n++;
      if (r.decision?.result === 'win' && f.counts[r.decision.winner]) f.counts[r.decision.winner].win++;
      else if (r.decision?.result === 'tie') { for (const d of r.decision.tie || []) if (f.counts[d]) f.counts[d].tie++; }
      else if (r.decision?.result === 'not established') f.ne++;
    }
  }
  return [...out.values()];
}
function figWinners(s) {
  const fam = families(s);
  if (!fam.length) return null;
  const x = 270, cw = 176, rh = 21;
  let out = '', y = 108;
  IDS.forEach((d, k) => { out += marker(d, x + k * cw + 14, 90) + text(x + k * cw + 26, 94, STYLE[d].name, { size: 13, fill: INK, weight: 600 }); });
  out += rect(16, 54, 14, 14, INK2, { rx: 2 }) + text(36, 66, 'decisive win', { fill: INK }) + rect(140, 54, 14, 14, INK2, { opacity: 0.28, rx: 2 }) + text(160, 66, 'tied best', { fill: INK }) + rect(250, 54, 14, 14, SURFACE, { stroke: AXIS, rx: 2 }) + text(270, 66, 'not among the best (design colour fills each column)', { fill: INK }) + text(610, 66, 'rows are not equally important', { fill: INK2 });
  let prev = null;
  for (const f of fam) {
    if (f.group !== prev) { if (prev) out += line(16, y + 2, 784, y + 2, { stroke: AXIS }); prev = f.group; y += 4; }
    out += text(16, y + 14, f.label, { size: 11, fill: INK });
    IDS.forEach((d, k) => {
      const { win, tie } = f.counts[d], bx = x + k * cw + 4, bw = 82;
      out += rect(bx, y + 3, bw, rh - 6, SURFACE, { stroke: GRID });
      const ww = (win / f.n) * bw, tw = (tie / f.n) * bw;
      if (ww) out += rect(bx, y + 3, ww, rh - 6, STYLE[d].color);
      if (tw) out += rect(bx + ww, y + 3, tw, rh - 6, STYLE[d].color, { opacity: 0.28 });
      const lab = f.n === 1 ? (win ? 'WIN' : tie ? 'tie' : f.ne ? 'n.e.' : '—') : `${win} W  ${tie} T${f.ne ? `  ${f.ne} n.e.` : ''}  / ${f.n}`;
      out += text(bx + bw + 6, y + 14, lab, { size: 11, fill: win ? INK : INK2, weight: win ? 700 : 400 });
    });
    y += rh;
  }
  return svgDoc(800, y + 16, 'Which design comes out best, scenario by scenario', 'Pre-registered rules (D-G1). W = won, T = tied best, n.e. = not established (model domain); after the slash: rows in the family.', out);
}

/** Outcome bars (safe / hard / loss) per design × role × condition from an outcomes table ('design', unit column, conditions…). */
function outcomeBars(t, unitCol, roleOf, title, subtitle, roleName = (r) => r) {
  if (!t || !t.rows.length) return null;
  const conds = t.head.slice(2);
  const agg = new Map();
  for (const o of objects(t)) {
    const d = idOf(o.design), role = roleOf(String(o[unitCol]));
    if (!d) continue;
    const key = `${d}|${role}`;
    if (!agg.has(key)) agg.set(key, { d, role, units: 0, c: conds.map(() => [0, 0, 0]) });
    const a = agg.get(key);
    a.units++;
    conds.forEach((p, i) => { const m = /(\d+)\s*\/\s*(\d+)\s*\/\s*(\d+)/.exec(String(o[p] ?? '')); if (m) for (let k = 0; k < 3; k++) a.c[i][k] += Number(m[k + 1]); });
  }
  if (!agg.size) return null;
  const x = 196, cw = (800 - x - 12) / conds.length, rh = 34;
  let out = '', y = 124, prev = null;
  [['safe', 'safe landing'], ['hard', 'hard landing'], ['loss', 'loss of aircraft']].forEach(([k, l], i) => { out += rect(16 + i * 130, 56, 14, 14, OUTCOME[k], { rx: 2 }) + text(36 + i * 130, 68, l, { fill: INK }); });
  conds.forEach((p, i) => { const [a, ...b] = String(p).split(' '); out += text(x + i * cw + cw / 2, 100, a, { anchor: 'middle', fill: INK, size: 11 }) + text(x + i * cw + cw / 2, 114, b.join(' '), { anchor: 'middle', fill: INK, size: 11 }); });
  for (const a of agg.values()) {
    if (a.d !== prev) { prev = a.d; y += 6; out += marker(a.d, 22, y + 13) + text(34, y + 17, STYLE[a.d].name, { size: 13, fill: INK, weight: 600 }); y += 24; }
    out += text(34, y + 20, `${roleName(a.role)}${a.units > 1 ? ` (${a.units})` : ''}`, { fill: INK });
    a.c.forEach((c, i) => {
      const total = c[0] + c[1] + c[2];
      let cx = x + i * cw + 3;
      if (!total) { out += text(cx + cw / 2, y + 20, '·', { anchor: 'middle' }); return; }
      ['safe', 'hard', 'loss'].forEach((k, j) => { const bw = (c[j] / total) * (cw - 6); if (bw > 0) out += rect(cx, y + 3, bw - (bw > 3 ? 2 : 0), 10, OUTCOME[k]); cx += bw; });
      out += text(x + i * cw + cw / 2, y + 28, c.join(' / '), { anchor: 'middle', size: 10, fill: INK });
    });
    y += rh + 4;
  }
  return svgDoc(800, y + 34, title, subtitle, out + text(16, y + 20, 'Numbers: safe / hard / loss runs (outcome class; the D-G1 rates in the tables also require no operational-limit violation).', { size: 11 }));
}
function figServoFaults(s) {
  const t = table(s, 'G14', 'G14 outcomes per servo');
  const SR = { aileron: 'aileron', elevator: 'elevator', elevon: 'elevon', ruddervator: 'ruddervator', rudder: 'rudder', tilt: 'tilt servo' };
  return outcomeBars(t, 'servo', (u) => (/\(([a-z-]+)\)\s*$/.exec(u) || [])[1] || u, 'Servo jam or slow-down: outcomes', 'No design has servo-fault detection. Calm and 6.5 m/s cross wind, three seeds; servos of one role pooled.', (r) => SR[r] || r);
}
/** G15: baseline vs switched success share per switch × cell family (dumbbells; filled = switched). */
function figModelForm(s) {
  const sens = (group(s, 'G15')?.sensitivity || []).filter((x) => x.design && x.baseN > 0);
  if (!sens.length) return null;
  const keys = [...new Set(sens.map((x) => `${x.switch}|${x.family}`))];
  const x0 = 300, w = 440, rh = 46;
  let out = '', y = 92;
  out += marker(IDS[0], 16 + 6, 62, { hollow: true }) + text(30, 66, 'baseline (hollow)', { fill: INK }) + marker(IDS[0], 170, 62) + text(180, 66, 'switched (filled)', { fill: INK }) + legend(330, 66);
  for (const v of [0, 0.25, 0.5, 0.75, 1]) { out += line(x0 + v * w, y - 6, x0 + v * w, y + keys.length * rh, { stroke: GRID }) + text(x0 + v * w, y - 10, `${Math.round(v * 100)} %`, { anchor: 'middle', size: 11 }); }
  keys.forEach((k, i) => {
    const [sw, fam] = k.split('|');
    const yy = y + i * rh;
    const rs = sens.filter((x) => x.switch === sw && x.family === fam);
    const same = rs.every((x) => x.decisionSame);
    out += text(16, yy + 16, sw, { fill: INK, weight: 600 }) + text(16, yy + 31, `${fam === 'G8' ? 'transition cells' : 'hover-hold cells'}${same ? '' : ' — decision CHANGES'}`, { size: 11, fill: same ? INK2 : '#dc3c3d' });
    IDS.forEach((d, j) => {
      const r = rs.find((x) => x.design === d);
      if (!r) return;
      const yd = yy + 8 + j * 11, b = r.baseK / r.baseN, a = r.swN ? r.swK / r.swN : null;
      if (a != null) out += line(x0 + b * w, yd, x0 + a * w, yd, { stroke: STYLE[d].color, width: 2 });
      out += marker(d, x0 + b * w, yd, { hollow: true, r: 4 });
      if (a != null) out += marker(d, x0 + a * w, yd, { r: 4 });
    });
  });
  return svgDoc(800, y + keys.length * rh + 30, 'Model-form sensitivity: would another model form change the result?', 'Success share (D-G1) on the reduced wind / gust cells, baseline vs one switch at a time. Reported, not scored.', out);
}
/** Uncertainty study: P(rank 1) per metric (stacked) and the paired 90 % intervals with verdicts. */
function figUncertainty(s) {
  const u = s.uncertainty;
  const rows = [];
  for (const g of s.groups || []) for (const r of g.rows || []) if (r.uncertainty && r.uncertainty.metric && r.uncertainty.exact && r.uncertainty.rank1) rows.push({ g: g.id, r });
  if (!u || !u.available || !rows.length) return null;
  const seen = new Set(), use = [];
  for (const x of rows) if (!seen.has(x.r.uncertainty.metric)) { seen.add(x.r.uncertainty.metric); use.push(x); }
  const LAB = { missionEnergyWh: 'Reference-mission energy', enduranceMin: 'Endurance 15 °C', enduranceColdMin: 'Endurance −10 °C cold-soaked', enduranceIsoColdMin: 'Endurance −10 °C isothermal', cruisePowerW: 'Cruise power', hoverPowerW: 'Hover power' };
  const x0 = 230, w = 260, rh = 58;
  let out = legend(16, 66), y = 96;
  for (const v of [0, 0.5, 1]) out += text(x0 + v * w, y - 6, `${Math.round(v * 100)} %`, { anchor: 'middle', size: 11 });
  use.forEach(({ r }, i) => {
    const yy = y + i * rh, uu = r.uncertainty;
    out += text(16, yy + 18, LAB[uu.metric] || uu.metric, { fill: INK, weight: 600 }) + text(16, yy + 33, `row: ${r.label}`.slice(0, 40), { size: 10 });
    let cx = x0;
    for (const d of IDS) { const p = uu.rank1[d]; if (!(p > 0)) continue; out += rect(cx, yy + 6, p * w, 18, STYLE[d].color); if (p * w > 26) out += text(cx + (p * w) / 2, yy + 19, `${Math.round(p * 100)}`, { anchor: 'middle', size: 10, fill: '#ffffff' }); cx += p * w; }
    (uu.pairs || []).forEach((pr, k) => { out += text(x0 + w + 16, yy + 12 + k * 13, `${STYLE[pr.a]?.name}−${STYLE[pr.b]?.name}: ${pr.interval ? `[${pr.interval[0].toFixed(1)}, ${pr.interval[1].toFixed(1)}]` : '—'} ${pr.verdict}`, { size: 10, fill: INK }); });
  });
  const flag = u.stale ? 'STUDY STALE against this campaign — ' : u.preliminary ? 'study marked preliminary — ' : '';
  return svgDoc(800, y + use.length * rh + 24, 'Parameter uncertainty: probability of ranking first and paired intervals', `${flag}${u.draws ?? '?'} LHS draws of the parameter registry, nominal designs. Bars: P(rank 1); right: 90 % paired interval vs the row's best.`, out);
}

export const FIGURES = {
  'winner-matrix': figWinners, 'payload-sweep': figPayload, 'mass-growth': figGrowth, 'battery-size': figBattery, 'airframe-scale': figScale,
  'cruise-speed': figSpeed, 'mission-plans': figMissions, 'range-and-hover': figRangeHover, 'hover-crossover': figCrossover,
  'atmosphere-thrust-to-weight': figTW, 'atmosphere-endurance': figEnd, 'wind-transition': figWind, 'hover-hold-wind': figHover,
  'turbulence-success': figTurbulence, 'robustness-mismatch': figMismatch, 'variant-pass-rates': figVariants, 'rotor-failure-outcomes': figFailures,
  'servo-fault-outcomes': figServoFaults, 'model-form-sensitivity': figModelForm, 'uncertainty-rank': figUncertainty,
};
export function buildFigures(summary, records = []) {
  const out = {};
  for (const [name, fn] of Object.entries(FIGURES)) { const svg = fn(summary, records); if (svg) out[name] = svg; }
  return out;
}

// ---------------------------------------------------------------- tables.md
const md = (v) => String(v ?? '—').replace(/\|/g, '\\|').replace(/\n/g, ' ');
const mdTable = (head, rows) => [`| ${head.map(md).join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.map(md).join(' | ')} |`)].join('\n');
const verdict = (d) => (!d ? '—' : d.result === 'win' ? `**${STYLE[d.winner]?.name || d.winner}**` : d.result === 'tie' ? `tie: ${(d.tie || []).map((x) => STYLE[x]?.name || x).join(', ')}` : d.result === 'not established' ? 'not established (model domain)' : d.result === 'reported' ? 'reported (not scored)' : d.result);

export function buildTables(summary) {
  const names = IDS.map((d) => STYLE[d].name);
  const out = ['# Campaign tables', '', `Generated by \`node scripts/campaign-report.js\` from summary.json (code version \`${summary.version ?? '—'}\`). Decision rules: README.md.`, ''];
  if (summary.scoring) out.push(`Scoring: ${summary.scoring}`, '');
  const u = summary.uncertainty;
  if (u) out.push(u.available ? `Uncertainty study attached: ${u.draws} draws (${u.generated ?? '—'})${u.preliminary ? ', marked PRELIMINARY' : ''}${u.stale ? `; **STALE against this campaign's nominal trim**: ${(u.staleDetail || []).join('; ')}` : ''}.` : `Uncertainty study: ${u.note || 'absent'}`, '');
  if (summary.scoreboard) {
    const hasUnc = !!(u && u.available);
    out.push('## Scoreboard (all decision rows; rows are not weighted)', '', mdTable(['design', 'rows won', 'rows tied for best', 'rows', 'not established (model domain)', ...(hasUnc ? ['energy wins robust to parameter uncertainty'] : [])], IDS.filter((d) => summary.scoreboard[d]).map((d) => [STYLE[d].name, summary.scoreboard[d].wins, summary.scoreboard[d].ties, summary.scoreboard[d].rows, summary.scoreboard[d].notEstablished ?? '—', ...(hasUnc ? [summary.scoreboard[d].winsRobustUnc ?? 0] : [])])), '');
  }
  const ne = (summary.groups || []).flatMap((g) => (g.rows || []).filter((r) => r.decision?.result === 'not established').map((r) => [g.id, r.label, r.robust?.primary ?? '—', r.robust?.strict ?? '—']));
  if (ne.length) out.push('## Rows not established (model domain)', '', 'The decision changes when the DOMAIN-only runs are counted as failures instead of passes (lead decision D-G1); these rows are not counted.', '', mdTable(['group', 'row', 'DOMAIN-only as pass', 'DOMAIN-only as fail'], ne), '');
  out.push('## Scenario winners by family', '', mdTable(['family', 'rows', ...names.map((n) => `${n} won / tied`)], families(summary).map((f) => [f.label, f.n, ...IDS.map((d) => `${f.counts[d].win} / ${f.counts[d].tie}`)])), '');
  for (const g of summary.groups || []) {
    out.push(`## ${g.id} ${g.title || ''}`, '');
    if (g.status) out.push(`Result status of the flown runs: ${IDS.filter((d) => g.status[d]).map((d) => `${STYLE[d].name} ${statusText(g.status[d])}`).join('; ')}.`, '');
    if (g.rows?.length) {
      const uncCol = g.rows.some((r) => r.rule === 'energy' && r.uncertainty !== undefined);
      out.push('### Decision rows', '', mdTable(['scenario', 'metric', ...names, 'verdict', ...(uncCol ? ['uncertainty study'] : [])], g.rows.map((r) => [r.scenario, `${r.metric}${r.unit ? ` (${r.unit})` : ''}`, ...IDS.map((d) => r.display?.[d] ?? '—'), verdict(r.decision), ...(uncCol ? [r.rule === 'energy' ? uncertaintyText(r) : ''] : [])])), '');
      const er = g.rows.filter((r) => r.exposure);
      if (er.length) out.push('### Status, limit and VRS exposure of the rate rows (D-G1 reported rows)', '', mdTable(['row', ...names], er.map((r) => [r.scenario, ...IDS.map((d) => exposureText(r.exposure[d]))])), '');
    }
    for (const t of g.tables || []) {
      // long free-text crash reasons stay in summary.json
      const keep = t.head.map((h, i) => (h === 'crash reasons' ? -1 : i)).filter((i) => i >= 0);
      out.push(`### ${t.title}`, '', mdTable(keep.map((i) => t.head[i]), t.rows.map((r) => keep.map((i) => r[i]))), '');
      if (t.note) out.push(t.note, '');
    }
  }
  return `${out.join('\n')}\n`;
}

// ---------------------------------------------------------------- CLI
/**
 * Attach the uncertainty study when summary.json has none (the study may finish after the campaign): file = --uncertainty or
 * <in>/../uncertainty/results.json. Returns the file used, or null.
 */
export function maybeAttachUncertainty(summary, inDir, file = null) {
  if (summary.uncertainty && summary.uncertainty.available) return 'summary.json';
  const f = file || join(inDir, '..', 'uncertainty', 'results.json');
  if (!existsSync(f) || !summary.scoreboard) return null;
  let unc = null;
  try { unc = reduceUncertainty(JSON.parse(readFileSync(f, 'utf8'))); } catch { unc = null; }
  if (!unc) return null;
  attachUncertainty(summary, unc);
  return f;
}

export function generate(inDir, outDir, opts = {}) {
  const summary = JSON.parse(readFileSync(join(inDir, 'summary.json'), 'utf8'));
  maybeAttachUncertainty(summary, inDir, opts.uncertainty || null);
  const jsonl = join(inDir, 'results.jsonl');
  const records = existsSync(jsonl) ? readFileSync(jsonl, 'utf8').split('\n').filter((l) => l.trim()).map((l) => JSON.parse(l)) : [];
  const figs = buildFigures(summary, records);
  mkdirSync(join(outDir, 'figures'), { recursive: true });
  for (const [name, svg] of Object.entries(figs)) writeFileSync(join(outDir, 'figures', `${name}.svg`), svg);
  writeFileSync(join(outDir, 'tables.md'), buildTables(summary));
  return Object.keys(figs);
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const root = join(dirname(fileURLToPath(import.meta.url)), '..');
  const arg = (k) => { const i = process.argv.indexOf(k); return i > 0 ? resolve(process.argv[i + 1]) : null; };
  const inDir = arg('--in') || join(root, 'docs/campaign-updated');
  const outDir = arg('--out') || inDir;
  const names = generate(inDir, outDir, { uncertainty: arg('--uncertainty') });
  console.log(`wrote ${names.length} figures (${names.join(', ')}) and tables.md to ${outDir}`);
}
