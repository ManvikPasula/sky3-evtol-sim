#!/usr/bin/env node
/**
 * Placement-study figures (docs/placement-study/PLAN.md §7.1): geometry views of every design drawn from the BUILT geometry,
 * the paired-uncertainty Δ chart and the data figures of the flown campaign.
 *
 *   node scripts/placement-figures.js [--results <file>] [--verdicts <file>] [--uncertainty <file>] [--out <dir>]
 *                                     [--only geometry,uncertainty,data] [--allow-partial]
 *
 * Defaults: --results docs/placement-study/campaign/results.jsonl, --uncertainty docs/placement-study/campaign/uncertainty.json,
 * --verdicts docs/placement-study/results/verdicts.json (optional, and only with the default results file; else the
 * campaign's summary.json next to the results is adapted, else the scorecard is skipped), --out docs/placement-study/figures.
 * Every figure is a self-contained SVG in the style of scripts/campaign-report.js (same palette, fonts, svgDoc). Nothing here is simulated or re-scored beyond the
 * campaign's own exported rules (dg1Ok, missionOk, wilson, the envelope rule of windEnvelope): every number comes from the
 * builder (geometry), uncertainty.json or results.jsonl.
 *
 * 1. Geometry (final; needs no campaign data): view-<id>.svg for the reference, every variant and every sensitivity design
 *    (each changes geometry or the tilt range), views-all.svg (the 11 primary designs), views-sensitivities.svg and
 *    ref-asbuilt-strike.svg. Source: buildVehicle(getPreset('tilt-2p2@<id>')), the model the simulator flies, in the datum
 *    frame (body frame + model.cgDatum: origin at the wing-root quarter chord, x forward, y right, z down). Plan view from
 *    above (nose left, right wing up), side view from port, one scale (GEOMETRY_SCALE px/m) and one frame for every design.
 *    Rotor discs are the projected 3-D circles (diameter 2R to scale); tilt rotors show the hinge line (plan), the travel
 *    arc min…max, the cruise pose and any strike angle inside the travel (side). Wing saddles and tilt posts are not
 *    builder parts: they are drawn where the browser mesh rule places them (src/ui/aircraftMesh.js boomSaddles /
 *    tiltPosts, SADDLE_MIN_GAP 20 mm), re-derived here with the same NACA section.
 * 2. uncertainty-deltas.svg (final): the paired uncertainty study's Δ to ref (nominal, median, 90 % and 95 % intervals) of
 *    mission energy, hover power, cruise power (≡ Wh/km at the fixed design speed) and endurance; uncertainty-deltas-
 *    secondary.svg: cold endurance, T/W, balanced T/W, MTOW.
 * 3. Data figures (from results.jsonl): energy-deltas, g5-power-curves, g7-hot-cold, g8-envelope-roses, g9-hold,
 *    g12-survival, g14-survival, strike-exposure, scorecard (from the verdicts file). A results file with runs missing
 *    (outcome 'missing') or lines computed outside the campaign (filledInScratch) is PARTIAL: every data figure then says
 *    so in its subtitle, and the script refuses to write data figures into the default docs directory without
 *    --allow-partial.
 *
 * Verdicts input (schema 'placement-verdicts/1'; the verdict tool writes it, any other producer may):
 *   { schema: 'placement-verdicts/1', ref: 'tilt-2p2@ref', title?, subtitle?, partial?: bool,
 *     columns: [{ id, label, unit?, group? }],                       // column order = display order
 *     rows: [{ id: 'tilt-2p2@<variant>' | '<variant>', criterion?: 'P'|'M'|'P+M', label?,
 *              cells: { <column id>: { verdict, label?, deltaPct?, intervalPct?: [lo, hi], text? } }, flags?: [string] }],
 *     notes?: [string] }
 *   verdict ∈ better | small better | tie | small worse | worse | inconclusive | pending | not established | n/a (PLAN §4.4);
 *   label is the cell text (default: deltaPct as a signed %, else the verdict). A campaign summary.json (pairs[v].primary,
 *   primaryDefinitions) is accepted too and adapted (verdictsFromSummary).
 */
import { readFileSync, writeFileSync, mkdirSync, existsSync } from 'node:fs';
import { join, resolve, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle, tiltClearanceSweep, TILT_STRIKE_MARGIN } from '../src/vehicle/builder.js';
import { PLACEMENTS, PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS, PLACEMENT_BASE } from '../src/vehicle/placements.js';
import { rodrigues, rotateAboutPivot } from '../src/core/math.js';
import { wilson, dg1Ok, missionOk, doneWh, placementPairKey, designSpeed, RULES, keyFields, stableStringify, calmEnv, windEnv } from '../src/analysis/campaign.js';
import { svgDoc, niceTicks } from './campaign-report.js';

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');
export const DEFAULTS = Object.freeze({
  results: join(ROOT, 'docs/placement-study/campaign/results.jsonl'),
  uncertainty: join(ROOT, 'docs/placement-study/campaign/uncertainty.json'),
  verdicts: join(ROOT, 'docs/placement-study/results/verdicts.json'),
  out: join(ROOT, 'docs/placement-study/figures'),
});
export const VERDICTS_SCHEMA = 'placement-verdicts/1';
export const REF = `${PLACEMENT_BASE}@ref`;
export const PRIMARY_DESIGNS = Object.freeze(PLACEMENT_IDS.map((id) => `${PLACEMENT_BASE}@${id}`));
export const SENSITIVITY_DESIGNS = Object.freeze(PLACEMENT_SENSITIVITY_IDS.map((id) => `${PLACEMENT_BASE}@${id}`));
const VARIANTS = PRIMARY_DESIGNS.filter((d) => d !== REF);
const DEG = Math.PI / 180;

// ---------------------------------------------------------------- style (scripts/campaign-report.js palette)
const INK = '#191919', INK2 = '#5c5c5c', GRID = '#e7e7e7', AXIS = '#b5b5b5', SURFACE = '#ffffff';
const BLUE = '#257de0', ORANGE = '#f47230', GREEN = '#00b894', RED = '#dc3c3d', AMBER = '#fbb315';
const SEQ = ['#f1effc', '#ddd8f7', '#c3b9f0', '#a596e8', '#846fdf', '#6a4ce2', '#4a30b8'];
const VERDICT_FILL = { better: '#2370cd', 'small better': '#9dc8f7', tie: '#efefef', 'small worse': '#f7b3b0', worse: '#ec4647' };
const VERDICT_INK = { better: '#ffffff', worse: '#ffffff' };
export const VERDICT_ORDER = Object.freeze(['better', 'small better', 'tie', 'small worse', 'worse', 'inconclusive', 'pending', 'not established', 'n/a']);
/** Geometry colours: neutral structure, categorical slot 1 (blue) for tilt rotors, slot 2 (orange) for fixed lift rotors. */
export const GEO = Object.freeze({
  wing: '#e9ecef', wingLine: '#8f99a3', tail: '#dfe3e8', flap: '#cfd5dc', fuselage: '#f4f5f7', fuselageLine: '#7d8790',
  boom: '#59636d', shaft: '#846fdf', nacelle: '#3a434c', gear: '#2b3137', box: '#9aa3ad', saddle: '#59636d',
  tilt: BLUE, lift: ORANGE, strike: RED, ground: '#9aa3ad',
});

const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
const r2 = (v) => Math.round(v * 100) / 100;
const fin = (x) => typeof x === 'number' && Number.isFinite(x);
const textW = (s, size = 12) => String(s).length * size * 0.55;
function text(x, y, s, o = {}) {
  const { size = 12, anchor = 'start', fill = INK2, weight = 400, rotate = null, halo = false, italic = false } = o;
  return `<text x="${r2(x)}" y="${r2(y)}" font-size="${size}" text-anchor="${anchor}" fill="${fill}" font-weight="${weight}"${italic ? ' font-style="italic"' : ''}${rotate != null ? ` transform="rotate(${rotate} ${r2(x)} ${r2(y)})"` : ''}${halo ? ` stroke="${SURFACE}" stroke-width="3" paint-order="stroke"` : ''}>${esc(s)}</text>`;
}
const line = (x1, y1, x2, y2, o = {}) => `<line x1="${r2(x1)}" y1="${r2(y1)}" x2="${r2(x2)}" y2="${r2(y2)}" stroke="${o.stroke || GRID}" stroke-width="${o.width || 1}"${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}${o.cap ? ` stroke-linecap="${o.cap}"` : ''}${o.opacity != null ? ` stroke-opacity="${o.opacity}"` : ''}/>`;
const rect = (x, y, w, h, fill, o = {}) => `<rect x="${r2(x)}" y="${r2(y)}" width="${r2(Math.max(0, w))}" height="${r2(Math.max(0, h))}" fill="${fill}"${o.rx ? ` rx="${o.rx}"` : ''}${o.stroke ? ` stroke="${o.stroke}" stroke-width="${o.width || 1}"` : ''}${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}${o.opacity != null ? ` fill-opacity="${o.opacity}"` : ''}/>`;
const circle = (x, y, r, o = {}) => `<circle cx="${r2(x)}" cy="${r2(y)}" r="${r2(r)}" fill="${o.fill || 'none'}"${o.stroke ? ` stroke="${o.stroke}" stroke-width="${o.width || 1}"` : ''}${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}${o.opacity != null ? ` fill-opacity="${o.opacity}"` : ''}/>`;
const pathD = (pts, close = true) => pts.map((p, i) => `${i ? 'L' : 'M'}${r2(p[0])} ${r2(p[1])}`).join('') + (close ? 'Z' : '');
function poly(pts, o = {}) {
  if (!pts.length) return '';
  return `<path d="${pathD(pts, o.close !== false)}" fill="${o.fill || 'none'}"${o.fillOpacity != null ? ` fill-opacity="${o.fillOpacity}"` : ''}${o.stroke ? ` stroke="${o.stroke}" stroke-width="${o.width ?? 1}" stroke-linejoin="round"` : ''}${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}${o.cap ? ` stroke-linecap="${o.cap}"` : ''}/>`;
}
const sgnPct = (x, k = 1) => (fin(x) ? `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(k)} %` : '—');
const sgn = (x, k = 1) => (fin(x) ? `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(k)}` : '—');
const shortId = (d) => String(d).replace(/^tilt-2p2@/, '');
const fullId = (d) => (String(d).includes('@') ? String(d) : `${PLACEMENT_BASE}@${d}`);
/** Wrap a string into lines of at most n characters (word boundaries). */
function wrap(s, n) {
  const out = [];
  let cur = '';
  for (const w of String(s).split(/\s+/)) {
    if (!w) continue;
    if (cur && cur.length + 1 + w.length > n) { out.push(cur); cur = w; } else cur = cur ? `${cur} ${w}` : w;
  }
  if (cur) out.push(cur);
  return out;
}

// ---------------------------------------------------------------- 3-D helpers
const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul3 = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len3 = (a) => Math.hypot(a[0], a[1], a[2]);
const unit3 = (a) => { const n = len3(a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
/** Orthonormal disc basis with e1 × e2 = axis (increasing φ = positive rotation about the axis). */
export function discBasis(axis) {
  const a = unit3(axis);
  const ref = Math.abs(a[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const e1 = unit3(cross3(a, ref));
  return { a, e1, e2: cross3(a, e1) };
}
/** Points of a 3-D circle (hub, axis, radius), n samples, φ from φ0 over span (rad). */
export function circle3(hub, axis, R, n = 72, phi0 = 0, span = 2 * Math.PI) {
  const { e1, e2 } = discBasis(axis);
  const out = [];
  for (let k = 0; k <= n; k++) {
    const p = phi0 + (span * k) / n;
    out.push(add3(hub, add3(mul3(e1, R * Math.cos(p)), mul3(e2, R * Math.sin(p)))));
  }
  return out;
}
const NACA = {
  t: (x, t) => (x <= 0 || x >= 1 ? 0 : 5 * t * (0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4)),
  c: (x, m, p) => (m <= 0 || p <= 0 || p >= 1 ? 0 : x < p ? (m / (p * p)) * (2 * p * x - x * x) : (m / ((1 - p) ** 2)) * (1 - 2 * p + 2 * p * x - x * x)),
};
/** Fuselage loft profile of src/ui/aircraftMesh.js fuselageGeometry: s ∈ [0, 1] nose → tail → [ρ, dz]. */
function fuselageProfile(p, s) {
  const H = p.height, nf = Math.min(0.6, Math.max(0.05, p.noseFraction ?? 0.25));
  const tf = Math.min(0.7, Math.max(0.1, p.tailFraction ?? 0.42 * (1 - nf))), rhoEnd = p.tailRadiusFraction ?? 0.18;
  let rho = 1, dz = 0;
  if (s < nf) { const u = 1 - s / nf; rho = Math.sqrt(Math.max(0, 1 - u * u)); dz = 0.08 * H * (1 - rho); }
  if (s > 1 - tf) { const u = (s - (1 - tf)) / tf, sm = u * u * (3 - 2 * u); rho = 1 - (1 - rhoEnd) * sm; dz = -0.72 * (H / 2) * (1 - rho); }
  return [rho, dz];
}

// ---------------------------------------------------------------- geometry view model (built geometry, datum frame)
const SADDLE_MIN_GAP = 0.02;   // m, src/ui/aircraftMesh.js
/** Chord direction of a panel (aft in the panel plane, turned by the incidence about the span; n points down on a wing). */
function chordDir(p) {
  const n = unit3(p.normal || [0, 0, 1]);
  const aft = unit3(add3([-1, 0, 0], mul3(n, n[0])));
  const i = p.incidence || 0;
  return add3(mul3(aft, Math.cos(i)), mul3(n, Math.sin(i)));
}
/**
 * View model of one design: shapes in the datum frame (m) plus rotor, servo and derived facts. Everything comes from
 * buildVehicle(getPreset(id)): the geometry parts (model.geometry.parts), the rotors and servos the simulator uses.
 */
export function viewModel(design) {
  const id = fullId(design), short = shortId(id);
  const params = getPreset(id);
  const model = buildVehicle(params);
  const off = model.cgDatum || [0, 0, 0];
  const T = (p) => (p ? [p[0] + off[0], p[1] + off[1], p[2] + off[2]] : p);
  const parts = model.geometry?.parts || [];
  const surfaces = model.surfaces || [];
  const shapes = [];
  const groupOf = (pt) => surfaces[pt.surface]?.group || (Math.abs(unit3(pt.normal || [0, 0, 1])[2]) < 0.5 ? 'fin' : 'wing');
  const fus = parts.find((q) => q.type === 'fuselage');
  for (const pt of parts) {
    if (pt.type === 'panel') {
      const c = chordDir(pt), rc = pt.rootChord, tc = pt.tipChord ?? rc;
      const rl = T(pt.rootLE), tl = T(pt.tipLE);
      const g = groupOf(pt);
      shapes.push({ kind: 'panel', id: pt.id, group: g, vertical: Math.abs(unit3(pt.normal || [0, 0, 1])[2]) < 0.5, pts: [rl, tl, add3(tl, mul3(c, tc)), add3(rl, mul3(c, rc))], src: { ...pt, rootLE: rl, tipLE: tl } });
    } else if (pt.type === 'flap') {
      const c = chordDir({ normal: pt.normal, incidence: 0 }), rc = pt.rootChord, tc = pt.tipChord ?? rc;
      const hr = T(pt.hingeRoot), ht = T(pt.hingeTip);
      shapes.push({ kind: 'flap', id: pt.id, vertical: Math.abs(unit3(pt.normal || [0, 0, 1])[2]) < 0.5, pts: [hr, ht, add3(ht, mul3(c, tc)), add3(hr, mul3(c, rc))] });
    } else if (pt.type === 'fuselage') {
      shapes.push({ kind: 'fuselage', id: pt.id, center: T(pt.center), length: pt.length, width: pt.width, height: pt.height, src: pt });
    } else if (pt.type === 'boom') {
      shapes.push({ kind: 'tube', id: pt.id, role: pt.role || (pt.id === 'tailboom' ? 'tailboom' : 'boom'), a: T(pt.start), b: T(pt.end), r: pt.radius || 0.0125, chord: pt.chord || null });
    } else if (pt.type === 'nacelle') {
      const h = mul3(unit3(pt.axis), 0.5 * (pt.length || 0));
      shapes.push({ kind: 'tube', id: pt.id, role: 'nacelle', a: sub3(T(pt.center), h), b: add3(T(pt.center), h), r: pt.radius || 0.02, rotor: pt.rotor, servo: pt.servo, pivot: T(pt.pivot), hinge: pt.hinge });
    } else if (pt.type === 'gear' && Array.isArray(pt.points)) {
      pt.points.forEach((q, k) => {
        const at = pt.attach?.[k];
        if (at) shapes.push({ kind: 'tube', id: `${pt.id}-${k}`, role: 'gear', a: T(at), b: T(q), r: Math.max(pt.radius || 0.005, 0.004) });
        shapes.push({ kind: 'contact', id: `${pt.id}-c${k}`, p: T(q) });
      });
    } else if (pt.type === 'box') {
      shapes.push({ kind: 'box', id: pt.id, center: T(pt.center), size: pt.size, label: pt.label });
    }
  }
  // saddles (boom under the wing, gap > 20 mm at 30 % chord) and tilt posts (pivot clear of its boom): aircraftMesh rule
  const panels = shapes.filter((s) => s.kind === 'panel' && s.group === 'wing');
  const fusHalf = fus ? (fus.width ?? 0.15) / 2 : 0.08;
  for (const b of shapes.filter((s) => s.kind === 'tube' && s.role === 'boom')) {
    if (Math.abs(b.a[1] - b.b[1]) > 1e-3) continue;
    const y = 0.5 * (b.a[1] + b.b[1]);
    if (Math.abs(y) <= fusHalf + 0.02) continue;
    const bx0 = Math.min(b.a[0], b.b[0]), bx1 = Math.max(b.a[0], b.b[0]);
    const zAt = (x) => b.a[2] + (b.b[2] - b.a[2]) * ((x - b.a[0]) / ((b.b[0] - b.a[0]) || 1));
    for (const pn of panels) {
      const p = pn.src, dy = p.tipLE[1] - p.rootLE[1];
      if (Math.abs(dy) < 1e-6) continue;
      const e = (y - p.rootLE[1]) / dy;
      if (!(e >= 0 && e <= 1)) continue;
      const le = add3(p.rootLE, mul3(sub3(p.tipLE, p.rootLE), e));
      const ch = p.rootChord + (((p.tipChord ?? p.rootChord) - p.rootChord) * e);
      const cd = chordDir(p), n = unit3(p.normal || [0, 0, 1]), t = Math.min(0.3, Math.max(0.02, p.thickness ?? 0.12)), m = p.camber ?? 0;
      // section point at chord fraction xc and normal offset (camber up = −n on a wing whose normal points down)
      const at = (xc, yc) => add3(add3(le, mul3(cd, xc * ch)), mul3(n, -yc * ch));
      const p30 = at(0.3, NACA.c(0.3, m, 0.4) - NACA.t(0.3, t));
      if (p30[0] < bx0 || p30[0] > bx1) continue;
      const gap = (zAt(p30[0]) - b.r) - p30[2];
      if (!(gap > SADDLE_MIN_GAP)) continue;
      const xa = at(0.15, NACA.c(0.15, m, 0.4))[0], xb = at(0.75, NACA.c(0.75, m, 0.4))[0];
      const xF = Math.min(Math.max(xa, xb), bx1), xB = Math.max(Math.min(xa, xb), bx0);
      if (xF - xB < 0.02) continue;
      if (shapes.some((s) => s.kind === 'saddle' && s.boom === b.id && s.x0 < xF && s.x1 > xB)) continue;
      const zTop = at(0.45, NACA.c(0.45, m, 0.4))[2];
      shapes.push({ kind: 'saddle', id: `saddle:${b.id}`, boom: b.id, y, x0: xB, x1: xF, zTop, zBot: zAt(0.5 * (xF + xB)), gap });
    }
  }
  const straightBooms = shapes.filter((s) => s.kind === 'tube' && s.role !== 'crossShaft' && s.role !== 'nacelle' && s.role !== 'gear' && Math.abs(s.a[1] - s.b[1]) <= 1e-3);
  for (const n of shapes.filter((s) => s.kind === 'tube' && s.role === 'nacelle' && s.pivot && s.servo >= 0)) {
    const [px, py, pz] = n.pivot;
    for (const b of straightBooms) {
      const y = 0.5 * (b.a[1] + b.b[1]), bx0 = Math.min(b.a[0], b.b[0]), bx1 = Math.max(b.a[0], b.b[0]);
      if (Math.abs(py - y) > b.r || px < bx0 - b.r || px > bx1 + b.r) continue;
      const xs = Math.min(bx1, Math.max(bx0, px));
      const zb = b.a[2] + (b.b[2] - b.a[2]) * ((xs - b.a[0]) / ((b.b[0] - b.a[0]) || 1));
      const gap = Math.abs(pz - zb) - b.r - n.r;
      if (gap > SADDLE_MIN_GAP) shapes.push({ kind: 'post', id: `post:${n.id}`, x: xs, y, z0: zb, z1: pz, gap });
      break;
    }
  }
  // rotors: poses from the servo travel (δ = 0 is the hover pose of the built geometry; + tilts the disc forward)
  const servos = model.servos || [];
  const tilt = model.derived?.propClearance?.tilt || null;
  const rotors = model.rotors.map((r, i) => {
    const sv = r.tiltServo >= 0 ? servos[r.tiltServo] : null;
    const key = String(r.name).replace(/-[RLC]$/, '');
    const prop = params.rotors?.[key]?.prop || {};
    const hub = T(r.hub), pivot = T(r.pivot);
    const pose = (d) => (sv && d ? { hub: T(rotateAboutPivot(r.hub, r.pivot, r.hinge, d)), axis: rodrigues(r.axis, r.hinge, d) } : { hub, axis: r.axis });
    const tr = tilt?.rotors?.find((x) => x.rotorIndex === i) || null;
    return {
      index: i, name: r.name, key, role: sv ? 'tilt' : 'lift', pusher: !!r.pusher, spin: r.spin ?? 1, R: r.R, D: 2 * r.R,
      prop: prop.name || `${(2 * r.R / 0.0254).toFixed(0)} in`, hub, axis: r.axis, pivot, hinge: r.hinge,
      servo: sv ? { index: r.tiltServo, name: sv.name, minDeg: sv.min / DEG, maxDeg: sv.max / DEG, hoverDeg: (sv.hoverAngle ?? 0) / DEG, shared: !!sv.shared } : null,
      clearance: tr ? { strikeBackDeg: tr.strikeBackDeg, contactBackDeg: tr.contactBackDeg, strikeFwdDeg: tr.strikeFwdDeg, strikeFreeRange: tr.strikeFreeRange, minClearance: tr.minClearance, minOwner: tr.minOwner, minAtDeg: tr.minAtDeg } : null,
      pose,
      cantDeg: Math.acos(Math.min(1, Math.abs(unit3(r.axis)[2]))) / DEG,
    };
  });
  const contacts = shapes.filter((s) => s.kind === 'contact').map((s) => s.p);
  const groundZ = contacts.length ? Math.max(...contacts.map((p) => p[2])) : null;
  const d = model.derived || {};
  const pl = PLACEMENTS[short] || null;
  return {
    id, short, name: pl?.name || short, criterion: pl?.criterion || '—', summary: pl?.summary || '', kind: pl?.kind || null, of: pl?.of || null,
    model, shapes, rotors, cg: [off[0], off[1], off[2]], groundZ,
    facts: {
      mtow: d.mtow ?? model.mass, span: d.span, cgPctMAC: d.cgPercentMACCruise ?? d.cgPercentMAC, staticMargin: d.staticMargin,
      vStall: d.vStall, transport: d.transport?.summary || null, tiltServos: servos.filter((s) => s.kind === 'tilt').length,
      strikeFreeRange: tilt?.strikeFreeRange ?? null, contacts,
    },
  };
}

/** 3-D sample points of a shape (bounds). */
function shapePoints(s) {
  if (s.kind === 'panel' || s.kind === 'flap') return s.pts;
  if (s.kind === 'tube') return [s.a, s.b].flatMap((p) => [add3(p, [0, 0, s.r]), add3(p, [0, 0, -s.r]), add3(p, [0, s.r, 0]), add3(p, [0, -s.r, 0])]);
  if (s.kind === 'fuselage') return [add3(s.center, [s.length / 2, s.width / 2, s.height / 2]), add3(s.center, [-s.length / 2, -s.width / 2, -s.height / 2])];
  if (s.kind === 'box') return [add3(s.center, mul3(s.size, 0.5)), sub3(s.center, mul3(s.size, 0.5))];
  if (s.kind === 'contact') return [s.p];
  if (s.kind === 'saddle') return [[s.x0, s.y, s.zTop], [s.x1, s.y, s.zBot]];
  if (s.kind === 'post') return [[s.x, s.y, s.z0], [s.x, s.y, s.z1]];
  return [];
}
/** Tilt poses drawn for a rotor (deg): travel limits, hover, cruise (90° when inside the travel) and strike angles. */
function rotorPosesDeg(r) {
  if (!r.servo) return [0];
  const out = new Set([r.servo.minDeg, r.servo.maxDeg, r.servo.hoverDeg]);
  if (r.servo.maxDeg >= 90) out.add(90);
  return [...out];
}
/** Bounding box (datum frame, m) of a view model: every shape and every rotor disc over its drawn poses. */
export function viewBounds(vm) {
  const b = { xMin: Infinity, xMax: -Infinity, yMin: Infinity, yMax: -Infinity, zMin: Infinity, zMax: -Infinity };
  const acc = (p) => { b.xMin = Math.min(b.xMin, p[0]); b.xMax = Math.max(b.xMax, p[0]); b.yMin = Math.min(b.yMin, p[1]); b.yMax = Math.max(b.yMax, p[1]); b.zMin = Math.min(b.zMin, p[2]); b.zMax = Math.max(b.zMax, p[2]); };
  for (const s of vm.shapes) shapePoints(s).forEach(acc);
  for (const r of vm.rotors) for (const dg of rotorPosesDeg(r)) { const p = r.pose(dg * DEG); circle3(p.hub, p.axis, r.R, 36).forEach(acc); }
  acc(vm.cg);
  if (fin(vm.groundZ)) acc([b.xMin, 0, vm.groundZ + 0.012]);
  return b;
}
/** Common frame of several view models (union of the bounds, padded), so that every view has one scale and one origin. */
export function commonFrame(vms, pad = 0.05) {
  const f = { xMin: Infinity, xMax: -Infinity, yMin: Infinity, yMax: -Infinity, zMin: Infinity, zMax: -Infinity };
  for (const vm of vms) {
    const b = viewBounds(vm);
    for (const k of ['xMin', 'yMin', 'zMin']) f[k] = Math.min(f[k], b[k] - pad);
    for (const k of ['xMax', 'yMax', 'zMax']) f[k] = Math.max(f[k], b[k] + pad);
  }
  // symmetric span so the centre line sits mid-plan for every design
  const y = Math.max(Math.abs(f.yMin), Math.abs(f.yMax));
  f.yMin = -y; f.yMax = y;
  for (const k of Object.keys(f)) f[k] = Math.round(f[k] * 1000) / 1000;
  return f;
}
/** Screen mapping of a view: plan (from above, nose left, right wing up) or side (from port, nose left, up = up). */
export function viewport(kind, frame, S, ox, oy) {
  const X = (p) => ox + (frame.xMax - p[0]) * S;
  const Y = kind === 'plan' ? (p) => oy + (frame.yMax - p[1]) * S : (p) => oy + (p[2] - frame.zMin) * S;
  return { kind, S, ox, oy, X, Y, P: (p) => [X(p), Y(p)], w: (frame.xMax - frame.xMin) * S, h: (kind === 'plan' ? frame.yMax - frame.yMin : frame.zMax - frame.zMin) * S, frame };
}

// ---------------------------------------------------------------- geometry rendering
/** Projected tube (segment + radius) as a 2-D quad, or a circle when it points along the view direction. */
function tube2d(vp, s, o) {
  const a = vp.P(s.a), b = vp.P(s.b), r = s.r * vp.S;
  const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy);
  if (L < 0.5) return circle(a[0], a[1], Math.max(r, 0.8), { fill: o.fill, stroke: o.stroke, width: o.width });
  const nx = (-dy / L) * Math.max(r, 0.6), ny = (dx / L) * Math.max(r, 0.6);
  return poly([[a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny], [b[0] - nx, b[1] - ny], [a[0] - nx, a[1] - ny]], o);
}
/** CG symbol (quartered circle). */
function cgMark(x, y, r = 6) {
  return circle(x, y, r, { fill: SURFACE, stroke: INK, width: 1.2 })
    + `<path d="M${r2(x)} ${r2(y)}L${r2(x + r)} ${r2(y)}A${r} ${r} 0 0 0 ${r2(x)} ${r2(y - r)}Z" fill="${INK}"/>`
    + `<path d="M${r2(x)} ${r2(y)}L${r2(x - r)} ${r2(y)}A${r} ${r} 0 0 0 ${r2(x)} ${r2(y + r)}Z" fill="${INK}"/>`;
}
/** Arrow head at b pointing from a → b. */
function arrowHead(a, b, size, fill) {
  const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy) || 1, ux = dx / L, uy = dy / L;
  return poly([b, [b[0] - size * ux + 0.5 * size * uy, b[1] - size * uy - 0.5 * size * ux], [b[0] - size * ux - 0.5 * size * uy, b[1] - size * uy + 0.5 * size * ux]], { fill });
}
function fuselageOutline(vp, s) {
  const N = 40, c = s.center, L = s.length, W = s.width, H = s.height, upper = [], lower = [];
  for (let i = 0; i <= N; i++) {
    const t = (1 - Math.cos((Math.PI * i) / N)) / 2, [rho, dz] = fuselageProfile(s.src, t), x = c[0] + L / 2 - t * L;
    if (vp.kind === 'plan') { upper.push(vp.P([x, c[1] + (W / 2) * rho, c[2]])); lower.push(vp.P([x, c[1] - (W / 2) * rho, c[2]])); }
    else { upper.push(vp.P([x, c[1], c[2] + dz - (H / 2) * rho])); lower.push(vp.P([x, c[1], c[2] + dz + (H / 2) * rho])); }
  }
  return poly([...upper, ...lower.reverse()], { fill: GEO.fuselage, stroke: GEO.fuselageLine, width: 1 });
}
/** Wing section (NACA 4-digit, the panel's t/c and camber) at span station y, side view. */
function wingSection(vp, vm, y) {
  const pn = vm.shapes.find((s) => s.kind === 'panel' && s.group === 'wing' && (s.src.tipLE[1] - s.src.rootLE[1]) * (y - s.src.rootLE[1]) >= 0 && Math.abs(y - s.src.rootLE[1]) <= Math.abs(s.src.tipLE[1] - s.src.rootLE[1]) + 1e-9);
  if (!pn) return '';
  const p = pn.src, dy = p.tipLE[1] - p.rootLE[1], e = Math.abs(dy) < 1e-9 ? 0 : (y - p.rootLE[1]) / dy;
  const le = add3(p.rootLE, mul3(sub3(p.tipLE, p.rootLE), e)), ch = p.rootChord + (((p.tipChord ?? p.rootChord) - p.rootChord) * e);
  const cd = chordDir(p), n = unit3(p.normal || [0, 0, 1]), t = p.thickness ?? 0.12, m = p.camber ?? 0;
  const at = (xc, yc) => vp.P(add3(add3(le, mul3(cd, xc * ch)), mul3(n, -yc * ch)));
  const up = [], lo = [];
  for (let i = 0; i <= 30; i++) { const x = (1 - Math.cos((Math.PI * i) / 30)) / 2; up.push(at(x, NACA.c(x, m, 0.4) + NACA.t(x, t))); lo.push(at(x, NACA.c(x, m, 0.4) - NACA.t(x, t))); }
  return poly([...up, ...lo.reverse()], { fill: GEO.wing, stroke: GEO.wingLine, width: 1 });
}
/** Plan or side view of one design. o: { labels (rotor labels), spin (spin arrows), detail (posts, saddles, boxes) }. */
export function renderView(vm, vp, o = {}) {
  const { labels = true, spin = true, detail = true, thin = 1 } = o;
  const plan = vp.kind === 'plan';
  let out = '';
  const panelPoly = (s, fill) => {
    const pts = s.pts.map(vp.P);
    const area = Math.abs(pts.reduce((a, p, i) => a + p[0] * pts[(i + 1) % pts.length][1] - pts[(i + 1) % pts.length][0] * p[1], 0)) / 2;
    if (area < 2) return poly(pts, { stroke: GEO.wingLine, width: 2 * thin, cap: 'round' });   // edge-on panel → a line
    return poly(pts, { fill, stroke: GEO.wingLine, width: 0.8 * thin });
  };
  const tubes = vm.shapes.filter((s) => s.kind === 'tube');
  // 1. lifting surfaces (plan: wing under booms, as the browser thumbnails; side: fins first)
  const surf = vm.shapes.filter((s) => s.kind === 'panel');
  const flaps = vm.shapes.filter((s) => s.kind === 'flap');
  if (plan) {
    for (const s of surf.filter((x) => !x.vertical)) out += panelPoly(s, s.group === 'wing' ? GEO.wing : GEO.tail);
    for (const s of flaps.filter((x) => !x.vertical)) out += panelPoly(s, GEO.flap);
  } else {
    for (const s of surf.filter((x) => x.vertical)) out += panelPoly(s, GEO.tail);
    for (const s of flaps.filter((x) => x.vertical)) out += panelPoly(s, GEO.flap);
    for (const s of surf.filter((x) => !x.vertical)) out += panelPoly(s, s.group === 'wing' ? GEO.wing : GEO.tail);
  }
  // 2. payload / battery boxes (dashed, under the fuselage skin in plan; drawn after it in side for visibility)
  const boxes = detail ? vm.shapes.filter((s) => s.kind === 'box' && /payload|battery/.test(s.id)) : [];
  const boxSvg = () => boxes.map((s) => {
    const c = s.center, h = mul3(s.size, 0.5);
    const p0 = vp.P(plan ? [c[0] + h[0], c[1] + h[1], c[2]] : [c[0] + h[0], c[1], c[2] - h[2]]), p1 = vp.P(plan ? [c[0] - h[0], c[1] - h[1], c[2]] : [c[0] - h[0], c[1], c[2] + h[2]]);
    return rect(Math.min(p0[0], p1[0]), Math.min(p0[1], p1[1]), Math.abs(p1[0] - p0[0]), Math.abs(p1[1] - p0[1]), 'none', { stroke: GEO.box, dash: '3 2', width: 0.8 });
  }).join('');
  // 3. booms, pod beams, tail boom, cross-shaft (fairing quad in plan)
  for (const s of tubes.filter((t) => t.role !== 'nacelle' && t.role !== 'gear')) {
    if (s.role === 'crossShaft') {
      if (plan && s.chord > 0) {
        const xs = 0.3 * s.chord;
        out += poly([[s.a[0] + xs, s.a[1], s.a[2]], [s.b[0] + xs, s.b[1], s.b[2]], [s.b[0] + xs - s.chord, s.b[1], s.b[2]], [s.a[0] + xs - s.chord, s.a[1], s.a[2]]].map(vp.P), { fill: GEO.shaft, fillOpacity: 0.35, stroke: GEO.shaft, width: 0.8 });
      }
      out += tube2d(vp, s, { fill: GEO.shaft });
    } else out += tube2d(vp, s, { fill: GEO.boom });
  }
  // 4. fuselage (+ boxes), wing section at the boom station (side)
  const fusS = vm.shapes.find((s) => s.kind === 'fuselage');
  if (fusS) out += fuselageOutline(vp, fusS);
  out += boxSvg();
  if (!plan) {
    const boom = tubes.find((t) => t.role === 'boom' && Math.abs(t.a[1] - t.b[1]) < 1e-3 && t.a[1] < 0) || tubes.find((t) => t.role === 'boom');
    out += wingSection(vp, vm, boom ? Math.min(boom.a[1], boom.b[1]) : -0.001);
    // booms again over the section so the boom-to-wing gap reads; saddles and posts
    for (const s of tubes.filter((t) => t.role === 'boom' || t.role === 'podBeam' || t.role === 'tailboom')) out += tube2d(vp, s, { fill: GEO.boom });
    if (detail) {
      for (const s of vm.shapes.filter((x) => x.kind === 'saddle')) {
        const a = vp.P([s.x1, s.y, s.zTop]), b = vp.P([s.x0, s.y, s.zBot]);
        out += rect(Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1]), GEO.saddle, { opacity: 0.55, stroke: GEO.saddle, width: 0.6 });
      }
      for (const s of vm.shapes.filter((x) => x.kind === 'post')) {
        const a = vp.P([s.x, s.y, s.z0]), b = vp.P([s.x, s.y, s.z1]);
        out += line(a[0], a[1], b[0], b[1], { stroke: GEO.saddle, width: Math.max(2, 0.03 * vp.S) });
      }
    }
  }
  // 5. vertical surfaces in plan (edge-on lines over the booms)
  if (plan) {
    for (const s of surf.filter((x) => x.vertical)) out += panelPoly(s, GEO.tail);
    for (const s of flaps.filter((x) => x.vertical)) out += panelPoly(s, GEO.flap);
  }
  // 6. gear legs and contacts
  for (const s of tubes.filter((t) => t.role === 'gear')) out += tube2d(vp, s, { fill: GEO.gear });
  for (const s of vm.shapes.filter((x) => x.kind === 'contact')) { const p = vp.P(s.p); out += rect(p[0] - 2.5, p[1] - (plan ? 2.5 : 1.5), 5, plan ? 5 : 3, GEO.gear); }
  // 7. nacelles (hover pose)
  for (const s of tubes.filter((t) => t.role === 'nacelle')) out += tube2d(vp, s, { fill: GEO.nacelle });
  // 8. rotor discs: hover pose solid; side view adds the travel (limits dashed, cruise dotted, arc) and strike poses
  const color = (r) => (r.role === 'tilt' ? GEO.tilt : GEO.lift);
  const disc = (r, d, st) => poly(circle3(r.pose(d).hub, r.pose(d).axis, r.R, 72).map(vp.P), st);
  for (const r of vm.rotors) {
    const c = color(r);
    if (r.servo && !plan) {
      const near = r.hub[1] <= 1e-6;   // travel drawn once per mirrored pair (port side faces the viewer)
      if (near) {
        out += disc(r, r.servo.minDeg * DEG, { stroke: c, width: 1.2 * thin, dash: '5 3' });
        out += disc(r, r.servo.maxDeg * DEG, { stroke: c, width: 1.2 * thin, dash: '5 3' });
        if (r.servo.maxDeg >= 90 && r.servo.maxDeg !== 90) out += disc(r, 90 * DEG, { stroke: c, width: 1 * thin, dash: '1.5 2.5' });
        const sb = r.clearance?.strikeBackDeg;
        if (fin(sb) && sb >= r.servo.minDeg - 1e-9) out += disc(r, sb * DEG, { stroke: GEO.strike, width: 1.4 * thin, dash: '4 2' });
        // travel arc of the rotor axis about the pivot (radius 0.55 R)
        const arc = [];
        for (let k = 0; k <= 48; k++) { const dd = (r.servo.minDeg + ((r.servo.maxDeg - r.servo.minDeg) * k) / 48) * DEG; arc.push(vp.P(add3(r.pivot, mul3(unit3(rodrigues(r.axis, r.hinge, dd)), 0.55 * r.R)))); }
        out += poly(arc, { close: false, stroke: c, width: 1.2 * thin });
        out += arrowHead(arc[arc.length - 2], arc[arc.length - 1], 5 * thin, c) + arrowHead(arc[1], arc[0], 5 * thin, c);
        const pv = vp.P(r.pivot);
        out += circle(pv[0], pv[1], 3 * thin, { fill: SURFACE, stroke: c, width: 1.2 }) + circle(pv[0], pv[1], 0.9 * thin, { fill: c });
        if (labels) {
          const lp = arc[Math.round(arc.length * 0.62)];
          out += text(lp[0] - 6, lp[1] - 6, `${fmtDeg(r.servo.minDeg)}…${fmtDeg(r.servo.maxDeg)}°`, { size: 10, fill: c, anchor: 'end', halo: true });
        }
      }
    }
    out += disc(r, 0, { fill: c, fillOpacity: 0.1, stroke: c, width: 1.4 * thin, dash: r.pusher ? '6 2.5' : null });
    const hp = vp.P(r.hub);
    out += circle(hp[0], hp[1], 1.6 * thin, { fill: c });
  }
  // 9. plan: tilt hinge line, spin arrows, labels
  if (plan) {
    for (const r of vm.rotors) {
      const c = color(r);
      if (r.servo) {
        const a = vp.P(add3(r.pivot, mul3(r.hinge, 1.15 * r.R))), b = vp.P(add3(r.pivot, mul3(r.hinge, -1.15 * r.R)));
        out += line(a[0], a[1], b[0], b[1], { stroke: c, width: 1, dash: '7 2 1.5 2' });
      }
      if (spin) {
        // arc at 0.8 R centred on the outboard (or forward) side; arrow in the direction of rotation (spin +1 = +φ about the axis)
        const { e1, e2 } = discBasis(r.axis);
        const out3 = Math.abs(r.hub[1]) > 0.05 ? [0, Math.sign(r.hub[1]), 0] : [1, 0, 0];
        const phiC = Math.atan2(dot3(out3, e2), dot3(out3, e1)), span = 70 * DEG, sgn1 = r.spin >= 0 ? 1 : -1;
        const pts = circle3(r.hub, r.axis, 0.8 * r.R, 16, phiC - sgn1 * span / 2, sgn1 * span).map(vp.P);
        out += poly(pts, { close: false, stroke: c, width: 1.1 * thin }) + arrowHead(pts[pts.length - 2], pts[pts.length - 1], 5 * thin, c);
      }
      if (labels && r.hub[1] >= -1e-6) {
        const p = vp.P(add3(r.hub, [0, r.R, 0]));
        out += text(p[0], p[1] - 4, `${r.name} ${r.prop.split(' ')[0]}`, { size: 10, fill: c, anchor: 'middle', halo: true });
      }
    }
  }
  // 10. CG and ground
  const cg = vp.P(plan ? [vm.cg[0], 0, vm.cg[2]] : vm.cg);
  out += cgMark(cg[0], cg[1], Math.max(4, 5 * thin));
  if (!plan && fin(vm.groundZ)) {
    const gy = vp.Y([0, 0, vm.groundZ]);
    out += line(vp.ox, gy, vp.ox + vp.w, gy, { stroke: GEO.ground, width: 1 });
    for (let x = vp.ox + 4; x < vp.ox + vp.w; x += 9) out += line(x, gy, x - 5, gy + 5, { stroke: GEO.ground, width: 0.7 });
  }
  return out;
}
const fmtDeg = (d) => (Math.abs(d - Math.round(d)) < 1e-6 ? `${Math.round(d)}` : String(Math.round(d * 100) / 100)).replace('-', '−');

/** Pixels per metre of the per-design views and of the overview grids (one scale for every design). */
export const GEOMETRY_SCALE = 180;
export const GRID_SCALE = 82;

/** Axis triad and scale bar for a view. */
function viewFurniture(vp, kind, o = {}) {
  let out = rect(vp.ox, vp.oy, vp.w, vp.h, 'none', { stroke: GRID });
  const x0 = vp.ox + 10, y0 = vp.oy + vp.h - 12;
  // triad (plan only): x to the left (forward), y up; the side view carries the x ruler
  if (kind === 'plan') out += line(x0 + 26, y0, x0 + 2, y0, { stroke: INK2, width: 1 }) + arrowHead([x0 + 26, y0], [x0 + 2, y0], 5, INK2) + text(x0 + 2, y0 - 4, 'x', { size: 10 });
  if (kind === 'plan') out += line(x0 + 26, y0, x0 + 26, y0 - 22, { stroke: INK2 }) + arrowHead([x0 + 26, y0], [x0 + 26, y0 - 22], 5, INK2) + text(x0 + 30, y0 - 16, 'y', { size: 10 });
  if (o.scaleBar !== false) {
    const m = o.barM || (vp.S > 120 ? 0.5 : 1), bx = vp.ox + vp.w - 12 - m * vp.S, by = vp.oy + vp.h - 10;
    out += rect(bx, by - 3, m * vp.S / 2, 3, INK2) + rect(bx + m * vp.S / 2, by - 3, m * vp.S / 2, 3, SURFACE, { stroke: INK2, width: 0.8 }) + text(bx + m * vp.S / 2, by - 7, `${m} m`, { size: 10, anchor: 'middle' });
  }
  if (o.label) out += text(vp.ox + 8, vp.oy + 14, o.label, { size: 11, fill: INK, weight: 600 });
  return out;
}
/** x ruler (datum, m) under a side view. */
function xRuler(vp, y) {
  const f = vp.frame;
  let out = line(vp.ox, y, vp.ox + vp.w, y, { stroke: AXIS });
  for (let v = Math.ceil(f.xMin / 0.25) * 0.25; v <= f.xMax + 1e-9; v += 0.25) {
    const x = vp.X([v, 0, 0]), major = Math.abs(v / 0.5 - Math.round(v / 0.5)) < 1e-6;
    out += line(x, y, x, y + (major ? 5 : 3), { stroke: AXIS });
    if (major) out += text(x, y + 17, (Math.round(v * 100) / 100).toFixed(1).replace('-', '−'), { size: 10, anchor: 'middle' });
  }
  return out + text(vp.ox + vp.w / 2, y + 31, 'x, m (datum: wing-root quarter chord, positive forward)', { size: 11, anchor: 'middle' });
}
function geometryLegend(x, y, o = {}) {
  const rows = [
    [(cx, cy) => circle(cx + 9, cy - 4, 7, { fill: GEO.tilt, opacity: 0.1, stroke: GEO.tilt, width: 1.4 }), 'tilt rotor disc (hover pose), to scale'],
    [(cx, cy) => circle(cx + 9, cy - 4, 7, { fill: GEO.lift, opacity: 0.1, stroke: GEO.lift, width: 1.4 }), 'fixed lift rotor disc'],
    [(cx, cy) => circle(cx + 9, cy - 4, 7, { stroke: INK2, width: 1.4, dash: '6 2.5' }), 'pusher (prop behind the motor)'],
    [(cx, cy) => line(cx, cy - 4, cx + 18, cy - 4, { stroke: GEO.tilt, width: 1, dash: '7 2 1.5 2' }), 'tilt hinge line (plan)'],
    [(cx, cy) => line(cx, cy - 4, cx + 18, cy - 4, { stroke: GEO.tilt, width: 1.2, dash: '5 3' }), 'disc at the servo limits (side)'],
    [(cx, cy) => line(cx, cy - 4, cx + 18, cy - 4, { stroke: GEO.tilt, width: 1, dash: '1.5 2.5' }), 'disc at 90° cruise (side)'],
    [(cx, cy) => line(cx, cy - 4, cx + 18, cy - 4, { stroke: GEO.strike, width: 1.4, dash: '4 2' }), '10 mm strike angle inside the travel'],
    [(cx, cy) => tube2d({ P: (p) => p, S: 1 }, { a: [cx, cy - 4], b: [cx + 18, cy - 4], r: 2.5 }, { fill: GEO.boom }), 'boom / pod beam / tail boom'],
    [(cx, cy) => tube2d({ P: (p) => p, S: 1 }, { a: [cx, cy - 4], b: [cx + 18, cy - 4], r: 2.5 }, { fill: GEO.shaft }), 'tilt cross-shaft (fairing)'],
    [(cx, cy) => rect(cx + 3, cy - 10, 12, 12, GEO.saddle, { opacity: 0.55 }), 'wing saddle / tilt post (mesh rule)'],
    [(cx, cy) => rect(cx + 1, cy - 9, 16, 10, 'none', { stroke: GEO.box, dash: '3 2', width: 0.8 }), 'payload bay, battery'],
    [(cx, cy) => cgMark(cx + 9, cy - 4, 5), 'centre of gravity (MTOW, hover pose)'],
  ];
  let out = '';
  rows.forEach(([g, lab], i) => {
    const cy = y + i * (o.dy || 17);
    out += g(x, cy) + text(x + 26, cy, lab, { size: 11, fill: INK2 });
  });
  return out;
}
/** Fact lines of the info panel. */
function infoLines(vm) {
  const f = vm.facts, out = [];
  const tilt = vm.rotors.filter((r) => r.role === 'tilt'), lift = vm.rotors.filter((r) => r.role === 'lift');
  const st = (r) => `x ${sgn(r.hub[0], 3)} y ±${Math.abs(r.hub[1]).toFixed(3)} z ${sgn(r.hub[2], 3)} m`;
  out.push(['Mass and balance', `MTOW ${f.mtow.toFixed(2)} kg · span ${fin(f.span) ? f.span.toFixed(2) : '—'} m`]);
  out.push(['', `CG ${fin(f.cgPctMAC) ? f.cgPctMAC.toFixed(1) : '—'} % MAC (cruise pose) · static margin ${fin(f.staticMargin) ? (100 * f.staticMargin).toFixed(1) : '—'} %`]);
  if (tilt.length) {
    const r = tilt.find((q) => q.hub[1] >= 0) || tilt[0];
    out.push([`Tilt rotors (${tilt.length}${r.pusher ? ', pusher' : ''})`, `${r.prop} · Ø ${(r.D * 1000).toFixed(0)} mm`]);
    out.push(['', `hub ${st(r)}`]);
    if (r.cantDeg > 0.5) out.push(['', `axis cant ${r.cantDeg.toFixed(1)}° (hover pose)`]);
    out.push(['', `servo ${fmtDeg(r.servo.minDeg)}…${fmtDeg(r.servo.maxDeg)}° · ${f.tiltServos} tilt servo${f.tiltServos === 1 ? ' (collective)' : 's'}`]);
    const c = r.clearance;
    if (c) {
      const sf = Array.isArray(c.strikeFreeRange) ? `${fmtDeg(c.strikeFreeRange[0])}…${fmtDeg(c.strikeFreeRange[1])}°` : '—';
      out.push(['', `E4 strike-free ${sf} (≥ ${(TILT_STRIKE_MARGIN * 1000).toFixed(0)} mm)`]);
      out.push(['', `min clearance ${fin(c.minClearance) ? (c.minClearance * 1000).toFixed(1) : '—'} mm at ${fin(c.minAtDeg) ? fmtDeg(c.minAtDeg) : '—'}° (${c.minOwner || '—'})`]);
      if (fin(c.strikeBackDeg)) out.push(['', `strike ${fmtDeg(c.strikeBackDeg)}°${fin(c.contactBackDeg) ? `, contact ${fmtDeg(c.contactBackDeg)}°` : ''} (E4 sweep)`]);
    }
  }
  if (lift.length) {
    const r = lift.find((q) => q.hub[1] >= 0) || lift[0];
    out.push([`Lift rotors (${lift.length}${r.pusher ? ', pusher' : ''})`, `${r.prop} · Ø ${(r.D * 1000).toFixed(0)} mm`]);
    out.push(['', `hub ${st(r)}${r.cantDeg > 0.5 ? ` · cant ${r.cantDeg.toFixed(1)}°` : ''}`]);
  }
  const cs = f.contacts;
  if (cs.length) {
    const xs = [...new Set(cs.map((p) => p[0].toFixed(3)))].map(Number).sort((a, b) => b - a), ys = cs.map((p) => p[1]);
    out.push(['Gear', `${cs.length} contacts · x ${xs.map((x) => sgn(x, 3)).join(' / ')} m · track ${(Math.max(...ys) - Math.min(...ys)).toFixed(2)} m`]);
  }
  const extras = vm.shapes.filter((s) => s.kind === 'saddle').length, posts = vm.shapes.filter((s) => s.kind === 'post').length;
  if (extras || posts) out.push(['Mesh-rule parts', `${extras ? `${extras} wing saddle${extras > 1 ? 's' : ''}` : ''}${extras && posts ? ' · ' : ''}${posts ? `${posts} tilt post${posts > 1 ? 's' : ''}` : ''}`]);
  if (f.transport) out.push(['Transport', f.transport]);
  return out;
}

/** One design: plan + side view at GEOMETRY_SCALE in the common frame, facts and legend on the right. */
export function figView(vm, frame, o = {}) {
  const S = o.scale || GEOMETRY_SCALE;
  const left = 16, top = 64, gap = 26, infoW = 330;
  const vpP = viewport('plan', frame, S, left, top);
  const vpS = viewport('side', frame, S, left, top + vpP.h + gap);
  const W = Math.round(left + vpP.w + 20 + infoW), rulerY = vpS.oy + vpS.h + 6;
  let body = viewFurniture(vpP, 'plan', { label: 'Plan (from above)' }) + renderView(vm, vpP);
  body += viewFurniture(vpS, 'side', { label: 'Side (from port)', scaleBar: false }) + renderView(vm, vpS) + xRuler(vpS, rulerY);
  // info panel
  const ix = left + vpP.w + 20;
  let iy = top + 4;
  body += text(ix, iy + 10, vm.name, { size: 13, fill: INK, weight: 600 });
  iy += 28;
  const crit = vm.criterion === '—' ? (vm.kind === 'primary' ? 'reference' : 'sensitivity of the reference') : `criterion ${vm.criterion}${vm.kind === 'sensitivity' ? ` · sensitivity of ${vm.of}` : ''}`;
  body += text(ix, iy, crit, { size: 11, fill: INK2, italic: true });
  iy += 16;
  for (const l of wrap(vm.summary, 54).slice(0, 5)) { body += text(ix, iy, l, { size: 11, fill: INK2 }); iy += 14; }
  iy += 8;
  for (const [h, v] of infoLines(vm)) {
    if (h) { iy += 4; body += text(ix, iy, h, { size: 11, fill: INK, weight: 600 }); iy += 14; }
    for (const l of wrap(v, 56)) { body += text(ix + 8, iy, l, { size: 11, fill: INK2 }); iy += 14; }
  }
  const legY = Math.max(iy + 18, top + vpP.h + gap - 4);
  body += geometryLegend(ix, legY);
  const H = Math.round(Math.max(rulerY + 44, legY + 12 * 17 + 8));
  const subtitle = `built geometry (buildVehicle, as flown) in the datum frame · ${S} px/m (1 px = ${(1000 / S).toFixed(1)} mm), one scale and frame for every design · nose left`;
  return svgDoc(W, H, `Geometry: ${vm.name} (${vm.short})`, subtitle, body);
}

/** Grid of designs (plan above side, GRID_SCALE), one common frame; the last cell holds a short legend. */
export function figViewsGrid(vms, frame, o = {}) {
  const S = o.scale || GRID_SCALE, cols = o.cols || 4;
  const pw = (frame.xMax - frame.xMin) * S, ph = (frame.yMax - frame.yMin) * S, sh = (frame.zMax - frame.zMin) * S;
  const cellW = pw + 16, cellH = 22 + ph + 6 + sh + 18, left = 16, top = 64;
  const n = vms.length + 1, rows = Math.ceil(n / cols);
  const W = Math.round(left * 2 + cols * cellW), H = Math.round(top + rows * cellH + 30);
  let body = '';
  vms.forEach((vm, i) => {
    const cx = left + (i % cols) * cellW, cy = top + Math.floor(i / cols) * cellH;
    const vpP = viewport('plan', frame, S, cx, cy + 22), vpS = viewport('side', frame, S, cx, cy + 22 + ph + 6);
    body += text(cx, cy + 14, `${vm.short}${vm.criterion !== '—' ? ` (${vm.criterion})` : ''}`, { size: 12, fill: INK, weight: 600 });
    body += rect(vpP.ox, vpP.oy, vpP.w, vpP.h, 'none', { stroke: GRID }) + renderView(vm, vpP, { labels: false, spin: true, detail: false, thin: 0.75 });
    body += rect(vpS.ox, vpS.oy, vpS.w, vpS.h, 'none', { stroke: GRID }) + renderView(vm, vpS, { labels: false, detail: true, thin: 0.75 });
  });
  const li = vms.length, lx = left + (li % cols) * cellW, ly = top + Math.floor(li / cols) * cellH;
  body += text(lx, ly + 14, 'Legend', { size: 12, fill: INK, weight: 600 });
  body += geometryLegend(lx, ly + 36, { dy: 15 });
  const bar = 1, bx = lx + 8, by = ly + 36 + 12 * 15 + 6;
  body += rect(bx, by - 3, bar * S / 2, 3, INK2) + rect(bx + bar * S / 2, by - 3, bar * S / 2, 3, SURFACE, { stroke: INK2, width: 0.8 }) + text(bx + bar * S + 6, by, `${bar} m`, { size: 10 });
  body += text(16, H - 10, `Each cell: plan from above (nose left, right wing up) over the side view from port; ${S} px/m, one frame for all; side view shows the tilt travel (dashed discs, arc).`, { size: 11 });
  return svgDoc(W, H, o.title || 'Geometry overview: the reference and the ten variants', o.subtitle || `built geometry (buildVehicle) of the ${vms.length} designs at one scale; P = chosen for performance, M = manufacturing`, body);
}

/**
 * Minimum disc-to-structure clearance of one rotor over the back-tilt travel [δ, hover] (tiltClearanceSweep on a copy of
 * the model whose servo travel is [δ, hover]): the clearance seen when the servo reaches δ.
 */
export function backTiltClearance(model, rotorIndex, degs, stepDeg = 0.25) {
  const r = model.rotors[rotorIndex], j = r.tiltServo;
  return degs.map((d) => {
    const servos = model.servos.map((s, k) => (k === j ? { ...s, min: Math.min(d, 0) * DEG, max: (s.hoverAngle ?? 0) } : s));
    const sw = tiltClearanceSweep({ ...model, servos }, { stepDeg });
    const x = sw.rotors.find((q) => q.rotorIndex === rotorIndex || q.rotor === r.name);
    return { deg: d, clearance: x ? x.minClearance : null, owner: x ? x.minOwner : null };
  });
}
/** ref-asbuilt prop strike: zoomed side view of the front pod over the back-tilt travel + clearance vs tilt angle. */
export function figStrike(vm, o = {}) {
  const r = vm.rotors.find((q) => q.role === 'tilt' && q.hub[1] < 0) || vm.rotors.find((q) => q.role === 'tilt');
  if (!r) return null;
  const sweep = tiltClearanceSweep(vm.model, { stepDeg: 0.25, extendDeg: 10 });
  const sr = sweep.rotors.find((q) => q.rotorIndex === r.index);
  const strike = sr?.strikeBackDeg, contact = sr?.contactBackDeg, clip = -15, lim = r.servo.minDeg;
  const degs = o.degs || Array.from({ length: 49 }, (_, k) => -k * 0.5);   // 0 … −24°
  const curve = backTiltClearance(vm.model, r.index, degs);
  // zoom frame around the pod (side view, x and z of the disc over 0 … −30°, the boom and the wing section)
  const S = o.scale || 1100;
  const zf = { xMin: r.pivot[0] - 0.36, xMax: r.pivot[0] + 0.33, yMin: -1, yMax: 1, zMin: r.pivot[2] - 0.17, zMax: r.pivot[2] + 0.1 };
  const left = 16, top = 72, vp = viewport('side', zf, S, left, top);
  let body = `<clipPath id="zoomclip"><rect x="${r2(vp.ox)}" y="${r2(vp.oy)}" width="${r2(vp.w)}" height="${r2(vp.h)}"/></clipPath>`;
  body += rect(vp.ox, vp.oy, vp.w, vp.h, 'none', { stroke: GRID });
  let g = '';
  // structure near the pod: wing section at the rotor's station, the boom, the nacelle (hover), gear leg
  const boom = vm.shapes.find((s) => s.kind === 'tube' && s.role === 'boom' && Math.abs(s.a[1] - r.hub[1]) < 0.02);
  g += wingSection(vp, vm, r.hub[1]);
  if (boom) g += tube2d(vp, boom, { fill: GEO.boom });
  for (const s of vm.shapes.filter((x) => x.kind === 'tube' && x.role === 'gear' && Math.abs(x.a[1] - r.hub[1]) < 0.02)) g += tube2d(vp, s, { fill: GEO.gear });
  const nac = vm.shapes.find((s) => s.kind === 'tube' && s.role === 'nacelle' && s.rotor === r.index);
  const poses = [[0, GEO.tilt, null, 'hover 0°'], [clip, INK2, '5 3', `F7 clip ${clip}°`], ...(fin(strike) ? [[strike, AMBER, '6 2', `strike ${fmtDeg(strike)}° (10 mm)`]] : []), ...(fin(contact) ? [[contact, GEO.strike, '2 2', `contact ${fmtDeg(contact)}°`]] : []), [lim, GEO.strike, null, `as-built limit ${fmtDeg(lim)}°`]];
  for (const [d, c, dash, lab] of poses) {
    const p = r.pose(d * DEG);
    if (nac) g += tube2d(vp, { a: rotateAboutPivot(nac.a, r.pivot, r.hinge, d * DEG), b: rotateAboutPivot(nac.b, r.pivot, r.hinge, d * DEG), r: nac.r }, { fill: d === 0 ? GEO.nacelle : 'none', stroke: c, width: 0.8 });
    g += poly(circle3(p.hub, p.axis, r.R, 96).map(vp.P), { stroke: c, width: d === 0 || d === lim ? 2 : 1.6, dash });
  }
  // rear blade tip (aft-most rim point) of each pose: a dot; the pose key sits in a legend box (top right)
  for (const [d, c] of poses) {
    const p = r.pose(d * DEG), { e1, e2 } = discBasis(p.axis);
    let best = null;
    for (let k = 0; k < 360; k++) { const q = add3(p.hub, add3(mul3(e1, r.R * Math.cos(k * DEG)), mul3(e2, r.R * Math.sin(k * DEG)))); if (!best || q[0] < best[0]) best = q; }
    const t = vp.P(best);
    g += circle(t[0], t[1], 2.6, { fill: c, stroke: SURFACE, width: 0.8 });
  }
  body += `<g clip-path="url(#zoomclip)">${g}</g>`;
  const lx = vp.ox + vp.w - 196, lyy = vp.oy + 12;
  body += rect(lx - 8, lyy - 2, 198, poses.length * 16 + 22, SURFACE, { stroke: GRID, opacity: 0.92 });
  body += text(lx, lyy + 12, 'disc pose (tilt δ), rear tip = dot', { size: 10, fill: INK, weight: 600 });
  poses.forEach(([, c, dash, lab], k) => { const y = lyy + 30 + k * 16; body += line(lx, y - 4, lx + 26, y - 4, { stroke: c, width: 2, dash }) + text(lx + 32, y, lab, { size: 11, fill: INK }); });
  const pv = vp.P(r.pivot);
  body += circle(pv[0], pv[1], 4, { fill: SURFACE, stroke: GEO.tilt, width: 1.4 }) + circle(pv[0], pv[1], 1.3, { fill: GEO.tilt }) + text(pv[0] + 7, pv[1] - 6, 'tilt hinge', { size: 10, halo: true });
  if (boom) { const bp = vp.P([r.hub[0] - 0.2, r.hub[1], boom.a[2] + boom.r]); body += text(bp[0], bp[1] + 16, `${boom.id} (Ø ${(2 * boom.r * 1000).toFixed(0)} mm)`, { size: 10, halo: true, anchor: 'middle' }); }
  body += text(vp.ox + 8, vp.oy + 14, `Front pod ${r.name}, side view from port, ${S} px/m (1 px = ${(1000 / S).toFixed(2)} mm)`, { size: 11, fill: INK, weight: 600 });
  const sb = vp.ox + 12, sby = vp.oy + vp.h - 10, m = 0.1;
  body += rect(sb, sby - 3, m * S / 2, 3, INK2) + rect(sb + m * S / 2, sby - 3, m * S / 2, 3, SURFACE, { stroke: INK2, width: 0.8 }) + text(sb + m * S / 2, sby - 7, '100 mm', { size: 10, anchor: 'middle' });
  // clearance chart
  const cx = left + 54, cy = top + vp.h + 52, cw = vp.w - 80, chh = 190;
  const xs = degs, ys = curve.map((c) => c.clearance).filter(fin).map((v) => v * 1000);
  const xd = [Math.min(...xs), 0], yd = [Math.min(-5, Math.floor(Math.min(...ys) / 5) * 5), Math.max(10, Math.ceil(Math.max(...ys) / 10) * 10)];
  const sx = (v) => cx + ((v - xd[0]) / (xd[1] - xd[0])) * cw, sy = (v) => cy + chh - ((v - yd[0]) / (yd[1] - yd[0])) * chh;
  body += text(cx - 40, cy - 14, 'Disc-to-structure clearance over the back-tilt travel (E4 sweep, 0.25° steps)', { size: 13, fill: INK, weight: 600 });
  for (const t of niceTicks(yd[0], yd[1], 5)) body += line(cx, sy(t), cx + cw, sy(t)) + text(cx - 6, sy(t) + 4, t, { anchor: 'end', size: 11 });
  for (const t of niceTicks(xd[0], xd[1], 6)) body += line(sx(t), cy + chh, sx(t), cy + chh + 4, { stroke: AXIS }) + text(sx(t), cy + chh + 17, String(t).replace('-', '−'), { anchor: 'middle', size: 11 });
  body += line(cx, cy + chh, cx + cw, cy + chh, { stroke: AXIS });
  body += text(cx + cw / 2, cy + chh + 34, 'tilt angle δ, deg (0 = hover, negative = back-tilt)', { anchor: 'middle' }) + text(cx - 38, cy + chh / 2, 'clearance, mm', { anchor: 'middle', rotate: -90 });
  body += rect(sx(xd[0]), cy, sx(lim) - sx(xd[0]), chh, '#f7f7f7');
  body += text(sx(xd[0]) + 4, cy + 12, 'beyond the as-built travel', { size: 10 });
  body += line(cx, sy(TILT_STRIKE_MARGIN * 1000), cx + cw, sy(TILT_STRIKE_MARGIN * 1000), { stroke: AMBER, width: 1.5, dash: '6 4' }) + text(cx + cw - 4, sy(TILT_STRIKE_MARGIN * 1000) - 5, `${(TILT_STRIKE_MARGIN * 1000).toFixed(0)} mm strike margin`, { size: 11, anchor: 'end', halo: true });
  body += line(cx, sy(0), cx + cw, sy(0), { stroke: GEO.strike, width: 1.5 }) + text(cx + cw - 4, sy(0) + 14, 'contact (0 mm)', { size: 11, anchor: 'end', fill: GEO.strike, halo: true });
  for (const [d, c, lab, dy] of [[clip, INK2, `F7 clip ${clip}°`, 0], [lim, GEO.strike, `as-built ${fmtDeg(lim)}°`, 13]]) body += line(sx(d), cy, sx(d), cy + chh, { stroke: c, width: 1.2, dash: '4 3' }) + text(sx(d) + 4, cy + 24 + dy, lab, { size: 10, fill: c, halo: true });
  // the sweep measures clearance, not penetration: the curve stops at the first angle with clearance ≤ 0
  const shown = [];
  for (const c of curve.filter((q) => fin(q.clearance))) { shown.push(c); if (c.clearance <= 0) break; }
  const pts = shown.map((c) => [sx(c.deg), sy(Math.max(0, c.clearance) * 1000)]);
  body += poly(pts, { close: false, stroke: BLUE, width: 2 });
  const last = shown[shown.length - 1];
  if (last && last.clearance <= 0) body += text(sx(last.deg) + 8, sy(0) + 14, 'disc meets the structure (penetration not computed)', { size: 10, fill: GEO.strike, halo: true });
  for (const [d, c] of [[strike, AMBER], [contact, GEO.strike]]) if (fin(d)) { const q = curve.find((k) => Math.abs(k.deg - d) < 0.26) || null; if (q && fin(q.clearance)) body += circle(sx(d), sy(Math.max(0, q.clearance) * 1000), 4, { fill: c, stroke: SURFACE, width: 1.5 }); }
  const owner = sr?.ownerBack || curve.find((c) => c.deg === lim)?.owner || '—';
  const foot = [
    `Disc = the 3-D prop circle (Ø ${(r.D * 1000).toFixed(0)} mm) turned about the tilt hinge (pivot x ${sgn(r.pivot[0], 3)}, z ${sgn(r.pivot[2], 3)} m, datum); closest structure: ${owner}.`,
    `Strike / contact angles: tiltClearanceSweep (stepDeg 0.25, extendDeg 10). Curve = minimum clearance over [δ, 0], i.e. with the servo travel cut at δ.`,
    `The primary reference clips the travel at ${clip}° (F7); ref-asbuilt keeps the as-built ${fmtDeg(lim)}° and so can reach the strike and contact angles in flight.`,
  ];
  const H = Math.round(cy + chh + 50 + foot.length * 14);
  foot.forEach((f, i) => { body += text(16, H - 8 - (foot.length - 1 - i) * 14, f, { size: 11 }); });
  return { svg: svgDoc(Math.round(Math.max(vp.w + 32, 800)), H, 'Prop strike of the as-built reference: front tilt travel vs the boom', `${vm.id}: servo travel ${fmtDeg(lim)}…${fmtDeg(r.servo.maxDeg)}°; strike ${fin(strike) ? fmtDeg(strike) : '—'}°, contact ${fin(contact) ? fmtDeg(contact) : '—'}° (E4 sweep, 10 mm margin)`, body), strike, contact, limit: lim, curve };
}

/** Every geometry figure: { 'view-<id>': svg, 'views-all': svg, 'views-sensitivities': svg, 'ref-asbuilt-strike': svg }. */
export function buildGeometryFigures(o = {}) {
  const designs = o.designs || [...PRIMARY_DESIGNS, ...SENSITIVITY_DESIGNS];
  const vms = designs.map((d) => viewModel(d));
  const frame = o.frame || commonFrame(vms);
  const out = {};
  for (const vm of vms) out[`view-${vm.short}`] = figView(vm, frame);
  const prim = vms.filter((v) => PRIMARY_DESIGNS.includes(v.id)), sens = vms.filter((v) => SENSITIVITY_DESIGNS.includes(v.id));
  if (prim.length) out['views-all'] = figViewsGrid(prim, frame);
  if (sens.length) out['views-sensitivities'] = figViewsGrid(sens, frame, { title: 'Geometry overview: sensitivity designs', subtitle: `built geometry of the ${sens.length} sensitivity designs (each changes geometry or the tilt travel); same scale as views-all` });
  const ab = vms.find((v) => v.short === 'ref-asbuilt');
  if (ab && o.strike !== false) out['ref-asbuilt-strike'] = figStrike(ab).svg;
  return { figures: out, frame, vms };
}

// ---------------------------------------------------------------- uncertainty study (final)
export const UC_PRIMARY = Object.freeze([
  ['missionEnergyWh', 'Mission energy', 'low'], ['hoverPowerW', 'Hover power', 'low'],
  ['cruisePowerW', 'Cruise power ≡ Wh/km', 'low'], ['enduranceMin', 'Endurance 15 °C', 'high'],
]);
export const UC_SECONDARY = Object.freeze([
  ['enduranceColdMin', 'Endurance cold', 'high'], ['tw', 'T/W', 'high'], ['twBalanced', 'Balanced T/W', 'high'], ['mtow', 'MTOW', 'low'],
]);
/** Forest panels of the paired uncertainty study: Δ to ref (% of ref), nominal dot, median tick, 90 % bar, 95 % whisker. */
export function figUncertainty(study, metrics = UC_PRIMARY, o = {}) {
  const pl = study?.summary?.placement ?? study?.placement;
  if (!pl || !Array.isArray(pl.pairs)) return null;
  const pairs = pl.pairs.filter((p) => p.b === (pl.ref || REF));
  const vs = pairs.map((p) => p.a);
  const level = pl.level ?? study.meta?.level ?? 0.9;
  const x0 = 134, pw = 156, gap = 22, rh = 38, y0 = 108;
  let out = '';
  metrics.forEach(([id, title, better], k) => {
    const vals = pairs.flatMap((p) => { const m = p.metrics?.[id]; return m ? [m.nominalPct, ...(m.interval95Pct || m.intervalPct || [])] : []; }).filter(fin);
    const lim = Math.max(4, Math.ceil(Math.max(0, ...vals.map(Math.abs)) / 2) * 2);
    const px = x0 + k * (pw + gap), sx = (v) => px + ((Math.max(-lim, Math.min(lim, v)) + lim) / (2 * lim)) * pw;
    out += text(px + pw / 2, y0 - 36, title, { anchor: 'middle', size: 13, fill: INK, weight: 600 });
    out += text(px + pw / 2, y0 - 21, better === 'low' ? 'lower is better' : 'higher is better', { anchor: 'middle', size: 10 });
    out += rect(sx(-1), y0 - 8, sx(1) - sx(-1), vs.length * rh + 8, '#efefef');
    for (const t of [-3, 3]) out += line(sx(t), y0 - 8, sx(t), y0 + vs.length * rh, { stroke: AXIS, dash: '4 3' });
    out += line(sx(0), y0 - 8, sx(0), y0 + vs.length * rh, { stroke: INK2 });
    for (const t of niceTicks(-lim, lim, 4)) out += line(sx(t), y0 + vs.length * rh, sx(t), y0 + vs.length * rh + 4, { stroke: AXIS }) + text(sx(t), y0 + vs.length * rh + 16, `${t > 0 ? '+' : ''}${t}`.replace('-', '−'), { anchor: 'middle', size: 11 });
    pairs.forEach((p, j) => {
      const m = p.metrics?.[id], cy = y0 + j * rh + 11;
      if (!m || !fin(m.nominalPct)) { out += text(sx(0), cy + 4, 'no value', { anchor: 'middle', size: 10 }); return; }
      const i95 = m.interval95Pct, i90 = m.intervalPct;
      if (Array.isArray(i95) && i95.every(fin)) out += line(sx(i95[0]), cy, sx(i95[1]), cy, { stroke: AXIS, width: 1.2 }) + line(sx(i95[0]), cy - 3, sx(i95[0]), cy + 3, { stroke: AXIS }) + line(sx(i95[1]), cy - 3, sx(i95[1]), cy + 3, { stroke: AXIS });
      const excl = Array.isArray(i90) && i90.every(fin) && (i90[0] > 0 || i90[1] < 0);
      if (Array.isArray(i90) && i90.every(fin)) out += line(sx(i90[0]), cy, sx(i90[1]), cy, { stroke: INK2, width: 3, cap: 'round' });
      if (fin(m.medianPct)) out += line(sx(m.medianPct), cy - 6, sx(m.medianPct), cy + 6, { stroke: INK, width: 1.5 });
      out += circle(sx(m.nominalPct), cy, 4.5, { fill: excl ? INK : SURFACE, stroke: excl ? SURFACE : INK, width: 1.5 });
      const clipped = [m.nominalPct, ...(i90 || [])].some((v) => Math.abs(v) > lim);
      out += text(px + pw / 2, cy + 19, `${sgn(m.nominalPct, 2)} [${sgn(i90?.[0], 2)}, ${sgn(i90?.[1], 2)}]${clipped ? ' ›' : ''}`, { anchor: 'middle', size: 10, fill: INK2 });
    });
  });
  vs.forEach((v, j) => { out += text(x0 - 8, y0 + j * rh + 15, shortId(v), { anchor: 'end', size: 12, fill: INK }); });
  const W = x0 + metrics.length * (pw + gap) - gap + 16, h = y0 + vs.length * rh + 84;
  out += text(x0 + (metrics.length * (pw + gap) - gap) / 2, h - 52, 'Δ to ref, % of the reference value', { anchor: 'middle' });
  out += text(16, h - 34, `Dot = nominal Δ (filled when the ${Math.round(level * 100)} % interval excludes 0), tick = median of the ${study.meta?.draws ?? '—'} paired draws, thick bar = ${Math.round(level * 100)} % interval,`, { size: 11 });
  out += text(16, h - 20, `thin whisker = 95 %; text = nominal [${Math.round(level * 100)} % interval]; grey band = the 1 % tie floor, dashed = ±3 % (PLAN §4.4 tiers). › = clipped at the axis.`, { size: 11 });
  out += text(16, h - 6, o.note || 'Cruise power at the fixed design speed, so its Δ equals the Wh/km Δ. Model uncertainty only: verdicts also need the flown Δ (PLAN §4.4).', { size: 11 });
  return svgDoc(Math.max(800, W), h, o.title || 'Paired uncertainty: energy and power of every variant against the reference', `uncertainty study (${study.meta?.draws ?? '—'} common draws, seed ${study.meta?.seed ?? '—'}, ${pl.e1Dim ?? '—'} dimensions), each variant paired with ref on the same draws`, out);
}

// ---------------------------------------------------------------- results access
/** Read a results.jsonl file (one resultLine per line). */
export function readResults(file) {
  const lines = readFileSync(file, 'utf8').split('\n').filter((l) => l.trim()).map((l) => JSON.parse(l));
  return lines;
}
/** Partial-data status of a set of result lines: missing runs (no metrics, no error) and lines computed outside the campaign. */
export function partialInfo(lines) {
  const missing = lines.filter((l) => !l.metrics && !l.error).length;
  const scratch = lines.filter((l) => l.filledInScratch).length;
  const byGroup = {};
  for (const l of lines) { const g = (byGroup[l.group] ||= { n: 0, missing: 0 }); g.n++; if (!l.metrics && !l.error) g.missing++; }
  return { total: lines.length, missing, scratch, partial: missing > 0 || scratch > 0, byGroup };
}
const partialNote = (pi) => (pi?.partial ? `PARTIAL DATA (${pi.total - pi.missing}/${pi.total} runs${pi.scratch ? `, ${pi.scratch} outside the campaign` : ''}): test only` : null);
const subtitleOf = (base, pi) => [partialNote(pi), base].filter(Boolean).join(' · ');
const withM = (lines) => lines.filter((l) => l.metrics);
const mean = (xs) => { const v = xs.filter(fin); return v.length ? v.reduce((a, b) => a + b, 0) / v.length : null; };
/** Paired Δ of runs matched by the campaign's pairing key (placementPairKey): mean difference in % of the reference mean. */
export function pairedDelta(refLines, varLines, pick) {
  const byKey = new Map(refLines.map((l) => [placementPairKey(l), l]));
  const a = [], b = [];
  for (const l of varLines) {
    const r = byKey.get(placementPairKey(l));
    if (!r?.metrics || !l.metrics) continue;
    const x = pick(r.metrics), y = pick(l.metrics);
    if (fin(x) && fin(y)) { a.push(x); b.push(y); }
  }
  const ma = mean(a), mb = mean(b);
  return { n: a.length, meanRef: ma, meanVar: mb, deltaPct: fin(ma) && ma ? (100 * (mb - ma)) / ma : null };
}
/** Success counts { k, n, missing } of lines under a criterion on the metrics. */
export function counts(lines, ok) {
  const c = { k: 0, n: 0, missing: 0 };
  for (const l of lines) { if (!l.metrics) { c.missing++; continue; } c.n++; if (ok(l.metrics)) c.k++; }
  return c;
}
const firedAll = (l) => !l.metrics || (l.metrics.faults || []).every((f) => f.fired);
/**
 * Wind envelope of one design (windEnvelope of src/analysis/campaign.js on result lines): the largest wind w such that at
 * EVERY wind ≤ w and every direction flown there the success rate is ≥ 2/3 (RULES.envelopePass); null = fails at the first.
 */
export function envelopeOf(lines, winds, ok) {
  let env = null;
  const cells = {};
  for (const w of winds) {
    const rw = lines.filter((l) => l.tags?.w === w);
    const dirs = [...new Set(rw.map((l) => l.tags.dir))].sort((a, b) => a - b);
    let allOk = dirs.length > 0;
    cells[w] = {};
    for (const d of dirs) {
      const c = counts(rw.filter((l) => l.tags.dir === d), ok);
      cells[w][d] = c;
      if (!(c.n > 0 && c.k / c.n >= RULES.envelopePass - 1e-12)) allOk = false;
    }
    if (allOk && env === (winds[winds.indexOf(w) - 1] ?? null)) env = w;
  }
  return { env, cells };
}
/** Content signature of a run (the run-key fields a result line carries; maxTime / steady / modelMod are not in the line). */
const runSig = (l) => stableStringify({ ...keyFields(l), maxTime: null, steady: false, modelMod: undefined });
/**
 * G8 result lines of the whole grid. expandPlacement keeps one spec per run key, so a G8 run identical to an earlier group's
 * run is listed in results.jsonl under that group only: the calm cell (w = 0: calm air, the G8 transition-test) under G2
 * (growth 0, calm) and the 6.5 m/s / 90° cell under G1 (the operations wind). The campaign's G8 aggregation finds them by
 * key; here they are re-attached by content: the run-key fields (keyFields) of a G8 line of the same design and seed with
 * the cell's environment (calmEnv / windEnv(w, dir, { seed }), as P_GROUPS.G8 builds it). A cell run that is not in the
 * file is added as missing (metrics null), so a partial file shows it as pending, never as absent.
 */
export function g8Lines(lines) {
  const g8 = lines.filter((l) => l.group === 'G8');
  if (!g8.length) return g8;
  const cell = (d, s, w, dir) => `${d}|${s}|${w}|${dir}`;
  const have = new Set(g8.map((l) => cell(l.design, l.seed, l.tags?.w, l.tags?.dir)));
  const winds = [...new Set([0, ...g8.map((l) => l.tags?.w)])].filter(fin), dirs = [...new Set(g8.map((l) => l.tags?.dir))].filter(fin);
  const index = new Map();
  for (const l of lines) if (l.group !== 'S' && l.group !== 'G8' && l.method === 'flown') { const k = runSig(l); if (!index.has(k)) index.set(k, l); }
  const out = [...g8], templ = new Map();
  for (const l of g8) if (!templ.has(`${l.design}|${l.seed}`)) templ.set(`${l.design}|${l.seed}`, l);
  for (const t of templ.values()) {
    for (const w of winds) for (const dir of w === 0 ? [0] : dirs) {
      if (have.has(cell(t.design, t.seed, w, dir))) continue;
      const q = { ...t, env: w === 0 ? calmEnv() : windEnv(w, dir, { seed: t.seed }), tags: { w, dir } };
      const m = index.get(runSig(q));
      out.push(m ? { ...m, group: 'G8', tags: { w, dir }, aliasOf: m.group } : { ...q, key: null, metrics: null, outcome: 'missing', aliasOf: null });
    }
  }
  return out;
}
const holdOk = (m) => !m.crashed && m.finished && fin(m.gustCtrlMaxM) && m.gustCtrlMaxM < RULES.holdLimitM;
const safeOk = dg1Ok((m) => m.outcome === 'safe landing');
const nominalTrim = (lines, d) => lines.find((l) => l.design === d && l.metrics && (l.group === 'P0' || l.group === 'G6') && l.tags?.part === 'trim-nominal')?.metrics || null;

// ---------------------------------------------------------------- data figures
/** Energy class Δ per variant: campaign value (dot) with the uncertainty interval (bar) and nominal (diamond); verdict colour from the verdicts file. */
export function figEnergyDeltas(lines, study, verdicts, pi) {
  const pl = study?.summary?.placement ?? study?.placement ?? null;
  const ucOf = (v, m) => pl?.pairs?.find((p) => p.a === v && p.b === REF)?.metrics?.[m] || null;
  const vd = verdicts ? normalizeVerdicts(verdicts) : null;
  const Vd = designSpeed(REF);
  const G6 = (d) => lines.find((l) => l.group === 'G6' && l.design === d && l.tags?.part === 'verify' && l.tags?.plan === 'reference');
  const g5 = (d) => lines.filter((l) => l.group === 'G5' && l.design === d && l.tags?.part === 'flown' && l.tags?.V === Vd);
  const tr = nominalTrim(lines, REF);
  const rows = VARIANTS.map((v) => {
    const tv = nominalTrim(lines, v);
    const pct = (a, b) => (fin(a) && fin(b) && a ? 100 * (b / a - 1) : null);
    const mr = G6(REF)?.metrics, mv = G6(v)?.metrics;
    const pd = pairedDelta(g5(REF), g5(v), (m) => (doneWh(m) != null && fin(m.cruiseW) ? m.cruiseW / (3.6 * Vd) : null));
    return {
      v,
      mission: { d: pct(doneWh(mr), doneWh(mv)), src: 'G6 flown', uc: ucOf(v, 'missionEnergyWh'), col: 'mission' },
      whkm: { d: pd.n ? pd.deltaPct : null, src: `G5 ${Vd} m/s, ${pd.n} pairs`, uc: ucOf(v, 'cruisePowerW'), col: 'whkm', n: pd.n },
      hover: { d: pct(tr?.hoverW, tv?.hoverW), src: 'trim', uc: ucOf(v, 'hoverPowerW'), col: 'hover' },
      endurance: { d: pct(tr?.enduranceMin, tv?.enduranceMin), src: 'trim', uc: ucOf(v, 'enduranceMin'), col: 'endurance' },
    };
  });
  const ids = [['mission', 'Mission energy (G6)'], ['whkm', `Cruise Wh/km (G5, ${Vd} m/s)`], ['hover', 'Hover power (trim)'], ['endurance', 'Endurance (trim)']];
  const any = rows.some((r) => ids.some(([id]) => fin(r[id].d)));
  if (!any) return null;
  const x0 = 134, pw = 150, gap = 26, rh = 30, y0 = 100;
  let out = '';
  ids.forEach(([id, title], k) => {
    const vals = rows.flatMap((r) => [r[id].d, r[id].uc?.nominalPct, ...(r[id].uc?.intervalPct || [])]).filter(fin);
    const lim = Math.max(4, Math.ceil(Math.max(0, ...vals.map(Math.abs)) / 2) * 2);
    const px = x0 + k * (pw + gap), sx = (v) => px + ((Math.max(-lim, Math.min(lim, v)) + lim) / (2 * lim)) * pw;
    out += text(px + pw / 2, y0 - 22, title, { anchor: 'middle', size: 12, fill: INK, weight: 600 });
    out += rect(sx(-1), y0 - 6, sx(1) - sx(-1), rows.length * rh + 6, '#efefef');
    for (const t of [-3, 3]) out += line(sx(t), y0 - 6, sx(t), y0 + rows.length * rh, { stroke: AXIS, dash: '4 3' });
    out += line(sx(0), y0 - 6, sx(0), y0 + rows.length * rh, { stroke: INK2 });
    for (const t of niceTicks(-lim, lim, 4)) out += text(sx(t), y0 + rows.length * rh + 16, `${t > 0 ? '+' : ''}${t}`.replace('-', '−'), { anchor: 'middle', size: 11 });
    rows.forEach((r, j) => {
      const c = r[id], cy = y0 + j * rh + rh / 2 - 4;
      const iv = c.uc?.intervalPct;
      if (Array.isArray(iv) && iv.every(fin)) out += line(sx(iv[0]), cy, sx(iv[1]), cy, { stroke: INK2, width: 2.5, cap: 'round' });
      if (fin(c.uc?.nominalPct)) { const x = sx(c.uc.nominalPct); out += poly([[x, cy - 5], [x + 4, cy], [x, cy + 5], [x - 4, cy]], { fill: AXIS, stroke: INK2, width: 0.8 }); }
      if (!fin(c.d)) { out += text(px + pw - 2, cy + 4, 'not flown', { anchor: 'end', size: 9 }); return; }
      const verdict = vd?.rows.find((x) => x.id === r.v)?.cells?.[c.col]?.verdict || null;
      const fill = verdict && VERDICT_FILL[verdict] && verdict !== 'tie' ? VERDICT_FILL[verdict] : SURFACE;
      out += circle(sx(c.d), cy, 5, { fill, stroke: fill === SURFACE ? INK : SURFACE, width: 1.5 });
      out += text(px + pw / 2, cy + 15, sgnPct(c.d, 2), { anchor: 'middle', size: 9, fill: INK2 });
    });
  });
  rows.forEach((r, j) => { out += text(x0 - 8, y0 + j * rh + rh / 2, shortId(r.v), { anchor: 'end', size: 12, fill: INK }); });
  const W = x0 + ids.length * (pw + gap) - gap + 16, h = y0 + rows.length * rh + 74;
  out += text(x0 + (ids.length * (pw + gap) - gap) / 2, h - 38, 'Δ to ref, % (lower is better for energy and power, higher for endurance)', { anchor: 'middle' });
  out += text(16, h - 20, `Dot = campaign Δ (G6 flown reference plan seed 0; G5 paired seeds, cruiseW / (3.6 V); trim nominal), ${vd ? 'filled in the verdict colour of the verdicts file' : 'hollow: no verdicts file given'};`, { size: 11 });
  out += text(16, h - 6, 'bar = paired 90 % interval and diamond = nominal Δ of the uncertainty study; grey band = 1 % tie floor; dashed = ±3 %.', { size: 11 });
  return svgDoc(Math.max(800, W), h, 'Energy and power: campaign Δ with the paired uncertainty', subtitleOf(`results.jsonl, uncertainty.json${vd ? ', verdicts' : ''}`, pi), out);
}

/** G5 power curves: small multiples per variant, trim sweep (lines) and flown points (mean of the seeds) vs ref. */
export function figG5(lines, pi) {
  const trimRows = (d) => lines.find((l) => l.group === 'G5' && l.design === d && l.tags?.part === 'trim' && l.metrics)?.metrics?.rows || [];
  const flown = (d) => {
    const by = {};
    for (const l of lines.filter((x) => x.group === 'G5' && x.design === d && x.tags?.part === 'flown' && x.metrics)) {
      const w = doneWh(l.metrics) != null && fin(l.metrics.cruiseW) ? l.metrics.cruiseW : null;
      if (w != null) (by[l.tags.V] ||= []).push(w);
    }
    return Object.entries(by).map(([V, ws]) => ({ V: Number(V), P: mean(ws), n: ws.length })).sort((a, b) => a.V - b.V);
  };
  const tp = (rows) => rows.map((r) => [r.V, r.P ?? r.powerW ?? r.P_W ?? r.W]).filter((p) => fin(p[0]) && fin(p[1]));
  const ref = { trim: tp(trimRows(REF)), flown: flown(REF) };
  const all = VARIANTS.map((v) => ({ v, trim: tp(trimRows(v)), flown: flown(v) }));
  if (!ref.trim.length && !ref.flown.length && !all.some((a) => a.trim.length || a.flown.length)) return null;
  const xsAll = [...ref.trim, ...all.flatMap((a) => a.trim)].map((p) => p[0]).concat([...ref.flown, ...all.flatMap((a) => a.flown)].map((p) => p.V));
  const ysAll = [...ref.trim, ...all.flatMap((a) => a.trim)].map((p) => p[1]).concat([...ref.flown, ...all.flatMap((a) => a.flown)].map((p) => p.P));
  const xd = [Math.floor(Math.min(...xsAll)), Math.ceil(Math.max(...xsAll))];
  const ylo = Math.min(...ysAll), yhi = Math.max(...ysAll), pad = (yhi - ylo || 1) * 0.08;
  const yd = [Math.max(0, Math.floor((ylo - pad) / 20) * 20), Math.ceil((yhi + pad) / 20) * 20];
  const cols = 5, pw = 124, ph = 110, sh = 44, gx = 36, gy = 112, left = 62, top = 116;
  const Vd = designSpeed(REF);
  const flownLines = (d, V) => lines.filter((l) => l.group === 'G5' && l.design === d && l.tags?.part === 'flown' && l.tags?.V === V);
  const flownW = (m) => (doneWh(m) != null && fin(m.cruiseW) ? m.cruiseW : null);
  // Δ % of the variant vs ref: trim sweep at the common speeds, flown paired seeds per commanded speed
  const deltas = all.map((a) => {
    const trim = a.trim.map(([V, P]) => { const r = ref.trim.find((q) => q[0] === V); return r ? [V, 100 * (P / r[1] - 1)] : null; }).filter(Boolean);
    const Vs = [...new Set(a.flown.map((p) => p.V))];
    const flown = Vs.map((V) => { const pd = pairedDelta(flownLines(REF, V), flownLines(a.v, V), flownW); return pd.n ? { V, d: pd.deltaPct, n: pd.n } : null; }).filter(Boolean);
    return { trim, flown };
  });
  const dAll = deltas.flatMap((d) => [...d.trim.map((p) => p[1]), ...d.flown.map((p) => p.d)]).filter(fin);
  const dLim = Math.max(3, Math.ceil(Math.max(0, ...dAll.map(Math.abs))));
  let out = '';
  // legend (two rows)
  out += line(16, 62, 38, 62, { stroke: AXIS, width: 2 }) + text(44, 66, 'ref trim sweep', { fill: INK, size: 11 });
  out += line(150, 62, 172, 62, { stroke: BLUE, width: 2 }) + text(178, 66, 'variant trim sweep', { fill: INK, size: 11 });
  out += circle(310, 62, 4, { fill: SURFACE, stroke: INK2, width: 1.5 }) + text(320, 66, 'ref flown (mean of the seeds)', { fill: INK, size: 11 });
  out += circle(500, 62, 4, { fill: BLUE, stroke: SURFACE, width: 1.5 }) + text(510, 66, 'variant flown', { fill: INK, size: 11 });
  out += rect(16, 76, 22, 8, '#efefef') + text(44, 84, `lower strip: Δ to ref, % (±1 % band; trim line, flown paired dots); dashed = design speed ${Vd} m/s`, { fill: INK, size: 11 });
  all.forEach((a, i) => {
    const px = left + (i % cols) * (pw + gx), py = top + Math.floor(i / cols) * (ph + sh + gy);
    const sx = (v) => px + ((v - xd[0]) / (xd[1] - xd[0] || 1)) * pw, sy = (v) => py + ph - ((v - yd[0]) / (yd[1] - yd[0] || 1)) * ph;
    out += text(px, py - 8, shortId(a.v), { size: 12, fill: INK, weight: 600 });
    for (const t of niceTicks(yd[0], yd[1], 4)) out += line(px, sy(t), px + pw, sy(t)) + (i % cols === 0 ? text(px - 5, sy(t) + 4, t, { anchor: 'end', size: 10 }) : '');
    out += line(px, py + ph, px + pw, py + ph, { stroke: AXIS }) + line(sx(Vd), py, sx(Vd), py + ph, { stroke: AXIS, dash: '3 3' });
    if (ref.trim.length) out += poly(ref.trim.map((p) => [sx(p[0]), sy(p[1])]), { close: false, stroke: AXIS, width: 2 });
    if (a.trim.length) out += poly(a.trim.map((p) => [sx(p[0]), sy(p[1])]), { close: false, stroke: BLUE, width: 2 });
    for (const p of ref.flown) out += circle(sx(p.V), sy(p.P), 3.5, { fill: SURFACE, stroke: INK2, width: 1.4 });
    for (const p of a.flown) out += circle(sx(p.V), sy(p.P), 3.5, { fill: BLUE, stroke: SURFACE, width: 1.2 });
    // Δ strip
    const y1 = py + ph + 8, dy = (v) => y1 + sh / 2 - (Math.max(-dLim, Math.min(dLim, v)) / dLim) * (sh / 2);
    out += rect(px, dy(1), pw, dy(-1) - dy(1), '#efefef') + line(px, dy(0), px + pw, dy(0), { stroke: AXIS }) + line(sx(Vd), y1, sx(Vd), y1 + sh, { stroke: AXIS, dash: '3 3' });
    if (i % cols === 0) out += text(px - 5, dy(dLim) + 8, `+${dLim}`, { anchor: 'end', size: 9 }) + text(px - 5, dy(0) + 3, '0', { anchor: 'end', size: 9 }) + text(px - 5, dy(-dLim), `−${dLim}`, { anchor: 'end', size: 9 });
    const d = deltas[i];
    if (d.trim.length) out += poly(d.trim.map((p) => [sx(p[0]), dy(p[1])]), { close: false, stroke: BLUE, width: 1.6 });
    for (const p of d.flown) out += circle(sx(p.V), dy(p.d), 3, { fill: BLUE, stroke: SURFACE, width: 1 });
    for (const t of niceTicks(xd[0], xd[1], 4)) out += line(sx(t), y1 + sh, sx(t), y1 + sh + 3, { stroke: AXIS }) + text(sx(t), y1 + sh + 14, t, { anchor: 'middle', size: 10 });
    const tR = ref.trim.find((p) => p[0] === Vd)?.[1], tV = a.trim.find((p) => p[0] === Vd)?.[1], fd = d.flown.find((p) => p.V === Vd);
    out += text(px, y1 + sh + 30, `Δ@${Vd}: trim ${fin(tR) && fin(tV) ? sgnPct(100 * (tV / tR - 1)) : '—'}`, { size: 10 });
    out += text(px, y1 + sh + 43, `flown ${fd ? `${sgnPct(fd.d)} (${fd.n} pairs)` : '—'}`, { size: 10 });
  });
  const rowsN = Math.ceil(all.length / cols), h = top + rowsN * (ph + sh + gy) - 8;
  out += text(left - 44, top + ph / 2, 'electrical power, W', { anchor: 'middle', rotate: -90 });
  out += text(16, h - 36, 'x = airspeed, m/s. Trim: steady level flight (G5 sweep). Flown: commanded speed of the G5 transition-cruise mission,', { size: 11 });
  out += text(16, h - 22, 'power = mean of the steady cruise window, completed runs only. Δ = variant vs ref in % of ref (flown: paired seeds,', { size: 11 });
  out += text(16, h - 8, 'mean difference over the ref mean, as the campaign pairs them).', { size: 11 });
  return svgDoc(left + cols * (pw + gx), h, 'Cruise power curves: every variant against the reference (G5)', subtitleOf('trim sweep and flown points', pi), out);
}

/** G8 envelope roses: per design a half-rose (direction 0…180°, ordinal wind rings), pass fraction colour, envelope arc. */
export function figG8(lines, pi, o = {}) {
  const g8 = g8Lines(lines);
  if (!withM(g8).length) return null;
  const winds = [...new Set(g8.map((l) => l.tags?.w))].filter(fin).sort((a, b) => a - b);
  const dirs = [...new Set(g8.map((l) => l.tags?.dir))].filter(fin).sort((a, b) => a - b);
  const designs = PRIMARY_DESIGNS.filter((d) => g8.some((l) => l.design === d));
  const ok = dg1Ok(missionOk), okS = dg1Ok(missionOk, true);
  const envRef = envelopeOf(g8.filter((l) => l.design === REF), winds, ok).env;
  const cols = 4, R = 92, cw = 2 * R + 40, left = 22, top = 124;
  const band = R / winds.length;
  let out = '';
  // legend
  const fr = [0, 1 / 3, 2 / 3, 1];
  out += text(16, 66, 'Pass fraction of the seeds in the cell (D-G1 mission success):', { size: 11, fill: INK });
  fr.forEach((f, i) => { out += rect(370 + i * 64, 56, 16, 12, SEQ[Math.round(f * 6)], { stroke: AXIS, width: 0.5 }) + text(390 + i * 64, 66, f === 0 ? '0' : f === 1 ? '1' : `${Math.round(f * 3)}/3`, { size: 11 }); });
  out += rect(370 + 4 * 64, 56, 16, 12, SURFACE, { stroke: AXIS, dash: '2 2' }) + text(390 + 4 * 64, 66, 'not flown', { size: 11 });
  out += line(16, 84, 38, 84, { stroke: INK, width: 2.2, dash: '6 3' }) + text(44, 88, 'envelope (≥ 2/3 in every direction at every wind up to it)', { size: 11, fill: INK });
  out += line(420, 84, 442, 84, { stroke: AXIS, width: 2, dash: '2 2' }) + text(448, 88, 'ref envelope', { size: 11, fill: INK });
  const arcPath = (cx, cy, r0, r1, a0, a1) => {
    // angles: direction in deg, 0 = up (headwind side), 180 = down; drawn on the right half
    const P = (r, a) => [cx + r * Math.sin(a * DEG), cy - r * Math.cos(a * DEG)];
    const p1 = P(r1, a0), p2 = P(r1, a1), p3 = P(r0, a1), p4 = P(r0, a0);
    return `M${r2(p1[0])} ${r2(p1[1])}A${r2(r1)} ${r2(r1)} 0 0 1 ${r2(p2[0])} ${r2(p2[1])}L${r2(p3[0])} ${r2(p3[1])}${r0 > 0 ? `A${r2(r0)} ${r2(r0)} 0 0 0 ${r2(p4[0])} ${r2(p4[1])}` : ''}Z`;
  };
  designs.forEach((d, i) => {
    const cx = left + (i % cols) * cw + 30, cy = top + Math.floor(i / cols) * (2 * R + 70) + R + 14;
    const rr = g8.filter((l) => l.design === d);
    const e = envelopeOf(rr, winds, ok), es = envelopeOf(rr, winds, okS);
    out += text(cx - 22, cy - R - 16, `${shortId(d)}`, { size: 12, fill: INK, weight: 600 });
    winds.forEach((w, wi) => {
      const r0 = wi * band, r1 = (wi + 1) * band;
      const ds = [...new Set(rr.filter((l) => l.tags.w === w).map((l) => l.tags.dir))].sort((a, b) => a - b);
      const sectors = ds.length <= 1 ? [[ds[0] ?? 0, 0, 180]] : ds.map((dd, k) => [dd, k === 0 ? 0 : (ds[k - 1] + dd) / 2, k === ds.length - 1 ? 180 : (dd + ds[k + 1]) / 2]);
      for (const [dd, a0, a1] of sectors) {
        const c = counts(rr.filter((l) => l.tags.w === w && l.tags.dir === dd), ok);
        const fill = c.n ? SEQ[Math.round((c.k / c.n) * 6)] : SURFACE;
        out += `<path d="${arcPath(cx, cy, r0, r1, a0, a1)}" fill="${fill}" stroke="${SURFACE}" stroke-width="0.8"${c.n ? '' : ` stroke-dasharray="2 2"`}/>`;
      }
    });
    // rings labels (wind) on the left edge, direction labels
    winds.forEach((w, wi) => { if (wi > 0) out += text(cx - 4, cy - (wi + 0.5) * band + 3, w, { size: 8.5, anchor: 'end' }); });
    for (const a of dirs) { const p = [cx + (R + 9) * Math.sin(a * DEG), cy - (R + 9) * Math.cos(a * DEG) + 3]; out += text(p[0], p[1], `${a}°`, { size: 9, anchor: a === 0 || a === 180 ? 'middle' : 'start' }); }
    out += line(cx, cy - R, cx, cy + R, { stroke: AXIS, width: 0.8 });
    const envArc = (env, st) => {
      if (env == null) return '';
      const r = (winds.indexOf(env) + 1) * band;
      return `<path d="M${r2(cx)} ${r2(cy - r)}A${r2(r)} ${r2(r)} 0 0 1 ${r2(cx)} ${r2(cy + r)}" fill="none" stroke="${st.stroke}" stroke-width="${st.width}" stroke-dasharray="${st.dash}"/>`;
    };
    if (d !== REF) out += envArc(envRef, { stroke: AXIS, width: 2, dash: '2 2' });
    out += envArc(e.env, { stroke: INK, width: 2.2, dash: '6 3' });
    out += text(cx - 22, cy + R + 20, `envelope ${e.env != null ? `${e.env} m/s` : 'none'}${es.env !== e.env ? ` (strict: ${es.env != null ? `${es.env} m/s` : 'none'})` : ''}`, { size: 11, fill: INK });
    const n = counts(rr, ok);
    out += text(cx - 22, cy + R + 34, `${n.n} runs${n.missing ? `, ${n.missing} missing` : ''}`, { size: 10 });
  });
  const rowsN = Math.ceil(designs.length / cols), h = top + rowsN * (2 * R + 70) + 36;
  out += text(16, h - 22, `Radius = mean wind ${winds.join(' / ')} m/s (equal rings, inside out; the centre is calm); angle = wind direction (\u201cfrom\u201d, deg, as the campaign's G8 scenarios).`, { size: 11 });
  out += text(16, h - 8, 'none = fails at the calm point. Strict = the D-G1 robustness check with DOMAIN-only runs counted as failures (shown only where it differs).', { size: 11 });
  return svgDoc(left + cols * cw, h, o.title || 'Wind envelope roses: transition mission in wind (G8)', subtitleOf(`D-G1 mission success per wind × direction cell, ${[...new Set(g8.map((l) => l.seed))].length} CRN seeds per cell`, pi), out);
}

/** G9 hover hold: controller hold error (max of the run) vs mean wind at the primary gust, per variant vs ref. */
export function figG9(lines, pi, o = {}) {
  const g9 = lines.filter((l) => l.group === 'G9');
  if (!withM(g9).length) return null;
  const gusts = [...new Set(g9.map((l) => l.tags?.A))].filter(fin);
  const A = o.gust ?? (gusts.includes(3.5) ? 3.5 : gusts.sort((a, b) => a - b)[0]);
  const rr = g9.filter((l) => l.tags?.A === A);
  const winds = [...new Set(rr.map((l) => l.tags?.w))].filter(fin).sort((a, b) => a - b);
  const stat = (d) => winds.map((w) => {
    const ms = rr.filter((l) => l.design === d && l.tags.w === w && l.metrics).map((l) => l.metrics);
    const vals = ms.map((m) => (holdOk(m) || (fin(m.gustCtrlMaxM) && !m.crashed) ? m.gustCtrlMaxM : null)).filter(fin);
    return { w, n: ms.length, mean: mean(vals), max: vals.length ? Math.max(...vals) : null, min: vals.length ? Math.min(...vals) : null, lost: ms.filter((m) => m.crashed || !m.finished).length, ok: ms.filter(holdOk).length };
  });
  const designs = PRIMARY_DESIGNS.filter((d) => rr.some((l) => l.design === d && l.metrics));
  if (!designs.length) return null;
  const sRef = stat(REF);
  const yMax = 3, cols = 4, pw = 150, ph = 120, gx = 40, gy = 74, left = 62, top = 124;
  const ok = dg1Ok(holdOk);
  const envRef = envelopeOf(rr.filter((l) => l.design === REF), winds, ok).env;
  let out = '';
  out += line(16, 66, 38, 66, { stroke: AXIS, width: 2 }) + rect(44, 60, 18, 10, AXIS, { opacity: 0.35 }) + text(68, 70, 'ref: mean (line), min…max of the runs (band)', { fill: INK, size: 11 });
  out += line(330, 66, 352, 66, { stroke: BLUE, width: 2 }) + rect(358, 60, 18, 10, BLUE, { opacity: 0.18 }) + text(382, 70, 'variant', { fill: INK, size: 11 });
  out += text(450, 70, '× = runs lost / not finished (count)', { fill: INK, size: 11 });
  out += line(16, 84, 38, 84, { stroke: RED, width: 1.5, dash: '6 4' }) + text(44, 88, `${RULES.holdLimitM} m hold limit (SKY3-009b)`, { fill: INK, size: 11 });
  designs.forEach((d, i) => {
    const px = left + (i % cols) * (pw + gx), py = top + Math.floor(i / cols) * (ph + gy);
    const sx = (v) => px + ((v - winds[0]) / ((winds[winds.length - 1] - winds[0]) || 1)) * pw, sy = (v) => py + ph - (Math.min(yMax, v) / yMax) * ph;
    const st = stat(d);
    out += text(px, py - 8, shortId(d), { size: 12, fill: INK, weight: 600 });
    for (const t of [0, 1, 2, 3]) out += line(px, sy(t), px + pw, sy(t)) + (i % cols === 0 ? text(px - 5, sy(t) + 4, t, { anchor: 'end', size: 10 }) : '');
    for (const w of winds) out += line(sx(w), py + ph, sx(w), py + ph + 3, { stroke: AXIS }) + text(sx(w), py + ph + 14, w, { anchor: 'middle', size: 10 });
    out += line(px, py + ph, px + pw, py + ph, { stroke: AXIS }) + line(px, sy(RULES.holdLimitM), px + pw, sy(RULES.holdLimitM), { stroke: RED, width: 1.2, dash: '6 4' });
    const bandOf = (s, c, op) => { const pts = s.filter((q) => fin(q.min) && fin(q.max)); return pts.length > 1 ? poly([...pts.map((q) => [sx(q.w), sy(q.max)]), ...pts.slice().reverse().map((q) => [sx(q.w), sy(q.min)])], { fill: c, fillOpacity: op }) : ''; };
    const lineOf = (s, c) => { const pts = s.filter((q) => fin(q.mean)); return pts.length ? poly(pts.map((q) => [sx(q.w), sy(q.mean)]), { close: false, stroke: c, width: 2 }) : ''; };
    if (d !== REF) out += bandOf(sRef, AXIS, 0.35) + lineOf(sRef, AXIS);
    out += bandOf(st, d === REF ? AXIS : BLUE, d === REF ? 0.35 : 0.18) + lineOf(st, d === REF ? INK2 : BLUE);
    for (const q of st) if (q.lost) out += text(sx(q.w), sy(yMax) + 10, `×${q.lost}`, { anchor: 'middle', size: 10, fill: RED, weight: 700 });
    const e = envelopeOf(rr.filter((l) => l.design === d), winds, ok).env;
    out += text(px, py + ph + 30, `hold limiting wind ${e ?? '< ' + winds[0]} m/s${d !== REF ? ` (ref ${envRef ?? '—'})` : ''}`, { size: 10, fill: INK });
    const n = counts(rr.filter((l) => l.design === d), () => true);
    out += text(px, py + ph + 43, `${n.n} runs${n.missing ? `, ${n.missing} missing` : ''}`, { size: 10 });
  });
  const rowsN = Math.ceil(designs.length / cols), h = top + rowsN * (ph + gy) + 36;
  out += text(left - 44, top + ph / 2, 'max controller hold error, m', { anchor: 'middle', rotate: -90 });
  out += text(16, h - 22, `x = mean wind, m/s, with a ${A} m/s gust; every direction and seed pooled (runs lost are left out of the band); y clipped at ${yMax} m.`, { size: 11 });
  out += text(16, h - 8, `Limiting wind = the envelope rule (≥ 2/3 of the runs in every direction at every wind up to it) on hold < ${RULES.holdLimitM} m with D-G1.`, { size: 11 });
  return svgDoc(left + cols * (pw + gx), h, `Hover hold in wind: ${A} m/s gust (G9)`, subtitleOf(`G9 hover-hold runs, ${[...new Set(rr.map((l) => l.seed))].length} CRN seeds × ${[...new Set(rr.map((l) => l.tags.dir))].length} directions`, pi), out);
}

/** Wilson-bar matrix: rows × columns, each cell a 0…1 track with the 95 % interval, the rate and k/n. */
function survivalMatrix({ title, subtitle, rows, cols, cell, foot = [], extra = null }) {
  const x0 = 136, cw = 104, rh = 24, y0 = 110;
  const W = Math.max(800, x0 + cols.length * cw + (extra ? extra.w : 0) + 16);
  let out = '';
  cols.forEach((c, i) => { c.label.split('|').forEach((l, k, a) => { out += text(x0 + i * cw + cw / 2, y0 - 12 - (a.length - 1 - k) * 13, l, { anchor: 'middle', size: 11, fill: INK, weight: 600 }); }); });
  if (extra) extra.head.split('|').forEach((l, k, a) => { out += text(x0 + cols.length * cw + extra.w / 2, y0 - 12 - (a.length - 1 - k) * 13, l, { anchor: 'middle', size: 11, fill: INK, weight: 600 }); });
  rows.forEach((r, j) => {
    const y = y0 + j * rh;
    if (j % 2 === 0) out += rect(16, y, W - 32, rh, '#fafafa');
    out += text(x0 - 8, y + rh / 2 + 4, r.label, { anchor: 'end', size: 12, fill: r.ref ? INK : INK2, weight: r.ref ? 600 : 400 });
    cols.forEach((c, i) => {
      const cx = x0 + i * cw, k = cell(r, c);
      const tx = (v) => cx + 8 + v * (cw - 54);
      out += line(tx(0), y + rh / 2, tx(1), y + rh / 2, { stroke: GRID, width: 3 });
      if (!k || !k.n) { out += text(cx + cw - 42, y + rh / 2 + 4, k?.missing ? `${k.missing} pend.` : 'not run', { size: 9 }); return; }
      const w = wilson(k.k, k.n);
      out += line(tx(w.lo), y + rh / 2, tx(w.hi), y + rh / 2, { stroke: INK2, width: 2 });
      const p = k.k / k.n, col = p >= 0.999 ? '#0aac23' : p <= 0.001 ? RED : AMBER;
      out += circle(tx(p), y + rh / 2, 4, { fill: col, stroke: SURFACE, width: 1.2 });
      out += text(cx + cw - 42, y + rh / 2 + 4, `${k.k}/${k.n}`, { size: 10, fill: INK });
    });
    if (extra) out += extra.cell(r, x0 + cols.length * cw, y, rh);
  });
  const h = y0 + rows.length * rh + 26 + foot.length * 14;
  foot.forEach((f, i) => { out += text(16, h - 8 - (foot.length - 1 - i) * 14, f, { size: 11 }); });
  return svgDoc(W, h, title, subtitle, out);
}
/** G12 motor failure survival per design × condition (95 % Wilson), ref-asbuilt hover row from the S group. */
export function figG12(lines, pi) {
  const g12 = lines.filter((l) => l.group === 'G12');
  if (!withM(g12).length) return null;
  const conds = ['fail hover', 'fail front', 'fail cruise', 'fail back', 'degrade 50% hover', 'degrade 50% cruise'].filter((c) => g12.some((l) => l.tags?.cond === c));
  const ab = lines.filter((l) => l.group === 'S' && l.tags?.sens === 'ref-asbuilt' && l.tags?.base === 'G12');
  const rows = PRIMARY_DESIGNS.map((d) => ({ id: d, label: shortId(d), ref: d === REF, lines: g12.filter((l) => l.design === d) }));
  if (ab.length) rows.splice(1, 0, { id: 'ab', label: 'ref-asbuilt (S)', lines: ab });
  const unfired = g12.concat(ab).filter((l) => l.metrics && !firedAll(l)).length;
  const cell = (r, c) => counts(r.lines.filter((l) => l.tags?.cond === c.id && firedAll(l)), safeOk);
  const lab = { 'fail hover': 'fail|hover', 'fail front': 'fail|front trans.', 'fail cruise': 'fail|cruise', 'fail back': 'fail|back trans.', 'degrade 50% hover': '50 % thrust|hover', 'degrade 50% cruise': '50 % thrust|cruise' };
  return survivalMatrix({
    title: 'Motor failure: safe-landing rate per phase (G12)', subtitle: subtitleOf('one rotor out or at 50 % per run, rotors and winds pooled', pi),
    rows, cols: conds.map((c) => ({ id: c, label: lab[c] || c })), cell,
    foot: ['Dot = safe-landing rate (D-G1: safe landing AND no operational-limit violation; green 100 %, red 0 %, amber between);',
      'bar = 95 % Wilson interval; k/n = safe runs / runs. No design has fault detection or re-allocation (inherent tolerance).',
      `Runs whose fault never fired are left out (${unfired}). ref-asbuilt (servo to −20°): hover conditions only, flown in group S.`],
  });
}
/** G14 servo-fault survival per design × fault family, plus the rate-weighted tilt exposure N_tilt × (1 − survival). */
export function figG14(lines, pi) {
  const g14 = lines.filter((l) => l.group === 'G14');
  if (!withM(g14).length) return null;
  const parts = [['surface', 'surface|jam/slow/float'], ['tilt-jam', 'tilt servo|jam'], ['tilt-slow', 'tilt servo|slow ×0.25'], ['all', 'all cases|pooled']].filter(([id]) => id === 'all' || g14.some((l) => l.tags?.part === id));
  const nTilt = (d) => { try { return viewModelLite(d).tiltServos; } catch { return null; } };
  const rows = PRIMARY_DESIGNS.map((d) => ({ id: d, label: shortId(d), ref: d === REF, lines: g14.filter((l) => l.design === d && firedAll(l)), nTilt: nTilt(d) }));
  const ok = dg1Ok((m) => m.outcome === 'safe landing');
  const cell = (r, c) => counts(c.id === 'all' ? r.lines : r.lines.filter((l) => l.tags?.part === c.id), ok);
  const extra = {
    w: 150, head: 'tilt exposure|N_tilt × (1 − p)',
    cell: (r, x, y, rh) => {
      const c = counts(r.lines.filter((l) => l.tags?.part === 'tilt-jam'), ok);
      if (!c.n || !fin(r.nTilt)) return text(x + 75, y + rh / 2 + 4, '—', { anchor: 'middle', size: 10 });
      const w = wilson(c.k, c.n), e = r.nTilt * (1 - c.k / c.n), lo = r.nTilt * (1 - w.hi), hi = r.nTilt * (1 - w.lo);
      const sx = (v) => x + 8 + (v / 2) * 90;
      return line(sx(0), y + rh / 2, sx(2), y + rh / 2, { stroke: GRID, width: 3 }) + line(sx(lo), y + rh / 2, sx(Math.min(2, hi)), y + rh / 2, { stroke: INK2, width: 2 }) + circle(sx(e), y + rh / 2, 4, { fill: INK, stroke: SURFACE, width: 1.2 }) + text(x + 146, y + rh / 2 + 4, `${e.toFixed(2)} (N ${r.nTilt})`, { anchor: 'end', size: 10, fill: INK });
    },
  };
  return survivalMatrix({
    title: 'Servo faults: safe-landing rate per fault family (G14)', subtitle: subtitleOf('surface jam / slow / float; tilt jam (4 phases); tilt slow (transitions)', pi),
    rows, cols: parts.map(([id, label]) => ({ id, label })), cell, extra,
    foot: ['Dot = safe-landing rate (D-G1), bar = 95 % Wilson interval, k/n = safe runs / runs; runs whose fault never fired are left out.',
      'Tilt exposure = N_tilt × (1 − tilt-jam survival) on a 0…2 track, bar from the Wilson interval of the survival',
      '(collective-shaft has one tilt servo, the others two); PLAN §4.3 / D4 item 4: a "better" needs the pooled rate and the exposure to agree.'],
  });
}
const liteCache = new Map();
/** Tilt-servo count of a design (builder), cached. */
function viewModelLite(d) {
  if (!liteCache.has(d)) { const m = buildVehicle(getPreset(fullId(d))); liteCache.set(d, { tiltServos: m.servos.filter((s) => s.kind === 'tilt').length }); }
  return liteCache.get(d);
}

/** Hot / cold / high: trim endurance Δ and T/W per condition, flown corner pass rates (G7). */
export function figG7(lines, pi) {
  const g7 = lines.filter((l) => l.group === 'G7');
  const trims = g7.filter((l) => l.tags?.part === 'trim' && l.metrics);
  if (!trims.length && !withM(g7.filter((l) => l.tags?.part === 'flown')).length) return null;
  const conds = [...new Map(trims.map((l) => [`${l.tags.T}|${l.tags.h}`, { T: l.tags.T, h: l.tags.h }])).values()]
    .filter((c) => c.h === 0 || c.T === 15).sort((a, b) => (a.h - b.h) || (a.T - b.T));
  const get = (d, c) => trims.find((l) => l.design === d && l.tags.T === c.T && l.tags.h === c.h)?.metrics || null;
  const x0 = 136, cw = 52, rh = 22, y0 = 118;
  let out = '';
  const panelW = conds.length * cw;
  const heat = (px, title, val, fmt, color, note) => {
    out += text(px, y0 - 46, title, { size: 13, fill: INK, weight: 600 });
    conds.forEach((c, i) => {
      out += text(px + i * cw + cw / 2, y0 - 22, c.h === 0 ? `${c.T}°C` : `${c.h} m`, { anchor: 'middle', size: 10, fill: INK, weight: 600 });
      out += text(px + i * cw + cw / 2, y0 - 9, c.h === 0 ? 'sea lvl' : '15 °C', { anchor: 'middle', size: 9 });
    });
    PRIMARY_DESIGNS.forEach((d, j) => {
      conds.forEach((c, i) => {
        const v = val(d, c), x = px + i * cw, y = y0 + j * rh;
        const col = color(v, d, c);
        out += rect(x + 1, y + 1, cw - 2, rh - 2, col.fill, { rx: 2, stroke: col.stroke, width: col.stroke ? 1.6 : 0 });
        out += text(x + cw / 2, y + rh / 2 + 4, fmt(v, d), { anchor: 'middle', size: 10, fill: col.ink || INK });
      });
    });
    if (note) out += text(px, y0 + PRIMARY_DESIGNS.length * rh + 16, note, { size: 10 });
  };
  const dE = (d, c) => { const a = get(REF, c)?.enduranceMin, b = get(d, c)?.enduranceMin; return d === REF ? a : fin(a) && fin(b) && a ? 100 * (b / a - 1) : null; };
  const divColor = (v) => {
    if (!fin(v)) return { fill: SURFACE, stroke: GRID };
    const a = Math.min(1, Math.abs(v) / 6);
    const mix = (h, t) => { const p = (x) => parseInt(h.slice(x, x + 2), 16); const c = [1, 3, 5].map((x) => Math.round(255 + (p(x) - 255) * t)); return `#${c.map((q) => q.toString(16).padStart(2, '0')).join('')}`; };
    return { fill: Math.abs(v) < 1 ? '#efefef' : mix(v > 0 ? '#2370cd' : '#ec4647', 0.15 + 0.6 * a), ink: a > 0.75 ? SURFACE : INK };
  };
  heat(x0, 'Endurance Δ to ref, % (trim; ref row: minutes)', dE, (v, d) => (d === REF ? (fin(v) ? v.toFixed(1) : '—') : fin(v) ? sgn(v, 1) : '—'), (v, d) => (d === REF ? { fill: '#f4f4f4' } : divColor(v)), 'blue = longer than ref, red = shorter; grey = within 1 %');
  const twX = x0 + panelW + 40;
  heat(twX, 'T/W (trim, max thrust / weight)', (d, c) => get(d, c)?.tw ?? get(d, c)?.TW ?? null, (v) => (fin(v) ? v.toFixed(2) : '—'), (v) => (!fin(v) ? { fill: SURFACE, stroke: GRID } : v < 1.8 ? { fill: '#fde2e2', stroke: RED } : { fill: '#f4f4f4' }), 'red outline = T/W < 1.8 (the SKY3-009a threshold)');
  PRIMARY_DESIGNS.forEach((d, j) => { out += text(x0 - 8, y0 + j * rh + rh / 2 + 4, shortId(d), { anchor: 'end', size: 12, fill: d === REF ? INK : INK2, weight: d === REF ? 600 : 400 }); });
  // flown corners
  const fl = g7.filter((l) => l.tags?.part === 'flown');
  const corners = [...new Map(fl.map((l) => [`${l.tags.T}|${l.tags.h}|${l.tags.env}`, { T: l.tags.T, h: l.tags.h, env: l.tags.env }])).values()];
  let h = y0 + PRIMARY_DESIGNS.length * rh + 40;
  if (corners.length) {
    const y1 = h + 50;
    out += text(16, h + 8, 'Flown corners: D-G1 mission success (k/n seeds)', { size: 13, fill: INK, weight: 600 });
    corners.forEach((c, i) => { out += text(x0 + i * cw + cw / 2, y1 - 22, `${c.T}°C ${c.h ? `${c.h / 1000}k` : '0'}`, { anchor: 'middle', size: 10, fill: INK, weight: 600 }) + text(x0 + i * cw + cw / 2, y1 - 9, c.env, { anchor: 'middle', size: 9 }); });
    PRIMARY_DESIGNS.forEach((d, j) => {
      out += text(x0 - 8, y1 + j * rh + rh / 2 + 4, shortId(d), { anchor: 'end', size: 12, fill: d === REF ? INK : INK2, weight: d === REF ? 600 : 400 });
      corners.forEach((c, i) => {
        const k = counts(fl.filter((l) => l.design === d && l.tags.T === c.T && l.tags.h === c.h && l.tags.env === c.env), dg1Ok(missionOk));
        const x = x0 + i * cw, y = y1 + j * rh;
        const fill = !k.n ? SURFACE : k.k === k.n ? '#dff3e3' : k.k === 0 ? '#fde2e2' : '#fff1cc';
        out += rect(x + 1, y + 1, cw - 2, rh - 2, fill, { rx: 2, stroke: !k.n ? GRID : null }) + text(x + cw / 2, y + rh / 2 + 4, k.n ? `${k.k}/${k.n}` : k.missing ? '…' : '—', { anchor: 'middle', size: 10, fill: INK });
      });
    });
    h = y1 + PRIMARY_DESIGNS.length * rh + 12;
  }
  h += 44;
  out += text(16, h - 22, 'Trim: steady hover / cruise at the condition (G7 grid: −10…40 °C at sea level, 0…3000 m at 15 °C); T/W includes the density and', { size: 11 });
  out += text(16, h - 8, 'pack-temperature effects of the condition. Flown: transition mission at the corners, calm and 90° wind, D-G1 mission success.', { size: 11 });
  return svgDoc(Math.max(800, twX + panelW + 16), h, 'Hot, cold and high: endurance, T/W and flown corners (G7)', subtitleOf('G7 trims at each condition and the flown corners', pi), out);
}

/** Strike exposure: ref-asbuilt vs ref per base group (minimum tilt per run, runs and time beyond the strike angle). */
export function figStrikeExposure(lines, pi) {
  const ab = lines.filter((l) => l.group === 'S' && l.tags?.sens === 'ref-asbuilt' && l.method === 'flown');
  const bases = [...new Set(ab.map((l) => l.tags.base))].filter(Boolean).sort((a, b) => Number(a.slice(1)) - Number(b.slice(1)));
  if (!withM(ab).length) return null;
  const refFor = (b) => (b === 'G8' ? g8Lines(lines) : lines).filter((l) => l.group === b && l.design === REF && l.method === 'flown');
  const minTilt = (m) => { const s = m?.limitExposure?.propStrike?.servos || []; const v = s.map((x) => x.minDeg).filter(fin); return v.length ? Math.min(...v) : null; };
  const ps = (m) => m?.limitExposure?.propStrike || null;
  const logs = withM(ab).map((l) => ps(l.metrics)).filter(Boolean);
  const strike = Math.max(...logs.flatMap((p) => (p.servos || []).map((s) => s.strikeBackDeg)).filter(fin));
  const contact = Math.max(...logs.flatMap((p) => (p.servos || []).map((s) => s.contactBackDeg)).filter(fin));
  const x0 = 150, pw = 380, rowH = 56, y0 = 118;
  const lo = -22, hi = 2, sx = (v) => x0 + ((v - lo) / (hi - lo)) * pw;
  let out = '';
  out += circle(20, 62, 3.5, { fill: BLUE, stroke: SURFACE, width: 1 }) + text(28, 66, 'ref-asbuilt run (servo to −20°)', { size: 11, fill: INK });
  out += circle(230, 62, 3.5, { fill: SURFACE, stroke: INK2, width: 1.2 }) + text(238, 66, 'ref run of the same base group (servo to −15°)', { size: 11, fill: INK });
  out += line(16, 82, 36, 82, { stroke: AMBER, width: 2 }) + text(42, 86, `strike ${fmtDeg(strike)}° (10 mm)`, { size: 11, fill: INK });
  out += line(160, 82, 180, 82, { stroke: RED, width: 2 }) + text(186, 86, `contact ${fmtDeg(contact)}° (angles from the E4 flight log)`, { size: 11, fill: INK });
  for (const t of niceTicks(lo, hi, 6)) out += line(sx(t), y0 - 6, sx(t), y0 + bases.length * rowH, { stroke: GRID });
  out += line(sx(strike), y0 - 8, sx(strike), y0 + bases.length * rowH, { stroke: AMBER, width: 2 }) + line(sx(contact), y0 - 8, sx(contact), y0 + bases.length * rowH, { stroke: RED, width: 2 });
  out += line(sx(-15), y0 - 8, sx(-15), y0 + bases.length * rowH, { stroke: INK2, dash: '4 3' }) + text(sx(-15) + 3, y0 - 10, 'F7 clip −15°', { size: 10 });
  out += text(x0 + pw + 14, y0 - 22, 'runs beyond strike', { size: 11, fill: INK, weight: 600 }) + text(x0 + pw + 14, y0 - 9, 'contact · time beyond strike', { size: 10 });
  bases.forEach((b, j) => {
    const y = y0 + j * rowH;
    out += text(x0 - 10, y + 22, `${b} (${{ G6: 'mission', G8: 'wind', G9: 'hover hold', G12: 'motor fail' }[b] || b})`, { anchor: 'end', size: 12, fill: INK });
    const rowA = withM(ab.filter((l) => l.tags.base === b)), rowR = withM(refFor(b));
    const jit = (k, n) => (n > 1 ? ((k * 7919) % 97) / 97 - 0.5 : 0) * 14;
    rowR.forEach((l, k) => { const v = minTilt(l.metrics); if (fin(v)) out += circle(sx(Math.max(lo, v)), y + 14 + jit(k, rowR.length) * 0.5, 2.6, { fill: SURFACE, stroke: INK2, width: 1 }); });
    rowA.forEach((l, k) => { const v = minTilt(l.metrics); if (fin(v)) out += circle(sx(Math.max(lo, v)), y + 34 + jit(k, rowA.length) * 0.5, 2.8, { fill: BLUE, stroke: SURFACE, width: 0.8 }); });
    const cnt = (rows, f) => rows.filter((l) => f(ps(l.metrics))).length;
    const eA = cnt(rowA, (p) => p && p.timeBeyondStrikeS > 0), cA = cnt(rowA, (p) => p && p.timeBeyondContactS > 0);
    const tA = rowA.reduce((a, l) => a + (ps(l.metrics)?.timeBeyondStrikeS || 0), 0);
    const eR = cnt(rowR, (p) => p && p.timeBeyondStrikeS > 0);
    const wA = wilson(eA, rowA.length);
    out += text(x0 + pw + 14, y + 26, rowA.length ? `${eA}/${rowA.length} [${(100 * wA.lo).toFixed(0)}–${(100 * wA.hi).toFixed(0)} %]` : 'no ref-asbuilt runs', { size: 11, fill: eA ? RED : rowA.length ? INK : INK2 });
    out += text(x0 + pw + 14, y + 40, rowA.length ? `${cA} contact · ${tA.toFixed(1)} s · ref ${eR}/${rowR.length}` : `ref ${eR}/${rowR.length}`, { size: 10 });
  });
  const h = y0 + bases.length * rowH + 78;
  for (const t of niceTicks(lo, hi, 6)) out += text(sx(t), y0 + bases.length * rowH + 16, String(t).replace('-', '−'), { anchor: 'middle', size: 11 });
  out += text(x0 + pw / 2, y0 + bases.length * rowH + 32, 'lowest tilt angle reached in the run (either tilt servo), deg', { anchor: 'middle' });
  out += text(16, h - 32, 'Each dot = one flown run (jittered): ref-asbuilt runs of the sensitivity group S and the reference runs of the same base group.', { size: 11 });
  out += text(16, h - 18, 'Right: ref-asbuilt runs with time beyond the strike angle (k/n, 95 % Wilson), runs reaching contact, summed time beyond', { size: 11 });
  out += text(16, h - 4, 'the strike angle, and the reference count, which the F7 clip must keep at 0.', { size: 11 });
  return svgDoc(800, h, 'Strike exposure of the as-built reference (servo travel to −20°)', subtitleOf('E4 prop-strike log of every flown run', pi), out);
}

// ---------------------------------------------------------------- verdicts and scorecard
/** Default scorecard columns (the campaign's pre-registered primary metrics, PLAN §4.3). */
export const DEFAULT_COLUMNS = Object.freeze([
  { id: 'mission', label: 'mission|Wh' }, { id: 'endurance', label: 'endurance|min' }, { id: 'whkm', label: 'cruise|Wh/km' }, { id: 'hover', label: 'hover|W' },
  { id: 'g8', label: 'G8 env|m/s' }, { id: 'g9', label: 'G9 hold|m/s' }, { id: 'g12h', label: 'G12|hover' }, { id: 'g12c', label: 'G12|cruise' }, { id: 'g14', label: 'G14|servo' },
]);
/** Adapt a campaign summary.json (pairs[v].primary, primaryDefinitions, scorecard) to the placement-verdicts/1 shape. */
export function verdictsFromSummary(s) {
  const defs = s.primaryDefinitions || [];
  const colLab = Object.fromEntries(DEFAULT_COLUMNS.map((c) => [c.id, c.label]));
  const columns = defs.map((d) => ({ id: d.id, label: colLab[d.id] || d.id, unit: d.unit || '' }));
  const rows = Object.keys(s.pairs || {}).map((v) => ({
    id: v, criterion: PLACEMENTS[shortId(v)]?.criterion,
    cells: Object.fromEntries((s.pairs[v].primary || []).map((p) => [p.id, {
      verdict: p.verdict, deltaPct: p.deltaPct ?? null, intervalPct: p.uncertainty?.intervalPct ?? null, text: p.text ?? null,
      label: p.rule === 'energy' ? sgnPct(p.deltaPct) : p.rule === 'envelope' ? `${p.var ?? '<'} / ${p.ref ?? '<'}` : p.rule === 'rate' && p.counts ? `${p.counts.var.k}/${p.counts.var.n} · ${p.counts.ref.k}/${p.counts.ref.n}` : p.verdict,
    }])),
  }));
  return { schema: VERDICTS_SCHEMA, ref: s.ref || REF, title: null, partial: !!s.quick, columns, rows, notes: ['adapted from the campaign summary.json'] };
}
/** Validate / normalise a verdicts document (placement-verdicts/1 or a campaign summary.json). Throws on a bad shape. */
export function normalizeVerdicts(v) {
  if (!v || typeof v !== 'object') throw new Error('verdicts: not an object');
  if (v.schema !== VERDICTS_SCHEMA && v.pairs && v.primaryDefinitions) return verdictsFromSummary(v);
  if (v.schema !== VERDICTS_SCHEMA) throw new Error(`verdicts: schema must be '${VERDICTS_SCHEMA}' (got ${JSON.stringify(v.schema)})`);
  if (!Array.isArray(v.columns) || !v.columns.length) throw new Error('verdicts: columns must be a non-empty array');
  if (!Array.isArray(v.rows)) throw new Error('verdicts: rows must be an array');
  const colIds = new Set(v.columns.map((c) => c.id));
  for (const r of v.rows) {
    if (!r.id) throw new Error('verdicts: every row needs an id');
    for (const [cid, c] of Object.entries(r.cells || {})) {
      if (!colIds.has(cid)) throw new Error(`verdicts: row ${r.id} has a cell for unknown column ${cid}`);
      if (!VERDICT_ORDER.includes(c?.verdict)) throw new Error(`verdicts: row ${r.id} column ${cid}: unknown verdict ${JSON.stringify(c?.verdict)}`);
    }
  }
  return { ...v, rows: v.rows.map((r) => ({ ...r, id: fullId(r.id) })) };
}
/** Greedy word wrap of a note to maxW px at the given font size (textW estimate). */
export function wrapText(str, size, maxW) {
  const out = [];
  let cur = '';
  for (const w of String(str).split(/\s+/).filter(Boolean)) {
    const t = cur ? `${cur} ${w}` : w;
    if (cur && textW(t, size) > maxW) { out.push(cur); cur = w; } else cur = t;
  }
  if (cur) out.push(cur);
  return out;
}
/** Corner glyphs that tell the white verdict classes apart when the cell label is a number. */
const GLYPH = { inconclusive: '?', 'not established': '†', 'n/a': '–' };
/** Scorecard heat-map: variants × columns, verdict colour, label = the number behind it. */
export function figScorecard(verdicts, pi = null) {
  const v = normalizeVerdicts(verdicts);
  if (!v.rows.length) return null;
  const cols = v.columns, x0 = 150, rh = 26, y0 = 132;
  const cw = Math.max(64, Math.min(84, Math.floor((900 - x0) / cols.length)));
  const flagW = v.rows.some((r) => r.flags?.length) ? Math.max(...v.rows.map((r) => textW((r.flags || []).join(', '), 10))) + 12 : 0;
  const W = Math.max(800, x0 + cols.length * cw + 16 + flagW);
  let out = '', cx = 16;
  for (const k of VERDICT_ORDER.slice(0, 8)) {
    out += VERDICT_FILL[k] ? rect(cx, 55, 14, 14, VERDICT_FILL[k], { rx: 2 }) : rect(cx + 0.5, 55.5, 13, 13, SURFACE, { rx: 2, stroke: AXIS, dash: k === 'pending' ? '2 2' : null });
    if (GLYPH[k]) out += text(cx + 7, 66, GLYPH[k], { size: 9, anchor: 'middle', fill: INK2, weight: 700 });
    out += text(cx + 19, 66, k, { fill: INK, size: 11 });
    cx += 28 + textW(k, 11);
  }
  out += text(16, 90, 'Cell label: the number behind the verdict (Δ to ref, envelope var / ref, safe counts var · ref) as given by the verdicts file.', { size: 11 });
  cols.forEach((c, i) => { String(c.label || c.id).split('|').forEach((l, k, a) => { out += text(x0 + (i + 0.5) * cw, y0 - 8 - (a.length - 1 - k) * 13, l, { anchor: 'middle', size: 11, fill: INK, weight: 600 }); }); });
  v.rows.forEach((r, j) => {
    const y = y0 + j * rh;
    out += text(x0 - 8, y + rh / 2 + 4, `${r.label || shortId(r.id)}${r.criterion ? ` (${r.criterion})` : ''}`, { anchor: 'end', size: 12, fill: INK });
    cols.forEach((c, i) => {
      const cell = r.cells?.[c.id], verdict = cell?.verdict || 'n/a', x = x0 + i * cw;
      const fill = VERDICT_FILL[verdict];
      out += fill ? rect(x + 1, y + 1, cw - 2, rh - 2, fill, { rx: 2 }) : rect(x + 1.5, y + 1.5, cw - 3, rh - 3, SURFACE, { rx: 2, stroke: AXIS, dash: verdict === 'pending' ? '2 2' : null });
      const lab = cell ? (cell.label ?? (fin(cell.deltaPct) ? sgnPct(cell.deltaPct) : verdict)) : '—';
      out += text(x + cw / 2, y + rh / 2 + 4, lab, { anchor: 'middle', size: 10.5, fill: VERDICT_INK[verdict] || INK, weight: verdict === 'better' || verdict === 'worse' ? 700 : 400 });
      if (GLYPH[verdict] && lab !== verdict) out += text(x + cw - 5, y + 10, GLYPH[verdict], { anchor: 'end', size: 8.5, fill: INK2, weight: 700 });
    });
    if (r.flags?.length) out += text(x0 + cols.length * cw + 6, y + rh / 2 + 4, r.flags.join(', '), { size: 10, fill: RED });
  });
  // notes wrapped to the figure width (textW over-estimates the glyph width, so a wrapped line never runs off the edge)
  const notes = (v.notes || []).flatMap((n) => wrapText(n, 11, W - 32));
  const h = y0 + v.rows.length * rh + 30 + notes.length * 14;
  notes.forEach((n, i) => { out += text(16, h - 10 - (notes.length - 1 - i) * 14, n, { size: 11 }); });
  const partial = v.partial || pi?.partial;
  return svgDoc(W, h, v.title || 'Placement scorecard: every variant against the reference', [partial ? 'PARTIAL / TEST INPUT: no conclusions' : null, v.subtitle || `${v.rows.length} variants × ${cols.length} metrics; colour = verdict (PLAN §4.4), no aggregate winner`].filter(Boolean).join(' · '), out);
}

/** Every data figure that the inputs support: { name: svg }. */
export function buildDataFigures({ lines, study = null, verdicts = null }) {
  const pi = partialInfo(lines);
  const figs = {
    'energy-deltas': () => figEnergyDeltas(lines, study, verdicts, pi), 'g5-power-curves': () => figG5(lines, pi), 'g7-hot-cold': () => figG7(lines, pi),
    'g8-envelope-roses': () => figG8(lines, pi), 'g9-hold': () => figG9(lines, pi), 'g12-survival': () => figG12(lines, pi), 'g14-survival': () => figG14(lines, pi),
    'strike-exposure': () => figStrikeExposure(lines, pi), scorecard: () => (verdicts ? figScorecard(verdicts, pi) : null),
  };
  const out = {}, skipped = [];
  for (const [name, fn] of Object.entries(figs)) { const svg = fn(); if (svg) out[name] = svg; else skipped.push(name); }
  return { figures: out, skipped, partial: pi };
}

// ---------------------------------------------------------------- CLI
export function parseArgs(argv) {
  const o = { results: null, verdicts: null, uncertainty: null, out: null, only: null, allowPartial: false, help: false };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], val = () => { const x = argv[++i]; if (x == null) throw new Error(`${a} needs a value`); return x; };
    if (a === '--results') o.results = val();
    else if (a === '--verdicts') o.verdicts = val();
    else if (a === '--uncertainty') o.uncertainty = val();
    else if (a === '--out') o.out = val();
    else if (a === '--only') o.only = val().split(',').map((s) => s.trim()).filter(Boolean);
    else if (a === '--allow-partial') o.allowPartial = true;
    else if (a === '--help' || a === '-h') o.help = true;
    else throw new Error(`unknown argument ${a}`);
  }
  return o;
}
export function main(argv = process.argv.slice(2)) {
  const o = parseArgs(argv);
  if (o.help) { console.log('node scripts/placement-figures.js [--results <file>] [--verdicts <file>] [--uncertainty <file>] [--out <dir>] [--only geometry,uncertainty,data] [--allow-partial]'); return 0; }
  const outDir = resolve(o.out || DEFAULTS.out), only = new Set(o.only || ['geometry', 'uncertainty', 'data']);
  const written = [];
  const write = (name, svg) => { if (!written.length) mkdirSync(outDir, { recursive: true }); writeFileSync(join(outDir, `${name}.svg`), svg); written.push(`${name}.svg`); };
  if (only.has('geometry')) {
    const t0 = Date.now();
    const { figures, frame } = buildGeometryFigures();
    for (const [n, s] of Object.entries(figures)) write(n, s);
    console.log(`geometry: ${Object.keys(figures).length} figures (${((Date.now() - t0) / 1000).toFixed(1)} s); frame x ${frame.xMin}…${frame.xMax} y ±${frame.yMax} z ${frame.zMin}…${frame.zMax} m`);
  }
  const ucFile = o.uncertainty || DEFAULTS.uncertainty;
  const study = existsSync(ucFile) ? JSON.parse(readFileSync(ucFile, 'utf8')) : null;
  if (only.has('uncertainty')) {
    if (!study) console.log(`uncertainty: ${ucFile} not found, skipped`);
    else { const a = figUncertainty(study), b = figUncertainty(study, UC_SECONDARY, { title: 'Paired uncertainty: endurance cold, T/W and mass against the reference', note: 'T/W = max static thrust / weight; balanced = with the yaw / roll reserve; MTOW Δ = the placement mass change. Model uncertainty only.' }); if (a) write('uncertainty-deltas', a); if (b) write('uncertainty-deltas-secondary', b); }
  }
  if (only.has('data')) {
    const resFile = o.results || DEFAULTS.results;
    if (!existsSync(resFile)) console.log(`data: ${resFile} not found, data figures skipped (pending)`);
    else {
      const lines = readResults(resFile);
      let verdicts = null;
      // the docs verdicts file belongs to the docs results file only: a scratch results file never picks up the final scorecard
      const vFile = o.verdicts || (resolve(resFile) === resolve(DEFAULTS.results) && existsSync(DEFAULTS.verdicts) ? DEFAULTS.verdicts : join(dirname(resFile), 'summary.json'));
      if (vFile && existsSync(vFile)) verdicts = normalizeVerdicts(JSON.parse(readFileSync(vFile, 'utf8')));
      const pi = partialInfo(lines);
      if (pi.partial && !o.allowPartial && outDir === resolve(DEFAULTS.out)) {
        console.error(`data: ${resFile} is PARTIAL (${pi.missing} of ${pi.total} runs missing, ${pi.scratch} computed outside the campaign): refusing to write data figures into ${outDir}; use --out <scratch dir> or --allow-partial`);
        return 2;
      }
      const { figures, skipped } = buildDataFigures({ lines, study, verdicts });
      for (const [n, s] of Object.entries(figures)) write(n, s);
      console.log(`data: ${Object.keys(figures).length} figures${pi.partial ? ' (PARTIAL data, marked)' : ''}${skipped.length ? `; skipped (no data): ${skipped.join(', ')}` : ''}${verdicts ? '' : '; no verdicts file: scorecard skipped'}`);
    }
  }
  console.log(`wrote ${written.length} files to ${outDir}`);
  return 0;
}
if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  try { process.exitCode = main(); } catch (e) { console.error(e?.stack || String(e)); process.exitCode = 1; }
}
