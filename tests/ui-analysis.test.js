// Tests for the pure (DOM-free) parts of the Analysis view and the mock back-end that the UI falls back
// to while real modules are missing: corridor indexing, power-curve run splitting, trade-weight
// renormalisation, tilt-schedule conversion, the colour ramp, the curated fallback schema for the real
// preset shape (every range must contain every preset's value) and the real→mock parameter adapter
// (mass must reproduce the research mass budget, wing area the trapezoid formula).
//
// Run: node --test tests/ui-analysis.test.js

import test from 'node:test';
import assert from 'node:assert/strict';
import {
  corridorAt, splitByMode, effectiveWeights, scheduleToTiltDeg, rampColor, FALLBACK_CRITERIA, FALLBACK_WEIGHTS, handleRequest,
  estimateTransitionWh, emptiestCorner, effectiveWeightsFor,
} from '../src/ui/analysisView.js';
import { fallbackSchemaFor, adaptRealParams, isRealParams, realWingArea, mockBuildVehicle, MOCK_PRESETS } from '../src/ui/mock.js';
import { getPath } from '../src/ui/format.js';

let PRESETS = null;
try { ({ PRESETS } = await import('../src/vehicle/presets.js')); } catch { PRESETS = null; }

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg ?? ''} expected ${b} ± ${tol}, got ${a}`);

test('corridorAt reads both grid orientations identically', () => {
  // non-square grid (4 speeds × 3 tilts) so the orientation is detectable; a square grid is read as
  // rows = tilt, which is the real transitionCorridor() layout
  const v = [0, 5, 10, 15], tiltDeg = [0, 45, 90];
  // truth table: feasible iff tilt index <= V index; power = 100·iV + iT
  const rowsTilt = { v, tiltDeg, feasible: tiltDeg.map((_, iT) => v.map((_, iV) => iT <= iV)), power: tiltDeg.map((_, iT) => v.map((_, iV) => 100 * iV + iT)) };
  const rowsV = { v, tiltDeg, feasible: v.map((_, iV) => tiltDeg.map((_, iT) => iT <= iV)), power: v.map((_, iV) => tiltDeg.map((_, iT) => 100 * iV + iT)) };
  for (let iV = 0; iV < 4; iV++) {
    for (let iT = 0; iT < 3; iT++) {
      const a = corridorAt(rowsTilt, iV, iT), b = corridorAt(rowsV, iV, iT);
      assert.deepEqual(a, b);
      assert.equal(a.feasible, iT <= iV);
      assert.equal(a.power, 100 * iV + iT);
    }
  }
  // non-finite power → null
  const c = { v: [0], tiltDeg: [0], feasible: [[true]], power: [[NaN]] };
  assert.equal(corridorAt(c, 0, 0).power, null);
});

test('splitByMode: contiguous runs share boundary points and break at infeasible points', () => {
  const pts = [
    { V: 0, Pbus: 1000, mode: 'hover', feasible: true },
    { V: 2, Pbus: 950, mode: 'hover', feasible: true },
    { V: 4, Pbus: 800, mode: 'transition', feasible: true },
    { V: 6, Pbus: 600, mode: 'transition', feasible: true },
    { V: 8, Pbus: NaN, mode: 'infeasible', feasible: false },
    { V: 10, Pbus: 300, mode: 'fw', feasible: true },
    { V: 12, Pbus: 250, mode: 'fw', feasible: true },
  ];
  const runs = splitByMode(pts);
  assert.deepEqual(runs.map((r) => r.mode), ['hover', 'transition', 'fw']);
  assert.deepEqual(runs[0].points, [[0, 1000], [2, 950]]);
  assert.deepEqual(runs[1].points, [[2, 950], [4, 800], [6, 600]], 'transition run starts at the last hover point');
  assert.deepEqual(runs[2].points, [[10, 300], [12, 250]], 'no bridge across the infeasible gap');
  assert.equal(runs[1].src.length, runs[1].points.length);
  assert.deepEqual(splitByMode([]), []);
});

test('effectiveWeightsFor: every CRITERIA / WEIGHT_PROFILES criterion is handled, an absent one is unavailable and scores stay finite', async () => {
  const trade = await import('../src/analysis/tradestudy.js');
  const ids = ['tilt-2p2', 'quadplane'];
  const results = ids.map((id, i) => ({ id, name: id, metrics: { mtow: 8 + i, hoverPowerW: 900 + 50 * i, transitionEnergyWh: 3 + i, enduranceMin: 60 - 5 * i, complexityIndex: 4 + i, transportScore: 1, missionEnergyWh: 180 + 4 * i, enduranceColdMin: 50 - i, tw: 1.9, twBalancedWorst: 1.5, windMarginWorst: 0.3, gustHoldErrM: 1 + i } }));
  // a criterion of a (future) profile that no browser result carries
  const criteria = { ...trade.CRITERIA, transitionRobustness: { label: 'Transition robustness', key: 'transitionRobustness', better: 'high', unit: '', norm: 'relative' } };
  for (const [name, prof] of Object.entries(trade.WEIGHT_PROFILES)) {
    const w = { ...prof.weights, transitionRobustness: 0.3 };
    const e = effectiveWeightsFor(trade, w, results, criteria);
    assert.ok(e.missing.includes('transitionRobustness'), name);
    assert.equal(e.weights.transitionRobustness, 0);
    const sum = Object.values(e.weights).reduce((a, b) => a + b, 0);
    close(sum, 1, 1e-9, `${name} weights sum`);
    const scores = trade.scoreDesigns(results, e.weights, { criteria });
    assert.ok(scores.every((x) => Number.isFinite(x.score)), name);
  }
});

test('effectiveWeights zeroes criteria without data and renormalises to 1', () => {
  const results = [
    { metrics: { enduranceMin: 60, hoverPowerW: 1100, mtow: 8.2, complexityIndex: 6, transportScore: 1 } },
    { metrics: { enduranceMin: 55, hoverPowerW: 1000, mtow: 8.1, complexityIndex: 4, transportScore: 1, transitionEnergyWh: NaN } },
  ];
  const { weights, missing } = effectiveWeights(FALLBACK_WEIGHTS, results, FALLBACK_CRITERIA);
  assert.deepEqual(missing.sort(), ['gustHold', 'transitionEnergy']);
  assert.equal(weights.gustHold, 0);
  assert.equal(weights.transitionEnergy, 0);
  const sum = Object.values(weights).reduce((a, b) => a + b, 0);
  close(sum, 1, 1e-12, 'normalised sum');
  // ratios of the remaining weights are preserved
  close(weights.endurance / weights.hoverPower, FALLBACK_WEIGHTS.endurance / FALLBACK_WEIGHTS.hoverPower, 1e-12, 'ratio');
  // negative weights are clamped to 0
  const w2 = effectiveWeights({ endurance: -1, mass: 1 }, results, FALLBACK_CRITERIA).weights;
  assert.equal(w2.endurance, 0);
  close(w2.mass, 1, 1e-12);
});

test('scheduleToTiltDeg maps hover→cruise fractions onto the first tilt servo travel', () => {
  const tiltRotor = { servos: [{ kind: 'surface' }, { kind: 'tilt', hoverAngle: 0, cruiseAngle: Math.PI / 2 }] };
  assert.deepEqual(scheduleToTiltDeg(tiltRotor, [[0, 0], [10, 0.5], [15, 1]]).map(([V, d]) => [V, Math.round(d * 1e9) / 1e9]), [[0, 0], [10, 45], [15, 90]]);
  // tilt-wing: hover at 90°, cruise at 0° → fraction 0.25 is 67.5°
  const tiltWing = { servos: [{ kind: 'tilt', hoverAngle: Math.PI / 2, cruiseAngle: 0 }] };
  close(scheduleToTiltDeg(tiltWing, [[5, 0.25]])[0][1], 67.5, 1e-9);
  // a yaw-tilt servo with hover == cruise is skipped in favour of the transition servo
  const tri = { servos: [{ kind: 'tilt', hoverAngle: 0, cruiseAngle: 0 }, { kind: 'tilt', hoverAngle: 0, cruiseAngle: 1.6 }] };
  close(scheduleToTiltDeg(tri, [[1, 1]])[0][1], (1.6 * 180) / Math.PI, 1e-9);
  assert.deepEqual(scheduleToTiltDeg(tiltRotor, null), []);
});

test('rampColor endpoints, clamping and monotone luminance', () => {
  assert.equal(rampColor(0, 1), 'rgba(59,82,139,1)');
  assert.equal(rampColor(1, 1), 'rgba(253,231,37,1)');
  assert.equal(rampColor(-5, 1), rampColor(0, 1));
  assert.equal(rampColor(NaN, 1), rampColor(0, 1));
  assert.equal(rampColor(7, 1), rampColor(1, 1));
  // relative luminance (Rec. 709 weights on the 8-bit values) increases along the ramp
  let prev = -1;
  for (let i = 0; i <= 20; i++) {
    const [r, g, b] = rampColor(i / 20, 1).match(/\d+/g).map(Number);
    const Y = 0.2126 * r + 0.7152 * g + 0.0722 * b;
    assert.ok(Y > prev, `luminance not increasing at ${i / 20}`);
    prev = Y;
  }
});

test('isRealParams distinguishes real preset objects from mock ones', () => {
  assert.equal(isRealParams(MOCK_PRESETS[0]), false);
  assert.equal(isRealParams(null), false);
  assert.equal(isRealParams({ rotors: { a: { prop: { D: 0.4 } } } }), true);
  if (PRESETS) for (const p of PRESETS) assert.equal(isRealParams(p), true, p.id);
});

test('realWingArea: centre section plus tapered outer panels', () => {
  // 2.5 m span, 0.8 m centre at 0.31 m chord, outer panels 0.31 → 0.22 m: S = 0.248 + 1.7·0.265 = 0.6985 m²
  close(realWingArea({ span: 2.5, centerSpan: 0.8, rootChord: 0.31, tipChord: 0.22 }), 0.6985, 1e-12);
  // pure trapezoid and pure rectangle limits
  close(realWingArea({ span: 2, centerSpan: 0, rootChord: 0.3, tipChord: 0.1 }), 0.4, 1e-12);
  close(realWingArea({ span: 2, centerSpan: 2, rootChord: 0.3, tipChord: 0.1 }), 0.6, 1e-12);
  assert.equal(realWingArea(null), 0);
});

test('fallback schema: well-formed entries whose ranges contain every preset value', { skip: !PRESETS && 'src/vehicle/presets.js not available' }, () => {
  const schema = fallbackSchemaFor(PRESETS);
  const keys = new Set();
  for (const e of schema) {
    assert.ok(!keys.has(e.key), `duplicate key ${e.key}`);
    keys.add(e.key);
    assert.ok(e.group && e.label, `${e.key} needs group and label`);
    if (e.type === 'select') { assert.ok(Array.isArray(e.options) && e.options.length > 1, e.key); continue; }
    assert.equal(e.type, 'number');
    assert.ok(e.min < e.max, `${e.key}: min < max`);
    assert.ok(e.step > 0 && e.step <= (e.max - e.min) / 4, `${e.key}: sensible step`);
    let present = 0;
    for (const p of PRESETS) {
      if (e.configs && !e.configs.includes(p.id)) continue;
      const v = getPath(p, e.key);
      if (v === undefined || v === null) continue;
      present++;
      assert.equal(typeof v, 'number', `${p.id}.${e.key} is a number`);
      assert.ok(v >= e.min - 1e-12 && v <= e.max + 1e-12, `${p.id}.${e.key} = ${v} outside [${e.min}, ${e.max}]`);
    }
    assert.ok(present > 0, `${e.key} exists in no preset`);
  }
  for (const e of schema.filter((x) => x.type === 'select')) {
    for (const p of PRESETS) {
      if (e.configs && !e.configs.includes(p.id)) continue;
      const v = getPath(p, e.key);
      if (v !== undefined && v !== null) assert.ok(e.options.includes(v), `${p.id}.${e.key} = ${v} not an option`);
    }
  }
  // every rotor group of every preset gets a diameter entry
  for (const p of PRESETS) for (const g of Object.keys(p.rotors)) assert.ok(keys.has(`rotors.${g}.prop.D`), `${p.id} rotors.${g}`);
});

test('adaptRealParams reproduces the research mass budget and wing area', { skip: !PRESETS && 'src/vehicle/presets.js not available' }, () => {
  for (const p of PRESETS) {
    const a = adaptRealParams(p);
    const budget = Object.values(p.massBudget).reduce((s, x) => s + x, 0);
    const m = Object.values(a.mass).reduce((s, x) => s + x, 0);
    // battery is recomputed from S·P·m_cell·(1+overhead) and the wing from areal density × area, so
    // agreement within 2 % checks both formulas against the research spreadsheet
    close(m, budget, 0.02 * budget, `${p.id} mass`);
    close(a.mass.battery, p.massBudget.battery, 0.005, `${p.id} battery`);
    close(a.wing.area, realWingArea(p.wing) + realWingArea(p.rearWing), 1e-12, `${p.id} area`);
    const model = mockBuildVehicle(p);
    close(model.mass, m, 1e-9, `${p.id} model mass`);
    assert.equal(model.id, p.id);
    assert.ok(model.rotors.length >= 2 && model.geometry.parts.length > 5, `${p.id} geometry`);
    assert.ok(model.derived.TW > 1.2 && model.derived.TW < 3.5, `${p.id} T/W ${model.derived.TW}`);
  }
  // the adapter does not mutate its input
  const p0 = JSON.stringify(PRESETS[0]);
  adaptRealParams(PRESETS[0]);
  assert.equal(JSON.stringify(PRESETS[0]), p0);
});

test('handleRequest(design) mock path: consistent power-curve / endurance / T/W', async () => {
  const params = PRESETS ? PRESETS[0] : MOCK_PRESETS[0];
  const partials = [];
  const r = await handleRequest('design', { params, env: { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } } }, (k, d) => partials.push(k, d));
  assert.ok(r.backend === 'mock' || r.backend === 'real');
  const pc = r.powerCurve;
  assert.ok(pc.points.length > 10);
  assert.ok(pc.vBestRange >= pc.vBestEndurance, 'V_br ≥ V_be for a convex polar');
  // V_be minimises P over the feasible wing-borne points
  const fw = pc.points.filter((q) => q.feasible && q.mode === 'fw');
  const pmin = Math.min(...fw.map((q) => q.Pbus));
  close(pc.pAtVbe, pmin, 1e-6, 'P(V_be)');
  // V_br minimises P/V
  const best = fw.reduce((a, q) => (q.Pbus / q.V < a.Pbus / a.V ? q : a));
  close(pc.vBestRange, best.V, 1e-9, 'V_br');
  // hover is far more expensive than cruise for a winged eVTOL
  assert.ok(pc.pHover > 3 * pc.pAtVbe);
  // endurance arithmetic: cruise minutes = cruise energy / cruise power
  const e = r.endurance;
  if (e && e.budget && e.cruisePowerW > 0) close(e.cruiseMinutes, (60 * e.budget.cruiseWh) / e.cruisePowerW, 0.05, 'cruise minutes');
  if (r.backend === 'mock') {
    // mock: density scaling only, hot < ISA < cold
    assert.ok(r.tw.twHot < r.tw.tw && r.tw.tw < r.tw.twCold);
    close(r.tw.twHot / r.tw.tw, 288.15 / 313.15, 0.01, 'ρ(40 °C)/ρ(15 °C) at equal pressure');
  } else {
    // real backend: pack sag with R(T) dominates the density gain, so a cold-soaked
    // pack gives the lowest T/W (battery.js: R ×2.44 at −10 °C, ×0.72 at 40 °C)
    for (const k of ['tw', 'twHot', 'twCold']) assert.ok(Number.isFinite(r.tw[k]) && r.tw[k] > 1, `${k} ${r.tw[k]}`);
    assert.ok(r.tw.twCold < r.tw.tw, `cold-soaked pack lowers T/W (${r.tw.twCold} vs ${r.tw.tw})`);
  }
});

test('estimateTransitionWh: ½·P_hover·(t_front + t_back) with constant-acceleration ramps', () => {
  // V_trans 14 m/s, a = 2 m/s² both ways, p2Dur 1 s, btTiltDur 2 s → t_f = 8 s, t_b = 9 s
  // E = 0.5 · 1200 W · 17 s / 3600 = 2.8333 Wh
  const model = { vtolType: 'tiltrotor', transition: { vTrans: 14, accelFront: 2, decelBack: 2, p2Dur: 1, btTiltDur: 2 } };
  close(estimateTransitionWh(model, 1200), (0.5 * 1200 * 17) / 3600, 1e-12);
  // linear in hover power, tailsitter uses the 8 s pitch-over budget, NaN power → 0
  close(estimateTransitionWh(model, 2400), 2 * estimateTransitionWh(model, 1200), 1e-12);
  close(estimateTransitionWh({ vtolType: 'tailsitter' }, 900), 2, 1e-12);
  assert.equal(estimateTransitionWh(model, NaN), 0);
});

test('emptiestCorner picks the quadrant with the fewest feasible corridor cells', () => {
  const v = [0, 4, 8, 12, 16, 20], tiltDeg = [0, 30, 60, 90];
  // tilt-rotor-like corridor: feasible when tilt ≤ 6·V (low tilt at low speed, any tilt at speed)
  const feasible = tiltDeg.map((t) => v.map((V) => t <= 6 * V));
  assert.equal(emptiestCorner({ v, tiltDeg, feasible }), 'tl');
  // tilt-wing-like (hover at 90°): feasible when tilt ≥ 90 − 6·V → top-left is full, bottom-left empty
  const fw = tiltDeg.map((t) => v.map((V) => t >= 90 - 6 * V));
  assert.equal(emptiestCorner({ v, tiltDeg, feasible: fw }), 'bl');
});
