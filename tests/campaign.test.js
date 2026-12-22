// Campaign runner: variant builders, statistics / tie rules, composed energy and a tiny end-to-end --quick run.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import {
  applyVariant, scaleAirframe, applyEmptyGrowth, airframeMass, canonicalVariant, designVariant, SCALE_LENGTH_PATHS, SCALE_AREA_PATHS,
  wilson, decideRate, decideEnergy, decideContinuous, decideEnvelope, segmentEnergies, composePlanEnergy, crossovers,
  makeRun, runKey, keyFields, calmEnv, windEnv, makeContext, expandAll, GROUPS, nominalInfo, RULES,
  controllerMinSpeed, spinDownTipOver, instantBackHandover, doneWh, outcomeClass,
} from '../src/analysis/campaign.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { buildMission } from '../src/sim/mission.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const get = (o, p) => p.split('.').reduce((a, k) => (a == null ? undefined : a[k]), o);

test('payload and battery variants change only the intended parameters', () => {
  const base = getPreset('tilt-2p2');
  const { params, info } = applyVariant(base, { payloadKg: 3 });
  assert.equal(params.mass.payload, 3);
  assert.deepEqual(info.changed, ['mass.payload']);
  assert.equal(params.battery.P, base.battery.P);
  const m0 = buildVehicle(base), m1 = buildVehicle(params);
  // MTOW grows by the payload difference plus the builder's wiring + misc fraction (6 % of the known mass, payload included)
  const dm = m1.mass - m0.mass, dp = 3 - base.mass.payload;
  assert.ok(dm >= dp - 1e-9 && dm <= dp / 0.94 + 1e-6, `MTOW +${dm.toFixed(3)} kg for +${dp} kg payload`);
  const b = applyVariant(base, { batteryP: 6 });
  assert.equal(b.params.battery.P, 6);
  assert.equal(b.params.battery.S, base.battery.S);
  assert.equal(b.params.battery.x, base.battery.x, 'battery position fixed');
  assert.ok(buildVehicle(b.params).derived.batteryMass > m0.derived.batteryMass);
  // design-aware canonicalisation: the design's own payload / pack is the nominal aircraft (shared cache key)
  assert.deepEqual(designVariant('tilt-2p2', { payloadKg: nominalInfo('tilt-2p2').payload }), {});
  assert.deepEqual(canonicalVariant({ scale: 1, spanDelta: 0 }), {});
});

test('empty-mass growth hits the airframe-mass target with the extra mass at the nominal CG', () => {
  for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
    const base = getPreset(id);
    const m0 = buildVehicle(base);
    const { params, info } = applyEmptyGrowth(base, 0.2);
    const m = buildVehicle(params);
    assert.ok(Math.abs(airframeMass(m) / airframeMass(m0) - 1.2) < 1e-3, `${id}: airframe +20 %`);
    assert.ok(Math.abs(params.mass.extraX - m0.cgDatum[0]) < 1e-9, `${id}: extra at the nominal CG x`);
    assert.ok(Math.abs(m.cgDatum[0] - m0.cgDatum[0]) < 0.005, `${id}: CG x moves < 5 mm (${info.cgShiftX})`);
    assert.equal(m.params.mass.payload, base.mass.payload);
  }
});

test('geometric scale multiplies lengths by k and tail areas by k²; span-only changes the span', () => {
  const base = getPreset('quadplane'), k = 1.15;
  const { params, changed } = scaleAirframe(base, k);
  for (const p of SCALE_LENGTH_PATHS) {
    const v0 = get(base, p);
    if (typeof v0 === 'number' && v0 !== 0) { assert.ok(changed.includes(p)); assert.ok(Math.abs(get(params, p) - v0 * k) < 1e-12, p); }
  }
  for (const p of SCALE_AREA_PATHS) { const v0 = get(base, p); if (typeof v0 === 'number' && v0) assert.ok(Math.abs(get(params, p) - v0 * k * k) < 1e-12, p); }
  for (const [g, r] of Object.entries(base.rotors)) if (r && typeof r.x === 'number' && r.x) assert.ok(Math.abs(params.rotors[g].x - r.x * k) < 1e-12);
  // propulsion unchanged
  assert.deepEqual(params.motor ?? null, base.motor ?? null);
  for (const [g, r] of Object.entries(base.rotors)) if (r && r.prop) assert.deepEqual(params.rotors[g].prop, r.prop);
  const m0 = buildVehicle(base), m1 = buildVehicle(params);
  assert.ok(Math.abs(m1.ref.S / m0.ref.S - k * k) < 0.02, 'wing area ∝ k²');
  const s = applyVariant(base, { spanDelta: 0.3 });
  assert.ok(Math.abs(s.params.wing.span - base.wing.span - 0.3) < 1e-12);
  assert.equal(s.params.wing.rootChord, base.wing.rootChord);
});

test('Wilson interval and robustness tie rule', () => {
  const w = wilson(3, 3);
  assert.ok(w.lo > 0.43 && w.lo < 0.45 && w.hi === 1);
  const w0 = wilson(0, 10);
  assert.equal(w0.lo, 0); assert.ok(Math.abs(w0.hi - 0.2775) < 1e-3);
  // 3/3 vs 1/3: intervals overlap → tie
  let d = decideRate({ a: { k: 3, n: 3 }, b: { k: 1, n: 3 }, c: { k: 0, n: 3 } });
  assert.equal(d.result, 'tie'); assert.ok(d.tie.includes('a') && d.tie.includes('b'));
  // 30/30 vs 5/30: disjoint → win
  d = decideRate({ a: { k: 30, n: 30 }, b: { k: 5, n: 30 } });
  assert.equal(d.result, 'win'); assert.equal(d.winner, 'a');
});

test('energy (>3 %) and continuous (>25 % and disjoint spreads) rules', () => {
  let d = decideEnergy({ a: 100, b: 102.9, c: 110 });
  assert.equal(d.result, 'tie'); assert.deepEqual(d.tie.sort(), ['a', 'b']);
  d = decideEnergy({ a: 100, b: 103.1 });
  assert.equal(d.result, 'win'); assert.equal(d.winner, 'a');
  d = decideEnergy({ a: 60, b: 50 }, 'high');
  assert.equal(d.winner, 'a');
  d = decideEnergy({ a: 100, b: null });
  assert.equal(d.winner, 'a');
  // 30 % better but overlapping spreads → tie
  d = decideContinuous({ a: [0.5, 0.7, 1.2], b: [1.1, 1.2, 1.3] });
  assert.equal(d.result, 'tie');
  d = decideContinuous({ a: [0.5, 0.6, 0.7], b: [1.0, 1.1, 1.2] });
  assert.equal(d.result, 'win'); assert.equal(d.winner, 'a');
  d = decideContinuous({ a: [1.0, 1.0], b: [1.2, 1.2] });   // 17 % only
  assert.equal(d.result, 'tie');
  // envelope: 2 steps → win; 1 step needs disjoint Wilson at the runner-up's first failing wind
  const grid = [0, 3, 5, 6.5, 8];
  assert.equal(decideEnvelope({ a: 8, b: 5 }, grid).winner, 'a');
  assert.equal(decideEnvelope({ a: 8, b: 6.5 }, grid, { a: { 8: { k: 3, n: 15 } }, b: { 8: { k: 1, n: 15 } } }).result, 'tie');
  assert.equal(decideEnvelope({ a: 8, b: 6.5 }, grid, { a: { 8: { k: 15, n: 15 } }, b: { 8: { k: 2, n: 15 } } }).winner, 'a');
  assert.equal(RULES.energyTieFrac, 0.03);
});

test('composed plan energy: segment booking and linear crossovers', () => {
  const phA = [
    { name: 'takeoff', duration: 18, energyWh: 6, distance: 0 }, { name: 'hover', duration: 4.5, energyWh: 1.375 },
    { name: 'front', duration: 8, energyWh: 2, distance: 50 }, { name: 'cruise', duration: 30, energyWh: 2 },
    { name: 'back', duration: 7, energyWh: 0.7, distance: 90 }, { name: 'hover', duration: 4, energyWh: 1.2 },
    { name: 'land', duration: 32, energyWh: 9 }, { name: 'landed', duration: 1, energyWh: 0.05 },
  ];
  const seg = segmentEnergies(phA, 220, 8);
  assert.ok(Math.abs(seg.P_H - (3600 * 2.575) / 8.5) < 1e-9);
  assert.ok(Math.abs(seg.tGate - 0.5) < 1e-12);
  assert.ok(Math.abs(seg.E_FT - (2 + 2 - (220 * 30) / 3600)) < 1e-12);
  assert.ok(Math.abs(seg.E_LD - 9.05) < 1e-12);
  const basis = { Vd: 17, mass: 9, fw: { 17: { P: 220, etaP: 0.6 } }, avionicsW: 8, vHover: 4, decelBack: 2, accMaxH: 3.5, rho: 1.225, S: 0.6, W: 88, polarK: 0.045 };
  const items = buildMission('transition-test', { cruiseSpeed: 17, cruiseTime: 600, hoverTime: 4 });
  const c = composePlanEnergy(items, seg, basis);
  const expect = seg.E_TO + (seg.P_H * 8) / 3600 + seg.E_FT + (seg.P_H * seg.tGate) / 3600 + (220 * 600) / 3600 + seg.E_BT + seg.E_LD;
  assert.ok(Math.abs(c.energyWh - expect) < 1e-9, `${c.energyWh} vs ${expect}`);
  assert.equal(c.counts.front, 1); assert.equal(c.counts.land, 1);
  const x = crossovers({ a: { E0: 100, a: 2 }, b: { E0: 110, a: 1 } }, 100);
  assert.equal(x.length, 1); assert.ok(Math.abs(x[0].x - 10) < 1e-12); assert.equal(x[0].cheaperBefore, 'a');
});

test('run keys: stable, sensitive to physics inputs, insensitive to labels; still air canonicalises to calm', () => {
  const a = makeRun({ group: 'G8', scenario: 'x', design: 'tilt-2p2', method: 'flown', env: calmEnv(), mission: { type: 'transition-test', opts: { cruiseSpeed: 17 } }, seed: 0 });
  const b = makeRun({ group: 'G1', scenario: 'y', design: 'tilt-2p2', method: 'flown', env: windEnv(0, 90, { seed: 5 }), mission: { type: 'transition-test', opts: { cruiseSpeed: 17 } }, seed: 0, variant: { payloadKg: nominalInfo('tilt-2p2').payload } });
  assert.equal(a.key, b.key);
  const c = makeRun({ ...a, seed: 5 });
  assert.notEqual(a.key, c.key);
  assert.notEqual(runKey(a, 'v1'), runKey(a, 'v2'));
  assert.equal(keyFields(a).sensors, 'realistic');
  // every group expands with unique keys in quick mode
  const ctx = makeContext({ quick: true, roles: { 'tilt-2p2': [{ index: 0, role: 'tilt', side: 'right' }], quadplane: [{ index: 4, role: 'cruise', side: 'center' }], 'tailsitter-quad': [{ index: 0, role: 'liftcruise', side: 'right' }] } });
  const all = expandAll(ctx);
  assert.equal(new Set(all.map((s) => s.key)).size, all.length);
  for (const id of Object.keys(GROUPS)) assert.ok(all.some((s) => s.group === id) || id === 'G6', `${id} expands`);
});

test('end to end: --quick run of two groups, one design, one seed, no write', { timeout: 60000 }, () => {
  const cache = fs.mkdtempSync(path.join(os.tmpdir(), 'campaign-test-'));
  try {
    const out = execFileSync(process.execPath, [path.join(ROOT, 'scripts/campaign.js'), '--quick', '--groups', 'G5,G10', '--designs', 'tilt-2p2', '--seeds', '0', '--workers', '1', '--no-write', '--cache', cache], { encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'] });
    assert.match(out, /## G5 — Cruise speed/);
    assert.match(out, /## G10 — Turbulence intensity/);
    assert.match(out, /\| 20 m\/s \(trim\) \| cruise energy per km/);
    const files = fs.readdirSync(cache).filter((f) => f.endsWith('.json'));
    assert.equal(files.length, 3, 'one trim sweep + one G5 flight + one G10 flight cached');
    const j = JSON.parse(fs.readFileSync(path.join(cache, files[0]), 'utf8'));
    assert.ok(j.metrics && j.key && j.fields);
    // second invocation is served from the cache
    const t0 = Date.now();
    execFileSync(process.execPath, [path.join(ROOT, 'scripts/campaign.js'), '--quick', '--groups', 'G5,G10', '--designs', 'tilt-2p2', '--seeds', '0', '--workers', '1', '--no-write', '--cache', cache], { encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'] });
    assert.ok(Date.now() - t0 < 8000, 'cached rerun is fast');
  } finally { fs.rmSync(cache, { recursive: true, force: true }); }
});

test('controller minimum fixed-wing speed: 1.25 × builder V_s, raised by √n in a turn, rounded up to 0.1 m/s', () => {
  for (const d of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
    const nom = nominalInfo(d);
    const v0 = controllerMinSpeed(d), vT = controllerMinSpeed(d, 120);
    assert.ok(v0 >= nom.fwVsFloor * nom.vStallCtrl - 1e-9 && v0 < nom.fwVsFloor * nom.vStallCtrl + 0.1 + 1e-9, `${d} ${v0}`);
    assert.ok(vT >= v0, `${d}: turn floor ${vT} ≥ straight floor ${v0}`);
    const n = Math.sqrt(1 + ((vT * vT) / (9.80665 * 120)) ** 2);
    assert.ok(vT >= nom.fwVsFloor * nom.vStallCtrl * Math.sqrt(n) - 0.02, `${d}: turn floor covers √n`);
  }
});

test('run diagnostics: completed-run energy, spin-down tip-over and instant back hand-over detection', () => {
  const ok = { finished: true, crashed: false, quadChutes: 0, aborts: [], totalWh: 100 };
  assert.equal(doneWh(ok), 100);
  assert.equal(doneWh({ ...ok, aborts: ['front-transition-abort@30:rate'] }), null);
  assert.equal(doneWh({ ...ok, quadChutes: 1 }), null);
  assert.equal(doneWh({ ...ok, crashed: true }), null);
  assert.equal(doneWh({ ...ok, finished: false }), null);
  // soft, upright touchdown then 'inverted near ground' 1.4 s later in the landed mode
  const tip = { crashed: true, crashReason: 'inverted near ground', events: ['touchdown@80.0', 'crash@81.4:inverted near ground'], landings: [{ tdVz: 0.6 }], tdWorstTiltDeg: 2 };
  assert.equal(spinDownTipOver(tip), true);
  assert.equal(outcomeClass(tip), 'loss of aircraft', 'scored as a loss; the sensitivity table only re-counts it');
  assert.equal(spinDownTipOver({ ...tip, landings: [{ tdVz: 2.5 }] }), false, 'hard touchdown is not a spin-down artefact');
  assert.equal(spinDownTipOver({ ...tip, events: ['touchdown@80.0', 'crash@85.0:inverted near ground'] }), false, 'more than 3 s after touchdown');
  assert.equal(spinDownTipOver({ ...tip, crashReason: 'ground impact' }), false);
  const phases = [{ name: 'cruise', t0: 30 }, { name: 'hover', t0: 54.7, altLoss: 1.8, altGain: 0.2 }, { name: 'land', t0: 59 }];
  const ib = instantBackHandover({ phases, events: ['back-transition-start@54.7', 'hover-mode@54.7'] });
  assert.deepEqual(ib, { t: 54.7, hoverAltLoss: 1.8, hoverAltGain: 0.2 });
  assert.equal(instantBackHandover({ phases: [...phases, { name: 'back', t0: 50 }], events: ['back-transition-start@50', 'hover-mode@54.7'] }), null);
  assert.equal(instantBackHandover({ phases, events: ['back-transition-start@50.0', 'hover-mode@54.7'] }), null);
});

test('CLI stage loop keeps expanding while cached later-stage runs appear (cache-only regeneration)', async () => {
  const { stagesDone } = await import('../scripts/campaign.js');
  assert.equal(stagesDone(0, 1613, 1610), false, 'all cached but the expansion grew: look the new runs up');
  assert.equal(stagesDone(0, 1613, 1613), true);
  assert.equal(stagesDone(3, 1613, 1613), false, 'runs left to fly');
  assert.equal(stagesDone(0, 1610, -1), false, 'first stage always re-expands once');
});
