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
  CAMPAIGN_VERSION, DEFAULT_SEEDS, G8_SEEDS, G9_SEEDS, G11_JOINT, G14_ROLES, G14_KINDS, G14_PHASES, G15_SWITCHES, G16_CASES,
  jointPlan, jointPlantModel, installPlant, missionOk, dg1Ok, runFlags, robustDecision, aggregateAll, attachUncertainty,
  reduceUncertainty, uncertaintyText, instantBackTable, estimateCost,
} from '../src/analysis/campaign.js';
import { Simulator } from '../src/sim/simulator.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { buildMission } from '../src/sim/mission.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
/** Servo roles as src/sim/faults.js servoRoles reports them (subset; indices are the servo indices of the presets). */
const FAKE_SERVOS = {
  'tilt-2p2': [{ index: 0, name: 'aileron-L', role: 'aileron', side: 'left' }, { index: 1, name: 'aileron-R', role: 'aileron', side: 'right' }, { index: 2, name: 'elevator', role: 'elevator', side: 'center' }, { index: 4, name: 'tilt-R', role: 'tilt', side: 'right' }],
  quadplane: [{ index: 2, name: 'ruddervator-L', role: 'ruddervator', side: 'left' }],
  'tailsitter-quad': [{ index: 0, name: 'elevon-L', role: 'elevon', side: 'left' }, { index: 1, name: 'elevon-R', role: 'elevon', side: 'right' }],
};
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
  const ctx = makeContext({ quick: true, roles: { 'tilt-2p2': [{ index: 0, role: 'tilt', side: 'right' }], quadplane: [{ index: 4, role: 'cruise', side: 'center' }], 'tailsitter-quad': [{ index: 0, role: 'liftcruise', side: 'right' }] }, servoRoles: FAKE_SERVOS });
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

// ------------------------------------------------------------------------------------------------ campaign-3 additions
test('campaign-3: version bumped; G8 / G9 seeds appended to the original ones (common random numbers)', () => {
  assert.equal(CAMPAIGN_VERSION, 'campaign-3');
  assert.equal(G8_SEEDS.length, 6);
  assert.equal(G9_SEEDS.length, 4);
  assert.deepEqual(G8_SEEDS.slice(0, 3), [...DEFAULT_SEEDS], 'G8: the scored seeds 0/5/9 first, three appended');
  assert.deepEqual(G9_SEEDS.slice(0, 2), [0, 5], 'G9: the scored seeds 0/5 first, two appended');
  for (const s of [...G8_SEEDS, ...G9_SEEDS]) assert.ok(![13, 17, 23].includes(s), `seed ${s} collides with validate.js / probe seeds`);
  const ctx = makeContext();
  const g8 = GROUPS.G8.expand(ctx), g9 = GROUPS.G9.expand(ctx);
  assert.deepEqual([...new Set(g8.map((s) => s.seed))].sort((a, b) => a - b), [...G8_SEEDS].sort((a, b) => a - b));
  assert.deepEqual([...new Set(g9.map((s) => s.seed))].sort((a, b) => a - b), [...G9_SEEDS].sort((a, b) => a - b));
  // CRN: the same cell is flown with the same turbulence seed by every design; the wind seed is a fixed function of the run seed
  // (validate.js per-direction base + run seed)
  for (const dir of [0, 45, 90, 135, 180]) assert.equal(new Set(g8.filter((x) => x.env?.wind?.meanSpeed > 0 && x.tags.dir === dir).map((x) => x.env.wind.seed - x.seed)).size, 1, `dir ${dir}`);
  const cell = (d) => g8.find((s) => s.design === d && s.tags.w === 6.5 && s.tags.dir === 90 && s.seed === 211);
  assert.deepEqual(cell('tilt-2p2').env, cell('tailsitter-quad').env);
});

test('campaign-3: key fields unchanged when modelForm / initial are absent; both enter the key when given', () => {
  const a = makeRun({ group: 'G16', scenario: 'x', design: 'quadplane', method: 'flown', env: calmEnv(), mission: { type: 'transition-test', opts: { cruiseSpeed: 20 } }, seed: 0 });
  const kf = keyFields(a);
  assert.ok(!('modelForm' in JSON.parse(JSON.stringify(kf))) && !('initial' in JSON.parse(JSON.stringify(kf))), 'absent fields do not appear');
  const b = makeRun({ ...a, initial: { soc: 0.25 } }), c = makeRun({ ...a, modelForm: { 'aero.dynamicStall': false } });
  assert.notEqual(a.key, b.key);
  assert.notEqual(a.key, c.key);
  assert.deepEqual(keyFields(b).initial, { soc: 0.25 });
  const ctx = makeContext();
  const g16 = GROUPS.G16.expand(ctx);
  assert.equal(g16.length, 3 * G16_CASES.length * 2 * 3);
  assert.ok(g16.every((s) => s.initial && s.initial.soc === 0.25));
  assert.ok(g16.filter((s) => s.initial.packTempC === -10).every((s) => s.env.tempC === -10), 'cold-soaked pack on a −10 °C day');
});

test('campaign-3: G14 servo faults cover every servo of the listed roles × kinds × phases × environments × seeds', () => {
  const ctx = makeContext({ servoRoles: FAKE_SERVOS });
  const specs = GROUPS.G14.expand(ctx);
  const nServo = Object.values(FAKE_SERVOS).flat().filter((x) => G14_ROLES.includes(x.role)).length;
  assert.equal(specs.length, nServo * G14_KINDS.length * G14_PHASES.length * 2 * DEFAULT_SEEDS.length);
  assert.deepEqual([...new Set(specs.map((s) => s.tags.phase))].sort(), ['back', 'cruise', 'front']);
  const slow = specs.find((s) => s.faults[0].kind === 'servo-slow');
  assert.equal(slow.faults[0].rateFrac, 0.25);
  assert.ok(specs.every((s) => s.faults.length === 1 && Number.isInteger(s.faults[0].servo) && s.faults[0].at.phase));
  assert.equal(new Set(specs.map((s) => s.key)).size, specs.length);
  // quick: jam / cruise / calm, first servo of each role
  const q = GROUPS.G14.expand(makeContext({ quick: true, servoRoles: FAKE_SERVOS, seeds: [0] }));
  assert.equal(q.length, 3 + 1 + 1, 'tilt-2p2: aileron, elevator, tilt; quadplane: ruddervator; tailsitter: elevon');
  assert.deepEqual(GROUPS.G14.expand(makeContext()), [], 'no servo roles → group empty');
});

test('campaign-3: G15 baselines are the identical G8 / G9 runs; switches change the key; the estimator switch only in crosswind', () => {
  const ctx = makeContext();
  const base = new Set([...GROUPS.G8.expand(ctx), ...GROUPS.G9.expand(ctx)].map((s) => s.key));
  const specs = GROUPS.G15.expand(ctx);
  const b = specs.filter((s) => !s.tags.sw), sw = specs.filter((s) => s.tags.sw);
  assert.ok(b.length > 0 && b.every((s) => base.has(s.key)), 'every G15 baseline shares the key of a scored G8 / G9 run');
  assert.ok(sw.every((s) => !base.has(s.key)), 'switched runs are new runs');
  const est = sw.filter((s) => s.tags.sw === G15_SWITCHES[G15_SWITCHES.length - 1].id);
  assert.ok(est.length > 0 && est.every((s) => s.tags.w > 0 && s.tags.dir === 90 && s.sensors.windEstimator === 'truth-lag'));
  assert.ok(sw.filter((s) => s.modelForm).every((s) => Object.keys(s.modelForm).every((k) => k.startsWith('aero.'))));
  assert.equal(GROUPS.G15.aggregate(ctx).rows.length, 0, 'not scored');
});

test('campaign-3: G11 joint draws are paired (same LHS row) and the controller keeps the nominal model', () => {
  const { plan } = jointPlan(G11_JOINT.lhsN, G11_JOINT.lhsSeed);
  assert.ok(!plan.registry.some((e) => e.stage === 'eval'), 'eval-stage entries are not flown');
  const sharedDim = plan.dims.find((d) => d.id === 'drag.buildup|shared');
  assert.equal(sharedDim.designs.length, 3, 'a shared entry is one LHS dimension for all designs');
  for (const draw of [0, 7]) {
    const v = ['tilt-2p2', 'quadplane', 'tailsitter-quad'].map((d) => jointPlantModel(d, { ...G11_JOINT, draw }).values);
    assert.equal(v[0].get('drag.buildup'), v[1].get('drag.buildup'));
    assert.equal(v[1].get('drag.buildup'), v[2].get('drag.buildup'));
  }
  const ctx = makeContext();
  const joint = GROUPS.G11.expand(ctx).filter((s) => s.tags.part === 'joint');
  assert.equal(joint.length, 3 * G11_JOINT.lhsN * 2);
  for (let i = 0; i < G11_JOINT.lhsN; i++) assert.equal(joint.filter((s) => s.tags.draw === i).length, 6);
});

test('campaign-3: installPlant with the nominal model is bit-identical; a heavier plant needs more power', { timeout: 60000 }, () => {
  const d = 'quadplane';
  const opts = () => ({ env: windEnv(6.5, 90, { seed: 0 }), missionType: 'hover-endurance', missionOpts: { hoverTime: 4 }, sensors: 'realistic', seed: 1, maxTime: 14, logHz: 2 });
  const fly = (sim) => { sim.start(); while (!sim.finished && !sim.crashed && sim.state.t < 14) sim.step(0.5); return sim; };
  const a = fly(new Simulator(buildVehicle(getPreset(d)), opts()));
  const sb = new Simulator(buildVehicle(getPreset(d)), opts());
  installPlant(sb, buildVehicle(getPreset(d)), { label: 'same' });
  const b = fly(sb);
  assert.deepEqual([...b.state.pos], [...a.state.pos]);
  assert.equal(b.summary().totalWh, a.summary().totalWh);
  const p = getPreset(d); p.mass = { ...p.mass, payload: (p.mass?.payload ?? 1.5) + 0.8 };
  const sc = new Simulator(buildVehicle(getPreset(d)), opts());
  installPlant(sc, buildVehicle(p), { label: 'heavy' });
  const c = fly(sc);
  assert.ok(c.summary().totalWh > a.summary().totalWh * 1.03, `heavier plant: ${c.summary().totalWh} vs ${a.summary().totalWh} Wh`);
  assert.equal(c.model.mass, a.model.mass, 'the controller keeps the nominal model');
});

test('campaign-3: D-G1 success, flags and the domain-robustness of a decision', () => {
  const pass = { missionPass: true, status: 'pass', reasons: [] };
  const lim = { missionPass: true, status: 'operational-limit-violation', reasons: [{ name: 'battery-current', category: 'operational-limit' }] };
  const dom = { missionPass: true, status: 'invalid-model-domain', reasons: [{ name: 'rotor-vrs', category: 'model-domain' }] };
  const load = { missionPass: false, status: 'mission-fail', reasons: [{ name: 'load', category: 'mission' }] };
  assert.equal(dg1Ok()(pass), true);
  assert.equal(dg1Ok()(lim), false, 'an operational-limit violation fails the run');
  assert.equal(dg1Ok()(dom), true, 'DOMAIN-only: scored on the mission criteria');
  assert.equal(dg1Ok(missionOk, true)(dom), false, 'strict: counted as a failure');
  assert.deepEqual(runFlags(lim).limits, ['battery-current']);
  assert.deepEqual(runFlags(load).limits, ['load'], 'structural load is a limit');
  assert.deepEqual(runFlags(dom).domain, ['rotor-vrs']);
  assert.equal(missionOk({ pass: true }), true, 'old records: pass');
  const w = { result: 'win', winner: 'quadplane', tie: [], text: 'a' }, t = { result: 'tie', winner: null, tie: ['quadplane', 'tilt-2p2'], text: 'b' };
  assert.equal(robustDecision(w, { ...w }).decision.result, 'win');
  const ne = robustDecision(w, t);
  assert.equal(ne.decision.result, 'not established');
  assert.equal(ne.robust.established, false);
});

test('campaign-3: scoreboard counts neither "not established" nor "reported" rows', () => {
  const D = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
  const row = (decision) => ({ scenario: 's', metric: 'm', label: 'l', values: {}, display: {}, decision });
  GROUPS.GTEST = {
    id: 'GTEST', title: 't', expand: () => [], grid: () => ({}),
    aggregate: () => ({ rows: [row({ result: 'win', winner: 'quadplane', tie: [] }), row({ result: 'not established', winner: null, tie: [] }), row({ result: 'reported', winner: null, tie: [] }), row({ result: 'tie', winner: null, tie: ['tilt-2p2', 'quadplane'] })], tables: [], notes: [] }),
  };
  try {
    const s = aggregateAll(makeContext({ groups: ['GTEST'] }));
    assert.deepEqual(D.map((d) => s.scoreboard[d].rows), [2, 2, 2]);
    assert.equal(s.scoreboard.quadplane.wins, 1);
    assert.equal(s.scoreboard['tilt-2p2'].ties, 1);
    assert.equal(s.scoreboard.quadplane.notEstablished, 1);
    assert.equal(s.groups[0].rowsReported, 1);
    assert.equal(s.uncertainty.available, false, 'no study given → flagged absent');
  } finally { delete GROUPS.GTEST; }
});

test('campaign-3: uncertainty attachment — absent, present (P(rank 1), paired interval, robust win) and stale', () => {
  const D = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
  const mk = () => ({
    designs: D, scoreboard: Object.fromEntries(D.map((d) => [d, { wins: 1, ties: 0, rows: 1 }])),
    nominalTrim: { 'tilt-2p2': { missionEnergyWh: 100 }, quadplane: { missionEnergyWh: 90 }, 'tailsitter-quad': { missionEnergyWh: 95 } },
    groups: [{ id: 'G1', scoreboard: Object.fromEntries(D.map((d) => [d, { wins: 0, ties: 0 }])), rows: [
      { rule: 'energy', unit: 'Wh', metric: 'reference-mission energy', label: 'nominal payload', better: 'low', ucExact: true, values: { 'tilt-2p2': 100, quadplane: 90, 'tailsitter-quad': 95 }, decision: { result: 'win', winner: 'quadplane', tie: [] } },
      { rule: 'rate', metric: 'pass rate', label: 'x', decision: { result: 'tie', winner: null, tie: D } },
    ] }],
  });
  const s0 = attachUncertainty(mk(), null);
  assert.equal(s0.uncertainty.available, false);
  assert.equal(s0.groups[0].rows[0].uncertainty, null);
  assert.equal(s0.groups[0].rows[1].uncertainty, undefined, 'rate rows untouched');
  assert.equal(uncertaintyText(s0.groups[0].rows[0]), 'study absent');
  const study = reduceUncertainty({
    meta: { generated: '2026-12-22', note: 'PRELIMINARY test' },
    nominal: { 'tilt-2p2': { metrics: { missionEnergyWh: 100 } }, quadplane: { metrics: { missionEnergyWh: 90.2 } }, 'tailsitter-quad': { metrics: { missionEnergyWh: 95 } } },
    summary: { N: 64, rank1: { missionEnergyWh: { 'tilt-2p2': { p: 0.02 }, quadplane: { p: 0.9 }, 'tailsitter-quad': { p: 0.08 } } },
      pairs: [{ a: 'tilt-2p2', b: 'quadplane', metrics: { missionEnergyWh: { interval: [6, 14], pPositive: 1, nominal: 10 } } }, { a: 'quadplane', b: 'tailsitter-quad', metrics: { missionEnergyWh: { interval: [-8, -2], pPositive: 0, nominal: -5 } } }] },
  });
  const s1 = attachUncertainty(mk(), study);
  const u = s1.groups[0].rows[0].uncertainty;
  assert.equal(s1.uncertainty.available, true);
  assert.equal(s1.uncertainty.preliminary, true);
  assert.equal(s1.uncertainty.stale, false, '0.2 % apart is not stale');
  assert.equal(u.metric, 'missionEnergyWh');
  assert.equal(u.rank1.quadplane, 0.9);
  assert.deepEqual(u.pairs.find((p) => p.b === 'tilt-2p2').interval, [-14, -6], 'pair stored as tilt − quad, shown as quad − tilt');
  assert.equal(u.winRobust, true);
  assert.equal(s1.scoreboard.quadplane.winsRobustUnc, 1);
  // the decision rule itself is untouched (3 % floor)
  assert.equal(s1.groups[0].rows[0].decision.result, 'win');
  const st = JSON.parse(JSON.stringify(study)); st.nominal.quadplane.metrics.missionEnergyWh = 93;
  assert.equal(attachUncertainty(mk(), st).uncertainty.stale, true, '3 % apart → stale');
  const inc = JSON.parse(JSON.stringify(study)); inc.summary.pairs[1].metrics.missionEnergyWh.interval = [-8, 1];
  assert.equal(attachUncertainty(mk(), inc).groups[0].rows[0].uncertainty.winRobust, false, 'an interval through zero → not robust');
});

test('campaign-3: instant back hand-over table counts only runs whose MISSION failures are all back checks (gate names ignored)', () => {
  const ctx = makeContext({ designs: ['quadplane'] });
  const phases = [{ name: 'cruise', t0: 30 }, { name: 'hover', t0: 54.7, altLoss: 1.0, altGain: 0.2 }, { name: 'land', t0: 59 }];
  const base = { phases, events: ['back-transition-start@54.7', 'hover-mode@54.7'], aborts: [], missionPass: false, status: 'mission-fail' };
  const R = (key, extra) => { ctx.results.set(key, { metrics: { ...base, ...extra } }); return { key, design: 'quadplane', tags: {} }; };
  const runs = [
    R('a', { reasons: [{ name: 'back-alt-loss', category: 'mission' }, { name: 'transitions', category: 'mission' }] }),
    R('b', { reasons: [{ name: 'back-stall', category: 'mission' }, { name: 'rotor-vrs', category: 'model-domain' }] }),
    R('c', { status: 'operational-limit-violation', reasons: [{ name: 'back-stall', category: 'mission' }, { name: 'battery-current', category: 'operational-limit' }] }),
    R('d', { reasons: [{ name: 'back-stall', category: 'mission' }, { name: 'touchdown', category: 'mission' }] }),
  ];
  const t = instantBackTable(ctx, runs, () => 'all', 'test');
  assert.equal(t.rows.length, 1);
  assert.equal(t.rows[0][2], '4/4');
  assert.equal(t.rows[0][3], '2', 'a and b (a model-domain flag is ignored as in the primary pass); not c (limit) nor d (touchdown)');
  assert.equal(t.rows[0][5], '0/4 → 2/4');
});

test('campaign-3: cost model and --list estimate', async () => {
  const { listText } = await import('../scripts/campaign.js');
  const ctx = makeContext({ quick: true, servoRoles: FAKE_SERVOS, seeds: [0] });
  const specs = expandAll(ctx);
  assert.ok(specs.every((s) => estimateCost(s) > 0));
  const txt = listText(specs, ctx, 3);
  assert.match(txt, /G14/);
  assert.match(txt, /wall on 3 worker/);
});

test('campaign-3: report generator attaches the uncertainty study and draws the new figures', async () => {
  const { FIGURES, maybeAttachUncertainty } = await import('../scripts/campaign-report.js');
  for (const f of ['servo-fault-outcomes', 'model-form-sensitivity', 'uncertainty-rank']) {
    assert.equal(typeof FIGURES[f], 'function');
    assert.equal(FIGURES[f]({ designs: [], groups: [] }), null, `${f}: no data → no figure`);
  }
  const s = {
    designs: ['tilt-2p2', 'quadplane', 'tailsitter-quad'], scoreboard: { 'tilt-2p2': {}, quadplane: {}, 'tailsitter-quad': {} },
    groups: [
      { id: 'G14', tables: [{ title: 'G14 outcomes per servo (safe / hard / loss)', head: ['design', 'servo', 'jam cruise'], rows: [['quadplane', '2 ruddervator-L (ruddervator)', '3/0/0 (3)'], ['tailsitter', '0 elevon-L (elevon)', '1/1/1 (0)']] }] },
      { id: 'G15', sensitivity: [{ switch: 'dynamic stall off', family: 'G8', design: 'quadplane', baseK: 2, baseN: 3, swK: 3, swN: 3, decisionSame: true }] },
    ],
  };
  assert.match(FIGURES['servo-fault-outcomes'](s), /^<svg[\s\S]*<\/svg>\s*$/);
  assert.match(FIGURES['model-form-sensitivity'](s), /^<svg[\s\S]*<\/svg>\s*$/);
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'campaign-report-unc-'));
  try {
    assert.equal(maybeAttachUncertainty(s, dir), null, 'no study next to the input → nothing attached');
  } finally { fs.rmSync(dir, { recursive: true, force: true }); }
});

test('campaign-3: probe --out and D-G1 pass rule', async () => {
  const P = await import('../scripts/campaign-probe.js');
  assert.equal(P.parseArgs([]).out, 'docs/campaign-updated');
  assert.equal(P.parseArgs(['--out', 'docs/campaign']).out, 'docs/campaign');
  assert.deepEqual([...P.PROBE_SEEDS], [0, 5, 9]);
  assert.equal(P.g8Cells(CAMPAIGN_VERSION).length, 63, 'pre-registered 63 selection cells');
  assert.equal(P.passOk({ missionPass: true, status: 'operational-limit-violation', reasons: [{ name: 'battery-voltage', category: 'operational-limit' }] }), false);
  assert.equal(P.passOk({ pass: true, failures: [] }), true, 'old records: unchanged');
  assert.match(P.failureClass({ missionPass: true, finished: true, failures: ['battery-voltage'], reasons: [{ name: 'battery-voltage', category: 'operational-limit' }] }), /^limit only/);
});
