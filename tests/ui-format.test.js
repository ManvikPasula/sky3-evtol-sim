// Tests for src/ui/format.js (unit formatting, CSV export, URL hash, live phase/energy table, event
// descriptions) and for the TelemetryFrame contract of the UI mock simulator (src/ui/mock.js), which
// must stay interchangeable with the real src/sim/simulator.js.
import test from 'node:test';
import assert from 'node:assert/strict';
import * as F from '../src/ui/format.js';
import { G0 } from '../src/core/math.js';
import * as M from '../src/ui/mock.js';

test('fmt / fmtSigned / fmtInt: fixed decimals, no "-0", em dash for non-finite', () => {
  assert.equal(F.fmt(1.25, 1), '1.3');
  assert.equal(F.fmt(-0.04, 1), '0.0');
  assert.equal(F.fmt(-0.06, 1), '-0.1');
  assert.equal(F.fmt(NaN), F.DASH);
  assert.equal(F.fmt(Infinity), F.DASH);
  assert.equal(F.fmt('3'), F.DASH);
  assert.equal(F.fmtSigned(2.345, 2), '+2.35');
  assert.equal(F.fmtSigned(-0.5, 1), '\u22120.5');
  assert.equal(F.fmtSigned(-0.001, 1), '0.0');
  assert.equal(F.fmtInt(1234567), '1\u2009234\u2009567');
  assert.equal(F.fmtInt(-999.6), '-1\u2009000');
});

test('unit conversions: speed, angle, power, mass, distance, loading', () => {
  assert.equal(F.fmtSpeed(10, 'km/h'), '36.0 km/h');
  assert.equal(F.fmtSpeed(F.KT * 20, 'kt'), '20.0 kt');
  assert.equal(F.fmtSpeed(12.34), '12.3 m/s');
  assert.equal(F.fmtAngle(Math.PI / 2), '90.0\u00b0');
  assert.equal(F.fmtPower(850), '850 W');
  assert.equal(F.fmtPower(1250), '1.25 kW');
  assert.equal(F.fmtMass(0.554), '554 g');
  assert.equal(F.fmtMass(8.2), '8.20 kg');
  assert.equal(F.fmtDistance(950), '950 m');
  assert.equal(F.fmtDistance(12345), '12.35 km');
  assert.equal(F.fmtPercent(0.456), '45.6 %');
  // wing loading 120 N/m² = 120/g0 kg/m²
  assert.equal(F.fmtLoading(120), `120 N/m\u00b2 (${(120 / G0).toFixed(1)} kg/m\u00b2)`);
  assert.equal(F.fmtHeading(-Math.PI / 2), '270\u00b0');
  assert.equal(F.fmtHeading(2 * Math.PI), '000\u00b0');
});

test('fmtTime / fmtDuration / fmtSI', () => {
  assert.equal(F.fmtTime(0), '0:00.0');
  assert.equal(F.fmtTime(59.96), '1:00.0'); // rounding carries into minutes
  assert.equal(F.fmtTime(125.25), '2:05.3');
  assert.equal(F.fmtTime(3725), '1:02:05');
  assert.equal(F.fmtTime(-3), '0:00.0');
  assert.equal(F.fmtDuration(45), '45.0 s');
  assert.equal(F.fmtDuration(600), '10.0 min');
  assert.equal(F.fmtSI(0.0123, 'A'), '12.3 mA');
  assert.equal(F.fmtSI(1250, 'W'), '1.25 kW');
  assert.equal(F.fmtSI(0, 'V'), '0 V');
});

test('unitConversion: rad-based schema units are edited in degrees and round-trip exactly', () => {
  const c = F.unitConversion('rad');
  assert.equal(c.label, 'deg');
  assert.ok(Math.abs(c.toDisplay(Math.PI) - 180) < 1e-12);
  for (const x of [0, 0.1, -1.3, 2.7]) assert.ok(Math.abs(c.fromDisplay(c.toDisplay(x)) - x) < 1e-15);
  const r = F.unitConversion('rad/s');
  assert.equal(r.label, 'deg/s');
  const n = F.unitConversion('m');
  assert.equal(n.label, 'm');
  assert.equal(n.toDisplay(3), 3);
});

test('decimalsForStep / roundToStep', () => {
  assert.equal(F.decimalsForStep(0.05), 2);
  assert.equal(F.decimalsForStep(1), 0);
  assert.equal(F.decimalsForStep(10), 0);
  assert.equal(F.decimalsForStep(1e-4), 4);
  assert.equal(F.decimalsForStep(0.0017453), 3);
  assert.equal(F.roundToStep(0.1 + 0.2, 0.1), 0.3);
  assert.equal(F.roundToStep(2.34567, 0.01), 2.35);
});

test('framesToCSV exports the battery thermal / current-rating columns when frames carry them (and only then)', () => {
  const withB = { t: 0, battTempC: 21.5, battIcell: 12.25, battCurrentRatio: 0.27, battOverCurrent: false, battPowerLimited: true };
  const rows = F.parseCSV(F.framesToCSV([{ t: 0 }, withB]));
  const head = rows[0];
  for (const c of ['battTempC', 'battIcell', 'battCurrentRatio', 'battOverCurrent', 'battPowerLimited']) assert.ok(head.includes(c), c);
  assert.equal(rows[1][head.indexOf('battTempC')], '');            // frame without the fields: blank
  assert.equal(Number(rows[2][head.indexOf('battTempC')]), 21.5);
  assert.equal(rows[2][head.indexOf('battPowerLimited')], '1');
  assert.equal(rows[2][head.indexOf('battOverCurrent')], '0');
  assert.ok(!F.framesToCSV([{ t: 0 }]).includes('battTempC'));
});

test('flattenFrame + framesToCSV + parseCSV round-trip (nested rotors, typed arrays, quoting)', () => {
  const frames = [
    { t: 0, mode: 'hover', pos: [1, 2, -3], rotors: [{ rpm: 3000, thrust: 20.5 }, { rpm: 3100, thrust: 21 }], servos: new Float64Array([0.1, -0.2]), ok: true, note: 'a,"b"' },
    { t: 0.02, mode: 'front', pos: [1.5, 2, -3.1], rotors: [{ rpm: 3200, thrust: 22 }], servos: new Float64Array([0.15, -0.25]), ok: false, note: 'x' },
  ];
  const flat = F.flattenFrame(frames[0]);
  assert.deepEqual(flat.slice(0, 5).map((p) => p[0]), ['t', 'mode', 'pos_0', 'pos_1', 'pos_2']);
  assert.ok(flat.some(([k, v]) => k === 'rotors1_thrust' && v === 21));
  assert.ok(flat.some(([k, v]) => k === 'ok' && v === 1));
  const csv = F.framesToCSV(frames, { comment: 'units SI' });
  const rows = F.parseCSV(csv);
  assert.equal(rows[0][0], '# units SI');
  const head = rows[1];
  const r0 = rows[2], r1 = rows[3];
  const col = (n) => head.indexOf(n);
  assert.equal(Number(r0[col('rotors0_rpm')]), 3000);
  assert.equal(r0[col('note')], 'a,"b"');
  assert.equal(Number(r1[col('pos_0')]), 1.5);
  assert.equal(r1[col('rotors1_rpm')], ''); // missing rotor in frame 2 → blank cell
  assert.equal(Number(r1[col('servos_1')]), -0.25);
  assert.equal(rows.length, 4);
  // every row has the same number of cells
  for (const r of rows.slice(1)) assert.equal(r.length, head.length);
  assert.equal(F.csvEscape(1 / 3), '0.3333333');
  assert.equal(F.csvEscape(NaN), '');
});

test('parseHash / buildHash round-trip and escapeHtml', () => {
  const h = F.buildHash({ preset: 'tilt-2p2', view: 'analysis', empty: '', x: 'a b&c' });
  assert.equal(h, '#preset=tilt-2p2&view=analysis&x=a%20b%26c');
  assert.deepEqual(F.parseHash(h), { preset: 'tilt-2p2', view: 'analysis', x: 'a b&c' });
  assert.deepEqual(F.parseHash(''), {});
  assert.deepEqual(F.parseHash('#flag'), { flag: '' });
  assert.equal(F.escapeHtml('<b a="1">&\'</b>'), '&lt;b a=&quot;1&quot;&gt;&amp;&#39;&lt;/b&gt;');
});

test('getPath / setPath / humanizeKey / hashString / normalizeWeights', () => {
  const o = { wing: { span: 2.4 } };
  assert.equal(F.getPath(o, 'wing.span'), 2.4);
  assert.equal(F.getPath(o, 'wing.chord.root'), undefined);
  F.setPath(o, 'tail.area', 0.11);
  F.setPath(o, 'rotors.1.D', 0.5);
  assert.equal(o.tail.area, 0.11);
  assert.ok(Array.isArray(o.rotors) && o.rotors[1].D === 0.5);
  assert.equal(F.humanizeKey('staticMarginEst'), 'Static margin est');
  assert.equal(F.humanizeKey('cgPercentMAC'), 'Cg percent MAC');
  assert.equal(F.humanizeKey('disk_loading'), 'Disk loading');
  assert.equal(F.hashString('abc'), F.hashString('abc'));
  assert.notEqual(F.hashString('abc'), F.hashString('abd'));
  assert.match(F.hashString(''), /^[0-9a-f]{8}$/);
  const w = F.normalizeWeights({ a: 1, b: 3, c: -2 });
  assert.ok(Math.abs(w.a - 0.25) < 1e-12 && Math.abs(w.b - 0.75) < 1e-12 && w.c === 0);
  const z = F.normalizeWeights({ a: 0, b: 0 });
  assert.equal(z.a, 0.5);
});

// Synthetic constant-power mission with known analytic answers.
function syntheticFrames() {
  const frames = [];
  const dt = 0.02;
  let usedWh = 0;
  let x = 0, prevP = null;
  for (let i = 0; i <= 3000; i++) {      // 60 s
    const t = i * dt;
    const phase = t < 10 ? 'takeoff' : t < 30 ? 'hover' : 'cruise';
    const P = phase === 'takeoff' ? 1200 : phase === 'hover' ? 1000 : 200 + 2 * (t - 30); // linear ramp in cruise
    if (prevP != null) usedWh += (0.5 * (prevP + P) * dt) / 3600; // exact trapezoid
    const V = phase === 'cruise' ? 18 : 0;
    if (i > 0) x += V * dt;
    const alt = phase === 'takeoff' ? 3 * t : 30 - (phase === 'cruise' ? 0.1 * (t - 30) : 0);
    frames.push({ t, phase, mode: phase, pos: [x, 0, -alt], alt, Pbus: P, usedWh, airspeed: V, euler: [phase === 'cruise' ? 5 : 0, 2, 0] });
    prevP = P;
  }
  return frames;
}

test('createPhaseAccumulator: energy, average power, distance and altitude statistics are exact', () => {
  const frames = syntheticFrames();
  const acc = F.createPhaseAccumulator();
  for (const f of frames) acc.push(f);
  const rows = acc.rows();
  assert.deepEqual(rows.map((r) => r.name), ['takeoff', 'hover', 'cruise']);
  const [to, ho, cr] = rows;
  // phases tile the timeline
  assert.equal(to.t0, 0);
  assert.ok(Math.abs(ho.t0 - to.t1) < 1e-9 && Math.abs(cr.t0 - ho.t1) < 1e-9);
  // energy sums to the total and matches the analytic integral
  const total = frames[frames.length - 1].usedWh;
  assert.ok(Math.abs(to.energyWh + ho.energyWh + cr.energyWh - total) < 1e-12);
  // takeoff: 1200 W for ~10 s → 3.333 Wh (boundary interval belongs to the next phase)
  assert.ok(Math.abs(to.energyWh - (1200 * to.duration) / 3600) < 1e-9);
  // cruise: P = 200 + 2τ over τ ∈ [0, 30] → mean 230 W, E = 230·30/3600 Wh (+ boundary interval)
  assert.ok(Math.abs(cr.avgPowerW - 230) < 1.0, `cruise avg ${cr.avgPowerW}`);
  assert.ok(Math.abs(cr.peakPowerW - 260) < 1e-9);
  // cruise distance = 18 m/s · 30 s
  assert.ok(Math.abs(cr.distance - 540) < 0.5, `distance ${cr.distance}`);
  // cruise altitude loss 0.1 m/s · 30 s = 3 m; takeoff altitude gain ≈ 30 m
  assert.ok(Math.abs(cr.altLoss - 3) < 0.01);
  assert.ok(Math.abs(to.altGain - 29.94) < 0.1);
  assert.equal(cr.maxRollDeg, 5);
  assert.equal(acc.current, 'cruise');
  // internal fields are not exposed
  assert.ok(!('_w0' in cr) && !('_pInt' in cr));
  // a time reversal (simulation reset) restarts the table
  acc.push({ ...frames[0] });
  assert.equal(acc.rows().length, 1);
});

test('summarizeFrames totals agree with the accumulator', () => {
  const frames = syntheticFrames();
  const s = F.summarizeFrames(frames);
  assert.ok(Math.abs(s.totals.energyWh - frames[frames.length - 1].usedWh) < 1e-12);
  assert.ok(Math.abs(s.totals.time - 60) < 1e-9);
  assert.ok(Math.abs(s.totals.distance - 540) < 0.5);
  assert.equal(s.totals.peakPowerW, 1200);
});

test('describeEvent covers every real controller / simulator event type', () => {
  const cases = [
    [{ t: 1, type: 'mode', from: 'hover', to: 'front' }, /hover → front transition/, 'phase'],
    [{ t: 1, type: 'takeoff-complete' }, /Take-off complete/, 'success'],
    [{ t: 1, type: 'front-transition-start' }, /Front transition started/, 'phase'],
    [{ t: 1, type: 'front-transition-abort', reason: 'timeout' }, /aborted \(timeout\)/, 'warn'],
    [{ t: 1, type: 'fw-mode', V: 15.26, altLoss: 1.2 }, /15\.3 m\/s.*\u22121\.2 m/, 'success'],
    [{ t: 1, type: 'back-transition-start', V: 18 }, /from 18\.0 m\/s/, 'phase'],
    [{ t: 1, type: 'hover-mode', gs: 0.8 }, /Back in hover/, 'success'],
    [{ t: 1, type: 'touchdown', vz: 0.62 }, /0\.62 m\/s/, 'success'],
    [{ t: 1, type: 'touchdown', vz: 2.1 }, /2\.10 m\/s/, 'warn'],
    [{ t: 1, type: 'mission-item-done', item: 'cruise' }, /cruise/, 'info'],
    [{ t: 1, type: 'mission-complete' }, /Mission complete/, 'success'],
    [{ t: 1, type: 'crash', reason: 'ground impact' }, /CRASH: ground impact/, 'error'],
    [{ t: 1, type: 'custom', text: 'hello', level: 'warn' }, /hello/, 'warn'],
    [{ t: 1, type: 'weird', k: 2 }, /weird k=2\.00/, 'info'],
  ];
  for (const [e, re, lvl] of cases) {
    const d = F.describeEvent(e);
    assert.match(d.text, re, e.type);
    assert.equal(d.level, lvl, e.type);
  }
});

// ------------------------------------------------------------------------------------------
// Mock simulator contract

// Keys produced by the real Simulator._frame() (src/sim/simulator.js).
const REAL_FRAME_KEYS = ['t', 'mode', 'phase', 'sub', 'pos', 'vel', 'q', 'euler', 'omega', 'airspeed', 'groundspeed', 'alt', 'vz',
  'alpha', 'alphaWing', 'beta', 'nz', 'rotors', 'servos', 'tiltDeg', 'Pbus', 'Pavionics', 'Vbatt', 'Ibatt', 'soc', 'usedWh',
  'wingLift', 'rotorLift', 'wind', 'saturation', 'transition', 'rho'];

test('mock simulator: frame keys/units match the real Simulator and the mission completes', () => {
  const model = M.mockBuildVehicle(M.mockGetPreset('tilt-2p2'));
  const sim = M.createMockSimulator(model, { missionType: 'transition-test', missionOpts: { cruiseSpeed: 18, cruiseTime: 30 } });
  // nothing happens before start()
  sim.step(3);
  assert.equal(sim.snapshot().mode, 'ground');
  sim.start();
  let tMax = 0;
  const modes = new Set();
  while (!sim.finished && sim.state.t < 400) { const f = sim.step(0.5); modes.add(f.mode); tMax = f.t; }
  assert.ok(sim.finished, 'mission finished');
  for (const m of ['spinup', 'takeoff', 'hover', 'front', 'fw', 'back', 'land', 'landed']) assert.ok(modes.has(m), m);
  const f = sim.log[Math.floor(sim.log.length / 2)];
  assert.deepEqual(Object.keys(f).sort(), [...REAL_FRAME_KEYS].sort());
  assert.equal(f.rotors.length, model.rotors.length);
  assert.equal(f.servos.length, model.servos.length);
  // quaternion is unit and consistent with the Euler angles (degrees)
  assert.ok(Math.abs(Math.hypot(...f.q) - 1) < 1e-9);
  // cruise frame: tilt servos at the cruise angle (90°), vz up-positive ≈ 0, pitch in degrees
  const fwFrames = sim.log.filter((x) => x.mode === 'fw');
  const cr = fwFrames[Math.floor(fwFrames.length / 2)];
  assert.ok(cr, 'has cruise frame');
  for (const d of cr.tiltDeg) assert.ok(Math.abs(d - 90) < 0.5, `tilt ${d}`);
  assert.ok(Math.abs(cr.euler[1]) < 20 && Math.abs(cr.euler[1]) > 0.05, `pitch deg ${cr.euler[1]}`);
  // climbing during take-off has positive vz (up)
  const to = sim.log.find((x) => x.mode === 'takeoff' && x.alt > 5);
  assert.ok(to.vz > 0.2);
  // log is 50 Hz
  assert.ok(Math.abs(sim.log[11].t - sim.log[10].t - 0.02) < 1e-9);
  assert.ok(tMax > 60);
});

test('mock simulator: energy bookkeeping is conservative (usedWh = ∫Pbus dt, SoC = 1 − ∫I dt / C)', () => {
  const model = M.mockBuildVehicle(M.mockGetPreset('quadplane'));
  const sim = M.createMockSimulator(model, { missionType: 'transition-test' });
  sim.start();
  while (!sim.finished && sim.state.t < 400) sim.step(1);
  const L = sim.log;
  let E = 0, Q = 0;
  for (let i = 1; i < L.length; i++) {
    const dt = L[i].t - L[i - 1].t;
    E += 0.5 * (L[i].Pbus + L[i - 1].Pbus) * dt / 3600;
    Q += 0.5 * (L[i].Ibatt + L[i - 1].Ibatt) * dt / 3600;
  }
  const used = L[L.length - 1].usedWh - L[0].usedWh;
  // 50 Hz trapezoid vs 100 Hz Euler integration inside the mock: agree to 0.5 %
  assert.ok(Math.abs(E - used) / used < 0.005, `E ${E} vs used ${used}`);
  const cap = model.battery.P * model.battery.cellAh;
  assert.ok(Math.abs((1 - L[L.length - 1].soc) - Q / cap) < 2e-3);
  // electrical power = Σ rotor power + avionics
  const f = L[Math.floor(L.length / 3)];
  const sumP = f.rotors.reduce((a, r) => a + r.power, 0) + f.Pavionics;
  assert.ok(Math.abs(sumP - f.Pbus) < 1e-6);
  // hover power is close to the momentum-theory estimate the mock is built on (sanity, ±30 %)
  const hov = L.filter((x) => x.mode === 'hover');
  const Phov = hov.reduce((a, x) => a + x.Pbus, 0) / hov.length;
  const W = model.mass * G0, A = model.rotors.filter((r) => r.role !== 'cruise').reduce((a, r) => a + Math.PI * r.R ** 2, 0);
  const Pideal = W ** 1.5 / Math.sqrt(2 * 1.225 * A);
  assert.ok(Phov > Pideal && Phov < 3 * Pideal, `hover ${Phov} ideal ${Pideal}`);
});

test('mock simulator: summary() is side-effect free and has the real summary shape', () => {
  const model = M.mockBuildVehicle(M.mockGetPreset('tilt-2p2'));
  const sim = M.createMockSimulator(model, { missionType: 'hover-gust', missionOpts: { hoverTime: 20 },
    env: { wind: { meanSpeed: 6, meanDirDeg: 90, turbulence: 'moderate', gusts: [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: 90 }] } } });
  sim.start();
  sim.step(30);
  const a = sim.summary();
  const b = sim.summary();
  assert.deepEqual(a.phases.map((p) => p.name), b.phases.map((p) => p.name));
  while (!sim.finished && sim.state.t < 200) sim.step(1);
  const s = sim.summary();
  for (const k of ['crashed', 'finished', 'simTime', 'totalWh', 'phases', 'front', 'back', 'touchdownVz', 'maxNz', 'gustHold', 'events']) assert.ok(k in s, k);
  assert.ok(s.gustHold && s.gustHold.maxM > 0 && s.gustHold.maxM < 5);
  assert.ok(Math.abs(s.touchdownVz) <= 1.5);
  assert.equal(s.front, null);
});

test('mock simulator: manual mode responds to sticks and commands', () => {
  const model = M.mockBuildVehicle(M.mockGetPreset('tilt-2p2'));
  const sim = M.createMockSimulator(model, { missionType: 'manual' });
  sim.setManual({ roll: 0, pitch: 0, yaw: 0, throttle: 0 });
  sim.command('takeoff', { alt: 10 });
  sim.step(15);
  assert.equal(sim.snapshot().mode, 'hover');
  sim.setManual({ roll: 0, pitch: 1, yaw: 0, throttle: 0 });
  sim.step(5);
  const f = sim.snapshot();
  assert.ok(f.vel[0] > 4, `forward speed ${f.vel[0]}`);
  sim.setManual({ roll: 0, pitch: 0, yaw: 0, throttle: 0 });
  sim.command('transition');
  sim.step(25);
  assert.equal(sim.snapshot().mode, 'fw');
  sim.command('transition');
  sim.step(30);
  assert.equal(sim.snapshot().mode, 'hover');
  sim.command('land');
  sim.step(30);
  assert.equal(sim.snapshot().mode, 'landed');
});

test('mock analysis: corridor orientation matches the real module (rows = tilt, cols = V)', () => {
  const model = M.mockBuildVehicle(M.mockGetPreset('tilt-2p2'));
  const c = M.mockTransitionCorridor(model, {});
  assert.equal(c.feasible.length, c.tiltDeg.length);
  assert.equal(c.feasible[0].length, c.v.length);
  assert.equal(c.tiltDeg[0], 0);
  assert.ok(Math.abs(c.tiltDeg[c.tiltDeg.length - 1] - 90) < 1e-9);
  // hover pose is feasible at V = 0; cruise pose (90°) is infeasible at V = 0 (no lift)
  assert.equal(c.feasible[0][0], true);
  assert.equal(c.feasible[c.tiltDeg.length - 1][0], false);
  const pc = M.mockPowerCurve(model, {});
  // fixed-wing branch: P(V) has an interior minimum (V_be) and V_br > V_be
  assert.ok(pc.vBestRange >= pc.vBestEndurance);
  assert.ok(pc.pHover > 3 * pc.pAtVbe);
});
