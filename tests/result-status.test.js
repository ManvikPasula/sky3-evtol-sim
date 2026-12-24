// Result status, limit gating and provenance (audit F29 / F02 / F10 / F22): explicit numerical failures instead of plausible
// plots, physics-step extrema, rotor-validity exposure, tilt-servo loads, operational-limit and model-domain gates in
// evaluateRun, reset() reproducibility, and the provenance / stale-result check of generated results. ≈ 20–30 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator, RESULT_STATUSES, RESULT_LIMITS, SIM_DEFAULTS, resultChecks, resultStatus } from '../src/sim/simulator.js';
import { evaluateRun, LIMITS, codeClosure, codeHash, provenance, checkStale } from '../scripts/validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const CALM = { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } };
const SHORT = { env: CALM, missionType: 'hover-gust', missionOpts: { hoverTime: 2, takeoffAlt: 4 }, sensors: 'ideal', seed: 1 };

function fly(sim, tMax = 120) {
  sim.start();
  while (!sim.finished && !sim.crashed && sim.state.t < tMax) sim.step(0.5);
  return sim;
}
const allFinite = (s) => ['pos', 'vel', 'q', 'omega', 'rotorW', 'servo', 'servoRate'].every((k) => !s[k] || Array.from(s[k]).every(Number.isFinite)) &&
  ['t', 'usedAh', 'usedJ', 'battTempC'].every((k) => s[k] === undefined || Number.isFinite(s[k]));

// one nominal short flight shared by the crafted-summary tests (built lazily)
let _nominal = null;
function nominal() {
  if (!_nominal) { const sim = fly(new Simulator(buildVehicle(getPreset('quadplane')), SHORT)); _nominal = { sim, s: sim.summary() }; }
  return _nominal;
}

test('F29 status: precedence numerical > solver > model domain > mission > operational limit > pass; reasons list every failed check', () => {
  assert.deepEqual([...RESULT_STATUSES], ['numerical-failure', 'solver-nonconvergence', 'invalid-model-domain', 'mission-fail', 'operational-limit-violation', 'pass']);
  const c = (category, name, ok = false) => ({ category, name, ok, value: 1, limit: 0 });
  assert.equal(resultStatus([c('mission', 'finished', true)]).status, 'pass');
  assert.equal(resultStatus([c('operational-limit', 'batt-cutoff')]).status, 'operational-limit-violation');
  assert.equal(resultStatus([c('operational-limit', 'batt-cutoff'), c('mission', 'touchdown')]).status, 'mission-fail');
  assert.equal(resultStatus([c('mission', 'touchdown'), c('model-domain', 'rotor-vrs')]).status, 'invalid-model-domain');
  assert.equal(resultStatus([c('model-domain', 'rotor-vrs'), c('solver', 'bus-solver')]).status, 'solver-nonconvergence');
  const all = resultStatus([c('solver', 'bus-solver'), c('numerical', 'integrity'), c('mission', 'touchdown'), c('operational-limit', 'batt-brownout')]);
  assert.equal(all.status, 'numerical-failure');
  assert.deepEqual(all.reasons.map((r) => r.name), ['bus-solver', 'integrity', 'touchdown', 'batt-brownout']);
  assert.equal(resultStatus([{ name: 'legacy', ok: false }]).status, 'mission-fail', 'a check without category is a mission check');
  // one source of truth: validate.js LIMITS carries the simulator's thresholds unchanged
  for (const [k, v] of Object.entries(RESULT_LIMITS)) assert.equal(LIMITS[k], v, k);
  // SIM_DEFAULTS (provenance of studies that use the defaults) = what the constructor really uses
  const sim = new Simulator(buildVehicle(getPreset('quadplane')), { env: CALM });
  assert.equal(sim.opts.dt, SIM_DEFAULTS.dt); assert.equal(sim.ctrlHz, SIM_DEFAULTS.ctrlHz); assert.equal(sim.opts.logHz, SIM_DEFAULTS.logHz);
});

test('F29 integrity: NaN / Inf in any state component stops the run with an explicit numerical failure (not a plausible crash or a NaN pass)', () => {
  // before the fix: usedJ = NaN → "finished", totalWh NaN, no flag; usedAh = NaN or servo = Inf → "ground impact at ~18–20 m/s";
  // battTempC = NaN mid-flight → silently reset to ambient
  const cases = [
    ['tilt-2p2', 'rotorW[1]', (s) => { s.rotorW[1] = NaN; }],
    ['tilt-2p2', 'usedJ', (s) => { s.usedJ = NaN; }],
    ['quadplane', 'usedAh', (s) => { s.usedAh = NaN; }],
    ['tilt-2p2', 'servo[0]', (s) => { s.servo[0] = Infinity; }],
    ['quadplane', 'battTempC', (s) => { s.battTempC = NaN; }],
    // F15 aerodynamic states: a NaN first component would read as "not initialised" and be silently re-initialised
    ['tilt-2p2', 'aeroState[0]', (s) => { s.aeroState[0] = NaN; }],
  ];
  for (const [id, comp, inject] of cases) {
    const sim = new Simulator(buildVehicle(getPreset(id)), SHORT);
    sim.start();
    while (sim.state.t < 3) sim.step(0.5);
    inject(sim.state);
    const t0 = sim.state.t;
    while (!sim.finished && !sim.crashed && sim.state.t < 60) sim.step(0.5);
    const s = sim.summary();
    assert.ok(sim.crashed, `${id} ${comp}: run stopped`);
    assert.match(sim.crashReason, new RegExp(`^numerical failure: non-finite ${comp.replace(/[[\]]/g, '\\$&')} `), `${id} ${comp}: ${sim.crashReason}`);
    assert.ok(Math.abs(sim.state.t - t0) < 1e-9, `${id} ${comp}: stopped at the injection, not ${sim.state.t - t0} s later`);
    assert.equal(s.resultStatus.status, 'numerical-failure', `${id} ${comp}`);
    assert.equal(s.integrity.ok, false);
    assert.equal(s.integrity.firstFailure.component, comp);
    assert.ok(s.events.some((e) => e.type === 'numerical-failure'));
    const ev = evaluateRun(s, { mission: 'hover-gust' });
    assert.equal(ev.pass, false); assert.equal(ev.status, 'numerical-failure');
    assert.ok(ev.failures.some((f) => f.name === 'integrity' && f.category === 'numerical'));
  }
});

test('F29 integrity: a non-finite physics-step result or control-rate evaluation keeps the LAST FINITE state', () => {
  for (const where of ['step', 'evaluate']) {
    const sim = new Simulator(buildVehicle(getPreset('quadplane')), SHORT);
    sim.start();
    while (sim.state.t < 3) sim.step(0.5);
    const ph = sim.physics, orig = ph[where].bind(ph);
    let armed = true;
    ph[where] = (...a) => {
      const r = orig(...a);
      if (!armed) return r;
      armed = false;
      return where === 'step' ? { ...r, vel: [r.vel[0], NaN, r.vel[2]] } : { ...r, Fbody: [r.Fbody[0], r.Fbody[1], NaN] };
    };
    const before = JSON.stringify({ pos: sim.state.pos, vel: sim.state.vel, t: sim.state.t });
    sim.step(0.5);
    ph[where] = orig;
    assert.ok(sim.crashed, where);
    assert.match(sim.crashReason, where === 'step' ? /numerical failure: non-finite vel\[1\] .*state after step/ : /numerical failure: non-finite Fbody\[2\] .*control-rate evaluation/);
    assert.ok(allFinite(sim.state), `${where}: the stored state is the last finite one`);
    assert.ok(sim.state.t >= JSON.parse(before).t);
    assert.equal(sim.summary().resultStatus.status, 'numerical-failure');
  }
});

test('F29 nominal: integrity, solver, extrema and status of a clean short flight', () => {
  const { sim, s } = nominal();
  assert.ok(s.finished && !s.crashed);
  assert.equal(s.integrity.ok, true);
  assert.equal(s.integrity.checkedSteps, sim.stepCount);
  assert.equal(s.resultStatus.status, 'ok', JSON.stringify(s.resultStatus.reasons));
  assert.ok(s.solver.busMaxResidualRel < RESULT_LIMITS.busResidualRel);
  // physics-step extrema cover every step: ≥ what the 50 Hz log saw, and the load factor is a 1-g-ish hover flight
  const ps = s.extrema.physicsStep;
  assert.equal(ps.steps, sim.stepCount);
  const logRate = Math.max(...sim.log.map((f) => Math.hypot(...f.omega)));
  assert.ok(ps.maxBodyRateDegS >= logRate * (1 - 1e-9), `${ps.maxBodyRateDegS} vs log ${logRate}`);
  sim.log[0].rotors.forEach((_, i) => assert.ok(ps.maxRotorRpm[i] >= Math.max(...sim.log.map((f) => f.rotors[i].rpm)) * (1 - 1e-9)));
  assert.ok(ps.maxNzAir > 1 && ps.minNzAir < 1 && ps.maxNzAir < 2 && ps.minNzAir > 0, `${ps.minNzAir}..${ps.maxNzAir}`);
  assert.ok(ps.maxLoadGAir >= ps.maxNzAir && ps.maxLoadGAll >= ps.maxLoadGAir);
  assert.ok(s.extrema.peakCellCurrentA > 0 && s.extrema.peakCellCurrentA <= s.limitExposure.battery.enforcedCellA + 1e-6);
  assert.equal(s.provenance.dt, SIM_DEFAULTS.dt);
  const ev = evaluateRun(s, { mission: 'hover-gust' });
  assert.ok(ev.pass && ev.missionPass && ev.status === 'pass', JSON.stringify(ev.failures));
  assert.ok(['integrity', 'bus-solver', 'rotor-vrs', 'batt-overcurrent', 'batt-voltage-floor', 'batt-cutoff', 'batt-temperature', 'batt-brownout'].every((n) => ev.checks.some((c) => c.name === n)));
});

test('F02 gating: every electrical / thermal / actuator limit is a separate operational-limit reason; gates "mission" gives the old verdict', () => {
  const { s } = nominal();
  const B = s.limitExposure.battery;
  const variants = {
    'batt-overcurrent': { overCurrentEpisodeMaxS: LIMITS.battOverCurrentS + 0.5 },
    'batt-voltage-floor': { voltageFloorS: 0.004 },
    'batt-cutoff': { cutoffEpisodeMaxS: LIMITS.battCutoffS + 0.2 },
    'batt-temperature': { packTempMaxC: LIMITS.packTempMaxC + 1 },
    'batt-brownout': { brownouts: 1 },
  };
  for (const [name, patch] of Object.entries(variants)) {
    const bad = { ...s, limitExposure: { ...s.limitExposure, battery: { ...B, ...patch } } };
    const ev = evaluateRun(bad, { mission: 'hover-gust' });
    assert.equal(ev.pass, false, name);
    assert.equal(ev.status, 'operational-limit-violation', name);
    assert.equal(ev.missionPass, true, name);
    assert.deepEqual(ev.reasons.map((r) => r.name), [name]);
    assert.equal(ev.reasons[0].category, 'operational-limit');
    const legacy = evaluateRun(bad, { mission: 'hover-gust' }, { gates: 'mission' });
    assert.ok(legacy.pass && legacy.status === 'pass' && !legacy.checks.some((c) => c.category !== 'mission'), `${name} legacy`);
  }
  // at the limit is still ok (thresholds are "longer than" / "above")
  const atLimit = { ...s, limitExposure: { ...s.limitExposure, battery: { ...B, overCurrentEpisodeMaxS: LIMITS.battOverCurrentS, cutoffEpisodeMaxS: LIMITS.battCutoffS, packTempMaxC: LIMITS.packTempMaxC } } };
  assert.ok(evaluateRun(atLimit, { mission: 'hover-gust' }).pass);
  // a loaded cell below the absolute floor without limiter time, a cold pack, a NaN exposure value
  assert.equal(evaluateRun({ ...s, limitExposure: { ...s.limitExposure, battery: { ...B, minLoadedCellV: B.minCellV - 0.01 } } }, { mission: 'hover-gust' }).reasons[0].name, 'batt-voltage-floor');
  assert.equal(evaluateRun({ ...s, limitExposure: { ...s.limitExposure, battery: { ...B, packTempMinC: LIMITS.packTempMinC - 1 } } }, { mission: 'hover-gust' }).reasons[0].name, 'batt-temperature');
  assert.equal(evaluateRun({ ...s, limitExposure: { ...s.limitExposure, battery: { ...B, overCurrentEpisodeMaxS: NaN } } }, { mission: 'hover-gust' }).reasons[0].name, 'batt-overcurrent');
  // servo overload, model domain, solver: own categories and statuses
  const sv = evaluateRun({ ...s, limitExposure: { ...s.limitExposure, servo: { n: 2, overloadMaxS: 0.5 } } }, { mission: 'hover-gust' });
  assert.deepEqual([sv.status, sv.reasons[0].name], ['operational-limit-violation', 'servo-overload']);
  for (const [flag, name] of [['offTable', 'rotor-off-table'], ['negThrust', 'rotor-neg-thrust'], ['tipMach', 'rotor-tip-mach']]) {
    const d = evaluateRun({ ...s, rotorValidity: { ...s.rotorValidity, weightSeconds: { ...s.rotorValidity.weightSeconds, [flag]: 1.5 } } }, { mission: 'hover-gust' });
    assert.deepEqual([d.status, d.reasons.map((r) => r.name), d.missionPass], ['invalid-model-domain', [name], true]);
  }
  // VRS (D-G1b): gated on the TIME-AVERAGED exposure (rotorValidity.vrsAveraged.weightSeconds); the instantaneous weightSeconds.vrs
  // is a diagnostic, and only a summary without vrsAveraged (older schema) falls back to it
  const rv = s.rotorValidity;
  assert.ok(rv.vrsAveraged && Number.isFinite(rv.vrsAveraged.weightSeconds));
  const vAvg = evaluateRun({ ...s, rotorValidity: { ...rv, vrsAveraged: { ...rv.vrsAveraged, weightSeconds: 1.5 } } }, { mission: 'hover-gust' });
  assert.deepEqual([vAvg.status, vAvg.reasons.map((r) => r.name), vAvg.missionPass, vAvg.reasons[0].value], ['invalid-model-domain', ['rotor-vrs'], true, 1.5]);
  const vInst = evaluateRun({ ...s, rotorValidity: { ...rv, weightSeconds: { ...rv.weightSeconds, vrs: 1.5 } } }, { mission: 'hover-gust' });
  assert.equal(vInst.status, 'pass', 'instantaneous VRS exposure alone is not gated');
  const { vrsAveraged: _drop, ...rvOld } = rv;
  const vOld = evaluateRun({ ...s, rotorValidity: { ...rvOld, weightSeconds: { ...rv.weightSeconds, vrs: 1.5 } } }, { mission: 'hover-gust' });
  assert.deepEqual([vOld.status, vOld.reasons.map((r) => r.name)], ['invalid-model-domain', ['rotor-vrs']]);
  // stopped rotors on the stopped-blade model (offTableStoppedBladeWs, part of weightSeconds.offTable) are reported, not gated
  const offWs = (ws, stopped) => evaluateRun({ ...s, rotorValidity: { ...s.rotorValidity, weightSeconds: { ...s.rotorValidity.weightSeconds, offTable: ws }, offTableStoppedBladeWs: stopped } }, { mission: 'hover-gust' });
  assert.equal(offWs(1.5, 1.2).status, 'pass');
  const offD = offWs(1.5, 0.3);
  assert.deepEqual([offD.status, offD.reasons[0].name, offD.reasons[0].value], ['invalid-model-domain', 'rotor-off-table', 1.2]);
  assert.equal(offWs(NaN, 0).status, 'invalid-model-domain', 'a non-finite exposure still fails');
  const so = evaluateRun({ ...s, battery: { ...s.battery, maxPowerBalanceResidualRel: 1e-3 } }, { mission: 'hover-gust' });
  assert.deepEqual([so.status, so.reasons[0].name], ['solver-nonconvergence', 'bus-solver']);
  // mission criteria still come first among the credible results, with every reason listed
  const both = evaluateRun({ ...s, crashed: true, crashReason: 'test', limitExposure: { ...s.limitExposure, battery: { ...B, brownouts: 2 } } }, { mission: 'hover-gust' });
  assert.equal(both.status, 'mission-fail');
  assert.deepEqual(both.failures.map((f) => [f.name, f.category]), [['finished', 'mission'], ['batt-brownout', 'operational-limit']]);
  // the simulator-level status uses the same checks (mission part = crash / not finished only)
  assert.equal(resultStatus(resultChecks({ ...s, limitExposure: { ...s.limitExposure, battery: { ...B, brownouts: 1 } } })).status, 'operational-limit-violation');
  assert.throws(() => evaluateRun(s, {}, { gates: 'none' }), /gates/);
});

test('F10 / F22: rotor-validity exposure is reconstructed exactly from the plant rotor inputs; tilt-servo loads reach the summary', () => {
  for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
    const model = buildVehicle(getPreset(id));
    const sim = fly(new Simulator(model, { env: CALM, missionType: 'transition-test', sensors: 'ideal', missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 4, takeoffAlt: 15, hoverTime: 1 } }), 200);
    const s = sim.summary();
    const rv = s.rotorValidity;
    assert.ok(rv.evaluations > 1000, id);
    assert.equal(rv.reconstructed, rv.evaluations * model.rotors.length, `${id}: every rotor of every control-rate evaluation`);
    assert.equal(rv.mismatches, 0, `${id}: reconstructed thrust = plant thrust (max rel ${rv.maxMismatchRel})`);
    assert.equal(rv.verified, true);
    for (const k of ['offTable', 'vrs', 'negThrust', 'solver', 'folded', 'tipMach']) assert.ok(Number.isFinite(rv.weightSeconds[k]) && rv.weightSeconds[k] >= 0, `${id} ${k}`);
    // the phase split holds the GATED exposures: off-table, VRS time-averaged (D-G1b), windmill, tip Mach
    const phaseSum = Object.values(rv.domainWsByPhase).reduce((a, b) => a + b, 0);
    const W = rv.weightSeconds, vA = rv.vrsAveraged.weightSeconds, domSum = W.offTable + vA + W.negThrust + W.tipMach;
    assert.ok(phaseSum <= domSum + 1e-9 && phaseSum >= Math.max(W.offTable, vA, W.negThrust, W.tipMach) - 1e-9, `${id}: phase split ${phaseSum} vs ${domSum}`);
    // (the averaged minimum may lie below the instantaneous minimum of the LOADED rotors: the 20-revolution window also holds the
    // v_h-weighted samples of a lightly loaded rotor, e.g. a tilt rotor with a large axial flow early in the back transition)
    assert.ok(vA >= 0 && rv.vrsAveraged.weightSecondsLongWindow >= 0 && rv.vrsAveraged.minDescentRatioAvg <= 0, `${id}: averaged VRS fields`);
    assert.ok(rv.maxTipMach > 0.1 && rv.maxTipMach < 1);
    if (id === 'tilt-2p2') {
      assert.equal(s.servoLoads.length, 2);
      for (const x of s.servoLoads) {
        assert.ok(x.stallNm > 0 && x.peakHingeNm > 0 && x.peakHingeNm >= x.peakStaticNm - 1e-12, JSON.stringify(x));
        assert.ok(x.peakTorqueFrac > 0 && x.peakTorqueFrac < 1 && x.energyJ > 0 && x.timeSaturatedS >= 0 && x.timeOverloadS >= 0);
      }
      assert.equal(s.limitExposure.servo.n, 2);
      assert.ok(resultChecks(s).some((c) => c.name === 'servo-overload'));
    } else {
      assert.equal(s.servoLoads.length, 0, `${id} has no tilt servo`);
      assert.ok(!resultChecks(s).some((c) => c.name === 'servo-overload'));
    }
  }
});

test('F29 reproducibility: reset() after an interrupted flight reproduces a fresh instance exactly', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  // before the fix (controller and vertical-speed filter kept across reset()): the rerun ended 5.5 cm / 8.6 J away from a
  // fresh instance in this scenario (4 % more energy at f834703, docs/verification/convergence.md)
  const opts = { env: { tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'auto', gusts: [], seed: 3 } }, missionType: 'transition-test', missionOpts: { cruiseTime: 5, takeoffAlt: 15, hoverTime: 1 }, sensors: 'realistic', seed: 1 };
  const key = (sim) => JSON.stringify({ t: sim.state.t, J: sim.state.usedJ, pos: sim.state.pos, q: sim.state.q, w: Array.from(sim.state.rotorW), st: sim.summary().resultStatus.status });
  const fresh = key(fly(new Simulator(model, opts), 200));
  const s = new Simulator(model, opts);
  s.start();
  while (s.state.t < 22) s.step(0.5);   // interrupted in the back transition (UI reset button)
  s.reset();
  assert.equal(key(fly(s, 200)), fresh);
});

test('F29 provenance: code hash of the import closure, stale detection and validate.js --check', () => {
  const files = codeClosure(['scripts/validate.js']);
  for (const f of ['scripts/validate.js', 'src/sim/simulator.js', 'src/physics/model.js', 'src/physics/rotor.js', 'src/vehicle/presets.js']) assert.ok(files.includes(f), f);
  assert.ok(!files.some((f) => f.startsWith('src/ui/') || f.startsWith('tests/')), 'UI and tests are not part of the result code');
  const h1 = codeHash(), h2 = codeHash();
  assert.equal(h1.hash, h2.hash);
  assert.match(h1.hash, /^[0-9a-f]{64}$/);
  assert.deepEqual(Object.keys(h1.files), files);
  const p = provenance({ dt: 0.002, ctrlHz: 250, seeds: [0] });
  for (const k of ['gitCommit', 'gitDirty', 'codeHash', 'node', 'command', 'generated']) assert.ok(k in p, k);
  assert.equal(p.codeHash, h1.hash);
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'sky3-prov-'));
  try {
    const fresh = path.join(dir, 'mission-matrix.json'), seeds = path.join(dir, 'robustness-seeds.json');
    fs.writeFileSync(fresh, JSON.stringify({ provenance: p, results: [] }));
    fs.writeFileSync(seeds, JSON.stringify({ provenance: p, results: [] }));
    assert.deepEqual([checkStale(fresh).ok, checkStale(fresh).stale], [true, false]);
    const run = () => spawnSync(process.execPath, [path.join(ROOT, 'scripts/validate.js'), '--check', '--out', dir], { encoding: 'utf8' });
    assert.equal(run().status, 0, run().stdout);
    // a result generated by other code: stale, with the changed file named
    const f0 = files.find((f) => f.endsWith('rotor.js'));
    fs.writeFileSync(seeds, JSON.stringify({ provenance: { ...p, codeHash: 'x'.repeat(64), codeFiles: { ...p.codeFiles, [f0]: '0'.repeat(16) } }, results: [] }));
    const st = checkStale(seeds);
    assert.deepEqual([st.ok, st.stale, st.changed], [false, true, [f0]]);
    const r = run();
    assert.equal(r.status, 3);
    assert.match(r.stdout, /STALE.*robustness-seeds\.json/);
    // no provenance at all (results generated before it existed): unknown → not fresh
    fs.writeFileSync(seeds, JSON.stringify({ generated: '2026-01-01', results: [] }));
    assert.deepEqual([checkStale(seeds).ok, checkStale(seeds).stale], [false, null]);
    assert.equal(run().status, 3);
  } finally { fs.rmSync(dir, { recursive: true, force: true }); }
});
