// D-G1 scoring helpers (scoreRun / domainRobustVerdict / statusCounts) and the D-G1b time-averaged VRS validity gate.
// ≈ 1 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator, scoreRun, domainRobustVerdict, statusCounts, resultChecks, RESULT_LIMITS, VRS_WAKE_REVS, VRS_WAKE_REVS_LONG, VRS_CORE } from '../src/sim/simulator.js';
import * as V from '../scripts/validate.js';

const R = (category, name, status) => ({ category, name, status });
const PASS = { status: 'pass', missionPass: true, reasons: [] };
const LIMIT = { status: 'operational-limit-violation', missionPass: true, reasons: [R('operational-limit', 'batt-cutoff', 'operational-limit-violation')] };
const STRIKE = { status: 'operational-limit-violation', missionPass: true, reasons: [R('operational-limit', 'prop-strike', 'operational-limit-violation')] };
const DOMAIN = { status: 'invalid-model-domain', missionPass: true, reasons: [R('model-domain', 'rotor-vrs', 'invalid-model-domain')] };
const DOMAIN_FAIL = { status: 'invalid-model-domain', missionPass: false, reasons: [R('model-domain', 'rotor-vrs', 'invalid-model-domain'), R('mission', 'touchdown', 'mission-fail')] };
const DOMAIN_LIMIT = { status: 'invalid-model-domain', missionPass: true, reasons: [R('model-domain', 'rotor-vrs', 'invalid-model-domain'), R('operational-limit', 'servo-overload', 'operational-limit-violation')] };
const LOAD = { status: 'mission-fail', missionPass: false, reasons: [R('mission', 'load', 'mission-fail')] };
const NUM = { status: 'numerical-failure', missionPass: false, reasons: [R('numerical', 'integrity', 'numerical-failure')] };

test('D-G1: scoreRun — limit violations and load factor are not a pass, DOMAIN-only scored on the mission criteria', () => {
  assert.equal(scoreRun(PASS).outcome, 'pass');
  for (const v of [LIMIT, STRIKE]) { const s = scoreRun(v); assert.equal(s.outcome, 'fail'); assert.ok(s.limitViolation && s.missionPass && !s.passIgnoringDomain); }
  const d = scoreRun(DOMAIN);
  assert.ok(d.domainOnly && d.passIgnoringDomain && !d.pass);
  assert.equal(d.outcome, 'domain');
  assert.equal(scoreRun(DOMAIN_FAIL).outcome, 'fail', 'domain + mission failure: a fail both ways');
  assert.equal(scoreRun(DOMAIN_LIMIT).outcome, 'fail', 'domain + limit violation: a fail both ways');
  const l = scoreRun(LOAD);
  assert.ok(l.limitViolation && l.outcome === 'fail');
  assert.equal(scoreRun(NUM).outcome, 'invalid');
  // the helpers are re-exported for the campaign / trade study (which import scripts/validate.js)
  assert.equal(V.scoreRun, scoreRun);
  assert.equal(V.domainRobustVerdict, domainRobustVerdict);
});

test('D-G1: a verdict must hold with the DOMAIN-only runs counted both ways, else "not established (model domain)"', () => {
  const atLeast = (k) => (flags) => (flags.filter(Boolean).length >= k ? 'meets' : 'misses');
  const runs = [PASS, PASS, DOMAIN, LIMIT, DOMAIN_FAIL];
  const a = domainRobustVerdict(runs, atLeast(2));
  assert.equal(a.verdict, 'meets');
  assert.ok(a.established);
  const b = domainRobustVerdict(runs, atLeast(3));
  assert.equal(b.verdict, 'not established (model domain)');
  assert.equal(b.optimistic, 'meets');
  assert.equal(b.strict, 'misses');
  assert.equal(b.domainOnly, 1);
  assert.equal(b.limitViolations, 1);
  const c = statusCounts(runs);
  assert.equal(c.n, 5);
  assert.equal(c.pass, 2);
  assert.equal(c['invalid-model-domain'], 2);
  assert.equal(c['operational-limit-violation'], 1);
  assert.equal(c.missionPass, 4);
  assert.equal(c.domainOnly, 1);
});

test('D-G1b: VRS averaged over the 20-revolution wake build-up time — a brief excursion is not VRS, a sustained one is', () => {
  // Stack, Caradonna & Savaş 2005: ring residence / thrust-fluctuation period 20–50 revolutions
  assert.deepEqual([VRS_WAKE_REVS, VRS_WAKE_REVS_LONG], [20, 50]);
  assert.deepEqual([...VRS_CORE], [-1.5, -0.45]);
  const sim = new Simulator(buildVehicle(getPreset('quadplane')), { env: { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } }, sensors: 'ideal', missionType: 'manual' });
  // v_h = 8 m/s, 1 revolution per tick → 20 samples per gate window
  const b = sim._newVrsAvg(1)[0];
  const vh = 8, x = (w) => w.sc / w.sh;
  let w;
  for (let k = 0; k < 40; k++) w = sim._vrsAvgPush(b, -0.1 * vh, 0.5 * vh, vh, 1);
  for (let k = 0; k < 3; k++) w = sim._vrsAvgPush(b, -1.0 * vh, 0.5 * vh, vh, 1);   // 3-tick excursion deep into the band
  assert.ok(w[0].n >= 20 && w[0].n <= 21, `window ${w[0].n} samples`);
  assert.ok(x(w[0]) > -0.25, `averaged descent ratio ${x(w[0])} stays outside the band`);
  for (let k = 0; k < 30; k++) w = sim._vrsAvgPush(b, -1.0 * vh, 0.5 * vh, vh, 1);   // sustained
  assert.ok(Math.abs(x(w[0]) + 1) < 1e-9, 'sustained descent ratio is the average');
  assert.ok(Math.abs(w[0].sp / w[0].sh - 0.5) < 1e-9, 'edgewise ratio');
  assert.ok(w[1].n > w[0].n && w[1].n <= 51, 'long window: 50 revolutions');
  // ratio of window sums: samples of a lightly loaded rotor (tiny v_h, large |x|) do not dominate the average
  const b2 = sim._newVrsAvg(1)[0];
  for (let k = 0; k < 15; k++) w = sim._vrsAvgPush(b2, -0.1 * vh, 0, vh, 1);
  for (let k = 0; k < 5; k++) w = sim._vrsAvgPush(b2, -0.5, 0, 0.01, 1);   // x = −50 at v_h = 1 cm/s
  assert.ok(x(w[0]) > -0.25, `lightly loaded samples weighted by v_h: ${x(w[0])}`);
  // the gate reads the averaged exposure; the instantaneous one is a diagnostic only
  const s = { finished: true, crashed: false, rotorValidity: { weightSeconds: { offTable: 0, vrs: 5, negThrust: 0, solver: 0, tipMach: 0 }, vrsAveraged: { weightSeconds: 0.2 } } };
  assert.equal(resultChecks(s, RESULT_LIMITS).find((c) => c.name === 'rotor-vrs').ok, true);
  s.rotorValidity.vrsAveraged.weightSeconds = 1.5;
  assert.equal(resultChecks(s, RESULT_LIMITS).find((c) => c.name === 'rotor-vrs').ok, false);
  delete s.rotorValidity.vrsAveraged;
  assert.equal(resultChecks(s, RESULT_LIMITS).find((c) => c.name === 'rotor-vrs').ok, false, 'older summaries: instantaneous fallback');
});

test('D-G1b: a flown summary reports averaged and instantaneous VRS exposure, min descent ratios and the core-boundary exposure', () => {
  const sim = new Simulator(buildVehicle(getPreset('quadplane')), { env: { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } }, sensors: 'ideal', missionType: 'hover-gust', missionOpts: { hoverTime: 1, takeoffAlt: 3 }, seed: 1 });
  sim.start();
  while (!sim.finished && !sim.crashed && sim.state.t < 40) sim.step(0.5);
  const va = sim.summary().rotorValidity.vrsAveraged;
  for (const k of ['weightSeconds', 'weightSecondsLongWindow', 'minDescentRatio', 'minDescentRatioAvg', 'coreWeightSeconds', 'coreWeightSecondsInstant', 'instantaneousWeightSeconds']) assert.ok(Number.isFinite(va[k]), k);
  assert.ok(va.minDescentRatio <= 0 && va.minDescentRatioAvg <= 0);
  assert.deepEqual(va.band, [-2, -0.25]);
  assert.deepEqual([va.windowRevolutions, va.longWindowRevolutions], [20, 50]);
});
