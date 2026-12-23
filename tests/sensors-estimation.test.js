// Audit F24 (privileged truth): the wind estimate and the landing detection the controller uses must come from measured
// signals only. src/sim/simulator.js SensorModel._windStep (EKF2-class airspeed + synthetic-sideslip wind estimate) and
// src/control/controller.js _landDetect (PX4-style three-stage land detector). ≈ 20 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { SensorModel, Simulator, runMission, resolveSensorConfig, SENSOR_PROFILES } from '../src/sim/simulator.js';
import { FlightController } from '../src/control/controller.js';
import { createPhysics } from '../src/physics/model.js';
import { qFromEuler, qRotate, DEG, G0 } from '../src/core/math.js';

const models = {};
const model = (id) => models[id] || (models[id] = buildVehicle(getPreset(id)));
const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
// noise-free realistic profile: the estimator's own behaviour, no pitot noise / scale error, no nav errors, no delay
const QUIET = { profile: 'realistic', airspeedNoise: 0, airspeedScaleSigma: 0, gyroNoiseDensity: 0, accelNoiseDensity: 0, vibration: 0, delaySteps: 0, rpmNoise: 0,
  navAttSigmaDeg: 0, navYawSigmaDeg: 0, navPosSigmaH: 0, navPosSigmaV: 0, navVelSigma: 0 };

/** True state + physics-evaluation stub of a vehicle flying with air velocity `air` (NED) in wind `wind` (NED), attitude q. */
function flight(m, { air, wind, q }) {
  const vel = [air[0] + wind[0], air[1] + wind[1], air[2] + wind[2]];
  const ab = qRotate([q[0], -q[1], -q[2], -q[3]], air);
  const s = { t: 0, pos: [0, 0, -30], vel, q, omega: [0, 0, 0], rotorW: new Float64Array(m.rotors.length), servo: new Float64Array(m.servos.length) };
  const ev = { specificForce: [0, 0, -G0], airspeed: Math.hypot(...air), airVelBody: ab, gear: { touching: false }, Vbatt: 22 };
  return { s, ev, env: { rho: 1.225, windNED: wind } };
}

// ------------------------------------------------------------------------------------------------ wind estimator
test('wind estimate: no air data, no wind knowledge — hovering tail-into an 8 m/s wind the estimate stays 0 / invalid (reproducer: the former model converged to the TRUE wind)', () => {
  const m = model('tilt-2p2');
  const sm = new SensorModel(m, resolveSensorConfig(QUIET), 250, 1);
  const { s, ev, env } = flight(m, { air: [-8, 0, 0], wind: [8, 0, 0], q: [1, 0, 0, 0] }); // hover, wind from behind: reverse flow
  let p;
  for (let k = 0; k < 250 * 20; k++) p = sm.measure(s, ev, env);
  assert.equal(p.airspeed, 0, 'pitot reads 0 in reverse flow');
  assert.deepEqual(p.windNED, [0, 0, 0], 'no observation → no estimate');
  assert.equal(p.windValid, false);
  assert.equal(p.windFusing, false);
  // and the hover nav air velocity is therefore just −v̂ (≈ 0), not the true 8 m/s
  assert.ok(Math.hypot(...p.airVelBody) < 1e-9);
  // the former privileged estimator (kept for A/B only) converges to the truth
  const legacy = new SensorModel(m, resolveSensorConfig({ ...QUIET, windEstimator: 'truth-lag' }), 250, 1);
  for (let k = 0; k < 250 * 20; k++) p = legacy.measure(s, ev, env);
  assert.ok(Math.abs(p.windNED[0] - 8) < 0.2);
  assert.equal(SENSOR_PROFILES.realistic.windEstimator, 'airspeed');
  assert.equal(SENSOR_PROFILES.degraded.windEstimator, 'airspeed');
});

test('wind estimate in wing-borne flight: v̂ − V_pitot·û with the inferred flow angle; exact for zero sideslip and no vertical wind (level, pitched, climbing, banked)', () => {
  const m = model('tilt-2p2');
  const wind = [-5, 3, 0];
  for (const [label, theta, phi, psi, gammaDeg] of [['level N', 4, 0, 0, 0], ['level E pitched 8°', 8, 0, 90, 0], ['climb 6°', 10, 0, 30, 6], ['descent 4°, banked 20°', 2, 20, -120, -4]]) {
    const sm = new SensorModel(m, resolveSensorConfig(QUIET), 250, 1);
    const q = qFromEuler(phi * DEG, theta * DEG, psi * DEG);
    // air velocity in the body x–z plane (β = 0) at flight-path angle γ: horizontal along the heading
    const V = 17, g = gammaDeg * DEG, h = psi * DEG;
    const air = [V * Math.cos(g) * Math.cos(h), V * Math.cos(g) * Math.sin(h), -V * Math.sin(g)];
    // make the body-frame air velocity have zero sideslip: rotate the heading so that air ⟂ body y (bank changes body y)
    const yb = qRotate(q, [0, 1, 0]);
    const ay = air[0] * yb[0] + air[1] * yb[1] + air[2] * yb[2];
    const airB = [air[0] - ay * yb[0], air[1] - ay * yb[1], air[2] - ay * yb[2]];
    const n = Math.hypot(...airB), airN = airB.map((x) => (x * V) / n);
    const { s, ev, env } = flight(m, { air: airN, wind, q });
    const p = sm.measure(s, ev, env);
    assert.ok(p.windFusing && p.windValid, `${label}: fusing`);
    // inferred-α model: exact when the true air velocity has zero sideslip and the wind no vertical component
    assert.ok(Math.abs(p.windNED[0] - wind[0]) < 0.02 && Math.abs(p.windNED[1] - wind[1]) < 0.02 && p.windNED[2] === 0, `${label}: ŵ ${p.windNED.map((x) => x.toFixed(3))}`);
  }
});

test('wind estimate: pitot scale and heading errors go into ŵ (and the nav air velocity shows no apparent sideslip)', () => {
  const m = model('tilt-2p2');
  const V = 17, wind = [0, 0, 0];
  // pitot calibration scale +3 %: ŵ = v − 1.03 V x̂ ⇒ −0.51 m/s along the heading
  const a = new SensorModel(m, resolveSensorConfig(QUIET), 250, 1);
  a.nav.scale = 1.03;
  const f1 = flight(m, { air: [V, 0, 0], wind, q: [1, 0, 0, 0] });
  let p = a.measure(f1.s, f1.ev, f1.env);
  assert.ok(Math.abs(p.windNED[0] + 0.03 * V) < 0.01 && Math.abs(p.windNED[1]) < 1e-9, `scale error → ŵ ${p.windNED}`);
  // heading estimate biased +2°: the β = 0 assumption puts V sin 2° = 0.59 m/s of false crosswind into ŵ, and the nav air
  // velocity R(q̂)ᵀ(v̂ − ŵ) is along the (wrong) nose: no apparent sideslip
  const b = new SensorModel(m, resolveSensorConfig({ ...QUIET, navAttBias: [0, 0, 2 * DEG] }), 250, 1);
  p = b.measure(f1.s, f1.ev, f1.env);
  assert.ok(Math.abs(Math.hypot(p.windNED[0], p.windNED[1]) - 2 * V * Math.sin(DEG)) < 0.02, `heading error → |ŵ| ${Math.hypot(p.windNED[0], p.windNED[1]).toFixed(3)}`);
  assert.ok(Math.abs(Math.atan2(p.airVelBody[1], p.airVelBody[0])) < 1e-6, 'β̂ = 0');
  // REAL sideslip (nose held 15° off the air-relative velocity, e.g. no crab in a crosswind): read as no crosswind
  const c = new SensorModel(m, resolveSensorConfig(QUIET), 250, 1);
  const f2 = flight(m, { air: [V * Math.cos(15 * DEG), V * Math.sin(15 * DEG), 0], wind: [0, -4, 0], q: [1, 0, 0, 0] });
  p = c.measure(f2.s, f2.ev, f2.env);
  assert.ok(p.windFusing);
  assert.ok(Math.abs(p.windNED[1] - (-4 + V * Math.sin(15 * DEG))) < 0.05, `sideslip → ŵ_E ${p.windNED[1].toFixed(2)} (true −4)`);
});

test('wind estimate: fusion gates (airspeed ≥ 0.9 V_s, flow angle ≤ 15°), hold at low airspeed, τ = windEstTau after the start-up average', () => {
  const m = model('tilt-2p2');
  const vs = m.derived.vStall;
  const cfg = resolveSensorConfig(QUIET);
  const sm = new SensorModel(m, cfg, 250, 1);
  // below the threshold: no fusion
  let f = flight(m, { air: [0.85 * vs, 0, 0], wind: [3, 0, 0], q: [1, 0, 0, 0] });
  let p = sm.measure(f.s, f.ev, f.env);
  assert.ok(!p.windFusing && !p.windValid);
  // above: fuses, initialises at the first sample (EKF2 wind reset from airspeed)
  f = flight(m, { air: [17, 0, 0], wind: [3, 0, 0], q: [1, 0, 0, 0] });
  p = sm.measure(f.s, f.ev, f.env);
  assert.ok(p.windFusing && Math.abs(p.windNED[0] - 3) < 1e-9);
  // a tailsitter-like nose-up attitude (flow 60° off the probe): no fusion, estimate held
  const qUp = qFromEuler(0, 60 * DEG, 0);
  f = flight(m, { air: [17, 0, 0], wind: [-6, 0, 0], q: qUp });
  for (let k = 0; k < 500; k++) p = sm.measure(f.s, f.ev, f.env);
  assert.ok(!p.windFusing && p.windValid && Math.abs(p.windNED[0] - 3) < 1e-9, 'held');
  // back to hover (pitot 0): held, still valid
  f = flight(m, { air: [0, 0, 0], wind: [-6, 0, 0], q: [1, 0, 0, 0] });
  for (let k = 0; k < 2500; k++) p = sm.measure(f.s, f.ev, f.env);
  assert.ok(!p.windFusing && p.windValid && Math.abs(p.windNED[0] - 3) < 1e-9);
  // time constant: converge on wind A for 60 s (start-up average long over), then step to B: e^(−1) of the step left after τ
  const sm2 = new SensorModel(m, cfg, 250, 1);
  const A = flight(m, { air: [17, 0, 0], wind: [0, 0, 0], q: [1, 0, 0, 0] }), B = flight(m, { air: [17, 0, 0], wind: [0, 4, 0], q: [1, 0, 0, 0] });
  for (let k = 0; k < 250 * 60; k++) sm2.measure(A.s, A.ev, A.env);
  for (let k = 0; k < 250 * cfg.windEstTau; k++) p = sm2.measure(B.s, B.ev, B.env);
  assert.ok(Math.abs(p.windNED[1] / 4 - (1 - Math.exp(-1))) < 0.02, `after τ: ${(p.windNED[1] / 4).toFixed(3)} of the step`);
  // reset() forgets the estimate
  sm2.reset();
  p = sm2.measure(f.s, f.ev, f.env);
  assert.ok(!p.windValid && p.windNED[1] === 0);
  // the 'ideal' profile is the truth-only baseline (true wind, always valid)
  const pi = new SensorModel(m, resolveSensorConfig('ideal'), 250, 1).measure(B.s, B.ev, B.env);
  assert.ok(pi.windValid && Math.abs(pi.windNED[1] - 4) < 1e-9);
});

test('wind estimate in closed loop (quadplane, 6.5 m/s crosswind at 6 m): unknown in the first hover; in cruise the measured wind plus the pitot scale error', () => {
  const m = model('quadplane');
  const env = { tempC: 15, elevation: 0, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'none', gusts: [] } };
  // realistic sensors without heading/tilt errors, so the remaining estimate error is the pitot calibration scale (2 % 1σ/seed)
  const sim = new Simulator(m, { env, missionType: 'transition-test', missionOpts: { cruiseSpeed: 17, cruiseTime: 45 }, sensors: { profile: 'realistic', navYawSigmaDeg: 0, navAttSigmaDeg: 0 } });
  sim.start();
  let hoverInvalid = 0, hoverN = 0; const fw = [];
  while (!sim.finished && !sim.crashed && sim.state.t < 200) {
    sim.step(0.1);
    const S = sim.lastSensors, md = sim.ctrl.mode;
    if (md === 'hover' && !sim.phases.some((p) => p.name === 'cruise')) { hoverN++; if (!S.windValid) hoverInvalid++; }
    if (md === 'fw' && sim.curPhase && sim.curPhase.name === 'cruise' && sim.state.t - sim.curPhase.t0 > 30) fw.push({ w: S.windNED, wt: [...sim.envNow.windNED], v: [...sim.state.vel], wa: sim.lastEval.airspeed });
  }
  assert.ok(sim.finished && !sim.crashed, sim.crashReason || 'not finished');
  assert.ok(hoverN > 10 && hoverInvalid === hoverN, 'first hover: no wind knowledge');
  assert.ok(fw.length > 50, `${fw.length} cruise samples`);
  const avg = (f) => [0, 1].map((k) => fw.reduce((a, x) => a + f(x)[k], 0) / fw.length);
  const w = avg((x) => x.w), wt = avg((x) => x.wt);
  // wind FROM 90° (east) toward the west; at cruise height (30 m) the 1/7 shear makes it ≈ 8.2 m/s
  assert.ok(Math.abs(wt[1] + 8.2) < 0.3 && Math.abs(wt[0]) < 0.05, `true wind ${wt}`);
  // along the air-relative heading the estimate is off by −(k_s − 1)·V (pitot reads k_s·V); across it is ≈ exact once the
  // real sideslip has decayed (β ≈ 38° when fusion starts in the crosswind front transition — the reset assumes β = 0 like
  // EKF2 resetWindUsingAirspeed — and the cross error then follows β, ≈ 0.1 m/s after ≈ 25 s of cruise)
  const air = avg((x) => [x.v[0] - x.wt[0], x.v[1] - x.wt[1]]), Va = Math.hypot(air[0], air[1]), u = [air[0] / Va, air[1] / Va];
  const e = [w[0] - wt[0], w[1] - wt[1]];
  const eAlong = e[0] * u[0] + e[1] * u[1], eCross = -e[0] * u[1] + e[1] * u[0];
  const ks = sim.sensors.nav.scale;
  assert.ok(Math.abs(eAlong + (ks - 1) * Va) < 0.15, `along-heading error ${eAlong.toFixed(2)} vs −(k_s − 1)V = ${(-(ks - 1) * Va).toFixed(2)}`);
  assert.ok(Math.abs(eCross) < 0.25, `cross error ${eCross.toFixed(2)} m/s`);
});

// ------------------------------------------------------------------------------------------------ land detector
test('land detector: the controller never reads the true gear-contact flag (reproducer: the former controller never declared the landing without it)', () => {
  const m = model('tilt-2p2');
  const o = { env: CALM, missionType: 'hover-gust', missionOpts: { hoverTime: 2, takeoffAlt: 8 }, maxTime: 80 };
  const a = runMission(m, o);
  // the same run with the truth flag removed from every sensor packet
  const sim = new Simulator(m, o);
  const meas = sim.sensors.measure.bind(sim.sensors);
  sim.sensors.measure = (...args) => { const p = meas(...args); p.truthGearTouching = false; return p; };
  sim.start();
  while (!sim.finished && !sim.crashed && sim.state.t < 80) sim.step(0.5);
  const b = sim.summary();
  assert.ok(a.summary.finished && b.finished, 'landing declared from measured signals');
  assert.equal(b.totalWh, a.summary.totalWh);
  assert.equal(b.simTime, a.summary.simTime);
  assert.deepEqual(b.touchdown, a.summary.touchdown);
});

test('land detector: ground contact and landed are declared after the true first contact, within 0.6–2 s, for the three main designs', () => {
  for (const id of ['tilt-2p2', 'quadplane', 'tailsitter-quad']) {
    const { summary: s } = runMission(model(id), { env: CALM, missionType: 'hover-gust', missionOpts: { hoverTime: 2, takeoffAlt: 8 }, maxTime: 80 });
    assert.ok(s.finished && !s.crashed, `${id}: ${s.crashReason}`);
    assert.equal(s.landDetection.length, 1);
    const d = s.landDetection[0];
    assert.ok(d.tContactDetected > d.tTrueContact && d.tLanded > d.tContactDetected, `${id}: ${JSON.stringify(d)}`);
    assert.ok(d.delayS > 0.6 && d.delayS < 2, `${id}: delay ${d.delayS.toFixed(2)} s`);
    // the PX4 stage times: ground contact ≥ 0.35 s of no vertical movement, landed ≥ 0.55 s later
    assert.ok(d.tLanded - d.tContactDetected >= 0.55 - 0.0045, `${id}: ${(d.tLanded - d.tContactDetected).toFixed(3)} s`); // (first maybe-landed tick = the contact tick)
  }
});

test('land detector unit: no landing in the air (descending, or descent blocked with the rotors carrying the weight); stages and resets', () => {
  const m = model('quadplane');
  const c = new FlightController(m, createPhysics(m), { rateHz: 250 });
  const W = m.mass * G0, dt = 0.004;
  const est = (Tsum) => { c.est = { T: Float64Array.from(m.rotors, () => Tsum / m.rotors.length) }; };
  const pkt = (vz, vh = 0, w = 0) => ({ vel: [vh, 0, vz], omega: [w, 0, 0] });
  const run = (sec, p, rate) => { let r; for (let k = 0; k < sec / dt; k++) r = c._landDetect(dt, p, rate); return r; };
  // descending at the final rate: no contact
  est(W);
  let r = run(3, pkt(0.6), 0.6);
  assert.ok(!r.contact && !r.landed);
  // hovering (no descent commanded): no contact even when still
  c.ld = null;
  r = run(3, pkt(0), 0);
  assert.ok(!r.contact);
  // descent commanded but blocked while the rotors carry the weight (ground cushion, updraft): contact stage only, never landed
  c.ld = null;
  r = run(0.3, pkt(0.05), 0.6);
  assert.ok(!r.contact, 'contact needs 0.35 s');
  r = run(0.1, pkt(0.05), 0.6);
  assert.ok(r.contact && !r.landed);
  r = run(5, pkt(0.05), 0.6);
  assert.ok(r.contact && !r.landed, 'thrust ≈ W: not landed');
  // rotors unloaded (INDI on the gear): landed after tMaybe + tLanded = 0.55 s
  est(0.1 * W);
  r = run(0.5, pkt(0.05), 0.6);
  assert.ok(!r.landed);
  r = run(0.08, pkt(0.05), 0.6);
  assert.ok(r.landed);
  // rotation or movement resets
  c.ld = null; est(0.1 * W);
  run(0.4, pkt(0.0), 0.6);
  r = run(1, pkt(0.0, 0, 30 * DEG), 0.6);
  assert.ok(r.contact && !r.landed, 'rotating 30°/s: not landed');
  r = run(0.02, pkt(-0.5), 0.6);
  assert.ok(!r.contact, 'a bounce (vertical movement) resets the contact');
});

test('ground-contact stage (PX4 "flying but ground contact"): upright attitude, thrust command thrMin·W, velocity integrator reset; the rotors unload onto the gear', () => {
  for (const id of ['tailsitter-quad', 'tilt-2p2']) {
    const m = model(id);
    const sim = new Simulator(m, { env: { tempC: 15, elevation: 0, wind: { meanSpeed: 5, meanDirDeg: 0, turbulence: 'none', gusts: [] } }, missionType: 'hover-gust', missionOpts: { hoverTime: 2, takeoffAlt: 8 }, maxTime: 80 });
    sim.start();
    let nContact = 0, tC = null, Tlast = null;
    while (!sim.finished && !sim.crashed && sim.state.t < 80) {
      sim.stepOnce();
      const c = sim.ctrl;
      if (c.mode !== 'land' || !(c.ld && c.ld.contact) || sim.stepCount % sim.opts.ctrlEvery !== 0) continue;
      if (tC == null) tC = sim.state.t;
      nContact++;
      // thrust axis of the attitude setpoint vertical (tailsitter: body x up, others: body z down)
      const ax = qRotate(c.status.qSp, id === 'tailsitter-quad' ? [1, 0, 0] : [0, 0, -1]);
      assert.ok(Math.abs(ax[2] + 1) < 1e-9, `${id}: upright setpoint, axis ${ax.map((x) => x.toFixed(4))}`);
      assert.ok(Math.abs(c.status.accSp[2] - 0.75 * G0) < 1e-9 && c.status.velSp.every((x) => x === 0), `${id}: acc / vel setpoint`);
      assert.deepEqual(Array.from(c.pos.velInt), [0, 0, 0], `${id}: integrator reset`);
      let T = 0; for (let i = 0; i < c.nR; i++) T += Math.max(0, c.est.T[i]);
      Tlast = T / (m.mass * G0);
    }
    const s = sim.summary();
    assert.ok(s.finished && !s.crashed, `${id}: ${s.crashReason}`);
    assert.ok(nContact > 50 && tC > s.landDetection[0].tTrueContact, `${id}: ${nContact} contact-stage ticks`);
    assert.ok(Tlast < 0.475, `${id}: rotor thrust at the end of the contact stage ${Tlast.toFixed(3)} W`);
    assert.ok(s.landDetection[0].delayS < 1.6, `${id}: landed ${s.landDetection[0].delayS.toFixed(2)} s after the true contact`);
  }
  // A/B switch: groundContactCut = false keeps the descent-rate control through the contact stage
  const m2 = buildVehicle(getPreset('tilt-2p2'));
  m2.control.groundContactCut = false;
  const sim2 = new Simulator(m2, { env: CALM, missionType: 'hover-gust', missionOpts: { hoverTime: 2, takeoffAlt: 8 }, maxTime: 80 });
  sim2.start();
  let sawDescent = false;
  while (!sim2.finished && !sim2.crashed && sim2.state.t < 80) {
    sim2.stepOnce();
    if (sim2.ctrl.mode === 'land' && sim2.ctrl.ld && sim2.ctrl.ld.contact && sim2.ctrl.status.velSp && sim2.ctrl.status.velSp[2] > 0.5) sawDescent = true;
  }
  assert.ok(sim2.finished && sawDescent);
});
