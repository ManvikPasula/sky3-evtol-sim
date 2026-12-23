// Closed-loop integration tests: full 6-DOF missions with the realistic sensor model (IMU noise + vibration,
// ESC RPM telemetry, pitot noise, 1-sample transport delay). Total ≈ 20–30 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission, Simulator, SensorModel, resolveSensorConfig, perturbPlantModel } from '../src/sim/simulator.js';
import { qToEuler as qToEulerT } from '../src/core/math.js';
import { buildRotorTable } from '../src/physics/rotor.js';
import { makeTrimContext, trimHover } from '../src/analysis/trim.js';
import { evaluateRun, runCase, LIMITS } from '../scripts/validate.js';
import fs from 'node:fs';

const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };

function transitionTest(id, cruiseTime = 12) {
  const model = buildVehicle(getPreset(id));
  const { summary } = runMission(model, {
    env: CALM, missionType: 'transition-test', sensors: 'realistic',
    missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime }, maxTime: 240,
  });
  const trim = trimHover(makeTrimContext(model, CALM));
  return { model, summary, trim };
}

test('sensor profiles: realistic is the default, ideal is noise-free, overrides apply', () => {
  const r = resolveSensorConfig();
  if (!process.env.SKY3_SENSORS) assert.equal(r.profile, 'realistic');
  const i = resolveSensorConfig('ideal');
  assert.equal(i.gyroNoiseDensity, 0);
  assert.equal(i.delaySteps, 0);
  const o = resolveSensorConfig({ profile: 'realistic', airspeedNoise: 0.5 });
  assert.equal(o.airspeedNoise, 0.5);
  assert.ok(o.gyroNoiseDensity > 0 && o.delaySteps === 1);
});

for (const id of ['tilt-2p2', 'quadplane']) {
  test(`${id}: full transition-test with realistic sensing — touchdown ≤ 1.5 m/s, hover power within 10 % of trim`, () => {
    const { summary: s, trim } = transitionTest(id);
    assert.equal(s.sensors, 'realistic');
    assert.ok(!s.crashed, `crashed: ${s.crashReason}`);
    assert.ok(s.finished, 'mission did not finish');
    assert.ok(s.front && s.back, 'both transitions flown');
    assert.ok(!s.events.some((e) => /abort/.test(e.type)), 'no transition abort');
    assert.ok(s.touchdownVz != null && s.touchdownVz <= 1.5, `touchdown ${s.touchdownVz} m/s`);
    // every landing contact: total speed ≤ 1.5 m/s (no sliding touchdown) and upright (≤ 15° thrust-axis tilt)
    assert.ok(s.touchdownWorst && s.touchdownWorst.speed <= 1.5, `touchdown speed ${s.touchdownWorst?.speed} m/s`);
    assert.ok(s.touchdownWorst.tiltDeg <= 15, `touchdown tilt ${s.touchdownWorst.tiltDeg}°`);
    assert.ok(s.back.altLoss < 3, `back-transition altitude loss ${s.back.altLoss} m`);
    assert.ok(s.front.altLoss < 3, `front-transition altitude loss ${s.front.altLoss} m`);
    assert.ok(trim.feasible, 'hover trim feasible');
    const err = Math.abs(s.hoverSteadyPowerW - trim.Pbus) / trim.Pbus;
    assert.ok(err < 0.10, `steady hover ${s.hoverSteadyPowerW.toFixed(0)} W vs trim ${trim.Pbus.toFixed(0)} W (${(100 * err).toFixed(1)} %)`);
    // no sustained limit cycle in steady hover / cruise
    for (const st of [s.hoverSteady, s.cruiseSteady]) {
      assert.ok(st, 'steady window present');
      assert.ok(st.powerStdFrac < 0.05, `σ(P)/P̄ = ${(100 * st.powerStdFrac).toFixed(1)} %`);
      assert.ok(st.rpmRipple < 0.03, `RPM ripple ${(100 * st.rpmRipple).toFixed(2)} %`);
      assert.ok(st.servoRippleDeg < 1, `servo ripple ${st.servoRippleDeg.toFixed(2)}°`);
    }
    assert.ok(s.cruiseSteadyPowerW > 0 && s.cruiseSteadyPowerW < 0.5 * s.hoverSteadyPowerW, 'cruise ≪ hover power');
    // the matrix pass/fail evaluation as a reusable function (scripts/validate.js evaluateRun): same verdict
    const ev = evaluateRun(s, { mission: 'transition-test', steady: true });
    assert.ok(ev.pass, `evaluateRun failures: ${JSON.stringify(ev.failures)}`);
    assert.deepEqual(ev.failures, []);
    assert.ok(ev.checks.some((c) => c.name === 'back-stall') && ev.checks.some((c) => c.name === 'cruise-rpm-ripple'));
    // a crash, a hard landing and a balloon are reported as failures
    const bad = evaluateRun({ ...s, crashed: true, crashReason: 'test', front: { ...s.front, altGain: LIMITS.frontAltGain + 1 }, touchdownWorst: { ...s.touchdownWorst, vz: 2 } }, 'calm');
    assert.equal(bad.pass, false);
    assert.deepEqual(bad.failures.map((f) => f.name).sort(), ['finished', 'front-balloon', 'touchdown']);
    // another mission type: only the generic checks unless transitionChecks is asked for (then the worst front/back phase)
    const gen = evaluateRun({ ...s, missionType: 'delivery' });
    assert.ok(gen.pass && !gen.checks.some((c) => c.name === 'front-alt-loss'));
    const tc = evaluateRun({ ...s, missionType: 'delivery', phases: [...s.phases, { ...s.phases.find((p) => p.name === 'back'), altLoss: 3.5 }] }, { transitionChecks: true });
    assert.deepEqual(tc.failures.map((f) => f.name), ['back-alt-loss']);
  });
}

test("validate.js seed-0 spot check: tilt-2p2 'gust' (Dryden 'auto' + discrete gust) reproduces docs/validation/mission-matrix.json exactly", () => {
  // The committed matrix is the seed-0 reference output of scripts/validate.js. If a change to the physics / control is
  // intended, regenerate it (node scripts/validate.js) and this check follows.
  const ref = JSON.parse(fs.readFileSync(new URL('../docs/validation/mission-matrix.json', import.meta.url), 'utf8')).results.find((r) => r.preset === 'tilt-2p2' && r.case === 'gust');
  assert.ok(ref, 'reference record present');
  if (ref.sensors !== 'realistic' || process.env.SKY3_SENSORS) return; // reference is the realistic profile
  const rec = JSON.parse(JSON.stringify(runCase('tilt-2p2', 'gust')));
  delete rec.wallS; const want = { ...ref }; delete want.wallS;
  assert.deepEqual(rec, want);
});

test('tailsitter-quad: nose-up hover → pitch-over front transition to wing-borne flight, altitude change < 3 m', () => {
  const model = buildVehicle(getPreset('tailsitter-quad'));
  const sim = new Simulator(model, {
    env: CALM, missionType: 'transition-test', sensors: 'realistic',
    missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 6 },
  });
  sim.start();
  let fw = null, altMin = Infinity, altMax = -Infinity, alt0 = null, pitchMin = Infinity;
  while (!sim.crashed && sim.state.t < 60) {
    sim.step(0.1);
    const st = sim.ctrl.status;
    const alt = -sim.state.pos[2];
    if (st.mode === 'front' || (st.mode === 'fw' && fw && sim.state.t < fw.t + 3)) {
      if (alt0 == null) alt0 = alt;
      altMin = Math.min(altMin, alt); altMax = Math.max(altMax, alt);
    }
    if (st.mode === 'hover' && !fw) {
      // nose-up hover: body x within 10° of vertical
      const q = sim.state.q;
      const xz = 2 * (q[1] * q[3] - q[0] * q[2]); // NED z-component of body x
      assert.ok(-xz > Math.cos(10 * Math.PI / 180), 'hover attitude is nose-up');
    }
    if (st.mode === 'fw' && !fw) fw = { t: sim.state.t, V: sim.lastEval.airspeed };
    if (fw) {
      const q = sim.state.q;
      const xz = 2 * (q[1] * q[3] - q[0] * q[2]);
      pitchMin = Math.min(pitchMin, Math.asin(Math.max(-1, Math.min(1, -xz))) * 180 / Math.PI);
    }
    if (fw && sim.state.t > fw.t + 3) break;
  }
  assert.ok(!sim.crashed, `crashed: ${sim.crashReason}`);
  assert.ok(fw, 'reached fixed-wing mode');
  assert.ok(fw.V >= model.transition.vTrans - 0.5, `handover airspeed ${fw.V.toFixed(1)} m/s`);
  assert.ok(alt0 - altMin < 3 && altMax - alt0 < 3, `altitude band ${(altMin - alt0).toFixed(2)} … +${(altMax - alt0).toFixed(2)} m`);
  assert.ok(pitchMin < 30, 'level wing-borne attitude after the pitch-over');
  // (the simulator drains ctrl.events into sim.events every control tick, so check the simulator's list)
  assert.ok(!sim.events.some((e) => /abort/.test(e.type)), 'no abort');
});

test('sensor model (realistic): pitot reads 0 in reverse flow; the wind estimate comes from measured signals only (none in hover)', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const cfg = resolveSensorConfig({ profile: 'realistic', airspeedNoise: 0, gyroNoiseDensity: 0, accelNoiseDensity: 0, vibration: 0, delaySteps: 0 });
  const sm = new SensorModel(model, cfg, 250, 1);
  const s = { t: 0, pos: [0, 0, -30], vel: [0, 0, 0], q: [1, 0, 0, 0], omega: [0, 0, 0], rotorW: new Float64Array(model.rotors.length), servo: new Float64Array(model.servos.length) };
  // hovering tail-into an 8 m/s wind (air moving along +x body = reverse flow over the airframe)
  const ev = { specificForce: [0, 0, -9.81], airspeed: 8, airVelBody: [-8, 0, 0], gear: { touching: false }, Vbatt: 22 };
  const env = { rho: 1.225, windNED: [8, 0, 0] };
  const p0 = sm.measure(s, ev, env);
  assert.equal(p0.airspeed, 0, 'pitot cannot read reverse flow');
  // the wind estimate starts unknown; in hover nothing on the aircraft observes the wind (pitot 0, no airspeed fusion;
  // audit F24, SensorModel._windStep), so it stays 0 / invalid and the nav air velocity v̂ − ŵ is the ground velocity
  assert.ok(Math.abs(p0.windNED[0]) < 0.1, `first wind estimate ${p0.windNED[0]}`);
  let p = p0;
  for (let k = 0; k < 250 * 3 * cfg.windEstTau; k++) p = sm.measure(s, ev, env);
  assert.ok(p.windNED[0] === 0 && p.windValid === false, `wind estimate after 3τ: ${p.windNED[0]}`);
  assert.ok(Math.abs(p.airVelBody[0]) < 0.5, `nav air velocity = v̂ − ŵ = v̂ (nav velocity error only): ${p.airVelBody[0]}`);
  // the former filtered-TRUE-wind estimate (privileged; kept only as an A/B switch) converged to the true wind
  const sl = new SensorModel(model, resolveSensorConfig({ ...cfg, windEstimator: 'truth-lag' }), 250, 1);
  for (let k = 0; k < 250 * 3 * cfg.windEstTau; k++) p = sl.measure(s, ev, env);
  assert.ok(Math.abs(p.windNED[0] - 8) < 0.5 && Math.abs(p.airVelBody[0] + 8) < 0.5, `legacy truth-lag ŵ ${p.windNED[0]}`);
  // ideal profile: truth
  const si = new SensorModel(model, resolveSensorConfig('ideal'), 250, 1);
  const pi = si.measure(s, ev, env);
  assert.equal(pi.airspeed, 8);
  assert.deepEqual(pi.windNED, [8, 0, 0]);
});

test('crash criteria: any ground contact once airborne outside the landing is a crash; landing contacts are recorded', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal' });
  sim.state = { ...sim.state, pos: [0, 0, -0.1], vel: [0, 0, 0.8] };
  sim._airborne = true;
  sim._wasTouching = false;
  sim.ctrl.mode = 'hover';
  sim._checkCrash({ gear: { touching: true } });
  assert.ok(sim.crashed && /unplanned ground contact/.test(sim.crashReason), sim.crashReason);
  const sim2 = new Simulator(model, { env: CALM, sensors: 'ideal' });
  sim2.state = { ...sim2.state, pos: [0, 0, -0.1], vel: [1.2, 0, 0.6] };
  sim2._airborne = true;
  sim2._wasTouching = false;
  sim2.ctrl.mode = 'land';
  sim2._checkCrash({ gear: { touching: true } });
  assert.ok(!sim2.crashed);
  assert.ok(Math.abs(sim2.touchdown.vh - 1.2) < 1e-9 && Math.abs(sim2.touchdown.speed - Math.hypot(1.2, 0.6)) < 1e-9);
  assert.ok(sim2.touchdownWorst.n === 1 && sim2.touchdown.tiltDeg < 1);
});

test('model mismatch: perturbPlantModel scales mass/CG/inertia/thrust of the PLANT only; sensor biases are applied', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const m0 = model.mass, I0 = model.inertia[1][1];
  const { plant, info } = perturbPlantModel(model, { massFrac: 0.15, cgShiftX: 0.03, inertiaFrac: 0.2, thrustFrac: -0.08 });
  assert.equal(model.mass, m0, 'nominal model untouched');
  assert.ok(Math.abs(plant.mass / m0 - 1.15) < 0.01, `mass ×${(plant.mass / m0).toFixed(3)}`);
  assert.ok(Math.abs(info.cgShiftX - 0.03) < 0.003, `CG shift ${info.cgShiftX}`);
  assert.ok(plant.inertia[1][1] > 1.15 * I0, 'inertia scaled up');
  const r0 = model.rotors[0], r1 = plant.rotors[0];
  const t0 = r0.table ?? buildRotorTable(r0);
  assert.ok(Math.abs(r1.table.CT0 / t0.CT0 - 0.92) < 1e-9, 'thrust coefficient −8 %');
  // the simulator flies the perturbed plant with the nominal controller model and biased IMU
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal', plant: { gyroBiasDeg: 0.5, accelBias: 0.1 } });
  assert.equal(sim.ctrl.model, model);
  const sn = sim.sensors.measure(sim.state, sim.physics.evaluate(sim.state, sim.cmd, sim.envNow), sim.envNow);
  assert.ok(Math.abs(sn.omega[0] - 0.5 * Math.PI / 180) < 1e-9, 'gyro bias');
});

test('manual mode: the stick climb ends in hover once the throttle is released (no takeoff altitude target)', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal', missionType: 'manual' });
  sim.start();
  const c = sim.ctrl;
  c.manualMode = true;
  c.command('takeoff', { alt: 30 });
  c.manual = { throttle: 1, pitch: 0, roll: 0, yaw: 0 };
  while (sim.state.t < 6) sim.stepOnce();
  assert.equal(c.mode, 'takeoff');
  c.manual = { throttle: 0, pitch: 0, roll: 0, yaw: 0 };
  while (sim.state.t < 12 && c.mode === 'takeoff') sim.stepOnce();
  assert.equal(c.mode, 'hover', `mode ${c.mode} at ${sim.state.t.toFixed(1)} s`);
  assert.ok(-sim.state.pos[2] > 1 && -sim.state.pos[2] < 29, `hover at ${(-sim.state.pos[2]).toFixed(1)} m, not the auto takeoff altitude`);
});

test('front-transition stability gate: the request waits for a settled hover, then starts; the mission item is not skipped', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const { summary: s } = runMission(model, { env: CALM, missionType: 'transition-test', sensors: 'realistic', missionOpts: { cruiseSpeed: 17, cruiseTime: 4 }, maxTime: 200 });
  const req = s.events.find((e) => e.type === 'front-transition-requested');
  const pass = s.events.find((e) => e.type === 'front-gate-pass');
  assert.ok(req && pass && pass.t >= req.t && pass.wait < 10, 'gate passed without timeout');
  assert.ok(!s.events.some((e) => e.type === 'front-gate-timeout'));
  assert.ok(s.finished && !s.crashed && s.front && s.back);
});

test('tilt-wing hover: a steady head wind is carried by the wing tilt, not by a fuselage lean', () => {
  const model = buildVehicle(getPreset('tiltwing-tandem'));
  const env = { tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
  const sim = new Simulator(model, { env, sensors: 'ideal', missionType: 'hover-gust', missionOpts: { hoverTime: 30 } });
  sim.start();
  while (sim.state.t < 30 && !sim.crashed) sim.stepOnce();
  const c = sim.ctrl, e = qToEulerT(sim.state.q);
  assert.equal(c.mode, 'hover');
  assert.ok(c.twDelta > 10 * Math.PI / 180, `wing tilt offset ${(c.twDelta * 180 / Math.PI).toFixed(1)}°`);
  assert.ok(Math.abs(e[1]) < 8 * Math.PI / 180, `fuselage pitch ${(e[1] * 180 / Math.PI).toFixed(1)}°`);
  assert.ok(Math.hypot(sim.state.vel[0], sim.state.vel[1]) < 1, 'holding position');
});

test('synthetic AoA from lift stays on the attached branch (no post-stall bracketing)', () => {
  const sim = new Simulator(buildVehicle(getPreset('tiltwing-tandem')), { env: CALM, sensors: 'ideal', missionType: 'transition-test' });
  const c = sim.ctrl, V = 17, s = { rho: 1.127 };
  const q = 0.5 * s.rho * V * V;
  c.FextB = [0, 0, 0];
  const probe = (CL) => { c.FextB[2] = -CL * q * c.model.ref.S; return c._alphaFromLift(s, V); };
  probe(0.3); // builds the polar and the α(C_L,max) cache
  const pol = c._polarAll, aMax = c._polarAlphaMax;
  const clMax = pol.coeffs(aMax).CL;
  const clPost = pol.coeffs(c._wingAlpha().alphaLim + 6 * Math.PI / 180).CL;
  assert.ok(clPost < clMax, 'polar falls off past C_L,max');
  // a C_L between the post-stall value at α_lim + 6° and C_L,max lies on the attached branch, below α(C_L,max)
  const cl = 0.5 * (clPost + clMax);
  const a = probe(cl);
  assert.ok(a < aMax, `α(C_L ${cl.toFixed(2)}) = ${(a * 180 / Math.PI).toFixed(1)}° < α(C_L,max) ${(aMax * 180 / Math.PI).toFixed(1)}°`);
  assert.ok(Math.abs(pol.coeffs(a).CL - cl) < 1e-3, 'inverse is consistent');
  assert.equal(probe(clMax * 1.2), aMax, 'beyond C_L,max saturates at α(C_L,max)');
});

test('hover thrust direction includes the vertical aerodynamic force (tilt-wing, 9 m/s head wind, 8 m upwind step)', () => {
  // the tilted wing carries ≈ 40 % of the weight here; with a horizontal-only F_ext compensation the thrust stayed
  // too upright and the aircraft drifted > 50 m downwind instead of moving upwind
  const model = buildVehicle(getPreset('tiltwing-tandem'));
  const env = { tempC: 15, wind: { meanSpeed: 9, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
  const sim = new Simulator(model, { env, sensors: 'ideal', missionType: 'hover-gust', missionOpts: { hoverTime: 60 } });
  sim.start();
  while (sim.state.t < 25 && !sim.crashed) sim.stepOnce();
  const c = sim.ctrl;
  assert.equal(c.mode, 'hover');
  c.posSp = [c.posSp[0] + 8, c.posSp[1], c.posSp[2]];
  let tReach = null;
  while (sim.state.t < 45 && !sim.crashed) {
    sim.stepOnce();
    const d = Math.hypot(sim.state.pos[0] - c.posSp[0], sim.state.pos[1] - c.posSp[1]);
    if (tReach == null && d < 1.5) tReach = sim.state.t - 25;
  }
  const dEnd = Math.hypot(sim.state.pos[0] - c.posSp[0], sim.state.pos[1] - c.posSp[1]);
  assert.ok(tReach != null && tReach < 10, `reached within 1.5 m after ${tReach} s`);
  assert.ok(dEnd < 0.5, `position error after 20 s ${dEnd.toFixed(2)} m`);
});

test('phase summary survives a long cruise (speed-margin history ≫ 1e5 samples, e.g. a 45-min endurance mission)', () => {
  const sim = new Simulator(buildVehicle(getPreset('quadplane')), { env: CALM, sensors: 'ideal', missionType: 'transition-test' });
  sim.start();
  for (let i = 0; i < 20; i++) sim.stepOnce();
  // 45 min at the 250 Hz control rate = 675 000 samples (Math.min(...arr) overflowed the call stack beyond ~1.3e5)
  const n = 675000;
  const h = new Array(n);
  for (let i = 0; i < n; i++) h[i] = 17 + Math.sin(i * 1e-3);
  h[n - 10] = 15.5;
  sim.curPhase.vfHist = h;
  const s = sim.summary();
  const last = s.phases[s.phases.length - 1];
  assert.equal(last.vMinSteady, 15.5);
});

test('telemetry frame exposes the battery thermal state and current rating', () => {
  const sim = new Simulator(buildVehicle(getPreset('tilt-2p2')), { env: { ...CALM, tempC: -10 }, sensors: 'ideal', missionType: 'transition-test' });
  sim.start();
  while (sim.state.t < 8) sim.stepOnce();
  const f = sim.snapshot();
  assert.ok(Number.isFinite(f.battTempC) && f.battTempC > -10 && f.battTempC < 0, `pack ${f.battTempC} °C (self-heating from −10 °C)`);
  assert.ok(Number.isFinite(f.battIcell) && f.battIcell > 0);
  assert.ok(f.battCurrentRatio > 0 && f.battCurrentRatio < 1 && f.battOverCurrent === false);
});

test('synthetic AoA (complementary): the nav-vs-lift offset is learned; a lift-sensed gust step passes through', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const sim = new Simulator(model, { env: CALM, sensors: 'ideal', missionType: 'transition-test' });
  const c = sim.ctrl;
  const V = 17, rho = 1.225, q = 0.5 * rho * V * V, S = c.model.ref.S, D = Math.PI / 180;
  const s = { rho, airVelBody: [V * Math.cos(3 * D), 0, V * Math.sin(3 * D)], servo: new Float64Array(model.servos.length) };
  const k = { V };
  c.FextB = [0, 0, 0];
  // probe the polar once so that a lift giving α_CL = 1° can be set (a 2° airframe-vs-polar offset below nav 3°)
  c._alphaFromLift({ rho }, V);
  const clAt = (a) => c._polarAll.coeffs(a).CL;
  const setAlphaCL = (a) => { c.FextB[2] = -clAt(a) * q * S; };
  setAlphaCL(1 * D);
  let r;
  for (let i = 0; i < 2500; i++) r = c._aoaEst(0.004, s, k);           // 10 s: offset converged
  assert.ok(Math.abs(r.nav - 3 * D) < 1e-9);
  assert.ok(Math.abs(r.est - r.nav) < 0.05 * D, `steady: est ${(r.est / D).toFixed(2)}° = nav`);
  setAlphaCL(5 * D);                                                    // updraft: +4° seen only through the lift
  r = c._aoaEst(0.004, s, k);
  assert.ok(Math.abs(r.est - 7 * D) < 0.1 * D, `gust step: est ${(r.est / D).toFixed(2)}° ≈ 7°`);
  // the old max(nav, α_CL) would have read 5° (offset not removed); the switch restores the nav-only estimate
  c.c.aoaSynth = false;
  assert.equal(c._aoaEst(0.004, s, k).est, c._aoaEst(0.004, s, k).nav);
  c.c.aoaSynth = undefined;
});
