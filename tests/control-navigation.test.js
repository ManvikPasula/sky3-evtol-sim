// Navigation-estimate error model (src/sim/simulator.js SensorModel, 'realistic' profile): EKF2-class Gauss–Markov errors
// on attitude, heading, position, height and velocity, pitot scale error; the 'ideal' profile stays truth-fed.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { SensorModel, Simulator, resolveSensorConfig, SENSOR_PROFILES } from '../src/sim/simulator.js';
import { qToEuler, DEG } from '../src/core/math.js';

const model = buildVehicle(getPreset('tilt-2p2'));
const truth = () => ({ t: 0, pos: [0, 0, -30], vel: [17, 0, 0], q: [1, 0, 0, 0], omega: [0, 0, 0], rotorW: new Float64Array(model.rotors.length), servo: new Float64Array(model.servos.length) });
const EV = { specificForce: [0, 0, -9.81], airspeed: 17, airVelBody: [17, 0, 0], gear: { touching: false }, Vbatt: 22 };
const ENV = { rho: 1.225, windNED: [0, 0, 0] };

/** RMS of the estimate errors over `seconds` of a level, steady truth (several seeds pooled). */
function errStats(seconds, seeds, cfgOver = {}) {
  const acc = { att: [0, 0, 0], pos: [0, 0, 0], vel: [0, 0, 0], n: 0, pos0: 0, dPosMax: 0 };
  for (const seed of seeds) {
    const sm = new SensorModel(model, resolveSensorConfig({ profile: 'realistic', ...cfgOver }), 250, seed);
    const s = truth();
    let prev = null;
    for (let k = 0; k < 250 * seconds; k++) {
      const p = sm.measure(s, EV, ENV);
      if (k === 1) acc.pos0 = Math.max(acc.pos0, Math.hypot(p.pos[0] - s.pos[0], p.pos[1] - s.pos[1], p.pos[2] - s.pos[2]));
      const e = qToEuler(p.q);
      for (let i = 0; i < 3; i++) { acc.att[i] += e[i] ** 2; acc.pos[i] += (p.pos[i] - s.pos[i]) ** 2; acc.vel[i] += (p.vel[i] - s.vel[i]) ** 2; }
      if (prev) acc.dPosMax = Math.max(acc.dPosMax, Math.hypot(p.pos[0] - prev[0], p.pos[1] - prev[1]) * 250);
      prev = p.pos;
      acc.n++;
    }
  }
  const r = (a) => a.map((x) => Math.sqrt(x / acc.n));
  return { att: r(acc.att), pos: r(acc.pos), vel: r(acc.vel), pos0: acc.pos0, dPosMax: acc.dPosMax };
}

test('nav errors: realistic profile magnitudes match the documented EKF2-class 1σ values', () => {
  const st = errStats(600, [1, 2, 3, 4]);
  const R = SENSOR_PROFILES.realistic;
  assert.equal(R.navAttSigmaDeg, 0.3); assert.equal(R.navYawSigmaDeg, 1.5); assert.equal(R.navPosSigmaH, 0.7);
  assert.equal(R.navPosSigmaV, 0.4); assert.equal(R.navVelSigma, 0.07);
  // long-run RMS within a factor ~1.6 of the 1σ (Gauss–Markov with τ up to 100 s: 4 × 600 s ≈ 24–40 correlation times)
  for (let i = 0; i < 2; i++) assert.ok(st.att[i] / DEG > 0.15 && st.att[i] / DEG < 0.5, `tilt ${st.att[i] / DEG}°`);
  assert.ok(st.att[2] / DEG > 0.8 && st.att[2] / DEG < 2.5, `heading ${st.att[2] / DEG}°`);
  for (let i = 0; i < 2; i++) assert.ok(st.pos[i] > 0.35 && st.pos[i] < 1.1, `pos ${st.pos[i]} m`);
  assert.ok(st.pos[2] > 0.2 && st.pos[2] < 0.65, `height ${st.pos[2]} m`);
  for (let i = 0; i < 3; i++) assert.ok(st.vel[i] > 0.045 && st.vel[i] < 0.1, `vel ${st.vel[i]} m/s`);
  // position / height errors start at zero (home and height origin at arming) and evolve smoothly (rate ≪ 1 m/s)
  assert.ok(st.pos0 < 0.01, `initial position error ${st.pos0} m`);
  assert.ok(st.dPosMax < 0.5, `max position-error rate ${st.dPosMax} m/s`);
});

test('nav errors: seeded and reproducible; ideal profile is truth; IMU noise sequence unchanged by the nav stream', () => {
  const a = new SensorModel(model, resolveSensorConfig('realistic'), 250, 7);
  const b = new SensorModel(model, resolveSensorConfig('realistic'), 250, 7);
  const c = new SensorModel(model, resolveSensorConfig({ profile: 'realistic', navAttSigmaDeg: 0, navYawSigmaDeg: 0, navPosSigmaH: 0, navPosSigmaV: 0, navVelSigma: 0, airspeedScaleSigma: 0 }), 250, 7);
  for (let k = 0; k < 500; k++) {
    const pa = a.measure(truth(), EV, ENV), pb = b.measure(truth(), EV, ENV), pc = c.measure(truth(), EV, ENV);
    assert.deepEqual(pa.q, pb.q); assert.deepEqual(pa.pos, pb.pos); assert.equal(pa.airspeed, pb.airspeed);
    assert.deepEqual(pa.omega, pc.omega, 'gyro noise identical with and without nav errors');
    assert.deepEqual(pc.pos, truth().pos);
  }
  assert.notEqual(new SensorModel(model, resolveSensorConfig('realistic'), 250, 8).nav.scale, a.nav.scale, 'pitot scale differs per seed');
  const i = new SensorModel(model, resolveSensorConfig('ideal'), 250, 7);
  const pi = i.measure(truth(), EV, ENV);
  assert.deepEqual(pi.q, [1, 0, 0, 0]); assert.deepEqual(pi.pos, [0, 0, -30]); assert.deepEqual(pi.vel, [17, 0, 0]);
  assert.equal(pi.airspeed, 17);
});

test('nav errors: the mismatch-bias case applies a constant attitude/heading bias to the estimate', () => {
  const sim = new Simulator(model, { sensors: { profile: 'realistic', navAttSigmaDeg: 0, navYawSigmaDeg: 0 }, plant: { navAttBiasDeg: [1, 1, 2] } });
  assert.deepEqual(sim.sensorCfg.navAttBias.map((x) => x / DEG), [1, 1, 2]);
  const p = sim.sensors.measure(truth(), EV, ENV);
  const e = qToEuler(p.q).map((x) => x / DEG);
  // local-level rotation [e_N, e_E, e_ψ] of a level, north-facing attitude = roll 1°, pitch 1°, yaw 2°
  assert.ok(Math.abs(e[0] - 1) < 0.05 && Math.abs(e[1] - 1) < 0.05 && Math.abs(e[2] - 2) < 0.05, `${e}`);
  // the heading error goes into the wind estimate (audit F24: ŵ from v̂ − V_pitot·û with the zero-sideslip assumption, as
  // EKF2's synthetic-sideslip fusion does; the former filtered TRUE wind showed it as 2° of apparent sideslip instead):
  // ŵ ≈ V sin 2° = 0.59 m/s ACROSS the (true, north) heading, and the nav air velocity has no apparent sideslip. The component
  // along the heading carries the pitot scale error and white noise of the 'realistic' profile (0.3 m/s 1σ; with the fixed
  // per-tick draw order of audit G6 this seed's first pitot sample is ≈ 1σ), so the heading-error signature is checked across
  // the heading only
  assert.ok(Math.abs(Math.atan2(p.airVelBody[1], p.airVelBody[0]) / DEG) < 0.1, `β̂ ${Math.atan2(p.airVelBody[1], p.airVelBody[0]) / DEG}°`);
  assert.ok(Math.abs(Math.abs(p.windNED[1]) - 17 * Math.sin(2 * DEG)) < 0.05, `ŵ_E ${p.windNED[1]}`);
});

test('nav errors: the UI "transition" command takes the heading from the navigation estimate, not the true attitude', () => {
  const sim = new Simulator(model, { sensors: { profile: 'realistic', navAttSigmaDeg: 0, navYawSigmaDeg: 0 }, plant: { navAttBiasDeg: [0, 0, 10] }, missionType: 'manual' });
  sim.command('takeoff', { alt: 8 });
  while (sim.ctrl.mode !== 'hover' && sim.state.t < 40) sim.step(0.1);
  assert.equal(sim.ctrl.mode, 'hover');
  sim.command('transition');
  sim.step(0.01);
  const hTrue = qToEuler(sim.state.q)[2] / DEG, hNav = qToEuler(sim.lastSensors.q)[2] / DEG;
  const req = sim.ctrl.frontPending?.heading ?? sim.ctrl.track?.heading;
  assert.ok(Number.isFinite(req), 'front transition requested');
  assert.ok(Math.abs(req / DEG - hNav) < 1 && Math.abs(req / DEG - hTrue) > 8, `requested ${req / DEG}°, nav ${hNav}°, true ${hTrue}°`);
});
