import { test } from 'node:test';
import assert from 'node:assert/strict';
import { GeoReference, magneticField, DEFAULT_HOME } from '../src/sensors/geo.js';
import { SensorSuite, resolveSuiteConfig } from '../src/sensors/suite.js';
import { isaPressure, pressureAltitude } from '../src/sensors/baro.js';
import { rayTerrain } from '../src/sensors/airdata.js';
import { GaussMarkov } from '../src/sensors/noise.js';
import { sensorRng } from '../src/sensors/noise.js';
import { createRng } from '../src/core/rng.js';
import { qFromEuler, qRotateInv, DEG } from '../src/core/math.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { getPreset } from '../src/vehicle/presets.js';
import { Simulator, pitotReading } from '../src/sim/simulator.js';

const model = buildVehicle(getPreset('tilt-2p2'));
const G0 = 9.80665;

function restTruth(over = {}) {
  return {
    pos: [0, 0, -10], vel: [0, 0, 0], q: [1, 0, 0, 0], omega: [0, 0, 0], rotorW: new Float64Array(model.rotors.length),
    specificForce: [0, 0, -G0], omegaDot: [0, 0, 0], cgOffset: [0, 0, 0], airVelBody: [0, 0, 0], airspeed: 0,
    motorCurrents: model.rotors.map(() => 0), battCurrent: 0, rho: 1.225, tempC: 15, ...over,
  };
}
const std = (a) => { const m = a.reduce((s, x) => s + x, 0) / a.length; return Math.sqrt(a.reduce((s, x) => s + (x - m) ** 2, 0) / (a.length - 1)); };

test('geo: PX4 azimuthal-equidistant projection round-trips to < 1 mm over 20 km', () => {
  const g = new GeoReference({ lat: 47.397742, lon: 8.545594, alt: 488 });
  for (const ned of [[0, 0, 0], [1234.5, -987.6, -50], [-15000, 12000, -120], [20000, 20000, 0]]) {
    const lla = g.toLla(ned);
    const back = g.toNed(lla);
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(back[k] - ned[k]) < 1e-3, `${ned} → ${back}`);
  }
  // 1° of latitude ≈ 111.2 km on the 6371 km sphere
  const [n] = g.project(48.397742, 8.545594);
  assert.ok(Math.abs(n - 6371000 * DEG) < 1, `${n}`);
});

test('geo: WMM field from PX4 tables (Stanford: D ≈ 12.8° E, I ≈ 60.8°, F ≈ 0.474 G; Zürich: D ≈ 3°, I ≈ 64°)', () => {
  const s = magneticField(DEFAULT_HOME.lat, DEFAULT_HOME.lon);
  assert.ok(Math.abs(s.declinationDeg - 12.8) < 0.5, `${s.declinationDeg}`);
  assert.ok(Math.abs(s.inclinationDeg - 60.8) < 0.5, `${s.inclinationDeg}`);
  assert.ok(Math.abs(s.strengthGauss - 0.474) < 0.01, `${s.strengthGauss}`);
  assert.ok(Math.abs(Math.hypot(...s.ned) - s.strengthGauss) < 1e-12);
  const z = magneticField(47.397742, 8.545594);
  assert.ok(Math.abs(z.declinationDeg - 3.2) < 1.0 && Math.abs(z.inclinationDeg - 63.9) < 1.0, JSON.stringify(z));
  // southern hemisphere: field points up (negative inclination)
  assert.ok(magneticField(-33.9, 151.2).inclinationDeg < -50);
});

test('baro: ISA pressure / altitude inverse pair', () => {
  for (const h of [-100, 0, 30, 488, 3000]) assert.ok(Math.abs(pressureAltitude(isaPressure(h)) - h) < 1e-6);
  assert.ok(Math.abs(isaPressure(0) - 101325) < 1e-9);
  // ≈ 12 Pa per metre near sea level
  assert.ok(Math.abs(isaPressure(0) - isaPressure(1) - 12.0) < 0.3);
});

test('noise: Gauss–Markov stationary σ and random-walk growth', () => {
  const r = createRng(7);
  const gm = new GaussMarkov(2, 10, r, 'stationary');
  const xs = [];
  for (let i = 0; i < 200000; i++) xs.push(gm.step(0.05));
  assert.ok(Math.abs(std(xs) - 2) < 0.15, `${std(xs)}`);
  const finals = [];
  for (let k = 0; k < 400; k++) { const rw = new GaussMarkov(0.5, Infinity, r); for (let i = 0; i < 100; i++) rw.step(1); finals.push(rw.x); }
  assert.ok(Math.abs(std(finals) - 0.5 * 10) < 0.6, `${std(finals)}`);   // σ√t
});

test('suite: ideal profile reproduces the truth exactly (IMU, baro, mag, GNSS without latency, airspeed)', () => {
  const s = new SensorSuite(model, { profile: 'ideal', mountAtAvionics: false, gnss: { offset: [0, 0, 0] } });
  const q = qFromEuler(5 * DEG, -3 * DEG, 40 * DEG);
  const tr = restTruth({ q, omega: [0.1, -0.2, 0.05], specificForce: [0.5, -0.2, -9.7], airVelBody: [12, 0.5, 1], airspeed: Math.hypot(12, 0.5, 1) });
  const o = s.sample(0, tr);
  assert.deepEqual(o.imu.gyro, tr.omega);
  assert.deepEqual(o.imu.accel, tr.specificForce);
  assert.ok(Math.abs(o.baro.pressurePa - isaPressure(DEFAULT_HOME.alt + 10)) < 1e-6);
  const B = qRotateInv(q, magneticField(DEFAULT_HOME.lat, DEFAULT_HOME.lon).ned);
  for (let k = 0; k < 3; k++) assert.ok(Math.abs(o.mag.field[k] - B[k]) < 1e-12);
  assert.ok(o.gnss && Math.abs(o.gnss.alt - (DEFAULT_HOME.alt + 10)) < 1e-9 && o.gnss.fixType === 3);
  const Vp = pitotReading(tr.airVelBody, tr.airspeed);
  assert.ok(Math.abs(o.airspeed.diffPressurePa - 0.5 * 1.225 * Vp * Vp) < 1e-9);
});

test('suite: realistic IMU white noise matches the noise density; rates and GNSS latency', () => {
  const s = new SensorSuite(model, { profile: 'realistic', seed: 3 });
  const c = resolveSuiteConfig('realistic');
  const gx = [], az = [];
  let nG = 0, nB = 0, nM = 0, firstGnssT = null, firstEpoch = null;
  for (let k = 0; k < 2500; k++) {
    const t = k * 0.004;
    const o = s.sample(t, restTruth());
    gx.push(o.imu.gyro[0]); az.push(o.imu.accel[2]);
    if (o.gnss) { nG++; if (firstGnssT == null) { firstGnssT = t; firstEpoch = o.gnss.tEpoch; } }
    if (o.baro) nB++;
    if (o.mag) nM++;
  }
  const sg = c.imu.gyroNoiseDensity * Math.sqrt(125), sa = c.imu.accelNoiseDensity * Math.sqrt(125);
  assert.ok(Math.abs(std(gx) / Math.hypot(sg, c.imu.gyroLsb / Math.sqrt(12)) - 1) < 0.12, `gyro σ ${std(gx)} vs ${sg}`);
  assert.ok(Math.abs(std(az) / Math.hypot(sa, c.imu.accelLsb / Math.sqrt(12)) - 1) < 0.12, `accel σ ${std(az)} vs ${sa}`);
  assert.ok(Math.abs(nB - 500) <= 1 && Math.abs(nM - 1000) <= 1, `${nB} ${nM}`);
  assert.ok(Math.abs(nG - 99) <= 1, `${nG}`);
  assert.equal(firstEpoch, 0);
  assert.ok(Math.abs(firstGnssT - 0.112) < 0.005, `${firstGnssT}`);
});

test('suite: deterministic per seed, independent streams per sensor', () => {
  const run = (seed, gnss) => {
    const s = new SensorSuite(model, { seed, gnss });
    const out = [];
    for (let k = 0; k < 200; k++) { const o = s.sample(k * 0.004, restTruth()); out.push(o.imu.gyro[1], o.baro ? o.baro.pressurePa : 0); }
    return out;
  };
  assert.deepEqual(run(5), run(5));
  assert.notDeepEqual(run(5), run(6));
  // changing a GNSS parameter leaves the IMU and baro streams untouched
  assert.deepEqual(run(5, { latencyS: 0.3, horizGM: 3 }), run(5));
});

test('suite: faults — GNSS off loses the fix, baro stuck, mag bias, IMU gyro drift', () => {
  const s = new SensorSuite(model, {
    profile: 'ideal',
    faults: [
      { sensor: 'gnss', type: 'off', t0: 1, t1: 2 },
      { sensor: 'baro', type: 'stuck', t0: 0.5 },
      { sensor: 'mag', type: 'bias', t0: 0, value: [0.1, 0, 0] },
      { sensor: 'imu', type: 'drift', field: 'gyro', t0: 1, value: [0.01, 0, 0] },
    ],
  });
  let fixDuring = null, fixAfter = null, baroAt05 = null, baroLate = null, magX = null, gyroAt3 = null;
  for (let k = 0; k <= 750; k++) {
    const t = k * 0.004;
    const o = s.sample(t, restTruth({ pos: [0, 0, -10 - t] }));
    if (o.gnss && t > 1.5 && t < 1.9) fixDuring = o.gnss.fixType;
    if (o.gnss && t > 2.5) fixAfter = o.gnss.fixType;
    if (o.baro && baroAt05 == null && t >= 0.5) baroAt05 = o.baro.pressurePa;
    if (o.baro) baroLate = o.baro.pressurePa;
    if (o.mag) magX = o.mag.field[0];
    if (o.imu) gyroAt3 = o.imu.gyro[0];
  }
  assert.equal(fixDuring, 0);
  assert.equal(fixAfter, 3);
  assert.equal(baroLate, baroAt05);
  assert.ok(Math.abs(magX - (magneticField(DEFAULT_HOME.lat, DEFAULT_HOME.lon).ned[0] + 0.1)) < 1e-9);
  assert.ok(Math.abs(gyroAt3 - 0.02) < 1e-9, `${gyroAt3}`);
});

test('suite: magnetometer current interference scales with motor current', () => {
  const s = new SensorSuite(model, { profile: 'ideal', mag: { motorGaussPerA: 0.001 } });
  const a = s.sample(0, restTruth()).mag.field;
  const s2 = new SensorSuite(model, { profile: 'ideal', mag: { motorGaussPerA: 0.001 } });
  const b = s2.sample(0, restTruth({ motorCurrents: model.rotors.map(() => 30) })).mag.field;
  const s3 = new SensorSuite(model, { profile: 'ideal', mag: { motorGaussPerA: 0.001 } });
  const c = s3.sample(0, restTruth({ motorCurrents: model.rotors.map(() => 60) })).mag.field;
  const d1 = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]), d2 = Math.hypot(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
  assert.ok(d1 > 1e-3, `${d1}`);
  assert.ok(Math.abs(d2 / d1 - 2) < 1e-9);
});

test('rangefinder: flat ground and terrain ray march', () => {
  assert.ok(Math.abs(rayTerrain([0, 0, -10], [0, 0, 1], null, 50) - 10) < 1e-6);
  const c = Math.cos(30 * DEG);
  assert.ok(Math.abs(rayTerrain([0, 0, -10], [Math.sin(30 * DEG), 0, c], null, 50) - 10 / c) < 1e-6);
  // a 4 m mound under the vehicle
  assert.ok(Math.abs(rayTerrain([0, 0, -10], [0, 0, 1], (n, e) => (Math.hypot(n, e) < 5 ? -4 : 0), 50) - 6) < 1e-6);
  const s = new SensorSuite(model, { profile: 'ideal', rangefinder: true, mountAtAvionics: false, range: { offset: [0, 0, 0] } });
  const o = s.sample(0, restTruth());
  assert.ok(o.range.valid && Math.abs(o.range.distance - 10) < 1e-9);
  const far = new SensorSuite(model, { profile: 'ideal', rangefinder: true }).sample(0, restTruth({ pos: [0, 0, -100] }));
  assert.equal(far.range.valid, false);
});

test('simulator: external control — idle on the ground, no crash, sensors sampled every tick', () => {
  const sim = new Simulator(model, { control: 'external', sensorSuite: 'realistic', seed: 2 });
  let gn = 0;
  for (let k = 0; k < 500; k++) {
    const p = sim.beginControlTick();
    assert.ok(p && p.imu);
    if (p.gnss) gn++;
    sim.endControlTick(null);
  }
  assert.equal(sim.crashed, false);
  assert.equal(sim.flightMode, 'ground');
  assert.ok(Math.abs(sim.state.t - 2) < 1e-9);
  assert.ok(gn >= 18);
  assert.ok(Math.abs(sim.lastSuite.imu.accel[2] + G0) < 0.5);
});

test('simulator: external controller function (synchronous) drives the plant every control tick', () => {
  let ticks = 0, sawImu = 0;
  const sim = new Simulator(model, {
    control: 'external', sensorSuite: { profile: 'ideal' },
    externalController: (sens, s) => {
      ticks++;
      if (sens && sens.imu) sawImu++;
      // ground run-up below lift-off speed; the speed-governing ESCs follow the setpoint
      return { cmd: { rotorOmegaCmd: s.model.rotors.map(() => 150), servoCmd: s.model.servos.map((x) => x.init || 0) }, mode: 'ground' };
    },
  });
  sim.step(3);
  assert.equal(ticks, 750);
  assert.equal(sawImu, 750);
  for (const w of sim.state.rotorW) assert.ok(Math.abs(w - 150) < 5, `${w}`);
  assert.ok(!sim.crashed, sim.crashReason || '');
  assert.equal(sim.flightMode, 'ground');
  assert.ok(sim.log.length > 100 && sim.log[sim.log.length - 1].mode === 'ground');
});

test('simulator: control option validated; default stays internal', () => {
  assert.throws(() => new Simulator(model, { control: 'bogus' }));
  const sim = new Simulator(model, {});
  assert.equal(sim.external, false);
  assert.equal(sim.suite, null);
  assert.throws(() => sim.beginControlTick());
});

test('faults: documented { kind } spelling works, typos fail at construction, rangefinder validity, GNSS outage holds', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  // `kind` is accepted as an alias of `type`
  const s = new SensorSuite(m, { profile: 'ideal', faults: [{ sensor: 'gnss', kind: 'off', t0: 0, t1: 5 }] });
  assert.equal(s.faults[0].type, 'off');
  assert.throws(() => new SensorSuite(m, { faults: [{ sensor: 'baro', type: 'stuk' }] }), /unknown fault type 'stuk'/);
  assert.throws(() => new SensorSuite(m, { faults: [{ sensor: 'imu', type: 'jamming' }] }), /gnss only/);
  assert.throws(() => new SensorSuite(m, { faults: [{ sensor: 'imu', type: 'bias', t0: 5, t1: 2 }] }), /t1 > t0/);
  // integer seeds keep their streams; 0, fractional and > 2³² seeds no longer collapse onto seed 1
  const draw = (seed) => sensorRng(seed, 'imu').normal();
  assert.equal(new Set([draw(1), draw(0), draw(1.7), draw(2 ** 32 + 1)]).size, 4);
});

test('external control: bad commands fail loudly; a mode alone holds the rotors', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const sim = new Simulator(m, { control: 'external', missionType: 'manual', sensorSuite: 'ideal' });
  const n = m.rotors.length;
  assert.throws(() => sim.setExternalCommand({ rotorOmegaCmd: [600] }), /must have 4 entries/);
  assert.throws(() => sim.setExternalCommand({ rotorOmegaCmd: new Array(n).fill(NaN) }), /is NaN/);
  assert.throws(() => sim.setExternalMode('banana'), /unknown external mode/);
  sim.setExternalCommand({ rotorOmegaCmd: new Array(n).fill(500) });
  sim.setExternalCommand({ mode: 'hover' });
  assert.deepEqual([...sim._extCmd.rotorOmegaCmd], new Array(n).fill(500));
});
