// Simulator campaign features: plant-side rotor faults (src/sim/faults.js), the 'degraded' sensor profile, the
// MIL-HDBK-1797 turbulence levels and the ISA-with-offset environment. ≈ 15 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission, Simulator, SensorModel, resolveSensorConfig, SENSOR_PROFILES } from '../src/sim/simulator.js';
import { rotorRoles, normalizeFaults, degradedRotorTable, faultedRotor, servoRoles, faultedServo, floatServoTarget, SERVO_ROLES } from '../src/sim/faults.js';
import { rotorAero, buildRotorTable } from '../src/physics/rotor.js';
import { createWindModel, drydenParams, turbulenceW20, TURBULENCE_W20 } from '../src/core/wind.js';
import { atmosphereFromSurfaceTemp } from '../src/core/atmosphere.js';
import { DEG } from '../src/core/math.js';

const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
const models = {};
const model = (id) => models[id] || (models[id] = buildVehicle(getPreset(id)));
const std = (a) => { const m = a.reduce((x, y) => x + y, 0) / a.length; return Math.sqrt(a.reduce((x, y) => x + (y - m) ** 2, 0) / a.length); };

// ------------------------------------------------------------------------------------------------ rotor roles
test('rotorRoles: role / side of every rotor of all 7 presets', () => {
  const expect = {
    'tilt-2p2': [['tilt', 'right'], ['tilt', 'left'], ['lift', 'right'], ['lift', 'left']],
    osprey: [['tilt', 'right'], ['tilt', 'left']],
    quadplane: [['lift', 'right'], ['lift', 'left'], ['lift', 'right'], ['lift', 'left'], ['cruise', 'center']],
    'tilt-tri': [['tilt', 'right'], ['tilt', 'left'], ['lift', 'center']],
    'tailsitter-quad': [['liftcruise', 'right'], ['liftcruise', 'left'], ['liftcruise', 'right'], ['liftcruise', 'left']],
    'tiltwing-tandem': [['tilt', 'right'], ['tilt', 'left'], ['tilt', 'right'], ['tilt', 'left']],
    'tilt-quad': [['tilt', 'right'], ['tilt', 'left'], ['tilt', 'right'], ['tilt', 'left']],
  };
  assert.deepEqual(Object.keys(expect).sort(), PRESETS.map((p) => p.id).sort(), 'every preset covered');
  for (const [id, roles] of Object.entries(expect)) {
    const m = model(id), r = rotorRoles(m);
    assert.deepEqual(r.map((x) => [x.role, x.side]), roles, id);
    r.forEach((x, i) => { assert.equal(x.index, i); assert.equal(x.name, m.rotors[i].name); assert.equal(x.x, m.rotors[i].hub[0]); });
  }
  // geometry: tilt-2p2 tilt rotors in front of the CG, lift rotors behind; quadplane pusher behind on the centre line
  const t = rotorRoles(model('tilt-2p2'));
  assert.ok(t[0].x > 0.3 && t[2].x < -0.3);
  assert.ok(Math.abs(rotorRoles(model('quadplane'))[4].y) < 0.02);
});

test('normalizeFaults: defaults, validation of malformed entries', () => {
  const m = model('quadplane');
  assert.deepEqual(normalizeFaults(undefined, m), []);
  assert.deepEqual(normalizeFaults([{ rotor: 4, at: { phase: 'cruise' } }], m), [{ rotor: 4, kind: 'fail', thrustFrac: 0, at: { phase: 'cruise', after: 0 } }]);
  assert.deepEqual(normalizeFaults([{ rotor: 1, kind: 'degrade', thrustFrac: 0.6, at: { t: 12 } }], m)[0], { rotor: 1, kind: 'degrade', thrustFrac: 0.6, at: { t: 12 } });
  assert.equal(normalizeFaults([{ rotor: 0, kind: 'fail', thrustFrac: 0.5, at: { t: 1 } }], m)[0].thrustFrac, 0, "'fail' is always a stopped motor");
  for (const bad of [{ rotor: 5, at: { t: 1 } }, { rotor: -1, at: { t: 1 } }, { rotor: 0, kind: 'explode', at: { t: 1 } }, { rotor: 0, kind: 'degrade', at: { t: 1 } },
    { rotor: 0, kind: 'degrade', thrustFrac: 1.5, at: { t: 1 } }, { rotor: 0 }, { rotor: 0, at: { phase: 'taxi' } }, { rotor: 0, at: { phase: 'hover', occurrence: 0 } }]) {
    assert.throws(() => normalizeFaults([bad], m), Error, JSON.stringify(bad));
  }
  assert.throws(() => new Simulator(m, { faults: [{ rotor: 9, at: { t: 1 } }] }), /rotor/);
});

test("degrade: thrust, torque, H-force and hub moment ×k at the same speed and inflow; induced velocity from the momentum relation", () => {
  const r = { ...model('tilt-2p2').rotors[2] };
  if (!r.table) r.table = buildRotorTable(r);
  const CT00 = r.table.CT0;
  const k = 0.6;
  const rd = faultedRotor(r, { kind: 'degrade', thrustFrac: k });
  assert.notEqual(rd.table, r.table, 'new table, original untouched');
  assert.equal(r.table.CT0, CT00);
  assert.ok(Math.abs(rd.table.CT0 / CT00 - k) < 1e-12);
  const ax = [0, 0, -1];
  for (const [Om, v] of [[400, [0, 0, 0]], [380, [6, 0, -1]], [300, [12, 1, 2]]]) {
    const a = rotorAero(r, Om, v, ax, 1.2), b = rotorAero(rd, Om, v, ax, 1.2);
    assert.ok(Math.abs(b.T / a.T - k) < 0.02, `T ratio ${b.T / a.T} at Ω ${Om}`);
    assert.ok(Math.abs(b.Q / a.Q - k) < 0.02, `Q ratio ${b.Q / a.Q}`);
    if (a.H > 0.05) assert.ok(Math.abs(b.H / a.H - k) < 0.02, `H ratio ${b.H / a.H}`);
  }
  // hover: vi = √(T/2ρA) ⇒ ×√k
  const a = rotorAero(r, 400, [0, 0, 0], ax, 1.2), b = rotorAero(rd, 400, [0, 0, 0], ax, 1.2);
  assert.ok(Math.abs(b.vi / a.vi - Math.sqrt(k)) < 0.01, `vi ratio ${b.vi / a.vi}`);
  // k = 1 reproduces the table exactly (the stored LI is the same momentum relation)
  const t1 = degradedRotorTable(r.table, 1);
  assert.deepEqual(Array.from(t1.LI), Array.from(r.table.LI));
});

// ------------------------------------------------------------------------------------------------ faults in flight
test('fail in hover (tilt-2p2 front tilt rotor): fires at the phase time, drive current and power 0, rotor spins down to ~0 thrust and stays; controller model untouched', () => {
  const m = model('tilt-2p2');
  const { summary: s, log, sim } = runMission(m, {
    env: CALM, missionType: 'hover-gust', missionOpts: { hoverTime: 12, takeoffAlt: 15 }, maxTime: 120,
    faults: [{ rotor: 0, kind: 'fail', at: { phase: 'hover', after: 3 } }],
  });
  const f = s.faults[0];
  assert.equal(s.faults.length, 1);
  assert.ok(f.fired && f.rotor === 0 && f.role === 'tilt' && f.side === 'right' && f.kind === 'fail' && f.phaseAtFail === 'hover' && f.modeAtFail === 'hover');
  const hover = s.phases.find((p) => p.name === 'hover');
  assert.ok(f.tFail >= hover.t0 + 3 - 1e-9 && f.tFail <= hover.t0 + 3 + 0.0041, `tFail ${f.tFail} vs hover start ${hover.t0} + 3 s`);
  assert.ok(Math.abs(f.altAtFail - 15) < 1.5);
  assert.ok(s.events.some((e) => e.type === 'fault' && e.rotor === 0 && e.role === 'tilt'), 'fault event logged');
  const pre = log.filter((x) => x.t > f.tFail - 1 && x.t < f.tFail);
  const T0 = pre.reduce((a, x) => a + x.rotors[0].thrust, 0) / pre.length;
  assert.ok(T0 > 10, `pre-fault thrust ${T0} N`);
  const post = log.filter((x) => x.t > f.tFail + 0.01);
  assert.ok(post.length > 50, 'run continues after the fault');
  for (const x of post) {
    assert.equal(x.rotors[0].current, 0, `motor current at t ${x.t}`);
    assert.equal(x.rotors[0].power, 0, `motor bus power at t ${x.t}`);
  }
  // spin-down: below 2 % of the pre-fault thrust within 4 s, and it stays there for the rest of the run (≤ 10 s window)
  const late = post.filter((x) => x.t > f.tFail + 4 && x.t < f.tFail + 14);
  assert.ok(late.length > 20);
  for (const x of late) assert.ok(Math.abs(x.rotors[0].thrust) < 0.02 * T0, `thrust ${x.rotors[0].thrust.toFixed(3)} N at t ${x.t.toFixed(2)}`);
  assert.ok(late[late.length - 1].rotors[0].rpm < 0.05 * pre[pre.length - 1].rotors[0].rpm, 'rotor stopped');
  // plant only: the controller's model and its rotor records are the nominal ones
  assert.equal(sim.model.rotors[0].escBrake, undefined);
  assert.equal(sim.model.rotors[0].faultState, undefined);
  assert.equal(sim.plantModel.rotors[0].escBrake, false);
  assert.notEqual(sim.plantModel, sim.model);
  assert.ok(!sim.ctrl.events.some((e) => e.type === 'fault'));
  // reset re-arms the fault and restores the nominal plant rotor
  sim.reset();
  assert.equal(sim.plantModel.rotors[0].escBrake, undefined);
  assert.ok(!sim.faults[0].fired);
});

test('fail in cruise (quadplane pusher): windmills (rpm > 0, thrust ≤ 0, no current), bus power falls to the avionics; time trigger fires at t', () => {
  const m = model('quadplane');
  const { summary: s, log } = runMission(m, {
    env: CALM, missionType: 'transition-test', missionOpts: { cruiseSpeed: m.control.cruiseSpeed, cruiseTime: 20, takeoffAlt: 20 }, maxTime: 200,
    // the second fault (k = 1: no physical change) only checks the time trigger
    faults: [{ rotor: 4, kind: 'fail', at: { phase: 'cruise', after: 4 } }, { rotor: 1, kind: 'degrade', thrustFrac: 1, at: { t: 11.111 } }],
  });
  const [f, g] = s.faults;
  assert.ok(g.fired && g.tFail >= 11.111 - 1e-9 && g.tFail < 11.111 + 0.0021, `time trigger at ${g.tFail}`);
  assert.ok(f.fired && f.role === 'cruise' && f.side === 'center' && f.phaseAtFail === 'cruise');
  const cruise = s.phases.find((p) => p.name === 'cruise');
  assert.ok(Math.abs(f.tFail - (cruise.t0 + 4)) < 0.005);
  assert.ok(f.airspeedAtFail > 14);
  const pre = log.filter((x) => x.t > f.tFail - 1 && x.t < f.tFail);
  const post = log.filter((x) => x.t > f.tFail + 1.5 && x.t < f.tFail + 4 && x.mode === 'fw');
  assert.ok(post.length > 20, 'still in FW 1.5–4 s after the failure');
  const Pb0 = pre.reduce((a, x) => a + x.Pbus, 0) / pre.length, Pb1 = post.reduce((a, x) => a + x.Pbus, 0) / post.length;
  for (const x of post) {
    assert.equal(x.rotors[4].current, 0);
    assert.ok(x.rotors[4].rpm > 500, `windmilling at ${x.rotors[4].rpm.toFixed(0)} rpm`);
    assert.ok(x.rotors[4].thrust <= 0, `windmill thrust ${x.rotors[4].thrust.toFixed(2)} N (drag)`);
  }
  assert.ok(Pb1 < 0.3 * Pb0 && Pb1 > 0, `bus power ${Pb0.toFixed(0)} W → ${Pb1.toFixed(0)} W`);
  assert.ok(Math.abs(Pb1 - (m.avionicsPowerW || 0)) < 15, `≈ avionics ${m.avionicsPowerW} W`);
  // quad-chute bookkeeping is consistent with the event list (what the controller then does is not asserted)
  assert.equal(s.quadChutes, s.events.filter((e) => ['front-transition-abort', 'fw-abort', 'back-transition-abort'].includes(e.type)).length);
  assert.equal(s.quadChuteEvents.length, s.quadChutes);
});

test('a fault that never fires leaves the run bit-identical to the fault-free run', () => {
  const m = model('tilt-2p2');
  const o = { env: CALM, missionType: 'hover-gust', sensors: 'realistic', missionOpts: { hoverTime: 2, takeoffAlt: 8 }, maxTime: 60 };
  const a = runMission(m, o).summary;
  const b = runMission(m, { ...o, faults: [{ rotor: 2, kind: 'fail', at: { t: 1e6 } }] }).summary;
  assert.ok(a.finished && b.finished);
  assert.equal(b.totalWh, a.totalWh);
  assert.equal(b.simTime, a.simTime);
  assert.deepEqual(b.touchdown, a.touchdown);
  assert.deepEqual(b.faults[0].fired, false);
  assert.equal(b.faults[0].tFail, null);
  assert.equal(a.faults.length, 0);
});

// ------------------------------------------------------------------------------------------------ degraded sensors
test("'degraded' sensors: IMU noise ×2 of realistic, GNSS 2.5 m / 1.5 m, heading 4°, tilt 0.6°, pitot scale 5 % (statistics)", () => {
  const R = SENSOR_PROFILES.realistic, D = SENSOR_PROFILES.degraded;
  assert.equal(resolveSensorConfig('degraded').profile, 'degraded');
  assert.equal(D.navPosSigmaH, 2.5); assert.equal(D.navPosSigmaV, 1.5); assert.equal(D.navYawSigmaDeg, 4); assert.equal(D.airspeedScaleSigma, 0.05);
  // the realistic profile is unchanged
  assert.equal(R.navPosSigmaH, 0.7); assert.equal(R.navYawSigmaDeg, 1.5); assert.equal(R.airspeedScaleSigma, 0.02); assert.equal(R.navAttSigmaDeg, 0.3);
  const m = model('tilt-2p2');
  // IMU: total gyro / accelerometer noise at the vibration reference speed, measured from 20 000 samples
  const imu = (profile) => {
    const sm = new SensorModel(m, resolveSensorConfig({ profile, navAttSigmaDeg: 0, navYawSigmaDeg: 0, navPosSigmaH: 0, navPosSigmaV: 0, navVelSigma: 0 }), 250, 3);
    const s = { t: 0, pos: [0, 0, -10], vel: [0, 0, 0], q: [1, 0, 0, 0], omega: [0, 0, 0], rotorW: Float64Array.from(sm.OmRef), servo: new Float64Array(m.servos.length) };
    const ev = { specificForce: [0, 0, -9.81], airspeed: 0, airVelBody: [0, 0, 0], gear: { touching: false }, Vbatt: 24 };
    const gx = [], ax = [];
    for (let i = 0; i < 20000; i++) { const p = sm.measure(s, ev, { windNED: [0, 0, 0], rho: 1.225 }); gx.push(p.omega[0]); ax.push(p.specificForce[0]); }
    return { g: std(gx), a: std(ax) };
  };
  const ir = imu('realistic'), id = imu('degraded');
  assert.ok(Math.abs(id.g / ir.g - 2) < 0.1, `gyro σ ratio ${(id.g / ir.g).toFixed(3)}`);
  assert.ok(Math.abs(id.a / ir.a - 2) < 0.1, `accel σ ratio ${(id.a / ir.a).toFixed(3)}`);
  const bw = 125;
  const gExp = Math.sqrt(D.gyroNoiseDensity ** 2 * bw + D.gyroVibration ** 2);
  assert.ok(Math.abs(id.g / gExp - 1) < 0.05, `gyro σ ${(id.g / DEG).toFixed(3)}°/s vs ${(gExp / DEG).toFixed(3)}`);
  // navigation errors: Gauss–Markov statistics over 40 seeds × 400 s (5 Hz), position after a 150 s burn-in (starts at 0)
  const cfg = resolveSensorConfig('degraded');
  const px = [], pz = [], yaw = [], tilt = [], scale = [];
  for (let seed = 1; seed <= 40; seed++) {
    const sm = new SensorModel(m, cfg, 5, seed);
    for (let k = 0; k < 2000; k++) {
      const e = sm._navStep();
      if (k >= 750 && k % 5 === 0) { px.push(e.dPos[0]); pz.push(e.dPos[2]); yaw.push(e.dAtt[2]); tilt.push(e.dAtt[0]); }
    }
  }
  for (let seed = 1; seed <= 400; seed++) scale.push(new SensorModel(m, cfg, 250, seed).nav.scale);
  const tol = 0.2;
  assert.ok(Math.abs(std(px) / 2.5 - 1) < tol, `horizontal σ ${std(px).toFixed(2)} m`);
  assert.ok(Math.abs(std(pz) / 1.5 - 1) < tol, `vertical σ ${std(pz).toFixed(2)} m`);
  assert.ok(Math.abs(std(yaw) / (4 * DEG) - 1) < tol, `heading σ ${(std(yaw) / DEG).toFixed(2)}°`);
  assert.ok(Math.abs(std(tilt) / (0.6 * DEG) - 1) < tol, `tilt σ ${(std(tilt) / DEG).toFixed(2)}°`);
  assert.ok(Math.abs(std(scale) / 0.05 - 1) < 0.15, `pitot scale σ ${std(scale).toFixed(4)}`);
});

// ------------------------------------------------------------------------------------------------ turbulence levels
test('turbulence levels: light / moderate / severe give the MIL-HDBK-1797 σ_u,v,w; auto = W20 of the mean wind (unchanged); unknown level throws', () => {
  const KT = 0.514444;
  assert.equal(TURBULENCE_W20.light, 15 * KT); assert.equal(TURBULENCE_W20.moderate, 30 * KT); assert.equal(TURBULENCE_W20.severe, 45 * KT);
  assert.equal(turbulenceW20('Moderate'), 30 * KT, 'case-insensitive');
  assert.equal(turbulenceW20('auto', 6.5), 6.5); assert.equal(turbulenceW20('none', 6.5), 0); assert.equal(turbulenceW20(undefined, 6.5), 0);
  assert.throws(() => createWindModel({ turbulence: 'strong' }), /unknown turbulence level/);
  const h = 30, V = 18, dt = 0.05;
  for (const level of ['light', 'moderate', 'severe']) {
    const wm = createWindModel({ meanSpeed: 0, turbulence: level, seed: 17 });
    const u = [], v = [], w = [];
    for (let i = 0; i < 100000; i++) { const x = wm.sample(i * dt, [0, 0, -h], V, dt, [V, 0, 0]); u.push(x[0]); v.push(x[1]); w.push(x[2]); }
    const p = drydenParams(h, TURBULENCE_W20[level]);
    assert.ok(Math.abs(p.sw - 0.1 * TURBULENCE_W20[level]) < 1e-12);
    assert.ok(Math.abs(std(u) / p.su - 1) < 0.15, `${level} σ_u ${std(u).toFixed(2)} vs ${p.su.toFixed(2)}`);
    assert.ok(Math.abs(std(v) / p.sv - 1) < 0.15, `${level} σ_v ${std(v).toFixed(2)} vs ${p.sv.toFixed(2)}`);
    assert.ok(Math.abs(std(w) / p.sw - 1) < 0.10, `${level} σ_w ${std(w).toFixed(2)} vs ${p.sw.toFixed(2)}`);
  }
  // 'auto' is the W20 = mean wind speed model of before: identical samples to the numeric W20
  const a = createWindModel({ meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'auto', seed: 11 });
  const b = createWindModel({ meanSpeed: 6.5, meanDirDeg: 90, turbulence: 6.5, seed: 11 });
  for (let i = 0; i < 2000; i++) assert.deepEqual(a.sample(i * 0.002, [i * 0.03, 0, -30], 18, 0.002, [15, 0, 0]), b.sample(i * 0.002, [i * 0.03, 0, -30], 18, 0.002, [15, 0, 0]));
});

test('mean wind 14 m/s with severe turbulence: the closed loop runs without numerical trouble', () => {
  const m = model('quadplane');
  const env = { tempC: 15, elevation: 0, wind: { meanSpeed: 14, meanDirDeg: 45, turbulence: 'severe', gusts: [], seed: 5 } };
  const sim = new Simulator(m, { env, missionType: 'hover-gust', missionOpts: { hoverTime: 5, takeoffAlt: 15 } });
  sim.start();
  sim.step(20);
  assert.ok(!/NaN/.test(sim.crashReason || ''), sim.crashReason || '');
  assert.ok(Number.isFinite(sim.state.usedJ) && sim.state.pos.every(Number.isFinite));
  assert.ok(Math.abs(sim.wind.meanAt(6) - 14) < 1e-9, 'mean wind at the 6 m reference height');
});

// ------------------------------------------------------------------------------------------------ environment
test('elevation + temperature: ISA-with-offset density reaches the rotor and wing physics; the pack starts at the ambient temperature', () => {
  const m = model('quadplane');
  const mk = (tempC, elevation) => { const s = new Simulator(m, { env: { tempC, elevation, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } }, sensors: 'ideal' }); s.stepOnce(); return s; };
  const sl = mk(15, 0), hi = mk(35, 2000);
  const rhoHi = atmosphereFromSurfaceTemp(35, 2000, Math.max(0, -hi.state.pos[2])).rho;
  assert.ok(Math.abs(hi.envNow.rho - rhoHi) < 1e-5, `ρ ${hi.envNow.rho} vs ISA ${rhoHi}`); // (height before vs after the step: mm)
  assert.ok(Math.abs(sl.envNow.rho - 1.225) < 0.002);
  const ratio = hi.envNow.rho / sl.envNow.rho;
  assert.ok(ratio > 0.72 && ratio < 0.75, `σ = ${ratio.toFixed(3)} (ISA 2000 m at 35 °C: 0.734)`);
  // rotor thrust at the same Ω and wing lift at the same airspeed scale with ρ
  const st = (sim) => ({ ...sim.state, pos: [0, 0, -50], vel: [16, 0, 0], q: [1, 0, 0, 0], omega: [0, 0, 0], rotorW: Float64Array.from(m.rotors.map(() => 400)) });
  const cmd = { rotorOmegaCmd: Float64Array.from(m.rotors.map(() => 400)), servoCmd: Float64Array.from(m.servos.map((x) => x.init ?? 0)) };
  const eS = sl.physics.evaluate(st(sl), cmd, sl.envNow), eH = hi.physics.evaluate(st(hi), cmd, hi.envNow);
  assert.ok(Math.abs(eH.rotors[0].T / eS.rotors[0].T - ratio) < 0.01 * ratio, `thrust ratio ${(eH.rotors[0].T / eS.rotors[0].T).toFixed(4)} vs σ ${ratio.toFixed(4)}`);
  assert.ok(Math.abs(eH.wingLift / eS.wingLift - ratio) < 0.03 * ratio, `wing lift ratio ${(eH.wingLift / eS.wingLift).toFixed(4)}`);
  // battery: pack temperature starts at the ambient temperature and the pack model is built at it
  assert.ok(Math.abs(hi.lastEval.battTempC - 35) < 0.01 && Math.abs(sl.lastEval.battTempC - 15) < 0.01);
  const cold = mk(-10, 0);
  assert.ok(cold.lastEval.Vbatt < sl.lastEval.Vbatt + 1e-9, 'cold pack: higher resistance / lower voltage');
});

// ------------------------------------------------------------------------------------------------ servo / actuator faults (F28)
test('servoRoles: role / side of every servo of all 7 presets', () => {
  const expect = {
    'tilt-2p2': [['aileron', 'left'], ['aileron', 'right'], ['elevator', 'center'], ['rudder', 'center'], ['tilt', 'right'], ['tilt', 'left']],
    osprey: [['aileron', 'left'], ['aileron', 'right'], ['flap', 'left'], ['flap', 'right'], ['elevator', 'center'], ['rudder', 'center'], ['tilt', 'right'], ['tilt', 'left']],
    quadplane: [['aileron', 'left'], ['aileron', 'right'], ['ruddervator', 'left'], ['ruddervator', 'right']],
    'tilt-tri': [['aileron', 'left'], ['aileron', 'right'], ['ruddervator', 'left'], ['ruddervator', 'right'], ['tilt', 'right'], ['tilt', 'left'], ['tilt', 'center']],
    'tailsitter-quad': [['elevon', 'left'], ['elevon', 'right']],
    'tiltwing-tandem': [['flaperon', 'left'], ['flaperon', 'right'], ['flaperon', 'left'], ['flaperon', 'right'], ['wing-tilt', 'center'], ['wing-tilt', 'center']],
    'tilt-quad': [['aileron', 'left'], ['aileron', 'right'], ['elevator', 'center'], ['rudder', 'center'], ['tilt', 'right'], ['tilt', 'left'], ['tilt', 'right'], ['tilt', 'left']],
  };
  assert.deepEqual(Object.keys(expect).sort(), PRESETS.map((p) => p.id).sort(), 'every preset covered');
  for (const [id, roles] of Object.entries(expect)) {
    const m = model(id), r = servoRoles(m);
    assert.deepEqual(r.map((x) => [x.role, x.side]), roles, id);
    r.forEach((x, j) => { assert.equal(x.index, j); assert.equal(x.name, m.servos[j].name); assert.ok(SERVO_ROLES.includes(x.role)); });
  }
  // what each servo moves: tilt servo → its rotor; tilt-wing → both rotors and the wing halves; elevator → both tail halves
  const t = servoRoles(model('tilt-2p2'));
  assert.deepEqual(t[4].rotors, ['tilt-R']); assert.deepEqual(t[2].surfaces, ['htail-R', 'htail-L']);
  const w = servoRoles(model('tiltwing-tandem'));
  assert.deepEqual(w[4].rotors, ['front-R', 'front-L']); assert.ok(w[4].surfaces.includes('wing-R') && w[4].surfaces.includes('wing-L'));
});

test('normalizeFaults: servo entries (defaults, rateFrac, float on surfaces only, validation)', () => {
  const m = model('tilt-2p2');
  assert.deepEqual(normalizeFaults([{ servo: 1, at: { phase: 'cruise', after: 2 } }], m), [{ servo: 1, kind: 'servo-jam', at: { phase: 'cruise', after: 2 } }]);
  assert.deepEqual(normalizeFaults([{ servo: 4, kind: 'servo-slow', rateFrac: 0.25, at: { t: 3 } }], m)[0], { servo: 4, kind: 'servo-slow', rateFrac: 0.25, at: { t: 3 } });
  assert.deepEqual(normalizeFaults([{ servo: 2, kind: 'servo-float', at: { t: 3 } }], m)[0], { servo: 2, kind: 'servo-float', at: { t: 3 }, floatRatio: 0.5, floatMinQ: 15 });
  // the rotor entry shape is unchanged
  assert.deepEqual(normalizeFaults([{ rotor: 2, at: { t: 1 } }], m)[0], { rotor: 2, kind: 'fail', thrustFrac: 0, at: { t: 1 } });
  for (const bad of [{ servo: 6, at: { t: 1 } }, { servo: -1, at: { t: 1 } }, { servo: 0, kind: 'fail', at: { t: 1 } }, { rotor: 0, kind: 'servo-jam', at: { t: 1 } },
    { servo: 0, rotor: 0, at: { t: 1 } }, { servo: 4, kind: 'servo-slow', at: { t: 1 } }, { servo: 4, kind: 'servo-slow', rateFrac: 0, at: { t: 1 } },
    { servo: 4, kind: 'servo-slow', rateFrac: 1.5, at: { t: 1 } }, { servo: 4, kind: 'servo-float', at: { t: 1 } }, { servo: 0, kind: 'servo-float', floatRatio: -1, at: { t: 1 } }, { servo: 0 }]) {
    assert.throws(() => normalizeFaults([bad], m), Error, JSON.stringify(bad));
  }
  // records: jam collapses the travel onto the onset position; slow scales the rate only
  const sv = m.servos[4];
  const j = faultedServo(sv, { kind: 'servo-jam' }, 0.3);
  assert.ok(j.min === 0.3 && j.max === 0.3 && j.rate === 0 && sv.min !== 0.3, 'new record, original untouched');
  const sl = faultedServo(sv, { kind: 'servo-slow', rateFrac: 0.25 }, 0);
  assert.ok(Math.abs(sl.rate - 0.25 * sv.rate) < 1e-12 && sl.tau === sv.tau && sl.min === sv.min && sl.max === sv.max);
});

test('servo-jam in cruise (tilt-2p2 right aileron): fires at the phase time, the achieved position stays frozen while the command moves; controller model untouched', () => {
  const m = model('tilt-2p2');
  const sim = new Simulator(m, { env: CALM, missionType: 'transition-test', missionOpts: { cruiseSpeed: 17, cruiseTime: 20, takeoffAlt: 20 }, faults: [{ servo: 1, kind: 'servo-jam', at: { phase: 'cruise', after: 4 } }] });
  sim.start();
  let maxErr = 0, pos0 = null, moved = 0, n = 0;
  while (!sim.finished && !sim.crashed && sim.state.t < 200) {
    sim.stepOnce();
    const f = sim.faults[0];
    if (f.fired) {
      if (pos0 == null) pos0 = sim.state.servo[1];
      n++;
      assert.equal(sim.state.servo[1], pos0, `achieved position frozen at t ${sim.state.t}`);
      const e = Math.abs(sim.cmd.servoCmd[1] - sim.state.servo[1]);
      maxErr = Math.max(maxErr, e);
      if (e > 2 * DEG) moved++;
    }
  }
  const s = sim.summary();
  const f = s.faults[0];
  assert.ok(f.fired && f.servo === 1 && f.role === 'aileron' && f.side === 'right' && f.kind === 'servo-jam' && f.phaseAtFail === 'cruise');
  const cruise = s.phases.find((p) => p.name === 'cruise');
  assert.ok(f.tFail >= cruise.t0 + 4 - 1e-9 && f.tFail <= cruise.t0 + 4 + 0.0041, `onset ${f.tFail} vs cruise ${cruise.t0} + 4 s`);
  assert.ok(Math.abs(f.posAtFailDeg - pos0 / DEG) < 1e-12);
  assert.ok(n > 1000 && moved > 50, 'the controller keeps commanding the aileron away from the jammed position');
  assert.ok(Math.abs(f.maxCmdErrDeg - maxErr / DEG) < 0.5 && f.maxCmdErrDeg > 2, `max |cmd − achieved| ${f.maxCmdErrDeg.toFixed(1)}°`);
  assert.ok(s.events.some((e) => e.type === 'fault' && e.servo === 1 && e.role === 'aileron'));
  // plant only
  assert.equal(sim.model.servos[1].min, m.servos[1].min);
  assert.equal(sim.model.servos[1].faultState, undefined);
  assert.equal(sim.plantModel.servos[1].faultState, 'jammed');
  assert.ok(!sim.ctrl.events.some((e) => e.type === 'fault'));
  sim.reset();
  assert.equal(sim.plantModel.servos[1].faultState, undefined);
  assert.ok(!sim.faults[0].fired);
});

test('servo-slow (tilt-2p2 right nacelle, rate × 0.25 from the hover): achieved tilt rate ≤ 0.25 × the nominal rate; time trigger at t', () => {
  const m = model('tilt-2p2');
  const k = 0.25, j = 4, rate = m.servos[j].rate;
  const sim = new Simulator(m, { env: CALM, missionType: 'transition-test', missionOpts: { cruiseSpeed: 17, cruiseTime: 10, takeoffAlt: 20 }, faults: [{ servo: j, kind: 'servo-slow', rateFrac: k, at: { t: 9.999 } }] });
  sim.start();
  let maxRate = 0, maxRateNom = 0, prev = sim.state.servo[j], lagMax = 0;
  while (!sim.finished && !sim.crashed && sim.state.t < 60 && sim.ctrl.mode !== 'fw') {
    sim.stepOnce();
    const r = Math.abs(sim.state.servo[j] - prev) / sim.opts.dt; prev = sim.state.servo[j];
    if (sim.faults[0].fired && sim.state.t > sim.faults[0].tFail + 1e-9) { maxRate = Math.max(maxRate, r); lagMax = Math.max(lagMax, Math.abs(sim.cmd.servoCmd[j] - sim.state.servo[j])); }
    else maxRateNom = Math.max(maxRateNom, r);
  }
  const f = sim.faults[0];
  assert.ok(f.fired && f.tFail >= 9.999 - 1e-9 && f.tFail < 9.999 + 0.0021, `time trigger at ${f.tFail}`);
  assert.ok(maxRate <= k * rate * (1 + 1e-9), `achieved ${(maxRate / DEG).toFixed(1)}°/s vs limit ${(k * rate / DEG).toFixed(1)}°/s`);
  assert.ok(maxRate > 0.9 * k * rate, 'the front transition drives the slowed nacelle at its (reduced) limit');
  assert.ok(lagMax > 5 * DEG, `commanded − achieved tilt up to ${(lagMax / DEG).toFixed(1)}°`);
  // the other nacelle is healthy
  assert.equal(sim.plantModel.servos[5].rate, rate);
});

test('servo-float: zero-hinge-moment target −r·ᾱ/gain from the strip flow (unit); a disconnected aileron trails at it in cruise whatever the command', () => {
  const m = model('quadplane');
  // unit: synthetic strip evaluation, α = 4° at q = 100 Pa on every strip
  const ev = { surfaces: m.surfaces.map((sf) => ({ strips: sf.strips.map(() => ({ alpha: 4 * DEG, q: 100 })) })) };
  const g = m.surfaces.find((sf) => (sf.flaps || []).some((fl) => fl.servo === 0)).flaps.find((fl) => fl.servo === 0).gain ?? 1;
  assert.ok(Math.abs(floatServoTarget(m, 0, ev, 0.5) - (-0.5 * 4 * DEG) / g) < 1e-12);
  assert.ok(Math.abs(floatServoTarget(m, 0, ev, 0.3) - (-0.3 * 4 * DEG) / g) < 1e-12);
  // low dynamic pressure: friction holds the surface
  const evLow = { surfaces: m.surfaces.map((sf) => ({ strips: sf.strips.map(() => ({ alpha: 4 * DEG, q: 5 })) })) };
  assert.equal(floatServoTarget(m, 0, evLow), null);
  // large α: clamped to the travel
  const evHi = { surfaces: m.surfaces.map((sf) => ({ strips: sf.strips.map(() => ({ alpha: 80 * DEG, q: 100 })) })) };
  assert.equal(floatServoTarget(m, 0, evHi, 0.5), g > 0 ? m.servos[0].min : m.servos[0].max);
  // in flight
  const sim = new Simulator(m, { env: CALM, missionType: 'transition-test', missionOpts: { cruiseSpeed: 17, cruiseTime: 20, takeoffAlt: 20 }, faults: [{ servo: 0, kind: 'servo-float', at: { phase: 'cruise', after: 3 } }] });
  sim.start();
  const samples = [];
  while (!sim.finished && !sim.crashed && sim.state.t < 200 && !(sim.curPhase && sim.curPhase.name === 'back')) {
    sim.stepOnce();
    const f = sim.faults[0];
    if (f.fired && sim.state.t > f.tFail + 1 && sim.ctrl.mode === 'fw' && sim.stepCount % 2 === 1) samples.push({ pos: sim.state.servo[0], tgt: f.floatTarget, cmd: sim.cmd.servoCmd[0], ev: sim.lastEval });
  }
  assert.ok(samples.length > 500);
  for (const x of samples) assert.ok(Math.abs(x.pos - x.tgt) < 0.5 * DEG, `floating aileron ${(x.pos / DEG).toFixed(2)}° vs target ${(x.tgt / DEG).toFixed(2)}°`);
  // the target is the trail angle of the local flow: ≈ −0.5 × the wing strip AoA (2–6° in cruise)
  const last = samples[samples.length - 1];
  const wing = m.surfaces.findIndex((sf) => (sf.flaps || []).some((fl) => fl.servo === 0));
  const fl = m.surfaces[wing].flaps.find((x) => x.servo === 0);
  const aMean = fl.strips.reduce((a, i) => a + last.ev.surfaces[wing].strips[i].alpha, 0) / fl.strips.length;
  assert.ok(Math.abs(last.tgt - (-0.5 * aMean) / (fl.gain ?? 1)) < 0.2 * DEG, `target ${(last.tgt / DEG).toFixed(2)}° vs −r ᾱ ${(-0.5 * aMean / DEG).toFixed(2)}°`);
  assert.ok(samples.some((x) => Math.abs(x.cmd - x.pos) > 1 * DEG), 'the command no longer moves the surface');
  const s = sim.summary();
  assert.ok(s.faults[0].kind === 'servo-float' && s.faults[0].floatRatio === 0.5 && Number.isFinite(s.faults[0].floatTargetDeg));
});

test('a servo fault that never fires leaves the run bit-identical to the fault-free run', () => {
  const m = model('quadplane');
  const o = { env: CALM, missionType: 'hover-gust', sensors: 'realistic', missionOpts: { hoverTime: 2, takeoffAlt: 8 }, maxTime: 60 };
  const a = runMission(m, o).summary;
  for (const fault of [{ servo: 0, kind: 'servo-jam', at: { t: 1e6 } }, { servo: 2, kind: 'servo-float', at: { phase: 'cruise' } }, { servo: 1, kind: 'servo-slow', rateFrac: 0.1, at: { t: 1e6 } }]) {
    const b = runMission(m, { ...o, faults: [fault] }).summary;
    assert.ok(a.finished && b.finished);
    assert.equal(b.totalWh, a.totalWh, fault.kind);
    assert.equal(b.simTime, a.simTime);
    assert.deepEqual(b.touchdown, a.touchdown);
    assert.equal(b.faults[0].fired, false);
    assert.equal(b.faults[0].tFail, null);
    assert.equal(b.faults[0].maxCmdErrDeg, null);
  }
});
