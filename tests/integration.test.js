// Closed-loop integration tests: full 6-DOF missions with the realistic sensor model (IMU noise + vibration,
// ESC RPM telemetry, pitot noise, 1-sample transport delay). Total ≈ 20–30 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission, Simulator, SensorModel, resolveSensorConfig } from '../src/sim/simulator.js';
import { makeTrimContext, trimHover } from '../src/analysis/trim.js';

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
  });
}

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

test('sensor model (realistic): pitot reads body-x flow only (0 in reverse flow); nav air velocity uses a lagged wind estimate', () => {
  const model = buildVehicle(getPreset('tilt-2p2'));
  const cfg = resolveSensorConfig({ profile: 'realistic', airspeedNoise: 0, gyroNoiseDensity: 0, accelNoiseDensity: 0, vibration: 0, delaySteps: 0 });
  const sm = new SensorModel(model, cfg, 250, 1);
  const s = { t: 0, pos: [0, 0, -30], vel: [0, 0, 0], q: [1, 0, 0, 0], omega: [0, 0, 0], rotorW: new Float64Array(model.rotors.length), servo: new Float64Array(model.servos.length) };
  // hovering tail-into an 8 m/s wind (air moving along +x body = reverse flow over the airframe)
  const ev = { specificForce: [0, 0, -9.81], airspeed: 8, airVelBody: [-8, 0, 0], gear: { touching: false }, Vbatt: 22 };
  const env = { rho: 1.225, windNED: [8, 0, 0] };
  const p0 = sm.measure(s, ev, env);
  assert.equal(p0.airspeed, 0, 'pitot cannot read reverse flow');
  // the wind estimate starts unknown and converges with τ = windEstTau: after one sample it is ≪ the true wind,
  // so the controller does NOT see instantaneous turbulence through the air-velocity vector
  assert.ok(Math.abs(p0.windNED[0]) < 0.1, `first wind estimate ${p0.windNED[0]}`);
  let p = p0;
  for (let k = 0; k < 250 * 3 * cfg.windEstTau; k++) p = sm.measure(s, ev, env);
  assert.ok(Math.abs(p.windNED[0] - 8) < 0.5, `wind estimate after 3τ: ${p.windNED[0]}`);
  assert.ok(Math.abs(p.airVelBody[0] + 8) < 0.5, 'nav air velocity = v − ŵ');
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
