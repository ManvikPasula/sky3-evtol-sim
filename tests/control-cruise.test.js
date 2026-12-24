// Cruise speed / steady-power fidelity: pitot flow-angle response (src/sim/simulator.js pitotReading), TECS airspeed-rate
// bias rejection (controller.js _fwOut complementary filter) and the energy-corrected steady cruise power.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission, pitotReading } from '../src/sim/simulator.js';
import { makeTrimContext, fwTrim } from '../src/analysis/trim.js';
import { DEG } from '../src/core/math.js';

const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
// realistic IMU/RPM/pitot noise and delay, but no estimator errors and no pitot scale error unless a test adds them
const NO_NAV = { profile: 'realistic', navAttSigmaDeg: 0, navYawSigmaDeg: 0, navPosSigmaH: 0, navPosSigmaV: 0, navVelSigma: 0, airspeedScaleSigma: 0 };

test('pitot flow-angle response: flat to ±15°, falls off beyond, 0 at 90° and in reverse flow', () => {
  const at = (deg, V = 20) => pitotReading([V * Math.cos(deg * DEG), 0, V * Math.sin(deg * DEG)], V) / V;
  assert.equal(at(0), 1);
  assert.ok(at(6) > 0.9999, `6°: ${at(6)}`);        // a tailsitter's cruise AoA: no visible error (cos 6° = 0.9945)
  assert.ok(at(15) > 0.997 && at(15) < 1, `15°: ${at(15)}`);
  assert.ok(Math.abs(at(30) - 0.9665) < 0.002, `30°: ${at(30)}`);
  assert.ok(Math.abs(at(60) - 0.625) < 0.002, `60°: ${at(60)}`);
  assert.ok(Math.abs(at(90)) < 1e-12, `90°: ${at(90)}`);
  assert.equal(at(120), 0);
  assert.equal(pitotReading([-8, 0, 0], 8), 0, 'reverse flow');
  assert.equal(pitotReading([0, 0, 0], 0), 0);
  // monotonic in the flow angle
  let prev = 2;
  for (let d = 0; d <= 90; d += 1) { const v = at(d); assert.ok(v <= prev + 1e-12, `monotonic at ${d}°`); prev = v; }
});

test('TECS: a 1° navigation pitch bias does not offset the cruise airspeed; steady cruise power matches trim within 0.5 %', () => {
  // Without the complementary airspeed filter, the biased accelerometer-based airspeed rate (b = −g·δθ = −0.17 m/s²)
  // made the rate-only TECS settle at V_sp − b/K_V ≈ V_sp + 0.86 m/s (+5 %).
  const model = buildVehicle(getPreset('quadplane'));
  const Vsp = model.control.cruiseSpeed;
  const { summary: s, sim } = runMission(model, {
    env: CALM, missionType: 'transition-test', sensors: NO_NAV, plant: { navAttBiasDeg: [0, 1, 0] },
    missionOpts: { cruiseSpeed: Vsp, cruiseTime: 60 }, maxTime: 300,
  });
  assert.ok(s.finished && !s.crashed);
  const cr = s.phases.filter((p) => p.name === 'cruise').reduce((a, p) => (p.duration > a.duration ? p : a));
  const lg = sim.log.filter((f) => f.t >= cr.t0 + cr.duration / 2 && f.t <= cr.t1);
  const mean = (fn) => lg.reduce((a, f) => a + fn(f), 0) / lg.length;
  const V = mean((f) => f.airspeed), soc = mean((f) => f.soc), alt = mean((f) => f.alt);
  assert.ok(Math.abs(V / Vsp - 1) < 0.005, `true airspeed ${V.toFixed(3)} m/s for a ${Vsp} m/s setpoint`);
  // flown (energy-corrected window mean) vs trimmed power at the flown airspeed, altitude and state of charge
  const tr = fwTrim(makeTrimContext(model, { tempC: 15, heightAGL: alt, soc }), V);
  assert.ok(tr && tr.feasible);
  assert.ok(Math.abs(s.cruiseSteadyPowerW / tr.Pbus - 1) < 0.005, `flown ${s.cruiseSteadyPowerW.toFixed(1)} W vs trim ${tr.Pbus.toFixed(1)} W`);
  assert.ok(s.cruiseSteadyEtaP > 0.3 && s.cruiseSteadyEtaP < 0.8, `η_p ${s.cruiseSteadyEtaP}`);
  assert.ok(Number.isFinite(s.cruiseSteadyDEdtW) && Number.isFinite(s.cruiseSteadyPowerRawW));
});

test('steady power: the energy correction removes the settling bias of a 30 s cruise (P − Ė/η_p)', () => {
  // The 30 s cruise window (15–30 s after FW entry) still descends from the transition balloon: the bare window mean
  // is low by 1–3 %; the corrected value must be closer to trim than the bare mean, and within 1.5 %.
  const model = buildVehicle(getPreset('tilt-2p2'));
  const { summary: s, sim } = runMission(model, { env: CALM, missionType: 'transition-test', sensors: NO_NAV, missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 30 }, maxTime: 300 });
  const cr = s.phases.filter((p) => p.name === 'cruise').reduce((a, p) => (p.duration > a.duration ? p : a));
  const lg = sim.log.filter((f) => f.t >= cr.t0 + cr.duration / 2 && f.t <= cr.t1);
  const mean = (fn) => lg.reduce((a, f) => a + fn(f), 0) / lg.length;
  const tr = fwTrim(makeTrimContext(model, { tempC: 15, heightAGL: mean((f) => f.alt), soc: mean((f) => f.soc) }), mean((f) => f.airspeed));
  const eRaw = Math.abs(s.cruiseSteadyPowerRawW / tr.Pbus - 1), eCorr = Math.abs(s.cruiseSteadyPowerW / tr.Pbus - 1);
  assert.ok(s.cruiseSteadyDEdtW < 0, `window descends: dE/dt ${s.cruiseSteadyDEdtW}`);
  assert.ok(eCorr < eRaw && eCorr < 0.015, `raw ${(100 * eRaw).toFixed(2)} %, corrected ${(100 * eCorr).toFixed(2)} %`);
});

test('partial-conversion cruise (opt-in control.cruiseTiltDeg): off by default; Osprey at 60° flies the trimmed ≈ 225 W instead of ≈ 295 W', async () => {
  const { Simulator } = await import('../src/sim/simulator.js');
  const { PRESETS } = await import('../src/vehicle/presets.js');
  // OFF in every preset (custom flight software beyond stock PX4/ArduPilot FW mode, SKY3-005)
  for (const p of PRESETS) assert.ok(!(buildVehicle(p).control.cruiseTiltDeg > 0), p.id); // 0 (schema-editable) = airplane mode
  const mk = (id, deg) => { const m = buildVehicle(getPreset(id)); if (deg != null) m.control.cruiseTiltDeg = deg; return new Simulator(m, { env: CALM, sensors: 'ideal' }).ctrl; };
  assert.equal(mk('osprey')._cruiseChi(), 1);
  assert.ok(Math.abs(mk('osprey', 60)._cruiseChi() - 1 / 3) < 1e-9);          // nacelles 30° from vertical
  assert.equal(mk('quadplane', 60)._cruiseChi(), 1, 'no transition tilts');
  assert.equal(mk('tailsitter-quad', 60)._cruiseChi(), 1);
  assert.equal(mk('osprey', 200)._cruiseChi(), 0, 'clamped to the hover pose');
  const model = buildVehicle(getPreset('osprey'));
  model.control.cruiseTiltDeg = 60;
  const { summary: s, sim } = runMission(model, { env: CALM, missionType: 'transition-test', sensors: NO_NAV, missionOpts: { cruiseSpeed: 17, cruiseTime: 40 }, maxTime: 300 });
  assert.ok(s.finished && !s.crashed && !s.events.some((e) => /abort/.test(e.type)), JSON.stringify(s.events.filter((e) => /abort|crash/.test(e.type))));
  const cr = s.phases.filter((p) => p.name === 'cruise').reduce((a, p) => (p.duration > a.duration ? p : a));
  const lg = sim.log.filter((f) => f.t >= cr.t0 + cr.duration / 2 && f.t <= cr.t1);
  const tilt = lg.reduce((a, f) => a + f.tiltDeg[0], 0) / lg.length;
  assert.ok(Math.abs(tilt - 30) < 1, `nacelle angle ${tilt.toFixed(1)}° from vertical`);
  // band moved +5 W by the D-G2 best-estimate parameter set (docs/PARAMETER_SET.md: fully turbulent body C_f +6.5 W,
  // Oswald e 0.82 → 0.87 −2.4 W at this point; 222.6 → 226.7 W). Was 195…225 W.
  assert.ok(s.cruiseSteadyPowerW > 200 && s.cruiseSteadyPowerW < 230, `cruise ${s.cruiseSteadyPowerW.toFixed(1)} W`);
});
