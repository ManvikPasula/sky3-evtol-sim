// Sensor noise stream (audit G6: every standard normal drawn every tick in a fixed order, used only where it applies) and the
// Simulator's initial battery state options (audit G13: initialSoc / packTempC in the constructor and reset()), incl. a
// cold-soaked, low-charge landing. ≈ 15 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { SensorModel, Simulator, runMission, resolveSensorConfig } from '../src/sim/simulator.js';

const CALM = { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } };

test('G6: noise draws do not depend on the state (stopped rotors, AoA-vane gate)', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const sim = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 3 });
  const env = sim.envNow, ev0 = sim.lastEval, nR = m.rotors.length;
  // realistic profile without vibration (whose level depends on the rotor speeds) and with the AoA vane on
  const cfg = resolveSensorConfig({ profile: 'realistic', vibration: 0, aoaVane: true, delaySteps: 0 });
  const A = new SensorModel(m, cfg, 250, 7), B = new SensorModel(m, cfg, 250, 7);
  const spin = { ...sim.state, rotorW: Float64Array.from({ length: nR }, () => 500) };
  const stop = { ...sim.state, rotorW: Float64Array.from({ length: nR }, (_, i) => (i % 2 ? 0 : 500)) };
  const slow = { ...ev0, airspeed: 2, airVelBody: [2, 0, 0.1] }, fast = { ...ev0, airspeed: 12, airVelBody: [12, 0, 0.5] };
  for (let k = 0; k < 50; k++) {
    // A: all rotors spinning, vane gated off (V < 5); B: half the rotors stopped, vane reading
    const a = A.measure(spin, slow, env), b = B.measure(stop, fast, env);
    assert.deepEqual(a.omega, b.omega, `gyro noise identical at tick ${k}`);
    assert.deepEqual(a.specificForce, b.specificForce, `accel noise identical at tick ${k}`);
    assert.equal(a.aoaVane, null);
    assert.ok(Number.isFinite(b.aoaVane));
    for (let i = 0; i < nR; i++) {
      if (stop.rotorW[i] > 0) assert.equal(a.rotorW[i], b.rotorW[i], `RPM noise of a spinning rotor identical (tick ${k}, rotor ${i})`);
      else assert.equal(b.rotorW[i], 0, 'a stopped rotor reads 0');
    }
  }
  // the noise is still noise (not a constant), and the RPM channel uses its own draws
  const C = new SensorModel(m, cfg, 250, 7);
  const g = Array.from({ length: 20 }, () => C.measure(spin, slow, env).omega[0]);
  assert.ok(new Set(g).size === 20);
});

test('G13: initialSoc / packTempC set the plant start state (constructor and reset())', () => {
  const m = buildVehicle(getPreset('quadplane'));
  const sim = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 1, initialSoc: 0.4, packTempC: -10 });
  const C = sim.battery.nominalAh;
  assert.ok(Math.abs(sim.state.usedAh - 0.6 * C) < 1e-12);
  assert.equal(sim.state.battTempC, -10);
  sim.step(0.1);
  const b = sim.summary().battery;
  assert.ok(Math.abs(b.initialSocEc - 0.4) < 1e-12);
  assert.equal(b.initialPackTempC, -10);
  assert.ok(b.chargeUsedAh >= 0 && b.chargeUsedAh < 0.01, `charge drawn in the run only (${b.chargeUsedAh})`);
  assert.equal(sim.summary().provenance.initialSoc, 0.4);
  // reset() keeps the options, reset(opts) replaces them; defaults = full pack at ambient
  sim.reset();
  assert.ok(Math.abs(sim.state.usedAh - 0.6 * C) < 1e-12);
  sim.reset({ initialSoc: 1, packTempC: null });
  assert.equal(sim.state.usedAh, 0);
  assert.ok(Number.isNaN(sim.state.battTempC));   // = ambient at the first step (plant convention)
  const d = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual' });
  assert.equal(d.state.usedAh, 0);
  assert.throws(() => new Simulator(m, { env: CALM, initialSoc: 1.2 }), /initialSoc/);
  assert.throws(() => sim.reset({ initialSoc: -0.1 }), /initialSoc/);
});

test('G13: cold-soaked (−10 °C pack), low-charge (30 %) landing — the pack hits its voltage limits, reported as LIMIT', () => {
  const m = buildVehicle(getPreset('quadplane'));
  const opts = { env: CALM, missionType: 'hover-gust', missionOpts: { hoverTime: 8, takeoffAlt: 10 }, sensors: 'ideal', seed: 1, maxTime: 90 };
  const warm = runMission(m, opts).summary;
  const cold = runMission(m, { ...opts, initialSoc: 0.3, packTempC: -10 }).summary;
  assert.ok(warm.finished && !warm.crashed, 'nominal run finished');
  assert.equal(warm.resultStatus.status, 'ok');
  assert.ok(cold.finished && !cold.crashed, `cold low-charge run finished (${cold.crashReason})`);
  // same mission: the cold, depleted pack (OCV at 30 % + cold internal resistance) sags to the cell floor, where the
  // voltage limiter holds the bus (less current than the warm pack's peak: the power is limited)
  assert.ok(cold.battery.minLoadedV < warm.battery.minLoadedV - 1, `bus ${cold.battery.minLoadedV} vs ${warm.battery.minLoadedV} V`);
  assert.ok(cold.battery.minLoadedCellV <= 2.5 + 1e-6, `min loaded cell ${cold.battery.minLoadedCellV} V`);
  assert.ok(Math.abs(cold.battery.initialSocEc - 0.3) < 1e-9 && cold.battery.finalSocEc < 0.3);
  assert.equal(cold.battery.initialPackTempC, -10);
  assert.ok(cold.battery.packTempEndC > -10 && cold.battery.packTempEndC < 15, 'pack warms from its cold-soak by self-heating, below ambient');
  // landing completes within the touchdown criterion (SKY3-020) ...
  assert.ok(cold.touchdownWorst && cold.touchdownWorst.vz <= 1.5, `touchdown ${cold.touchdownWorst && cold.touchdownWorst.vz}`);
  // ... but breaks the battery's operating limits: an operational-limit violation, not a pass (D-G1)
  assert.equal(cold.resultStatus.status, 'operational-limit-violation');
  const names = cold.resultStatus.reasons.map((r) => r.name);
  assert.ok(names.includes('batt-cutoff') || names.includes('batt-voltage-floor'), names.join(','));
});
