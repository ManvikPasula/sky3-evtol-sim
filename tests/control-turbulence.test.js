// Turbulence-aware back transition (controller.js _turbUpdate / _turbMargin): measured-signal vertical-gust intensity
// estimate in FW, the α margin it produces, and its restriction to vehicle types whose rotor lift is independent of the
// wing attitude.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator, runMission } from '../src/sim/simulator.js';
import { DEG } from '../src/core/math.js';
import { DEFAULT_TRANSITION } from '../src/control/vtol.js';

const CALM = { tempC: 15, elevation: 0, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };

test('turbulence margin: K σ_ŵ / V capped, only for lift-rotor and tilt-rotor types, zero before any FW estimate', () => {
  const tr = DEFAULT_TRANSITION;
  assert.equal(tr.turbAlphaK, 2);
  const mk = (id) => new Simulator(buildVehicle(getPreset(id)), { env: CALM, sensors: 'ideal' }).ctrl;
  for (const id of ['quadplane', 'tilt-2p2', 'osprey', 'tilt-tri', 'tilt-quad']) {
    const c = mk(id);
    assert.equal(c._turbMargin(14), 0, `${id}: no estimate yet`);
    c.turb.var = 0.6 ** 2; c.turb.n = 100;
    assert.ok(Math.abs(c._turbMargin(16) - 2 * 0.6 / 16) < 1e-12, id);
    assert.ok(Math.abs(c._turbMargin(10) - tr.turbAlphaMaxDeg * DEG) < 1e-12, `${id}: capped`);
  }
  for (const id of ['tailsitter-quad', 'tiltwing-tandem']) {
    const c = mk(id);
    c.turb.var = 0.6 ** 2; c.turb.n = 100;
    assert.equal(c._turbMargin(14), 0, `${id}: no margin (rotor lift only via pitch-up / wing tilt)`);
  }
});

test('turbulence estimate: σ_ŵ from the wing lift response is ≈ the Dryden σ_w in 6.5 m/s turbulence and small in calm air', () => {
  const model = buildVehicle(getPreset('quadplane'));
  const run = (env) => runMission(model, { env, missionType: 'transition-test', sensors: 'realistic', missionOpts: { cruiseSpeed: model.control.cruiseSpeed, cruiseTime: 25 }, maxTime: 250 }).summary;
  const turb = run({ tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'auto', gusts: [], seed: 12 } });
  const calm = run(CALM);
  // MIL-F-8785C low-altitude model at 30 m with W20 = 6.5 m/s: σ_w = 0.1·W20 ≈ 0.65 m/s
  assert.ok(turb.backTurb && turb.backTurb.sigmaW > 0.3 && turb.backTurb.sigmaW < 0.9, `turbulent σ_ŵ ${turb.backTurb?.sigmaW}`);
  assert.ok(turb.backTurb.marginDeg > 1 && turb.backTurb.marginDeg <= DEFAULT_TRANSITION.turbAlphaMaxDeg + 1e-9, `margin ${turb.backTurb.marginDeg}°`);
  // calm air: the estimator's floor (IMU/RPM noise through the lift-based AoA, TECS settling after FW entry) is
  // 0.05–0.15 m/s over the presets — a conservative ≤ 1° residual margin, well below the turbulent values
  assert.ok(calm.backTurb && calm.backTurb.sigmaW < 0.2 && calm.backTurb.sigmaW < turb.backTurb.sigmaW / 3, `calm σ_ŵ ${calm.backTurb?.sigmaW}`);
  assert.ok(calm.backTurb.marginDeg < 1.5, `calm margin ${calm.backTurb.marginDeg}°`);
  // steady cruise power: energy-corrected in calm air only (gust work is not propulsive work); the window mean otherwise
  assert.equal(turb.cruiseSteadyPowerW, turb.cruiseSteadyPowerRawW);
  assert.notEqual(calm.cruiseSteadyPowerW, calm.cruiseSteadyPowerRawW);
});
