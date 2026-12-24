// Controller follow-ups of the physics audit:
//   D-G7  wind-estimate reset handling (PX4 convention): SensorModel publishes a reset counter and the ŵ jump of the first
//         airspeed fusion; the controller shifts its air-velocity filter states by the delta, so the re-estimate does not
//         reach the guidance as a filtered step (A/B switch c.windResetHandling = false).
//   D-G17 flap-aware wing-stall reference: the controller's α protections use the plant's flap-dependent stall angle
//         (aero.js flapStallAlpha = the attached-flow window edge of liftingSurfaceCoeffs) at the measured flap positions.
// ≈ 2 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { SensorModel, Simulator, resolveSensorConfig } from '../src/sim/simulator.js';
import { flapStallAlpha, liftingSurfaceCoeffs, BLEND_M } from '../src/physics/aero.js';
import { qRotateInv } from '../src/core/math.js';

const DEG = Math.PI / 180;
const CALM = { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } };

test('D-G7: the first airspeed fusion is published as a wind reset (counter + ŵ delta)', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const sim = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 1 });
  const cfg = resolveSensorConfig({ profile: 'realistic', navAttSigmaDeg: 0, navYawSigmaDeg: 0, navPosSigmaH: 0, navPosSigmaV: 0, navVelSigma: 0, airspeedScaleSigma: 0, airspeedNoise: 0, delaySteps: 0 });
  const sm = new SensorModel(m, cfg, 250, 1);
  const V = 1.3 * m.derived.vStall, w = [0, 6.5, 0];
  // level flight north at airspeed V in a wind from the west (towards +E): ground velocity = air velocity + wind
  const st = { ...sim.state, vel: [V, w[1], 0] };
  const evSlow = { ...sim.lastEval, airspeed: 2, airVelBody: [2, 0, 0] };
  const evFast = { ...sim.lastEval, airspeed: V, airVelBody: [V, 0, 0] };
  const p0 = sm.measure(st, evSlow, sim.envNow);
  assert.equal(p0.windValid, false);
  assert.equal(p0.windResetCounter, 0);
  const p1 = sm.measure(st, evFast, sim.envNow);
  assert.equal(p1.windValid, true);
  assert.equal(p1.windResetCounter, 1);
  assert.ok(Math.abs(p1.windResetDelta[1] - 6.5) < 1e-6 && Math.abs(p1.windResetDelta[0]) < 1e-6, JSON.stringify(p1.windResetDelta));
  const p2 = sm.measure(st, evFast, sim.envNow);
  assert.equal(p2.windResetCounter, 1, 'subsequent fusions are updates, not resets');
});

test('D-G7: the controller shifts its air-velocity filters by the reset delta (no filtered transient of ŵ)', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const run = (handling) => {
    const sim = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 1 });
    const c = sim.ctrl;
    c.c = { ...c.c, windResetHandling: handling };
    const q = sim.state.q, vel = [14, 6.5, 0], dW = [0, 6.5, 0];
    const pk = (wEst, count) => ({ q, vel, t: 1, airspeed: 14, windResetCounter: count, windResetDelta: count ? dW : null,
      airVelBody: qRotateInv(q, [vel[0] - wEst[0], vel[1] - wEst[1], vel[2] - wEst[2]]) });
    // settle on the pre-reset estimate ŵ = 0, then the reset packet
    for (let k = 0; k < 50; k++) { const s = pk([0, 0, 0], 0); c._windResetHandler(s); c._airData(0.004, s); }
    const s1 = pk(dW, 1);
    c._windResetHandler(s1);
    return c._airData(0.004, s1).windNED;
  };
  const on = run(undefined), off = run(false);
  assert.ok(Math.abs(on[1] - 6.5) < 1e-9, `handling on: controller wind ${on[1]} m/s right after the reset`);
  assert.ok(off[1] < 1.0, `legacy: filtered transient (${off[1]} m/s one tick after the reset)`);
});

test('D-G17: flapStallAlpha is the plant blend edge; the controller stall reference follows the measured flaperons', () => {
  const m = buildVehicle(getPreset('tiltwing-tandem'));
  const wing = m.surfaces.find((s) => s.group === 'wing' && s.flaps && s.flaps.length);
  const fl = wing.flaps[0], tau = fl.tau;
  for (const dDeg of [5, 15, 25]) {
    const dE = tau * dDeg * DEG;
    const aP = flapStallAlpha(wing, dE, tau);
    assert.ok(aP < wing.airfoil.alphaStall, `TE-down ${dDeg}° lowers the stall angle`);
    // at α = the shifted α0⁺ the positive-stall sigmoid of the plant blend is exactly at its midpoint
    const c = liftingSurfaceCoeffs(aP, dE, wing, tau);
    const Mb = wing.airfoil.blendM > 0 ? wing.airfoil.blendM : BLEND_M;
    const a0n = wing.airfoil.alphaStallNeg > 0 ? wing.airfoil.alphaStallNeg : wing.airfoil.alphaStall;
    const shift = wing.airfoil.alphaStall - aP;
    const neg = 1 / (1 + Math.exp(-Mb * (aP + a0n + shift)));
    assert.ok(Math.abs(c.att0 - 0.5 * neg) < 1e-9, `att0 ${c.att0} at the flapped stall edge`);
  }
  assert.equal(flapStallAlpha(wing, 0, tau), wing.airfoil.alphaStall);
  assert.equal(flapStallAlpha({ ...wing, flapStall: false }, tau * 20 * DEG, tau), wing.airfoil.alphaStall);
  // controller: clean reference without flap, lowered by the plant shift with TE-down flaperons, unchanged by TE-up
  const sim = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 1 });
  const c = sim.ctrl;
  const servo = Float64Array.from(sim.state.servo);
  const at = (deflDeg) => {
    servo.fill(0);
    for (const s of m.surfaces) if (s.group === 'wing' || s.group === 'rearwing') for (const f of s.flaps || []) servo[f.servo] = deflDeg * DEG / (f.gain ?? 1);
    c._waServo = servo; c._waTick = (c._waTick || 0) + 1;
    return c._wingAlpha();
  };
  const clean = at(0).alphaLim;
  assert.equal(clean, at(0).alphaLimClean);
  const dn = at(15).alphaLim, up = at(-15).alphaLim;
  const exp = Math.min(...m.surfaces.filter((s) => (s.group === 'wing' || s.group === 'rearwing') && s.flaps && s.flaps.length)
    .map((s) => flapStallAlpha(s, s.flaps[0].tau * 15 * DEG, s.flaps[0].tau) - (s.incidence || 0) - 3 * DEG));
  assert.ok(Math.abs(dn - Math.min(clean, exp)) < 1e-12, `TE-down: ${dn / DEG}° vs ${exp / DEG}°`);
  assert.ok(dn < clean - 1 * DEG, `15° flaperon lowers the reference by ${(clean - dn) / DEG}°`);
  assert.equal(up, clean, 'TE-up flaperons do not lower the positive stall reference');
});
