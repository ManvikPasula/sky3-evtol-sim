// Tilt-range prop clearance (physics-audit follow-up, placement plan F7): the builder sweeps every tilting rotor over its servo
// travel (tiltClearanceSweep), SKY3-012 / propClearance.ok fail on a strike inside the limits, every preset's tilt limits lie
// inside the strike-free range (TILT-RANGE RULE, 10 mm disc margin), and the simulator logs the time any tilt servo spends
// beyond its strike angle as an operational-limit violation ('prop-strike'). ≈ 2 s wall.
import test from 'node:test';
import assert from 'node:assert/strict';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle, tiltClearanceSweep, TILT_STRIKE_MARGIN } from '../src/vehicle/builder.js';
import { Simulator, resultChecks, resultStatus, RESULT_LIMITS } from '../src/sim/simulator.js';
import { checkRequirements } from '../src/analysis/requirements.js';

const DEG = Math.PI / 180;
const CALM = { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } };

/** tilt-2p2 with its front-rotor tilt limit widened back to the pre-rule −20° (the placement plan's F7 case). */
function tilt2p2Wide() {
  const p = structuredClone(getPreset('tilt-2p2'));
  p.rotors.tilt.tilt.min = -20 * DEG;
  return buildVehicle(p);
}

test('every preset: tilt limits inside the strike-free range (10 mm rule), SKY3-012 passes', () => {
  assert.equal(TILT_STRIKE_MARGIN, 0.010);
  for (const p of PRESETS) {
    const m = buildVehicle(p);
    const pc = m.derived.propClearance;
    assert.ok(pc.tilt, `${p.id}: tilt sweep present`);
    assert.equal(pc.tilt.ok, true, `${p.id}: ${pc.note}`);
    for (const s of pc.tilt.servos) {
      const sv = m.servos[s.servo];
      assert.ok(s.strikeFreeRange[0] <= sv.min / DEG + 1e-9 && s.strikeFreeRange[1] >= sv.max / DEG - 1e-9, `${p.id} ${s.name}: limits [${sv.min / DEG}, ${sv.max / DEG}] inside strike-free ${s.strikeFreeRange}`);
      assert.ok(s.minClearance == null || s.minClearance >= TILT_STRIKE_MARGIN, `${p.id} ${s.name}: swept minimum ${s.minClearance}`);
    }
    // every tilt servo of a tilting rotor is swept
    const tiltRotorServos = new Set(m.rotors.filter((r) => r.tiltServo != null && r.tiltServo >= 0).map((r) => r.tiltServo));
    for (const j of tiltRotorServos) assert.ok(pc.tilt.servos.some((s) => s.servo === j), `${p.id}: servo ${j} swept`);
  }
});

test('tilt-2p2 at −20°: strike −16° / contact −19° found, strike-free [−15°, 100°], SKY3-012 fails', () => {
  const m = tilt2p2Wide();
  const t = tiltClearanceSweep(m);
  assert.equal(t.ok, false);
  assert.equal(t.stepDeg, 0.5);
  const fr = t.servos.filter((s) => /tilt-tilt/.test(s.name));
  assert.equal(fr.length, 2);
  for (const s of fr) {
    assert.equal(s.strikeBackDeg, -16);
    assert.equal(s.contactBackDeg, -19);
    assert.deepEqual(s.strikeFreeRange, [-15, 100]);
    assert.equal(s.ok, false);
  }
  // mirror symmetry of the two pods
  assert.equal(fr[0].strikeBackDeg, fr[1].strikeBackDeg);
  // a wider margin moves the strike angle towards hover, never away (monotone in the margin)
  const t30 = tiltClearanceSweep(m, { marginM: 0.03 });
  assert.ok(t30.servos[0].strikeBackDeg >= -16);
  // extended sweep beyond the limits still finds the same strike, and an aggregated propClearance.ok = false
  assert.equal(m.derived.propClearance.ok, false);
  assert.match(m.derived.propClearance.note, /TILT-RANGE PROP STRIKE/);
  const r = checkRequirements(m).find((x) => x.id === 'SKY3-012');
  assert.equal(r.status, 'fail');
  assert.match(r.title, /tilt range/);
  assert.equal(checkRequirements(buildVehicle(getPreset('tilt-2p2'))).find((x) => x.id === 'SKY3-012').status, 'pass');
});

test('simulator logs time beyond the strike angle; prop-strike is an operational-limit violation', () => {
  assert.equal(RESULT_LIMITS.propStrikeS, 0);
  const m = tilt2p2Wide();
  const sim = new Simulator(m, { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 1 });
  const js = m.derived.propClearance.tilt.servos.filter((s) => s.strikeBackDeg != null).map((s) => s.servo);
  assert.equal(js.length, 2);
  for (const j of js) sim.state.servo[j] = -18.5 * DEG;   // beyond the strike angle, before contact
  sim.step(0.02);
  const ps = sim.summary().limitExposure.propStrike;
  assert.ok(ps.timeBeyondStrikeS > 0.005, `strike time ${ps.timeBeyondStrikeS}`);
  assert.equal(ps.timeBeyondContactS, 0);
  assert.ok(ps.servos.every((x) => x.minDeg < -16));
  const chk = resultChecks(sim.summary(), RESULT_LIMITS, { mission: false });
  const c = chk.find((x) => x.name === 'prop-strike');
  assert.ok(c && !c.ok && c.category === 'operational-limit');
  assert.equal(resultStatus(chk).status, 'operational-limit-violation');
  // the clipped preset can never reach its strike angle (servo travel inside the strike-free range): no exposure
  const sim2 = new Simulator(buildVehicle(getPreset('tilt-2p2')), { env: CALM, sensors: 'ideal', missionType: 'manual', seed: 1 });
  sim2.step(0.02);
  const ps2 = sim2.summary().limitExposure.propStrike;
  assert.equal(ps2.timeBeyondStrikeS, 0);
  assert.ok(ps2.servos.every((x) => x.strikeBackDeg == null));
});
