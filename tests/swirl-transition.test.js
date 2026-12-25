// Regression (E10 slipstream swirl, placement study): an edgewise rotor spinning up or down through the BEMT table edge must
// not produce an unbounded swirl. The flown swirl-on campaign runs (G5 / G6) diverged in the back transition: a rear lift rotor
// at 16 m/s edgewise flow and Ω ≈ 68–70 rad/s (μ ≈ 0.9, the table edge: table weight → 0, so vi → 0) kept its stopped-blade
// torque (≈ 0.9 mN·m) while the swirl normalisation divided by the AXIAL mass-flux velocity max(0, V·a) + vi = vi. The swirl
// coefficient went 0 → ∞ (v_θ up to 5.6 km/s at the fin 0.48 m behind the rotor), the fin load reached 121 g at the control
// rate and the vehicle tumbled. The E10 definition normalises with U = V + 2v_i, V the free-stream speed, which an edgewise
// rotor also has: the swirl is then bounded by the angular momentum the free stream can carry.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { createPhysics } from '../src/physics/model.js';
import { rotorWashInto, packRotorWash, rotorWashPackedInto } from '../src/physics/rotor.js';
import { DEG } from '../src/core/math.js';

const ENV = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: null };
const withSwirl = (p, on) => { p.aero = { ...(p.aero || {}), slipstreamSwirl: on }; return p; };

// back-transition state of the failed reference run (G5 17 m/s, t ≈ 91.45 s): airspeed 15.9 m/s, α 5.8°, β −2.4°, tilt rotors
// at 62° and 264 rad/s, both lift rotors spinning up through the table edge (level attitude: body axes = NED)
function backTransition(ph, m, omegaLift, alphaDeg = 5.8, betaDeg = -2.4) {
  const rotorW = m.rotors.map((r) => (r.tiltServo >= 0 ? 264 : omegaLift));
  const servo = Float64Array.from(m.servos.map((s) => (s.kind === 'tilt' ? 62 * DEG : 0)));
  const V = 15.9, a = alphaDeg * DEG, b = betaDeg * DEG;
  const vel = [V * Math.cos(a) * Math.cos(b), V * Math.sin(b), V * Math.sin(a) * Math.cos(b)];
  const st = ph.initialState({ pos: [0, 0, -30], vel, rotorW, servo });
  return ph.evaluate(st, { rotorOmegaCmd: Float64Array.from(rotorW), servoCmd: servo }, ENV);
}

/** Largest swirl velocity (wash with swirl − without) over a grid of points downstream of rotor i and over every strip. */
function maxSwirl(ev, m, i) {
  const rs = ev.rotorStates, s = rs[i];
  let vmax = 0;
  const probe = (p, sw) => {
    const a = rotorWashInto(rs, p, null, [0, 0, 0], sw), b = rotorWashInto(rs, p, null, [0, 0, 0]);
    vmax = Math.max(vmax, Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]));
  };
  // grid: along the wake direction (0.1 … 7 R), across the footprint (0.25 … 0.95 R) in the disk plane
  const a = s.axis, w = s.wakeDir;
  const u = Math.abs(a[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const e1 = [a[1] * u[2] - a[2] * u[1], a[2] * u[0] - a[0] * u[2], a[0] * u[1] - a[1] * u[0]];
  const n1 = Math.hypot(...e1); for (let k = 0; k < 3; k++) e1[k] /= n1;
  const e2 = [a[1] * e1[2] - a[2] * e1[1], a[2] * e1[0] - a[0] * e1[2], a[0] * e1[1] - a[1] * e1[0]];
  for (const dR of [0.1, 0.5, 1, 2, 4, 7]) {
    for (const xR of [0.25, 0.4, 0.55, 0.7, 0.85, 0.95]) {
      for (const ph of [0, 1, 2, 3, 4, 5, 6, 7]) {
        const c = Math.cos((ph * Math.PI) / 4), sn = Math.sin((ph * Math.PI) / 4);
        const p = [0, 1, 2].map((k) => s.hub[k] + dR * s.R * w[k] + xR * s.R * (c * e1[k] + sn * e2[k]));
        probe(p, true);
      }
    }
  }
  // the vehicle's own lifting-surface strips (span-averaged, as the plant evaluates them)
  for (const surf of m.surfaces) {
    for (const st of surf.strips) probe(st.pos, true);
  }
  return vmax;
}

test('E10 swirl: an edgewise lift rotor crossing the BEMT table edge gives a bounded, continuous swirl', () => {
  const m = buildVehicle(withSwirl(getPreset('tilt-2p2'), true)), ph = createPhysics(m);
  const lift = m.rotors.map((r, i) => (r.tiltServo >= 0 ? -1 : i)).filter((i) => i >= 0);
  assert.equal(lift.length, 2);
  let prev = null, worst = 0, worstAt = null, crossed = false;
  for (let om = 60; om <= 120 + 1e-9; om += 0.25) {
    const ev = backTransition(ph, m, om);
    for (const i of lift) {
      const s = ev.rotorStates[i];
      assert.ok(Number.isFinite(s.Q) && s.Q > 0, 'the spinning-up rotor absorbs torque');
      if (s.vi > 0 && s.vi < 0.05) crossed = true;   // inside the singular band of the old normalisation
      const v = maxSwirl(ev, m, i);
      if (v > worst) { worst = v; worstAt = om; }
      // physical bound: with the free stream carrying the torque (U = V + 2vi), the peak v_θ of the definition at Ω 120 rad/s
      // (Q 0.037 N·m, V 15.9 m/s) is ≈ 0.29 m/s; 0.5 m/s is 10⁴ below the diverged runs (5.5 km/s at Ω 69.25 rad/s)
      assert.ok(v < 0.5, `swirl ${v.toFixed(3)} m/s behind ${m.rotors[i].name} at Ω ${om} rad/s (vi ${s.vi.toExponential(2)} m/s, Q ${s.Q.toExponential(2)} N·m)`);
    }
    // continuity of the whole-vehicle load through the table edge: no jump between 0.25 rad/s neighbours
    const F = Array.from(ev.Fbody), M = Array.from(ev.Mbody);
    if (prev) {
      const dF = Math.hypot(...F.map((v, k) => v - prev.F[k])), dM = Math.hypot(...M.map((v, k) => v - prev.M[k]));
      assert.ok(dF < 1 && dM < 0.5, `load jump at Ω ${om}: |ΔF| ${dF.toFixed(3)} N, |ΔM| ${dM.toFixed(3)} N·m`);
    }
    prev = { F, M };
  }
  assert.ok(crossed, 'the sweep passes through vi → 0+ (table edge)');
  assert.ok(worst > 0, `some swirl is present (max ${worst} m/s at Ω ${worstAt})`);
});

test('E10 swirl: whole-vehicle swirl increment bounded in the back-transition state (plant evaluation, swirl on vs off)', () => {
  const on = buildVehicle(withSwirl(getPreset('tilt-2p2'), true)), off = buildVehicle(withSwirl(getPreset('tilt-2p2'), false));
  const pOn = createPhysics(on), pOff = createPhysics(off);
  let worst = 0;
  for (const [al, be] of [[5.8, -2.4], [8, 4]]) for (let om = 68; om <= 72 + 1e-9; om += 0.1) {
    const a = backTransition(pOn, on, om, al, be), b = backTransition(pOff, off, om, al, be);
    const dF = Math.hypot(...[0, 1, 2].map((k) => a.Fbody[k] - b.Fbody[k]));
    const dM = Math.hypot(...[0, 1, 2].map((k) => a.Mbody[k] - b.Mbody[k]));
    // the swirl of the two lightly loaded 62°-tilted props on the wing is a few mN; the lift rotors' own swirl must not add
    // more than a fraction of a newton (before the fix: 71 N / 56 N·m at Ω 69.3 rad/s, 1.8 kN at α 8°, β 4°)
    worst = Math.max(worst, dF);
    assert.ok(dF < 1 && dM < 0.5, `Ω ${om.toFixed(1)} rad/s, α ${al}°, β ${be}°: swirl changes the vehicle load by |ΔF| ${dF.toFixed(3)} N, |ΔM| ${dM.toFixed(3)} N·m`);
    for (let k = 0; k < 3; k++) assert.ok(Number.isFinite(a.Fbody[k]) && Number.isFinite(a.Mbody[k]));
    // the packed field the plant uses agrees with the unpacked one
    const P = packRotorWash(a.rotorStates);
    for (const surf of on.surfaces) for (const st of surf.strips) {
      const u = rotorWashInto(a.rotorStates, st.pos, null, [0, 0, 0], true), k = rotorWashPackedInto(P, st.pos, null, [0, 0, 0], true);
      for (let j = 0; j < 3; j++) assert.ok(Math.abs(u[j] - k[j]) <= 1e-12 * (1 + Math.abs(u[j])), 'packed ≡ unpacked');
    }
  }
  assert.ok(worst > 1e-4, `the swirl is still there (max |ΔF| ${worst.toExponential(2)} N; the lightly loaded 62° props give ≈ 5 mN)`);
});
