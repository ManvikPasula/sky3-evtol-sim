// E10 slipstream swirl, adversarial review: a FOLDING prop below FOLD_OMEGA in a weak forward axial flow. The fold blend
// scales the unfolded loads T, Q and vi linearly by u = 1 − e (rotor.js rotorCore), so the swirl coefficient, which divides
// the torque by the mass-flux speed, keeps the UNFOLDED value Q/vi while the slipstream U = V + 2vi shrinks with u: the swirl
// grows as 1/u relative to the slipstream it rides on (3.4× U at Ω 8 rad/s, V 0.01 m/s on the 18×11 tilt prop). A blend of
// an unfolded rotor (weight u) and a folded one (no torque, no swirl) carries the unfolded swirl times u.
import test from 'node:test';
import assert from 'node:assert/strict';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { rotorAero, rotorWashInto, FOLD_OMEGA } from '../src/physics/rotor.js';

function peakSwirl(st) {
  let vmax = 0;
  for (let id = 1; id <= 40; id++) for (let ix = 1; ix <= 40; ix++) for (let ph = 0; ph < 4; ph++) {
    const dR = (id / 40) * 7.9, xR = 0.2 + (0.8 * ix) / 41, c = Math.cos((ph * Math.PI) / 2), sn = Math.sin((ph * Math.PI) / 2);
    const p = [0, 1, 2].map((j) => dR * st.R * st.wakeDir[j] + xR * st.R * (c * [0, 1, 0][j] + sn * [1, 0, 0][j]));
    const a = rotorWashInto([st], p, null, [0, 0, 0], true), b = rotorWashInto([st], p, null, [0, 0, 0]);
    vmax = Math.max(vmax, Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]));
  }
  return vmax;
}

test('E10 swirl: a folding prop below FOLD_OMEGA in weak axial inflow carries at most 2× its slipstream speed in swirl', () => {
  const seen = new Set();
  let checked = 0;
  for (const id of ['ref', 'short-pods']) {
    const m = buildVehicle(getPreset(`tilt-2p2@${id}`));
    for (const r of m.rotors.filter((x) => x.fold)) {
      const k = `${r.D}|${r.pitch}`;
      if (seen.has(k)) continue;
      seen.add(k);
      const axis = [0, 0, -1];
      for (const Om of [4, 8, 12, 16, 24, 32]) for (const V of [0.01, 0.02, 0.05]) for (const th of [0, 30, 60]) {
        assert.ok(Om < FOLD_OMEGA);
        const t = (th * Math.PI) / 180, vRel = [V * Math.sin(t), 0, -V * Math.cos(t)];
        const a = rotorAero(r, Om, vRel, axis, 1.225);
        const st = { hub: [0, 0, 0], axis, R: r.R, vi: a.vi, wakeDir: a.wakeDir, Vax: a.Vax, Q: a.Q, rho: 1.225, spin: r.spin, V, fold: a.foldFrac };
        if (!(a.vi > 1e-6) || !(a.foldFrac > 0)) continue;
        const U = V + 2 * a.vi, v = peakSwirl(st);
        checked++;
        assert.ok(v <= 2 * U, `${r.D}×${r.pitch} Ω ${Om} rad/s, V ${V} m/s at ${th}° (fold ${a.foldFrac.toFixed(3)}): swirl ${v.toFixed(4)} m/s > 2 U = ${(2 * U).toFixed(4)} m/s`);
      }
    }
  }
  assert.ok(checked > 20, `states checked: ${checked}`);
});
