// Control-effectiveness matrix B (6 x m) at the current flight condition.
// Rows: [Fx, Fy, Fz, L, M, N] in body axes (forces N, moments N·m). Columns: actuators.
//   - Rotor thrust columns (per newton):  [a ; r×a − s·kQ·a]   (kQ = Q/T at the operating point)
//   - Servo columns (control surfaces, allocatable tilt mechanisms): central finite differences of the
//     aerodynamic + rotor wrench w.r.t. the servo angle, holding rotor thrust constant.
// This mirrors PX4's ActuatorEffectiveness (geometry + airspeed-scaled surfaces) but is computed from the
// same physical model the plant uses, so it automatically captures slipstream-washed surfaces, tilt
// geometry and hub height (e.g. Osprey pitch via collective nacelle tilt).

import { vCross, vAdd, vSub, vScale } from '../core/math.js';
import { rotorAxisAndHub } from '../physics/rotor.js';

export function buildEffectivenessPlan(model) {
  // For each servo: which surfaces and rotors it moves (for cheap finite differences).
  return model.servos.map((s, j) => {
    const surfaces = [];
    model.surfaces.forEach((surf, k) => {
      if (surf.tiltServo === j || (surf.flaps || []).some((f) => f.servo === j)) surfaces.push(k);
    });
    const rotors = [];
    model.rotors.forEach((r, i) => { if (r.tiltServo === j) rotors.push(i); });
    return { surfaces, rotors };
  });
}

function rotorWrench(model, idxList, servo, T, kQ) {
  const F = [0, 0, 0], M = [0, 0, 0];
  for (const i of idxList) {
    const r = model.rotors[i];
    const { axis, hub } = rotorAxisAndHub(r, servo);
    const f = vScale(axis, T[i]);
    F[0] += f[0]; F[1] += f[1]; F[2] += f[2];
    const mm = vSub(vCross(hub, f), vScale(axis, r.spin * kQ[i] * T[i]));
    M[0] += mm[0]; M[1] += mm[1]; M[2] += mm[2];
  }
  return { F, M };
}

/**
 * @param physics  object from createPhysics (uses surfacesWrench)
 * @param plan     from buildEffectivenessPlan
 * @param servoCols array of servo indices to include as columns
 * @returns { B: number[6][m], cols: [{kind, index}] }
 */
export function computeEffectiveness(model, physics, plan, state, env, servo, T, kQ, rotorStates, servoCols, eps = 0.02) {
  const nR = model.rotors.length;
  const cols = [];
  const B = [[], [], [], [], [], []];
  for (let i = 0; i < nR; i++) {
    const r = model.rotors[i];
    const { axis, hub } = rotorAxisAndHub(r, servo);
    const m = vSub(vCross(hub, axis), vScale(axis, r.spin * kQ[i]));
    const col = [axis[0], axis[1], axis[2], m[0], m[1], m[2]];
    for (let k = 0; k < 6; k++) B[k].push(col[k]);
    cols.push({ kind: 'rotor', index: i });
  }
  for (const j of servoCols) {
    const p = plan[j];
    const sp = Float64Array.from(servo), sm = Float64Array.from(servo);
    sp[j] += eps; sm[j] -= eps;
    let F = [0, 0, 0], M = [0, 0, 0];
    if (p.rotors.length) {
      const a = rotorWrench(model, p.rotors, sp, T, kQ), b = rotorWrench(model, p.rotors, sm, T, kQ);
      F = vAdd(F, vSub(a.F, b.F)); M = vAdd(M, vSub(a.M, b.M));
    }
    if (p.surfaces.length) {
      const a = physics.surfacesWrench(state, env, sp, rotorStates, p.surfaces);
      const b = physics.surfacesWrench(state, env, sm, rotorStates, p.surfaces);
      F = vAdd(F, vSub(a.F, b.F)); M = vAdd(M, vSub(a.M, b.M));
    }
    const s = 1 / (2 * eps);
    const col = [F[0] * s, F[1] * s, F[2] * s, M[0] * s, M[1] * s, M[2] * s];
    for (let k = 0; k < 6; k++) B[k].push(col[k]);
    cols.push({ kind: 'servo', index: j });
  }
  return { B, cols };
}
