// Control-effectiveness matrix B (6 x m) at the current flight condition.
// Rows: [Fx, Fy, Fz, L, M, N] in body axes (forces N, moments N·m). Columns: actuators.
//   - Rotor thrust columns (per newton):  [a ; r×a − s·kQ·a]   (kQ = Q/T at the operating point)
//   - Servo columns (control surfaces, allocatable tilt mechanisms): central finite differences of the
//     aerodynamic + rotor wrench w.r.t. the servo angle, holding rotor thrust constant.
//     For pure control-surface servos the force component along the free stream (the deflection drag) is
//     removed: it is quadratic in δ, so its local slope ∝ δ flips sign as the surface crosses neutral and,
//     whenever a force-x demand cannot be met (e.g. decelerating with the pusher retired), a linearised
//     allocator drives the surfaces bang-bang between ±δmax as "air brakes" (seen as a 10 Hz servo/rotor
//     limit cycle). Surface drag stays in the plant and is rejected by the force feedback like any other drag.
// This mirrors PX4's ActuatorEffectiveness (geometry + airspeed-scaled surfaces) but is computed from the
// same physical model the plant uses, so it automatically captures slipstream-washed surfaces, tilt
// geometry and hub height (e.g. Osprey pitch via collective nacelle tilt).

import { vCross, vAdd, vSub, vScale, qRotateInv } from '../core/math.js';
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
  // free-stream direction in body axes (for removing surface deflection drag from the servo columns)
  let uAir = null;
  if (state.vel && state.q) {
    const w = env.windNED || [0, 0, 0];
    const vb = qRotateInv(state.q, [state.vel[0] - w[0], state.vel[1] - w[1], state.vel[2] - w[2]]);
    const V = Math.hypot(vb[0], vb[1], vb[2]);
    if (V > 1) uAir = [vb[0] / V, vb[1] / V, vb[2] / V];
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
    if (uAir && !p.rotors.length && model.servos[j].kind !== 'tilt') {
      const d = F[0] * uAir[0] + F[1] * uAir[1] + F[2] * uAir[2];
      F = [F[0] - d * uAir[0], F[1] - d * uAir[1], F[2] - d * uAir[2]];
    }
    const s = 1 / (2 * eps);
    const col = [F[0] * s, F[1] * s, F[2] * s, M[0] * s, M[1] * s, M[2] * s];
    for (let k = 0; k < 6; k++) B[k].push(col[k]);
    cols.push({ kind: 'servo', index: j });
  }
  return { B, cols };
}
