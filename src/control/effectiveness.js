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

import { vCross, vAdd, vSub, vScale, qRotateInv, DEG } from '../core/math.js';
import { rotorAxisAndHub } from '../physics/rotor.js';
import { wlsAlloc } from './allocator.js';
import { DEFAULT_CONTROL } from './vtol.js';

/**
 * Mirror-symmetric rotor groups of a model (geometry only, δ = 0 pose): rotors i < j form a pair when they have the same
 * radius and cruise behaviour (fwMode), hubs mirrored about the x–z plane (|x_i − x_j|, |y_i + y_j|, |z_i − z_j| ≤ tol,
 * |y| > 2 cm) and mirrored axes. Every other rotor is a group of its own. Returns
 * [{ idx: [i, j] | [i], sign: [+1, −1] | [+1], y }]: a pair's DIFFERENTIAL thrust d puts T_i = T̄ + d, T_j = T̄ − d
 * (i = the rotor with y > 0). Used by the fixed-wing control policy (controller._allocateFw: symmetric collective of each
 * pair, differential thrust only as a second-priority effector) and its diagnostics (scripts/fw-control-check.js).
 */
export function rotorMirrorGroups(model, tol = 1e-3) {
  const rs = model.rotors, used = new Array(rs.length).fill(false), out = [];
  for (let i = 0; i < rs.length; i++) {
    if (used[i]) continue;
    const a = rs[i], ha = a.hub || [0, 0, 0], xa = a.axis || [0, 0, -1];
    let mate = -1;
    if (Math.abs(ha[1]) > 0.02) {
      for (let j = i + 1; j < rs.length && mate < 0; j++) {
        if (used[j]) continue;
        const b = rs[j], hb = b.hub || [0, 0, 0], xb = b.axis || [0, 0, -1];
        if (Math.abs((a.R || 0) - (b.R || 0)) > 1e-6 || (a.fwMode || 'thrust') !== (b.fwMode || 'thrust')) continue;
        if (Math.abs(ha[0] - hb[0]) > tol || Math.abs(ha[1] + hb[1]) > tol || Math.abs(ha[2] - hb[2]) > tol) continue;
        if (Math.abs(xa[0] - xb[0]) > 1e-3 || Math.abs(xa[1] + xb[1]) > 1e-3 || Math.abs(xa[2] - xb[2]) > 1e-3) continue;
        mate = j;
      }
    }
    if (mate >= 0) {
      used[i] = used[mate] = true;
      const [p, m] = ha[1] > 0 ? [i, mate] : [mate, i];
      out.push({ idx: [p, m], sign: [1, -1], y: Math.abs(ha[1]) });
    } else {
      used[i] = true;
      out.push({ idx: [i], sign: [1], y: ha[1] });
    }
  }
  return out;
}

/**
 * Control-surface moment AUTHORITY at the current flight condition (the fixed-wing policy's structural test; also used by
 * the cruise trim and authority analyses). For each surface servo j the ODD part of its moment over the full symmetric
 * deflection, m_j = ½[M(+δ_lim) − M(−δ_lim)] with every other surface at neutral (δ_lim = min(−min, max)): the part a
 * linear allocator can use in both directions. The even part — deflection drag, ∝ δ², which makes a split surface a
 * "drag rudder" whose local slope is zero at neutral and flips sign through it — is excluded.
 * The attainable PURE moment on axis a is the largest |M_a| the surfaces reach with |δ_j| ≤ δ_lim while the other
 * SURFACE-SERVED axes are held at zero (rows scaled by the requirement req, so "held" means a leak small against that
 * axis's requirement): a flaperon's adverse yaw is no yaw authority when it cannot be separated from its roll. The served
 * set starts with all three axes; while an axis falls short of minRatio·req, the one with the lowest independent ratio
 * Σ_j|m_j,a|/req_a leaves the set (it is left to another effector, which then also absorbs the surfaces' coupling onto it)
 * and the rest are re-evaluated — e.g. elevons alone: roll and yaw are coupled through adverse yaw, yaw (the weaker) leaves,
 * roll is then attainable holding pitch only. Without req every other axis is held and nothing is eliminated.
 * Returns { odd: [[L, M, N] per servo], pure: [A_L, A_M, A_N] (N·m), bound: [Σ_j |m_j,a|], served: [bool ×3], lim }.
 */
export function surfaceAuthority(model, physics, plan, state, env, servo, rotorStates, surfServos, req = null, minRatio = 1) {
  const base = Float64Array.from(servo);
  for (const j of surfServos) base[j] = 0;
  const odd = [], lim = [];
  for (const j of surfServos) {
    const sv = model.servos[j], d = Math.max(0, Math.min(-sv.min, sv.max));
    const sp = Float64Array.from(base), sm = Float64Array.from(base);
    sp[j] = d; sm[j] = -d;
    const surf = plan[j]?.surfaces || [];
    if (!surf.length || !(d > 0)) { odd.push([0, 0, 0]); lim.push(d); continue; }
    const a = physics.surfacesWrench(state, env, sp, rotorStates, surf), b = physics.surfacesWrench(state, env, sm, rotorStates, surf);
    odd.push([0.5 * (a.M[0] - b.M[0]), 0.5 * (a.M[1] - b.M[1]), 0.5 * (a.M[2] - b.M[2])]);
    lim.push(d);
  }
  const n = odd.length, bound = [0, 0, 0];
  for (let a = 0; a < 3; a++) for (const m of odd) bound[a] += Math.abs(m[a]);
  const scale = [0, 1, 2].map((a) => (req && req[a] > 0 ? req[a] : Math.max(bound[a], 1e-9)));
  const B = [0, 1, 2].map((a) => odd.map((m) => m[a] / scale[a]));
  const lo = new Array(n).fill(-1), hi = new Array(n).fill(1), z = new Array(n).fill(0), w = new Array(n).fill(1e-3);
  // x_j = δ_j/δ_lim ∈ [−1, 1]; the held axes weighted 100:1 over the target axis
  const pureAt = (a, served) => {
    if (!n || !(bound[a] > 1e-9)) return 0;
    const v = [0, 0, 0]; v[a] = 2 * bound[a] / scale[a];
    const Wv = [0, 1, 2].map((b) => (b === a ? 1 : served[b] ? 100 : 0));
    const x = wlsAlloc({ B, v, Wv, Wu: w, ud: z, umin: lo, umax: hi, gamma: 1e4, maxIter: 40 }).u;
    let M = 0;
    for (let k = 0; k < n; k++) M += odd[k][a] * x[k];
    return Math.abs(M);
  };
  const served = [true, true, true];
  let pure = [0, 1, 2].map((a) => pureAt(a, served));
  if (req) {
    for (let it = 0; it < 3; it++) {
      let worst = -1;
      for (let a = 0; a < 3; a++) {
        if (!served[a] || pure[a] >= minRatio * scale[a]) continue;
        if (worst < 0 || bound[a] / scale[a] < bound[worst] / scale[worst]) worst = a;
      }
      if (worst < 0) break;
      served[worst] = false;
      pure = [0, 1, 2].map((a) => pureAt(a, served));
    }
  }
  return { odd, pure, bound, served, lim };
}

/**
 * Shared primitives of the fixed-wing control policy (controller._allocateFw, analysis/trim.js cruise trim,
 * analysis/authority.js cruise margins).
 *   floor   airplane-mode moment requirement as an angular acceleration per axis (rad/s²): the common reference loops,
 *           a 5° attitude error at fwRateBW·fwAttBW (roll, pitch) and a 10°/s yaw-rate error at fwRateBW_z (yaw damper);
 *           = analysis/authority.js AUTHORITY_REQUIREMENTS.floorFw. Requirement R_a = I_aa·floor_a.
 *   authLo / authHi   surface authority / requirement at which differential thrust is fully / not engaged structurally
 *           (1.0 / 1.5 = the authority screen's 'insufficient' / 'limited' bands)
 */
export const FW_POLICY = Object.freeze({
  floor: Object.freeze([
    DEFAULT_CONTROL.fwRateBW[0] * DEFAULT_CONTROL.fwAttBW[0] * 5 * DEG,
    DEFAULT_CONTROL.fwRateBW[1] * DEFAULT_CONTROL.fwAttBW[1] * 5 * DEG,
    DEFAULT_CONTROL.fwRateBW[2] * 10 * DEG,
  ]),
  authLo: 1.0, authHi: 1.5,
});

/**
 * control.fwDiffThrust → { mode, axes: [roll, pitch, yaw] } with per-axis 'auto' | 'off' | 'always'.
 *   'auto' (default)  surfaces first; differential thrust on axes the surfaces cannot serve at the current dynamic pressure
 *                     and as backup when stage 1 saturates (_allocateFw)
 *   'off'             surfaces only (PX4 VT_FW_DIFTHR_EN = 0)
 *   'yaw'             differential thrust on yaw only, always engaged as second priority (VT_FW_DIFTHR_EN = yaw bit)
 *   'on'              legacy: one weighted allocation over rotors and surfaces (differential thrust shares every axis)
 *   { roll, pitch, yaw }  per-axis 'auto' | 'off' | 'always'
 */
export function parseFwDiffThrust(v) {
  const AX = ['auto', 'off', 'always'];
  if (v == null || v === 'auto') return { mode: 'auto', axes: ['auto', 'auto', 'auto'] };
  if (v === 'off') return { mode: 'off', axes: ['off', 'off', 'off'] };
  if (v === 'on') return { mode: 'on', axes: ['always', 'always', 'always'] };
  if (v === 'yaw') return { mode: 'yaw', axes: ['off', 'off', 'always'] };
  if (typeof v === 'object') {
    const axes = ['roll', 'pitch', 'yaw'].map((k) => v[k] ?? 'auto');
    for (const a of axes) if (!AX.includes(a)) throw new Error(`control.fwDiffThrust: per-axis value '${a}' (expected ${AX.join(' | ')})`);
    return { mode: 'axes', axes };
  }
  throw new Error(`control.fwDiffThrust: unknown value '${v}' (expected 'auto' | 'off' | 'yaw' | 'on' | { roll, pitch, yaw })`);
}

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
