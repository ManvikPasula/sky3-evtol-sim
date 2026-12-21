// Ground contact: penalty spring–damper landing-gear points on a flat ground plane z_NED = 0.
//
// SPEC §2.5.  World frame NED (z down, ground at z = 0), body frame FRD with origin at the CG.
//
// For every contact point with body position r (relative to the CG):
//   position (world)          p = x_cg + R(q) r
//   velocity (world)          ṗ = v_cg + R(q) (ω × r)
//   penetration               pen = p_z  (> 0 means below the ground surface)
//   penetration rate          ṗen = ṗ_z
//   normal force (world)      N = max(0, k·pen + c·ṗen)   acting along world −z (upward)
//                             The max(0, ·) clamp forbids adhesion (the damper cannot pull the
//                             vehicle down during rebound — Hunt–Crossley-style unilateral contact).
//   friction (world, horiz.)  F_t = −μ N v_t / max(|v_t|, v_reg),  v_t = (ṗ_x, ṗ_y),  v_reg = 0.05 m/s
//                             i.e. Coulomb friction regularised to a stiff viscous law below v_reg.
//                             The viscous time constant τ = m v_reg/(μ N) ≈ v_reg/(μ g) (≈ 10 ms at
//                             μ = 0.5) is ≥ 5 physics steps at dt = 2 ms, so RK4 decelerates the
//                             contact point monotonically to rest and never reverses it.
//   body-frame force          F_b = R(q)ᵀ F_w,    moment about the CG  M_b = r × F_b
//
// Sizing helper (contactParamsFor): with n identical contacts carrying a mass m,
//   k = m g / (n δ_s)              → static deflection δ_s (SPEC: ~1.5 cm),
//   c = 2 ζ √(k m / n)             → heave-mode damping ratio ζ (SPEC: ~0.6)
// since the heave mode is m z̈ + n c ż + n k z = m g  ⇒  ω_n = √(n k/m),  ζ = n c /(2 m ω_n).
//
// Assumptions: rigid flat ground, point contacts (no tyre/skid geometry, no rolling resistance
// distinction between axes), friction isotropic in the horizontal plane.

import { G0, qRotate, qRotateInv } from '../core/math.js';

export const FRICTION_V_REG = 0.05;   // m/s, regularisation speed of the Coulomb law

/**
 * Contact forces of all gear points.
 * @param contacts [{ name, pos (body, m), k (N/m), c (N·s/m), mu }]
 * @param posNED   CG position (world)
 * @param q        attitude quaternion body→world [w,x,y,z]
 * @param vNED     CG velocity (world)
 * @param omega    body angular rate [p,q,r]
 * @param details  optional array: details[i] = { name, pen, penRate, N, Ft:[3] world, pWorld:[3] }
 * @returns { F (body), M (body, about CG), normalTotal, touching, nTouching, maxPenetrationRate }
 *   touching: any point below the ground; maxPenetrationRate: max ṗen (sink speed, m/s, > 0 = moving
 *   into the ground) over the touching points, 0 when none touch.
 */
export function contactForces(contacts, posNED, q, vNED, omega, details) {
  let Fx = 0, Fy = 0, Fz = 0, Mx = 0, My = 0, Mz = 0;
  let normalTotal = 0, nTouching = 0, maxRate = -Infinity;
  const wp = omega[0], wq = omega[1], wr = omega[2];
  for (let i = 0; i < contacts.length; i++) {
    const ct = contacts[i];
    const r = ct.pos;
    const rw = qRotate(q, r);
    const pz = posNED[2] + rw[2];
    let N = 0, ftx = 0, fty = 0, rate = 0;
    if (pz > 0) {
      // point velocity: v + R (ω × r)
      const wxr = [wq * r[2] - wr * r[1], wr * r[0] - wp * r[2], wp * r[1] - wq * r[0]];
      const vw = qRotate(q, wxr);
      const vx = vNED[0] + vw[0], vy = vNED[1] + vw[1];
      rate = vNED[2] + vw[2];
      nTouching++;
      if (rate > maxRate) maxRate = rate;
      N = ct.k * pz + (ct.c || 0) * rate;
      if (N < 0) N = 0;
      if (N > 0) {
        const vt = Math.sqrt(vx * vx + vy * vy);
        const mu = ct.mu || 0;
        const s = (mu * N) / (vt > FRICTION_V_REG ? vt : FRICTION_V_REG);
        ftx = -s * vx; fty = -s * vy;
        normalTotal += N;
        // world force → body
        const fb = qRotateInv(q, [ftx, fty, -N]);
        Fx += fb[0]; Fy += fb[1]; Fz += fb[2];
        Mx += r[1] * fb[2] - r[2] * fb[1];
        My += r[2] * fb[0] - r[0] * fb[2];
        Mz += r[0] * fb[1] - r[1] * fb[0];
      }
    }
    if (details) {
      details[i] = {
        name: ct.name, pen: pz > 0 ? pz : 0, penRate: rate, N, Ft: [ftx, fty, 0],
        pWorld: [posNED[0] + rw[0], posNED[1] + rw[1], pz],
      };
    }
  }
  return {
    F: [Fx, Fy, Fz],
    M: [Mx, My, Mz],
    normalTotal,
    touching: nTouching > 0,
    nTouching,
    maxPenetrationRate: nTouching > 0 ? maxRate : 0,
  };
}

/**
 * Spring/damper constants for n identical contacts supporting mass m with static deflection
 * `deflection` (m) and heave damping ratio `zeta`.  Returns { k, c } per contact.
 */
export function contactParamsFor(mass, n, deflection = 0.015, zeta = 0.6, g = G0) {
  const k = (mass * g) / (n * deflection);
  const c = 2 * zeta * Math.sqrt((k * mass) / n);
  return { k, c };
}
