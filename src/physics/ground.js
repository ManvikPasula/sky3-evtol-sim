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
//                             vehicle down during rebound): unilateral Kelvin–Voigt contact.
//   friction (world, horiz.)  F_t = −μ N v_t / max(|v_t|, v_reg),  v_t = (ṗ_x, ṗ_y),  v_reg = 0.05 m/s
//                             (per-contact override `contact.vReg`, see stability note below)
//                             i.e. Coulomb friction regularised to a stiff viscous law below v_reg.
//                             Below v_reg the law is linear, v̇ = −(μ g / v_reg) v for a vehicle resting
//                             on its gear: time constant τ_f = v_reg/(μ g) ≈ 10 ms at μ = 0.5.
//                             The RK4 amplification factor R(z) = 1+z+z²/2+z³/6+z⁴/24 is POSITIVE for
//                             every real z, and |R| < 1 for −2.785 < z < 0: inside that limit the slip
//                             decays monotonically to rest and never reverses sign.
//   STABILITY of the viscous (stuck) regime under explicit RK4 — the binding mode is not always
//   translation. For gear points at horizontal radius r_i about the vertical (yaw) axis of a body with
//   yaw inertia I, the yaw mode decays at λ_ψ = (μ/v_reg) Σ N_i r_i² / I = (μ g / v_reg)·m r̄²/I, so
//                             dt · (μ g / v_reg) · max(1, m r̄² / I) < 2.785        (r̄² = N-weighted mean r²)
//   is required. Typical airframes (gear inside the radius of gyration, m r̄²/I ≲ 2) satisfy it with
//   margin at dt = 2 ms for μ ≲ 3. Wide-gear layouts (e.g. a tailsitter standing on wing/fin tips,
//   m r̄²/I ≈ 5–10) can violate it for μ ≳ 0.5–1: the result is not a blow-up (above v_reg the law
//   saturates at μN) but a spurious steady creep/spin at |v_t| ≈ v_reg. Fix: give those contacts a
//   larger `vReg` (≥ dt·μ g·max(1, m r̄²/I)/2.5).
//   body-frame force          F_b = R(q)ᵀ F_w,    moment about the CG  M_b = r × F_b
//
// Sizing helper (contactParamsFor): with n identical contacts carrying a mass m,
//   k = m g / (n δ_s)              → static deflection δ_s (SPEC: ~1.5 cm),
//   c = 2 ζ √(k m / n)             → heave-mode damping ratio ζ (SPEC: ~0.6)
// since the heave mode is m z̈ + n c ż + n k z = m g  ⇒  ω_n = √(n k/m),  ζ = n c /(2 m ω_n).
// (With k from δ_s: ω_n = √(g/δ_s) = 25.6 rad/s for δ_s = 1.5 cm, so ω_n·dt = 0.05 at 500 Hz — well
//  inside RK4's accuracy region.)
//
// Assumptions: rigid flat ground, point contacts (no tyre/skid geometry, no separate rolling vs.
// lateral friction), friction isotropic in the horizontal plane, no static/kinetic μ distinction
// (the regularised law holds a parked vehicle with a creep speed ≤ v_reg·F_applied/(μN)).
//
// Performance: one quaternion→DCM conversion per call, no per-contact allocation (only the result
// object is created; `details`, if given, reuses its entries).

import { G0 } from '../core/math.js';

export const FRICTION_V_REG = 0.05;   // m/s, regularisation speed of the Coulomb law

/**
 * Contact forces of all gear points.
 * @param contacts [{ name, pos (body, m), k (N/m), c (N·s/m), mu, vReg? (m/s, default FRICTION_V_REG) }]
 * @param posNED   CG position (world)
 * @param q        attitude quaternion body→world [w,x,y,z] (assumed unit)
 * @param vNED     CG velocity (world)
 * @param omega    body angular rate [p,q,r]
 * @param details  optional array: details[i] = { name, pen, penRate, N, Ft:[3] world, pWorld:[3] }
 *                 (entry objects are reused across calls)
 * @returns { F (body), M (body, about CG), normalTotal, touching, nTouching, maxPenetrationRate }
 *   touching: any point at/below the ground (pen > 0); maxPenetrationRate: max ṗen (sink speed, m/s,
 *   > 0 = moving into the ground) over the touching points, 0 when none touch.
 */
export function contactForces(contacts, posNED, q, vNED, omega, details) {
  // body→world DCM (rows), from q = [w,x,y,z]
  const qw = q[0], qx = q[1], qy = q[2], qz = q[3];
  const r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qw * qz), r02 = 2 * (qx * qz + qw * qy);
  const r10 = 2 * (qx * qy + qw * qz), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qw * qx);
  const r20 = 2 * (qx * qz - qw * qy), r21 = 2 * (qy * qz + qw * qx), r22 = 1 - 2 * (qx * qx + qy * qy);
  const wp = omega[0], wq = omega[1], wr = omega[2];

  let Fx = 0, Fy = 0, Fz = 0, Mx = 0, My = 0, Mz = 0;
  let normalTotal = 0, nTouching = 0, maxRate = -Infinity;
  for (let i = 0; i < contacts.length; i++) {
    const ct = contacts[i];
    const r = ct.pos, rx = r[0], ry = r[1], rz = r[2];
    const pz = posNED[2] + r20 * rx + r21 * ry + r22 * rz;
    let N = 0, ftx = 0, fty = 0, rate = 0;
    if (pz > 0) {
      // point velocity (world): v + R (ω × r)
      const ax = wq * rz - wr * ry, ay = wr * rx - wp * rz, az = wp * ry - wq * rx;
      const vx = vNED[0] + r00 * ax + r01 * ay + r02 * az;
      const vy = vNED[1] + r10 * ax + r11 * ay + r12 * az;
      rate = vNED[2] + r20 * ax + r21 * ay + r22 * az;
      nTouching++;
      if (rate > maxRate) maxRate = rate;
      N = ct.k * pz + (ct.c || 0) * rate;
      if (N < 0) N = 0;
      if (N > 0) {
        const vt = Math.sqrt(vx * vx + vy * vy);
        const mu = ct.mu || 0;
        const vReg = ct.vReg > 0 ? ct.vReg : FRICTION_V_REG;
        const s = (mu * N) / (vt > vReg ? vt : vReg);
        ftx = -s * vx; fty = -s * vy;
        normalTotal += N;
        // world force (ftx, fty, −N) → body: F_b = Rᵀ F_w
        const fbx = r00 * ftx + r10 * fty - r20 * N;
        const fby = r01 * ftx + r11 * fty - r21 * N;
        const fbz = r02 * ftx + r12 * fty - r22 * N;
        Fx += fbx; Fy += fby; Fz += fbz;
        Mx += ry * fbz - rz * fby;
        My += rz * fbx - rx * fbz;
        Mz += rx * fby - ry * fbx;
      }
    }
    if (details) {
      let d = details[i];
      if (!d) d = details[i] = { name: ct.name, pen: 0, penRate: 0, N: 0, Ft: [0, 0, 0], pWorld: [0, 0, 0] };
      d.name = ct.name; d.pen = pz > 0 ? pz : 0; d.penRate = rate; d.N = N;
      d.Ft[0] = ftx; d.Ft[1] = fty; d.Ft[2] = 0;
      d.pWorld[0] = posNED[0] + r00 * rx + r01 * ry + r02 * rz;
      d.pWorld[1] = posNED[1] + r10 * rx + r11 * ry + r12 * rz;
      d.pWorld[2] = pz;
    }
  }
  if (details && details.length > contacts.length) details.length = contacts.length;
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
