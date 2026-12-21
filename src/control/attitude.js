// Attitude control: quaternion attitude P-loop with PX4-style yaw de-prioritisation, rate loop that
// outputs an angular-acceleration setpoint, and thrust-vector → attitude-setpoint construction.
//
// ── CONVENTIONS (docs/SPEC.md §0) ────────────────────────────────────────────────────────────────
//   q = [w,x,y,z] maps body (FRD) → world (NED). ω = [p,q,r] body rates. "Thrust axis" t = unit body
//   vector along which the propulsive force acts (multirotor / tiltrotor hover: [0,0,−1]; tailsitter
//   hover: [1,0,0], i.e. nose up).
//
// ── ATTITUDE LAW (PX4 AttitudeControl::update, Brescianini, Hehn & D'Andrea 2013, "Nonlinear quadrocopter
//    attitude control", ETH tech. report; PX4 v1.15 src/modules/mc_att_control/AttitudeControl) ─────────
//   1. Reduced (tilt-only) setpoint. e_t = R(q)t, e_t,d = R(q_d)t (world). The shortest world-frame
//      rotation taking e_t to e_t,d is q_r = [1 + e_t·e_t,d, e_t × e_t,d]/‖·‖ and q_d,red = q_r ⊗ q is
//      the attitude that has the desired thrust direction with the least rotation from now (no yaw).
//      Corner case e_t ≈ −e_t,d (thrust axis exactly reversed): q_r is undefined; use the full q_d
//      (PX4 does the same — the full error is a 180° rotation about a tilt axis, still well-defined).
//   2. Yaw mixing. q_mix = q_d,red⁻¹ ⊗ q_d is a pure rotation about t by the yaw error ψ_e. It is
//      canonicalised (w ≥ 0 ⇒ |ψ_e| ≤ π) and only the fraction w_y·ψ_e (yaw weight w_y ∈ [0,1]) is kept:
//      q_d' = q_d,red ⊗ [cos(w_y ψ_e/2), t sin(w_y ψ_e/2)].
//   3. Error q_e = q⁻¹ ⊗ q_d' (body frame of the current attitude), canonicalised;
//      e = 2·q_e,xyz = 2 sin(θ_e/2)·n̂ (≈ rotation vector for small errors, bounded by 2 for 180°).
//   4. ω_sp = K_att ⊙ e, where the component of e along t uses K_att/w_y (PX4 divides MC_YAW_P by the
//      yaw weight so that the small-error yaw bandwidth stays K_att,yaw while large yaw errors are
//      followed only after the tilt is corrected). For t = ±z this is exactly PX4.
//   5. Yaw-rate feed-forward ψ̇_ff about the WORLD down axis: ω_sp += ψ̇_ff · R(q)ᵀ e_z (PX4 convention).
//   6. Per-axis rate limits |ω_sp,i| ≤ rateMax_i.
//   Stability: for a rigid body with an ideal rate loop, ė = ½(q_e,w I + [q_e,xyz]×)(ω_d − ω) gives
//   V = 1 − q_e,w with V̇ ≤ 0 (Brescianini 2013, Thm. 1); almost-global convergence (the only other
//   equilibrium, θ_e = π, is unstable; canonicalisation removes the q/−q unwinding).
//
// ── RATE LAW (for an INDI inner loop) ─────────────────────────────────────────────────────────────
//   α_des = K_rate ⊙ (ω_sp − ω) + ω̇_sp,ff   (rad/s²). With INDI the closed rate loop is ≈ first order
//   with bandwidth K_rate; the plant inversion ΔM = I(α_des − ω̇_f) is done by the integrator
//   (controller.js), so no inertia appears here. Optional |α_des,i| ≤ alphaMax_i.
//
// ── THRUST DIRECTION → ATTITUDE (PX4 ControlMath::bodyzToAttitude, generalised) ────────────────────
//   For the multirotor axis t = [0,0,−1]: desired body z b = −f̂ (f̂ = desired thrust-force direction).
//   The body x axis is chosen in the vertical plane of the requested heading ψ:
//   x_b ∝ y_C × b with y_C = [−sinψ, cosψ, 0], so the ZYX-Euler yaw of the result is exactly ψ whenever
//   it is defined (body x not vertical); for |φ|,|θ| < 90° the result equals qFromEuler(φ, θ, ψ).
//   When inverted (b_z < 0) x_b is negated to keep the nose toward ψ (PX4). Degenerate inputs:
//     • ‖f‖ ≈ 0 or non-finite → level attitude with heading ψ;
//     • b ∥ ±y_C (thrust horizontal and perpendicular to the heading) → x_b = x_C = [cosψ, sinψ, 0]
//       (the limit of the regular formula along any vertical approach);
//     • b_z = 0 otherwise (thrust horizontal) → upright-branch formula (nose up when the thrust points
//       aft, nose down when it points forward), i.e. continuous from the b_z > 0 side.
//   The only discontinuities are the documented ones (the b_z = 0 plane when inverted flight is
//   requested, and b = ±y_C); a position controller with tilt ≤ 90° never reaches them.
//   General thrust axis t (e.g. tailsitter t = [1,0,0]): the attitude of a "virtual multirotor" frame
//   is built as above and rotated into the body by the fixed offset q_off taking t to [0,0,−1]:
//   q = q_mc(f̂, ψ) ⊗ q_off, q_off = shortest rotation t → [0,0,−1]. For t = [1,0,0], q_off = R_y(+90°),
//   so hover with heading ψ is qFromEuler(0, 90°, ψ): nose up, belly (body +z) facing ψ, and pitching
//   the nose down toward ψ (θ: 90° → 0) is the front transition. This matches controller.js, which
//   forms qMul(attitudeFromThrustAndYaw(f, ψ), qFromAxisAngle([0,1,0], π/2)) for tailsitters.

import { clamp, qFromEuler, qToEuler, qFromDCM, qMul, qFromTwoVectors, qNormalize } from '../core/math.js';

const asVec3 = (k, def) => {
  if (k == null) return [def, def, def];
  if (typeof k === 'number') return [k, k, k];
  return [k[0], k[1], k[2]];
};

/** Quaternion product a ⊗ b written into out (no allocation). Safe when out aliases a or b. */
function qMulTo(out, a, b) {
  const w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  const x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  const y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  const z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
  out[0] = w; out[1] = x; out[2] = y; out[3] = z;
  return out;
}
/** Rotate body vector v by unit quaternion q (body → world), into out. */
function qRotTo(out, q, v) {
  const w = q[0], x = q[1], y = q[2], z = q[3];
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  out[0] = v[0] + w * tx + (y * tz - z * ty);
  out[1] = v[1] + w * ty + (z * tx - x * tz);
  out[2] = v[2] + w * tz + (x * ty - y * tx);
  return out;
}

export class AttitudeController {
  /**
   * @param {object} o
   * @param {number|number[]} [o.kAtt=[5,5,2.5]]   attitude P gains (rad/s per rad), body axes
   * @param {number|number[]} [o.kRate=[12,12,6]]  rate-loop bandwidths (1/s)
   * @param {number|number[]} [o.rateMax]         body-rate limits (rad/s), default [200,200,90] deg/s
   * @param {number} [o.yawWeight=0.4]            yaw (rotation about the thrust axis) weight, 0..1
   * @param {number[]} [o.thrustAxis=[0,0,-1]]    body thrust axis used for the reduced attitude
   * @param {number|number[]} [o.alphaMax]        optional angular-acceleration limits (rad/s²)
   */
  constructor({ kAtt = [5, 5, 2.5], kRate = [12, 12, 6], rateMax = [3.4907, 3.4907, 1.5708], yawWeight = 0.4,
    thrustAxis = [0, 0, -1], alphaMax = null } = {}) {
    this.t = [0, 0, -1];
    this.setGains({ kAtt, kRate, rateMax, yawWeight, alphaMax });
    this.setThrustAxis(thrustAxis);
    // diagnostics of the last rateSetpoint() call
    this.err = [0, 0, 0];         // attitude error vector e = 2 q_e,xyz (body, after yaw mixing)
    this.tiltErr = 0;             // angle between current and desired thrust axes (rad)
    this.yawErr = 0;              // full yaw error (rad, before weighting), positive about −t (ψ sense)
    // scratch
    this._a = [0, 0, 0]; this._b = [0, 0, 0];
    this._q1 = [1, 0, 0, 0]; this._q2 = [1, 0, 0, 0]; this._q3 = [1, 0, 0, 0];
  }

  setGains({ kAtt, kRate, rateMax, yawWeight, alphaMax } = {}) {
    if (kAtt !== undefined) this.kAtt = asVec3(kAtt, 0);
    if (kRate !== undefined) this.kRate = asVec3(kRate, 0);
    if (rateMax !== undefined) this.rateMax = asVec3(rateMax, Infinity);
    if (yawWeight !== undefined) this.yawWeight = clamp(Number.isFinite(yawWeight) ? yawWeight : 1, 0, 1);
    if (alphaMax !== undefined) this.alphaMax = alphaMax == null ? null : asVec3(alphaMax, Infinity);
    return this;
  }

  /** Set the body axis whose world direction is prioritised (thrust axis). */
  setThrustAxis(axis) {
    const n = Math.hypot(axis[0], axis[1], axis[2]);
    if (!(n > 1e-9)) throw new Error('AttitudeController: thrust axis must be non-zero');
    this.t = [axis[0] / n, axis[1] / n, axis[2] / n];
    return this;
  }

  /**
   * Body-rate setpoint from the current attitude q and the setpoint qSp.
   * @param {number[]} q    current attitude (body→NED)
   * @param {number[]} qSp  attitude setpoint (body→NED)
   * @param {number} [yawRateFF=0] feed-forward rotation rate about the world down axis (rad/s)
   * @returns {number[]} ω_sp [p,q,r] (rad/s), limited to ±rateMax
   */
  rateSetpoint(q, qSp, yawRateFF = 0) {
    const t = this.t, yw = this.yawWeight;
    const et = qRotTo(this._a, q, t);
    const etd = qRotTo(this._b, qSp, t);
    const d = clamp(et[0] * etd[0] + et[1] * etd[1] + et[2] * etd[2], -1, 1);
    this.tiltErr = Math.acos(d);
    // --- 1. reduced attitude
    let qd = this._q1;
    if (d > -1 + 1e-9) {
      const cx = et[1] * etd[2] - et[2] * etd[1];
      const cy = et[2] * etd[0] - et[0] * etd[2];
      const cz = et[0] * etd[1] - et[1] * etd[0];
      const n = Math.hypot(1 + d, cx, cy, cz);
      const qr = this._q2;
      qr[0] = (1 + d) / n; qr[1] = cx / n; qr[2] = cy / n; qr[3] = cz / n;
      const qred = qMulTo(this._q3, qr, q);
      // --- 2. yaw mixing: q_mix = q_red⁻¹ ⊗ q_d (pure rotation about t)
      const qi = this._q2;
      qi[0] = qred[0]; qi[1] = -qred[1]; qi[2] = -qred[2]; qi[3] = -qred[3];
      const qm = qMulTo(this._q1, qi, qSp);
      if (qm[0] < 0) { qm[0] = -qm[0]; qm[1] = -qm[1]; qm[2] = -qm[2]; qm[3] = -qm[3]; }
      const half = Math.atan2(qm[1] * t[0] + qm[2] * t[1] + qm[3] * t[2], qm[0]);
      this.yawErr = -2 * half; // reported about −t (= +z body for multirotors), i.e. in the ψ sense
      const c = Math.cos(yw * half), s = Math.sin(yw * half);
      const tw = this._q2;
      tw[0] = c; tw[1] = t[0] * s; tw[2] = t[1] * s; tw[3] = t[2] * s;
      qd = qMulTo(this._q1, qred, tw);
    } else {
      // thrust axis exactly reversed: full attitude control (PX4 corner case)
      qd[0] = qSp[0]; qd[1] = qSp[1]; qd[2] = qSp[2]; qd[3] = qSp[3];
      this.yawErr = 0;
    }
    // --- 3. error quaternion q_e = q⁻¹ ⊗ q_d, canonical
    const qc = this._q2;
    qc[0] = q[0]; qc[1] = -q[1]; qc[2] = -q[2]; qc[3] = -q[3];
    const qe = qMulTo(this._q3, qc, qd);
    const sg = qe[0] >= 0 ? 2 : -2;
    const ex = sg * qe[1], ey = sg * qe[2], ez = sg * qe[3];
    this.err[0] = ex; this.err[1] = ey; this.err[2] = ez;
    // --- 4. gains, compensating the yaw weight on the thrust-axis component
    const k = this.kAtt;
    const et_ = ex * t[0] + ey * t[1] + ez * t[2];
    const scale = yw > 1e-4 ? 1 / yw - 1 : 0; // extra gain on the t-component
    const w = [
      k[0] * (ex + scale * et_ * t[0]),
      k[1] * (ey + scale * et_ * t[1]),
      k[2] * (ez + scale * et_ * t[2]),
    ];
    // --- 5. yaw-rate feed-forward about world z, expressed in body: R(q)ᵀ e_z
    if (yawRateFF && Number.isFinite(yawRateFF)) {
      const qw = q[0], qx = q[1], qy = q[2], qz = q[3];
      w[0] += yawRateFF * 2 * (qx * qz - qw * qy);
      w[1] += yawRateFF * 2 * (qy * qz + qw * qx);
      w[2] += yawRateFF * (1 - 2 * (qx * qx + qy * qy));
    }
    // --- 6. limits
    const rm = this.rateMax;
    w[0] = clamp(w[0], -rm[0], rm[0]);
    w[1] = clamp(w[1], -rm[1], rm[1]);
    w[2] = clamp(w[2], -rm[2], rm[2]);
    return w;
  }

  /**
   * Angular-acceleration setpoint of the rate loop: α_des = K_rate ⊙ (ω_sp − ω) + ω̇_sp,ff.
   * @returns {number[]} α_des (rad/s², body)
   */
  angularAccelSetpoint(omega, omegaSp, omegaSpDot = null) {
    const k = this.kRate;
    const a = [
      k[0] * (omegaSp[0] - omega[0]),
      k[1] * (omegaSp[1] - omega[1]),
      k[2] * (omegaSp[2] - omega[2]),
    ];
    if (omegaSpDot) { a[0] += omegaSpDot[0]; a[1] += omegaSpDot[1]; a[2] += omegaSpDot[2]; }
    const am = this.alphaMax;
    if (am) {
      a[0] = clamp(a[0], -am[0], am[0]);
      a[1] = clamp(a[1], -am[1], am[1]);
      a[2] = clamp(a[2], -am[2], am[2]);
    }
    return a;
  }

  /** Convenience: both loops in one call. */
  update(q, qSp, omega, yawRateFF = 0, omegaSpDot = null) {
    const omegaSp = this.rateSetpoint(q, qSp, yawRateFF);
    return { omegaSp, alphaDes: this.angularAccelSetpoint(omega, omegaSp, omegaSpDot) };
  }
}

/**
 * Attitude setpoint whose body thrust axis points along `thrustDirNED` with heading `yaw`
 * (see header for the exact yaw convention and the degenerate cases).
 * @param {number[]} thrustDirNED  direction the thrust FORCE should point (need not be unit)
 * @param {number} yaw             heading (rad): ZYX-Euler yaw for t = [0,0,−1]; for other thrust
 *                                  axes, the yaw of the virtual multirotor frame
 * @param {number[]} [thrustAxisBody=[0,0,-1]]
 * @returns {number[]} unit quaternion body→NED
 */
export function attitudeFromThrustAndYaw(thrustDirNED, yaw, thrustAxisBody = [0, 0, -1]) {
  let fx = thrustDirNED[0], fy = thrustDirNED[1], fz = thrustDirNED[2];
  let n = Math.hypot(fx, fy, fz);
  if (!(n > 1e-12) || !Number.isFinite(n)) { fx = 0; fy = 0; fz = -1; n = 1; }
  // desired body z of the virtual multirotor frame
  const bx = -fx / n, by = -fy / n, bz = -fz / n;
  const psi = Number.isFinite(yaw) ? yaw : 0;
  const cps = Math.cos(psi), sps = Math.sin(psi);
  // x_b ∝ y_C × b, y_C = [−sinψ, cosψ, 0]
  let xx = cps * bz;
  let xy = sps * bz;
  let xz = -sps * by - cps * bx;
  if (bz < 0) { xx = -xx; xy = -xy; xz = -xz; } // keep the nose toward ψ when inverted
  let nx = Math.hypot(xx, xy, xz);
  if (!(nx > 1e-9)) { xx = cps; xy = sps; xz = 0; } // b ∥ ±y_C
  // re-orthogonalise against b and normalise
  const dp = xx * bx + xy * by + xz * bz;
  xx -= dp * bx; xy -= dp * by; xz -= dp * bz;
  nx = Math.hypot(xx, xy, xz);
  xx /= nx; xy /= nx; xz /= nx;
  // y_b = b × x_b
  const yx = by * xz - bz * xy, yy = bz * xx - bx * xz, yz = bx * xy - by * xx;
  let q = qFromDCM([[xx, yx, bx], [xy, yy, by], [xz, yz, bz]]);
  const a = thrustAxisBody;
  if (a && !(a[0] === 0 && a[1] === 0 && a[2] === -1)) {
    const na = Math.hypot(a[0], a[1], a[2]);
    q = qNormalize(qMul(q, qFromTwoVectors([a[0] / na, a[1] / na, a[2] / na], [0, 0, -1])));
  }
  return q;
}

/** ZYX Euler (roll φ, pitch θ, yaw ψ) → quaternion body→NED. Alias of math.qFromEuler. */
export const eulerToQuat = (phi, theta, psi) => qFromEuler(phi, theta, psi);
/** Quaternion → [φ, θ, ψ]. Alias of math.qToEuler. */
export const quatToEuler = (q) => qToEuler(q);

/**
 * Error decomposition between attitude q and setpoint qSp for a given thrust axis:
 * tilt = angle between the thrust axes (rad), yaw = rotation about −t (the "up" thrust direction
 * reversed, i.e. +z body for multirotors, so it has the sign of a ψ error) that remains after the
 * shortest tilt correction (rad, wrapped to ±π), total = full rotation angle (rad).
 */
export function attitudeErrorAngles(q, qSp, thrustAxisBody = [0, 0, -1]) {
  const ac = new AttitudeController({ yawWeight: 1, thrustAxis: thrustAxisBody });
  ac.rateSetpoint(q, qSp, 0);
  const e = qMul([q[0], -q[1], -q[2], -q[3]], qSp);
  const total = 2 * Math.acos(clamp(Math.abs(e[0]), 0, 1));
  return { tilt: ac.tiltErr, yaw: ac.yawErr, total };
}
