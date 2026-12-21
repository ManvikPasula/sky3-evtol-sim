// Multicopter outer loops: position → velocity → acceleration setpoint (NED), and a manual stick mapper.
//
// ── STRUCTURE (PX4 PositionControl v1.15, src/modules/mc_pos_control/PositionControl/PositionControl.cpp,
//    with an ArduPilot-style square-root position law, AC_PosControl / sqrt_controller) ─────────────────
//   Position (per axis group: horizontal vector, vertical scalar), e = p_sp − p:
//       v_p = sqrtCtrl(e; K_p, a_brake) = K_p·e                         for |e| ≤ a_brake/K_p²
//           = sign(e)·√(2·a_brake·(|e| − a_brake/(2K_p²)))               otherwise
//     (C¹-continuous at the junction). The square-root branch is the speed from which the vehicle can
//     stop over |e| at a constant deceleration a_brake (v² = 2 a s), so large steps do not overshoot
//     even though the velocity loop is limited to accMax; small errors see the linear P law.
//     a_brake = brakeAccFrac·accMax (default 0.5, margin for the velocity-loop and thrust lag).
//     Setting sqrtBrake = false gives PX4's pure P law. Axes with a NaN/undefined position setpoint get
//     no position term (velocity control on that axis).
//   Velocity setpoint: v_sp = v_p + v_ff (v_ff = velSp + velFF). Horizontal limit with PX4
//     ControlMath::constrainXY — the position-error component has priority over the feed-forward;
//     vertical v_sp,z ∈ [−velMax.up, +velMax.down] (NED: negative = climb).
//   Velocity PID → acceleration: a = K_v ⊙ (v_sp − v) + I − K_d ⊙ a_meas + a_ff.
//   Limits, applied in this priority order (vertical first, as PX4 "prioritize vertical control"):
//     1. a_z ∈ [−accMax.v, min(accMax.down, (1 − thrMin)·g)]  (thrust never below thrMin·m·g),
//     2. |a_xy| ≤ accMax.h,
//     3. tilt of the resulting specific force f = a − g e_z = (a_x, a_y, a_z − g): the thrust vector
//        must satisfy |f_xy| ≤ (g − a_z)·tan(tiltMax); a_xy is scaled down to meet it (vertical kept).
//   Anti-windup: horizontal — Rundqwist (1990) tracking, the integrator input is
//     e_v,xy − (2/K_v,h)·(a_xy,unsat − a_xy,sat) (PX4 gain); |I_xy| ≤ accMax.h.
//     Vertical — conditional integration (stop integrating when a_z is saturated and the error pushes
//     further into the limit, PX4) and |I_z| ≤ intMaxV (default g/2).
//   The output acceleration setpoint is the one actually achievable after limits; the integrator
//   (controller.js) converts it to the desired specific force f_des = a_sp − g and an attitude via
//   attitude.attitudeFromThrustAndYaw(f_des/|f_des|, ψ).
//
// ── STEP-RESPONSE NOTE (linear range, no limits, no lag) ────────────────────────────────────────────
//   s³ + K_v s² + (K_i + K_v K_p) s + K_i K_p = 0, zero at −K_i/K_v. With the default horizontal gains
//   (K_p 0.9, K_v 1.8, K_i 0.4) the roots are −0.214 and −0.79 ± 1.02j (ζ = 0.61); the real pole is
//   almost cancelled by the zero (−0.222), so the response is ≈ 2nd order with ≈ 9 % overshoot.
//
// ── MANUAL MAPPER (PX4 "Position" flight mode, FlightTaskManualPosition / StickAccelerationXY simplified) ─
//   Sticks ∈ [−1, 1] {roll, pitch, yaw, throttle} → deadzone + cubic expo → velocity setpoint in the
//   heading frame (pitch forward = +forward, roll right = +right, throttle up = climb), yaw rate.
//   Centred sticks: velocity setpoint 0 (brake) and, once the speed has dropped below holdSpeed, the
//   position (horizontal) / altitude (vertical) is latched and held by the position loop.

import { G0, clamp } from '../core/math.js';

const pair = (x, def) => (x == null ? [def, def] : typeof x === 'number' ? [x, x] : [x[0], x[1]]);
const fin = (x) => typeof x === 'number' && Number.isFinite(x);

/**
 * Square-root controller (ArduPilot AC_AttitudeControl::sqrt_controller, continuous form).
 * @param {number} e  error (any sign)
 * @param {number} k  linear gain (1/s)
 * @param {number} a  acceleration limit (> 0) of the square-root region; a ≤ 0 or ∞ → pure P
 * @returns {number} rate command
 */
export function sqrtController(e, k, a) {
  if (!(a > 0) || !Number.isFinite(a)) return k * e;
  if (!(k > 0)) {
    const s = Math.sqrt(2 * a * Math.abs(e));
    return e >= 0 ? s : -s;
  }
  const lin = a / (k * k);
  if (e > lin) return Math.sqrt(2 * a * (e - lin / 2));
  if (e < -lin) return -Math.sqrt(2 * a * (-e - lin / 2));
  return k * e;
}

/**
 * PX4 ControlMath::constrainXY: returns v0 + v1 limited to norm `max`, giving priority to v0.
 * Writes into out (2-vector) and returns it.
 */
export function constrainXY(v0x, v0y, v1x, v1y, max, out = [0, 0]) {
  const sx = v0x + v1x, sy = v0y + v1y;
  const ns = Math.hypot(sx, sy);
  if (ns <= max) { out[0] = sx; out[1] = sy; return out; }
  const n0 = Math.hypot(v0x, v0y);
  if (n0 >= max) {
    const k = n0 > 0 ? max / n0 : 0;
    out[0] = v0x * k; out[1] = v0y * k;
    return out;
  }
  const n1 = Math.hypot(v1x, v1y);
  if (n1 < 1e-12) { out[0] = v0x; out[1] = v0y; return out; }
  // find s ≥ 0 with |v0 + s·v1| = max (positive root of a quadratic)
  const a = n1 * n1, b = 2 * (v0x * v1x + v0y * v1y), c = n0 * n0 - max * max;
  const s = (-b + Math.sqrt(Math.max(0, b * b - 4 * a * c))) / (2 * a);
  out[0] = v0x + s * v1x; out[1] = v0y + s * v1y;
  return out;
}

export class McPositionController {
  /**
   * @param {object} o
   * @param {number[]} [o.kPos=[0.95,1.0]]  position gains [horizontal, vertical] (1/s)
   * @param {number[]} [o.kVel=[1.8,4.0]]   velocity P gains (1/s)
   * @param {number[]} [o.kVelI=[0.4,2.0]]  velocity I gains (1/s²)
   * @param {number[]} [o.kVelD=[0,0]]      velocity D gains on measured acceleration (–), needs state.acc
   * @param {{h:number, up:number, down:number}} [o.velMax]  velocity limits (m/s)
   * @param {{h:number, v:number, down?:number}} [o.accMax] acceleration limits (m/s²)
   * @param {number} [o.tiltMax=45°]        maximum thrust tilt from vertical (rad)
   * @param {number} [o.thrMin=0.12]        minimum thrust as a fraction of m·g (limits downward acc)
   * @param {boolean} [o.sqrtBrake=true]    square-root braking law on the position error
   * @param {number} [o.brakeAccFrac=0.5]   a_brake = brakeAccFrac·accMax
   * @param {number} [o.intMaxV=g/2]        vertical integrator limit (m/s²)
   * @param {number} [o.g=G0]
   */
  constructor({ kPos = [0.95, 1.0], kVel = [1.8, 4.0], kVelI = [0.4, 2.0], kVelD = [0, 0],
    velMax = { h: 12, up: 3, down: 1.5 }, accMax = { h: 5, v: 4 }, tiltMax = 45 * Math.PI / 180,
    thrMin = 0.12, sqrtBrake = true, brakeAccFrac = 0.5, intMaxV = null, g = G0 } = {}) {
    this.kPos = pair(kPos, 0); this.kVel = pair(kVel, 0); this.kVelI = pair(kVelI, 0); this.kVelD = pair(kVelD, 0);
    this.velMax = { h: velMax.h ?? 12, up: velMax.up ?? 3, down: velMax.down ?? 1.5 };
    this.accMax = { h: accMax.h ?? 5, v: accMax.v ?? 4, down: accMax.down ?? accMax.v ?? 4 };
    this.tiltMax = tiltMax;
    this.thrMin = thrMin;
    this.sqrtBrake = sqrtBrake;
    this.brakeAccFrac = brakeAccFrac;
    this.g = g;
    this.intMaxV = intMaxV ?? 0.5 * g;
    this.velInt = [0, 0, 0];
    this.sat = { velH: false, velV: false, accH: false, accV: false, tilt: false };
    this._xy = [0, 0];
  }

  /** Reset the velocity integrator (optionally to a given acceleration bias [3]). */
  reset(intInit = null) {
    this.velInt[0] = intInit ? intInit[0] : 0;
    this.velInt[1] = intInit ? intInit[1] : 0;
    this.velInt[2] = intInit ? intInit[2] : 0;
  }

  /**
   * @param {number} dt  time step (s)
   * @param {{pos:number[], vel:number[], acc?:number[]}} state  NED position/velocity (acc for D term)
   * @param {object} sp  setpoints: posSp?[3] (NaN/null per axis = no position control on it),
   *   velSp?[3], velFF?[3] (both added to the position-loop output), accFF?[3]; optional per-call
   *   limit overrides velMaxH, velMaxUp, velMaxDown, accMaxH, accMaxV, tiltMax.
   * @returns {{accSpNED:number[], velSpNED:number[], thrustDirNED:number[], tilt:number, sat:object}}
   */
  update(dt, state, sp = {}) {
    const { pos, vel } = state;
    const g = this.g;
    const velMaxH = fin(sp.velMaxH) ? sp.velMaxH : this.velMax.h;
    const velUp = fin(sp.velMaxUp) ? sp.velMaxUp : this.velMax.up;
    const velDown = fin(sp.velMaxDown) ? sp.velMaxDown : this.velMax.down;
    const accH = fin(sp.accMaxH) ? sp.accMaxH : this.accMax.h;
    const accV = fin(sp.accMaxV) ? sp.accMaxV : this.accMax.v;
    const accDown = fin(sp.accMaxV) ? sp.accMaxV : this.accMax.down;
    const tiltMax = fin(sp.tiltMax) ? sp.tiltMax : this.tiltMax;
    const [kph, kpv] = this.kPos, [kvh, kvv] = this.kVel, [kih, kiv] = this.kVelI, [kdh, kdv] = this.kVelD;

    // ---- position loop
    const ps = sp.posSp;
    let vpx = 0, vpy = 0, vpz = 0;
    if (ps) {
      const hx = fin(ps[0]), hy = fin(ps[1]);
      if (hx && hy) {
        const ex = ps[0] - pos[0], ey = ps[1] - pos[1];
        const d = Math.hypot(ex, ey);
        if (d > 0) {
          const s = this.sqrtBrake ? sqrtController(d, kph, this.brakeAccFrac * accH) : kph * d;
          vpx = (ex / d) * s; vpy = (ey / d) * s;
        }
      } else {
        if (hx) vpx = kph * (ps[0] - pos[0]);
        if (hy) vpy = kph * (ps[1] - pos[1]);
      }
      if (fin(ps[2])) {
        const ez = ps[2] - pos[2];
        // braking a descent needs upward acc (accV), braking a climb needs downward acc (accDown)
        const ab = this.brakeAccFrac * (ez > 0 ? accV : Math.min(accDown, (1 - this.thrMin) * g));
        vpz = this.sqrtBrake ? sqrtController(ez, kpv, ab) : kpv * ez;
      }
    }
    let ffx = 0, ffy = 0, ffz = 0;
    for (const f of [sp.velSp, sp.velFF]) {
      if (!f) continue;
      if (fin(f[0])) ffx += f[0];
      if (fin(f[1])) ffy += f[1];
      if (fin(f[2])) ffz += f[2];
    }
    const vxy = constrainXY(vpx, vpy, ffx, ffy, velMaxH, this._xy);
    const vspx = vxy[0], vspy = vxy[1];
    const vzRaw = vpz + ffz;
    const vspz = clamp(vzRaw, -velUp, velDown);
    this.sat.velH = Math.hypot(vpx + ffx, vpy + ffy) > velMaxH + 1e-9;
    this.sat.velV = vzRaw !== vspz;

    // ---- velocity PID
    const evx = vspx - vel[0], evy = vspy - vel[1], evz = vspz - vel[2];
    const am = state.acc;
    const aff = sp.accFF;
    const ux = kvh * evx + this.velInt[0] - (am ? kdh * am[0] : 0) + (aff && fin(aff[0]) ? aff[0] : 0);
    const uy = kvh * evy + this.velInt[1] - (am ? kdh * am[1] : 0) + (aff && fin(aff[1]) ? aff[1] : 0);
    const uz = kvv * evz + this.velInt[2] - (am ? kdv * am[2] : 0) + (aff && fin(aff[2]) ? aff[2] : 0);

    // ---- limits: vertical first
    const azMax = Math.min(accDown, (1 - this.thrMin) * g);
    const az = clamp(uz, -accV, azMax);
    this.sat.accV = az !== uz;
    let ax = ux, ay = uy;
    const nh = Math.hypot(ax, ay);
    let lim = accH;
    const fUp = g - az; // upward specific force (> 0 since az ≤ (1 − thrMin) g)
    const tiltLim = fUp * Math.tan(Math.min(tiltMax, 89.9 * Math.PI / 180));
    this.sat.tilt = nh > tiltLim && tiltLim < accH;
    if (tiltLim < lim) lim = tiltLim;
    this.sat.accH = nh > accH;
    if (nh > lim) { const k = lim / nh; ax *= k; ay *= k; }

    // ---- integrator update with anti-windup
    if (dt > 0) {
      const arw = kvh > 0 ? 2 / kvh : 0;
      const ix = evx - arw * (ux - ax), iy = evy - arw * (uy - ay);
      this.velInt[0] += kih * ix * dt;
      this.velInt[1] += kih * iy * dt;
      const ni = Math.hypot(this.velInt[0], this.velInt[1]);
      if (ni > accH) { this.velInt[0] *= accH / ni; this.velInt[1] *= accH / ni; }
      // vertical: conditional integration
      const pushHigh = uz > azMax && evz > 0; // wants more downward acc than allowed
      const pushLow = uz < -accV && evz < 0; // wants more upward acc than allowed
      if (!pushHigh && !pushLow) this.velInt[2] = clamp(this.velInt[2] + kiv * evz * dt, -this.intMaxV, this.intMaxV);
    }

    const fz = az - g;
    const fn = Math.hypot(ax, ay, fz);
    return {
      accSpNED: [ax, ay, az],
      velSpNED: [vspx, vspy, vspz],
      thrustDirNED: [ax / fn, ay / fn, fz / fn],
      tilt: Math.atan2(Math.hypot(ax, ay), -fz),
      sat: { ...this.sat },
    };
  }
}

/** Stick shaping: deadzone (rescaled so the output is continuous) followed by cubic expo. */
export function stickShape(x, deadzone = 0.08, expo = 0.4) {
  if (!fin(x)) return 0;
  const xs = clamp(x, -1, 1);
  const a = Math.abs(xs);
  if (a <= deadzone) return 0;
  const y = (a - deadzone) / (1 - deadzone);
  const e = clamp(expo, 0, 1);
  return Math.sign(xs) * ((1 - e) * y + e * y * y * y);
}

export class ManualMcMapper {
  /**
   * @param {object} o
   * @param {number} [o.velMaxH=6] @param {number} [o.velUp=2.5] @param {number} [o.velDown=1.5]  (m/s)
   * @param {number} [o.yawRateMax=60°/s] (rad/s)
   * @param {number} [o.deadzone=0.08] @param {number} [o.expo=0.4]
   * @param {number} [o.holdSpeedH=0.5] @param {number} [o.holdSpeedV=0.3]  speeds below which position/
   *   altitude are latched once the sticks are centred (m/s)
   */
  constructor({ velMaxH = 6, velUp = 2.5, velDown = 1.5, yawRateMax = Math.PI / 3, deadzone = 0.08, expo = 0.4,
    holdSpeedH = 0.5, holdSpeedV = 0.3 } = {}) {
    Object.assign(this, { velMaxH, velUp, velDown, yawRateMax, deadzone, expo, holdSpeedH, holdSpeedV });
    this.reset();
  }

  /** @param {{pos?:number[], yaw?:number}} [state] */
  reset(state = null) {
    this.holdXY = state && state.pos ? [state.pos[0], state.pos[1]] : null;
    this.holdZ = state && state.pos ? state.pos[2] : null;
    this.yawSp = state && fin(state.yaw) ? state.yaw : null;
  }

  /**
   * @param {number} dt
   * @param {{roll?:number, pitch?:number, yaw?:number, throttle?:number}} sticks  ∈ [−1, 1]
   * @param {{pos:number[], vel:number[], yaw:number}} state
   * @returns {{posSp:number[], velFF:number[], yawSp:number, yawRateSp:number, holding:{xy:boolean, z:boolean}}}
   *   posSp has NaN on axes that are not latched (feed it to McPositionController as posSp with velFF).
   */
  update(dt, sticks, state) {
    const s = sticks || {};
    const r = stickShape(s.roll, this.deadzone, this.expo);
    const p = stickShape(s.pitch, this.deadzone, this.expo);
    const y = stickShape(s.yaw, this.deadzone, this.expo);
    const t = stickShape(s.throttle, this.deadzone, this.expo);
    if (this.yawSp == null) this.yawSp = fin(state.yaw) ? state.yaw : 0;
    const yawRateSp = y * this.yawRateMax;
    if (y !== 0) this.yawSp = state.yaw + yawRateSp * dt; // follow the vehicle while the stick is deflected
    let psi = this.yawSp;
    psi = Math.atan2(Math.sin(psi), Math.cos(psi));
    this.yawSp = psi;
    const ch = Math.cos(state.yaw), sh = Math.sin(state.yaw);
    // horizontal: stick vector limited to the unit disc
    let vf = p, vr = r;
    const n = Math.hypot(vf, vr);
    if (n > 1) { vf /= n; vr /= n; }
    vf *= this.velMaxH; vr *= this.velMaxH;
    const velFF = [vf * ch - vr * sh, vf * sh + vr * ch, t > 0 ? -t * this.velUp : -t * this.velDown];
    const gs = Math.hypot(state.vel[0], state.vel[1]);
    if (n > 0) this.holdXY = null;
    else if (!this.holdXY && gs < this.holdSpeedH) this.holdXY = [state.pos[0], state.pos[1]];
    if (t !== 0) this.holdZ = null;
    else if (this.holdZ == null && Math.abs(state.vel[2]) < this.holdSpeedV) this.holdZ = state.pos[2];
    const posSp = [this.holdXY ? this.holdXY[0] : NaN, this.holdXY ? this.holdXY[1] : NaN, this.holdZ ?? NaN];
    return { posSp, velFF, yawSp: this.yawSp, yawRateSp, holding: { xy: !!this.holdXY, z: this.holdZ != null } };
  }
}
