// Fixed-wing outer loops: TECS (longitudinal), L1 lateral guidance, coordinated-turn attitude setpoint.
//
// ── TECS (Lambregts 1983, "Vertical flight path and speed control autopilot design using total energy
//    principles", AIAA 83-2239; PX4 lib/tecs/TECS.cpp v1.15 structure) ──────────────────────────────────
//   Specific (per unit mass) energy rates, with ḣ = V sinγ:
//       Ṡ  = g ḣ + V V̇            total energy rate       (= V (T − D)/m for thrust along the velocity)
//       Ḃ  = w_p g ḣ − w_k V V̇      energy balance rate     (exchanged by pitch at constant thrust)
//   weights from the speed weight w ∈ [0, 2]: w_p = clamp(2 − w, 0, 1), w_k = clamp(w, 0, 1)
//   (w = 1: both; w = 2: pitch controls speed only; w = 0: pitch controls height only).
//   Reference rates: ḣ_sp = K_h (h_sp − h) + k_ff ḣ_sp,ext,  K_h = 1/timeConstAlt, limited to
//   [−sinkRateMax, climbRateMax];  V̇_sp = K_V (V_sp − V), K_V = 1/timeConstSpeed, limited to
//   ±min(accMax, ½ g climbMax / V) (a speed change may use at most half the climb capability, PX4).
//   ḣ_sp is slew-limited, |ḧ_sp| ≤ hAccMax (a first-order reference model, as PX4's altitude trajectory
//   generator), so a height step does not demand an instantaneous flight-path change.
//   Ṡ_sp = g ḣ_sp + V V̇_sp ∈ [−g sinkMin, g climbMax].
//   THRUST (newtons) — the longitudinal force balance m V̇ = T − D − m g sinγ gives T = D + m Ṡ/V, so
//       T = D̂ + (m/V)·Ṡ_sp + K_Tp (m/V)(Ṡ_sp − Ṡ),     D̂ = D_model(V) + I_T,   İ_T = K_Ti (m/V)(Ṡ_sp − Ṡ)
//   i.e. a PI on the energy-rate error with the feed-forward "trim" m g (γ_sp + V̇_sp/g) and a drag
//   integrator I_T (which converges to the true drag − model, and absorbs thrust-model errors).
//   PITCH — climb angle maps to balance rate via ∂Ḃ/∂γ = w_p g V, so (θ = γ + α):
//       θ_sp = (Ḃ_sp + K_θp (Ḃ_sp − Ḃ))/(g V) + I_θ,     İ_θ = K_θi (Ḃ_sp − Ḃ)/(g V)
//   where I_θ converges to the trim angle of attack (plus any pitch-tracking offset).
//   Airspeed setpoint V_sp ∈ [Vmin, Vmax] (Vmin only when configured explicitly).
//   Limits: thrust ∈ [thrustMin, thrustMax], θ ∈ [pitchMin, pitchMax], |θ̇_sp| ≤ vertAccMax/V (PX4
//   FW_T_VERT_ACC); integrators are frozen while their output saturates in the direction of the error.
//   UNDERSPEED PROTECTION (PX4 TECSControl::_detectUnderspeed): ratio r = 1 − clamp((V − V_full)/
//   (V_min − V_full), 0, 1); the speed weight is blended toward 2 (pitch → pure speed control) and the
//   thrust toward thrustMax by r, so airspeed is recovered at the expense of height.
//   Per-update overrides (sp.VminSp: airspeed-setpoint floor; sp.VusOnset / sp.VusFull: underspeed onset and
//   full-underspeed airspeeds) let the caller schedule them with the stall speed, density, load factor and
//   turbulence (PX4 FW_AIRSPD_STALL / load-factor-adjusted tas_min / FW_WIND_ARSP_SC).
//   Validation: tests/fw.test.js flies a point-mass longitudinal aircraft (drag polar
//   C_D = C_D0 + k C_L², thrust and pitch-attitude lags) through +20 m and +3 m/s steps.
//
// ── LATERAL GUIDANCE (L1: Park, Deyst & How 2004, "A new nonlinear guidance logic for trajectory
//    tracking", AIAA 2004-4900; PX4 ECL_L1_Pos_Controller) ───────────────────────────────────────────
//   L1 distance L1 = (ζ T/π)·V_g (T = period, ζ = damping), lateral acceleration
//       a = K_L1 V_g² sin η / L1,  K_L1 = 4ζ²  (ζ = 1/√2 gives Park's a = 2V²sinη/L1),
//   η = χ_d − χ (bounded to ±90°), χ = ground course. Linearised about a straight path (ė = −V δ,
//   V δ̇ = a, η ≈ e/L1 − δ): ë + (K_L1 V/L1) ė + (K_L1 V²/L1²) e = 0, i.e. ω_n = 2ζV/L1 = 2π/T and
//   damping exactly ζ — T is the natural period of the cross-track response.
//   Straight line A→B (infinite line): signed cross-track e = (P − A) × û (positive left of track),
//       χ_d = χ_AB + asin(clamp(e/L1, ±sin45°))   (intercept angle limited to 45°, PX4).
//   Loiter (centre c, radius R, dir +1 = clockwise seen from above): PX4 logic — capture mode flies
//   the L1 law toward the centre while outside and converging; circle mode uses a PD law on the radial
//   error d − R (ω = 2π/T): a = dir·(ω²(d − R) + 2ζω ḋ + V_t²/max(R/2, d)), ḋ = outward radial speed,
//   V_t = tangential ground speed (centripetal feed-forward; the PD term is not allowed to turn the
//   wrong way), switching to the capture law when that is the gentler command outside the circle.
//   Course hold: χ_d given.
//   Roll from lateral acceleration in a coordinated turn (L sinφ = m a, L cosφ = m g): φ = atan(a/g),
//   limited to ±rollMax.
//
// ── COORDINATED TURN (FwAttitudeSetpoint) ─────────────────────────────────────────────────────────
//   Steady coordinated turn with zero sideslip: heading rate χ̇ = g tanφ / V (exact for any climb angle
//   since L cosφ = m g cosγ and χ̇ = L sinφ/(m V cosγ)). Body rates for the Euler kinematics with
//   φ̇ = θ̇ = 0:  p = −ψ̇ sinθ,  q = ψ̇ sinφ cosθ,  r = ψ̇ cosφ cosθ  (= g sinφ cosθ / V, research 03 §5).
//   `yawRateFF` (to AttitudeController.rateSetpoint, a world-z rate) = g·tanφ·cosθ/V, the PX4 ECL yaw
//   controller convention (the extra cosθ slightly reduces the feed-forward at high pitch; it is what
//   controller.js uses). `bodyRateFF` gives the exact kinematic body rates for ψ̇ = g tanφ/V.

import { G0, clamp, wrapPi, qFromEuler } from '../core/math.js';

const fin = (x) => typeof x === 'number' && Number.isFinite(x);

export class Tecs {
  /**
   * @param {object} o
   * @param {number} o.mass                    aircraft mass (kg) — thrust output is in newtons
   * @param {number} [o.timeConstAlt=5]        height time constant (s)  (PX4 FW_T_ALT_TC)
   * @param {number} [o.timeConstSpeed=5]      speed time constant (s)   (PX4 FW_T_TAS_TC)
   * @param {number} [o.hDotFF=0.3]            feed-forward fraction of an external ḣ setpoint (FW_T_HRATE_FF)
   * @param {number} [o.climbRateMax=3]        max commanded climb rate (m/s)  (FW_T_CLMB_R_SP)
   * @param {number} [o.sinkRateMax=2]         max commanded sink rate (m/s)   (FW_T_SINK_R_SP)
   * @param {number} [o.climbMax=5]            climb capability at full thrust (m/s) → Ṡ_sp upper bound
   * @param {number} [o.sinkMin=2]             sink rate at idle (m/s) → Ṡ_sp lower bound
   * @param {number} [o.accMax=1.5]            |V̇_sp| limit (m/s²)
   * @param {number} [o.pitchMin=-15°] @param {number} [o.pitchMax=20°]  (rad)
   * @param {number} [o.vertAccMax=7]          pitch-setpoint slew |θ̇| ≤ vertAccMax/V (m/s²)
   * @param {number} [o.hAccMax=1.5]           climb-rate reference slew |ḧ_sp| ≤ hAccMax (m/s²)
   * @param {number} [o.thrustMin=0] @param {number} [o.thrustMax=m·g]  (N); can be overridden per update
   * @param {number} [o.speedWeight=1]         0..2
   * @param {number} [o.kThrP=0.5] @param {number} [o.kThrI=0.5]      energy-rate PI (–, 1/s)
   * @param {number} [o.kPitchP=0.5] @param {number} [o.kPitchI=0.5]  balance-rate PI (–, 1/s)
   * @param {number|null} [o.Vmin]             minimum airspeed (m/s): underspeed onset AND lower clamp of the
   *                                            airspeed setpoint; default (null) 0.8·V_sp, no clamp
   * @param {number|null} [o.underspeedBand]   V_min − V_full (m/s); default 0.15·V_sp
   * @param {boolean} [o.underspeed=true]
   * @param {number} [o.Vmax=Infinity]         airspeed setpoint upper clamp
   * @param {(V:number)=>number} [o.dragModel] optional drag feed-forward D(V) in N (level flight)
   * @param {number} [o.g=G0]
   */
  constructor(o = {}) {
    if (!(o.mass > 0)) throw new Error('Tecs: mass (kg) is required');
    this.m = o.mass;
    this.g = o.g ?? G0;
    this.Kh = 1 / (o.timeConstAlt ?? 5);
    this.KV = 1 / (o.timeConstSpeed ?? 5);
    this.hDotFF = o.hDotFF ?? 0.3;
    this.climbRateMax = o.climbRateMax ?? 3;
    this.sinkRateMax = o.sinkRateMax ?? 2;
    this.climbMax = o.climbMax ?? 5;
    this.sinkMin = o.sinkMin ?? 2;
    this.accMax = o.accMax ?? 1.5;
    this.pitchMin = o.pitchMin ?? -15 * Math.PI / 180;
    this.pitchMax = o.pitchMax ?? 20 * Math.PI / 180;
    this.vertAccMax = o.vertAccMax ?? 7;
    this.hAccMax = o.hAccMax ?? 1.5;
    this.thrustMin = o.thrustMin ?? 0;
    this.thrustMax = fin(o.thrustMax) ? o.thrustMax : this.m * this.g;
    this.speedWeight = clamp(o.speedWeight ?? 1, 0, 2);
    this.kThrP = o.kThrP ?? 0.5;
    this.kThrI = o.kThrI ?? 0.5;
    this.kPitchP = o.kPitchP ?? 0.5;
    this.kPitchI = o.kPitchI ?? 0.5;
    this.Vmin = o.Vmin ?? null;
    this.underspeedBand = o.underspeedBand ?? null;
    this.underspeedEnabled = o.underspeed ?? true;
    this.Vmax = o.Vmax ?? Infinity;
    this.dragModel = typeof o.dragModel === 'function' ? o.dragModel : null;
    this.Vfloor = o.Vfloor ?? 3; // floor for divisions by V (m/s)
    this.reset();
  }

  /**
   * Initialise integrators for a bumpless start. trim = { thrust (N), pitch (rad), h, V, hDot? }.
   * I_T = thrust − D_model(V) − m g γ (γ = asin(ḣ/V)), I_θ = pitch − γ (≈ trim angle of attack).
   */
  reset(trim = {}) {
    const V = Math.max(fin(trim.V) ? trim.V : 15, this.Vfloor);
    const gam = fin(trim.hDot) ? Math.asin(clamp(trim.hDot / V, -1, 1)) : 0;
    const Dm = this.dragModel ? this.dragModel(V) : 0;
    this.IT = fin(trim.thrust) ? trim.thrust - Dm - this.m * this.g * Math.sin(gam) : 0;
    this.Itheta = fin(trim.pitch) ? trim.pitch - gam : 0;
    this.thetaSp = fin(trim.pitch) ? trim.pitch : null;
    this.out = { thrust: fin(trim.thrust) ? trim.thrust : 0, pitchSp: this.thetaSp ?? 0 };
    this.underspeedRatio = 0;
    this.hDotSpPrev = fin(trim.hDot) ? trim.hDot : 0;
  }

  /**
   * @param {number} dt
   * @param {{h:number, hDot:number, V:number, Vdot:number}} st   height (m, up), climb rate (m/s),
   *        true airspeed (m/s), airspeed rate (m/s²)
   * @param {{hSp:number, Vsp:number, hDotSp?:number, thrustMax?:number, thrustMin?:number}} sp
   * @returns {{thrust:number, pitchSp:number, hDotSp:number, VdotSp:number, steRateSp:number, steRate:number,
   *            sebRateSp:number, sebRate:number, underspeedRatio:number, saturated:{thrust:boolean, pitch:boolean},
   *            dragEstimate:number, Vsp:number}}  (Vsp = airspeed setpoint actually used, after [Vmin, Vmax])
   */
  update(dt, st, sp) {
    const g = this.g, m = this.m;
    const V = Math.max(fin(st.V) ? st.V : this.Vfloor, this.Vfloor);
    const hDot = fin(st.hDot) ? st.hDot : 0;
    const Vdot = fin(st.Vdot) ? st.Vdot : 0;
    const Tmax = fin(sp.thrustMax) ? sp.thrustMax : this.thrustMax;
    const Tmin = Math.min(fin(sp.thrustMin) ? sp.thrustMin : this.thrustMin, Tmax);
    // airspeed-setpoint limits (PX4 TECS: constrain(tas_sp, tas_min, tas_max)). With an explicit Vmin a
    // setpoint below it would otherwise sit inside the underspeed band for ever: the blend toward
    // full thrust / speed-only pitch never fades and NEITHER target is reached (steady height error).
    let Vsp = fin(sp.Vsp) ? sp.Vsp : V;
    if (fin(this.Vmin)) Vsp = Math.max(Vsp, this.Vmin);
    if (fin(sp.VminSp)) Vsp = Math.max(Vsp, sp.VminSp);
    Vsp = Math.min(Vsp, this.Vmax);
    const hSp = fin(sp.hSp) ? sp.hSp : st.h;

    // ---- underspeed detection
    let r = 0;
    if (this.underspeedEnabled) {
      if (fin(sp.VusOnset) && fin(sp.VusFull) && sp.VusOnset > sp.VusFull) {
        r = 1 - clamp((V - sp.VusFull) / (sp.VusOnset - sp.VusFull), 0, 1);
      } else {
        const Vmin = this.Vmin ?? 0.8 * Vsp;
        const band = Math.max(this.underspeedBand ?? 0.15 * Vsp, 1e-3);
        r = 1 - clamp((V - (Vmin - band)) / band, 0, 1);
      }
    }
    this.underspeedRatio = r;
    const w = this.speedWeight + r * (2 - this.speedWeight);
    const wp = clamp(2 - w, 0, 1), wk = clamp(w, 0, 1);

    // ---- reference rates
    let hDotSp = this.Kh * (hSp - st.h) + (fin(sp.hDotSp) ? this.hDotFF * sp.hDotSp : 0);
    hDotSp = clamp(hDotSp, -this.sinkRateMax, this.climbRateMax);
    // vertical-acceleration limit on the climb-rate reference (reference model, |ḧ_sp| ≤ hAccMax)
    if (this.hDotSpPrev != null && dt > 0) {
      const dmax = this.hAccMax * dt;
      hDotSp = clamp(hDotSp, this.hDotSpPrev - dmax, this.hDotSpPrev + dmax);
    }
    this.hDotSpPrev = hDotSp;
    const aLim = Math.min(this.accMax, (0.5 * g * this.climbMax) / V);
    const VdotSp = clamp(this.KV * (Vsp - V), -aLim, aLim);
    const steRateSp = clamp(g * hDotSp + V * VdotSp, -g * this.sinkMin, g * this.climbMax);
    const steRate = g * hDot + V * Vdot;
    const sebRateSp = wp * g * hDotSp - wk * V * VdotSp;
    const sebRate = wp * g * hDot - wk * V * Vdot;

    // ---- thrust: PI on the total-energy-rate error with drag integrator
    const eS = steRateSp - steRate;
    const Dm = this.dragModel ? this.dragModel(V) : 0;
    const Tunsat = Dm + this.IT + (m / V) * (steRateSp + this.kThrP * eS);
    let T = (1 - r) * Tunsat + r * Tmax;
    const Tc = clamp(T, Tmin, Tmax);
    const satT = Tc !== T;
    T = Tc;
    // integrator: freeze when saturated in the error direction; keep the drag estimate bounded
    const dIT = this.kThrI * (m / V) * eS * dt;
    if (!((Tunsat >= Tmax && dIT > 0) || (Tunsat <= Tmin && dIT < 0)) && r < 1) {
      this.IT = clamp(this.IT + dIT * (1 - r), Tmin - Dm - m * g, Tmax - Dm + m * g);
    }

    // ---- pitch: PI on the energy-balance-rate error
    const eB = sebRateSp - sebRate;
    const gV = g * V;
    let th = (sebRateSp + this.kPitchP * eB) / gV + this.Itheta;
    const thUnsat = th;
    th = clamp(th, this.pitchMin, this.pitchMax);
    const dI = (this.kPitchI * eB / gV) * dt;
    if (!((thUnsat >= this.pitchMax && dI > 0) || (thUnsat <= this.pitchMin && dI < 0))) {
      this.Itheta = clamp(this.Itheta + dI, this.pitchMin - 0.5, this.pitchMax + 0.5);
    }
    // pitch-setpoint slew limit
    if (this.thetaSp != null && dt > 0) {
      const maxStep = (this.vertAccMax / V) * dt;
      th = clamp(th, this.thetaSp - maxStep, this.thetaSp + maxStep);
    }
    const satP = th !== thUnsat;
    this.thetaSp = th;

    this.out = {
      thrust: T, pitchSp: th, hDotSp, VdotSp, steRateSp, steRate, sebRateSp, sebRate,
      underspeedRatio: r, saturated: { thrust: satT, pitch: satP }, dragEstimate: Dm + this.IT, Vsp,
    };
    return this.out;
  }
}

export class LateralGuidance {
  /**
   * @param {object} o
   * @param {number} [o.period=15]    L1 period (s)
   * @param {number} [o.damping=0.75] L1 damping
   * @param {number} [o.rollMax=30°]  (rad)
   * @param {number} [o.Vmin=3]       floor on ground speed for the guidance (m/s)
   * @param {number} [o.g=G0]
   */
  constructor({ period = 15, damping = 0.75, rollMax = 30 * Math.PI / 180, Vmin = 3, g = G0 } = {}) {
    this.period = period;
    this.damping = damping;
    this.rollMax = rollMax;
    this.Vmin = Vmin;
    this.g = g;
    this.KL1 = 4 * damping * damping;
    this.state = { mode: 'none', crossTrack: 0, L1: 0, eta: 0, latAcc: 0 };
  }

  /** L1 distance at ground speed Vg (m). */
  l1Distance(Vg) { return (this.damping * this.period / Math.PI) * Vg; }

  /**
   * @param {{posNED:number[], velNED:number[], V?:number}} st  (only the horizontal components are used)
   * @param {object} target  one of { lineStart, lineEnd } ([n,e] or [n,e,d]), { center, radius, dir } (dir +1 =
   *   clockwise from above), or { course } (rad)
   * @returns {{rollSp:number, courseSp:number, latAcc:number, crossTrack:number, mode:string}}
   */
  update(st, target) {
    if (!target) target = {}; // no target → mode 'none' (wings level), never a TypeError
    const p = st.posNED, v = st.velNED;
    let vn = v[0], ve = v[1];
    let Vg = Math.hypot(vn, ve);
    let chi;
    if (Vg < 1e-3) {
      // no ground track yet: assume flying toward the target course with airspeed
      chi = fin(target.course) ? target.course : 0;
      Vg = Math.max(st.V || 0, this.Vmin);
      vn = Vg * Math.cos(chi); ve = Vg * Math.sin(chi);
    } else chi = Math.atan2(ve, vn);
    const Vgu = Math.max(Vg, this.Vmin);
    const L1 = this.l1Distance(Vgu);
    const K = this.KL1;
    let a = 0, courseSp = chi, xt = 0, mode = 'course', eta = 0;

    if (target && target.lineStart && target.lineEnd) {
      mode = 'line';
      const A = target.lineStart, B = target.lineEnd;
      let un = B[0] - A[0], ue = B[1] - A[1];
      const nAB = Math.hypot(un, ue);
      if (nAB < 1e-9) { un = Math.cos(chi); ue = Math.sin(chi); } else { un /= nAB; ue /= nAB; }
      const rn = p[0] - A[0], re = p[1] - A[1];
      xt = rn * ue - re * un; // > 0: left of track
      const chiAB = Math.atan2(ue, un);
      const eta1 = Math.asin(clamp(xt / Math.max(L1, 0.1), -Math.SQRT1_2, Math.SQRT1_2));
      courseSp = wrapPi(chiAB + eta1);
      eta = clamp(wrapPi(courseSp - chi), -Math.PI / 2, Math.PI / 2);
      a = (K * Vgu * Vgu / L1) * Math.sin(eta);
    } else if (target && target.center && fin(target.radius)) {
      const c = target.center, R = Math.max(target.radius, 1);
      const dir = target.dir < 0 ? -1 : 1;
      let rn = p[0] - c[0], re = p[1] - c[1];
      const d = Math.hypot(rn, re);
      if (d < 1e-6) { rn = 1; re = 0; } else { rn /= d; re /= d; }
      const omega = (2 * Math.PI) / this.period;
      const Kx = omega * omega, Kv = 2 * this.damping * omega;
      // capture: L1 law toward the centre
      const xtrackVelCenter = rn * ve - re * vn; // tangential velocity, + clockwise
      const ltrackVelCenter = -(vn * rn + ve * re); // velocity toward the centre
      const etaC = clamp(Math.atan2(xtrackVelCenter, ltrackVelCenter), -Math.PI / 2, Math.PI / 2);
      const aCenter = (K * Vgu * Vgu / L1) * Math.sin(etaC);
      // circle: PD on the radial error + centripetal feed-forward
      const xtrackVelCircle = -ltrackVelCenter; // radial velocity (outward +)
      const xtrackErrCircle = d - R; // outward +
      let aPD = xtrackErrCircle * Kx + xtrackVelCircle * Kv;
      const tangentVel = xtrackVelCenter * dir;
      if (tangentVel < 0) aPD = Math.max(aPD, 0); // do not turn the wrong way
      const aCentripetal = (tangentVel * tangentVel) / Math.max(0.5 * R, R + xtrackErrCircle);
      const aCircle = dir * (aPD + aCentripetal);
      xt = xtrackErrCircle;
      if (((aCenter < aCircle && dir > 0) || (aCenter > aCircle && dir < 0)) && xtrackErrCircle > 0) {
        a = aCenter; mode = 'loiter-capture'; eta = etaC;
        courseSp = wrapPi(Math.atan2(-re, -rn)); // toward the centre
      } else {
        a = aCircle; mode = 'loiter';
        courseSp = wrapPi(Math.atan2(re, rn) + dir * Math.PI / 2); // circle tangent
      }
    } else if (target && fin(target.course)) {
      mode = 'course';
      courseSp = wrapPi(target.course);
      eta = clamp(wrapPi(courseSp - chi), -Math.PI / 2, Math.PI / 2);
      a = (K * Vgu * Vgu / L1) * Math.sin(eta);
    } else {
      mode = 'none';
      a = 0;
    }
    const rollSp = clamp(Math.atan2(a, this.g), -this.rollMax, this.rollMax);
    this.state = { mode, crossTrack: xt, L1, eta, latAcc: a };
    return { rollSp, courseSp, latAcc: a, crossTrack: xt, mode };
  }
}

/**
 * Coordinated-turn yaw-rate feed-forward in the PX4 ECL convention: g·tanφ·cosθ / V (rad/s), with the
 * roll clamped to ±80° and V floored at Vmin (see header).
 */
export function coordinatedTurnYawRate(phi, theta, V, { Vmin = 5, g = G0 } = {}) {
  const ph = clamp(phi, -80 * Math.PI / 180, 80 * Math.PI / 180);
  return (g * Math.tan(ph) * Math.cos(theta)) / Math.max(V, Vmin);
}

/** Fixed-wing attitude-setpoint helper (roll/pitch limits, current heading, turn feed-forward). */
export class FwAttitudeSetpoint {
  constructor({ rollMax = 30 * Math.PI / 180, pitchMin = -15 * Math.PI / 180, pitchMax = 20 * Math.PI / 180, Vmin = 5, g = G0 } = {}) {
    Object.assign(this, { rollMax, pitchMin, pitchMax, Vmin, g });
  }

  /**
   * @param {{rollSp:number, pitchSp:number, yaw:number, V:number, theta?:number}} a
   *   yaw = current heading (FW heading is not commanded; it follows from the coordinated turn),
   *   theta = current pitch for the feed-forward (default pitchSp)
   * @returns {{qSp:number[], rollSp:number, pitchSp:number, yawRateFF:number, headingRate:number, bodyRateFF:number[]}}
   */
  compute({ rollSp, pitchSp, yaw, V, theta }) {
    const phi = clamp(rollSp, -this.rollMax, this.rollMax);
    const th = clamp(pitchSp, this.pitchMin, this.pitchMax);
    const thFF = fin(theta) ? theta : th;
    const Vc = Math.max(V, this.Vmin);
    const psiDot = (this.g * Math.tan(phi)) / Vc; // exact steady coordinated-turn heading rate
    return {
      qSp: qFromEuler(phi, th, yaw),
      rollSp: phi,
      pitchSp: th,
      yawRateFF: coordinatedTurnYawRate(phi, thFF, V, { Vmin: this.Vmin, g: this.g }),
      headingRate: psiDot,
      bodyRateFF: [-psiDot * Math.sin(thFF), psiDot * Math.sin(phi) * Math.cos(thFF), psiDot * Math.cos(phi) * Math.cos(thFF)],
    };
  }
}

/** Functional form of FwAttitudeSetpoint.compute (default limits). */
export function fwAttitudeSetpoint(args, limits = {}) {
  return new FwAttitudeSetpoint(limits).compute(args);
}
