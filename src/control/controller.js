// FlightController: PX4-style VTOL autopilot with an INDI inner loop and WLS control allocation.
//
//   mission/manual ─► mode manager (this file) ─► outer loops (mc.js | fw.js) ─► attitude.js
//        ─► INDI increments (ΔM = I(α_des − ω̇_f), ΔF = m(f_des − f_f)) ─► WLS allocator ─► rotor Ω / servo δ
//
// INDI (incremental nonlinear dynamic inversion, Smeur et al. 2016/2020) uses the filtered measured
// angular acceleration, specific force and actuator states, so aerodynamic moments, wing lift during
// transition, CG offsets and slipstream effects never need to be modelled in the controller — only the
// control effectiveness B, which is computed from geometry/airspeed like PX4's ActuatorEffectiveness.
// On the ground (spin-up, lift-off, after touchdown) an absolute allocation of a collective thrust is used
// instead (INDI would wind up against the ground reaction).
//
// SENSING (see src/sim/simulator.js SensorModel): the controller only uses measured quantities —
//   * ω̇_f is obtained by differentiating the gyro after the SAME 2nd-order Butterworth filter that is
//     applied to the specific force and to the actuator states (filter synchronisation, Smeur 2016);
//   * rotor thrust/torque/inflow are ESTIMATED from ESC RPM telemetry through the rotor model at the
//     measured air data (no load cells), so the INDI actuator state u_f is the filtered RPM-derived thrust;
//   * the kinematic acceleration used by the back-transition decel loop is R·f_meas + g.
//
// TAILSITTER transitions (research 03 §1.6, §6.4; Smeur thesis "outer-loop INDI with a lift model"): the
// pitch attitude is not ramped open-loop. Each step the desired in-plane force (track-following
// acceleration + altitude hold) is inverted for the pitch θ and thrust T that satisfy
//     T·x_b(θ) + L(α)·l̂ + D(α)·d̂ = m(a_des − g),   α = θ − γ_air
// with the wing's own polar (attached + flat-plate post-stall branches) as the lift model. The root with the
// least thrust that the rotors can deliver is chosen; θ is then rate-limited. The pitch-over therefore only
// proceeds as fast as the wing picks up lift, and the back transition pitches up as drag/lift allow.

import {
  G0, DEG, clamp, vSub, vAdd, vScale, vNorm, vDot, qRotate, qRotateInv, qFromEuler, qToEuler, qMul,
  qFromAxisAngle, m3MulV, wrapPi, slew, vAccum,
} from '../core/math.js';
import { LowPass2Vec, LowPass1 } from '../core/filters.js';
import { rotorAero, omegaForThrust, rotorAxisAndHub } from '../physics/rotor.js';
import { kvToKt } from '../physics/motor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { liftingSurfaceCoeffs, flapStallAlpha } from '../physics/aero.js';
import { wlsAlloc } from './allocator.js';
import { AttitudeController, attitudeFromThrustAndYaw } from './attitude.js';
import { McPositionController } from './mc.js';
import { Tecs, LateralGuidance } from './fw.js';
import { buildEffectivenessPlan, computeEffectiveness, rotorMirrorGroups, surfaceAuthority, parseFwDiffThrust, FW_POLICY } from './effectiveness.js';
import { DEFAULT_TRANSITION, DEFAULT_CONTROL, defaultTiltSchedule, scheduleFraction } from './vtol.js';

const GNED = [0, 0, G0];
const Q_TS = qFromAxisAngle([0, 1, 0], 90 * DEG); // tailsitter: hover body frame = MC frame ⊗ qy(90°)

export class FlightController {
  constructor(model, physics, opts = {}) {
    this.model = model;
    this.phys = physics;
    this.nR = model.rotors.length;
    this.nS = model.servos.length;
    this.hz = opts.rateHz ?? 250;
    this.c = { ...DEFAULT_CONTROL, ...(model.control || {}) };
    this.tr = { ...DEFAULT_TRANSITION, ...(model.transition || {}) };
    if (!this.tr.tiltSchedule) this.tr.tiltSchedule = defaultTiltSchedule(this.tr);
    this.type = model.vtolType;
    this.tailsitter = this.type === 'tailsitter';
    this.plan = buildEffectivenessPlan(model);
    this.tiltServos = [];
    this.surfServos = [];
    model.servos.forEach((s, j) => (s.kind === 'tilt' ? this.tiltServos : this.surfServos).push(j));
    // nominal per-rotor max thrust (static, nominal pack voltage) used for normalisation
    const Vnom = model.battery ? model.battery.S * 3.7 : 22.2;
    this.OmegaMaxNom = model.rotors.map((r) => 0.92 * Vnom / kvToKt(r.motor.Kv));
    this.TmaxNom = model.rotors.map((r, i) => Math.max(1, rotorAero(r, this.OmegaMaxNom[i], [0, 0, 0], r.axis, 1.225).T));
    const span = model.ref?.b || 2;
    this.Lref = Math.max(0.3, 0.25 * span);
    // in-flight idle thrust per rotor (≈ PX4 MPC_THR_MIN / motor idle): 1 % of the nominal static maximum
    this.Tidle = 0.01 * Math.min(...this.TmaxNom);
    this.wingPolar = this.tailsitter ? makeWingPolar(model) : null;
    // fixed-wing control policy (see _allocateFw): mirror-symmetric rotor groups and the per-axis differential-thrust mode
    this.mirror = rotorMirrorGroups(model);
    this.fwPol = parseFwDiffThrust(this.c.fwDiffThrust);
    this._buildLoops();
    this.reset();
  }

  _buildLoops() {
    const c = this.c;
    // tailsitter hover: the thrust axis is body +x, so the reduced-attitude (tilt-priority) logic and the
    // yaw de-weighting act about body x (the multicopter "yaw" axis of a nose-up tailsitter)
    this.attMc = new AttitudeController({ kAtt: c.mcAttBW, kRate: c.mcRateBW, rateMax: c.rateMaxDeg.map((d) => d * DEG), yawWeight: c.yawWeight, thrustAxis: this.tailsitter ? [1, 0, 0] : [0, 0, -1] });
    this.attFw = new AttitudeController({ kAtt: c.fwAttBW, kRate: c.fwRateBW, rateMax: c.rateMaxDeg.map((d) => d * DEG), yawWeight: 1 });
    this.pos = new McPositionController({
      kPos: c.posKp, kVel: c.velKp, kVelI: c.velKi,
      velMax: { h: c.velMaxH, up: c.velUp, down: c.velDown }, accMax: { h: c.accMaxH, v: c.accMaxV },
      tiltMax: c.tiltMaxDeg * DEG,
    });
    this.tecs = new Tecs({ mass: this.model.mass, pitchMin: c.pitchMinDeg * DEG, pitchMax: c.pitchMaxDeg * DEG, ...(c.tecs || {}) });
    this.lat = new LateralGuidance({ rollMax: c.rollMaxDeg * DEG, ...(c.lateral || {}) });
    const fc = c.indiCutoffHz;
    // INDI feedback filters — all the same 2nd-order Butterworth so that ω̇_f, f_f and u_f are synchronised
    this.fGyro = new LowPass2Vec(3, fc, this.hz);   // gyro → differentiated for ω̇_f
    this.fSf = new LowPass2Vec(3, fc, this.hz);     // accelerometer
    this.fT = new LowPass2Vec(this.nR, fc, this.hz); // RPM-derived rotor thrust
    this.fS = new LowPass2Vec(this.nS, fc, this.hz); // servo positions
    // rotor-speed filter for the rotor spin-up torque compensation ("G2" term, Smeur et al. 2016, JGCD 39(3)):
    // differential-RPM yaw control produces a reaction torque J·dΩ/dt that, at high frequency, is ~10–100× the
    // aerodynamic torque increment.
    this.fW = new LowPass2Vec(this.nR, fc, this.hz);
    // Force channels: the external (aero/gear) force is estimated as m·f_f − Σ T_f·a on a SLOWER, equally
    // synchronised filter pair (accelerometer vibration would otherwise go straight into the collective);
    // the increments are still taken about the (faster) INDI actuator state. Moment channels are unaffected.
    const fcF = c.indiForceCutoffHz ?? 3;
    this.fSfL = new LowPass2Vec(3, fcF, this.hz);
    this.fTL = new LowPass2Vec(this.nR, fcF, this.hz);
    // air-data filter (pitot noise): first order, τ = airTau
    this.fAir = [0, 1, 2, 3].map(() => new LowPass1(c.airTau ?? 0.1)); // air-velocity xyz + pitot airspeed
    // TECS airspeed-rate estimate: first-order low-pass on the along-track acceleration (PX4 filters the
    // specific-total-energy rate with FW_T_STE_R_TC = 0.4 s). The TECS loops run at ~0.2 Hz (5 s time
    // constants), so accelerometer vibration above ~1 Hz must not reach the throttle.
    this.fVdot = new LowPass1(c.tecsVdotTau ?? 0.4);
    this.fWind = [0, 1, 2, 3, 4].map(() => new LowPass1(c.windFFTau ?? 0.3)); // N, E (wind estimate); ⊥-thrust N, E, D
    this.airInit = false;
    this.WFprev = null;
    this.wGprev = null;
    this.SFprev = null;            // filtered servo positions / assembly relative momentum of the previous tick (M_asm)
    this.hRelPrev = null;
  }

  reset(state) {
    this.mode = 'ground';
    this.sub = '';
    this.tMode = 0;
    this.chi = 0;                 // transition tilt fraction 0 = hover pose, 1 = cruise pose
    this.liftScale = 1;           // availability of fwMode:'off' rotors
    this.cruiseScale = this.type === 'standard' ? 0 : 1; // pusher availability
    this.collective = 0;          // absolute collective thrust (ground phases)
    this.decelI = 0;
    this.tsPitch = 90 * DEG;      // tailsitter attitude pitch setpoint during transitions
    this.tsBranch = 'thrust';     // tailsitter transition solution branch: 'thrust' | 'wing'
    this.posSp = state ? [state.pos[0], state.pos[1], state.pos[2]] : [0, 0, 0];
    this.yawSp = state ? this._heading(state.q) : 0;
    this.track = null;
    this.indiReady = false;
    this.events = [];
    this.request = null;
    this.lastCmd = { rotorOmegaCmd: new Float64Array(this.nR), servoCmd: Float64Array.from(this.model.servos.map((s) => s.init ?? 0)), sat: [], satFrac: 0 };
    this.status = {};
    this.touchdown = null;
    this.ld = null;               // land-detector state (see _landDetect)
    this.hHold = state ? -state.pos[2] : 0;
    this.est = null;
    this.Tmax = null;
    this._omMax = null;
    this.FextB = null;
    this.windAccNE = null;
    this.weathervane = false;
    this.landHoldT = 0;
    this.twDelta = 0; // tilt-wing hover wing-tilt offset toward cruise (rad, see _tiltwingHoverAttitude)
    this.backBelowVs = 0; this.backWingRelease = false;
    this.frontPending = null; // front-transition request held by the stability gate (see _frontGate)
    this.aoaOff = null; // synthetic-AoA offset filter (see _aoaEst)
    this.turb = { lp: null, var: 0, n: 0, wasFw: false }; // vertical-gust intensity estimate (see _turbUpdate)
    this.qcT = { att: 0, rate: 0 }; // attitude / rate quad-chute persistence timers (see _qcMonitor)
    this.qcE = null;                // previous attitude errors (rad) for the quad-chute recovery test
    this.qcPeak = {};              // per-mode peaks of the quad-chute metrics (rad, rad/s; diagnostics)
    this.fwEres = [0, 0, 0];       // FW policy: residual-driven stage-2 engagement per axis (decaying memory, see _allocateFw)
    this.fwPolStatus = null;       // FW policy diagnostics of the last allocation (status.fwPolicy)
    this.fwDiffD = null;           // FW policy: commanded differential thrust per running mirror pair (N; see _allocateFw)
    this.fwEprev = [0, 0, 0];      // FW policy: stage-2 engagement of the previous allocation
    this._fwAuthC = null;          // FW policy: cached surface authority (see _fwSurfAuth)
    this.fwHandT = Infinity;       // time since the FW → back-transition hand-over started (s; see _allocate)
    this._allocWasFw = false;
    this.airInit = false; // re-seed the air-data filters from the next sample (UI resets reuse the controller)
    if (this.fWind) this.fWind.forEach((f) => f.reset(0));
  }

  /** Heading of the vehicle: ZYX yaw, or for a tailsitter the yaw of its multicopter frame (belly direction). */
  _heading(q) {
    if (!this.tailsitter) return qToEuler(q)[2];
    const zb = qRotate(q, [0, 0, 1]), xb = qRotate(q, [1, 0, 0]);
    // belly direction when nose-up, nose direction when level: whichever is more horizontal
    const v = Math.hypot(zb[0], zb[1]) > Math.hypot(xb[0], xb[1]) ? zb : xb;
    return Math.atan2(v[1], v[0]);
  }

  _setMode(mode, t, sub = '') {
    if (mode !== this.mode) this.events.push({ t, type: 'mode', from: this.mode, to: mode });
    this.mode = mode;
    this.sub = sub;
    this.tMode = 0;
  }

  /** Commands from mission sequencer / UI. */
  command(name, arg = {}) {
    this.request = { name, ...arg };
  }

  // -------------------------------------------------------------------------------------------- helpers
  _tiltScheduled(j) {
    const s = this.model.servos[j];
    const h = s.hoverAngle ?? 0, c = s.cruiseAngle ?? h;
    let a = h + this.chi * (c - h);
    // tilt-wing hover: the low-frequency longitudinal thrust lean is carried by the wing tilt (offset toward cruise)
    if (this.twDelta && this.type === 'tiltwing' && c !== h) a += Math.sign(c - h) * this.twDelta;
    return a;
  }
  _isTransitionTilt(j) {
    const s = this.model.servos[j];
    return (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? s.hoverAngle ?? 0);
  }

  /**
   * Rotor states estimated from ESC RPM telemetry: thrust, torque, force vector and slipstream (vi, wake
   * direction) from the rotor model at the measured RPM and air data. Also the hub inflow (used for limits
   * and for the Ω command inversion).
   */
  _rotorEstimates(s) {
    const n = this.nR;
    if (!this.est) {
      this.est = { T: new Float64Array(n), Q: new Float64Array(n), kQd: new Float64Array(n), F: new Array(n), axis: new Array(n), hub: new Array(n), vHub: new Array(n), states: new Array(n) };
    }
    const e = this.est, w = s.omega, av = s.airVelBody;
    for (let i = 0; i < n; i++) {
      const r = this.model.rotors[i];
      const { axis, hub } = rotorAxisAndHub(r, s.servo);
      const vHub = [av[0] + w[1] * hub[2] - w[2] * hub[1], av[1] + w[2] * hub[0] - w[0] * hub[2], av[2] + w[0] * hub[1] - w[1] * hub[0]];
      const Om = s.rotorW[i];
      const a = rotorAero(r, Om, vHub, axis, s.rho);
      e.T[i] = Number.isFinite(a.T) ? a.T : 0;
      e.Q[i] = Number.isFinite(a.Q) ? a.Q : 0;
      e.F[i] = a.F; e.axis[i] = axis; e.hub[i] = hub; e.vHub[i] = vHub;
      e.states[i] = { hub, axis, R: r.R, vi: a.vi, wakeDir: a.wakeDir };
      // INCREMENTAL reaction-torque ratio ∂Q/∂T at the current operating point (Ω changed at constant inflow), the
      // quantity the INDI allocation inverts for a thrust increment. In hover Q, T ∝ Ω² so ∂Q/∂T = Q/T; in axial
      // inflow (cruise, tilted rotors, climb) both curves are offset by the inflow terms and ∂Q/∂T differs from Q/T
      // and from the static C_Q0/C_T0 (an 18–20″ prop at J ≈ 0.5: ∂Q/∂T ≈ 0.6–0.8 × Q/T). Bounded to 0.3…3 × the
      // static ratio so a rotor near zero thrust (∂T/∂Ω → 0 windmilling) cannot produce a singular column.
      const kq0 = this._kQ0(i);
      let kd = e.T[i] > 0.5 ? e.Q[i] / e.T[i] : kq0;
      if (Om > 1) {
        const a2 = rotorAero(r, Om * 1.02 + 0.5, vHub, axis, s.rho);
        const dT = a2.T - e.T[i];
        if (Number.isFinite(dT) && dT > 1e-3 && Number.isFinite(a2.Q)) kd = (a2.Q - e.Q[i]) / dT;
      }
      e.kQd[i] = clamp(kd, 0.3 * kq0, 3 * kq0);
    }
    return e;
  }

  /**
   * Wind-estimate RESET handling (D-G7, the PX4 estimator-reset convention: the estimator publishes a reset counter and the
   * reset delta, and every consumer shifts its states / setpoints by the delta instead of treating the re-estimate as a
   * change of the measured quantity). A wind reset (first airspeed fusion, SensorModel._windStep) re-estimates ŵ — the
   * air does not change — so the controller's air-velocity filters (fAir, body axes: v̂_air = R(q̂)ᵀ(v̂ − ŵ)) are shifted by
   * −R(q̂)ᵀ Δŵ: the filtered air velocity and the controller's wind (v̂ − R v̂_air) take the new estimate at once and no
   * filtered transient (from the old to the new estimate) reaches the guidance — the along-track wind of the front
   * transition passes continuously from the pitot-based value (wind invalid) to the estimate. Setpoints computed from ŵ
   * (crab heading, along-track speed target) stay rate-limited as before; no gain changes. c.windResetHandling = false:
   * the former behaviour (A/B only).
   */
  _windResetHandler(s) {
    const rc = s.windResetCounter | 0;
    if (rc === (this._windResets | 0)) return;
    this._windResets = rc;
    const d = s.windResetDelta;
    if (!d || this.c.windResetHandling === false || !this.airInit) return;
    const db = qRotateInv(s.q, d);
    for (let k = 0; k < 3; k++) this.fAir[k].y -= db[k];
    this.windResetLast = { t: s.t, delta: [...d], count: rc };
    this.events.push({ t: s.t, type: 'wind-estimate-reset', delta: d.map((x) => +x.toFixed(3)) });
  }

  /**
   * Air data. `airspeed` (TECS, tilt schedule, transition triggers) is the pitot reading (body-x flow, no reverse-
   * flow reading), smoothed with τ = airTau. `airVelBody` (rotor inflow, surface effectiveness, crab, tailsitter
   * flight-path angle) is the nav filter's air-relative velocity v − ŵ, also smoothed; the wind estimate is kept
   * consistent with it. With the 'ideal' sensor profile both are the true values.
   */
  _airData(dt, s) {
    const a = s.airVelBody;
    if (!this.airInit) { this.fAir.forEach((f, k) => f.reset(a[k])); this.fAir[3].reset(s.airspeed); this.airInit = true; }
    const av = [this.fAir[0].update(a[0], dt), this.fAir[1].update(a[1], dt), this.fAir[2].update(a[2], dt)];
    const V = this.fAir[3].update(s.airspeed, dt);
    const aw = qRotate(s.q, av);
    return { ...s, airVelBody: av, airspeed: V, windNED: [s.vel[0] - aw[0], s.vel[1] - aw[1], s.vel[2] - aw[2]] };
  }

  _rotorLimits(s) {
    const n = this.nR, Tmax = new Float64Array(n);
    const Vbus = s.Vbatt || (this.model.battery ? this.model.battery.S * 3.7 : 22);
    const e = this.est;
    // full-throttle speed (motor/prop equilibrium), refreshed at 10 Hz
    if (!this._omMax) this._omMax = { t: -1, v: new Float64Array(n) };
    const refresh = s.t - this._omMax.t > 0.1 || this._omMax.t < 0;
    if (refresh) this._omMax.t = s.t;
    for (let i = 0; i < n; i++) {
      const r = this.model.rotors[i];
      if (refresh) this._omMax.v[i] = fullThrottleOmega(r, Vbus, s.rho, e.vHub[i], e.axis[i]);
      const Om = this._omMax.v[i];
      let T = rotorAero(r, Om, e.vHub[i], e.axis[i], s.rho).T;
      if (!(T > 0)) T = 0;
      let scale = 1;
      if (r.fwMode === 'off') scale = this.liftScale;
      if (r.role === 'cruise') scale = this.cruiseScale;
      Tmax[i] = T * scale;
    }
    return Tmax;
  }

  // -------------------------------------------------------------------------------------------- main update
  update(dt, sensorsIn, request) {
    if (request) this.request = request;
    this.tMode += dt;
    // LEGACY A/B switch only (c.landDetector = 'truth-contact'): the former true gear-contact flag; never used otherwise
    this._truthTouch = this.c.landDetector === 'truth-contact' ? !!sensorsIn.truthGearTouching : false;
    this._windResetHandler(sensorsIn);
    const sensors = this._airData(dt, sensorsIn);
    // measured servo positions of this tick for the flap-dependent wing-stall reference (_wingAlpha, D-G17)
    this._waServo = sensorsIn.servo || null;
    this._waTick = (this._waTick || 0) + 1;
    const R = (v) => qRotate(sensors.q, v);
    const Rt = (v) => qRotateInv(sensors.q, v);
    const euler = qToEuler(sensors.q);
    const vel = sensors.vel;
    const gs = Math.hypot(vel[0], vel[1]);
    const V = sensors.airspeed;
    // forward (body-x) airspeed for the tilt schedules and the transition triggers: the wing and the tilted rotors
    // see the flow component along the fuselage, and reverse flow (tail wind in hover) must not count as forward
    // speed. The pitot reads 0 in reverse flow and falls off beyond ≈ ±15° of flow angle ('realistic'); any airspeed
    // reading (incl. the 'ideal' MAGNITUDE) is bounded by the nav air-velocity body-x component (+1.5 m/s for
    // turbulence the nav filter does not see).
    // WIND NOT YET ESTIMATED (audit F24: no airspeed fusion so far, s.windValid false — first hover / early front
    // transition): the nav "air" velocity is then the ground velocity (ŵ = 0) and carries no air-data information, so
    // the consumers use the pitot reading instead (as PX4 does for VT_ARSP_TRANS): no ground-speed bound on Vfwd, the
    // front-transition along-track wind from v̂_along − V_pitot, the tailsitter transition solver's horizontal airspeed
    // from the pitot. c.windInvalidPitot = false keeps the naive ŵ = 0 use (A/B only).
    this.windOK = sensorsIn.windValid !== false || this.c.windInvalidPitot === false;
    const Vfwd = Math.max(0, this.windOK ? Math.min(V, sensors.airVelBody[0] + 1.5) : V);
    const alt = -sensors.pos[2];
    const t = sensors.t;

    // ---- sensor processing + filtered INDI feedback
    const est = this._rotorEstimates(sensors);
    const Tmeas = new Float64Array(est.T.length);
    for (let i = 0; i < Tmeas.length; i++) Tmeas[i] = Math.max(0, est.T[i]);
    const wG = Float64Array.from(this.fGyro.update(sensors.omega));
    const sfF = Float64Array.from(this.fSf.update(sensors.specificForce));
    const TF = this.fT.update(Tmeas);
    const SF = this.fS.update(sensors.servo);
    const WF = Float64Array.from(this.fW.update(sensors.rotorW));
    const sfFL = Float64Array.from(this.fSfL.update(sensors.specificForce));
    const TFL = this.fTL.update(Tmeas);
    if (!this.indiReady) {
      this.fGyro.reset(sensors.omega); wG.set(sensors.omega);
      this.fSf.reset(sensors.specificForce); sfF.set(sensors.specificForce);
      this.fSfL.reset(sensors.specificForce); sfFL.set(sensors.specificForce);
      this.fT.reset(Tmeas); this.fTL.reset(Tmeas); this.fS.reset(sensors.servo);
      this.fW.reset(sensors.rotorW); WF.set(sensors.rotorW);
      this.WFprev = null; this.wGprev = null; this.SFprev = null; this.hRelPrev = null;
    }
    // external force estimate on the slow filter pair, and actuator force at the INDI-filtered state (body frame)
    const Fext = [0, 0, 0], Fact = [0, 0, 0], Frot = [0, 0, 0];
    for (let k = 0; k < 3; k++) Fext[k] = this.model.mass * sfFL[k];
    for (let i = 0; i < this.nR; i++) { vAccum(Fext, est.axis[i], -TFL[i]); vAccum(Fact, est.axis[i], TF[i]); vAccum(Frot, est.axis[i], TFL[i]); }
    // ω̇_f: backward difference of the filtered gyro (= LP2 applied to ω̇, with the same phase lag as f_f, u_f)
    const wdF = [0, 0, 0];
    if (this.wGprev) for (let k = 0; k < 3; k++) wdF[k] = (wG[k] - this.wGprev[k]) / dt;
    this.wGprev = wG;
    // filtered rotor spin-up reaction torque  M_acc = Σ −s_i J_i dΩ_i/dt a_i  (body frame)
    const Macc = [0, 0, 0];
    if (this.WFprev) {
      for (let i = 0; i < this.nR; i++) {
        const r = this.model.rotors[i];
        const OmDot = (WF[i] - this.WFprev[i]) / dt;
        vAccum(Macc, est.axis[i], -r.spin * r.J * OmDot);
      }
    }
    this.WFprev = WF;
    // filtered reaction torque of the moving assemblies (F07), the same internal-momentum exchange as M_acc:
    // M_asm = −ḣ_rel,f, with h_rel at the filtered servo positions δ_f and rates δ̇_f (backward difference; the servo
    // positions are measured exactly). Without it the INDI loop reads the reaction of a tilt acceleration (−I_k δ̈ k)
    // as a moment deficit and answers with more tilt in the same sense: the osprey's heavy wingtip nacelles then
    // limit-cycled in hover (8 Hz, ±1° tilt, ±9° ailerons; review of the audit fixes)
    const Masm = [0, 0, 0];
    if (this.phys && this.phys.massProperties && this.model.assemblies && this.model.assemblies.length) {
      const SFc = Float64Array.from(SF);
      if (this.SFprev) {
        const SFr = new Float64Array(SFc.length);
        for (let j = 0; j < SFr.length; j++) SFr[j] = (SFc[j] - this.SFprev[j]) / dt;
        const h = this.phys.massProperties(SFc, SFr).hRel;
        if (this.hRelPrev) for (let k = 0; k < 3; k++) Masm[k] = -(h[k] - this.hRelPrev[k]) / dt;
        this.hRelPrev = h;
      }
      this.SFprev = SFc;
    }
    this.sfF = sfF;
    this.sfFL = sfFL;
    // kinematic acceleration from the (filtered) accelerometer: a = R f + g
    const aF = R(sfF);
    this.accNED = [aF[0], aF[1], aF[2] + G0];
    this.Tmax = this._rotorLimits(sensors);
    this.FextB = Fext;
    this.FrotB = Frot; // rotor force on the same slow filter: its direction is the thrust axis used in _windFF

    const req = this.request;
    this.request = null;
    if (this.twDelta && !['hover', 'takeoff', 'land'].includes(this.mode)) this.twDelta = slew(this.twDelta, 0, 30 * DEG * dt);
    const kk = { euler, gs, V, Vfwd, alt, t, R, Rt };
    let out = this._modeLogic(dt, sensors, req, kk);
    // attitude / rate quad-chute (front transition, FW, back transition) → multicopter mode, same tick
    if (this._qcMonitor(dt, sensors, out, kk)) out = this._mcOut(dt, sensors, kk);

    // ---- allocation
    const cmd = this._allocate(dt, sensors, out, { wdF, sfF, TF, SF, Tmeas, Macc, Masm, Fext, Fact });
    this.lastCmd = cmd;
    this.status = {
      mode: this.mode, sub: this.sub, chi: this.chi, liftScale: this.liftScale, cruiseScale: this.cruiseScale,
      tiltDeg: this.tiltServos.map((j) => sensors.servo[j] / DEG),
      sat: cmd.sat, satFrac: cmd.satFrac, qSp: out.qSp, eulerSp: out.qSp ? qToEuler(out.qSp) : null,
      accSp: out.accSp || null, velSp: out.velSp || null, FxAbs: out.FxAbs ?? null, collective: this.collective,
      tsPitchDeg: this.tailsitter ? this.tsPitch / DEG : null, tsBranch: this.tailsitter ? this.tsBranch : null,
      // FW control policy of the last allocation (null outside wing-borne allocation): { mode, engage [roll, pitch, yaw]
      // (stage-2 weight 0…1), struct (authority-test part), ratio (surface authority / requirement), stage2Ratio (stage-2
      // effector authority bound / requirement), residualNm (stage-1
      // unmet moment), diffN (commanded differential thrust per running mirror pair, T_R − T_L), stage2 }
      fwPolicy: this.fwPolStatus,
    };
    return cmd;
  }

  // -------------------------------------------------------------------------------------------- mode manager
  _modeLogic(dt, s, req, k) {
    const c = this.c;
    const { alt, t } = k;
    // ground contact as the autopilot knows it (no true gear-contact signal: see _onGround / _landDetect)
    const touching = this._onGround();
    const heading = this._heading(s.q);

    // generic requests
    if (req) {
      if (req.name === 'takeoff' && (this.mode === 'ground' || this.mode === 'landed')) {
        this.takeoffAlt = req.alt ?? 30;
        this.posSp = [s.pos[0], s.pos[1], -this.takeoffAlt];
        this.yawSp = heading;
        this.weathervane = false;
        this._setMode('spinup', t);
        this.collective = 0;
      } else if (req.name === 'hover') {
        if (['fw', 'front'].includes(this.mode)) this._startBack(s, t, k.euler);
        else if (this.mode !== 'back') {
          this.posSp = req.pos ? [req.pos[0], req.pos[1], req.alt != null ? -req.alt : s.pos[2]] : [s.pos[0], s.pos[1], this.posSp?.[2] ?? s.pos[2]];
          if (req.yaw != null) this.yawSp = req.yaw;
          if (this.mode !== 'hover') this._setMode('hover', t);
        }
      } else if (req.name === 'front' && ['hover', 'takeoff'].includes(this.mode)) {
        // PRE-TRANSITION STABILITY GATE: the request is held in hover until the attitude, rates and drift have
        // settled (see _frontGate); c.frontGate === false starts immediately
        if (c.frontGate === false || req.force) this._startFront(s, t, req.heading ?? heading);
        else {
          if (this.mode === 'takeoff') { this.posSp = [s.pos[0], s.pos[1], s.pos[2]]; this._setMode('hover', t); }
          this.frontPending = { heading: req.heading ?? heading, t0: t, ok: 0 };
          this.events.push({ t, type: 'front-transition-requested' });
        }
      } else if (req.name === 'back' && ['fw', 'front'].includes(this.mode)) {
        this._startBack(s, t, k.euler);
      } else if (req.name === 'fw') {
        this.fwSp = { ...this.fwSp, ...req };
      } else if (req.name === 'land' && ['hover', 'takeoff'].includes(this.mode)) {
        this.frontPending = null;
        this.posSp = [s.pos[0], s.pos[1], s.pos[2]];
        this._setMode('land', t);
        this.touchdown = null;
        this.ld = null;
        this.landHoldT = 0;
        this.weathervane = true; // land at the minimum-drag heading (into the wind / edge-on, see _weathervane)
      } else if (req.name === 'goto' && this.mode === 'hover') {
        this.posSp = [req.pos[0], req.pos[1], this.posSp[2]];
      } else if (req.name === 'manual') {
        this.manual = req.sticks;
      }
    }

    switch (this.mode) {
      case 'ground':
        return { absolute: true, collective: 0, off: true };
      case 'landed': {
        this.collective = Math.max(0, this.collective - 0.8 * m(this) * G0 * dt);
        return { absolute: true, collective: this.collective, off: this.collective <= 0 };
      }
      case 'spinup': {
        const W = m(this) * G0;
        this.collective = Math.min(0.35 * W, this.collective + 0.35 * W * dt / 1.0);
        if (this.tMode >= 1.0) this._setMode('takeoff', t, 'liftoff');
        return { absolute: true, collective: this.collective };
      }
      case 'takeoff': {
        const W = m(this) * G0;
        if (this.sub === 'liftoff') {
          // collective ramp until lift-off is DETECTED (PX4 MPC_TKO_RAMP_T: the thrust ramps until the vehicle leaves
          // the ground): 0.8 W/s to 1.25 W (nominal), then 0.4 W/s up to 95 % of the available thrust. A fixed cap at
          // 1.25 W_nominal never lifts off an aircraft that is heavier than the controller believes (unannounced
          // payload), has weaker rotors, or loses ~20 % of its thrust to wing download (Osprey).
          let Tav = 0;
          for (let i = 0; i < this.nR; i++) Tav += this.Tmax[i];
          const rate = this.collective < 1.25 * W ? 0.8 * W : 0.4 * W;
          this.collective = Math.min(Math.max(1.25 * W, 0.95 * Tav), this.collective + rate * dt);
          // LIFT-OFF DETECTION from measured signals (no gear-contact switch): nav height above the arming origin > 0.3 m,
          // or > 5 cm while climbing faster than ldLiftoffVz (0.3 m/s: ≈ 4σ of the nav velocity error; PX4 land detector:
          // vertical movement above the landed threshold)
          const lifted = c.landDetector === 'truth-contact' ? !this._truthTouch && alt > 0.05 : alt > 0.05 && -s.vel[2] > (c.landDetect?.liftoffVz ?? 0.3);
          if (lifted || alt > 0.3) {
            this.sub = 'climb';
            this.indiReady = false; // re-seed filters
            this.pos.reset?.();
            this.posSp = [s.pos[0], s.pos[1], -this.takeoffAlt];
          } else return { absolute: true, collective: this.collective };
        }
        this.indiReady = true;
        const o = this._mcOut(dt, s, k, { velUp: c.takeoffClimb });
        // auto: the climb ends at the take-off altitude. Manual: the stick climb has no target altitude — it ends
        // once airborne (> 1 m, no gear contact) with the throttle stick released and the climb rate settled.
        const manualDone = this.manual && this.manualMode && alt > 1.0 && !touching && Math.abs(this.manual.throttle || 0) < 0.05 && Math.abs(s.vel[2]) < 0.5;
        if ((alt > this.takeoffAlt - 0.6 && Math.abs(s.vel[2]) < 0.4) || manualDone) {
          this.events.push({ t, type: 'takeoff-complete' });
          this._setMode('hover', t);
          if (manualDone) this.posSp = [s.pos[0], s.pos[1], s.pos[2]];
          this.itemDone = true;
        }
        return o;
      }
      case 'hover': {
        const o = this._mcOut(dt, s, k);
        if (this.frontPending) this._frontGate(dt, s, k, o);
        return o;
      }
      case 'land': {
        const below = alt < 4;
        let rate = below ? c.landFinalDescent : c.landDescent;
        // Land where you are (leash): the horizontal setpoint is dragged along so it is never more than landLeash
        // from the vehicle. Otherwise a vehicle that was blown downwind at altitude flies back toward the land
        // point at full lean as the wind weakens near the ground, and touches down while doing so (tilt-wing in a
        // 6.5 m/s head wind: 4 m/s and 30° nose-down at touchdown).
        const ex = s.pos[0] - this.posSp[0], ey = s.pos[1] - this.posSp[1], eh = Math.hypot(ex, ey);
        const leash = c.landLeash ?? 2;
        if (eh > leash) { const f = 1 - leash / eh; this.posSp = [this.posSp[0] + ex * f, this.posSp[1] + ey * f, this.posSp[2]]; }
        // Final-descent gate: below 4 m the descent is held while the vehicle still slides over the ground
        // (|v_h| > landVhMax), for at most landHoldMax seconds (then it lands anyway rather than hover until the
        // battery is empty; a bad touchdown is then reported by the touchdown checks).
        if (below && !this.touchdown && Math.hypot(s.vel[0], s.vel[1]) > (c.landVhMax ?? 0.8) && (this.landHoldT || 0) < (c.landHoldMax ?? 10)) {
          rate = 0;
          this.landHoldT = (this.landHoldT || 0) + dt;
        }
        const ld = this._landDetect(dt, s, rate);
        if (ld.contact && !this.touchdown) {
          this.touchdown = { t, vz: s.vel[2] };
          this.events.push({ t, type: 'touchdown', vz: s.vel[2], detected: true });
        }
        if (ld.landed) {
          let sum = 0;
          for (let i = 0; i < this.nR; i++) sum += Math.max(0, this.est.T[i]);
          this.collective = sum;
          this.events.push({ t, type: 'land-detected', thrustFrac: sum / (m(this) * G0) });
          this._setMode('landed', t);
          this.itemDone = true;
          return { absolute: true, collective: this.collective };
        }
        if (ld.contact && c.landDetector !== 'truth-contact' && c.groundContactCut !== false) return this._groundContactOut(dt, s, k, rate);
        return this._mcOut(dt, s, k, { descent: rate });
      }
      case 'front':
        return this._frontOut(dt, s, k);
      case 'fw':
        return this._fwOut(dt, s, k);
      case 'back':
        return this._backOut(dt, s, k);
      default:
        return { absolute: true, collective: 0, off: true };
    }
  }

  /**
   * Ground contact as the autopilot knows it: on the ground before and during spin-up and the lift-off ramp, after a
   * detected landing, and in the landing once the land detector has declared ground contact. (Replaces the former true
   * gear-contact flag of the sensor packet, which no real autopilot has; audit F24.)
   */
  _onGround() {
    if (this.c.landDetector === 'truth-contact') return this._truthTouch;
    const md = this.mode;
    if (md === 'ground' || md === 'spinup' || md === 'landed') return true;
    if (md === 'takeoff') return this.sub === 'liftoff';
    if (md === 'land') return !!(this.ld && this.ld.contact);
    return false;
  }

  /**
   * LAND DETECTOR from measured signals (PX4 MulticopterLandDetector, three stages with hysteresis; audit F24):
   *   ground contact  descent commanded (rate > 0) AND |v̂_z| < vzMax (0.25 m/s, LNDMC_Z_VEL_MAX; ≈ 0.4 × the 0.6 m/s
   *                   final descent rate) AND |v̂_h| < vhMax (1.5 m/s, LNDMC_XY_VEL_MAX), held tContact (0.35 s): the
   *                   vehicle is told to go down but does not move
   *   maybe landed    ground contact AND low thrust AND not rotating (|ω̂| < rotMaxDeg, 20°/s, LNDMC_ROT_MAX), held
   *                   tMaybe (0.25 s). Low thrust as in PX4 (LNDMC_LOW_T_THR = 0.3 of the range between the minimum
   *                   and the hover collective): RPM-derived total rotor thrust < [thrMin + thrLow·(1 − thrMin)]·W, with
   *                   thrMin = 0.25 the MC collective floor of _windFF (unidirectional rotors keep attitude authority),
   *                   i.e. 0.475 W: the INDI force loop unloads the rotors down to that floor once the gear carries the
   *                   weight (measured on the ground: 0.33–0.40 W), it cannot go lower
   *   landed          maybe landed held a further tLanded (0.3 s)
   * v̂ = navigation-filter velocity, ω̂ = gyro, thrust from ESC RPM telemetry: no true gear-contact or true-state signal.
   * Any vertical or horizontal movement resets the stages (bounce, slide). Parameters: c.landDetect { ... }.
   * Returns { contact, landed }.
   */
  _landDetect(dt, s, rate) {
    const p = { vzMax: 0.25, vhMax: 1.5, rotMaxDeg: 20, thrLow: 0.3, thrMin: 0.25, tContact: 0.35, tMaybe: 0.25, tLanded: 0.3, ...(this.c.landDetect || {}) };
    const L = this.ld || (this.ld = { tc: 0, tm: 0, contact: false });
    if (this.c.landDetector === 'truth-contact') {
      // LEGACY (privileged, A/B comparisons only): true gear contact, landed 0.4 s later or once |v̂_z| < 0.15 m/s
      if (this._truthTouch && L.tTd == null) L.tTd = s.t;
      L.contact = L.tTd != null;
      return { contact: L.contact, landed: L.contact && (s.t - L.tTd > 0.4 || Math.abs(s.vel[2]) < 0.15) };
    }
    const still = Math.abs(s.vel[2]) < p.vzMax && Math.hypot(s.vel[0], s.vel[1]) < p.vhMax;
    L.tc = still && (rate > 0 || L.contact) ? L.tc + dt : 0;
    if (!still) { L.contact = false; L.tm = 0; }
    if (L.tc >= p.tContact) L.contact = true;
    let T = 0;
    if (this.est) for (let i = 0; i < this.nR; i++) T += Math.max(0, this.est.T[i]);
    const thrLowW = p.thrMin + p.thrLow * (1 - p.thrMin);
    const maybe = L.contact && T < thrLowW * m(this) * G0 && vNorm(s.omega) < p.rotMaxDeg * DEG;
    L.tm = maybe ? L.tm + dt : 0;
    return { contact: L.contact, landed: L.tm >= p.tMaybe + p.tLanded };
  }

  /**
   * Output while the land detector reports GROUND CONTACT (stage 1) and before 'landed': what PX4
   * MulticopterPositionControl does for "flying but ground contact" — no position / velocity corrections (the velocity
   * integrator is reset every tick), a thrust command far below hover (PX4 sets a 100 m/s² downward acceleration setpoint so
   * the collective sits at its minimum; here the INDI force channel is asked for thrMin·W, and because the gear, not the
   * rotors, then carries the weight, the measured specific force does not follow and the increment unloads the rotors to the
   * allocator's idle floor) and an upright attitude at the held heading. Attitude control stays active (INDI moment loop).
   * This is the behaviour the detector's low-thrust stage is built around: without it a vehicle that needs rotor moments to
   * hold the position-loop lean on its gear (tailsitter standing in a head wind: 0.52 W of thrust) never unloads its rotors.
   * A false contact in the air ends itself: the vehicle sinks, |v̂_z| > vzMax resets the contact stage. c.groundContactCut =
   * false keeps the former descent-rate control through the contact stage (A/B only).
   */
  _groundContactOut(dt, s, k, rate) {
    const o = this._mcOut(dt, s, k, { descent: rate });
    this.pos.reset();
    const thrMin = (this.c.landDetect && this.c.landDetect.thrMin) ?? 0.25;
    const up = attitudeFromThrustAndYaw([0, 0, -1], this.yawSp, [0, 0, -1]);
    const fDesNed = [0, 0, -thrMin * G0];
    return { ...o, qSp: this.tailsitter ? qMul(up, Q_TS) : up, fDesBody: qRotateInv(s.q, fDesNed), accSp: vAdd(fDesNed, GNED), velSp: [0, 0, 0] };
  }

  // ---- multicopter outer loop
  _mcOut(dt, s, k, opts = {}) {
    const c = this.c;
    // ramp tilt/lift availability back to hover configuration
    this.chi = slew(this.chi, 0, (1 / Math.max(this.tr.btTiltDur, 0.3)) * dt);
    this.liftScale = slew(this.liftScale, 1, 2 * dt);
    if (this.type === 'standard') this.cruiseScale = slew(this.cruiseScale, 0, 2 * dt);
    if (this.tailsitter) this.tsPitch = 90 * DEG;
    let posSp = this.posSp, velFF = [0, 0, 0];
    if (opts.descent != null) {
      posSp = [this.posSp[0], this.posSp[1], s.pos[2]];
      velFF = [0, 0, opts.descent];
    }
    if (this.manual && this.manualMode) {
      // manual: sticks → velocity setpoints in heading frame
      const st = this.manual, ps = this.yawSp;
      const vf = (st.pitch || 0) * c.velMaxH, vr = (st.roll || 0) * c.velMaxH;
      velFF = [vf * Math.cos(ps) - vr * Math.sin(ps), vf * Math.sin(ps) + vr * Math.cos(ps), -(st.throttle || 0) * c.velUp];
      this.yawSp = wrapPi(this.yawSp + (st.yaw || 0) * 60 * DEG * dt);
      posSp = null;
      this.posSp = [s.pos[0], s.pos[1], s.pos[2]];
    }
    const pc = this.pos.update(dt, { pos: s.pos, vel: s.vel }, { posSp, velFF, velMaxUp: opts.velUp });
    const acc = pc.accSpNED;
    const fDesNed = vSub(acc, GNED);
    const fThr = this._windFF(s, fDesNed);
    this._weathervane(dt, s);
    const fdir = vScale(fThr, 1 / Math.max(vNorm(fThr), 1e-6));
    let qSp;
    if (this.tailsitter) {
      const qMc = attitudeFromThrustAndYaw(fdir, this.yawSp, [0, 0, -1]);
      qSp = qMul(qMc, Q_TS);
    } else if (this.type === 'tiltwing' && c.wingTiltFF !== false) {
      qSp = this._tiltwingHoverAttitude(dt, s, fdir);
    } else {
      qSp = attitudeFromThrustAndYaw(fdir, this.yawSp, [0, 0, -1]);
    }
    const fDesBody = qRotateInv(s.q, fDesNed);
    return {
      qSp, yawRateFF: 0, att: 'mc', fDesBody, accSp: acc, velSp: pc.velSpNED,
      Wv: this.tailsitter ? this._tsWv(s.q, 10, 0) : [0, 0, 10, 100, 100, 5],
      allocTilts: true,
    };
  }

  /**
   * Tilt-wing hover: the wing tilt is the low-frequency LONGITUDINAL thrust-vector effector (wind feed-forward), the
   * fuselage attitude the high-frequency one. The forward lean γ of the desired thrust in the heading plane is
   * low-passed (τ = wingTiltTau, 1 s) and carried by a collective wing-tilt offset δ toward cruise (−wingTiltAftDeg …
   * +wingTiltFwdDeg); the attitude setpoint then aligns the TILTED thrust axis [sin δ, 0, −cos δ] (body) with the
   * desired force, so the fuselage only takes γ − δ. In a steady head wind the fuselage stays level and the wing
   * sits at the incidence of slow forward flight (6.5 m/s: δ ≈ 15–25°, the transition schedule gives 21° at that
   * airspeed) instead of hanging the broadside wing (C_D·A ≈ 0.9 m²) on a 30° fuselage lean. δ is frozen in ground
   * contact (F_ext then holds the gear reaction) and slews back to 0 outside the multicopter modes.
   * Not an allocator column: the wing pivot is slow (45°/s) and heavy, and its pitch-moment effectiveness is
   * second order, so it is scheduled from the outer loop rather than used for the INDI moment increments.
   */
  _tiltwingHoverAttitude(dt, s, fdir) {
    const c = this.c;
    const psi = this.yawSp;
    const fh = fdir[0] * Math.cos(psi) + fdir[1] * Math.sin(psi);
    const gamma = Math.atan2(fh, Math.max(1e-3, -fdir[2]));
    const touching = this._onGround();
    if (!touching && this.chi < 0.05) {
      const dMax = (c.wingTiltFwdDeg ?? 45) * DEG, dMin = -(c.wingTiltAftDeg ?? 10) * DEG;
      const k = Math.min(1, dt / (c.wingTiltTau ?? 1.0));
      this.twDelta += k * (clamp(gamma, dMin, dMax) - this.twDelta);
    }
    const d = this.twDelta;
    return attitudeFromThrustAndYaw(fdir, psi, [Math.sin(d), 0, -Math.cos(d)]);
  }

  /**
   * INDI outer loop (Smeur, de Croon & Chu 2018, "Cascaded incremental nonlinear dynamic inversion for MAV
   * disturbance rejection", CEP 73): the thrust DIRECTION also cancels the measured horizontal external
   * (aerodynamic) force F_ext = m f_f − Σ T_f a (3 Hz pair), so steady wind drag is compensated directly instead
   * of only through the velocity integrator, whose output is capped at accMaxH (3.5 m/s² ≈ 20° of lean — less
   * than a broadside tailsitter wing needs in 10 m/s of wind). The thrust MAGNITUDE already includes F_ext via
   * the INDI force channel. Not used in ground contact (F_ext then contains the gear reaction).
   */
  _windFF(s, fDesNed) {
    const off = !this.FextB || this._onGround() || this.c.windFF === false || (this.mode === 'takeoff' && -s.pos[2] < 1);
    const Fe = off ? [0, 0, 0] : qRotate(s.q, this.FextB);
    const m = this.model.mass;
    // a further first-order low-pass (τ = windFFTau) on the NED horizontal force: the feed-forward is for wind on
    // the position-loop time scale; faster content is accelerometer vibration (attitude/servo jitter otherwise)
    const dt = 1 / this.hz;
    const aN = this.fWind[0].update(Fe[0] / m, dt), aE = this.fWind[1].update(Fe[1] / m, dt);
    this.windAccNE = [aN, aE];
    // THRUST DIRECTION from the full force balance T u = m a_des − m g − F_ext (Smeur et al.), with F_ext split
    // along / across the current thrust axis u (direction of the rotor force Σ T_i a_i): the component along u only
    // changes the magnitude (INDI force channel), so the direction uses the perpendicular part F_⊥ — same
    // equilibrium (m a_des − m g − F_⊥ = (T + F_∥) u), but a body-fixed load along the axis (rotor-wash download on
    // the wing, ≈ 25 % of the Osprey hover thrust) does not feed back into the lean. The former horizontal-only
    // compensation dropped the VERTICAL aerodynamic force: a hovering tilt-wing in wind carries 30–40 % of its
    // weight on the tilted wing, so its lean atan((a_h + D/m)/g) ≈ 41° fell short of the needed
    // atan((m a_h + D)/(W − L)) ≈ 54°; the INDI z-channel held the altitude with the thrust too upright and the
    // position loop saturated while it drifted downwind at 1 m/s (gust0, seed offset 5: 17 m). The upward
    // component keeps a 0.25 g floor (unidirectional rotors). windFFVertical: false restores horizontal-only.
    let Fp = Fe;
    const nr = this.FrotB ? vNorm(this.FrotB) : 0;
    if (!off && this.c.windFFVertical !== false && nr > 0.05 * m * G0) {
      const u = vScale(qRotate(s.q, this.FrotB), 1 / nr);
      const fu = Fe[0] * u[0] + Fe[1] * u[1] + Fe[2] * u[2];
      Fp = [Fe[0] - fu * u[0], Fe[1] - fu * u[1], Fe[2] - fu * u[2]];
    }
    const pN = this.fWind[2].update(Fp[0] / m, dt), pE = this.fWind[3].update(Fp[1] / m, dt), pD = this.fWind[4].update(Fp[2] / m, dt);
    if (off) return fDesNed;
    const f = this.c.windFFVertical === false
      ? [fDesNed[0] - aN, fDesNed[1] - aE, fDesNed[2]]
      : [fDesNed[0] - pN, fDesNed[1] - pE, Math.min(fDesNed[2] - pD, -0.25 * G0)];
    // lean limit for the compensated thrust vector: the vehicle's MC tilt limit unless a wider wind envelope is set
    const tMax = (this.c.tiltMaxWindDeg ?? this.c.tiltMaxDeg) * DEG;
    const lim = Math.tan(tMax);
    const up = -f[2];
    if (this.type === 'tiltwing' && this.c.wingTiltFF !== false && up > 0) {
      // the wing tilt adds +wingTiltFwdDeg / −wingTiltAftDeg of thrust lean along the heading (fuselage within tMax)
      const cp = Math.cos(this.yawSp), sp = Math.sin(this.yawSp);
      let fx = f[0] * cp + f[1] * sp, fy = -f[0] * sp + f[1] * cp;
      const fwd = Math.tan(Math.min(80 * DEG, tMax + (this.c.wingTiltFwdDeg ?? 45) * DEG));
      const aft = Math.tan(Math.min(80 * DEG, tMax + (this.c.wingTiltAftDeg ?? 10) * DEG));
      fx = clamp(fx, -up * aft, up * fwd);
      fy = clamp(fy, -up * lim, up * lim);
      f[0] = fx * cp - fy * sp; f[1] = fx * sp + fy * cp;
      return f;
    }
    const h = Math.hypot(f[0], f[1]);
    if (up > 0 && h > up * lim) { const k = (up * lim) / h; f[0] *= k; f[1] *= k; }
    return f;
  }

  /**
   * Weathervane (PX4 WV_EN for fixed-wing VTOLs in hover): after a back transition and for the landing, yaw to the
   * minimum-drag heading. A horizontal wing hovering tail- or side-on to the wind loads the pitch/roll axes
   * with reversed-flow wing/tail moments that can exceed the hover authority (Osprey: nose-down departure in a
   * 9 m/s tailwind), so those types turn the nose into the wind. A wing that is BROADSIDE to the heading in hover
   * — tailsitter belly — is at its MAXIMUM drag belly-into-wind (C_D·A ≈ 0.8–0.9 m² vs ≈ 0.15 m² edge-on): it
   * turns edge-on (wind along the span, nearest of ±90°). The tilt-wing turns nose into the wind: its hover
   * wing-tilt feed-forward (_tiltwingHoverAttitude) tilts the wing toward cruise so it flies at slow-flight
   * incidence (6.5 m/s: ≈ 35 % of the weight on the wing, fuselage level); without the feed-forward (wingTiltFF
   * false) nose-into-wind needed the full 30° fuselage lean and it turns edge-on instead.
   * The wind direction comes from the measured drag (−F_ext,h, as PX4 infers it from the attitude setpoint), not
   * from the air-data vector.
   */
  _weathervane(dt, s) {
    if (!this.weathervane || this.c.weathervane === false || !this.windAccNE) return;
    if (-s.pos[2] < 1.5 || this._onGround()) return;
    const [aN, aE] = this.windAccNE;
    if (Math.hypot(aN, aE) < (this.c.wvMinAcc ?? 0.5)) return; // ≈ 3° of lean
    const upwind = Math.atan2(-aE, -aN);
    let target = upwind;
    // tilt-wing with the hover wing-tilt feed-forward (default): nose into the wind — the wing then tilts toward
    // cruise and flies at slow-flight incidence (lift instead of broadside drag, fuselage level); edge-on only when
    // the feed-forward is disabled (c.wingTiltFF === false) or requested (c.wvEdgeOn)
    const twEdge = this.type === 'tiltwing' && this.chi < 0.3 && (this.c.wingTiltFF === false || this.c.wvEdgeOn === true);
    if (this.tailsitter || twEdge) {
      const a = wrapPi(upwind + Math.PI / 2), b = wrapPi(upwind - Math.PI / 2);
      target = Math.abs(wrapPi(a - this.yawSp)) <= Math.abs(wrapPi(b - this.yawSp)) ? a : b;
    }
    const step = (this.c.wvRateDeg ?? 20) * DEG * dt;
    this.yawSp = wrapPi(this.yawSp + clamp(wrapPi(target - this.yawSp), -step, step));
  }

  /**
   * Pre-transition stability gate (front transition starts from a settled hover only): attitude error to the hover
   * setpoint < gate.tiltDeg (5°), body rates < gate.rateDeg (15°/s), drift < gate.vh (1.5 m/s) and |v_z| < gate.vz
   * (0.5 m/s), all held for gate.hold (0.5 s). A front transition entered while the hover is still hunting (Osprey
   * with an off-nominal CG: nacelle trim 10° and a pitch oscillation of ±10°) starts the acceleration with a pitch
   * and nacelle transient that the P1 schedule then amplifies. After gate.timeout (10 s) it starts anyway
   * ('front-gate-timeout' event) rather than hold the mission for ever.
   */
  _frontGate(dt, s, k, o) {
    const g = { tiltDeg: 5, rateDeg: 15, vh: 1.5, vz: 0.5, hold: 0.5, timeout: 10, ...(this.c.frontGate || {}) };
    const q = s.q, qs = o.qSp;
    const cHalf = Math.abs(q[0] * qs[0] + q[1] * qs[1] + q[2] * qs[2] + q[3] * qs[3]);
    const attErr = 2 * Math.acos(Math.min(1, cHalf));
    const rate = vNorm(s.omega);
    const ok = attErr < g.tiltDeg * DEG && rate < g.rateDeg * DEG && Math.hypot(s.vel[0], s.vel[1]) < g.vh && Math.abs(s.vel[2]) < g.vz;
    const fp = this.frontPending;
    fp.ok = ok ? fp.ok + dt : 0;
    const timeout = k.t - fp.t0 > g.timeout;
    if (fp.ok >= g.hold || timeout) {
      if (timeout) this.events.push({ t: k.t, type: 'front-gate-timeout', attErrDeg: attErr / DEG, rateDeg: rate / DEG });
      this.events.push({ t: k.t, type: 'front-gate-pass', wait: k.t - fp.t0 });
      this.frontPending = null;
      this._startFront(s, k.t, fp.heading);
    }
  }

  /**
   * ATTITUDE / RATE QUAD-CHUTE (PX4 VT_FW_QC_P / VT_FW_QC_R; ArduPilot Q_ASSIST_ANGLE / Q_ASSIST_DELAY; plus a body-rate
   * guard), active in the front transition, in fixed-wing flight and in the back transition. The existing altitude /
   * timeout quad-chutes react to the CONSEQUENCE of a departure (15 m of height loss: the Osprey that departed in the
   * reverse flow of a downwind front transition tumbled at ~200°/s for 2.5 s before they fired); this one reacts to the
   * departure itself. Conditions (tr.qc* parameters, see vtol.js for the threshold rationale and measured margins):
   *   |θ − θ_sp| > qcPitchErrDeg   or   |φ − φ_sp| > qcRollErrDeg   or   |φ| > qcRollDeg      held qcAttTime (0.25 s)
   *     (an error counts only while it is not recovering: it must not be on course to drop below its threshold within
   *      qcAttTime — setpoint steps from the pilot or the L1 guidance start with large, quickly shrinking errors)
   *   |ω| > qcRateDeg while the total attitude-error angle grows                          held qcRateTime (0.1 s)
   * θ, φ = elevations of body x and body y above the horizon (actual vs setpoint attitude of this tick): equal to the
   * Euler pitch and ≈ roll·cosθ near level flight, and free of the Euler singularity of a nose-up tailsitter.
   * Action: multicopter mode at once (PX4: "quad-chute → MC_MODE"), see _quadChuteToMc. tr.qcAttitude === false disables.
   * Returns true when it fired. Also records per-mode peaks of the four metrics (this.qcPeak) for the reports.
   */
  _qcMonitor(dt, s, out, k) {
    const mode = this.mode;
    if ((mode !== 'front' && mode !== 'back' && mode !== 'fw') || !out || !out.qSp) { this.qcT.att = 0; this.qcT.rate = 0; this.qcE = null; return false; }
    const tr = this.tr, c = this.c;
    const q = s.q, qs = out.qSp;
    // elevations: z-component (NED down) of the rotated body axes
    const xz = 2 * (q[1] * q[3] - q[0] * q[2]), yz = 2 * (q[2] * q[3] + q[0] * q[1]);
    const xzs = 2 * (qs[1] * qs[3] - qs[0] * qs[2]), yzs = 2 * (qs[2] * qs[3] + qs[0] * qs[1]);
    const th = Math.asin(clamp(-xz, -1, 1)), thS = Math.asin(clamp(-xzs, -1, 1));
    const ph = Math.asin(clamp(yz, -1, 1)), phS = Math.asin(clamp(yzs, -1, 1));
    const ePitch = Math.abs(th - thS), eRoll = Math.abs(ph - phS), roll = Math.abs(ph);
    const w = s.omega, rate = Math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    const pk = this.qcPeak[mode] || (this.qcPeak[mode] = { pitchErr: 0, rollErr: 0, roll: 0, rate: 0 });
    if (ePitch > pk.pitchErr) pk.pitchErr = ePitch;
    if (eRoll > pk.rollErr) pk.rollErr = eRoll;
    if (roll > pk.roll) pk.roll = roll;
    if (rate > pk.rate) pk.rate = rate;
    // total attitude-error angle (rotation from the actual to the setpoint attitude, ∈ [0, π]; monotone in the true
    // attitude difference, unlike the elevations, which fold back beyond ±90°)
    const angTo = (a) => 2 * Math.acos(Math.min(1, Math.abs(a[0] * qs[0] + a[1] * qs[1] + a[2] * qs[2] + a[3] * qs[3])));
    const eAng = angTo(q);
    // Error rates due to the AIRCRAFT's motion (rad/s): this tick's errors minus the previous attitude's errors against
    // the SAME (current) setpoint, so setpoint steps and setpoint noise do not enter; low-passed (τ 0.03 s) against
    // attitude-estimate noise. Used by the recovery tests below.
    const pe = this.qcE;
    let dP = 0, dR = 0, dA = 0;
    if (pe) {
      const a = Math.min(1, dt / 0.03);
      pe.dP += a * ((ePitch - Math.abs(pe.th - thS)) / dt - pe.dP);
      pe.dR += a * ((eRoll - Math.abs(pe.ph - phS)) / dt - pe.dR);
      pe.dA += a * ((eAng - angTo(pe.q)) / dt - pe.dA);
      dP = pe.dP; dR = pe.dR; dA = pe.dA;
    }
    this.qcE = { th, ph, q: [q[0], q[1], q[2], q[3]], dP, dR, dA };
    if (tr.qcAttitude === false) return false;
    // An attitude ERROR above its threshold counts toward the persistence time only while it is NOT recovering. A
    // setpoint STEP starts with an error that the attitude loop then removes at up to its rate limit ω_max: a pilot's
    // full roll-stick reversal in manual FW is a 2·rollMax bank-error step (60° by default, 100° at the schema's 50°
    // maximum); an L1 line switch or a loiter entry steps the bank setpoint by up to rollMax. Recovering = shrinking at
    // least at min(qcRecoverRateDeg, (e − e_thr) / (qcAttTime + (e − e_thr)/ω_max)): either fast enough to be back under
    // the threshold within the time a rate-limited response needs for the excess plus the persistence time, or at a
    // clear manoeuvre rate (30°/s — light-aircraft minimum roll performance; an airframe whose ailerons limit it below
    // ω_max still reverses a 100° bank step at ≈ 100°/s, quadplane at rollMax 50°). Without this test every preset
    // quad-chuted on a manual roll reversal (roll-error after 0.25 s). A departure's error grows or stalls (a stalled
    // error drifting at a few °/s, with noise, is not recovering), so it is caught unchanged.
    const Ta = tr.qcAttTime ?? 0.25;
    const rm = c.rateMaxDeg || [200, 200];
    const wMax = Math.max(1, Math.min(rm[0], rm[1])) * DEG, wRec = (tr.qcRecoverRateDeg ?? 30) * DEG;
    const recovering = (e, thr, de) => de < 0 && -de >= Math.min(wRec, (e - thr) / (Ta + (e - thr) / wMax));
    const thP = (tr.qcPitchErrDeg ?? 30) * DEG, thR = (tr.qcRollErrDeg ?? 30) * DEG;
    // absolute bank limit: at least qcRollMarginDeg (30°, the default configuration's margin 60° − 30°) above the
    // commanded bank envelope control.rollMaxDeg (schema ≤ 50°; PX4 likewise requires VT_FW_QC_R > FW_R_LIM): at
    // rollMax 50° a coordinated turn overshoots to ≈ 57° in calm air
    const rollLim = Math.max(tr.qcRollDeg ?? 60, (c.rollMaxDeg ?? 30) + (tr.qcRollMarginDeg ?? 30)) * DEG;
    const attBad = ePitch > thP && !recovering(ePitch, thP, dP) ? 'pitch-error' : eRoll > thR && !recovering(eRoll, thR, dR) ? 'roll-error' : roll > rollLim ? 'roll' : null;
    this.qcT.att = attBad ? this.qcT.att + dt : 0;
    // RATE GUARD: a body rate above qcRateDeg that carries the aircraft AWAY from its setpoint attitude (total error
    // angle growing) — a tumble / departure. A large rate that REDUCES the error is the attitude loop doing its job: the
    // FW/MC rate limit is 200°/s, and a manual roll-stick reversal or an L1 bank step is flown at 120–150°/s (the bare
    // |ω| > 120°/s test quad-chuted the tailsitter, Osprey, tilt-wing and tilt-tri on a manual roll reversal).
    this.qcT.rate = rate > (tr.qcRateDeg ?? 120) * DEG && dA > 0 ? this.qcT.rate + dt : 0;
    let reason = null;
    if (this.qcT.rate >= (tr.qcRateTime ?? 0.1) - 1e-9) reason = 'rate';
    else if (attBad && this.qcT.att >= (tr.qcAttTime ?? 0.25) - 1e-9) reason = attBad;
    if (!reason) return false;
    this._quadChuteToMc(s, k, reason, { pitchErrDeg: ePitch / DEG, rollErrDeg: eRoll / DEG, rollDeg: roll / DEG, rateDeg: rate / DEG });
    return true;
  }

  /**
   * Quad-chute to multicopter mode (attitude / rate trigger). Reported as 'front-transition-abort' / 'fw-abort' /
   * 'back-transition-abort' with quadChute: 'attitude' (a failed segment). The hover setpoint is the braking point
   * x + v|v|/(2 a_max) at the current altitude, but at least tr.minAltitude; the heading setpoint is the FW course or the
   * transition heading (not the Euler yaw of a tumbling attitude) and the weathervane then turns the nose into the wind. The MC loop takes
   * the attitude at once; the tilts / lift-rotor availability return to the hover configuration at their normal rates
   * (_mcOut), as PX4 does in MC_MODE.
   */
  _quadChuteToMc(s, k, reason, info) {
    const from = this.mode;
    const type = from === 'fw' ? 'fw-abort' : from === 'front' ? 'front-transition-abort' : 'back-transition-abort';
    this.events.push({ t: k.t, type, reason, quadChute: 'attitude', from, ...info });
    const v = s.vel, a = this.c.accMaxH;
    const alt = Math.max(k.alt, this.tr.minAltitude);
    this.posSp = [s.pos[0] + v[0] * Math.abs(v[0]) / (2 * a), s.pos[1] + v[1] * Math.abs(v[1]) / (2 * a), -alt];
    // heading: in FW the course (the aircraft flies nose-first); in a transition the transition heading setpoint is kept
    // (the vehicle may be sliding backwards, and the Euler yaw of a tumbling attitude flips by 180° through ±90° pitch)
    if (from === 'fw' && Math.hypot(v[0], v[1]) > 5) this.yawSp = Math.atan2(v[1], v[0]);
    this.hHold = alt;
    this.weathervane = true;
    this.frontPending = null;
    this.qcT.att = 0; this.qcT.rate = 0; this.qcE = null;
    this._setMode('hover', k.t);
    this.pos.reset?.();
    this.itemDone = true;
  }

  _startFront(s, t, heading) {
    this._setMode('front', t, 'P1');
    this.weathervane = false;
    this.crabSp = null;
    this.track = { start: [s.pos[0], s.pos[1]], dir: [Math.cos(heading), Math.sin(heading)], heading };
    this.hHold = -s.pos[2];
    this.vAlongSp = Math.max(0, s.vel[0] * Math.cos(heading) + s.vel[1] * Math.sin(heading));
    this.frontAlt0 = -s.pos[2];
    // fuselage pitch setpoint starts at the hover attitude and is slewed to pitchFront (see _frontOut)
    this.frontPitch = clamp(qToEuler(s.q)[1], (this.c.pitchMinDeg ?? -15) * DEG, (this.c.pitchMaxDeg ?? 20) * DEG);
    if (this.tailsitter) { this.tsPitch = this._trackPitch(s.q, this.track.dir); this.tsBranch = 'thrust'; }
    this.pos.reset?.();
    this.events.push({ t, type: 'front-transition-start' });
  }

  _startBack(s, t, euler) {
    const heading = Math.atan2(s.vel[1], s.vel[0]);
    this._setMode('back', t, 'tilt');
    this.track = { start: [s.pos[0], s.pos[1]], dir: [Math.cos(heading), Math.sin(heading)], heading };
    // tailsitter: keep the body heading (the crab angle of the cruise in a crosswind); _backOut steers it along the
    // air-relative course while the wing still flies, so the pitch-up happens without sideslip
    this.yawSp = this.tailsitter ? this._heading(s.q) : euler[2];
    this.hHold = -s.pos[2];
    this.vAlongSp = Math.hypot(s.vel[0], s.vel[1]);
    this.decelI = Math.max(0, euler[1]);
    this.backPitchCeil = clamp(euler[1] + 2 * DEG, -6 * DEG, this.tr.pitchBackMax); // balloon guard (see _backOut)
    this.aoaCeil = null; this.tsAoaCeil = null; this.tsAoaRelease = false; // alpha protection (see _backOut)
    this.backBelowVs = 0; this.backWingRelease = false; // committed-to-rotors latch (see _backOut)
    if (this.tailsitter) this.tsPitch = this._trackPitch(s.q, this.track.dir);
    this.pos.reset?.();
    // vertical-gust intensity measured in FW (m/s) and the resulting α margin at the entry speed (see _turbMargin)
    const sigmaW = Math.sqrt(Math.max(0, this.turb.var));
    this.events.push({ t, type: 'back-transition-start', V: this.vAlongSp, sigmaW, turbMarginDeg: this._turbMargin(s.airspeed) / DEG });
  }

  /**
   * Tailsitter allocation weights. Yaw (about the world vertical) is the low-priority moment, and the world
   * vertical is body x when nose-up but body z when level, so the body-x (L) and body-z (N) weights are blended
   * with the elevation θ of body x: nose-up [.., 5, 100, 100], level [.., 100, 100, 5].
   */
  _tsWv(q, wFx, wFz) {
    const s2 = Math.sin(this._trackPitch(q)) ** 2;
    return [wFx, 0, wFz, 100 - 95 * s2, 100, 5 + 95 * s2];
  }

  /**
   * Elevation of the body x axis above the horizon (tailsitter "pitch", quaternion-based, no Euler singularity). With a
   * track direction d: the SIGNED pitch in the vertical plane of d, atan2(up, x_b·d) ∈ (−180°, 180°], i.e. > 90° when
   * the nose leans back against the track. Used to start the transitions from the actual attitude: a nose-up tailsitter
   * hovering in a 6.5 m/s TAIL wind leans its nose 43° back (θ = 137° in the track plane); starting the pitch-over setpoint
   * from the unsigned elevation (47°, nose FORWARD) commanded an 86° flip through the vertical at 200°/s (found by the
   * body-rate quad-chute guard, wind180).
   */
  _trackPitch(q, d) {
    const xb = qRotate(q, [1, 0, 0]);
    if (d) return Math.atan2(-xb[2], xb[0] * d[0] + xb[1] * d[1]);
    return Math.atan2(-xb[2], Math.hypot(xb[0], xb[1]));
  }

  /** Track-following MC loop used during transitions: along-track velocity setpoint + hold line/alt. */
  _trackLoop(dt, s, vAlong, accLimH, extra = {}) {
    const d = this.track.dir;
    const rel = [s.pos[0] - this.track.start[0], s.pos[1] - this.track.start[1]];
    const along = rel[0] * d[0] + rel[1] * d[1];
    const posSp = [this.track.start[0] + d[0] * along, this.track.start[1] + d[1] * along, -this.hHold];
    const velFF = [d[0] * vAlong, d[1] * vAlong, 0];
    const pc = this.pos.update(dt, { pos: s.pos, vel: s.vel }, { posSp, velFF, velMaxH: 40, accMaxH: accLimH, ...extra });
    return pc;
  }

  /** Tailsitter attitude setpoint: pitch θ in the vertical plane of the track, coordinated bank φ about it. */
  _tsAttitude(theta, bank, heading, d) {
    const qPlane = qFromEuler(0, theta, heading);
    if (!bank) return qPlane;
    return qMul(qFromAxisAngle([d[0], d[1], 0], bank), qPlane);
  }

  /**
   * Tailsitter transition inversion: pitch θ (body-x elevation) and thrust T such that thrust + wing aero
   * produce the desired in-plane force (see header). Returns { theta, T, alpha, branch, feasible, Fup, Flat }.
   */
  _tsSolve(s, accNED, d) {
    const m = this.model.mass;
    const Fh = m * (accNED[0] * d[0] + accNED[1] * d[1]);
    const Fup = m * (G0 - accNED[2]);
    const Flat = m * (-accNED[0] * d[1] + accNED[1] * d[0]);
    const va = qRotate(s.q, s.airVelBody);
    // wind not yet estimated: horizontal airspeed from the pitot (reads ≤ the airspeed at large flow angles: conservative
    // lift), not the ground speed (a tail wind would look like lift that is not there)
    const vh = this.windOK === false ? s.airspeed : va[0] * d[0] + va[1] * d[1], vup = -va[2];
    const Vp = Math.hypot(vh, vup);
    const gam = Vp > 1 ? Math.atan2(vup, vh) : 0;
    const qS = 0.5 * s.rho * Vp * Vp * this.wingPolar.S;
    const sg = Math.sin(gam), cg = Math.cos(gam);
    let Tcap = 0;
    for (let i = 0; i < this.nR; i++) Tcap += this.Tmax[i];
    const Tlim = 0.85 * Tcap;
    const roots = [];
    let prev = null;
    let bestT0 = null; // fallback: vertical balance with idle thrust
    for (let th = 95 * DEG; th >= -12 * DEG - 1e-9; th -= 2.5 * DEG) {
      const a = this.wingPolar.coeffs(th - gam);
      const L = qS * a.CL, D = qS * a.CD;
      const Ah = -L * sg - D * cg, Aup = L * cg - D * sg;
      const Rh = Fh - Ah, Rup = Fup - Aup;
      const st = Math.sin(th), ct = Math.cos(th);
      const r = Rh * st - Rup * ct;
      const T = Rh * ct + Rup * st;
      const cur = { th, r, T, alpha: th - gam, Rup, sigma: a.sigma };
      if (prev && prev.r > 0 && r <= 0) {
        const f = prev.r / (prev.r - r);
        roots.push({ theta: prev.th + f * (th - prev.th), T: prev.T + f * (T - prev.T), alpha: prev.alpha + f * (cur.alpha - prev.alpha), sigma: prev.sigma + f * (cur.sigma - prev.sigma) });
      }
      // idle-thrust vertical balance: lowest θ (attached flow) where the aero vertical force alone suffices
      if (prev && prev.Rup <= 0 && Rup > 0 && a.sigma < 0.5) {
        const f = prev.Rup / (prev.Rup - Rup);
        bestT0 = { theta: prev.th + f * (th - prev.th), T: 0, alpha: prev.alpha + f * (cur.alpha - prev.alpha), sigma: a.sigma };
      }
      prev = cur;
    }
    let best = null;
    for (const r of roots) if (r.T >= 0 && r.T <= Tlim && (!best || r.T < best.T)) best = r;
    let feasible = !!best;
    if (!best) {
      if (bestT0 && !roots.some((r) => r.T >= 0)) best = bestT0;           // decelerating: glide, aero only
      else if (roots.length) best = roots.reduce((a, b) => (Math.abs(b.T - Tlim) < Math.abs(a.T - Tlim) ? b : a));
      else best = { theta: Math.atan2(Fup, Math.max(Fh, 0)), T: Math.hypot(Fh, Fup), alpha: 0, sigma: 1 };
    }
    return { ...best, branch: best.sigma < 0.5 ? 'wing' : 'thrust', feasible, Fup, Flat, Fh, Vp };
  }

  _frontOut(dt, s, k) {
    const tr = this.tr;
    const V = k.Vfwd ?? k.V; // forward airspeed (schedule + hand-over trigger)
    // Wings-level crab into a crosswind (non-tailsitters): hold the nose along the AIR-relative velocity of the
    // track, ψ = χ − asin(w⊥/V), instead of along the ground track. Holding ψ = χ in a 6.5 m/s crosswind means
    // ~25° of sideslip at 15 m/s; the fins/tilted wings then weathervane the aircraft and the yaw demand eats the
    // differential thrust and flaperons needed for roll (tilt-wing: lost 7.5 m). Slewed at 20°/s.
    let heading = this.track.heading;
    if (!this.tailsitter && s.windNED) {
      const d = this.track.dir;
      const wc = -s.windNED[0] * d[1] + s.windNED[1] * d[0];   // wind component toward the right of track
      const Va = Math.max(V, 5, Math.abs(wc) / 0.6);
      const crab = -Math.asin(clamp(wc / Va, -0.6, 0.6));
      this.crabSp = this.crabSp == null ? 0 : this.crabSp;
      this.crabSp += clamp(crab - this.crabSp, -20 * DEG * dt, 20 * DEG * dt);
      heading = wrapPi(heading + this.crabSp);
    }
    this.yawSp = heading;
    // abort conditions (quad-chute)
    if (this.tMode > tr.frontTimeout || k.alt < Math.min(tr.minAltitude, this.frontAlt0 - 1) || this.frontAlt0 - k.alt > tr.altLossAbort) {
      this.events.push({ t: k.t, type: 'front-transition-abort', reason: this.tMode > tr.frontTimeout ? 'timeout' : 'altitude' });
      this._startBack(s, k.t, k.euler);
      // recover to at least the minimum safe altitude (the back transition and the following hover hold hHold;
      // a posSp set here would be overwritten at the hover hand-over)
      this.hHold = Math.max(this.hHold, tr.minAltitude);
      return this._backOut(dt, s, k);
    }
    // accelerate along track. The target is an AIRSPEED (vTrans + 4 m/s) expressed as a ground-speed setpoint
    // with the estimated along-track wind: in a 6.5 m/s tailwind a ground-speed cap of vTrans + 4 would leave
    // the airspeed 2.5 m/s short of vTrans for ever (timeout abort).
    const d0 = this.track.dir;
    const wAlong = !this.windOK ? s.vel[0] * d0[0] + s.vel[1] * d0[1] - V // pitot (reads 0 in reverse flow: ≤ true tail wind)
      : s.windNED ? s.windNED[0] * d0[0] + s.windNED[1] * d0[1] : 0;
    const vTarget = Math.max(2, tr.vTrans + 4 + wAlong);
    this.vAlongSp = this.vAlongSp < vTarget ? Math.min(vTarget, this.vAlongSp + tr.accelFront * dt) : slew(this.vAlongSp, vTarget, tr.accelFront * dt);
    // never brake during a front transition: if the vehicle runs ahead of the ramp (tilt-wing tilt lead, gusts),
    // the setpoint follows the actual along-track speed instead of commanding a deceleration (which cuts the
    // forward-tilted rotors below the wing-borne speed and costs altitude)
    const vAl = s.vel[0] * d0[0] + s.vel[1] * d0[1];
    if (vAl > this.vAlongSp && vAl < vTarget) this.vAlongSp = vAl;
    const pc = this._trackLoop(dt, s, this.vAlongSp, tr.accelFront * 1.5 + 1, this.tailsitter ? { tiltMax: 80 * DEG } : {});
    const acc = pc.accSpNED;
    const fDesNed = vSub(acc, GNED);
    let qSp, Wv;
    const d = this.track.dir;
    const aLat = -acc[0] * d[1] + acc[1] * d[0];
    const roll = clamp(Math.atan2(aLat, G0), -20 * DEG, 20 * DEG);
    // Fuselage pitch: slewed (frontPitchRateDeg, 6°/s) from the hover attitude at transition start to
    // pitchFront — attitude-setpoint continuity, as PX4 keeps the MC attitude through the hand-over — instead of
    // a step. In a tailwind the hover lean is ~20° nose-up with the body-axis flow REVERSED (tail upstream, pitch
    // statically unstable); the step commanded ~50°/s nose-down, overshot level and departed with nacelles and
    // elevator saturated (Osprey wind180: 4/16 turbulence seeds failed with the step, 1/16 at 6°/s; 15°/s: 3/16).
    this.frontPitch = slew(this.frontPitch ?? tr.pitchFront, tr.pitchFront, (tr.frontPitchRateDeg ?? 6) * DEG * dt);

    if (this.type === 'tiltrotor' || this.type === 'tiltwing') {
      const sched = scheduleFraction(tr.tiltSchedule, V);
      let target;
      if (this.sub === 'P1') {
        target = Math.max(tr.tiltP1, sched);
        if (this.type === 'tiltwing') {
          // Tilt-wing: lead the airspeed schedule so the forward thrust component exceeds the broadside
          // wing drag (otherwise chi(V) and V(chi) meet at a low-speed fixed point). Hold the tilt while the
          // rotors are saturated (no vertical-force margin left) or the vehicle is sinking.
          const lead = tr.tiltLeadV ?? 3;
          const schedLead = scheduleFraction(tr.tiltSchedule, V + lead);
          const rotSat = this.lastCmd ? this.lastCmd.sat.filter((n) => n.startsWith('rotor')).length : 0;
          // Sinking (> 0.3 m/s, or > 0.8 m below the entry altitude) means the tilted rotors + wing no longer
          // carry the weight — typically the lead has put the wing fully down below the wing-borne speed
          // (CL ≈ CLmax at 13 m/s). Then tilt back toward the plain airspeed schedule: the rotors regain a
          // vertical thrust component and the wing incidence rises.
          const sinking = s.vel[2] > 0.3 || this.frontAlt0 - k.alt > 0.8;
          const margin = rotSat === 0 && !sinking;
          const sched0 = scheduleFraction(tr.tiltSchedule, V);
          target = Math.max(tr.tiltP1, margin ? schedLead : sinking ? Math.min(this.chi, Math.max(sched0, this.chi - 0.1)) : Math.min(schedLead, this.chi));
        } else if (this.c.tiltTrimHold !== false && this._tiltPinnedAft(s)) {
          // TRIM-AUTHORITY HOLD: an allocated transition tilt pinned at the hover-side edge of its band means the
          // pitch trim needs the rotors further back than the schedule allows (Osprey with the CG 3 cm forward:
          // nacelles trimmed 10° aft in hover, hubs 0.28 m above the CG, so tilting forward adds T·h·sin δ of
          // nose-down moment that nothing else can cancel at low airspeed). Advancing the schedule then pushes the
          // nacelles forward past the trim and the nose departs (−90° pitch at 0.4 tilt). The tilt is held until
          // the airspeed gives the elevator/wing the authority to release them (the band edge clears). (Walking the
          // tilt back toward hover while pinned was tried: the acceleration then stalls and the cg-fwd case aborted
          // with 15 m of height loss.)
          target = Math.min(target, this.chi);
        }
        this.chi = slew(this.chi, target, tr.tiltRate * dt);
        if (V >= tr.vTrans && this.tMode >= tr.minTime) { this.sub = 'P2'; this.tP2 = 0; }
      } else {
        this.tP2 = (this.tP2 || 0) + dt;
        this.chi = slew(this.chi, 1, dt / Math.max(tr.p2Dur, 0.1));
        this.liftScale = slew(this.liftScale, 0, dt / Math.max(tr.liftRampDown, 0.1));
        if (this.chi >= 0.999) {
          this._enterFw(s, k);
        }
      }
      qSp = qFromEuler(roll, this.frontPitch, heading);
      Wv = [6, 0, 10, 100, 100, 5];
    } else if (this.type === 'standard') {
      this.cruiseScale = slew(this.cruiseScale, 1, 2 * dt);
      qSp = qFromEuler(roll, this.frontPitch, heading);
      Wv = [6, 0, 10, 100, 100, 5];
      if (V >= tr.vTrans && this.tMode >= tr.minTime) this._enterFw(s, k);
    } else { // tailsitter: lift-model inversion for pitch, INDI on body-x force for thrust
      const sol = this._tsSolve(s, acc, d);
      if (sol.branch === 'wing') this.tsBranch = 'wing';
      const rate = tr.tailsitterPitchRate;
      this.tsPitch = slew(this.tsPitch, clamp(sol.theta, tr.tailsitterFwPitch - 4 * DEG, 90 * DEG), rate * dt);
      const bank = clamp(Math.atan2(sol.Flat, Math.max(sol.Fup, 1)), -25 * DEG, 25 * DEG);
      qSp = this._tsAttitude(this.tsPitch, bank, heading, d);
      Wv = this._tsWv(s.q, 10, 1);
      this.sub = this.tsBranch === 'wing' ? 'P2' : 'P1';
      const pitchNow = this._trackPitch(s.q);
      if (this.tsBranch === 'wing' && V >= tr.vTrans && this.tMode >= tr.minTime && Math.abs(pitchNow - sol.theta) < 8 * DEG) this._enterFw(s, k);
    }
    const fDesBody = qRotateInv(s.q, fDesNed);
    return { qSp, yawRateFF: 0, att: 'mc', fDesBody, accSp: acc, velSp: pc.velSpNED, Wv, allocTilts: true };
  }

  _enterFw(s, k) {
    this._setMode('fw', k.t);
    this.events.push({ t: k.t, type: 'fw-mode', V: k.V, altLoss: this.frontAlt0 - k.alt });
    this.chi = this.type === 'standard' || this.tailsitter ? this.chi : 1;
    // initialise TECS with the current (RPM-estimated) thrust along body x and pitch
    let Fx = 0;
    for (let i = 0; i < this.nR; i++) Fx += this.est.F[i] ? this.est.F[i][0] : 0;
    const pitch = this.tailsitter ? this._trackPitch(s.q) : k.euler[1];
    this.tecs.reset?.({ thrust: Math.max(Fx, 0), pitch, h: k.alt, V: k.V });
    this.fwVm = null; // underspeed-protection turbulence tracker (see _fwOut)
    this.fVdot.reset(this.sfFL[0] - G0 * Math.sin(pitch));
    this.aspdCF = { V: k.V, b: 0 }; // TECS airspeed complementary filter (see _fwOut)
    if (!this.fwSp) this.fwSp = {};
    this.fwSp.hSp = this.fwSp.hSp ?? this.hHold ?? k.alt;
    if (this.track) this.fwSp.line = this.fwSp.line ?? { start: [this.track.start[0], this.track.start[1]], dir: this.track.dir };
    this.itemDone = true;
  }

  _fwOut(dt, s, k) {
    const tr = this.tr, c = this.c;
    this.liftScale = slew(this.liftScale, 0, dt / Math.max(tr.liftRampDown, 0.1));
    if (this.type === 'standard') this.cruiseScale = 1;
    if (this.type === 'tiltrotor' || this.type === 'tiltwing') {
      // airplane mode (χ = 1), or the opt-in PARTIAL-CONVERSION cruise tilt (c.cruiseTiltDeg, see _cruiseChi), slewed
      // at c.cruiseTiltRateDeg (10°/s of tilt travel) after the FW entry so that TECS absorbs the thrust/lift change
      const chiC = this._cruiseChi();
      this.chi = chiC >= 1 ? 1 : slew(this.chi, chiC, ((c.cruiseTiltRateDeg ?? 10) * DEG / this._tiltRange()) * dt);
    }
    this._aoaEst(dt, s, k); // keeps the synthetic-AoA offset filter converged for the back transition
    const sp = this.fwSp || {};
    const Vsp = sp.speed ?? c.cruiseSpeed;
    let hSp = sp.hSp ?? k.alt;
    // FW quad-chute (PX4 VT_QC_ALT_LOSS / VT_FW_MIN_ALT): an uncommanded descent > fwQcAltErr below the altitude
    // setpoint, or sinking below minAltitude, hands back to the rotors (back transition → hover) instead of
    // flying a stalled/untrimmable wing into the ground. Reported as an 'fw-abort' event (a failed segment).
    const hErr = hSp - k.alt;
    if (!(this.manual && this.manualMode) && this.tMode > 2 &&
        (hErr > (tr.fwQcAltErr ?? 12) || (k.alt < tr.minAltitude && hSp > tr.minAltitude && s.vel[2] > 1))) {
      this.events.push({ t: k.t, type: 'fw-abort', reason: hErr > (tr.fwQcAltErr ?? 12) ? 'altitude-error' : 'min-altitude', hErr });
      this._startBack(s, k.t, k.euler);
      this.hHold = Math.max(this.hHold, tr.minAltitude);
      return this._backOut(dt, s, k);
    }
    if (this.manual && this.manualMode) {
      // manual FW (PX4 FW Altitude-mode stick semantics): the throttle (R/F) and pitch (W/S) sticks command the climb
      // rate, 3 m/s at full deflection (summed, clamped); the roll stick the bank angle; the yaw stick a yaw rate (below)
      const climb = clamp((this.manual.throttle || 0) + (this.manual.pitch || 0), -1, 1);
      hSp = (this.fwSp.hSp = (this.fwSp.hSp ?? k.alt) + climb * 3 * dt);
    }
    const hDot = -s.vel[2];
    // airspeed rate ≈ specific force along body x − g sinθ (filtered accelerometer, see fVdot), BIAS-CORRECTED by a
    // second-order complementary filter on the pitot airspeed (ArduPilot AP_TECS _update_speed / TECS_SPD_OMEGA; PX4
    // TECS airspeed filter): e = V_pitot − V̂, b̂ += ω² e dt, V̇ = a_x + b̂, V̂ += (V̇ + √2 ω e) dt. TECS is a rate
    // controller — at equilibrium V̇_meas = K_V (V_sp − V) — so any constant error b in a_x (nav pitch error: b = −g δθ,
    // 0.3° → 0.05 m/s²; accelerometer bias) became a steady speed error b/K_V = 0.26 m/s (1.5 %) with the raw a_x;
    // the filter keeps the accelerometer for the fast part and lets the pitot define the mean (b̂ → −b).
    // ω = c.tecsSpdOmega = 0.5 rad/s: above the TECS speed bandwidth K_V = 0.2 rad/s (the mean rate comes from the pitot)
    // and far above the bias dynamics (constant / nav tilt error τ 60 s; settles in ≈ 11 s), but low enough that the
    // differentiated pitot noise (0.3 m/s 1σ per sample) stays out of the throttle: ArduPilot's default 2 rad/s gave a
    // 2–3 s, ±12 W power oscillation (quadplane steady-cruise σP 6.2 % vs 3.1 % at 0.5 rad/s, 4.2 % without the filter).
    const aX = this.fVdot.update(this.sfFL[0] - G0 * Math.sin(k.euler[1]), dt);
    if (!this.aspdCF) this.aspdCF = { V: k.V, b: 0 };
    const cf = this.aspdCF, wCF = c.tecsSpdOmega ?? 0.5;
    const eCF = k.V - cf.V;
    cf.b = clamp(cf.b + wCF * wCF * eCF * dt, -2, 2);
    const Vdot = aX + cf.b;
    cf.V += (Vdot + Math.SQRT2 * wCF * eCF) * dt;
    // TECS thrust limit = the forward thrust the running rotors can actually deliver at the current inflow (full-
    // throttle thrust from _rotorLimits, availability-scaled, along body x). With the default m·g (≈ 80 N vs
    // ≈ 25–40 N available at cruise speed) TECS never saw its thrust saturate: its energy integrator wound up
    // while the allocator clipped the rotors, and the underspeed blend requested thrust that does not exist.
    let FxMax = 0;
    for (let i = 0; i < this.nR; i++) { const ax = this.est.axis[i][0]; if (ax > 0) FxMax += this.Tmax[i] * ax; }
    // UNDERSPEED PROTECTION scheduled with the stall speed (PX4 FW_AIRSPD_STALL, load-factor-adjusted tas_min,
    // FW_WIND_ARSP_SC): V_s(ρ, n) = V_s,1g √(1.225/ρ) √n (n = 1/cos φ, bank of the attitude), σ_V = rms deviation
    // of the airspeed from its 3 s mean (turbulence). Airspeed-setpoint floor = fwVsFloor (1.25) V_s(ρ,n) + 1.5 σ_V;
    // underspeed onset at 1.2 V_s(ρ,n) + σ_V (TECS blends toward full thrust and speed-only pitch), full at
    // 1.05 V_s(ρ,n). The former defaults (onset 0.8 V_sp, band 0.15 V_sp) engaged only at ≈ 1.0 V_s for the
    // tailsitter (V_sp 18, V_s 13.8): no margin was protected.
    {
      // critically damped α-β tracker (ω = 1/3 s): follows speed ramps without lag, so the residual is turbulence
      const w = dt / 3, kv = Math.min(1, dt / 5);
      if (this.fwVm == null) { this.fwVm = k.V; this.fwVr = 0; this.fwVvar = 0; }
      const xp = this.fwVm + this.fwVr * dt, r = k.V - xp;
      this.fwVm = xp + 2 * w * r;
      this.fwVr += (w * w / dt) * r;
      this.fwVvar += kv * (r * r - this.fwVvar);
    }
    const vs0 = this.model.derived?.vStall;
    let usp = {};
    if (vs0 > 0) {
      const n = 1 / Math.max(0.5, Math.cos(k.euler[0]));
      const vsN = vs0 * Math.sqrt(1.225 / Math.max(0.5, s.rho || 1.225)) * Math.sqrt(n);
      const sig = Math.min(Math.sqrt(Math.max(0, this.fwVvar)), 0.1 * vsN);
      usp = { VminSp: (c.fwVsFloor ?? 1.25) * vsN + 1.5 * sig, VusOnset: 1.2 * vsN + sig, VusFull: 1.05 * vsN };
    }
    const te = this.tecs.update(dt, { h: k.alt, hDot, V: k.V, Vdot }, { hSp, Vsp, thrustMax: Math.max(FxMax, 1), ...usp });
    let rollSp;
    if (this.manual && this.manualMode) {
      rollSp = (this.manual.roll || 0) * c.rollMaxDeg * DEG;
    } else {
      let gd;
      if (sp.loiter) gd = this.lat.update({ posNED: s.pos, velNED: s.vel, V: k.V }, { center: sp.loiter.center, radius: sp.loiter.radius, dir: sp.loiter.dir ?? 1 });
      else if (sp.line) {
        const st = sp.line.start, d = sp.line.dir;
        gd = this.lat.update({ posNED: s.pos, velNED: s.vel, V: k.V }, { lineStart: [st[0], st[1]], lineEnd: [st[0] + d[0] * 1e4, st[1] + d[1] * 1e4] });
      } else gd = { rollSp: 0 };
      rollSp = gd.rollSp;
    }
    const pitchSp = te.pitchSp;
    const qSp = qFromEuler(rollSp, pitchSp, k.euler[2]);
    // manual yaw stick: an uncoordinated yaw rate on top of the turn coordination, FW_MAN_YAW_RATE at full stick (the
    // airplane-mode yaw requirement of FW_POLICY.floor: 10°/s) — a rudder / sideslip input (flat turn, de-crab); the
    // aircraft sideslips until weathercock stability balances the yaw effector, so it exercises rudder authority
    const yawMan = this.manual && this.manualMode ? clamp(this.manual.yaw || 0, -1, 1) * FW_MAN_YAW_RATE : 0;
    const yawRateFF = G0 * Math.tan(k.euler[0]) * Math.cos(k.euler[1]) / Math.max(k.V, 5) + yawMan;
    return { qSp, yawRateFF, att: 'fw', FxAbs: te.thrust, Wv: [3, 0, 0, 100, 100, 20], allocTilts: false };
  }

  _backOut(dt, s, k) {
    const tr = this.tr;
    const V = k.Vfwd ?? k.V;
    // COMMITTED-TO-ROTORS LATCH for the wing protections below (tilt-wing tilt hold, α pitch ceiling): they act
    // while the wing must still carry the aircraft, i.e. above V_s(ρ). Once the airspeed has stayed below V_s for
    // 0.3 s the conversion is committed and they stay released for the rest of the transition. Without the latch a
    // tilt-wing that stalled at 11.5 m/s (0.96 V_s, calm, CG +3 cm) and was pitched 7° nose-down by the α ceiling
    // re-accelerated above V_s, where the tilt hold froze the wing at 26° of tilt: a 10 s deadlock at
    // 12.6–13.2 m/s with 85 % of the wing separated, the ceiling pinned at its −6° floor.
    // The latch also sets once the aircraft has sunk tr.backSinkRelease (1.0 m) below the hold altitude: the wing is
    // then not holding the aircraft, whatever the airspeed (see DEFAULT_TRANSITION.backSinkRelease).
    {
      const wa0 = this._wingAlpha();
      if (wa0 && !this.backWingRelease) {
        const below = k.V < wa0.vs * Math.sqrt(1.225 / Math.max(0.5, s.rho || 1.225));
        this.backBelowVs = below ? this.backBelowVs + dt : 0;
        if (this.backBelowVs >= 0.3) this.backWingRelease = true;
        if (k.alt < this.hHold - (tr.backSinkRelease ?? 1.0)) {
          this.backWingRelease = true;
          this.events.push({ t: k.t, type: 'back-wing-release', reason: 'sink', V: k.V });
        }
      }
    }
    const aoa = this._aoaEst(dt, s, k); // wing AoA estimate (nav + gust-sensing synthetic AoA), polar argument
    // turbulence margin on the wing α limit (see DEFAULT_TRANSITION.turbAlphaK); the α protections below use αLimT
    const dAlphaT = this._turbMargin(k.V);
    this.backTurbMargin = dAlphaT;
    // availability: lift rotors back, pusher off
    this.liftScale = slew(this.liftScale, 1, dt / 0.3);
    if (this.type === 'standard') this.cruiseScale = slew(this.cruiseScale, 0, dt / 0.5);
    // tilt back
    if (this.type === 'tiltrotor') this.chi = slew(this.chi, 0, dt / Math.max(tr.btTiltDur, 0.2));
    else if (this.type === 'tiltwing') {
      const target = Math.min(1, scheduleFraction(tr.tiltSchedule, V));
      let chiT = Math.min(this.chi, target);
      // STALL PROTECTION of the tilting wing while it can still carry the aircraft (airspeed ≥ V_s(ρ)): the wing
      // incidence to the free stream is α_body + incidence + wing tilt, and in a power-off deceleration the rotors
      // are near idle, so there is no slipstream to lower it. The tilt toward hover is held where the unblown wing
      // would exceed α_stall − 3° (measured α_body from the air data); the aircraft keeps slowing wing-borne (drag,
      // decel pitch-up within the same limit) and the wing tilts on schedule once below V_s, where the rotors must
      // take the weight anyway. The airspeed schedule alone (built for the powered front transition) tilted the
      // wing 12–25° up at 13–14 m/s with idle rotors: 80–100 % of the wing separated at 1.1 V_s.
      const ws = this._wingAlpha();
      if (ws && ws.range > 0 && !this.backWingRelease && k.V >= ws.vs * Math.sqrt(1.225 / Math.max(0.5, s.rho || 1.225))) {
        const aBody = aoa.est - aoa.tilt;
        // (no turbulence margin here: the tilt IS the hand-over to the rotors — their thrust is along the wing chord — so
        // holding it longer in turbulence only delays the hand-over; with the margin the α-capped wing sank and the
        // sink release then converted at 1.13 V_s: stall load 0.27, wind180. The pitch α ceiling below keeps the margin.)
        const chiMin = 1 - Math.max(0, ws.alphaLim - aBody) / ws.range;
        chiT = Math.max(chiT, Math.min(this.chi, chiMin));
      }
      this.chi = slew(this.chi, chiT, (tr.btTiltRate ?? tr.tiltRate) * dt);
    }
    const d = this.track.dir;
    // decelerate along track. The wing can only shed speed as fast as drag allows while it is still lifting (and the
    // balloon guard below may cap the pitch-up): keep the velocity setpoint within 3 m/s of the actual along-track
    // speed so the track loop's velocity integrator does not wind up against a deceleration that is not available.
    this.vAlongSp = Math.max(0, this.vAlongSp - tr.decelBack * dt);
    {
      const vAl = s.vel[0] * d[0] + s.vel[1] * d[1];
      this.vAlongSp = Math.max(this.vAlongSp, Math.max(0, vAl - 3));
    }
    const pc = this._trackLoop(dt, s, this.vAlongSp, tr.decelBack * 1.5 + 1, this.tailsitter ? { tiltMax: 80 * DEG } : {});
    const acc = pc.accSpNED;
    const fDesNed = vSub(acc, GNED);
    const aLat = -acc[0] * d[1] + acc[1] * d[0];
    const roll = clamp(Math.atan2(aLat, G0), -20 * DEG, 20 * DEG);
    let qSp, Wv;
    if (this.tailsitter) {
      if (s.windNED && k.V > 8) {
        const va = [s.vel[0] - s.windNED[0], s.vel[1] - s.windNED[1]];
        if (Math.hypot(va[0], va[1]) > 6) {
          const step = 20 * DEG * dt;
          this.yawSp = wrapPi(this.yawSp + clamp(wrapPi(Math.atan2(va[1], va[0]) - this.yawSp), -step, step));
        }
      }
      const sol = this._tsSolve(s, acc, d);
      this.tsBranch = sol.branch;
      let thT = clamp(sol.theta, 0, 90 * DEG);
      // ALPHA PROTECTION above 1.05 V_s(ρ): decelerate wing-borne (drag, α ≤ α_stall − 3°) before the pitch-up, so
      // the wing does not stall while it still carries the aircraft at speed (a 30°/s pitch-up from 1.3 V_s put
      // 85–90 % of the wing in separated flow with the rotors carrying < 15 % of the weight). Below 1.05 V_s the
      // pitch-up proceeds and the rotors take the weight (the wing then passes through stall at low q; the
      // 0.2–0.3 s it takes the 30°/s pitch-up to reach α_stall the speed falls below 1.1 V_s).
      // Altitude-aware: the capped-α wing cannot hold 1-g much below 1.2 V_s (the tailsitter thrust has no vertical
      // component until pitched up), so once the aircraft has sunk tsAlphaProtSink (1.0 m) below the hold altitude
      // the cap is released and the pitch-up (rotor-borne, stalled wing) recovers the height.
      const wa = this._wingAlpha();
      const sunk = k.alt < this.hHold - (this.c.tsAlphaProtSink ?? 1.0);
      if (this.tsAoaRelease || sunk) this.tsAoaRelease = true;
      if (wa && !this.tsAoaRelease && k.V >= 1.05 * wa.vs * Math.sqrt(1.225 / Math.max(0.5, s.rho || 1.225))) {
        const aB = aoa.est - aoa.tilt;
        const thMax = this._trackPitch(s.q) + (wa.alphaLim - dAlphaT - aB);
        this.tsAoaCeil = this.tsAoaCeil == null ? thMax : this.tsAoaCeil + Math.min(1, dt / 0.25) * (thMax - this.tsAoaCeil);
        thT = Math.min(thT, Math.max(0, this.tsAoaCeil));
      } else this.tsAoaCeil = null;
      this.tsPitch = slew(this.tsPitch, thT, tr.tailsitterBackRate * dt);
      const bank = clamp(Math.atan2(sol.Flat, Math.max(sol.Fup, 1)), -25 * DEG, 25 * DEG);
      qSp = this._tsAttitude(this.tsPitch, bank, this.yawSp, d);
      Wv = this._tsWv(s.q, 10, 1);
    } else {
      // PX4 decel→pitch integrator: pitch up to shed speed when rotors cannot provide the decel
      const aKin = this.accNED[0] * d[0] + this.accNED[1] * d[1];
      const e = tr.decelBack * 1.2 + aKin;
      // BALLOON GUARD (altitude-aware pitch ceiling). Pitching up at cruise speed raises the wing lift with q·S·C_Lα
      // per radian (≈ 10 N/° at 17 m/s): once the wing alone lifts more than the altitude loop wants, the rotors are
      // already at idle and the aircraft zooms (kinetic → potential energy, ½(17² − 12²)/g ≈ 7 m). The vertical force
      // the rotors cannot take away is measured directly:
      //     excess = F_ext,up (wing lift + drag, slow INDI estimate) + F_rotor,up(idle) − m (g − a_z,sp)
      // and the pitch CEILING is driven down at the rate that removes it within τ_b (model gain ∂L/∂θ ≈ q S C_Lα,
      // only used as a rate scale); with margin it relaxes back up at 8°/s, so the PX4 decel pitch-up is only limited
      // while the wing would otherwise lift the aircraft above the hold altitude. Deceleration then comes from drag
      // until the wing has slowed toward V_s and the rotors carry the weight again. The ceiling may go 6° nose-down
      // (unloads the wing in a gust/zoom). The decel integrator is held at the ceiling (anti-windup).
      const Fe = qRotate(s.q, this.FextB || [0, 0, 0]);
      let FupIdle = 0;
      for (let i = 0; i < this.nR; i++) {
        const ax = qRotate(s.q, this.est.axis[i]);
        const avail = this.model.rotors[i].fwMode === 'off' ? this.liftScale : this.model.rotors[i].role === 'cruise' ? this.cruiseScale : 1;
        FupIdle += Math.max(0, -ax[2]) * this.Tidle * avail;
      }
      const mm = this.model.mass;
      const excess = -Fe[2] + FupIdle - mm * (G0 - acc[2]);
      const Vq = Math.max(k.V, 6);
      const dLdth = Math.max(5, 0.5 * s.rho * Vq * Vq * (this.model.ref?.S || 0.6) * 4.5); // N/rad
      const tauB = this.c.balloonTau ?? 0.4;
      if (excess > 0) this.backPitchCeil -= (excess / dLdth / tauB) * dt;
      else this.backPitchCeil += 8 * DEG * dt;
      this.backPitchCeil = clamp(this.backPitchCeil, -6 * DEG, tr.pitchBackMax);
      this.decelI = clamp(this.decelI + tr.decelI * e * dt, 0, Math.min(tr.pitchBackMax, Math.max(0, this.backPitchCeil) + 2 * DEG));
      // ALPHA PROTECTION (all wing-borne types): while V ≥ V_s(ρ) the decel pitch-up must not take the wing past
      // α_stall − 3°. Wing incidence to the free stream = α_body (air data) + incidence + wing tilt (tilt-wing);
      // the pitch ceiling is the current pitch plus the remaining AoA margin, low-passed (τ 0.25 s) against
      // turbulence. Without it a 14–17° decel pitch in a 6.5 m/s head wind stalled the tilt-wing at 13.5 m/s
      // (1.1 V_s): roll-off to 14°, 45° of yaw excursion, flaperons saturated, 3 m sink.
      const wa = this._wingAlpha();
      let aoaCeil = tr.pitchBackMax;
      if (wa && !this.backWingRelease && k.V >= wa.vs * Math.sqrt(1.225 / Math.max(0.5, s.rho || 1.225))) {
        const aW = aoa.est;
        // AoA estimate: nav AoA plus the gust content of the lift-based synthetic AoA (_aoaEst). The nav air velocity
        // uses a horizontal, 5 s-lagged wind estimate and misses vertical gusts (Osprey wind180: 4–6° low at 14 m/s
        // while the true AoA reached the stall); the INDI aerodynamic force F_ext sees the actual wing load. (Tilt-wing:
        // the polar argument is α_body + tilt; valid at the small tilts of the wing-borne phase this acts in.)
        aoaCeil = k.euler[1] + (wa.alphaLim - dAlphaT - aW);
      }
      this.aoaCeil = this.aoaCeil == null ? aoaCeil : this.aoaCeil + Math.min(1, dt / 0.25) * (aoaCeil - this.aoaCeil);
      this.aoaCeil = clamp(this.aoaCeil, -6 * DEG, tr.pitchBackMax);
      if (this.decelI > this.aoaCeil + 2 * DEG) this.decelI = Math.max(0, this.aoaCeil + 2 * DEG);
      const pitchSp = Math.min(this.decelI, this.backPitchCeil, this.aoaCeil);
      this.backExcess = excess;
      qSp = qFromEuler(roll, pitchSp, this.yawSp);
      Wv = [6, 0, 10, 100, 100, 5];
    }
    const fDesBody = qRotateInv(s.q, fDesNed);
    // tailsitter: hand over to the hover loop once slow over the ground and within its lean envelope (in a
    // headwind the equilibrium is leaned into the wind, so a fixed nose-up threshold would never be met)
    const tsSettlePitch = 90 * DEG - ((this.c.tiltMaxWindDeg ?? this.c.tiltMaxDeg) - 5) * DEG;
    // In a tailwind the vehicle reaches zero AIRSPEED while still drifting at the wind speed, and slowing over the
    // ground means flying backwards through the air (leaning back past 90°): the hover loop does that, so a
    // rotor-borne tailsitter (airspeed < vHover) hands over as well.
    const tsSlow = k.gs < tr.vHover || (k.V < tr.vHover && this.tMode > 2);
    const settled = this.tailsitter ? this._trackPitch(s.q) >= tsSettlePitch && tsSlow : (this.chi <= 0.02 && k.gs < tr.vHover);
    if (settled || this.tMode > tr.backTimeout) {
      const v = s.vel;
      const a = this.c.accMaxH;
      this.posSp = [s.pos[0] + v[0] * Math.abs(v[0]) / (2 * a), s.pos[1] + v[1] * Math.abs(v[1]) / (2 * a), -this.hHold];
      this.events.push({ t: k.t, type: 'hover-mode', gs: k.gs });
      this.weathervane = true; // after a back transition: turn into the wind for the hover and landing
      this._setMode('hover', k.t);
      this.pos.reset?.();
      this.itemDone = true;
    }
    return { qSp, yawRateFF: 0, att: 'mc', fDesBody, accSp: acc, velSp: pc.velSpNED, Wv, allocTilts: true };
  }

  /** Body AoA whose wing-polar C_L equals the measured aerodynamic normal-force coefficient (null if out of range). */
  _alphaFromLift(s, V) {
    if (this._polarAll === undefined) this._polarAll = makeWingPolar(this.model);
    const pol = this._polarAll;
    const q = 0.5 * (s.rho || 1.225) * V * V;
    if (!pol || q < 30) return null;
    const CL = -this.FextB[2] / (q * pol.S);
    // bisection on the attached branch between −4° and the polar's C_L maximum (monotonic there). The upper end is
    // the α of C_L,max (scanned once): the post-stall branch falls off, so bracketing beyond it made any C_L above
    // C_L(α_lim + 6°) — e.g. 0.6 in +40 °C cruise — read as 16.5° and drove the pitch ceiling 6° nose-down.
    let lo = -4 * DEG;
    if (this._polarAlphaMax === undefined) {
      let aMax = lo, cMax = -Infinity;
      for (let a = lo; a <= this._wingAlpha().alphaLimClean + 6 * DEG; a += 0.25 * DEG) {
        const cl = pol.coeffs(a).CL;
        if (cl > cMax) { cMax = cl; aMax = a; }
      }
      this._polarAlphaMax = aMax;
    }
    let hi = this._polarAlphaMax;
    if (CL <= pol.coeffs(lo).CL) return lo;
    if (CL >= pol.coeffs(hi).CL) return hi;
    for (let i = 0; i < 18; i++) { const mid = 0.5 * (lo + hi); if (pol.coeffs(mid).CL < CL) lo = mid; else hi = mid; }
    return 0.5 * (lo + hi);
  }

  /**
   * Wing AoA for the α protections, in the polar argument α_body + wing tilt. COMPLEMENTARY estimate
   *     α̂ = α_CL + LP_τ(α_nav − α_CL),    τ = c.aoaSynthTau (3 s)
   * α_nav (nav air velocity) is right on average but blind to vertical gusts (horizontal, 5 s-lagged wind estimate:
   * a 1.1 m/s updraft at 13.8 m/s left it 4–5° low while the wing stalled, tilt-quad wind180). α_CL (wing-polar
   * inverse of the measured aerodynamic normal force −F_ext,z/(qS), accelerometer − RPM-derived rotor forces, 3 Hz)
   * sees the gust, but its ABSOLUTE value is offset by the airframe-vs-clean-wing-polar difference (tail load,
   * fuselage, blown strips: 2–4° low in cruise), so used on its own (max(α_nav, α_CL)) it almost never bound. The
   * low-passed difference removes that offset; for a common slow ramp both paths cancel (same τ), so α̂ follows α_nav
   * at low frequency and α_CL above ≈ 1/τ. Returns { nav, est } with est = max(nav, α̂) (conservative). The offset
   * filter runs in FW and in the back transition (converged when the protection engages); est = nav when q < 30 Pa
   * or c.aoaSynth === false. Uses only the controller's own (nominal) model and measured signals.
   * AoA VANE (optional sensor, sensors.aoaVane, off by default): when the packet carries a measured body AoA it is the
   * estimate (est = α_vane + tilt) and also feeds the turbulence estimate.
   */
  _aoaEst(dt, s, k) {
    const wa = this._wingAlpha();
    const tilt = wa && wa.tiltServo >= 0 ? s.servo[wa.tiltServo] : 0;
    const nav = Math.atan2(s.airVelBody[2], Math.max(1, s.airVelBody[0])) + tilt;
    const vane = s.aoaVane != null && Number.isFinite(s.aoaVane) ? s.aoaVane + tilt : null;
    const aCL = wa && this.c.aoaSynth !== false && this.FextB ? this._alphaFromLift(s, k.V) : null;
    // vertical-gust signal: measured wing AoA (vane, or lift-based) minus the nav AoA, which already contains the
    // aircraft's own heave/pitch response; their difference is the vertical wind w_g/V the nav filter does not see
    const am = vane ?? aCL;
    this._turbUpdate(dt, k, am == null ? null : am - nav);
    if (vane != null) return (this.aoaLast = { nav, est: vane, tilt, aCL, vane });
    if (aCL == null) { this.aoaOff = null; return (this.aoaLast = { nav, est: nav, tilt, aCL: null }); }
    const d = nav - aCL;
    if (this.aoaOff == null) this.aoaOff = d;
    else this.aoaOff += Math.min(1, dt / (this.c.aoaSynthTau ?? 3)) * (d - this.aoaOff);
    return (this.aoaLast = { nav, est: Math.max(nav, aCL + this.aoaOff), tilt, aCL });
  }

  /**
   * VERTICAL-GUST INTENSITY estimate σ_ŵ (m/s) from measured signals only. In wing-borne FW flight (≥ 3 s after FW entry,
   * q ≥ 30 Pa) the vertical wind is reconstructed as w_g/V = α_meas − α_nav (flight-test practice: w = V(α − θ + γ)):
   * α_meas = AoA from the wing's lift response (α_CL: accelerometer − RPM-derived rotor forces through the nominal wing
   * polar) or the AoA vane when fitted; α_nav from the nav air velocity, which already contains the aircraft's heave and
   * pitch response but not the vertical wind. (The lift-based α alone under-reads the gust ≈ 2×: in FW the airframe heaves
   * with the gust — heave time constant m/(½ρVSC_Lα) ≈ 0.2–0.3 s — while in the back transition the INDI/rotor height
   * loop resists the heave and the wing sees the full w_g/V.) The signal is high-passed (first order, τ tr.turbHpTau =
   * 4 s: keeps the Dryden w-gust band, time scale L_w/V ≈ 2 s at 30 m, removes the absolute polar offset and trim drift),
   * and σ_ŵ² = LP_τv(V² x_hp²) (τv = tr.turbVarTau = 10 s). It is held outside FW (the decel pitch-up of the back
   * transition must not read as turbulence) and scaled to the current speed by _turbMargin.
   */
  _turbUpdate(dt, k, alpha) {
    const tb = this.turb, tr = this.tr;
    const fw = this.mode === 'fw';
    if (!fw || alpha == null || !Number.isFinite(alpha) || !(k.V > 5)) { tb.wasFw = false; return; }
    if (!tb.wasFw) { tb.lp = alpha; tb.wasFw = true; return; } // re-seed the high-pass at FW entry (keep the variance)
    tb.lp += Math.min(1, dt / (tr.turbHpTau ?? 4)) * (alpha - tb.lp);
    if (this.tMode < 3) return;
    const hp = (alpha - tb.lp) * k.V;
    tb.var += Math.min(1, dt / (tr.turbVarTau ?? 10)) * (hp * hp - tb.var);
    tb.n++;
  }

  /**
   * Turbulence AoA margin (rad) for the back-transition α protections at airspeed V: min(K σ_ŵ / V, max).
   * Applied only where rotor lift can grow WITHOUT raising the wing's AoA — lift rotors ('standard') or rotors that tilt
   * independently of the wing ('tiltrotor'): a lower α ceiling there unloads the wing and the INDI z-channel puts the
   * shed lift on the rotors, i.e. the hand-over happens at a higher speed. A tailsitter's or tilt-wing's rotors carry
   * weight only once the body pitch-up / wing tilt-up — which itself raises the wing's AoA — has happened, so a lower
   * pitch ceiling only sheds lift with no substitute: the aircraft sinks, the sink release (tsAlphaProtSink /
   * backSinkRelease) then pitches up / converts at 1.15–1.25 V_s and stalls the wing at speed (A/B over wind0/90/180 ×
   * 4 seeds: tailsitter 4/12 pass without the margin, 0/12 with it; tilt-wing 7/12 vs 8/12, mixed). Returns 0 otherwise.
   */
  _turbMargin(V) {
    const tr = this.tr;
    if (this.type !== 'standard' && this.type !== 'tiltrotor') return 0;
    if (!(tr.turbAlphaK > 0) || !(this.turb.n > 0)) return 0;
    const sw = Math.sqrt(Math.max(0, this.turb.var));
    return Math.min(tr.turbAlphaK * sw / Math.max(V, 5), (tr.turbAlphaMaxDeg ?? 5) * DEG);
  }

  /** Largest hover-to-cruise travel of the transition tilt servos (rad; cached). */
  _tiltRange() {
    if (this._tiltRangeC === undefined) {
      let r = 0;
      for (const j of this.tiltServos) {
        const sv = this.model.servos[j];
        if (this._isTransitionTilt(j)) r = Math.max(r, Math.abs((sv.cruiseAngle ?? 0) - (sv.hoverAngle ?? 0)));
      }
      this._tiltRangeC = r > 0 ? r : Math.PI / 2;
    }
    return this._tiltRangeC;
  }

  /**
   * PARTIAL-CONVERSION CRUISE (opt-in, OFF by default: c.cruiseTiltDeg undefined/0 = airplane mode). Tilt-rotor and
   * tilt-wing types may hold their transition tilts cruiseTiltDeg back from the cruise position toward hover in FW mode,
   * so the rotors carry part of the weight: χ_cruise = 1 − cruiseTiltDeg / (hover-to-cruise travel). Nothing else changes —
   * TECS keeps controlling speed with the body-x thrust demand and height with pitch, and the allocator leaves the
   * rotors' vertical force free (FW Wv has no F_z weight), so the wing/rotor lift split settles where the level trim at
   * that tilt puts it. Big fixed-pitch hover props run far off-design in airplane-mode axial flow (Osprey 26×12 at
   * J ≈ 0.57, η ≈ 0.46); tilted ≈ 60° back they turn slower at a better blade loading (trim: 209 vs 292 W at 17 m/s; see
   * performance.js CONVERSION-CRUISE AUDIT). Needs flight software beyond stock PX4/ArduPilot FW mode (SKY3-005), so the
   * presets leave it off and the trade study does not score it.
   */
  _cruiseChi() {
    const d = this.c.cruiseTiltDeg;
    if (!(d > 0) || (this.type !== 'tiltrotor' && this.type !== 'tiltwing')) return 1;
    return clamp(1 - (d * DEG) / this._tiltRange(), 0, 1);
  }

  /** True when an allocated transition tilt servo sits within 2° of the hover-side edge of its allocation band. */
  _tiltPinnedAft(s) {
    const band = (this.c.tiltAuthDeg ?? 35) * DEG;
    for (const j of this.tiltServos) {
      const sv = this.model.servos[j];
      if (!sv.allocate || !this._isTransitionTilt(j)) continue;
      const dir = Math.sign((sv.cruiseAngle ?? 0) - (sv.hoverAngle ?? 0));
      const dev = (s.servo[j] - this._tiltScheduled(j)) * dir;
      const hoverEdge = Math.max(-band, (dir > 0 ? sv.min : sv.max) * dir - this._tiltScheduled(j) * dir);
      if (dev <= hoverEdge + 2 * DEG) return true;
    }
    return false;
  }

  /**
   * Wing stall reference: α_lim = min over the strips of the lift-carrying surfaces ('wing', and 'rearwing' of a tandem)
   * of (α_stall,strip − incidence) − 3°, in terms of the body AoA plus the wing tilt servo angle (the physics adds the raw
   * tilt servo angle to the wing incidence). range = hover-to-cruise tilt travel (tilt-wing), vs = 1-g V_s (SL).
   * α_stall,strip is the PLANT's flap-dependent stall angle (aero.js flapStallAlpha, F15: α0⁺ − k_s τ δ_K) at the measured
   * flap / flaperon / aileron positions of this tick (D-G17): a TE-down flap stalls its strips earlier (plain flap E 0.25
   * at 20°: ≈ 2.7°), and a reference built on the clean α_stall let the tilt-wing's α protections hold the flapped strips
   * past their stall in the back transition (calm: stalled-load 0.47, 4.96 m balloon). alphaLimClean = the flap-free value.
   * The surface list is cached; the flap part is re-evaluated once per control tick.
   */
  _wingAlpha() {
    if (this._wa === undefined) {
      let alphaLim = Infinity, range = 0, tiltServo = -1;
      const surf = [];
      for (const sf of this.model.surfaces) {
        if ((sf.group !== 'wing' && sf.group !== 'rearwing') || !sf.airfoil?.alphaStall) continue;
        alphaLim = Math.min(alphaLim, sf.airfoil.alphaStall - (sf.incidence || 0) - 3 * DEG);
        if (sf.flaps && sf.flaps.length) surf.push(sf);
        if (sf.tiltServo >= 0) {
          if (tiltServo < 0) tiltServo = sf.tiltServo;
          const sv = this.model.servos[sf.tiltServo];
          range = Math.max(range, Math.abs((sv.hoverAngle ?? 0) - (sv.cruiseAngle ?? 0)));
        }
      }
      const vs = this.model.derived?.vStall;
      this._waSurf = surf;
      this._wa = Number.isFinite(alphaLim) && vs > 0 ? { alphaLim, alphaLimClean: alphaLim, range, vs, tiltServo } : null;
    }
    const wa = this._wa;
    if (wa && this._waSurf.length && this._waAt !== this._waTick) {
      this._waAt = this._waTick;
      wa.alphaLim = wa.alphaLimClean;
      const sp = this._waServo;
      if (sp) {
        for (const sf of this._waSurf) {
          // per strip, exactly as the plant (aero.js surfaceForces): δ_eff = Σ τ·gain·δ over the flaps covering it; τ of the
          // strip = the flap's τ, or for genuinely mixed τ the |δ|-weighted mean snapped to the plant's 1e-6 grid
          const n = sf.strips ? sf.strips.length : 0;
          if (!this._waBuf || this._waBuf.n < n) {
            const m = Math.max(n, 64);
            this._waBuf = { n: m, dE: new Float64Array(m), tW: new Float64Array(m), w: new Float64Array(m), t1: new Float64Array(m), mixed: new Uint8Array(m) };
          }
          const { dE, tW, w, t1, mixed } = this._waBuf;
          for (let i = 0; i < n; i++) { dE[i] = 0; tW[i] = 0; w[i] = 0; mixed[i] = 0; }
          for (const fl of sf.flaps) {
            const d = (fl.gain === undefined ? 1 : fl.gain) * (sp[fl.servo] || 0);
            if (!d) continue;
            const ad = Math.abs(d);
            for (const i of fl.strips) {
              if (i < 0 || i >= n) continue;
              if (w[i] === 0) t1[i] = fl.tau; else if (fl.tau !== t1[i]) mixed[i] = 1;
              dE[i] += fl.tau * d; tW[i] += fl.tau * ad; w[i] += ad;
            }
          }
          for (let i = 0; i < n; i++) {
            if (!(dE[i] > 0)) continue;   // TE-up / no flap: the positive stall is not earlier
            const tauS = mixed[i] ? Math.round((tW[i] / w[i]) * 1e6) * 1e-6 : t1[i];
            const a = flapStallAlpha(sf, dE[i], tauS) - (sf.incidence || 0) - 3 * DEG;
            if (a < wa.alphaLim) wa.alphaLim = a;
          }
        }
      }
    }
    return wa;
  }

  // -------------------------------------------------------------------------------------------- allocation
  _allocate(dt, s, out, f) {
    const model = this.model, nR = this.nR, nS = this.nS;
    const m = model.mass;
    const rotorOmegaCmd = new Float64Array(nR);
    const servoCmd = new Float64Array(nS);
    // scheduled servo positions
    for (const j of this.tiltServos) servoCmd[j] = this._tiltScheduled(j);
    for (const j of this.surfServos) servoCmd[j] = 0;
    // FW → back-transition hand-over (see the surface preference in the INDI branch): time since the wing-borne
    // allocation ended. Only a planned or aborted back transition starts it; a quad-chute to multicopter mode does not.
    const isFw = out.att === 'fw' && !out.absolute && !out.off;
    if (isFw) this.fwHandT = Infinity;
    else if (this._allocWasFw) this.fwHandT = this.mode === 'back' ? 0 : Infinity;
    else if (this.fwHandT < Infinity) this.fwHandT += dt;
    this._allocWasFw = isFw;
    if (!isFw) { this.fwPolStatus = null; this.fwDiffD = null; this.fwEprev = [0, 0, 0]; }
    if (out.off) return { rotorOmegaCmd, servoCmd, sat: [], satFrac: 0 };

    const est = this.est;
    const Tmax = this.Tmax;
    // reaction-torque ratio of the rotor columns: the secant Q/T for the absolute (ground) allocation of a total
    // thrust, the operating-point derivative ∂Q/∂T for the INDI increments
    const kQ = new Array(nR);
    for (let i = 0; i < nR; i++) kQ[i] = out.absolute ? (est.T[i] > 0.5 ? est.Q[i] / est.T[i] : this._kQ0(i)) : est.kQd[i];
    const W = m * G0;
    const sr = [1 / W, 1 / W, 1 / W, 1 / (W * this.Lref), 1 / (W * this.Lref), 1 / (W * this.Lref)];

    // allocatable servo columns
    const servoCols = [];
    for (const j of this.surfServos) if (model.servos[j].allocate !== false) servoCols.push(j);
    if (out.allocTilts) for (const j of this.tiltServos) if (model.servos[j].allocate) servoCols.push(j);

    const servoState = out.absolute ? Float64Array.from(servoCmd) : f.SF;
    const { B } = computeEffectiveness(model, this.phys, this.plan, s, { rho: s.rho, windNED: s.windNED }, servoState, f.Tmeas, kQ, est.states, servoCols);
    const mCols = nR + servoCols.length;
    const sc = new Array(mCols);
    for (let i = 0; i < nR; i++) sc[i] = this.TmaxNom[i];
    servoCols.forEach((j, n) => { const sv = model.servos[j]; sc[nR + n] = Math.max(1e-3, sv.max - sv.min); });
    const Bn = B.map((row, r) => row.map((x, cIdx) => x * sr[r] * sc[cIdx]));

    let v, umin = new Array(mCols), umax = new Array(mCols), ud = new Array(mCols).fill(0), Wv, Wu = new Array(mCols).fill(1);
    if (out.absolute) {
      // absolute allocation of a collective thrust with zero moments (ground phases)
      const coll = out.collective;
      v = this.tailsitter ? [coll, 0, 0, 0, 0, 0] : [0, 0, -coll, 0, 0, 0];
      Wv = [10, 1, 10, 100, 100, 10];
      for (let i = 0; i < nR; i++) { umin[i] = 0; umax[i] = Tmax[i]; ud[i] = coll / nR; }
      servoCols.forEach((j, n) => { const sv = model.servos[j]; const sched = servoCmd[j]; umin[nR + n] = sv.min; umax[nR + n] = sv.max; ud[nR + n] = sched; });
    } else {
      // INDI increments
      const att = out.att === 'fw' ? this.attFw : this.attMc;
      const omegaSp = att.rateSetpoint(s.q, out.qSp, out.yawRateFF || 0);
      const alphaDes = att.angularAccelSetpoint(s.omega, omegaSp);
      // ΔM_G1 = I(α_des − ω̇_f) + M_acc,f + M_asm,f : remove the transient rotor-acceleration and moving-assembly
      // reaction torques from the measured angular acceleration so only the quasi-steady effectiveness is inverted.
      const dM = vAdd(vAdd(m3MulV(model.inertia, vSub(alphaDes, f.wdF)), f.Macc || [0, 0, 0]), f.Masm || [0, 0, 0]);
      // ΔF = m f_des − F_ext,f − F_act(u_f)   (≡ m(f_des − f_f) when both filters are the same)
      let dF = [0, 0, 0];
      if (out.fDesBody) dF = vSub(vSub(vScale(out.fDesBody, m), f.Fext), f.Fact);
      if (out.FxAbs != null) {
        let FxAct = 0;
        for (let i = 0; i < nR; i++) FxAct += B[0][i] * f.TF[i];
        dF[0] = out.FxAbs - FxAct;
      }
      v = [dF[0], dF[1], dF[2], dM[0], dM[1], dM[2]];
      Wv = out.Wv;
      for (let i = 0; i < nR; i++) { umin[i] = -f.TF[i]; umax[i] = Math.max(Tmax[i] - f.TF[i], umin[i]); ud[i] = 0; }
      const tiltBand = (this.c.tiltAuthDeg ?? 35) * DEG;
      // FW → back hand-over: for FW_HANDOVER_S after the wing-borne allocation ended, the control surfaces' pull back to
      // neutral (their preferred increment) is faded in from zero. The multicopter-mode allocation shares the moments
      // between rotors and surfaces; with the full pull at once it would hand the surfaces' trim moment (e.g. the rudder of
      // a turn) to differential thrust within a few ticks — a step of the rotor split at the start of the back transition.
      const hand = this.fwHandT < FW_HANDOVER_S ? this.fwHandT / FW_HANDOVER_S : 1;
      servoCols.forEach((j, n) => {
        const sv = model.servos[j];
        const cur = f.SF[j];
        const horizon = (sv.rate ?? 5) * 0.15;
        let lo = sv.min, hi = sv.max;
        // transition tilts are scheduled actuators: their control use (collective-tilt pitch, differential-tilt
        // yaw) is confined to a band around the schedule, so the allocator cannot drive them against it
        if (sv.kind === 'tilt' && this._isTransitionTilt(j)) { lo = Math.max(lo, servoCmd[j] - tiltBand); hi = Math.min(hi, servoCmd[j] + tiltBand); }
        umin[nR + n] = Math.max(lo - cur, -horizon);
        umax[nR + n] = Math.min(hi - cur, horizon);
        if (umin[nR + n] > umax[nR + n]) {
          // outside the band (schedule moved faster than the servo): head back toward it at the rate limit
          const back = cur > hi ? Math.max(hi - cur, -horizon) : Math.min(lo - cur, horizon);
          umin[nR + n] = umax[nR + n] = back;
        }
        const pref = sv.kind === 'tilt' ? servoCmd[j] : 0;
        ud[nR + n] = clamp((sv.kind === 'tilt' ? 1 : hand) * (pref - cur), umin[nR + n], umax[nR + n]);
        Wu[nR + n] = sv.kind === 'tilt' ? 2 : 0.5;
      });
    }
    // normalise
    const vn = v.map((x, r) => x * sr[r]);
    const un = (a) => a.map((x, cIdx) => x / sc[cIdx]);
    // wing-borne flight: the prioritised FW policy (surfaces + symmetric collective first, differential thrust second;
    // control.fwDiffThrust, see _allocateFw); 'on' keeps the single weighted allocation over every column (legacy)
    const res = isFw && this.fwPol.mode !== 'on'
      ? this._allocateFw(dt, s, B, Bn, vn, Wv, Wu, un(ud), un(umin), un(umax), sc, sr, servoCols, f)
      : wlsAlloc({ B: Bn, v: vn, Wv, Wu, ud: un(ud), umin: un(umin), umax: un(umax), gamma: 1e4, maxIter: 60 });
    const u = res.u.map((x, cIdx) => x * sc[cIdx]);

    const sat = [];
    for (let i = 0; i < nR; i++) {
      const T = out.absolute ? u[i] : f.TF[i] + u[i];
      const r = model.rotors[i];
      const OmMax = 1.0 * (s.Vbatt || 22) / kvToKt(r.motor.Kv);
      // An AVAILABLE rotor is never commanded to a stop in flight: a thrust request ≤ 0 maps to an idle thrust,
      // i.e. just above the zero-thrust speed at the current inflow. Otherwise, in axial inflow, a request
      // hovering around 0 N flips the command between 0 (brake → windmill → negative thrust) and the
      // zero-thrust speed (several hundred rad/s): an RPM bang-bang limit cycle. Retired rotors (availability
      // scale 0: folded lift rotors in FW, pusher in hover) and the ground phases still stop.
      const avail = r.fwMode === 'off' ? this.liftScale : r.role === 'cruise' ? this.cruiseScale : 1;
      const idle = !out.absolute && avail > 0.02 ? this.Tidle * avail : 0;
      const Tc = Math.max(T, idle);
      rotorOmegaCmd[i] = Tc <= 0.01 ? 0 : omegaForThrust(r, Tc, est.vHub[i], est.axis[i], s.rho, OmMax);
      if (Tmax[i] > 0 && T >= Tmax[i] * 0.995) sat.push(`rotor${i}`);
    }
    servoCols.forEach((j, n) => {
      const sv = model.servos[j];
      const val = out.absolute ? u[nR + n] : f.SF[j] + u[nR + n];
      servoCmd[j] = clamp(val, sv.min, sv.max);
      if (servoCmd[j] <= sv.min + 1e-3 || servoCmd[j] >= sv.max - 1e-3) sat.push(sv.name);
    });
    return { rotorOmegaCmd, servoCmd, sat, satFrac: sat.length / mCols, residual: res.residual };
  }

  /**
   * FIXED-WING CONTROL POLICY — "surfaces first, differential thrust only where it is the better or only effector"
   * (control.fwDiffThrust 'auto', the default; the PX4 VT_FW_DIFTHR_EN analogue). Normalised INDI increment problem of
   * _allocate (same B, v, weights and boxes), solved in two prioritised stages:
   *   STAGE 1  control surfaces + the SYMMETRIC collective of every running rotor group (a mirror pair moves both rotors
   *            by the same thrust increment; a centre-line rotor is its own group). The collective carries the TECS thrust
   *            FxAbs (Fx row); the surfaces carry the moments. While lift rotors are still ramping out after the FW entry
   *            (the transition's Q-assist hand-over, liftRampDown) every available rotor stays an individual stage-1
   *            column (the transition allocation continues, the ramping boxes shrinking with the availability);
   *            retired / stopped rotors hold the increment their box forces and are stage-2 effectors. An existing
   *            differential of a running pair (from the transition, a gust, stage 2) is released toward symmetric thrust
   *            with τ = FW_DIFF_RELEASE_S (anchored to the commanded differential, see below); stage 1 takes over the
   *            moment it was making.
   *   STAGE 2  only the moment stage 1 leaves unmet goes to the differential thrust of the running pairs (T_R = T̄ + d,
   *            T_L = T̄ − d) and the individual columns of the non-running rotors, on the axes where it is engaged:
   *              structural  the surfaces' attainable moment on the axis at the current dynamic pressure (the
   *                          model's own surface wrench: odd part over the full deflection, the other two moment axes
   *                          held — effectiveness.surfaceAuthority) is below the requirement
   *                          R = I_aa·α_floor (α_floor = the common airplane-mode attitude-loop floor, a 5° attitude error at
   *                          the reference fwRateBW·fwAttBW; 10°/s yaw-rate error at fwRateBW_z — the authority screen's
   *                          floorFw): weight 1 at A ≤ FW_AUTH_LO·R, 0 at A ≥ FW_AUTH_HI·R (1.0 / 1.5, the screen's
   *                          'insufficient' / 'limited' bands), linear between. Such an axis is also de-weighted by the same
   *                          factor in stage 1, so the surfaces are not driven against an axis they cannot serve (a flying
   *                          wing's elevons have only adverse-yaw effectiveness). Rudderless yaw (tailsitter, tilt-wing)
   *                          follows from this test, not from the preset id. The weight is scaled by how far the stage-2
   *                          effectors exceed the surfaces on the axis, (A2 − A)/R in [0, 1] (no hand-off to nobody).
   *              residual    stage 1 leaves more than FW_RES_LO·R unmet (surfaces saturated or rate-limited within the
   *                          0.15 s horizon: motor failure, low q, large gusts): weight rises linearly to 1 at FW_RES_HI·R
   *                          (5 % → 15 %; below 5 % is the WLS regularisation residual), held with a FW_ENGAGE_MEMORY_S decay.
   *            Stage 2 is ONE solve in which the stage-1 surface solution may move as anchored correction columns, and
   *            the rows of the non-engaged axes and the forces are held at their stage-1 values with their stage-1 weights:
   *            the moments stage 2 makes on other axes (reaction-torque roll of a yaw differential) are absorbed by the
   *            surfaces or traded at full weight, and the weighted residual never exceeds that of stage 1 alone.
   * Per axis (fwPol.axes): 'auto' as above, 'off' never stage 2, 'always' stage 2 fully weighted (still second priority).
   * Returns the wlsAlloc-like { u (normalised increments, rotor columns then servo columns), residual, residualVec }.
   */
  /** Attainable pure surface moment per axis (N·m) for the FW policy's structural test, cached FW_AUTH_REFRESH_S. */
  _fwSurfAuth(s, f, servoCols, surfIdx) {
    const c = this._fwAuthC;
    if (c && s.t >= c.t && s.t - c.t < FW_AUTH_REFRESH_S && c.n === surfIdx.length) return c.A;
    const js = surfIdx.map((n) => servoCols[n]), I = this.model.inertia;
    const req = [0, 1, 2].map((a) => I[a][a] * FW_FLOOR[a]);
    const A = js.length ? surfaceAuthority(this.model, this.phys, this.plan, s, { rho: s.rho, windNED: s.windNED }, f.SF, this.est.states, js, req, FW_AUTH_LO).pure : [0, 0, 0];
    this._fwAuthC = { t: s.t, n: surfIdx.length, A };
    return A;
  }

  _allocateFw(dt, s, B, Bn, vn, Wv, Wu, ud, umin, umax, sc, sr, servoCols, f) {
    const nR = this.nR, model = this.model, pol = this.fwPol, mS = servoCols.length;
    const avail = (i) => { const r = model.rotors[i]; return r.fwMode === 'off' ? this.liftScale : r.role === 'cruise' ? this.cruiseScale : 1; };
    const d0 = new Float64Array(nR);   // stage-1 fixed rotor increments (normalised)
    const coll = [], diff = [], indiv = [], ramp = [];
    if (!this.fwDiffD) this.fwDiffD = new Map();
    const keep = Math.max(0, 1 - dt / FW_DIFF_RELEASE_S);
    // FW-ENTRY HAND-OVER: while lift rotors are still ramping out (Q-assist, availability > FW_RAMP_MIN; liftRampDown
    // 1–1.5 s after the FW entry) the transition's all-effector allocation continues — every available rotor is an
    // individual stage-1 column beside the surfaces, the ramping rotors' boxes shrinking with their availability. A
    // collective-only running pair beside individually ramping rotors cannot form the pure combinations (a tailsitter's
    // diagonal reaction-torque roll), and the roll-priority WLS then bought marginal roll with large yaw (tailsitter FW
    // entry in a 6.5 m/s crosswind: yaw rate 8 → 80°/s, roll-error abort 0.5 s after the entry). Once the ramp ends,
    // the running pairs' remaining differential is released to the surfaces with τ = FW_DIFF_RELEASE_S.
    const rampOn = model.rotors.some((r, i) => r.fwMode === 'off' && avail(i) > FW_RAMP_MIN);
    const rampPairs = [];
    for (const g of this.mirror) {
      const run = g.idx.every((i) => avail(i) >= 0.999 && model.rotors[i].fwMode !== 'off');
      if (!run || rampOn) {
        if (run && g.idx.length === 2) rampPairs.push(g); else this.fwDiffD.delete(g);
        for (const i of g.idx) {
          // retired / stopped rotors hold their forced increment and are stage-2 effectors only
          if (run || (model.rotors[i].fwMode === 'off' && avail(i) > FW_RAMP_MIN)) ramp.push(i);
          else { d0[i] = clamp(0, umin[i], umax[i]); indiv.push(i); }
        }
        continue;
      }
      coll.push(g);
      if (g.idx.length === 2) {
        // Release of the pair's differential: the stage-1 target differential D = ref·(1 − dt/τ). While stage 2 is not
        // engaged on an axis the differential acts on, ref is the differential COMMANDED last tick (an absolute anchor):
        // a measured reference (filtered RPM-derived thrust) would integrate the small static command→thrust mismatch of
        // the two rotors (different inflow in a turn) every tick against the slow release — a standing differential of
        // mismatch/(dt/τ). The measured differential is the reference (INDI-consistent increments; the moment loop through
        // that axis closes the mismatch) where stage 2 is engaged, and where the pair does not follow the command — the
        // commanded − measured differential above FW_TRACK_LO..HI of the pair's mean thrust (a failed or stalled motor;
        // gust-induced thrust asymmetry stays well below): the anchor would otherwise credit the dead rotor's
        // commanded recovery as a restoring moment and blind stage 1 to the failure.
        const [i, j] = g.idx, dTF = f.TF[i] - f.TF[j];
        let colMax = 0, eD = 0;
        for (let a = 0; a < 3; a++) colMax = Math.max(colMax, Math.abs(Bn[3 + a][i] - Bn[3 + a][j]));
        for (let a = 0; a < 3; a++) if (Math.abs(Bn[3 + a][i] - Bn[3 + a][j]) > 0.25 * colMax) eD = Math.max(eD, this.fwEprev[a]);
        const Dprev = this.fwDiffD.has(g) ? this.fwDiffD.get(g) : dTF;
        const pend = Math.abs(Dprev - dTF) / Math.max(0.5, 0.5 * (f.TF[i] + f.TF[j]));
        eD = Math.max(eD, clamp((pend - FW_TRACK_LO) / (FW_TRACK_HI - FW_TRACK_LO), 0, 1));
        const D = (eD * dTF + (1 - eD) * Dprev) * keep;
        d0[i] = 0.5 * (D - dTF) / sc[i]; d0[j] = -0.5 * (D - dTF) / sc[j];
        diff.push(g);
      }
    }
    const surfIdx = [], tiltIdx = [];
    servoCols.forEach((j, n) => (model.servos[j].kind === 'tilt' ? tiltIdx : surfIdx).push(n));
    const has2 = diff.length + indiv.length + ramp.length + tiltIdx.length > 0;
    // requirement and surface authority per moment axis (physical units): the attainable pure moment of the surfaces
    // (odd part over the full deflection, other moment axes held; effectiveness.surfaceAuthority) at the current
    // dynamic pressure, refreshed every FW_AUTH_REFRESH_S. Not the local slope ∂M/∂δ of B: that includes the deflection
    // drag (∝ δ²) whose yaw slope grows with deflection — the test then fed back on itself (a tilt-wing's flaperons were
    // driven into a drag-rudder pattern, 6–24° of deflection and +7 % turn power, as the yaw slope rose with them).
    const I = model.inertia, req = [0, 0, 0], ratio = [0, 0, 0], eS = [0, 0, 0];
    const sAuth = this._fwSurfAuth(s, f, servoCols, surfIdx);
    for (let a = 0; a < 3; a++) {
      req[a] = I[a][a] * FW_FLOOR[a];
      ratio[a] = sAuth[a] / req[a];
      eS[a] = pol.axes[a] === 'off' || !has2 ? 0 : clamp((FW_AUTH_HI - ratio[a]) / (FW_AUTH_HI - FW_AUTH_LO), 0, 1);
    }
    // Stage-2 authority per moment axis (N·m, bound): the differential of each running pair within its current thrust
    // (lateral-directional column, as stage 2 uses it) plus half the thrust span of every non-running / ramping rotor.
    // The structural hand-off of an axis is scaled by how far stage 2 exceeds the surfaces on it, (A2 − A_surf)/R in
    // [0, 1]: an axis no stage-2 effector can serve is never taken from the surfaces, however weak they are there (the
    // tilt-tri's ruddervators fall below 1.0 R of pure pitch at 29° of sideslip; handing pitch to a mirror pair that
    // cannot make any left it to nobody).
    const A2 = [0, 0, 0];
    for (const g of diff) {
      const [i, j] = g.idx, Tb = 0.5 * (f.TF[i] + f.TF[j]);
      const dmax = Math.max(0, Math.min(Tb, Math.min(this.Tmax[i], this.Tmax[j]) - Tb));
      A2[0] += Math.abs(B[3][i] - B[3][j]) * dmax;
      A2[2] += Math.abs(B[5][i] - B[5][j]) * dmax;
    }
    for (const i of indiv.concat(ramp)) {
      const span = 0.5 * Math.max(0, umax[i] - umin[i]) * sc[i];
      for (let a = 0; a < 3; a++) A2[a] += Math.abs(B[3 + a][i]) * span;
    }
    for (let a = 0; a < 3; a++) eS[a] *= clamp((A2[a] - sAuth[a]) / req[a], 0, 1);
    // ---- stage 1: collectives + surfaces
    // structural de-weighting of the stage-1 moment rows, faded in as the ramping lift rotors (stage-1 effectors on every
    // axis during the FW-entry hand-over) lose their availability
    const Wv1 = Wv.slice();
    let rampAv = 0;
    for (const i of ramp) if (model.rotors[i].fwMode === 'off') rampAv = Math.max(rampAv, avail(i));
    for (let a = 0; a < 3; a++) Wv1[3 + a] *= 1 - eS[a] * (1 - rampAv);
    const B1 = [[], [], [], [], [], []], lo1 = [], hi1 = [], ud1 = [], Wu1 = [];
    for (const g of coll) {
      let lo = -Infinity, hi = Infinity;
      for (let r = 0; r < 6; r++) { let x = 0; for (const i of g.idx) x += Bn[r][i]; B1[r].push(x); }
      for (const i of g.idx) { lo = Math.max(lo, umin[i] - d0[i]); hi = Math.min(hi, umax[i] - d0[i]); }
      if (lo > hi) lo = hi;
      lo1.push(lo); hi1.push(hi); ud1.push(0); Wu1.push(Math.sqrt(g.idx.length));
    }
    for (const i of ramp) {
      for (let r = 0; r < 6; r++) B1[r].push(Bn[r][i]);
      lo1.push(umin[i]); hi1.push(umax[i]); ud1.push(ud[i]); Wu1.push(Wu[i]);
    }
    for (const n of surfIdx) {
      const c = nR + n;
      for (let r = 0; r < 6; r++) B1[r].push(Bn[r][c]);
      lo1.push(umin[c]); hi1.push(umax[c]); ud1.push(ud[c]); Wu1.push(Wu[c]);
    }
    const v1 = vn.slice();
    for (let i = 0; i < nR; i++) if (d0[i]) for (let r = 0; r < 6; r++) v1[r] -= Bn[r][i] * d0[i];
    const solve1 = (v) => wlsAlloc({ B: B1, v, Wv: Wv1, Wu: Wu1, ud: ud1, umin: lo1, umax: hi1, gamma: 1e4, maxIter: 60 });
    const r1 = solve1(v1);
    // ---- engagement of stage 2 per axis
    const unmet = [0, 0, 0], e = [0, 0, 0];
    const decay = Math.exp(-dt / FW_ENGAGE_MEMORY_S);
    for (let a = 0; a < 3; a++) {
      unmet[a] = -r1.residualVec[3 + a] / sr[3 + a];
      const md = pol.axes[a];
      const inst = !has2 || md === 'off' ? 0 : md === 'always' ? 1 : clamp((Math.abs(unmet[a]) / req[a] - FW_RES_LO) / (FW_RES_HI - FW_RES_LO), 0, 1);
      this.fwEres[a] = Math.max(inst, this.fwEres[a] * decay);
      e[a] = md === 'off' || !has2 ? 0 : Math.max(eS[a], this.fwEres[a]);
    }
    // ---- stage 2: the unmet moment to differential thrust / non-running rotors on the engaged axes
    const cols2 = [];
    if (has2 && (e[0] > 1e-3 || e[1] > 1e-3 || e[2] > 1e-3)) {
      coll.forEach((g, k) => {
        if (g.idx.length !== 2) return;
        const [i, j] = g.idx, c = r1.u[k];
        let lo = Math.max(umin[i] - d0[i] - c, d0[j] + c - umax[j]), hi = Math.min(umax[i] - d0[i] - c, d0[j] + c - umin[j]);
        if (lo > hi) { const x = clamp(0, hi, lo); lo = hi = x; }
        // the differential is the ANTISYMMETRIC mode of a mirror pair: by symmetry a lateral-directional effector (Fy,
        // roll, yaw). Its Fx / Fz / pitch entries vanish in symmetric flight and in sideslip come only from asymmetric
        // inflow — not something to steer with (in a 29° sideslip the allocator otherwise bought ≈ 2 N·m of pitch with a
        // 22 N differential); they are left to the INDI feedback like any other model error
        const col = [0, 1, 2, 3, 4, 5].map((r) => (r === 1 || r === 3 || r === 5 ? Bn[r][i] - Bn[r][j] : 0));
        cols2.push({ kind: 'diff', i, j, col, lo, hi, ud: 0, Wu: Math.SQRT2 });
      });
      for (const i of indiv) cols2.push({ kind: 'rotor', i, col: [0, 1, 2, 3, 4, 5].map((r) => Bn[r][i]), lo: umin[i] - d0[i], hi: Math.max(umin[i] - d0[i], umax[i] - d0[i]), ud: 0, Wu: 1 });
      // ramping lift rotors once more, on top of their stage-1 increment: with a running pair's differential they form
      // the combinations a pair cannot make alone (e.g. a tailsitter's diagonal reaction-torque roll at the FW entry)
      ramp.forEach((i, k) => { const u1 = r1.u[coll.length + k]; cols2.push({ kind: 'rotor', i, col: [0, 1, 2, 3, 4, 5].map((r) => Bn[r][i]), lo: Math.min(0, umin[i] - u1), hi: Math.max(0, umax[i] - u1), ud: 0, Wu: 1 }); });
      for (const n of tiltIdx) { const c = nR + n; cols2.push({ kind: 'servo', n, col: [0, 1, 2, 3, 4, 5].map((r) => Bn[r][c]), lo: umin[c], hi: umax[c], ud: ud[c], Wu: Wu[c] }); }
    }
    let u2 = null;
    if (cols2.length) {
      // STAGE-2 SOLVE. Rows: an engaged moment axis targets e_a × its stage-1 residual; every other row (forces,
      // non-engaged moments) targets NO CHANGE at its stage-1 weight, so a stage-2 side effect there (reaction-torque roll
      // of a yaw differential, slipstream pitch in sideslip) is absorbed by the surfaces or traded at full weight.
      // Columns: the stage-2 effectors plus the stage-1 surfaces as anchored CORRECTION columns (increment relative to
      // their stage-1 solution, same weight and box). Zero stage-2 action is feasible, so the weighted residual can never
      // exceed stage 1's: stage 2 only helps. (The former sequential form — stage 2 blind to the other rows, then a stage-1
      // re-solve against its side effects — dumped them on surfaces that were already saturated: in a full roll-stick
      // reversal of the tilt-tri at 29° sideslip it met yaw by giving up 4–10 N·m of pitch that the surfaces alone held to
      // 0.6 N·m, and the aircraft departed.)
      const nC = coll.length + ramp.length;
      surfIdx.forEach((n, k) => {
        const c = nR + n, x1 = r1.u[nC + k];
        cols2.push({ kind: 'surf', k, col: [0, 1, 2, 3, 4, 5].map((r) => Bn[r][c]), lo: Math.min(0, lo1[nC + k] - x1), hi: Math.max(0, hi1[nC + k] - x1), ud: 0, Wu: Wu1[nC + k] });
      });
      const B2 = [0, 1, 2, 3, 4, 5].map((r) => cols2.map((c) => c.col[r]));
      const v2 = new Array(6), Wv2 = new Array(6);
      for (let r = 0; r < 6; r++) {
        const ea = r >= 3 ? e[r - 3] : 0;
        v2[r] = -ea * r1.residualVec[r];
        Wv2[r] = Math.max(Wv1[r], Wv[r] * ea);
      }
      u2 = wlsAlloc({ B: B2, v: v2, Wv: Wv2, Wu: cols2.map((c) => c.Wu), ud: cols2.map((c) => c.ud), umin: cols2.map((c) => c.lo), umax: cols2.map((c) => c.hi), gamma: 1e4, maxIter: 60 }).u;
    }
    // ---- assemble the increments of every column
    const u = new Float64Array(nR + mS);
    for (let i = 0; i < nR; i++) u[i] = d0[i];
    coll.forEach((g, k) => { for (const i of g.idx) u[i] += r1.u[k]; });
    ramp.forEach((i, k) => { u[i] = r1.u[coll.length + k]; });
    surfIdx.forEach((n, k) => { u[nR + n] = r1.u[coll.length + ramp.length + k]; });
    for (const n of tiltIdx) u[nR + n] = clamp(ud[nR + n], umin[nR + n], umax[nR + n]);
    const u1 = u2 ? Float64Array.from(u) : null;   // the stage-1 assembly, before the stage-2 increments
    cols2.forEach((c, k) => {
      const x = u2 ? u2[k] : 0;
      if (c.kind === 'diff') { u[c.i] += x; u[c.j] -= x; } else if (c.kind === 'rotor') u[c.i] += x; else if (c.kind === 'surf') u[nR + surfIdx[c.k]] += x; else u[nR + c.n] = x;
    });
    // safety: every rotor inside its own box (the stage-2 boxes are built from the stage-1 collective, which stage 2 keeps)
    for (let i = 0; i < nR; i++) u[i] = clamp(u[i], umin[i], umax[i]);
    if (u1) {
      // "stage 2 only helps" in the CALLER's weighted residual |Wv (Bn u − vn)|: the stage-2 objective above holds it only in
      // its own form (partially engaged axes target e_a × the residual, the other rows "no change" regardless of their
      // stage-1 residual), so with partial engagement a side effect could aggravate an existing residual (tilt-tri
      // roll-stick reversals at ≈ 30° sideslip: up to 1.7 % worse than stage 1 over a 0.16 s window). Where that happens the
      // stage-2 increment is scaled back to the minimiser on the segment u1 + λ (u − u1), λ ∈ [0, 1] (convex quadratic;
      // both ends inside the boxes); elsewhere nothing changes (review of the audit fixes)
      for (let i = 0; i < nR; i++) u1[i] = clamp(u1[i], umin[i], umax[i]);
      let r0 = 0, b1 = 0, a2 = 0;
      for (let r = 0; r < 6; r++) {
        let x0 = -vn[r], d = 0;
        for (let c = 0; c < nR + mS; c++) { x0 += Bn[r][c] * u1[c]; d += Bn[r][c] * (u[c] - u1[c]); }
        const w2 = Wv[r] * Wv[r];
        r0 += w2 * x0 * x0; b1 += w2 * x0 * d; a2 += w2 * d * d;
      }
      if (a2 > 0 && 2 * b1 + a2 > 1e-12 * r0) {
        const lam = clamp(-b1 / a2, 0, 1);
        for (let c = 0; c < nR + mS; c++) u[c] = u1[c] + lam * (u[c] - u1[c]);
      }
    }
    const rv = new Float64Array(6);
    let r2 = 0;
    for (let r = 0; r < 6; r++) { let x = -vn[r]; for (let c = 0; c < nR + mS; c++) x += Bn[r][c] * u[c]; rv[r] = x; r2 += x * x; }
    const diffN = diff.map((g) => { const [i, j] = g.idx; const d = (f.TF[i] + u[i] * sc[i]) - (f.TF[j] + u[j] * sc[j]); this.fwDiffD.set(g, d); return d; });
    for (const g of rampPairs) { const [i, j] = g.idx; this.fwDiffD.set(g, (f.TF[i] + u[i] * sc[i]) - (f.TF[j] + u[j] * sc[j])); }
    this.fwEprev = e.slice();
    this.fwPolStatus = {
      mode: pol.mode, axes: pol.axes.slice(), engage: e, struct: eS, ratio, stage2Ratio: A2.map((x, a) => x / req[a]), residualNm: unmet, reqNm: req, stage2: !!u2, diffN,
    };
    return { u, residual: Math.sqrt(r2), residualVec: rv };
  }

  _kQ0(i) {
    const tb = this.model.rotors[i].table;
    return tb && tb.CT0 > 0 ? (tb.CQ0 / tb.CT0) * this.model.rotors[i].R : 0.02;
  }
}

function m(ctrl) { return ctrl.model.mass; }

export { parseFwDiffThrust }; // (defined with the shared FW policy primitives in effectiveness.js)

// ---- fixed-wing control policy constants (see FlightController._allocateFw)
const FW_FLOOR = FW_POLICY.floor, FW_AUTH_LO = FW_POLICY.authLo, FW_AUTH_HI = FW_POLICY.authHi; // shared with trim / authority
const FW_MAN_YAW_RATE = 10 * DEG; // manual FW yaw-stick rate at full deflection (rad/s), see _fwOut
const FW_RES_LO = 0.05, FW_RES_HI = 0.15;   // stage-1 unmet moment / requirement: residual engagement 0 → 1
const FW_ENGAGE_MEMORY_S = 0.5;             // decay of the residual engagement
const FW_DIFF_RELEASE_S = 0.5;              // release of a running pair's differential thrust toward symmetric thrust
const FW_TRACK_LO = 0.5, FW_TRACK_HI = 1.0; // |commanded − measured differential| / pair mean thrust: pair not tracking
const FW_AUTH_REFRESH_S = 0.1;              // refresh of the surface-authority test (dynamic pressure changes slowly)
const FW_RAMP_MIN = 0.02;                   // lift-rotor availability above which a ramping-out rotor is a stage-1 effector
const FW_HANDOVER_S = 1.0;                  // FW → back-transition hand-over (surface preference faded in)

/**
 * Whole-wing polar used by the tailsitter outer loop: the main wing's section/3-D coefficient model
 * (attached branch + flat-plate post-stall branch, no slipstream) on the reference area, plus the
 * airframe parasitic drag area not already in the wing profile drag. α includes the wing incidence.
 */
function makeWingPolar(model) {
  const wing = model.surfaces.find((s) => s.group === 'wing');
  if (!wing || !model.ref?.S) return null;
  const S = model.ref.S;
  const cdPar = Math.max(0, ((model.derived?.CdA0 ?? 0) - S * (wing.airfoil.cd0 || 0)) / S);
  const inc = wing.incidence || 0;
  const o = {};
  return {
    S,
    coeffs(alpha) {
      liftingSurfaceCoeffs(alpha + inc, 0, wing, 0, o);
      return { CL: o.CL, CD: o.CD + cdPar, sigma: o.sigma };
    },
  };
}
