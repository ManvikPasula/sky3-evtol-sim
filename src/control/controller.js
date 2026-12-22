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
import { liftingSurfaceCoeffs } from '../physics/aero.js';
import { wlsAlloc } from './allocator.js';
import { AttitudeController, attitudeFromThrustAndYaw } from './attitude.js';
import { McPositionController } from './mc.js';
import { Tecs, LateralGuidance } from './fw.js';
import { buildEffectivenessPlan, computeEffectiveness } from './effectiveness.js';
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
    const sensors = this._airData(dt, sensorsIn);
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
    const Vfwd = Math.max(0, Math.min(V, sensors.airVelBody[0] + 1.5));
    const alt = -sensors.pos[2];
    const t = sensors.t;

    // ---- sensor processing + filtered INDI feedback
    const est = this._rotorEstimates(sensors);
    const Tmeas = Float64Array.from(est.T, (x) => Math.max(0, x));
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
      this.WFprev = null; this.wGprev = null;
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
    const cmd = this._allocate(dt, sensors, out, { wdF, sfF, TF, SF, Tmeas, Macc, Fext, Fact });
    this.lastCmd = cmd;
    this.status = {
      mode: this.mode, sub: this.sub, chi: this.chi, liftScale: this.liftScale, cruiseScale: this.cruiseScale,
      tiltDeg: this.tiltServos.map((j) => sensors.servo[j] / DEG),
      sat: cmd.sat, satFrac: cmd.satFrac, qSp: out.qSp, eulerSp: out.qSp ? qToEuler(out.qSp) : null,
      accSp: out.accSp || null, velSp: out.velSp || null, FxAbs: out.FxAbs ?? null, collective: this.collective,
      tsPitchDeg: this.tailsitter ? this.tsPitch / DEG : null, tsBranch: this.tailsitter ? this.tsBranch : null,
    };
    return cmd;
  }

  // -------------------------------------------------------------------------------------------- mode manager
  _modeLogic(dt, s, req, k) {
    const c = this.c;
    const { alt, t } = k;
    const touching = s.gear && s.gear.touching;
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
          if ((!touching && alt > 0.05) || alt > 0.3) {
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
        if (touching && !this.touchdown) {
          this.touchdown = { t, vz: s.vel[2] };
          this.events.push({ t, type: 'touchdown', vz: s.vel[2] });
        }
        if (this.touchdown && (t - this.touchdown.t > 0.4 || Math.abs(s.vel[2]) < 0.15)) {
          let sum = 0;
          for (let i = 0; i < this.nR; i++) sum += Math.max(0, this.est.T[i]);
          this.collective = sum;
          this._setMode('landed', t);
          this.itemDone = true;
          return { absolute: true, collective: this.collective };
        }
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
    const touching = s.gear && s.gear.touching;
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
    const off = !this.FextB || (s.gear && s.gear.touching) || this.c.windFF === false || (this.mode === 'takeoff' && -s.pos[2] < 1);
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
    if (-s.pos[2] < 1.5 || (s.gear && s.gear.touching)) return;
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
    const vh = va[0] * d[0] + va[1] * d[1], vup = -va[2];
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
    const wAlong = s.windNED ? s.windNED[0] * d0[0] + s.windNED[1] * d0[1] : 0;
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
      hSp = (this.fwSp.hSp = (this.fwSp.hSp ?? k.alt) + (this.manual.throttle || 0) * 3 * dt);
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
    const yawRateFF = G0 * Math.tan(k.euler[0]) * Math.cos(k.euler[1]) / Math.max(k.V, 5);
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
      for (let a = lo; a <=this._wingAlpha().alphaLim + 6 * DEG; a += 0.25 * DEG) {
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
   * Wing stall reference (cached): α_lim = min over the lift-carrying surfaces ('wing', and 'rearwing' of a tandem)
   * of (α_stall − incidence) − 3°, in terms of the body AoA plus the wing tilt servo angle (the physics adds the raw
   * tilt servo angle to the wing incidence). range = hover-to-cruise tilt travel (tilt-wing), vs = 1-g V_s (SL).
   */
  _wingAlpha() {
    if (this._wa !== undefined) return this._wa;
    let alphaLim = Infinity, range = 0, tiltServo = -1;
    for (const sf of this.model.surfaces) {
      if ((sf.group !== 'wing' && sf.group !== 'rearwing') || !sf.airfoil?.alphaStall) continue;
      alphaLim = Math.min(alphaLim, sf.airfoil.alphaStall - (sf.incidence || 0) - 3 * DEG);
      if (sf.tiltServo >= 0) {
        if (tiltServo < 0) tiltServo = sf.tiltServo;
        const sv = this.model.servos[sf.tiltServo];
        range = Math.max(range, Math.abs((sv.hoverAngle ?? 0) - (sv.cruiseAngle ?? 0)));
      }
    }
    const vs = this.model.derived?.vStall;
    this._wa = Number.isFinite(alphaLim) && vs > 0 ? { alphaLim, range, vs, tiltServo } : null;
    return this._wa;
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
      // ΔM_G1 = I(α_des − ω̇_f) + M_acc,f : remove the transient rotor-acceleration torque from the
      // measured angular acceleration so only the quasi-steady (thrust/drag-torque) effectiveness is inverted.
      const dM = vAdd(m3MulV(model.inertia, vSub(alphaDes, f.wdF)), f.Macc || [0, 0, 0]);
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
        ud[nR + n] = clamp(pref - cur, umin[nR + n], umax[nR + n]);
        Wu[nR + n] = sv.kind === 'tilt' ? 2 : 0.5;
      });
    }
    // normalise
    const vn = v.map((x, r) => x * sr[r]);
    const un = (a) => a.map((x, cIdx) => x / sc[cIdx]);
    const res = wlsAlloc({ B: Bn, v: vn, Wv, Wu, ud: un(ud), umin: un(umin), umax: un(umax), gamma: 1e4, maxIter: 60 });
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

  _kQ0(i) {
    const tb = this.model.rotors[i].table;
    return tb && tb.CT0 > 0 ? (tb.CQ0 / tb.CT0) * this.model.rotors[i].R : 0.02;
  }
}

function m(ctrl) { return ctrl.model.mass; }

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
