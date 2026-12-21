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

import {
  G0, DEG, clamp, vSub, vAdd, vScale, vNorm, vDot, qRotate, qRotateInv, qFromEuler, qToEuler, qMul,
  qFromAxisAngle, m3MulV, wrapPi, slew, vAccum,
} from '../core/math.js';
import { LowPass2Vec } from '../core/filters.js';
import { rotorAero, omegaForThrust, rotorAxisAndHub } from '../physics/rotor.js';
import { kvToKt } from '../physics/motor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { wlsAlloc } from './allocator.js';
import { AttitudeController, attitudeFromThrustAndYaw } from './attitude.js';
import { McPositionController } from './mc.js';
import { Tecs, LateralGuidance } from './fw.js';
import { buildEffectivenessPlan, computeEffectiveness } from './effectiveness.js';
import { DEFAULT_TRANSITION, DEFAULT_CONTROL, defaultTiltSchedule, scheduleFraction } from './vtol.js';

const GNED = [0, 0, G0];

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
    this._buildLoops();
    this.reset();
  }

  _buildLoops() {
    const c = this.c;
    this.attMc = new AttitudeController({ kAtt: c.mcAttBW, kRate: c.mcRateBW, rateMax: c.rateMaxDeg.map((d) => d * DEG), yawWeight: c.yawWeight });
    this.attFw = new AttitudeController({ kAtt: c.fwAttBW, kRate: c.fwRateBW, rateMax: c.rateMaxDeg.map((d) => d * DEG), yawWeight: 1 });
    this.pos = new McPositionController({
      kPos: c.posKp, kVel: c.velKp, kVelI: c.velKi,
      velMax: { h: c.velMaxH, up: c.velUp, down: c.velDown }, accMax: { h: c.accMaxH, v: c.accMaxV },
      tiltMax: c.tiltMaxDeg * DEG,
    });
    this.tecs = new Tecs({ mass: this.model.mass, pitchMin: c.pitchMinDeg * DEG, pitchMax: c.pitchMaxDeg * DEG, ...(c.tecs || {}) });
    this.lat = new LateralGuidance({ rollMax: c.rollMaxDeg * DEG, ...(c.lateral || {}) });
    const fc = c.indiCutoffHz;
    this.fWd = new LowPass2Vec(3, fc, this.hz);
    this.fSf = new LowPass2Vec(3, fc, this.hz);
    this.fT = new LowPass2Vec(this.nR, fc, this.hz);
    this.fS = new LowPass2Vec(this.nS, fc, this.hz);
    // rotor-speed filter (same dynamics as the other INDI feedback) for the rotor spin-up torque
    // compensation ("G2" term, Smeur et al. 2016, JGCD 39(3)): differential-RPM yaw control produces a
    // reaction torque J·dΩ/dt that, at high frequency, is ~10–100× the aerodynamic torque increment.
    this.fW = new LowPass2Vec(this.nR, fc, this.hz);
    this.WFprev = null;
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
    this.posSp = state ? [state.pos[0], state.pos[1], state.pos[2]] : [0, 0, 0];
    this.yawSp = state ? qToEuler(state.q)[2] : 0;
    this.track = null;
    this.indiReady = false;
    this.events = [];
    this.request = null;
    this.lastCmd = { rotorOmegaCmd: new Float64Array(this.nR), servoCmd: Float64Array.from(this.model.servos.map((s) => s.init ?? 0)) };
    this.status = {};
    this.touchdown = null;
    this.hHold = state ? -state.pos[2] : 0;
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
    return h + this.chi * (c - h);
  }
  _isTransitionTilt(j) {
    const s = this.model.servos[j];
    return (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? s.hoverAngle ?? 0);
  }

  _rotorLimits(sensors) {
    const n = this.nR, Tmax = new Float64Array(n);
    const Vbus = sensors.Vbatt || (this.model.battery ? this.model.battery.S * 3.7 : 22);
    const airVel = sensors.airVelBody;
    for (let i = 0; i < n; i++) {
      const r = this.model.rotors[i];
      const { axis, hub } = rotorAxisAndHub(r, sensors.servo);
      const vHub = vAdd(airVel, [
        sensors.omega[1] * hub[2] - sensors.omega[2] * hub[1],
        sensors.omega[2] * hub[0] - sensors.omega[0] * hub[2],
        sensors.omega[0] * hub[1] - sensors.omega[1] * hub[0],
      ]);
      // full-throttle speed (motor/prop equilibrium), refreshed at 10 Hz
      if (!this._omMax) this._omMax = { t: -1, v: new Float64Array(n) };
      if (sensors.t - this._omMax.t > 0.1 || this._omMax.t < 0) {
        if (i === n - 1) this._omMax.t = sensors.t;
        this._omMax.v[i] = fullThrottleOmega(r, Vbus, sensors.rho, vHub, axis);
      }
      const Om = this._omMax.v[i];
      let T = rotorAero(r, Om, vHub, axis, sensors.rho).T;
      if (!(T > 0)) T = 0;
      let scale = 1;
      if (r.fwMode === 'off') scale = this.liftScale;
      if (r.role === 'cruise') scale = this.cruiseScale;
      Tmax[i] = T * scale;
    }
    return Tmax;
  }

  // -------------------------------------------------------------------------------------------- main update
  update(dt, sensors, request) {
    if (request) this.request = request;
    this.tMode += dt;
    const m = this.model.mass;
    const R = (v) => qRotate(sensors.q, v);
    const Rt = (v) => qRotateInv(sensors.q, v);
    const euler = qToEuler(sensors.q);
    const vel = sensors.vel;
    const gs = Math.hypot(vel[0], vel[1]);
    const V = sensors.airspeed;
    const alt = -sensors.pos[2];
    const t = sensors.t;

    // ---- filtered INDI feedback
    const Tmeas = sensors.rotors.map((r) => Math.max(0, r.T));
    const wdF = this.fWd.update(sensors.omegaDot);
    const sfF = this.fSf.update(sensors.specificForce);
    const TF = this.fT.update(Tmeas);
    const SF = this.fS.update(sensors.servo);
    const WF = Float64Array.from(this.fW.update(sensors.rotorW));
    if (!this.indiReady) {
      this.fWd.reset(sensors.omegaDot); this.fSf.reset(sensors.specificForce);
      this.fT.reset(Tmeas); this.fS.reset(sensors.servo);
      this.fW.reset(sensors.rotorW); WF.set(sensors.rotorW);
      this.WFprev = null;
    }
    // filtered rotor spin-up reaction torque  M_acc = Σ −s_i J_i dΩ_i/dt a_i  (body frame)
    const Macc = [0, 0, 0];
    if (this.WFprev) {
      for (let i = 0; i < this.nR; i++) {
        const r = this.model.rotors[i];
        const ax = sensors.rotors[i].axis;
        const OmDot = (WF[i] - this.WFprev[i]) / dt;
        vAccum(Macc, ax, -r.spin * r.J * OmDot);
      }
    }
    this.WFprev = WF;

    const req = this.request;
    this.request = null;
    const out = this._modeLogic(dt, sensors, req, { euler, gs, V, alt, t, R, Rt });

    // ---- allocation
    const cmd = this._allocate(dt, sensors, out, { wdF, sfF, TF, SF, Tmeas, Macc });
    this.lastCmd = cmd;
    this.status = {
      mode: this.mode, sub: this.sub, chi: this.chi, liftScale: this.liftScale, cruiseScale: this.cruiseScale,
      tiltDeg: this.tiltServos.map((j) => sensors.servo[j] / DEG),
      sat: cmd.sat, satFrac: cmd.satFrac, qSp: out.qSp, eulerSp: out.qSp ? qToEuler(out.qSp) : null,
      accSp: out.accSp || null, velSp: out.velSp || null, FxAbs: out.FxAbs ?? null, collective: this.collective,
    };
    return cmd;
  }

  // -------------------------------------------------------------------------------------------- mode manager
  _modeLogic(dt, s, req, k) {
    const tr = this.tr, c = this.c;
    const { euler, gs, V, alt, t } = k;
    const touching = s.gear && s.gear.touching;

    // generic requests
    if (req) {
      if (req.name === 'takeoff' && (this.mode === 'ground' || this.mode === 'landed')) {
        this.takeoffAlt = req.alt ?? 30;
        this.posSp = [s.pos[0], s.pos[1], -this.takeoffAlt];
        this.yawSp = euler[2];
        this._setMode('spinup', t);
        this.collective = 0;
      } else if (req.name === 'hover') {
        if (['fw', 'front'].includes(this.mode)) this._startBack(s, t, euler);
        else if (this.mode !== 'back') {
          this.posSp = req.pos ? [req.pos[0], req.pos[1], req.alt != null ? -req.alt : s.pos[2]] : [s.pos[0], s.pos[1], this.posSp?.[2] ?? s.pos[2]];
          if (req.yaw != null) this.yawSp = req.yaw;
          if (this.mode !== 'hover') this._setMode('hover', t);
        }
      } else if (req.name === 'front' && ['hover', 'takeoff'].includes(this.mode)) {
        this._startFront(s, t, req.heading ?? euler[2]);
      } else if (req.name === 'back' && ['fw', 'front'].includes(this.mode)) {
        this._startBack(s, t, euler);
      } else if (req.name === 'fw') {
        this.fwSp = { ...this.fwSp, ...req };
      } else if (req.name === 'land' && ['hover', 'takeoff'].includes(this.mode)) {
        this.posSp = [s.pos[0], s.pos[1], s.pos[2]];
        this._setMode('land', t);
        this.touchdown = null;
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
          this.collective = Math.min(1.25 * W, this.collective + 0.8 * W * dt);
          if ((!touching && alt > 0.05) || alt > 0.3) {
            this.sub = 'climb';
            this.indiReady = false; // re-seed filters
            this.pos.reset?.();
            this.posSp = [s.pos[0], s.pos[1], -this.takeoffAlt];
          } else return { absolute: true, collective: this.collective };
        }
        this.indiReady = true;
        const o = this._mcOut(dt, s, k, { velUp: c.takeoffClimb });
        if (alt > this.takeoffAlt - 0.6 && Math.abs(s.vel[2]) < 0.4) { this.events.push({ t, type: 'takeoff-complete' }); this._setMode('hover', t); this.itemDone = true; }
        return o;
      }
      case 'hover':
        return this._mcOut(dt, s, k);
      case 'land': {
        const below = alt < 4;
        const rate = below ? c.landFinalDescent : c.landDescent;
        if (touching && !this.touchdown) {
          this.touchdown = { t, vz: s.vel[2] };
          this.events.push({ t, type: 'touchdown', vz: s.vel[2] });
        }
        if (this.touchdown && (t - this.touchdown.t > 0.4 || Math.abs(s.vel[2]) < 0.15)) {
          this.collective = Math.max(0, s.rotors.reduce((acc, r) => acc + (Number.isFinite(r.T) ? r.T : 0), 0));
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
    const fdir = vScale(fDesNed, 1 / Math.max(vNorm(fDesNed), 1e-6));
    let qSp;
    if (this.tailsitter) {
      const qMc = attitudeFromThrustAndYaw(fdir, this.yawSp, [0, 0, -1]);
      qSp = qMul(qMc, qFromAxisAngle([0, 1, 0], 90 * DEG));
    } else {
      qSp = attitudeFromThrustAndYaw(fdir, this.yawSp, [0, 0, -1]);
    }
    const fDesBody = qRotateInv(s.q, fDesNed);
    return {
      qSp, yawRateFF: 0, att: 'mc', fDesBody, accSp: acc, velSp: pc.velSpNED,
      Wv: this.tailsitter ? [10, 0, 0, 100, 100, 5] : [0, 0, 10, 100, 100, 5],
      allocTilts: true,
    };
  }

  _startFront(s, t, heading) {
    this._setMode('front', t, 'P1');
    this.track = { start: [s.pos[0], s.pos[1]], dir: [Math.cos(heading), Math.sin(heading)], heading };
    this.hHold = -s.pos[2];
    this.vAlongSp = Math.max(0, s.vel[0] * Math.cos(heading) + s.vel[1] * Math.sin(heading));
    this.frontAlt0 = -s.pos[2];
    this.tsPitch = qToEuler(s.q)[1];
    this.pos.reset?.();
    this.events.push({ t, type: 'front-transition-start' });
  }

  _startBack(s, t, euler) {
    const heading = Math.atan2(s.vel[1], s.vel[0]);
    this._setMode('back', t, 'tilt');
    this.track = { start: [s.pos[0], s.pos[1]], dir: [Math.cos(heading), Math.sin(heading)], heading };
    this.yawSp = euler[2];
    this.hHold = -s.pos[2];
    this.vAlongSp = Math.hypot(s.vel[0], s.vel[1]);
    this.decelI = Math.max(0, euler[1]);
    this.tsPitch = euler[1];
    this.pos.reset?.();
    this.events.push({ t, type: 'back-transition-start', V: this.vAlongSp });
  }

  /** Track-following MC loop used during transitions: along-track velocity setpoint + hold line/alt. */
  _trackLoop(dt, s, vAlong, accLimH) {
    const d = this.track.dir;
    const rel = [s.pos[0] - this.track.start[0], s.pos[1] - this.track.start[1]];
    const along = rel[0] * d[0] + rel[1] * d[1];
    const posSp = [this.track.start[0] + d[0] * along, this.track.start[1] + d[1] * along, -this.hHold];
    const velFF = [d[0] * vAlong, d[1] * vAlong, 0];
    const pc = this.pos.update(dt, { pos: s.pos, vel: s.vel }, { posSp, velFF, velMaxH: 40, accMaxH: accLimH });
    return pc;
  }

  _frontOut(dt, s, k) {
    const tr = this.tr;
    const V = k.V;
    const heading = this.track.heading;
    this.yawSp = heading;
    // abort conditions (quad-chute)
    if (this.tMode > tr.frontTimeout || k.alt < Math.min(tr.minAltitude, this.frontAlt0 - 1) || this.frontAlt0 - k.alt > tr.altLossAbort) {
      this.events.push({ t: k.t, type: 'front-transition-abort', reason: this.tMode > tr.frontTimeout ? 'timeout' : 'altitude' });
      this.posSp = [s.pos[0], s.pos[1], -Math.max(k.alt, tr.minAltitude)];
      this._startBack(s, k.t, k.euler);
      return this._backOut(dt, s, k);
    }
    // accelerate along track
    const vTarget = tr.vTrans + 4;
    this.vAlongSp = Math.min(vTarget, this.vAlongSp + tr.accelFront * dt);
    const pc = this._trackLoop(dt, s, this.vAlongSp, tr.accelFront * 1.5 + 1);
    const acc = pc.accSpNED;
    const fDesNed = vSub(acc, GNED);
    let qSp, Wv;
    const d = this.track.dir;
    const aLat = -acc[0] * d[1] + acc[1] * d[0];
    const roll = clamp(Math.atan2(aLat, G0), -20 * DEG, 20 * DEG);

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
          const margin = rotSat === 0 && s.vel[2] < 1.0;
          target = Math.max(tr.tiltP1, margin ? schedLead : Math.min(schedLead, this.chi));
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
      qSp = qFromEuler(roll, tr.pitchFront, heading);
      Wv = [6, 0, 10, 100, 100, 5];
    } else if (this.type === 'standard') {
      this.cruiseScale = slew(this.cruiseScale, 1, 2 * dt);
      qSp = qFromEuler(roll, tr.pitchFront, heading);
      Wv = [6, 0, 10, 100, 100, 5];
      if (V >= tr.vTrans && this.tMode >= tr.minTime) this._enterFw(s, k);
    } else { // tailsitter
      this.tsPitch = slew(this.tsPitch, tr.tailsitterFwPitch, tr.tailsitterPitchRate * dt);
      qSp = qFromEuler(0, this.tsPitch, heading);
      Wv = [10, 0, 1, 100, 100, 5];
      if (this.tsPitch <= tr.tailsitterFwPitch + 25 * DEG && V >= tr.vTrans) this._enterFw(s, k);
    }
    const fDesBody = qRotateInv(s.q, fDesNed);
    return { qSp, yawRateFF: 0, att: 'mc', fDesBody, accSp: acc, velSp: pc.velSpNED, Wv, allocTilts: true };
  }

  _enterFw(s, k) {
    this._setMode('fw', k.t);
    this.events.push({ t: k.t, type: 'fw-mode', V: k.V, altLoss: this.frontAlt0 - k.alt });
    this.chi = this.type === 'standard' || this.tailsitter ? this.chi : 1;
    // initialise TECS with current thrust along body x and pitch
    const Fx = s.rotors.reduce((a, r) => a + (r.F ? r.F[0] : 0), 0);
    this.tecs.reset?.({ thrust: Math.max(Fx, 0), pitch: k.euler[1], h: k.alt, V: k.V });
    if (!this.fwSp) this.fwSp = {};
    this.fwSp.hSp = this.fwSp.hSp ?? this.hHold ?? k.alt;
    if (this.track) this.fwSp.line = this.fwSp.line ?? { start: [this.track.start[0], this.track.start[1]], dir: this.track.dir };
    this.itemDone = true;
  }

  _fwOut(dt, s, k) {
    const tr = this.tr, c = this.c;
    this.liftScale = slew(this.liftScale, 0, dt / Math.max(tr.liftRampDown, 0.1));
    if (this.type === 'standard') this.cruiseScale = 1;
    if (this.type === 'tiltrotor' || this.type === 'tiltwing') this.chi = 1;
    const sp = this.fwSp || {};
    const Vsp = sp.speed ?? c.cruiseSpeed;
    let hSp = sp.hSp ?? k.alt;
    if (this.manual && this.manualMode) {
      hSp = (this.fwSp.hSp = (this.fwSp.hSp ?? k.alt) + (this.manual.throttle || 0) * 3 * dt);
    }
    const hDot = -s.vel[2];
    const Vdot = vDot(s.specificForce, [1, 0, 0]) - G0 * Math.sin(k.euler[1]); // approx along body x
    const te = this.tecs.update(dt, { h: k.alt, hDot, V: k.V, Vdot }, { hSp, Vsp });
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
    const V = k.V;
    // availability: lift rotors back, pusher off
    this.liftScale = slew(this.liftScale, 1, dt / 0.3);
    if (this.type === 'standard') this.cruiseScale = slew(this.cruiseScale, 0, dt / 0.5);
    // tilt back
    if (this.type === 'tiltrotor') this.chi = slew(this.chi, 0, dt / Math.max(tr.btTiltDur, 0.2));
    else if (this.type === 'tiltwing') {
      const target = Math.min(1, scheduleFraction(tr.tiltSchedule, V));
      this.chi = slew(this.chi, Math.min(this.chi, target), tr.tiltRate * dt);
    }
    // decelerate along track
    this.vAlongSp = Math.max(0, this.vAlongSp - tr.decelBack * dt);
    const pc = this._trackLoop(dt, s, this.vAlongSp, tr.decelBack * 1.5 + 1);
    const acc = pc.accSpNED;
    const fDesNed = vSub(acc, GNED);
    const d = this.track.dir;
    const aLat = -acc[0] * d[1] + acc[1] * d[0];
    const roll = clamp(Math.atan2(aLat, G0), -20 * DEG, 20 * DEG);
    let qSp, Wv;
    if (this.tailsitter) {
      this.tsPitch = slew(this.tsPitch, 90 * DEG, tr.tailsitterBackRate * dt);
      qSp = qFromEuler(0, this.tsPitch, this.yawSp);
      Wv = [10, 0, 1, 100, 100, 5];
    } else {
      // PX4 decel→pitch integrator: pitch up to shed speed when rotors cannot provide the decel
      const aAlong = vDot([k.R([1, 0, 0])[0], k.R([1, 0, 0])[1], 0], [d[0], d[1], 0]);
      const aKin = (s.vDotNED ? s.vDotNED[0] * d[0] + s.vDotNED[1] * d[1] : 0);
      const e = tr.decelBack * 1.2 + aKin;
      this.decelI = clamp(this.decelI + tr.decelI * e * dt, 0, tr.pitchBackMax);
      void aAlong;
      qSp = qFromEuler(roll, this.decelI, this.yawSp);
      Wv = [6, 0, 10, 100, 100, 5];
    }
    const fDesBody = qRotateInv(s.q, fDesNed);
    const settled = this.tailsitter ? this.tsPitch >= 80 * DEG && k.gs < tr.vHover + 2 : (this.chi <= 0.02 && k.gs < tr.vHover);
    if (settled || this.tMode > tr.backTimeout) {
      const v = s.vel;
      const a = this.c.accMaxH;
      this.posSp = [s.pos[0] + v[0] * Math.abs(v[0]) / (2 * a), s.pos[1] + v[1] * Math.abs(v[1]) / (2 * a), -this.hHold];
      this.events.push({ t: k.t, type: 'hover-mode', gs: k.gs });
      this._setMode('hover', k.t);
      this.pos.reset?.();
      this.itemDone = true;
    }
    return { qSp, yawRateFF: 0, att: 'mc', fDesBody, accSp: acc, velSp: pc.velSpNED, Wv, allocTilts: true };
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

    const Tmax = this._rotorLimits(s);
    const kQ = s.rotors.map((r, i) => (r.T > 0.5 ? r.Q / r.T : this._kQ0(i)));
    const W = m * G0;
    const sr = [1 / W, 1 / W, 1 / W, 1 / (W * this.Lref), 1 / (W * this.Lref), 1 / (W * this.Lref)];

    // allocatable servo columns
    const servoCols = [];
    for (const j of this.surfServos) if (model.servos[j].allocate !== false) servoCols.push(j);
    if (out.allocTilts) for (const j of this.tiltServos) if (model.servos[j].allocate) servoCols.push(j);

    const servoState = out.absolute ? Float64Array.from(servoCmd) : f.SF;
    const Tstate = out.absolute ? new Float64Array(nR) : f.TF;
    const { B } = computeEffectiveness(model, this.phys, this.plan, s, { rho: s.rho, windNED: s.windNED }, servoState, f.Tmeas, kQ, s.rotorStates, servoCols);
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
      let dF = [0, 0, 0];
      if (out.fDesBody) dF = vScale(vSub(out.fDesBody, f.sfF), m);
      if (out.FxAbs != null) {
        let FxAct = 0;
        for (let i = 0; i < nR; i++) FxAct += B[0][i] * f.TF[i];
        dF[0] = out.FxAbs - FxAct;
      }
      v = [dF[0], dF[1], dF[2], dM[0], dM[1], dM[2]];
      Wv = out.Wv;
      for (let i = 0; i < nR; i++) { umin[i] = -f.TF[i]; umax[i] = Math.max(Tmax[i] - f.TF[i], umin[i]); ud[i] = 0; }
      servoCols.forEach((j, n) => {
        const sv = model.servos[j];
        const cur = f.SF[j];
        const horizon = (sv.rate ?? 5) * 0.15;
        umin[nR + n] = Math.max(sv.min - cur, -horizon);
        umax[nR + n] = Math.min(sv.max - cur, horizon);
        if (umin[nR + n] > umax[nR + n]) umin[nR + n] = umax[nR + n] = 0;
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
      const { axis, hub } = rotorAxisAndHub(r, s.servo);
      const w = s.omega;
      const vHub = vAdd(s.airVelBody, [w[1] * hub[2] - w[2] * hub[1], w[2] * hub[0] - w[0] * hub[2], w[0] * hub[1] - w[1] * hub[0]]);
      const OmMax = 1.0 * (s.Vbatt || 22) / kvToKt(r.motor.Kv);
      rotorOmegaCmd[i] = T <= 0.01 ? 0 : omegaForThrust(r, T, vHub, axis, s.rho, OmMax);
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
