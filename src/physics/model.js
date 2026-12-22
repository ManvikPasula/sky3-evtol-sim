// Dynamics assembly: rigid-body 6-DOF + rotor speed states + battery charge/energy/temperature, integrated with RK4.
//
// Equations of motion (body origin at CG, FRD body axes, NED world):
//   m v̇_NED = R(q) F_b + m g e_z
//   I ω̇    = M_b − ω × (I ω + h_rot) − Σ s_i J_i Ω_i ȧ_i        h_rot = Σ s_i J_i Ω_i a_i
//   q̇      = ½ q ⊗ [0, ω]
//   J_i Ω̇_i = Q_motor,i − Q_aero,i               (BLDC motor driven by an RPM-governing ESC, motor.js)
//   d(usedAh)/dt = I_batt / 3600,  d(usedJ)/dt = V_bus I_batt,  C_th dT_pack/dt = I²R_cells − hA (T_pack − T_amb)
// The angular-momentum equation is d/dt|_inertial [I ω + Σ s J Ω a] = external moments, with a_i(δ) the rotor axis in
// the body frame: ω × h_rot is the gyroscopic coupling of the body rate, −Σ s J Ω ȧ the TILT gyroscopic reaction of a
// spinning rotor whose axis is turned by its servo relative to the body (ȧ = δ̇ k × a about the hinge k; ≈ 0.5 N m per
// 18–20″ rotor at 90 °/s), and the motor torque enters as the reaction −s (Q_aero + J Ω̇) a (= −s Q_m a, but also correct
// while a rotor is held at Ω = 0). With aero and contact forces removed, |H_world| is conserved to RK4 accuracy
// (tests/physics-model.test.js).
// F_b, M_b collect: rotor thrust + in-plane H-force (+ moment arms), rotor hub moments (rigid-rotor advancing-side
// moment, rotor.js Mhub), rotor reaction torques, tilt gyroscopics, lifting-surface strips (with rotor slipstream and
// wing downwash), parasitic drag bodies (+ fuselage Munk moment), and landing-gear contact.
// Rotor ground effect (rotor.js, Cheeseman–Bennett): groundDist = hub height / cos(axis tilt) for rotors whose thrust
// axis points upward (world), from the stage state (pos, q).
// SERVOS (control surfaces / tilt mechanisms): first-order lag + rate limit + clamp, advanced once per physics step
// (stepServos); inside the RK4 step the servo angle moves LINEARLY from δ_k to δ_k+1 (constant rate δ̇ = Δδ/dt), so the
// geometry, aero forces and the tilt gyroscopic term ȧ = δ̇ k × a(δ(t)) are mutually consistent at every stage.
// state.servoRate holds that rate (used by evaluate() for the sensor ω̇).
// BATTERY: the bus voltage is solved self-consistently with the total bus power P (incl. avionics):
// V = ½(OCV + √(OCV² − 4 P R_pack)), I = P/V (if P exceeds OCV²/4R the pack is at its maximum-power point, V = OCV/2);
// R_pack and capacity follow the pack temperature state (battery.js). Only the ESC duty saturation uses the previous
// step's battery current (small algebraic lag). Regenerative braking (motor.js) charges the pack (I < 0).
// Assumptions: rigid airframe, CG and inertia fixed (mass shift/inertia of tilting nacelles neglected; the nacelle's own
// angular momentum δ̇·I_nacelle is not modelled), quasi-steady aero (no dynamic stall / unsteady wake), table BEMT rotors.

import {
  G0, vAdd, vSub, vScale, vCross, vDot, vNorm, qRotate, qRotateInv, qDerivative, qNormalize,
  m3MulV, clamp, DEG, vAccum,
} from '../core/math.js';
import { rk4Step } from '../core/integrator.js';
import { surfaceForces, bodyDragForces } from './aero.js';
import { buildRotorTable, rotorAero, rotorWashVelocity, rotorAxisAndHub } from './rotor.js';
import { motorCurrent, motorTorque, escGovernor, motorElectricalPower } from './motor.js';
import { contactForces } from './ground.js';

const IP = 0, IV = 3, IQ = 6, IW = 10, IR = 13;
const GE_MIN_COS = 0.05;   // rotor axis must point at least ~3° above the horizon for ground effect

function sigmoidBlend(alpha, a0, M = 40) {
  const e1 = Math.exp(clamp(-M * (alpha - a0), -50, 50));
  const e2 = Math.exp(clamp(M * (alpha + a0), -50, 50));
  return (1 + e1 + e2) / ((1 + e1) * (1 + e2));
}

export function createPhysics(model) {
  for (const r of model.rotors) if (!r.table) r.table = buildRotorTable(r);
  const nR = model.rotors.length;
  const nS = model.servos.length;
  const IAH = IR + nR, IJ = IR + nR + 1, IT = IR + nR + 2, N = IR + nR + 3;
  const m = model.mass;
  const I = model.inertia, Iinv = model.inertiaInv;
  const wings = model.surfaces.filter((s) => s.group === 'wing');
  const wingRef = wings[0] || null;
  let lastIbatt = 0;

  const ambientC = (env) => (env && Number.isFinite(env.tempC) ? env.tempC : 25);

  function pack(s, env) {
    const x = new Float64Array(N);
    x.set(s.pos, IP); x.set(s.vel, IV); x.set(s.q, IQ); x.set(s.omega, IW);
    x.set(s.rotorW, IR);
    x[IAH] = s.usedAh; x[IJ] = s.usedJ;
    x[IT] = Number.isFinite(s.battTempC) ? s.battTempC : ambientC(env);
    return x;
  }

  /**
   * Core force/moment evaluation at the (stage) state x with servo positions `servo` moving at `servoRate` (rad/s,
   * may be null). Returns everything; `details` adds per-element info.
   */
  function forces(x, servo, servoRate, cmd, env, details = false) {
    const pos = [x[0], x[1], x[2]], vel = [x[3], x[4], x[5]];
    const q = qNormalize([x[6], x[7], x[8], x[9]]);
    const w = [x[10], x[11], x[12]];
    const rho = env.rho;
    const vBody = qRotateInv(q, vel);
    const windBody = qRotateInv(q, env.windNED || [0, 0, 0]);
    const airVelBody = vSub(vBody, windBody); // CG velocity relative to air

    const batt = env.battery;
    const Tamb = ambientC(env);
    const Tp = Number.isFinite(x[IT]) ? x[IT] : Tamb;
    const thermal = !!(batt && batt.socAt && batt.packRAt);
    const soc = batt ? (thermal ? batt.socAt(x[IAH], Tp) : batt.soc(x[IAH])) : 1;
    const VbusEst = batt
      ? Math.max(1, thermal ? batt.terminalVoltageAt(soc, lastIbatt, Tp) : batt.terminalVoltage(soc, lastIbatt)) : 25;

    // third row of R(q) (body → world z) for hub heights and axis tilt (ground effect)
    const qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const r20 = 2 * (qx * qz - qw * qy), r21 = 2 * (qy * qz + qw * qx), r22 = 1 - 2 * (qx * qx + qy * qy);

    const F = [0, 0, 0], M = [0, 0, 0], hRot = [0, 0, 0];
    const rotorStates = new Array(nR);
    const rotorOut = details ? new Array(nR) : null;
    const wDot = new Float64Array(nR);
    let Pbus = 0;
    for (let i = 0; i < nR; i++) {
      const r = model.rotors[i];
      const { axis, hub } = rotorAxisAndHub(r, servo);
      const Om = Math.max(0, x[IR + i]);
      const vHub = vAdd(airVelBody, vCross(w, hub));
      // ground effect: distance from the hub to the ground along −a (rotors thrusting upward only)
      const cz = -(r20 * axis[0] + r21 * axis[1] + r22 * axis[2]);
      let gd = Infinity;
      if (cz > GE_MIN_COS) {
        const hHub = -(pos[2] + r20 * hub[0] + r21 * hub[1] + r22 * hub[2]);
        gd = (hHub > 0 ? hHub : 0) / cz;
      }
      const a = rotorAero(r, Om, vHub, axis, rho, gd);
      const OmCmd = cmd ? cmd.rotorOmegaCmd[i] : 0;
      const esc = escGovernor(r, OmCmd, Om, VbusEst, a.Q);
      const Im = motorCurrent(r.motor, esc.Vapplied, Om, esc.Ibrake);
      const Qm = motorTorque(r.motor, Im, Om);
      let dOm = (Qm - a.Q) / r.J;
      if (Om <= 0 && dOm < 0) dOm = 0;
      wDot[i] = dOm;
      vAccum(F, a.F);
      vAccum(M, vCross(hub, a.F));
      vAccum(M, a.Mhub);                                   // rigid-rotor hub moment
      const sJO = r.spin * r.J * Om;
      vAccum(M, axis, -r.spin * (a.Q + r.J * dOm));       // reaction torque on the airframe (= −s Q_m a)
      vAccum(hRot, axis, sJO);
      const ts = r.tiltServo;
      if (servoRate && ts !== undefined && ts !== null && ts >= 0 && servoRate[ts] && sJO !== 0) {
        // tilt gyroscopics: −s J Ω ȧ, ȧ = δ̇ k × a
        vAccum(M, vCross(r.hinge || [0, -1, 0], axis), -sJO * servoRate[ts]);
      }
      const P = motorElectricalPower(Im, esc.Vapplied, r.escEff ?? 0.95);
      Pbus += P;
      rotorStates[i] = { hub, axis, R: r.R, vi: a.vi, wakeDir: a.wakeDir, Vax: a.Vax };
      if (details) {
        rotorOut[i] = { T: a.T, Q: a.Q, Qm, Omega: Om, I: Im, Pbus: P, duty: esc.duty, V: esc.Vapplied, axis, hub, vi: a.vi, F: a.F,
          Pmech: a.Pmech, H: a.Hvec, Mhub: a.Mhub, kGE: a.kGE, groundDist: gd, braking: esc.braking };
      }
    }
    const washAt = (p) => rotorWashVelocity(rotorStates, p);

    // reference wing angle of attack (for tail downwash)
    let alphaWing = 0, sigmaWing = 0;
    if (wingRef) {
      const Vx = airVelBody[0], Vz = airVelBody[2];
      alphaWing = Math.atan2(Vz, Vx) + (wingRef.incidence || 0);
      if (wingRef.tiltServo >= 0) alphaWing += servo[wingRef.tiltServo];
      sigmaWing = sigmoidBlend(alphaWing, wingRef.airfoil.alphaStall);
    }
    const ctx = { vBody, omega: w, windBody, rho, servoPos: servo, washAt, alphaWing, sigmaWing };
    const surfOut = details ? [] : null;
    let wingLiftBody = [0, 0, 0];
    for (const s of model.surfaces) {
      const det = details ? [] : undefined;
      const r = surfaceForces(s, ctx, det);
      vAccum(F, r.F); vAccum(M, r.M);
      if (s.group === 'wing' || s.group === 'rearwing' || s.group === 'canard') wingLiftBody = vAdd(wingLiftBody, r.F);
      if (details) surfOut.push({ name: s.name, group: s.group, F: r.F, M: r.M, strips: det });
    }
    const bd = bodyDragForces(model.bodies, ctx);
    vAccum(F, bd.F); vAccum(M, bd.M);

    const gear = contactForces(model.contacts, pos, q, vel, w);
    vAccum(F, gear.F); vAccum(M, gear.M);

    // battery: self-consistent terminal voltage for the total bus power; pack temperature rate
    const Pav = model.avionicsPowerW || 0;
    const Preq = Pbus + Pav;
    let Vbus = VbusEst, Ibatt = Preq / VbusEst, Tdot = 0;
    if (batt) {
      const ocv = batt.packOCV(soc);
      const Rp = thermal ? batt.packRAt(soc, Tp) : batt.packR(soc);
      if (Rp > 1e-9 && ocv > 0) {
        const disc = ocv * ocv - 4 * Preq * Rp;
        Vbus = disc > 0 ? 0.5 * (ocv + Math.sqrt(disc)) : 0.5 * ocv;
        Ibatt = (ocv - Vbus) / Rp;
      } else { Vbus = Math.max(ocv, 1); Ibatt = Preq / Vbus; }
      if (thermal && batt.tempRate) Tdot = batt.tempRate(Tp, Ibatt, Tamb, soc);
    }
    const PbusTot = Vbus * Ibatt;   // = Preq unless the pack is beyond its maximum-power point

    return { pos, vel, q, w, F, M, hRot, wDot, Pbus: PbusTot, Preq, Ibatt, Vbus, soc, Tp, Tdot, rotorStates, rotorOut, surfOut,
      gear, airVelBody, vBody, windBody, wingLiftBody, alphaWing };
  }

  /** State derivative from a forces() result. */
  function derivFromForces(f) {
    const dx = new Float64Array(N);
    const aW = qRotate(f.q, vScale(f.F, 1 / m));
    dx[0] = f.vel[0]; dx[1] = f.vel[1]; dx[2] = f.vel[2];
    dx[3] = aW[0]; dx[4] = aW[1]; dx[5] = aW[2] + G0;
    const qd = qDerivative(f.q, f.w);
    dx[6] = qd[0]; dx[7] = qd[1]; dx[8] = qd[2]; dx[9] = qd[3];
    const Iw = m3MulV(I, f.w);
    const gyro = vCross(f.w, vAdd(Iw, f.hRot));
    const wd = m3MulV(Iinv, vSub(f.M, gyro));
    dx[10] = wd[0]; dx[11] = wd[1]; dx[12] = wd[2];
    for (let i = 0; i < nR; i++) dx[IR + i] = f.wDot[i];
    dx[IAH] = f.Ibatt / 3600;
    dx[IJ] = f.Pbus;
    dx[IT] = f.Tdot;
    return dx;
  }

  /**
   * RK4 right-hand side over one step [t0, t0 + dt]: the servo angles move linearly from servo0 to servo1
   * (rate = servoRate, may be null when nothing moves).
   */
  function derivFactory(servo0, servo1, servoRate, cmd, env, t0, dt, onStage) {
    const moving = servoRate !== null && servo0 !== servo1;
    return (t, x) => {
      let sv = servo1;
      if (moving) {
        const fr = dt > 0 ? clamp((t - t0) / dt, 0, 1) : 1;
        sv = new Float64Array(nS);
        for (let j = 0; j < nS; j++) sv[j] = servo0[j] + fr * (servo1[j] - servo0[j]);
      }
      const f = forces(x, sv, servoRate, cmd, env, false);
      if (onStage) onStage(f);
      return derivFromForces(f);
    };
  }

  function stepServos(servo, servoCmd, dt) {
    const out = new Float64Array(nS);
    for (let j = 0; j < nS; j++) {
      const s = model.servos[j];
      const tgt = clamp(servoCmd ? servoCmd[j] : s.init ?? 0, s.min, s.max);
      const tau = Math.max(s.tau ?? 0.03, 1e-4);
      let d = (tgt - servo[j]) * (1 - Math.exp(-dt / tau));
      const lim = (s.rate ?? 5) * dt;
      d = clamp(d, -lim, lim);
      out[j] = clamp(servo[j] + d, s.min, s.max);
    }
    return out;
  }

  const api = {
    model, nR, nS, N,
    /**
     * Initial state. battTempC (pack temperature, °C) defaults to NaN = "take the ambient env.tempC at the first
     * step/evaluate".
     */
    initialState({ pos = [0, 0, 0], vel = [0, 0, 0], q = [1, 0, 0, 0], omega = [0, 0, 0], rotorW, servo, battTempC = NaN } = {}) {
      return {
        t: 0, pos: [...pos], vel: [...vel], q: [...q], omega: [...omega],
        rotorW: rotorW ? Float64Array.from(rotorW) : new Float64Array(nR),
        servo: servo ? Float64Array.from(servo) : Float64Array.from(model.servos.map((s) => s.init ?? 0)),
        servoRate: new Float64Array(nS),
        usedAh: 0, usedJ: 0, battTempC,
      };
    },
    /** Height (NED z) at which the lowest gear contact touches the ground for attitude q. */
    restingZ(q = [1, 0, 0, 0]) {
      let maxZ = -Infinity;
      for (const c of model.contacts) maxZ = Math.max(maxZ, qRotate(q, c.pos)[2]);
      return isFinite(maxZ) ? -maxZ : 0;
    },
    step(state, cmd, env, dt) {
      const servo0 = state.servo;
      const servo = stepServos(servo0, cmd && cmd.servoCmd, dt);
      const servoRate = new Float64Array(nS);
      let moving = false;
      for (let j = 0; j < nS; j++) { servoRate[j] = (servo[j] - servo0[j]) / dt; if (servoRate[j] !== 0) moving = true; }
      const x0 = pack(state, env);
      let stageI = lastIbatt;
      const deriv = derivFactory(servo0, servo, moving ? servoRate : null, cmd, env, state.t, dt, (f) => { stageI = f.Ibatt; });
      const x1 = rk4Step(deriv, state.t, x0, dt);
      // battery current of the last RK4 stage (t + dt) for the next step's ESC duty-saturation voltage
      lastIbatt = stageI;
      const q = qNormalize([x1[6], x1[7], x1[8], x1[9]]);
      const rotorW = new Float64Array(nR);
      for (let i = 0; i < nR; i++) rotorW[i] = Math.max(0, x1[IR + i]);
      return {
        t: state.t + dt,
        pos: [x1[0], x1[1], x1[2]], vel: [x1[3], x1[4], x1[5]], q,
        omega: [x1[10], x1[11], x1[12]], rotorW, servo, servoRate,
        usedAh: x1[IAH], usedJ: x1[IJ], battTempC: x1[IT],
      };
    },
    /** Full evaluation for sensors/telemetry. */
    evaluate(state, cmd, env) {
      const x = pack(state, env);
      const sr = state.servoRate || null;
      const f = forces(x, state.servo, sr, cmd, env, true);
      const dx = derivFromForces(f);
      const specificForce = vScale(f.F, 1 / m); // all non-gravitational forces
      const V = vNorm(f.airVelBody);
      const alpha = Math.atan2(f.airVelBody[2], f.airVelBody[0]);
      const beta = V > 1e-3 ? Math.asin(clamp(f.airVelBody[1] / V, -1, 1)) : 0;
      // lift shares (world vertical, positive up)
      const wingLiftUp = -qRotate(f.q, f.wingLiftBody)[2];
      let rotorLiftUp = 0;
      for (const r of f.rotorOut) rotorLiftUp += -qRotate(f.q, r.F)[2];
      const batt = env.battery;
      const Imax = batt && batt.maxCurrent > 0 ? batt.maxCurrent : Infinity;
      return {
        Fbody: f.F, Mbody: f.M, specificForce,
        omegaDot: [dx[10], dx[11], dx[12]], vDotNED: [dx[3], dx[4], dx[5]],
        airVelBody: f.airVelBody, airspeed: V, alpha, beta,
        rotors: f.rotorOut, rotorStates: f.rotorStates, surfaces: f.surfOut, gear: f.gear,
        Pbus: f.Pbus, Ibatt: f.Ibatt, Vbatt: f.Vbus, soc: f.soc,
        // battery thermal state and current rating (exceedance is reported, not enforced)
        battTempC: f.Tp, battTempRate: f.Tdot, battImax: Imax, battIcell: batt && batt.P ? f.Ibatt / batt.P : f.Ibatt,
        battOverCurrent: Math.abs(f.Ibatt) > Imax, battCurrentRatio: Number.isFinite(Imax) ? Math.abs(f.Ibatt) / Imax : 0,
        battPowerLimited: f.Preq > f.Pbus + 1e-6,
        wingLift: wingLiftUp, rotorLift: rotorLiftUp, alphaWing: f.alphaWing,
        nz: -specificForce[2] / G0,
      };
    },
    /**
     * Actuator-only force/moment for control-effectiveness computation: rotor thrusts `T` acting along
     * their axes at servo positions `servo` (with reaction torque ratio kQ) plus all lifting surfaces at
     * those servo positions, at the current kinematic state. Returns { F, M } in body frame.
     */
    actuatorWrench(state, env, servo, T, kQ, rotorStates) {
      const q = state.q;
      const vBody = qRotateInv(q, state.vel);
      const windBody = qRotateInv(q, env.windNED || [0, 0, 0]);
      const F = [0, 0, 0], M = [0, 0, 0];
      for (let i = 0; i < nR; i++) {
        const r = model.rotors[i];
        const { axis, hub } = rotorAxisAndHub(r, servo);
        vAccum(F, axis, T[i]);
        vAccum(M, vCross(hub, axis), T[i]);
        vAccum(M, axis, -r.spin * kQ[i] * T[i]);
      }
      const washAt = rotorStates ? (p) => rotorWashVelocity(rotorStates, p) : undefined;
      let alphaWing = 0, sigmaWing = 0;
      if (wingRef) {
        const av = vSub(vBody, windBody);
        alphaWing = Math.atan2(av[2], av[0]) + (wingRef.incidence || 0) + (wingRef.tiltServo >= 0 ? servo[wingRef.tiltServo] : 0);
        sigmaWing = sigmoidBlend(alphaWing, wingRef.airfoil.alphaStall);
      }
      const ctx = { vBody, omega: state.omega, windBody, rho: env.rho, servoPos: servo, washAt, alphaWing, sigmaWing };
      for (const s of model.surfaces) {
        const r = surfaceForces(s, ctx);
        vAccum(F, r.F); vAccum(M, r.M);
      }
      return { F, M };
    },
    surfacesWrench(state, env, servo, rotorStates, surfaceIdx) {
      const q = state.q;
      const vBody = qRotateInv(q, state.vel);
      const windBody = qRotateInv(q, env.windNED || [0, 0, 0]);
      const washAt = rotorStates ? (p) => rotorWashVelocity(rotorStates, p) : undefined;
      let alphaWing = 0, sigmaWing = 0;
      if (wingRef) {
        const av = vSub(vBody, windBody);
        alphaWing = Math.atan2(av[2], av[0]) + (wingRef.incidence || 0) + (wingRef.tiltServo >= 0 ? servo[wingRef.tiltServo] : 0);
        sigmaWing = sigmoidBlend(alphaWing, wingRef.airfoil.alphaStall);
      }
      const ctx = { vBody, omega: state.omega, windBody, rho: env.rho, servoPos: servo, washAt, alphaWing, sigmaWing };
      const F = [0, 0, 0], M = [0, 0, 0];
      for (const k of surfaceIdx) {
        const r = surfaceForces(model.surfaces[k], ctx);
        vAccum(F, r.F); vAccum(M, r.M);
      }
      return { F, M };
    },
    setBatteryCurrentHint(I) { lastIbatt = I; },
    get lastIbatt() { return lastIbatt; },
  };
  return api;
}

export { G0, DEG };
