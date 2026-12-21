// Dynamics assembly: rigid-body 6-DOF + rotor speed states + battery state, integrated with RK4.
//
// Equations of motion (body origin at CG, FRD body axes, NED world):
//   m v̇_NED = R(q) F_b + m g e_z
//   I ω̇    = M_b − ω × (I ω + h_rot)            h_rot = Σ s_i J_i Ω_i a_i   (rotor gyroscopic coupling)
//   q̇      = ½ q ⊗ [0, ω]
//   J_i Ω̇_i = Q_motor,i − Q_aero,i               (BLDC motor driven by an RPM-governing ESC)
//   d(usedAh)/dt = I_batt / 3600,  d(usedJ)/dt = P_bus
// F_b, M_b collect: rotor thrust + in-plane H-force (+ moment arms), motor reaction torque −s Q_m a,
// lifting-surface strips (with rotor slipstream and wing downwash), parasitic drag bodies, and
// landing-gear contact. Servo positions (control surfaces / tilt mechanisms) are first-order lags with
// rate limits, advanced once per physics step outside the RK4 stages.
// Assumptions: rigid airframe, CG fixed (mass shift of tilting nacelles neglected), quasi-steady aero
// (no dynamic stall / unsteady wake), uniform-inflow rotor model, battery current from the previous
// step is used to evaluate terminal voltage (removes an algebraic loop; error O(dt)).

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

function sigmoidBlend(alpha, a0, M = 40) {
  const e1 = Math.exp(clamp(-M * (alpha - a0), -50, 50));
  const e2 = Math.exp(clamp(M * (alpha + a0), -50, 50));
  return (1 + e1 + e2) / ((1 + e1) * (1 + e2));
}

export function createPhysics(model) {
  for (const r of model.rotors) if (!r.table) r.table = buildRotorTable(r);
  const nR = model.rotors.length;
  const nS = model.servos.length;
  const IAH = IR + nR, IJ = IR + nR + 1, N = IR + nR + 2;
  const m = model.mass;
  const I = model.inertia, Iinv = model.inertiaInv;
  const wings = model.surfaces.filter((s) => s.group === 'wing');
  const wingRef = wings[0] || null;
  let lastIbatt = 0;

  function pack(s) {
    const x = new Float64Array(N);
    x.set(s.pos, IP); x.set(s.vel, IV); x.set(s.q, IQ); x.set(s.omega, IW);
    x.set(s.rotorW, IR);
    x[IAH] = s.usedAh; x[IJ] = s.usedJ;
    return x;
  }

  /** Core force/moment evaluation. Returns everything; `details` adds per-element info. */
  function forces(x, servo, cmd, env, details = false) {
    const pos = [x[0], x[1], x[2]], vel = [x[3], x[4], x[5]];
    const q = qNormalize([x[6], x[7], x[8], x[9]]);
    const w = [x[10], x[11], x[12]];
    const rho = env.rho;
    const vBody = qRotateInv(q, vel);
    const windBody = qRotateInv(q, env.windNED || [0, 0, 0]);
    const airVelBody = vSub(vBody, windBody); // CG velocity relative to air

    const batt = env.battery;
    const soc = batt ? batt.soc(x[IAH]) : 1;
    const Vbus = batt ? Math.max(1, batt.terminalVoltage(soc, lastIbatt)) : 25;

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
      const a = rotorAero(r, Om, vHub, axis, rho);
      const OmCmd = cmd ? cmd.rotorOmegaCmd[i] : 0;
      const esc = escGovernor(r, OmCmd, Om, Vbus, a.Q);
      const Im = motorCurrent(r.motor, esc.Vapplied, Om);
      const Qm = motorTorque(r.motor, Im, Om);
      let dOm = (Qm - a.Q) / r.J;
      if (Om <= 0 && dOm < 0) dOm = 0;
      wDot[i] = dOm;
      vAccum(F, a.F);
      vAccum(M, vCross(hub, a.F));
      vAccum(M, axis, -r.spin * Qm);          // motor reaction torque on the airframe
      vAccum(hRot, axis, r.spin * r.J * Om);
      const P = motorElectricalPower(Im, esc.Vapplied, r.escEff ?? 0.95);
      Pbus += P;
      rotorStates[i] = { hub, axis, R: r.R, vi: a.vi, wakeDir: a.wakeDir };
      if (details) rotorOut[i] = { T: a.T, Q: a.Q, Qm, Omega: Om, I: Im, Pbus: P, duty: esc.duty, axis, hub, vi: a.vi, F: a.F, Pmech: a.Pmech, H: a.Hvec };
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

    const Pav = model.avionicsPowerW || 0;
    const PbusTot = Pbus + Pav;
    const Ibatt = PbusTot / Vbus;

    return { pos, vel, q, w, F, M, hRot, wDot, Pbus: PbusTot, Ibatt, Vbus, soc, rotorStates, rotorOut, surfOut,
      gear, airVelBody, vBody, windBody, wingLiftBody, alphaWing };
  }

  function derivFactory(servo, cmd, env) {
    return (t, x) => {
      const f = forces(x, servo, cmd, env, false);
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
      return dx;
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
    initialState({ pos = [0, 0, 0], vel = [0, 0, 0], q = [1, 0, 0, 0], omega = [0, 0, 0], rotorW, servo } = {}) {
      return {
        t: 0, pos: [...pos], vel: [...vel], q: [...q], omega: [...omega],
        rotorW: rotorW ? Float64Array.from(rotorW) : new Float64Array(nR),
        servo: servo ? Float64Array.from(servo) : Float64Array.from(model.servos.map((s) => s.init ?? 0)),
        usedAh: 0, usedJ: 0,
      };
    },
    /** Height (NED z) at which the lowest gear contact touches the ground for attitude q. */
    restingZ(q = [1, 0, 0, 0]) {
      let maxZ = -Infinity;
      for (const c of model.contacts) maxZ = Math.max(maxZ, qRotate(q, c.pos)[2]);
      return isFinite(maxZ) ? -maxZ : 0;
    },
    step(state, cmd, env, dt) {
      const servo = stepServos(state.servo, cmd && cmd.servoCmd, dt);
      const x0 = pack(state);
      const x1 = rk4Step(derivFactory(servo, cmd, env), state.t, x0, dt);
      // battery current for next step's voltage evaluation
      const f = forces(x1, servo, cmd, env, false);
      lastIbatt = f.Ibatt;
      const q = qNormalize([x1[6], x1[7], x1[8], x1[9]]);
      const rotorW = new Float64Array(nR);
      for (let i = 0; i < nR; i++) rotorW[i] = Math.max(0, x1[IR + i]);
      return {
        t: state.t + dt,
        pos: [x1[0], x1[1], x1[2]], vel: [x1[3], x1[4], x1[5]], q,
        omega: [x1[10], x1[11], x1[12]], rotorW, servo,
        usedAh: x1[IAH], usedJ: x1[IJ],
      };
    },
    /** Full evaluation for sensors/telemetry. */
    evaluate(state, cmd, env) {
      const x = pack(state);
      const f = forces(x, state.servo, cmd, env, true);
      const dx = derivFactory(state.servo, cmd, env)(state.t, x);
      const specificForce = vScale(vSub(f.F, [0, 0, 0]), 1 / m); // all non-gravitational forces
      const V = vNorm(f.airVelBody);
      const alpha = Math.atan2(f.airVelBody[2], f.airVelBody[0]);
      const beta = V > 1e-3 ? Math.asin(clamp(f.airVelBody[1] / V, -1, 1)) : 0;
      // lift shares (world vertical, positive up)
      const wingLiftUp = -qRotate(f.q, f.wingLiftBody)[2];
      let rotorLiftUp = 0;
      for (const r of f.rotorOut) rotorLiftUp += -qRotate(f.q, r.F)[2];
      return {
        Fbody: f.F, Mbody: f.M, specificForce,
        omegaDot: [dx[10], dx[11], dx[12]], vDotNED: [dx[3], dx[4], dx[5]],
        airVelBody: f.airVelBody, airspeed: V, alpha, beta,
        rotors: f.rotorOut, rotorStates: f.rotorStates, surfaces: f.surfOut, gear: f.gear,
        Pbus: f.Pbus, Ibatt: f.Ibatt, Vbatt: f.Vbus, soc: f.soc,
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
