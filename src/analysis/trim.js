// Steady-state trim using the full plant model.
//
// trimAt() finds rotor thrusts and control-surface deflections that zero the net force and moment on the
// aircraft in steady, level, unaccelerated flight at airspeed V for a given transition state χ (tilt
// fraction) and fuselage pitch θ. It iterates: evaluate the complete physics (rotors at the RPM that gives
// the current thrust guess, slipstream on surfaces, drag bodies) → residual wrench incl. gravity →
// weighted-least-squares actuator correction with the same effectiveness matrix the controller uses.
// The electrical power reported is what the motor/ESC/battery model draws at that operating point,
// plus the avionics load.

import { G0, DEG, qFromEuler, qRotateInv, vAdd, clamp } from '../core/math.js';
import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { omegaForThrust, rotorAxisAndHub, rotorAero } from '../physics/rotor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { wlsAlloc } from '../control/allocator.js';
import { buildEffectivenessPlan, computeEffectiveness } from '../control/effectiveness.js';

export function makeTrimContext(model, envIn = {}) {
  const tempC = envIn.tempC ?? 15, elevation = envIn.elevation ?? 0;
  const atmo = atmosphereFromSurfaceTemp(tempC, elevation, envIn.heightAGL ?? 30);
  const physics = createPhysics(model);
  const battery = model.battery ? createBattery(model.battery, tempC) : null;
  const plan = buildEffectivenessPlan(model);
  const Vbus = battery ? battery.terminalVoltage(0.6, 0) : 22.2;
  const OmMax = model.rotors.map((r) => fullThrottleOmega(r, Vbus, atmo.rho));
  return { model, physics, battery, plan, rho: atmo.rho, tempC, env: { rho: atmo.rho, tempC, windNED: [0, 0, 0], battery, g: G0 }, OmMax, Vbus };
}

function tiltServoAngles(model, chi) {
  return Float64Array.from(model.servos.map((s) => {
    if (s.kind !== 'tilt') return 0;
    const h = s.hoverAngle ?? 0, c = s.cruiseAngle ?? h;
    return h + chi * (c - h);
  }));
}

/**
 * @param opts { V, chi, theta, mode: 'all'|'fw', iterations }
 * @returns { feasible, Pbus, thrust[], servo[], residualN, residualNm, alphaWing, ev, satRotor }
 */
export function trimAt(ctx, { V, chi = 0, theta = 0, mode = 'all', iterations = 8 }) {
  const { model, physics, env, plan } = ctx;
  const nR = model.rotors.length;
  const m = model.mass, W = m * G0;
  const q = qFromEuler(0, theta, 0);
  const servo = tiltServoAngles(model, chi);
  // rotor availability
  const allowed = model.rotors.map((r) => {
    if (mode === 'fw') return r.fwMode !== 'off';
    if (model.vtolType === 'standard' && r.role === 'cruise') return V > 1; // pusher used only when moving
    return true;
  });
  const surfCols = [];
  model.servos.forEach((s, j) => { if (s.kind === 'surface' && s.allocate !== false) surfCols.push(j); });

  // initial thrust guess: share weight minus nothing among allowed rotors
  const T = new Float64Array(nR);
  const nAllowed = allowed.filter(Boolean).length || 1;
  for (let i = 0; i < nR; i++) T[i] = allowed[i] ? (mode === 'fw' ? 0.1 * W / nAllowed : W / nAllowed) : 0;

  const state = physics.initialState({ pos: [0, 0, -30], vel: [V, 0, 0], q });
  let ev, residual = [0, 0, 0, 0, 0, 0], Tmax = new Float64Array(nR);
  const Lref = Math.max(0.3, 0.25 * (model.ref?.b || 2));
  const sr = [1 / W, 1 / W, 1 / W, 1 / (W * Lref), 1 / (W * Lref), 1 / (W * Lref)];
  for (let it = 0; it < iterations; it++) {
    // RPM for each thrust at this inflow
    const airVel = qRotateInv(q, [V, 0, 0]);
    for (let i = 0; i < nR; i++) {
      const r = model.rotors[i];
      const { axis } = rotorAxisAndHub(r, servo);
      Tmax[i] = allowed[i] ? Math.max(0, rotorAero(r, ctx.OmMax[i], airVel, axis, ctx.rho).T) : 0;
      state.rotorW[i] = T[i] > 1e-3 ? omegaForThrust(r, Math.min(T[i], Tmax[i]), airVel, axis, ctx.rho, ctx.OmMax[i]) : 0;
    }
    state.servo = Float64Array.from(servo);
    const cmd = { rotorOmegaCmd: Float64Array.from(state.rotorW), servoCmd: Float64Array.from(servo) };
    ev = physics.evaluate(state, cmd, env);
    const Fg = qRotateInv(q, [0, 0, W]);
    const F = vAdd(ev.Fbody, Fg);
    residual = [F[0], F[1], F[2], ev.Mbody[0], ev.Mbody[1], ev.Mbody[2]];
    // effectiveness at current point
    const kQ = ev.rotors.map((r, i) => (r.T > 0.3 ? r.Q / r.T : 0.02));
    const Tcur = ev.rotors.map((r) => r.T);
    const { B } = computeEffectiveness(model, physics, plan, state, env, servo, Tcur, kQ, ev.rotorStates, surfCols);
    const mCols = nR + surfCols.length;
    const sc = [];
    for (let i = 0; i < nR; i++) sc.push(Math.max(1, Tmax[i] || 10));
    surfCols.forEach((j) => { const s = model.servos[j]; sc.push(Math.max(1e-3, s.max - s.min)); });
    const Bn = B.map((row, r) => row.map((x, c) => x * sr[r] * sc[c]));
    const v = residual.map((x, r) => -x * sr[r]);
    const umin = [], umax = [], ud = new Array(mCols).fill(0), Wu = new Array(mCols).fill(1);
    for (let i = 0; i < nR; i++) { umin.push((0 - Tcur[i]) / sc[i]); umax.push(Math.max(0, Tmax[i] - Tcur[i]) / sc[i]); Wu[i] = 0.3; }
    surfCols.forEach((j, n) => { const s = model.servos[j]; umin.push((s.min - servo[j]) / sc[nR + n]); umax.push((s.max - servo[j]) / sc[nR + n]); ud[nR + n] = -servo[j] / sc[nR + n]; Wu[nR + n] = 0.2; });
    const res = wlsAlloc({ B: Bn, v, Wv: [10, 3, 10, 30, 30, 30], Wu, ud, umin, umax, gamma: 1e5, maxIter: 80 });
    for (let i = 0; i < nR; i++) T[i] = clamp(Tcur[i] + res.u[i] * sc[i], 0, Tmax[i]);
    surfCols.forEach((j, n) => { const s = model.servos[j]; servo[j] = clamp(servo[j] + res.u[nR + n] * sc[nR + n], s.min, s.max); });
  }
  const resN = Math.hypot(residual[0], residual[1], residual[2]);
  const resNm = Math.hypot(residual[3], residual[4], residual[5]);
  const satRotor = ev.rotors.some((r, i) => allowed[i] && Tmax[i] > 0 && r.T > 0.97 * Tmax[i]);
  const feasible = resN < 0.02 * W && resNm < 0.02 * W * Lref && !satRotor;
  return {
    feasible, Pbus: ev.Pbus, thrust: ev.rotors.map((r) => r.T), rpm: ev.rotors.map((r) => r.Omega * 60 / (2 * Math.PI)),
    servo: Array.from(servo), residualN: resN, residualNm: resNm, alphaWing: ev.alphaWing, theta, chi, V, mode,
    wingLift: ev.wingLift, rotorLift: ev.rotorLift, satRotor, rotorPower: ev.rotors.map((r) => r.Pbus),
  };
}

/** Hover trim (V = 0, level). */
export function trimHover(ctx) {
  const pitch0 = ctx.model.vtolType === 'tailsitter' ? 90 * DEG : 0;
  return trimAt(ctx, { V: 0, chi: 0, theta: pitch0, mode: 'all', iterations: 10 });
}

/**
 * Best (minimum-power) feasible trim at airspeed V, searching transition state and pitch.
 * Returns { best, candidates } where best.modeLabel ∈ 'hover'|'transition'|'fw'.
 */
export function bestTrimAt(ctx, V, opts = {}) {
  const model = ctx.model;
  const type = model.vtolType;
  const cands = [];
  const thetas = opts.thetas || [-4, -1, 2, 5, 8, 11].map((d) => d * DEG);
  if (type === 'tailsitter') {
    const tg = V < 3 ? [90] : [90, 75, 60, 45, 30, 20, 14, 10, 7, 4, 2, 0];
    for (const td of tg) {
      const isFw = td <= 20 && V > 8;
      cands.push(trimAt(ctx, { V, chi: 0, theta: td * DEG, mode: isFw ? 'fw' : 'all' }));
    }
  } else if (type === 'standard') {
    for (const th of thetas) cands.push(trimAt(ctx, { V, chi: 0, theta: th, mode: 'all' }));
    if (V > 8) for (const th of thetas) cands.push(trimAt(ctx, { V, chi: 1, theta: th, mode: 'fw' }));
  } else {
    const chis = V < 1 ? [0] : opts.chis || [0, 0.25, 0.5, 0.75, 0.9, 1];
    for (const chi of chis) for (const th of thetas) cands.push(trimAt(ctx, { V, chi, theta: th, mode: 'all' }));
    if (V > 8) for (const th of thetas) cands.push(trimAt(ctx, { V, chi: 1, theta: th, mode: 'fw' }));
  }
  const feas = cands.filter((c) => c.feasible);
  let best = null;
  for (const c of feas) if (!best || c.Pbus < best.Pbus) best = c;
  if (best) {
    best.modeLabel = best.mode === 'fw' ? 'fw' : V < 1 ? 'hover' : 'transition';
  }
  return { best, candidates: cands };
}
