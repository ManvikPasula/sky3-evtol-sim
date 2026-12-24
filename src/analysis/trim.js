// Steady-state trim using the full plant model (the same physics.evaluate() the simulator integrates).
//
// PROBLEM. Find rotor thrusts T_i, allocatable control-surface deflections δ_s, allocatable tilt-servo
// offsets around the transition schedule, and (optionally) the body attitude such that the net force
// and moment on the aircraft vanish in steady, unaccelerated flight with air-relative velocity V along
// world x (forward flight / head wind) or world y (side wind, hover station-keeping):
//
//     r(u) = [ F_body(u) + R(q)ᵀ m g e_z ;  M_body(u) ] = 0 ,   u = [T, δ_surf, δ_tilt, θ, φ, ψ_b]
//
// F, M come from physics.evaluate(): rotor BEMT tables at the RPM that produces T_i at the local
// inflow (omegaForThrust), slipstream-washed surface strips, drag bodies, stopped/folded rotor drag.
// The attitude is q = q(0, θ, 0) ⊗ q_x(φ) ⊗ q_z(ψ_b) (pitch, then roll about body x, then a rotation
// about body z — the latter is the "lean" axis of a nose-up tailsitter in a side wind).
//
// SOLVER. Damped Gauss–Newton with bounds and a trust region: each iteration linearises r(u) by finite
// differences of the COMPLETE residual (thrust targets, servos, attitude — this captures rotor slipstream on
// wing/tail, inflow-dependent H-forces/torque and wake/strip interactions that an effectiveness matrix
// misses; steps 5 % of static thrust and 2°, coarse on purpose because wakes crossing discrete surface strips
// make the residual non-smooth at sub-degree scale; stopped rotors are differentiated on their running branch)
// and solves the bounded weighted-least-squares step with the same active-set WLS the INDI allocator uses
// (Härkegård 2002), inside per-iteration move limits. Secondary objective (only active in redundant
// directions): thrust² weighted by 1/√A_i (→ equal disk loading ≈ minimum induced power), surfaces → 0,
// tilt → schedule, attitude → the requested starting value. Steps are accepted on a merit function
// γ‖r‖² + secondary cost (line search, then trust-region shrink); a few polish iterations after convergence.
// Before giving up on "no descent" (G14) the solver restarts with a fresh Jacobian of local (¼-size) FD steps and a
// longer trust-region / backtracking ladder, then a projected steepest-descent step on the merit's local model; the
// convergence and feasibility tolerances are unchanged. Multistart and branch rule: fwTrim (near stall) and the VTOL
// candidate families (bestTrimAt, powerCurve with continuation of every family along the speed grid) take the
// lowest-power feasible solution and report the distinct solutions found (branches).
// Converged when |ΣF| < 1e-3·W and |ΣM| < 1e-3·W·L_ref (W = weight, L_ref = max(0.3, b/4)).
//
// FEASIBILITY. converged (|ΣF| ≤ 3e-3·W, |ΣM| ≤ 3e-3·W·L_ref) AND every running rotor below 98 % of
// its full-throttle thrust at the local inflow AND every surface inside 98 % of its travel AND, in
// fixed-wing mode, the wing on the front side of its lift curve (dL/dα > 0 at the trim point: not stalled)
// AND rotor / electrical equilibrium (physics audit F03, below).
// Full-throttle thrust = thrust at the motor/prop torque equilibrium at duty 1 (propulsion.fullThrottleOmega)
// evaluated at the rotor's ACTUAL inflow (a fixed-pitch prop unloads with advance ratio, so it spins faster
// at full throttle in forward flight: +12 % rpm / +50 % thrust for the Osprey props at 17 m/s) and at the
// LOADED bus voltage of the trim point itself — the voltage of the plant's simultaneous pack/bus/ESC solve
// (physics.evaluate → propulsion.solveBus, the same solver the simulator integrates), iterated to a fixed point
// with the thrust limit. That is the limit the simulator's ESC (duty ≤ 1 at the loaded bus voltage) and the
// controller's allocator (_rotorLimits: inflow-dependent full-throttle rpm at the measured Vbatt) both apply.
// (The static, unloaded-bus limit used before was wrong in both directions: e.g. Osprey airplane mode at
// 26 m/s, static-rpm thrust −1.3 N vs 39.6 N.)
// ROTOR / ELECTRICAL EQUILIBRIUM (F03). Rotor speeds are set by thrust inversion and commanded at that speed, so
// the plant's ESC governor holds them with Q_motor = Q_aero whenever it is unsaturated; this is now CHECKED, not
// assumed: every running rotor must have |Ω̇|/Ω ≤ 1e-3 s⁻¹ (≤ 0.1 % speed drift in 1 s with frozen inputs) from the
// plant's own Ω̇; a stopped rotor is a unilateral constraint (the stop / ESC hold reacts any decelerating torque) and
// violates only if a windmilling torque would spin it up to > 1 % of its full-throttle speed within 1 s (thrust then
// < 1e-4 of its maximum: the "stopped" idealisation holds; smaller spin-up rates are reported, not failed). Electrically the point must be served without protection action (bus status
// 'ok': no load shedding, brownout or dissipated regeneration), within the continuous discharge rating, above the
// operating cutoff voltage, with a closed power balance (|residual| ≤ 1e-6 relative).
// STATUS. 'feasible'; 'infeasible' (statusReason names the binding item: either the converged point violates a
// limit — definite for this solution — or the solver stopped with a residual while an actuator / attitude / tilt
// bound or an electrical limit is active — strong local evidence, not a proof that no trim exists); 'not-converged'
// (no solution found and no bound active: a solver failure, NOT evidence of infeasibility). Normalised residuals
// (force / W, moment / (W·L_ref), rotor |Ω̇|/Ω, power-balance) and the violated constraints are returned.
// The tight force tolerance matters: cruise drag is only ≈ 8 % of W, so a 2 %·W residual (old code)
// let the minimum-power search pick candidates with up to 25 % less thrust than drag.
//
// MODES. 'all': every rotor may produce thrust (hover / transition); allocatable tilt servos may move
// ±20° around the scheduled angle (as the controller's MC/transition allocation does). 'fw': rotors with
// fwMode 'off' are stopped (folding props fold), transition tilts sit at their cruise angle, tilts are not
// allocated (controller FW mode). χ (0 = hover, 1 = cruise) sets the transition tilt schedule
// δ = δ_hover + χ(δ_cruise − δ_hover); for a tilt-wing the tilt rotates the wing (and its aero) with the
// rotors; for an Osprey the nacelles; a tailsitter has no tilt — its transition variable is body pitch.
//
// POWER. Electrical bus power from the motor/ESC model at the trim operating point plus avionics.
// Cost: ≈ 0.3–0.6 ms per Gauss–Newton iteration; a trim converges in 3–10 iterations.

import { G0, DEG, qFromEuler, qFromAxisAngle, qMul, qRotate, qRotateInv, clamp } from '../core/math.js';
import { createPhysics } from '../physics/model.js';
import { createBattery } from '../physics/battery.js';
import { omegaForThrust, rotorAxisAndHub, rotorAero } from '../physics/rotor.js';
import { fullThrottleOmega } from '../physics/propulsion.js';
import { kvToKt } from '../physics/motor.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import { wlsAlloc } from '../control/allocator.js';
import { rotorMirrorGroups, surfaceAuthority, buildEffectivenessPlan, parseFwDiffThrust, FW_POLICY } from '../control/effectiveness.js';

const TILT_TRIM_RANGE = 20 * DEG;   // allocatable tilt authority around the schedule ('all' mode)
const TOL_CONV = 1e-3, TOL_FEAS = 3e-3;
const TOL_ROTOR = 1e-3;    // running-rotor |Ω̇|/Ω (1/s): ≤ 0.1 % speed drift over 1 s with frozen inputs (F03)
const TOL_POWER = 1e-6;    // relative bus power-balance residual of the electrical solve
const TOL_STOPPED = 1e-2;  // stopped rotor spin-up Ω̇/Ω_max,static (1/s): < 1 % of full speed (< 1e-4 of max thrust) in 1 s
const ROTOR_SAT = 0.98, SURF_SAT = 0.98;
const MOVE_SERVO = 8 * DEG, MOVE_ATT = 5 * DEG, MOVE_THRUST = 0.35;   // per-iteration move limits (trust region; thrust × T_static)

/**
 * Trim context for one model and environment: physics instance, battery, rotor full-throttle speeds.
 * env: { tempC = 15, elevation = 0, heightAGL = 30, soc = 0.6, sag = true }
 * soc is the fraction of the DELIVERABLE charge left at tempC (battery.socDel; the value the simulator displays):
 * usedAh = (1 − soc)·C_del(tempC); the open-circuit voltage follows the conserved charge (battery.ocvQ, F19), the
 * pack temperature is tempC. sag = false is a what-if: the full-throttle limit is taken at the open-circuit voltage
 * (stiff bus) instead of the plant's loaded bus voltage; the plant itself still solves the real bus.
 */
export function makeTrimContext(model, envIn = {}) {
  const tempC = envIn.tempC ?? 15, elevation = envIn.elevation ?? 0;
  const atmo = atmosphereFromSurfaceTemp(tempC, elevation, envIn.heightAGL ?? 30);
  const physics = createPhysics(model);
  const battery = model.battery ? createBattery(model.battery, tempC) : null;
  const soc = envIn.soc ?? 0.6;
  const usedAh = battery ? (1 - soc) * battery.capacityAh : 0;
  const q = battery && battery.ocvQ;
  // open-circuit (unloaded) bus voltage and pack resistance at the conserved charge drawn (the plant's values)
  const Vbus = battery ? (q ? battery.ocvQ(usedAh) : battery.terminalVoltage(soc, 0)) : 22.2;
  const sag = envIn.sag !== false;
  const Rpack = battery && sag ? (q ? battery.packRQ(usedAh, tempC) : battery.packR(soc)) : 0;
  // static full-throttle speed at the unloaded bus: nominal thrust scale and the solver's first guess only
  const OmMax = model.rotors.map((r) => fullThrottleOmega(r, Vbus, atmo.rho));
  const W = model.mass * G0;
  const Lref = Math.max(0.3, 0.25 * (model.ref?.b || 2));
  const wing = model.surfaces.find((s) => s.group === 'wing') || null;
  const surfCols = [], tiltCols = [], transTilts = [];
  model.servos.forEach((s, j) => {
    if (s.kind === 'surface' && s.allocate !== false) surfCols.push(j);
    if (s.kind === 'tilt') {
      if (s.allocate) tiltCols.push(j);
      if (Math.abs((s.cruiseAngle ?? s.hoverAngle ?? 0) - (s.hoverAngle ?? 0)) > 1e-6) transTilts.push(j);
    }
  });
  const A = model.rotors.map((r) => Math.PI * r.R * r.R);
  return {
    model, physics, battery, rho: atmo.rho, tempC, soc, W, Lref, wing, surfCols, tiltCols, transTilts, A,
    usedAh, socEc: battery && battery.nominalAh ? 1 - usedAh / battery.nominalAh : soc, sag,
    env: { rho: atmo.rho, tempC, windNED: [0, 0, 0], battery, g: G0 }, OmMax, Vbus, Rpack,
  };
}

/** Loaded bus voltage at a CONSTANT bus power P: V = OCV − R·I with P = V·I (upper root); OCV without a pack model.
 *  Equals the plant's bus solve (physics.evaluate().Vbatt) at an unsaturated point, where the governor ESC loads draw
 *  constant power; kept for analyses that need the voltage without an evaluation. trimAt uses the plant's value. */
export function saggedBusVoltage(ctx, P) {
  const E = ctx.Vbus, R = ctx.Rpack || 0;
  if (!(R > 0) || !(P > 0)) return E;
  const disc = E * E - 4 * R * P;
  return disc > 0 ? 0.5 * (E + Math.sqrt(disc)) : 0.5 * E;   // beyond the maximum-power point: V = E/2
}

/**
 * Full-throttle rotor speed at bus voltage Vbus and hub inflow (vRel, axis): the root of
 * Kt·(min((V − ΩKt)/Rm, Imax) − I0) = Q_aero(Ω) — the same equation as propulsion.fullThrottleOmega (which
 * bisects 40 times), solved by a bracketed secant from `guess` (4–6 rotor evaluations; |ΔΩ| < 1e-7·V/Kt).
 * f is strictly decreasing (motor torque falls, prop torque rises with Ω), so the root is unique.
 */
export function fullThrottleOmegaAt(rotor, Vbus, rho, vRel, axis, guess) {
  const mo = rotor.motor, Kt = kvToKt(mo.Kv), Rm = mo.Rm, I0 = mo.I0 ?? 0, Imax = mo.Imax ?? 1e9;
  const f = (Om) => Kt * (Math.min((Vbus - Om * Kt) / Rm, Imax) - I0) - rotorAero(rotor, Om, vRel, axis, rho).Q;
  const top = Vbus / Kt, tol = 1e-7 * top;
  let lo = 0, hi = top, flo = NaN, fhi = NaN;
  let x0 = guess > 0 && guess < top ? guess : 0.7 * top;
  let f0 = f(x0);
  if (f0 > 0) { lo = x0; flo = f0; } else { hi = x0; fhi = f0; }
  let x1 = clamp(x0 * (f0 > 0 ? 1.02 : 0.98), lo, hi);
  for (let it = 0; it < 40; it++) {
    const f1 = f(x1);
    if (f1 > 0) { if (x1 >= lo) { lo = x1; flo = f1; } } else if (x1 <= hi) { hi = x1; fhi = f1; }
    if (Math.abs(x1 - x0) < tol || hi - lo < tol) return x1;
    let xn = f1 !== f0 ? x1 - (f1 * (x1 - x0)) / (f1 - f0) : NaN;
    if (!(xn > lo && xn < hi)) xn = Number.isFinite(flo) && Number.isFinite(fhi) ? lo - (flo * (hi - lo)) / (fhi - flo) : 0.5 * (lo + hi);
    if (!(xn > lo && xn < hi)) xn = 0.5 * (lo + hi);
    x0 = x1; f0 = f1; x1 = xn;
  }
  return 0.5 * (lo + hi);
}

/** Scheduled servo positions at transition state χ (tilts interpolate hover→cruise, surfaces 0). */
export function scheduledServos(model, chi) {
  return Float64Array.from(model.servos.map((s) => {
    if (s.kind !== 'tilt') return 0;
    const h = s.hoverAngle ?? 0, c = s.cruiseAngle ?? h;
    return h + chi * (c - h);
  }));
}

function attitudeQ(a) {
  let q = qFromEuler(0, a[0], 0);
  if (a[1]) q = qMul(q, qFromAxisAngle([1, 0, 0], a[1]));
  if (a[2]) q = qMul(q, qFromAxisAngle([0, 0, 1], a[2]));
  return q;
}

/**
 * Default pitch range by mode/type (rad). Tailsitter hover/transition: −10° … 90° + lean limit, i.e. the
 * nose may lean BACK past vertical by the controller's multicopter tilt limit (control.tiltMaxDeg, default
 * 30° → 120°): a wind on the back (upper surface) of a nose-up tailsitter, an aft CG or a deceleration needs
 * θ > 90°. (The old bound of 100° stopped the search ≈ 10° past vertical.)
 */
function defaultThetaRange(model, mode) {
  if (model.vtolType === 'tailsitter') return mode === 'fw' ? [-8 * DEG, 20 * DEG] : [-10 * DEG, (90 + (model.control?.tiltMaxDeg ?? 30)) * DEG];
  return mode === 'fw' ? [-8 * DEG, 16 * DEG] : [-15 * DEG, 25 * DEG];
}

/** Rotors that may produce thrust in a mode. */
function allowedRotors(model, mode) {
  return model.rotors.map((r) => (mode === 'fw' ? r.fwMode !== 'off' : true));
}

/**
 * Evaluate the complete residual at attitude a, thrust targets T and servo positions.
 * Returns { r[6], rN, rM, ev, state, Tmax[], q }. light: ev holds only Fbody / Mbody (physics.wrench, the same values
 * without evaluate()'s detail records; for the Jacobian columns, which read r alone).
 */
function evalPoint(ctx, S, a, T, servo, light = false) {
  const { model, physics, env } = ctx;
  const q = attitudeQ(a);
  const st = S.state;
  st.q = q; st.vel = S.velNED; st.servo = servo;
  const airVel = qRotateInv(q, S.velNED);
  const nR = model.rotors.length;
  const Tmax = S.TmaxBuf;
  for (let i = 0; i < nR; i++) {
    const r = model.rotors[i];
    const { axis } = rotorAxisAndHub(r, servo);
    // full-throttle speed at this rotor's inflow and the loaded bus voltage (cached: the thrust columns of
    // the Jacobian change neither attitude nor servos)
    let Om = 0;
    if (S.allowed[i]) {
      const c = S.omCache[i];
      if (c.V === S.Vbus && c.a0 === axis[0] && c.a1 === axis[1] && c.a2 === axis[2] && c.v0 === airVel[0] && c.v1 === airVel[1] && c.v2 === airVel[2]) Om = c.om;
      else {
        Om = fullThrottleOmegaAt(r, S.Vbus, ctx.rho, airVel, axis, c.om > 0 ? c.om : ctx.OmMax[i]);
        c.V = S.Vbus; c.a0 = axis[0]; c.a1 = axis[1]; c.a2 = axis[2]; c.v0 = airVel[0]; c.v1 = airVel[1]; c.v2 = airVel[2]; c.om = Om;
      }
    }
    S.OmMaxBuf[i] = Om;
    Tmax[i] = S.allowed[i] ? Math.max(0, rotorAero(r, Om, airVel, axis, ctx.rho).T) : 0;
    const Ti = Math.min(T[i], Tmax[i]);
    st.rotorW[i] = Ti > 1e-3 ? omegaForThrust(r, Ti, airVel, axis, ctx.rho, Om) : 0;
  }
  S.cmd.rotorOmegaCmd = st.rotorW; S.cmd.servoCmd = servo;
  const ev = light && physics.wrench ? physics.wrench(st, S.cmd, env) : physics.evaluate(st, S.cmd, env);
  const Fg = qRotateInv(q, [0, 0, ctx.W]);
  const r = [ev.Fbody[0] + Fg[0], ev.Fbody[1] + Fg[1], ev.Fbody[2] + Fg[2], ev.Mbody[0], ev.Mbody[1], ev.Mbody[2]];
  const rN = Math.hypot(r[0], r[1], r[2]), rM = Math.hypot(r[3], r[4], r[5]);
  return { r, rN, rM, ev, q, Tmax: Float64Array.from(Tmax), OmMax: Float64Array.from(S.OmMaxBuf), Vbus: S.Vbus, J: Math.hypot(rN / ctx.W, rM / (ctx.W * ctx.Lref)) };
}

/**
 * Trim at one flight condition.
 * @param opts {
 *   V            airspeed (m/s), air-relative velocity along world x (airDir 'x'), y ('y') or −x ('-x': the
 *                relative wind comes from behind — a nose-up tailsitter then has the wind on its back)
 *   chi          transition state (tilt schedule), 0 … 1
 *   mode         'all' | 'fw'
 *   theta, phi, psiB   starting / preferred attitude (rad); tailsitter hover default θ = 90°
 *   freeTheta (true), freePhi (false), freePsiB (false)   which attitude angles are trim unknowns
 *   thetaRange, phiRange, psiBRange   bounds (rad)
 *   tiltRange    allocatable tilt authority around the schedule (rad, default 20°; 'fw' mode: none)
 *   iterations   max Gauss–Newton iterations (default 18)
 *   warm         { T, servo, att } previous solution to start from
 *   fwDiffThrust ('fw' mode) wing-borne effector policy, default model.control.fwDiffThrust ('auto'); see fwPolicyFor
 *   diffMode     ('fw' mode) 'locked' | 'free' overrides the policy's decision for the mirror pairs' differential thrust
 *   rotorsOut    ('fw' mode) indices of failed rotors (stopped: thrust 0, stopped-rotor drag) — motor-out trim
 * }
 * @returns { feasible, converged, Pbus, thrust[], rpm[], servo[], theta, phi, psiB, residualN, residualNm,
 *   alphaWing, wingLift, rotorLift, satRotor, satSurface, stalled, rotorPower[], dragN, propPowerW, Tmax[],
 *   thrustMargin, iterations, V, chi, mode }
 */
export function trimAt(ctx, opts = {}) {
  const { model, physics, W, Lref } = ctx;
  const V = opts.V ?? 0, chi = opts.chi ?? 0, mode = opts.mode ?? 'all';
  const nR = model.rotors.length;
  const tailsitter = model.vtolType === 'tailsitter';
  const velNED = opts.airDir === 'y' ? [0, V, 0] : opts.airDir === '-x' ? [-V, 0, 0] : [V, 0, 0];
  const th0 = opts.theta ?? (tailsitter && mode !== 'fw' ? 90 * DEG : 0);
  const pref = [th0, opts.phi ?? 0, opts.psiB ?? 0];
  const free = [opts.freeTheta !== false, !!opts.freePhi, !!opts.freePsiB];
  const ranges = [opts.thetaRange || defaultThetaRange(model, mode), opts.phiRange || [-35 * DEG, 35 * DEG], opts.psiBRange || [-35 * DEG, 35 * DEG]];
  const freeIdx = [0, 1, 2].filter((k) => free[k]);
  const allowed = allowedRotors(model, mode);
  if (mode === 'fw' && opts.rotorsOut) for (const i of opts.rotorsOut) allowed[i] = false;
  const fwp = mode === 'fw' ? fwPolicyFor(ctx, opts, allowed) : null;   // cruise effector policy (mirror pairs)
  const sched = scheduledServos(model, mode === 'fw' ? 1 : chi);
  const tiltCols = mode === 'fw' ? [] : ctx.tiltCols;
  const tiltR = opts.tiltRange ?? TILT_TRIM_RANGE;
  const servoCols = [...ctx.surfCols, ...tiltCols];
  const nS = servoCols.length, nA = freeIdx.length, mCols = nR + nS + nA;

  // initial point
  const att = opts.warm?.att ? opts.warm.att.slice() : pref.slice();
  for (const k of [0, 1, 2]) att[k] = clamp(att[k], ranges[k][0], ranges[k][1]);
  const servo = Float64Array.from(sched);
  if (opts.warm?.servo) for (const j of servoCols) servo[j] = opts.warm.servo[j];
  for (const j of tiltCols) servo[j] = clamp(servo[j], Math.max(model.servos[j].min, sched[j] - tiltR), Math.min(model.servos[j].max, sched[j] + tiltR));
  const T = new Float64Array(nR);
  if (opts.warm?.T) for (let i = 0; i < nR; i++) T[i] = allowed[i] ? opts.warm.T[i] : 0;
  // a pair whose differential is locked starts (and stays) symmetric
  if (fwp && fwp.forced === 'locked') for (const [i, j] of fwp.pairs) T[i] = T[j] = 0.5 * (T[i] + T[j]);

  const state = physics.initialState({ pos: [0, 0, -30], vel: velNED, q: attitudeQ(att) });
  state.usedAh = ctx.usedAh;
  const S = {
    state, velNED, allowed, cmd: {}, TmaxBuf: new Float64Array(nR), OmMaxBuf: new Float64Array(nR),
    omCache: model.rotors.map(() => ({ V: NaN, om: 0 })),
    Vbus: opts.warm?.Vbus > 0 ? opts.warm.Vbus : ctx.Vbus,   // loaded bus voltage, updated from the trim's own current
  };

  // fixed scalings
  const sr = [1 / W, 1 / W, 1 / W, 1 / (W * Lref), 1 / (W * Lref), 1 / (W * Lref)];
  const Tnom = model.rotors.map((r, i) => Math.max(1, Math.max(0, rotorAero(r, ctx.OmMax[i], [0, 0, 0], r.axis, ctx.rho).T)));
  let cw = 0;
  for (let i = 0; i < nR; i++) cw += Tnom[i] / Math.sqrt(ctx.A[i]);
  cw = (0.1 * nR) / cw;
  const WuT = Tnom.map((t, i) => cw * t / Math.sqrt(ctx.A[i]));
  const sc = new Array(mCols), Wu = new Array(mCols);
  for (let i = 0; i < nR; i++) { sc[i] = Tnom[i]; Wu[i] = WuT[i]; }
  servoCols.forEach((j, n) => {
    const s = model.servos[j];
    sc[nR + n] = s.kind === 'tilt' ? 0.5 : Math.max(1e-3, s.max - s.min);
    Wu[nR + n] = s.kind === 'tilt' ? 0.3 : 1.0;   // surfaces: trim moments, not lift devices
  });
  freeIdx.forEach((k, n) => { sc[nR + nS + n] = 0.3; Wu[nR + nS + n] = 0.05; });
  const Wv = [1, 1, 1, 3, 3, 3];   // moments first: keeps the path symmetric/balanced while forces converge
  // FD steps are deliberately coarse (2°, 5 % of static thrust): rotor wakes sweep across discrete wing/tail
  // strips, so the local derivative is noisy at the sub-degree scale; a secant over a few degrees gives the
  // smoothed Jacobian Newton needs (and keeps left/right columns consistent for symmetric aircraft).
  const eps = 2 * DEG;

  // Merit = the nonlinear version of the WLS objective: γ‖r_scaled‖² + ‖Wu (u − u_pref)‖². Line search on
  // the merit (not on ‖r‖ alone) lets the iteration also walk along the null space of a redundant
  // actuator set towards the preferred solution (e.g. back to symmetric thrust), and avoids accepting
  // steps that zero the residual by drifting into an asymmetric, power-wasting corner.
  const GAMMA = 1e6;
  const prefCost = (Tv, sv, a) => {
    let c = 0;
    for (let i = 0; i < nR; i++) c += (Wu[i] * Math.min(Tv[i], 1e9) / sc[i]) ** 2;
    servoCols.forEach((j, n) => { const tgt = model.servos[j].kind === 'tilt' ? sched[j] : 0; c += (Wu[nR + n] * (sv[j] - tgt) / sc[nR + n]) ** 2; });
    freeIdx.forEach((k, n) => { c += (Wu[nR + nS + n] * (a[k] - pref[k]) / sc[nR + nS + n]) ** 2; });
    return c;
  };
  const merit = (p, Tv, sv, a) => { p.pc = prefCost(Tv, sv, a); return GAMMA * p.J * p.J + p.pc; };
  // converged within the solver tolerance (both residual norms)
  const isConv = (p) => p.rN < TOL_CONV * W && p.rM < TOL_CONV * W * Lref;
  let cur = evalPoint(ctx, S, att, T, servo);
  // loaded bus voltage of the current point from the plant's simultaneous pack/bus/ESC solve → the full-throttle
  // limit the ESC/controller see (re-evaluated after every accepted step; the residual changes only where a rotor is
  // clipped at the new limit). sag = false (what-if): the limit stays at the open-circuit voltage.
  const updateSag = (tolFrac) => {
    if (ctx.sag === false) return false;
    const Vn = Number.isFinite(cur.ev.Vbatt) ? cur.ev.Vbatt : saggedBusVoltage(ctx, cur.ev.Pbus);
    if (Math.abs(Vn - S.Vbus) <= tolFrac * ctx.Vbus) return false;
    const sm = cur.stalledMerit;
    S.Vbus = Vn;
    cur = evalPoint(ctx, S, att, T, servo);
    cur.stalledMerit = sm;
    return true;
  };
  updateSag(1e-3);
  cur.M = merit(cur, T, servo, att);
  let it = 0, polish = 0, trust = 1, restarts = 0, sdSteps = 0;
  const maxIt = opts.iterations ?? 18;
  // Finite-difference Jacobian of the COMPLETE residual (thrust targets, servos, attitude) at the current point, in the
  // scaled variables of the WLS step. fine = 1: the deliberately coarse secant (2°, 5 % of static thrust; smooths rotor
  // wakes sweeping over discrete wing/tail strips and flap-dependent stall). fine < 1: the same columns with steps × fine
  // (a local slope), used for a fresh-Jacobian restart when the coarse secant gives no descent.
  const jacobian = (fine) => {
    const Tcur = new Float64Array(nR);
    for (let i = 0; i < nR; i++) Tcur[i] = allowed[i] ? Math.min(T[i], cur.Tmax[i]) : 0;
    const B = [[], [], [], [], [], []];
    const pushCol = (p, h) => { for (let row = 0; row < 6; row++) B[row].push((p.r[row] - cur.r[row]) / h); };
    const ea = eps * fine;
    for (let i = 0; i < nR; i++) {
      if (!allowed[i]) { for (let row = 0; row < 6; row++) B[row].push(0); continue; }
      const h = Math.max(0.5, 0.05 * Tnom[i]) * fine;
      if (Tcur[i] < 2 * h) {
        // stopped / nearly stopped rotor: spinning up removes the stopped-blade (or folded) drag in a jump,
        // so the slope is taken on the running branch between T = h and 3h
        const Ta = Float64Array.from(Tcur), Tb = Float64Array.from(Tcur);
        Ta[i] = h; Tb[i] = 3 * h;
        const pa = evalPoint(ctx, S, att, Ta, servo, true), pb = evalPoint(ctx, S, att, Tb, servo, true);
        for (let row = 0; row < 6; row++) B[row].push((pb.r[row] - pa.r[row]) / (2 * h));
        continue;
      }
      const hh = Tcur[i] + h > cur.Tmax[i] ? -h : h;
      const T2 = Float64Array.from(Tcur); T2[i] += hh;
      pushCol(evalPoint(ctx, S, att, T2, servo, true), hh);
    }
    for (const j of servoCols) {
      const s = model.servos[j];
      const h = servo[j] + ea > s.max ? -ea : ea;
      const sv2 = Float64Array.from(servo); sv2[j] += h;
      pushCol(evalPoint(ctx, S, att, Tcur, sv2, true), h);
    }
    for (const k of freeIdx) {
      const h = att[k] + ea > ranges[k][1] ? -ea : ea;
      const a2 = att.slice(); a2[k] += h;
      pushCol(evalPoint(ctx, S, a2, Tcur, servo, true), h);
    }
    // cruise policy: a mirror pair's columns become its COLLECTIVE (T_i, T_j both +1 N; at index i) and DIFFERENTIAL
    // (T_i +1 N, T_j −1 N; at index j). With weights √2·Wu and preferences −T̄, −ΔT/2 this is the same problem as the two
    // individual columns; the policy then only decides whether the differential column may move (fwStep below).
    const diffFree = fwp ? fwDiffFree(ctx, fwp, S, cur, servo) : true;
    if (fwp) for (const [i, j] of fwp.pairs) for (let row = 0; row < 6; row++) { const a = B[row][i], b = B[row][j]; B[row][i] = a + b; B[row][j] = a - b; }
    return { Tcur, diffFree, Bn: B.map((row, r) => row.map((x, c) => x * sr[r] * sc[c])), v: cur.r.map((x, r) => -x * sr[r]) };
  };
  // Bounds of the scaled step inside the trust region k (move limits × k) and the preferred-value offsets ud.
  // freezeT: the first cold-start step moves thrust (and allocatable tilts) only, with an unlimited thrust move.
  const stepBounds = (Jc, k, freeze, freezeT) => {
    const { Tcur, diffFree } = Jc;
    const umin = new Array(mCols), umax = new Array(mCols), ud = new Array(mCols);
    const moveT = freezeT ? Infinity : MOVE_THRUST * k;
    for (let i = 0; i < nR; i++) {
      if (!allowed[i]) { umin[i] = umax[i] = ud[i] = 0; continue; }
      umin[i] = Math.max(-Tcur[i], -moveT * Tnom[i]) / sc[i];
      umax[i] = Math.max(umin[i], Math.min(cur.Tmax[i] - Tcur[i], moveT * Tnom[i]) / sc[i]);
      ud[i] = -Tcur[i] / sc[i];
    }
    if (fwp) {
      for (const [i, j] of fwp.pairs) {
        const s0 = sc[i], mv = moveT * Tnom[i];
        umin[i] = Math.max(-Tcur[i], -Tcur[j], -mv) / s0;
        umax[i] = Math.max(umin[i], Math.min(cur.Tmax[i] - Tcur[i], cur.Tmax[j] - Tcur[j], mv) / s0);
        ud[i] = -0.5 * (Tcur[i] + Tcur[j]) / s0;
        if (diffFree) {
          const hp = Math.min(0.5 * mv, cur.Tmax[i] - Tcur[i], Tcur[j]), hm = Math.min(0.5 * mv, Tcur[i], cur.Tmax[j] - Tcur[j]);
          umin[j] = -Math.max(0, hm) / s0; umax[j] = Math.max(0, hp) / s0;
          ud[j] = -0.5 * (Tcur[i] - Tcur[j]) / s0;
        } else umin[j] = umax[j] = ud[j] = 0;
      }
    }
    servoCols.forEach((j, n) => {
      const s = model.servos[j];
      let lo = s.min, hi = s.max, target = 0;
      if (s.kind === 'tilt') { lo = Math.max(lo, sched[j] - tiltR); hi = Math.min(hi, sched[j] + tiltR); target = sched[j]; }
      lo = Math.max(lo, servo[j] - MOVE_SERVO * k); hi = Math.min(hi, servo[j] + MOVE_SERVO * k);
      if (freeze && s.kind !== 'tilt') lo = hi = servo[j];
      umin[nR + n] = (lo - servo[j]) / sc[nR + n];
      umax[nR + n] = Math.max(umin[nR + n], (hi - servo[j]) / sc[nR + n]);
      ud[nR + n] = (target - servo[j]) / sc[nR + n];
    });
    freeIdx.forEach((kk, n) => {
      const c = nR + nS + n;
      let lo = Math.max(ranges[kk][0], att[kk] - MOVE_ATT * k), hi = Math.min(ranges[kk][1], att[kk] + MOVE_ATT * k);
      if (freeze) lo = hi = att[kk];
      umin[c] = (lo - att[kk]) / sc[c];
      umax[c] = Math.max(umin[c], (hi - att[kk]) / sc[c]);
      ud[c] = (pref[kk] - att[kk]) / sc[c];
    });
    return { umin, umax, ud };
  };
  const WuS = fwp && fwp.pairs.length ? Wu.slice() : Wu;
  if (WuS !== Wu) for (const [i, j] of fwp.pairs) { WuS[i] = Math.SQRT2 * Wu[i]; WuS[j] = Math.SQRT2 * Wu[j]; }
  // bounded weighted-least-squares Gauss–Newton step (scaled; pair columns transformed back to rotor thrusts)
  const gnStep = (Jc, bd) => {
    const res = wlsAlloc({ B: Jc.Bn, v: Jc.v, Wv, Wu: WuS, ud: bd.ud, umin: bd.umin, umax: bd.umax, gamma: GAMMA, maxIter: 100 });
    const u = res.u.slice();
    if (fwp) for (const [i, j] of fwp.pairs) { const c = u[i], d = u[j]; u[i] = c + d; u[j] = c - d; }
    return u;
  };
  // Projected steepest-descent direction of the merit's local model (γ‖Wv(B u − v)‖² + ‖Wu(u − ud)‖², i.e. the WLS
  // objective) inside the bounds, scaled to the largest step the bounds allow: the fallback when the Gauss–Newton step
  // (which may point along a direction the noisy Jacobian gets wrong) finds no descent.
  const sdStep = (Jc, bd) => {
    const g = new Array(mCols).fill(0);
    for (let c = 0; c < mCols; c++) {
      let s = 0;
      for (let r = 0; r < 6; r++) s += Jc.Bn[r][c] * Wv[r] * Wv[r] * Jc.v[r];
      g[c] = -2 * GAMMA * s - 2 * WuS[c] * WuS[c] * bd.ud[c];
    }
    let t = Infinity;
    for (let c = 0; c < mCols; c++) {
      const d = -g[c];
      if (d > 1e-15) t = Math.min(t, bd.umax[c] / d);
      else if (d < -1e-15) t = Math.min(t, bd.umin[c] / d);
    }
    if (!Number.isFinite(t) || !(t > 0)) return null;
    const u = g.map((x) => -x * t);
    if (fwp) for (const [i, j] of fwp.pairs) { const c = u[i], d = u[j]; u[i] = c + d; u[j] = c - d; }
    return u;
  };
  // backtracking along a scaled step u from the current point, accepted on merit decrease (Armijo-free: the merit is
  // non-smooth at wake/strip and stall kinks, any decrease is progress); nLs halvings
  const lineSearch = (Jc, u, k, nLs) => {
    let alpha = 1;
    for (let ls = 0; ls < nLs; ls++, alpha *= 0.5) {
      const T2 = new Float64Array(nR), sv2 = Float64Array.from(servo), a2 = att.slice();
      for (let i = 0; i < nR; i++) T2[i] = allowed[i] ? Math.max(0, Jc.Tcur[i] + alpha * u[i] * sc[i]) : 0;
      servoCols.forEach((j, n) => { const s = model.servos[j]; sv2[j] = clamp(servo[j] + alpha * u[nR + n] * sc[nR + n], s.min, s.max); });
      freeIdx.forEach((kk, n) => { a2[kk] = clamp(att[kk] + alpha * u[nR + nS + n] * sc[nR + nS + n], ranges[kk][0], ranges[kk][1]); });
      const p = evalPoint(ctx, S, a2, T2, sv2);
      p.M = merit(p, T2, sv2, a2);
      if (p.M < cur.M) return { p, T2, sv2, a2, k: k * alpha };
    }
    return null;
  };
  for (; it < maxIt; it++) {
    if (cur.rN < TOL_CONV * W && cur.rM < TOL_CONV * W * Lref) {
      if (polish >= (opts.polish ?? 3) || cur.stalledMerit) break;
      polish++;
    }
    // Trust region: move limits keep each Gauss–Newton step inside the region where the linearisation holds
    // (surface stall, rotor wakes sweeping over wing/tail strips); when no descent is found along the WLS
    // step, the limits are halved and the bounded WLS is re-solved with the same Jacobian. On the first
    // cold-start iteration only thrust and allocatable tilts move (rotors carry the weight first, then
    // surfaces/attitude refine), which avoids saturating surfaces from a T = 0 start.
    // (The frozen first step used to keep an unlimited thrust move on every trust-region retry, so all four
    // retries solved the same subproblem; when its step failed the line search the trim aborted at
    // iteration 0 with the rotors stopped — 82 of 238 cold fixed-wing starts at 10–26 m/s, both starts for
    // the Osprey at 12–13 m/s. Now the thrust move shrinks on retries and a frozen step without descent
    // falls through to a normal, unfrozen iteration.)
    const freeze = it === 0 && !opts.warm;
    let Jc = jacobian(1);
    let next = null;
    for (let tr = 0; tr < 4 && !next; tr++) {
      const k = trust * (tr === 0 ? 1 : 0.5 ** tr);
      next = lineSearch(Jc, gnStep(Jc, stepBounds(Jc, k, freeze, freeze && tr === 0)), k, 2);
    }
    // Restarts before giving up (physics audit G14): the coarse secant Jacobian can point uphill where a wake edge, a
    // flap-dependent stall break or a stopped-rotor branch lies inside one FD step, and the solver used to stop there
    // ("no descent") at a residual well above tolerance — the P(V) curve then jumped to another configuration family
    // under 0.01 K perturbations. (1) a fresh Jacobian with local (¼-size) FD steps, trust region from 1 down to 1/32
    // and 3 halvings per step; (2) a projected steepest-descent step on the merit's local model. Tolerances unchanged.
    if (!next && !freeze && !isConv(cur)) {
      Jc = jacobian(0.25);
      for (let tr = 0; tr < 6 && !next; tr++) {
        const k = 0.5 ** tr;
        next = lineSearch(Jc, gnStep(Jc, stepBounds(Jc, k, false, false)), k, 3);
      }
      for (let tr = 0; tr < 3 && !next; tr++) {
        const k = 0.25 ** tr;
        const u = sdStep(Jc, stepBounds(Jc, k, false, false));
        if (u) next = lineSearch(Jc, u, k, 6);
        if (next) sdSteps++;
      }
      if (next) restarts++;
    }
    if (!next) {
      if (freeze) continue;   // thrust-only first step found no descent: iterate on all unknowns
      break;   // no descent even after the restarts: stuck at a bound / infeasible / (local) optimum
    }
    trust = Math.min(1, Math.max(next.k, 0.05) * 2);
    next.p.stalledMerit = next.p.M > cur.M * (1 - 1e-3);
    T.set(next.T2); servo.set(next.sv2); att[0] = next.a2[0]; att[1] = next.a2[1]; att[2] = next.a2[2];
    cur = next.p;
    if (updateSag(1e-3)) cur.M = merit(cur, T, servo, att);
  }
  updateSag(1e-5);   // final consistency: the limit at the converged current
  const ev = cur.ev;
  const converged = cur.rN < TOL_FEAS * W && cur.rM < TOL_FEAS * W * Lref;
  let satRotor = false, thrustMargin = 1;
  ev.rotors.forEach((r, i) => {
    if (!allowed[i]) return;
    // a rotor that cannot produce thrust even at full throttle (prop at/above its zero-thrust advance ratio)
    // limits an unconverged trim just like a saturated one
    if (!(cur.Tmax[i] > 0.05)) { if (!converged && T[i] > 0.05) satRotor = true; return; }
    const f = r.T / cur.Tmax[i];
    if (r.T > 0.05 && f > ROTOR_SAT) satRotor = true;
    if (r.T > 0.05) thrustMargin = Math.min(thrustMargin, 1 - f);
  });
  let satSurface = false;
  for (const j of ctx.surfCols) {
    const s = model.servos[j];
    if (servo[j] >= s.max - (1 - SURF_SAT) * (s.max - s.min) || servo[j] <= s.min + (1 - SURF_SAT) * (s.max - s.min)) satSurface = true;
  }
  // stall check in fixed-wing mode: lift must still rise with α at the trim point
  let stalled = false;
  if (mode === 'fw' && converged && V > 1) {
    const a2 = att.slice(); a2[0] += 1 * DEG;
    const p = evalPoint(ctx, S, a2, T, servo);
    stalled = !(p.ev.wingLift > ev.wingLift + 1e-3 * W);
  }
  // propulsive power / drag (world flight-path direction)
  let propPowerW = 0;
  if (V > 0.1) {
    const vdir = velNED.map((x) => x / V);
    for (const r of ev.rotors) {
      const Fw = qRotate(cur.q, r.F);
      propPowerW += (Fw[0] * vdir[0] + Fw[1] * vdir[1] + Fw[2] * vdir[2]) * V;
    }
  }
  // rotor and electrical equilibrium of the final point (F03), from the same plant evaluation
  const eq = equilibriumChecks(ctx, ev, allowed);
  // active bounds of an unconverged point: attitude / tilt at the edge of its range
  let attBound = false, tiltBound = false;
  for (const k of freeIdx) if (att[k] <= ranges[k][0] + 1e-9 || att[k] >= ranges[k][1] - 1e-9) attBound = true;
  for (const j of tiltCols) {
    const s = model.servos[j], lo = Math.max(s.min, sched[j] - tiltR), hi = Math.min(s.max, sched[j] + tiltR);
    if (servo[j] <= lo + 1e-9 || servo[j] >= hi - 1e-9) tiltBound = true;
  }
  const feasible = converged && !satRotor && !satSurface && !stalled && eq.violations.length === 0;
  // control-surface trim deflections (deg, + = trailing edge down / right per SPEC §0) and the cruise-policy report
  const surfaceDeg = {};
  for (const j of ctx.surfCols) surfaceDeg[model.servos[j].name] = servo[j] / DEG;
  let fwPolicy = null;
  if (fwp) {
    const df = fwDiffFree(ctx, fwp, S, cur, servo);
    fwPolicy = {
      mode: fwp.pol.mode, diff: fwp.pairs.length ? (df ? 'free' : 'locked') : 'none',
      stage2: !fwp.pairs.length ? 'none' : fwp.forced ? (fwp.forced === 'free' ? (opts.fwBackup ? 'backup' : 'forced') : 'none') : df ? (fwp.pol.mode === 'auto' ? 'structural' : 'policy') : 'none',
      authRatio: fwp.lastAuth ? fwp.lastAuth.ratio.slice() : null, served: fwp.lastAuth ? fwp.lastAuth.served.slice() : null,
      pairs: fwp.pairs.map(([i, j]) => ({ idx: [i, j], diffN: ev.rotors[i].T - ev.rotors[j].T })),
      rotorsOut: opts.rotorsOut ? opts.rotorsOut.slice() : [],
    };
  }
  let status = 'feasible', statusReason = null;
  if (!feasible) {
    const lim = [satRotor && 'rotor-saturation', satSurface && 'surface-saturation', stalled && 'wing-stall', ...eq.violations.map((v) => v.name)].filter(Boolean);
    if (converged) { status = 'infeasible'; statusReason = `limit violated at the converged point: ${lim.join(', ')}`; }
    else {
      const b = [...lim, attBound && 'attitude-bound', tiltBound && 'tilt-bound'];
      const act = b.filter(Boolean);
      if (act.length) { status = 'infeasible'; statusReason = `residual remains with active bound(s): ${act.join(', ')}`; }
      else { status = 'not-converged'; statusReason = 'no solution found (residual remains, no bound active)'; }
    }
  }
  return {
    feasible, converged, status, statusReason, Pbus: ev.Pbus, thrust: ev.rotors.map((r) => r.T), rpm: ev.rotors.map((r) => (r.Omega * 60) / (2 * Math.PI)),
    servo: Array.from(servo), surfaceDeg, fwPolicy, theta: att[0], phi: att[1], psiB: att[2], residualN: cur.rN, residualNm: cur.rM,
    alphaWing: ev.alphaWing, wingLift: ev.wingLift, rotorLift: ev.rotorLift, satRotor, satSurface, stalled,
    rotorPower: ev.rotors.map((r) => r.Pbus), Tmax: Array.from(cur.Tmax), thrustMargin,
    rpmMax: Array.from(cur.OmMax, (w) => (w * 60) / (2 * Math.PI)), VbusLoaded: S.Vbus,
    propPowerW, dragN: V > 0.1 ? propPowerW / V : 0, iterations: it, V, chi, mode, airDir: opts.airDir === 'y' || opts.airDir === '-x' ? opts.airDir : 'x',
    // F03: normalised residuals, rotor equilibrium, electrical operating point, violated constraints, provenance
    residuals: { force: cur.rN / W, moment: cur.rM / (W * Lref), rotor: eq.rotorMax, power: eq.powerRel },
    rotorOmegaDot: eq.wDot, rotorResidual: eq.rotorRel, duty: ev.rotors.map((r) => r.duty),
    torqueBalanced: eq.torqueOk, electricalOk: eq.elecOk, violations: eq.violations, elec: eq.elec,
    solver: { method: 'damped Gauss-Newton / active-set WLS', bus: ctx.sag === false ? 'plant solveBus; limit at OCV (sag off)' : 'plant solveBus (simultaneous)', iterations: it, restarts, sdSteps, tolForce: TOL_FEAS, tolRotor: TOL_ROTOR, tolPower: TOL_POWER },
    warm: { T: Array.from(T), servo: Array.from(servo), att: att.slice(), Vbus: S.Vbus },
  };
}

/**
 * Cruise ('fw' mode) effector policy of the trim — the same as the controller's wing-borne allocation
 * (controller._allocateFw, control.fwDiffThrust): the mirror rotor pairs (control/effectiveness.rotorMirrorGroups; both
 * running) make a symmetric COLLECTIVE thrust; their DIFFERENTIAL thrust is locked (T_i = T_j) unless the policy engages it:
 *   'auto'  free when the surfaces' attainable moment (effectiveness.surfaceAuthority, the controller's structural test)
 *           is below FW_POLICY.authHi (1.5) × the cruise requirement on an axis — e.g. yaw without a rudder; otherwise
 *           locked, and fwTrim retries a locked trim that is infeasible with the differential free (stage-2 backup:
 *           surfaces saturated, motor out)
 *   'off'   always locked;  'yaw' / per-axis 'always': free;  'on': the former formulation (individual rotor columns)
 * opts.diffMode 'locked' | 'free' overrides the decision. A broken pair (rotorsOut) leaves its mate as a single rotor.
 */
function fwPolicyFor(ctx, opts, allowed) {
  const { model } = ctx;
  const pol = parseFwDiffThrust(opts.fwDiffThrust ?? model.control?.fwDiffThrust);
  const pairs = pol.mode === 'on' ? [] : rotorMirrorGroups(model).filter((g) => g.idx.length === 2 && allowed[g.idx[0]] && allowed[g.idx[1]]).map((g) => g.idx);
  const forced = opts.diffMode === 'locked' || opts.diffMode === 'free' ? opts.diffMode : pol.mode === 'off' ? 'locked' : null;
  const I = model.inertia;
  return { pol, pairs, forced, req: [0, 1, 2].map((a) => I[a][a] * FW_POLICY.floor[a]), lastAuth: null };
}

/** Whether the pairs' differential may move at the current trim point (structural test, see fwPolicyFor). */
function fwDiffFree(ctx, fwp, S, cur, servo) {
  if (!fwp.pairs.length) return true;
  const { model, physics, env } = ctx;
  if (!ctx.effPlan) ctx.effPlan = buildEffectivenessPlan(model);
  S.state.q = cur.q; S.state.vel = S.velNED; S.state.servo = servo;
  const a = surfaceAuthority(model, physics, ctx.effPlan, S.state, env, servo, cur.ev.rotorStates, ctx.surfCols, fwp.req, FW_POLICY.authLo);
  const ratio = a.pure.map((x, k) => x / fwp.req[k]);
  fwp.lastAuth = { ratio, served: a.served };
  if (fwp.forced) return fwp.forced === 'free';
  return [0, 1, 2].some((k) => fwp.pol.axes[k] === 'always' || (fwp.pol.axes[k] === 'auto' && ratio[k] < FW_POLICY.authHi));
}

/**
 * Rotor torque balance and electrical feasibility of an evaluated trim point (physics audit F03).
 * Running rotor (Ω > 1 rad/s): |Ω̇|/Ω ≤ TOL_ROTOR. Stopped rotor: unilateral — the plant clamps a decelerating Ω̇ at 0
 * (the stop / ESC hold reacts it); a spin-up tendency Ω̇ > 0, normalised by the static full-throttle speed, is reported
 * (rotorResidual) and violates only above TOL_STOPPED.
 * Electrical: bus status 'ok', pack current ≤ the continuous rating, loaded voltage ≥ the operating cutoff, power balance.
 */
function equilibriumChecks(ctx, ev, allowed) {
  const { model } = ctx;
  const nR = model.rotors.length;
  const wDot = new Array(nR), rotorRel = new Array(nR);
  const violations = [];
  let rotorMax = 0, worst = null;
  for (let i = 0; i < nR; i++) {
    const r = ev.rotors[i];
    const wd = ev.rotorOmegaDot ? ev.rotorOmegaDot[i] : (r.Qm - r.Q) / model.rotors[i].J;
    wDot[i] = wd;
    const running = r.Omega > 1;
    const rel = running ? Math.abs(wd) / r.Omega : Math.max(0, wd) / Math.max(1, ctx.OmMax[i]);
    rotorRel[i] = rel;
    if (rel > rotorMax) rotorMax = rel;
    const lim = running ? TOL_ROTOR : TOL_STOPPED;
    if (rel > lim && (!worst || rel / lim > worst.value / worst.limit)) worst = { name: 'rotor-torque-balance', rotor: i, value: rel, limit: lim, running };
  }
  const torqueOk = !worst;
  if (worst) violations.push(worst);
  const el = ev.elec || null;
  let elec = null, powerRel = 0, elecOk = true;
  if (el) {
    const L = el.limits || {};
    powerRel = el.residualRel || 0;
    elec = {
      status: el.status, limit: el.limit, Vbus: el.Vbus, Ibatt: el.Ibatt, ocv: ev.battOCV, R: ev.battR, k: el.k,
      Pterm: el.Pterm, Pchem: el.Pchem, Pohm: el.Pohm, Pshed: el.Pshed, Pdump: el.Pdump,
      IdisCont: L.IdisCont ?? null, Vcut: L.Vcut ?? null, cellCurrentA: ctx.battery && ctx.battery.P ? el.Ibatt / ctx.battery.P : null,
    };
    if (el.status !== 'ok') violations.push({ name: `bus-${el.status}`, value: el.status === 'limited' ? el.Pshed : el.Pdump, limit: 0, detail: el.limit });
    if (Number.isFinite(L.IdisCont) && el.Ibatt > L.IdisCont) violations.push({ name: 'discharge-current', value: el.Ibatt, limit: L.IdisCont });
    if (Number.isFinite(L.Vcut) && el.status !== 'brownout' && el.Vbus < L.Vcut) violations.push({ name: 'loaded-cutoff', value: el.Vbus, limit: L.Vcut });
    if (powerRel > TOL_POWER) violations.push({ name: 'power-balance', value: powerRel, limit: TOL_POWER });
    elecOk = !violations.some((v) => v.name !== 'rotor-torque-balance');
  }
  return { wDot, rotorRel, rotorMax, torqueOk, powerRel, elecOk, elec, violations, allowed };
}

/**
 * Hover trim (V = 0). Pitch is a trim unknown that prefers level (tailsitter: nose-up 90°): designs whose
 * pitch control couples force and moment (Osprey: collective nacelle tilt × pivot height) need a small
 * body-pitch offset to trim, which is what the real aircraft does.
 */
export function trimHover(ctx, opts = {}) {
  const pitch0 = ctx.model.vtolType === 'tailsitter' ? 90 * DEG : 0;
  return trimAt(ctx, { V: 0, chi: 0, theta: pitch0, mode: 'all', iterations: 16, ...opts });
}

/** First-guess fuselage pitch for wing-borne level flight at V (lift-curve inversion, rad). */
export function fwPitchGuess(ctx, V) {
  const { model, rho, W, wing } = ctx;
  if (!wing || V < 1) return 2 * DEG;
  const S = model.ref?.S || 0.7;
  const CL = W / (0.5 * rho * V * V * S);
  const a = wing.CLalpha || 4.6, cl0 = (wing.airfoil?.cl0 ?? 0.3);
  const alpha = (CL - cl0) / a;
  return clamp(alpha - (wing.incidence || 0), -6 * DEG, 14 * DEG);
}

/** Distinct feasible solutions among trims (power within `tol` relative merged), cheapest first: [{ Pbus, theta, key }]. */
export function trimBranches(trims, tol = 0.01) {
  const br = [];
  for (const r of trims.filter((x) => x && x.feasible).sort((a, b) => a.Pbus - b.Pbus)) {
    if (!br.some((b) => Math.abs(b.Pbus - r.Pbus) <= tol * Math.min(b.Pbus, r.Pbus))) br.push({ Pbus: r.Pbus, theta: r.theta, key: r.key ?? null });
  }
  return br;
}

/**
 * Fixed-wing (cruise configuration) trim at V with free pitch. Well above the stall speed (V ≥ 1.3·V_s,est) the
 * level-flight FW trim is unique in practice and the first feasible start is returned. Near the stall the cruise
 * configuration has several equilibria (G14: e.g. quadplane 12 m/s, symmetric aileron +2° / −2.5°, 189 vs 195 W, picked
 * by whichever start converged first, so P(V) jumped under 0.01 K perturbations): every start is trimmed (warm, the
 * lift-curve pitch guess, +4°, −2°) and the lowest-power feasible one is returned (consistent branch rule);
 * result.branches lists the distinct feasible solutions found. Otherwise the closest (lowest residual) infeasible attempt.
 */
export function fwTrim(ctx, V, opts = {}) {
  const th = fwPitchGuess(ctx, V);
  const nearStall = V < 1.3 * (ctx.model.derived?.vStall ?? 12);
  const starts = [];
  if (opts.warm) starts.push({ theta: th, warm: opts.warm });
  starts.push({ theta: th }, { theta: th + 4 * DEG });
  if (nearStall) starts.push({ theta: th - 2 * DEG });
  let closest = null, best = null;
  const found = [];
  const po = { fwDiffThrust: opts.fwDiffThrust, diffMode: opts.diffMode, rotorsOut: opts.rotorsOut, freePhi: opts.freePhi, freePsiB: opts.freePsiB, phiRange: opts.phiRange, psiBRange: opts.psiBRange };
  const score = (r) => r.residualN / ctx.W + r.residualNm / (ctx.W * ctx.Lref);
  const done = () => { best.branches = trimBranches(found); return best; };
  for (const s of starts) {
    const r = trimAt(ctx, { V, chi: 1, mode: 'fw', theta: s.theta, warm: s.warm, iterations: opts.iterations ?? 14, ...po });
    if (r.feasible) {
      found.push(r);
      if (!best || r.Pbus < best.Pbus) best = r;
      if (!nearStall) return done();
      continue;
    }
    if (!closest || score(r) < score(closest)) closest = r;
  }
  if (best) return done();
  // stage-2 backup of the cruise policy: the surfaces alone (differential locked) found no feasible trim → allow the
  // mirror pairs' differential thrust (as the controller does when stage 1 saturates)
  if (closest && closest.fwPolicy && closest.fwPolicy.diff === 'locked' && closest.fwPolicy.mode !== 'off' && opts.diffMode == null) {
    for (const s of starts) {
      const r = trimAt(ctx, { V, chi: 1, mode: 'fw', theta: s.theta, warm: s.warm ?? closest.warm, iterations: opts.iterations ?? 14, ...po, diffMode: 'free', fwBackup: true });
      if (r.feasible) {
        found.push(r);
        if (!best || r.Pbus < best.Pbus) best = r;
        if (!nearStall) return done();
        continue;
      }
      if (score(r) < score(closest)) closest = r;
    }
    if (best) return done();
  }
  if (closest) closest.branches = [];
  return closest;
}

/**
 * Cruise trim with one rotor failed (stopped; its stopped-rotor drag in the plant): free pitch, bank (±10°) and
 * sideslip (body yaw ψ_b ±15°), the cruise policy as in flight (surfaces first; the surviving pairs' differential as
 * stage-2 backup). Returns the fwTrim result (surfaceDeg, fwPolicy, phi, psiB = −β for level flight along x, ...).
 */
export function fwMotorOutTrim(ctx, V, rotorOut, opts = {}) {
  return fwTrim(ctx, V, { ...opts, rotorsOut: [rotorOut], freePhi: true, freePsiB: true, phiRange: opts.phiRange ?? [-10 * DEG, 10 * DEG], psiBRange: opts.psiBRange ?? [-15 * DEG, 15 * DEG] });
}

/**
 * Candidate VTOL (hover/transition, mode 'all') trims at V for each vtolType.
 *   tiltrotor: χ ∈ {0, ⅙, …, 1} (tilts ±20° around the schedule overlap; the overlap matters because the
 *              slipstream-on-wing interaction is non-smooth and one start can stall), θ free in −6…10°
 *   tiltwing:  χ ∈ {0, ¼, ½, ¾, 1}, θ free over −15…25° (rotors and wing tilt together; tilt not allocatable)
 *   standard:  θ0 ∈ {−2°, 4°, 10°}, θ free ±6° (lift rotors + pusher)
 *   tailsitter: θ0 ∈ {85°, 65°, 45°, 28°, 14°, 6°}, θ free ±12° (body pitch is the transition variable)
 */
export function vtolCandidates(ctx, V, opts = {}) {
  const out = [];
  const warm = opts.warm || {};
  for (const { key, o } of vtolCandidateSpecs(ctx, V, opts)) {
    let r = trimAt(ctx, { V, mode: 'all', warm: warm[key], iterations: opts.iterations ?? 14, ...o });
    if (!r.feasible && warm[key]) {   // a warm start from the neighbouring speed can sit at a bound: retry cold
      const c = trimAt(ctx, { V, mode: 'all', iterations: opts.iterations ?? 14, ...o });
      if (c.feasible || c.residualN < r.residualN) r = c;
    }
    r.key = key;
    out.push(r);
  }
  return out;
}

/**
 * Candidate definitions behind vtolCandidates: [{ key, o }] with o the trimAt options of that configuration
 * family (χ / starting pitch and its window). opts.refine = true returns the half-step family members instead
 * (χ midway between the standard χ values; tailsitter / quadplane starting pitch midway between the standard
 * ones) — used by powerCurve's repair pass where the standard family failed to converge.
 */
export function vtolCandidateSpecs(ctx, V, opts = {}) {
  const type = ctx.model.vtolType;
  const mid = (a) => a.slice(1).map((x, i) => 0.5 * (a[i] + x));
  if (V < 0.5) return opts.refine ? [] : [{ key: 'hover', o: { chi: 0, theta: type === 'tailsitter' ? 90 * DEG : 0 } }];
  if (type === 'tailsitter') {
    const tds = opts.thetas || [85, 65, 45, 28, 14, 6];
    return (opts.refine ? mid(tds) : tds).map((td) => ({ key: `ts${td}`, o: { chi: 0, theta: td * DEG, thetaRange: [Math.max(-10, td - 12) * DEG, Math.min(100, td + 12) * DEG] } }));
  }
  if (type === 'standard') {
    const tds = [-2, 4, 10];
    return (opts.refine ? mid(tds) : tds).map((td) => ({ key: `sd${td}`, o: { chi: 0, theta: td * DEG, thetaRange: [(td - 6) * DEG, (td + 6) * DEG] } }));
  }
  if (ctx.transTilts.length === 0) return opts.refine ? [] : [{ key: 'c0.00', o: { chi: 0, theta: 2 * DEG, thetaRange: type === 'tiltwing' ? undefined : [-6 * DEG, 10 * DEG] } }];
  const chis = opts.chis || (type === 'tiltwing' ? [0, 0.25, 0.5, 0.75, 1] : [0, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]);
  // tilt-wing: wing tilt is scheduled (not allocatable), so body pitch is the only free incidence → full pitch
  // range; tilt-rotor: allocatable tilts (±20°) do that job, pitch window −6 … 10° around 2°
  return (opts.refine ? mid(chis) : chis).map((chi) => ({ key: `c${chi.toFixed(opts.refine ? 3 : 2)}`, o: { chi, theta: 2 * DEG, thetaRange: type === 'tiltwing' ? undefined : [-6 * DEG, 10 * DEG] } }));
}

/**
 * Fixed-pitch scan of one VTOL candidate family at V: n trims with the body pitch held at evenly spaced values over
 * the family's pitch window (freeTheta false; thrusts, surfaces and allocatable tilts free), then a free-pitch polish
 * warm-started from the cheapest feasible one. Where the wing sits near its lift maximum in a rotor slipstream the
 * free-pitch Gauss–Newton step can stall (dL/dθ ≈ 0 while the wash coverage changes steeply with tilt and thrust)
 * although trims exist on both sides; holding θ removes that direction from the solve. Returns the cheapest
 * feasible trim found (free or fixed pitch: both are steady level-flight equilibria) or null.
 * o: the family's trimAt options (vtolCandidateOptions); opts: { n = 9, warm, iterations = 16 }.
 */
export function pitchScanTrim(ctx, V, o, opts = {}) {
  const [lo, hi] = o.thetaRange || defaultThetaRange(ctx.model, 'all');
  const n = Math.max(2, opts.n ?? 9);
  let best = null;
  for (let i = 0; i < n; i++) {
    const th = lo + ((hi - lo) * i) / (n - 1);
    const r = trimAt(ctx, { V, mode: 'all', iterations: opts.iterations ?? 16, ...o, theta: th, freeTheta: false, warm: opts.warm ? { ...opts.warm, att: [th, 0, 0] } : undefined });
    if (r.feasible && (!best || r.Pbus < best.Pbus)) best = r;
  }
  if (best) {
    const r = trimAt(ctx, { V, mode: 'all', iterations: opts.iterations ?? 16, ...o, theta: best.theta, warm: best.warm });
    if (r.feasible && r.Pbus < best.Pbus) best = r;
  }
  return best;
}

/** trimAt options of the VTOL candidate family `key` (vtolCandidateSpecs, standard or refined), or null. */
export function vtolCandidateOptions(ctx, V, key) {
  for (const refine of [false, true]) {
    const s = vtolCandidateSpecs(ctx, V, { refine }).find((x) => x.key === key);
    if (s) return s.o;
  }
  return null;
}

/**
 * Full physics.evaluate() result (per-rotor and per-surface/strip details) at the converged point of a trimAt
 * result `tr`, re-evaluated exactly as the solver did (same thrust targets, servos, attitude and loaded bus
 * voltage). ctx must be the context the trim was computed with (or one for the same model and environment).
 * Returns { ev, q, residualN, residualNm } — for energy audits (performance.trimEnergyBreakdown).
 */
export function evaluateTrim(ctx, tr) {
  const { model, physics } = ctx;
  const nR = model.rotors.length;
  const V = tr.V ?? 0;
  const velNED = tr.airDir === 'y' ? [0, V, 0] : tr.airDir === '-x' ? [-V, 0, 0] : [V, 0, 0];
  const att = tr.warm?.att ? tr.warm.att.slice() : [tr.theta ?? 0, tr.phi ?? 0, tr.psiB ?? 0];
  const state = physics.initialState({ pos: [0, 0, -30], vel: velNED, q: attitudeQ(att) });
  state.usedAh = ctx.usedAh;
  const S = {
    state, velNED, allowed: allowedRotors(model, tr.mode ?? 'all'), cmd: {}, TmaxBuf: new Float64Array(nR), OmMaxBuf: new Float64Array(nR),
    omCache: model.rotors.map(() => ({ V: NaN, om: 0 })), Vbus: tr.warm?.Vbus > 0 ? tr.warm.Vbus : ctx.Vbus,
  };
  const T = Float64Array.from(tr.warm?.T ?? tr.thrust);
  const p = evalPoint(ctx, S, att, T, Float64Array.from(tr.warm?.servo ?? tr.servo));
  // the plant state of the trim point (rotor speeds, servos, attitude, charge drawn): integrate it with
  // cmd = { rotorOmegaCmd: state.rotorW, servoCmd: state.servo } for a frozen-input check
  const st = { ...state, q: p.q, rotorW: Float64Array.from(state.rotorW), servo: Float64Array.from(state.servo) };
  return { ev: p.ev, q: p.q, residualN: p.rN, residualNm: p.rM, state: st };
}

/**
 * Best (minimum-power) feasible trim at airspeed V over the fixed-wing configuration and the VTOL
 * (hover/transition) candidates. VTOL candidates are skipped once the fixed-wing trim is feasible,
 * V > 1.35 V_stall,est and the caller does not report that a VTOL configuration still won at the previous
 * (lower) speed (opts.vtolWinning — powerCurve passes it; they cost most of the time), unless opts.allVtol.
 * (Without the vtolWinning guard the "minimum-power" curve was wrong where partial conversion beats
 * airplane mode: Osprey at 17 m/s, nacelles ≈ 30–34° from vertical ≈ 210 W vs airplane mode 292 W; physics audit in
 * performance.conversionCruiseStudy.)
 * Returns { best, fw, vtol, candidates }; best.modeLabel ∈
 *   'hover'       V < 0.5 m/s
 *   'transition'  a hover/transition configuration and NO feasible cruise-configuration trim at this speed
 *                 (rotor-borne or rotor-assisted flight below the wing-borne stall speed)
 *   'conversion'  a hover/transition configuration (tilted rotors / lift rotors running) needs less power
 *                 than the feasible cruise-configuration trim at this speed: partially converted, wing-borne
 *                 cruise (Osprey nacelles ≈ 30–34° from vertical at 17 m/s). The presets do not fly this (the
 *                 controller's partial-conversion cruise, control.cruiseTiltDeg, is opt-in and off in every preset):
 *                 their cruise mode is airplane mode, which is what endurance / mission energy use.
 *   'fw'          the cruise configuration (airplane mode).
 */
export function bestTrimAt(ctx, V, opts = {}) {
  const vsEst = ctx.model.derived?.vStall ?? 12;
  const cands = [];
  let fw = null;
  if (V >= 0.55 * vsEst && opts.vtolOnly !== true) {
    fw = fwTrim(ctx, V, { warm: opts.warm?.fw });
    if (fw) { fw.key = 'fw'; cands.push(fw); }
  }
  let vtol = null;
  const needVtol = opts.fwOnly !== true && (opts.allVtol || V < 0.5 || !(fw && fw.feasible) || V <= 1.35 * vsEst || !!opts.vtolWinning);
  if (needVtol) {
    for (const c of vtolCandidates(ctx, V, opts)) {
      cands.push(c);
      if (c.feasible && (!vtol || c.Pbus < vtol.Pbus)) vtol = c;
    }
  }
  const fwOk = fw && fw.feasible ? fw : null;
  let best = null;
  if (fwOk && (!vtol || fwOk.Pbus <= 1.01 * vtol.Pbus)) best = fwOk;
  else best = vtol || null;
  const vtolLabel = V < 0.5 ? 'hover' : fwOk ? 'conversion' : 'transition';
  if (best) best.modeLabel = best === fwOk ? 'fw' : vtolLabel;
  if (vtol) vtol.modeLabel = vtolLabel;
  if (fwOk) fwOk.modeLabel = 'fw';
  // distinct feasible solutions over the configurations (cheapest first; best is the cheapest, the cruise configuration
  // winning within 1 %): more than one entry means several equilibrium branches at this speed
  return { best, fw: fwOk, vtol, candidates: cands, branches: trimBranches(cands, 0.02) };
}
