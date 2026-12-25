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
// ELECTRICAL (physics audit F01/F02/F19): at EVERY force evaluation the rotor aerodynamics come first (independent of the
// bus voltage at a fixed rotor state), then the pack/bus/ESC network is solved simultaneously (propulsion.solveBus: root of
// V − E + R·(Σ P_esc,i(V) + P_avionics)/V = 0 on the admissible voltage range, with load shedding at the battery limits and
// dissipation of regeneration the pack cannot accept), and only then the motor currents, torques and rotor accelerations
// are computed from that FINAL bus voltage (motor.escAtBus). No hidden state: the old one-step-lagged battery-current
// estimate (lastIbatt) is gone, so evaluation order and resets cannot change a result. E = OCV(electrochemical SoC of the
// conserved charge usedAh), R = R(pack temperature, deliverable SoC); operating limits from battery.limitsAt (shared with
// trim / static T/W / endurance). Integrated with RK4 alongside usedAh, usedJ (terminal energy) and T_pack: chemical
// energy ∫E·I, ohmic loss ∫I²R, regeneration produced by the ESCs / accepted by the pack / dissipated, and unserved (shed)
// energy. A BMS disconnect (brownout: charge exhausted, or not even the avionics load can be served above the absolute
// cell-voltage floor) is a discrete state latched once per physics step (x[IBO], constant inside the RK4 step) with
// hysteresis; warning / limiting states and the per-step electrical extrema are tracked in state.battStats (step()).
// MOVING ASSEMBLIES (physics audit F07): model.assemblies (builder.js) are the rigid sub-assemblies a tilt servo turns
// about its hinge k through its pivot p (tilt-rotor motor + prop, a tilting wing with its rotors). The state (pos, vel) is
// that of the INSTANTANEOUS vehicle CG; the body origin O is the CG of the δ = 0 pose, fixed in the airframe, and every
// geometric position (hubs, strips, bodies, contacts) is relative to O. At servo positions δ the CG sits at c(δ) from O
// (massprops.js poseMassProperties: c = Σ m_j (c_j(δ) − c_j0)/m), the inertia about the CG is I(δ), and the moving masses
// carry the relative angular momentum h_rel = Σ_j [I_j δ̇_j k_j + m_j c_j × ċ_j] − m c × ċ (ċ_j = δ̇_j k_j × (c_j − p_j)).
//   m v̇_cg = R(q) F_b + m g                          (unchanged: the state is the CG)
//   I(δ) ω̇ = M_cg − ω × (I ω + h_rel + h_rot) − İ ω − ḣ_rel − Σ s J Ω ȧ      M_cg = M_O − c × F_b
//   air / contact kinematics of airframe points: v_O = v_cg − ω × c − ċ,  x_O = x_cg − R c
// Inside a physics step the servo angle moves linearly (δ̈ = 0, so ḣ_rel = Σ_j [ω_j × I_j ω_j + m_j c_j × c̈_j] − m c × c̈
// with the centripetal c̈_j = δ̇_j² k_j × (k_j × (c_j − p_j))); at the step boundary, where the servo rate changes, the
// internal impulse conserves the total angular momentum: ω⁺ = ω⁻ − I⁻¹ (h_rel(δ̇⁺) − h_rel(δ̇⁻)) (and v_cg is continuous).
// With no external loads |H_cg,world| and v_cg − g t are conserved with moving assemblies (tests/moving-geometry.test.js).
// Without assemblies (fixed-geometry designs) c = 0, I = model.inertia and every extra term vanishes exactly.
// HINGE-INDUCED FLOW (F06): rotor hubs, tilting strips and attached drag bodies move at δ̇ k × (r − p) relative to the
// airframe; that velocity enters their air-relative velocity (servo rate of the step, constant over the RK4 stages).
// TILT-SERVO LOADS (F22): the torque the servo must apply about +k to its assembly (Newton–Euler of the assembly about the
// pivot, all terms in body axes):
//   τ_j = k·[I_j α_j + ω_j' × I_j ω_j'] + k·[(c_j − p) × m_j (a_cj − g)] + Σ_rotors [k·(ω × h_spin) + s (Q + J Ω̇)(k·a)]
//         − k·M_aero,j|p
// ω_j' = ω + δ̇ k, α_j = ω̇ + δ̈ k + ω × δ̇ k, a_cj − g = F_b/m + ω̇ × (c_j − c) + ω × (ω × (c_j − c)) + 2ω × (ċ_j − ċ) +
// (c̈_j − c̈) (specific force + transport terms), M_aero,j|p = aerodynamic moment of the assembly about its pivot (rotor
// thrust/H-force arm + hub moment, tilting strips, attached drag bodies). The servo (builder.js TILT_SERVO_DEFAULT,
// model.servos[j].actuator) is a linear torque–speed line at the hinge, τ_avail(ω) = τ_s (1 − ω/ω_nl) (τ_s, ω_nl scaled by
// supply voltage / nominal, linkage ratio and efficiency); stepServos limits the step's rate so that τ_avail covers the
// static load of the end of the previous step plus the assembly inertia I_k (ω⁺ − ω⁻)/dt, and back-drives the servo along
// the same line when the load exceeds its stall torque. state.servoLoad (static hinge torque, end of step) is the explicit
// discrete servo-load state; state.servoStats accumulates peaks / saturation time / energy; evaluate().servoLoads reports it.
// AERODYNAMIC STATES (physics audit F15, aero.js header): with model.aero.dynamicStall every lifting strip carries two
// separation-lag states (y, x: Goman–Khrabrov form, ẏ = (x0(α, δ) − y)/τ2, ẋ = (y − x)/τ1, τ ∝ c/V) and with
// model.aero.downwashLag every surface with a downwash spec one lagged downwash angle (ε̇ = (ε_qs − ε) V/l_t). They are
// appended to the RK4 state vector (no state outside the integrator) and carried as state.aeroState (Float64Array; null =
// not yet initialised: evaluate() then uses the static model, step() starts from the static equilibrium of the current
// flow). Without the switches (hand-built models without model.aero) the aerodynamics are quasi-steady as before.
// Assumptions: rigid airframe and assemblies (no backlash / compliance), separation-lag-only unsteady aero (no attached-flow
// circulation lag, no unsteady rotor wake), table BEMT rotors, servo supply from a regulated BEC (servo power not on the
// propulsion bus).

import {
  G0, vAdd, vSub, vScale, vCross, vDot, vNorm, qRotate, qRotateInv, qDerivative, qNormalize,
  m3MulV, m3Inverse, clamp, DEG, vAccum,
} from '../core/math.js';
import { rk4Workspace, rk4StepInto } from '../core/integrator.js';
import { surfaceForces, bodyDragForces, DYN_STALL_DEFAULTS } from './aero.js';
import { buildRotorTable, rotorAero, packRotorWash, rotorWashPackedInto, rotorAxisAndHub, resolveWashSelector, WASH_STRIDE } from './rotor.js';
import { escPrepare, escAtBus } from './motor.js';
import { solveBus } from './propulsion.js';
import { EXHAUST_BAND } from './battery.js';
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
  const IAH = IR + nR, IJ = IR + nR + 1, IT = IR + nR + 2;
  // electrical energy accumulators (J) and the latched brownout flag (d/dt = 0 inside a step)
  const IEC = IT + 1, IOH = IT + 2, IRGM = IT + 3, IRG = IT + 4, IDP = IT + 5, ISH = IT + 6, IBO = IT + 7, N0 = IT + 8;
  // ---- aerodynamic states (F15, see header), appended after the electrical states: IDS + local offset
  const aeroOpt = model.aero || {};
  const dynStall = aeroOpt.dynamicStall === true, dwLag = aeroOpt.downwashLag === true;
  const nSurf = model.surfaces.length;
  const dsOffA = new Int32Array(nSurf).fill(-1), dwOffA = new Int32Array(nSurf).fill(-1), dwArmA = new Float64Array(nSurf);
  let nAero = 0;
  if (dynStall) model.surfaces.forEach((s, k) => { dsOffA[k] = nAero; nAero += 2 * s.strips.length; });
  const nSepStates = nAero;
  if (dwLag) {
    // wing-to-surface distance l_t (area-weighted strip quarter-chord x, δ = 0 pose) for τ_d = l_t / V
    let Aw = 0, xw = 0;
    for (const s of model.surfaces) if (s.group === 'wing') for (const sp of s.strips) { Aw += sp.area; xw += sp.area * sp.pos[0]; }
    model.surfaces.forEach((s, k) => {
      if (!s.downwash || s.group === 'wing' || !(Aw > 0)) return;
      let A = 0, xs = 0;
      for (const sp of s.strips) { A += sp.area; xs += sp.area * sp.pos[0]; }
      dwOffA[k] = nAero++; dwArmA[k] = Math.max(0.05, Math.abs(xw / Aw - (A > 0 ? xs / A : 0)));
    });
  }
  const IDS = N0, N = N0 + nAero;
  const dsDot = new Float64Array(nAero);              // aero-state derivatives of the last forces() call (shared scratch)
  let dsInitBuf = null;                               // non-null: forces() writes the static equilibrium of the states here
  const DS = { x: null, base: IDS, dot: null, init: null,
    T1: aeroOpt.dsT1 >= 0 ? aeroOpt.dsT1 : DYN_STALL_DEFAULTS.T1, T2: aeroOpt.dsT2 >= 0 ? aeroOpt.dsT2 : DYN_STALL_DEFAULTS.T2,
    maxDelay: aeroOpt.dsMaxDelay >= 0 ? aeroOpt.dsMaxDelay : DYN_STALL_DEFAULTS.maxDelay,
    vLow: DYN_STALL_DEFAULTS.vLow, tauMin: DYN_STALL_DEFAULTS.tauMin };
  const m = model.mass;
  const I = model.inertia, Iinv = model.inertiaInv;
  const wings = model.surfaces.filter((s) => s.group === 'wing');
  const wingRef = wings[0] || null;
  let lastIbatt = 0;   // pack current of the last stage of the last step: information only (never used in the physics)
  const preps = model.rotors.map(() => ({}));        // escPrepare records, reused
  const opBuf = model.rotors.map(() => ({}));        // escAtBus results (non-detail evaluations), reused
  const limBuf = {};                                 // battery.limitsAt result, reused (copied into the elec record)
  const aeroBuf = new Array(nR), axisBuf = new Array(nR), omBuf = new Float64Array(nR), gdBuf = new Float64Array(nR);
  // result records reused by the non-detail evaluations (RK4 stages, wrenches: their results are consumed before the next
  // call; the detailed evaluate() path allocates fresh records because its result is kept)
  const aeroRec = model.rotors.map(() => ({ Hvec: [0, 0, 0], F: [0, 0, 0], wakeDir: [0, 0, 0], Mhub: [0, 0, 0] }));
  const surfRec = { F: [0, 0, 0], M: [0, 0, 0], alphaMean: 0, sigmaMean: 0, eps: 0, epsQS: 0 };
  const rsRec = model.rotors.map((r) => ({ hub: r.hub, axis: r.axis, R: r.R, vi: 0, wakeDir: [0, 0, 0], Vax: 0, name: r.name }));
  const NO_LIMITS = Object.freeze({ IdisCont: Infinity, IdisMax: Infinity, IchgMax: Infinity, Vcut: 0, Vmin: 0, Vmax: Infinity, exhausted: false, full: false, socDel: 1 });

  // ---- wake selectors (F08): compiled once per element (surface / drag body), honoured by every callback
  const maskCache = new Map();
  function washMask(sel, owner) {
    if (sel === undefined || sel === null || sel === 'all') return null;
    const key = owner || sel;
    const c = maskCache.get(key);
    if (c && c.sel === sel) return c.mask;
    const mask = resolveWashSelector(sel, model.rotors, owner);
    maskCache.set(key, { sel, mask });
    return mask;
  }
  // the rotor states are packed once per closure (they are final when it is made); the returned wash vector is a scratch
  // array of this closure (aero.js reads it before the next call; see its header)
  // The packed field lives in one buffer of this physics instance (a fresh Float64Array per closure was a measurable
  // off-heap allocation): a closure whose pack was overwritten by a later closure (generation check) repacks its states,
  // so the result never depends on how closures interleave (they do not: each is used within the call that made it).
  const washBuf = new Float64Array(WASH_STRIDE * nR);
  let washGen = 0;
  const washFn = (rotorStates) => {
    const out = [0, 0, 0], gen = ++washGen;
    const P = packRotorWash(rotorStates, washBuf);   // = washBuf unless the list has another length (own array then)
    return (p, sel, owner, swirl) => {
      if (P === washBuf && washGen !== gen) { washGen = gen; packRotorWash(rotorStates, washBuf); }
      return rotorWashPackedInto(P, p, washMask(sel, owner), out, swirl);
    };
  };
  // placement-study E10 (default off): the plant's rotor states also carry torque, density, spin and the free-stream speed at
  // the hub (V = |v_hub|, the V of the E10 normalisation U = V + 2v_i), so rotor.js adds the slipstream swirl seen by surface
  // strips. Controller-side states (no Q) never get it.
  const swirlOn = !!(model.aero && model.aero.slipstreamSwirl === true);

  // ---- moving assemblies (F07) and tilt-servo loads (F22)
  const asm = (model.assemblies || []).filter((a) => a && a.mass > 0 && a.servo >= 0 && a.servo < nS && a.hinge && a.pivot && a.cm && a.inertia)
    .map((a) => {
      const k = a.hinge, p = a.pivot;
      const I0 = new Float64Array(9);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I0[3 * i + j] = a.inertia[i][j];
      const rel0 = [a.cm[0] - p[0], a.cm[1] - p[1], a.cm[2] - p[2]];
      const kr = vCross(k, rel0);
      const Ik = k[0] * (I0[0] * k[0] + I0[1] * k[1] + I0[2] * k[2]) + k[1] * (I0[3] * k[0] + I0[4] * k[1] + I0[5] * k[2])
        + k[2] * (I0[6] * k[0] + I0[7] * k[1] + I0[8] * k[2]) + a.mass * vDot(kr, kr);
      const rotorsOn = [];
      model.rotors.forEach((r, i) => { if (r.tiltServo === a.servo) rotorsOn.push(i); });
      return { j: a.servo, m: a.mass, k: [k[0], k[1], k[2]], p: [p[0], p[1], p[2]], c0: [a.cm[0], a.cm[1], a.cm[2]], rel0, I0, Ik, rotorsOn,
        // scratch of massState (current pose; copied into massState().parts)
        c: [0, 0, 0], r: [0, 0, 0], cd: [0, 0, 0], cdd: [0, 0, 0], I: new Float64Array(9) };
    });
  const nA = asm.length;
  const servoAsm = new Int32Array(nS).fill(-1);
  asm.forEach((a, i) => { servoAsm[a.j] = i; });
  const servoIk = new Float64Array(nS);
  for (const a of asm) servoIk[a.j] += a.Ik;
  const isTilt = model.servos.map((sv) => sv.kind === 'tilt');
  // fixed part of the inertia about O: I_ref − Σ_j [I_j0 + m_j (|c_j0|² E − c_j0 c_j0ᵀ)]
  const Ifix = new Float64Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Ifix[3 * i + j] = I[i][j];
  for (const a of asm) {
    const c = a.c0, c2 = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Ifix[3 * i + j] -= a.I0[3 * i + j] + a.m * ((i === j ? c2 : 0) - c[i] * c[j]);
  }
  const ZERO_RATE = new Float64Array(nS);
  const hingeScr = new Float64Array(3 * nS);
  const SERVO_SNAP = 1e-9;   // rad (5.7e-8°)

  /**
   * Pose-dependent mass properties at servo positions `servo` moving at `rate` (rad/s, may be null): CG offset c from O,
   * its body-frame rate ċ and (δ̈ = 0) acceleration c̈, inertia about the CG I (and inverse, rate İ), relative angular
   * momentum h_rel and its (δ̈ = 0) rate ḣ_rel (see header). The record is READ-ONLY: the last two (servo, rate) poses
   * of the assemblies are memoised (the RK4 stages of a step with resting servos, and stages 2/3 of a slewing step,
   * share one), so a caller must copy before modifying.
   */
  const msKey = new Float64Array(2 * nA);
  const msCache = [{ key: new Float64Array(2 * nA).fill(NaN), val: null }, { key: new Float64Array(2 * nA).fill(NaN), val: null }];
  let msNext = 0;
  function massState(servo, rate) {
    for (let ia = 0; ia < nA; ia++) {
      const j = asm[ia].j;
      msKey[2 * ia] = servo ? servo[j] || 0 : 0; msKey[2 * ia + 1] = rate ? rate[j] || 0 : 0;
    }
    for (let e = 0; e < 2; e++) {
      const ce = msCache[e], k = ce.key;
      let eq = ce.val !== null;
      for (let i = 0; eq && i < k.length; i++) eq = k[i] === msKey[i];
      if (eq) return ce.val;
    }
    const val = computeMassState(servo, rate);
    const ce = msCache[msNext];
    ce.key.set(msKey); ce.val = val; msNext ^= 1;
    return val;
  }
  // scratch (computeMassState is not re-entrant; the returned record holds plain-array copies: typed-array and
  // Array.prototype.slice allocations dominated its cost)
  const RmS = new Float64Array(9), IOS = new Float64Array(9), IdS = new Float64Array(9);
  function computeMassState(servo, rate) {
    const c = [0, 0, 0], cd = [0, 0, 0], cdd = [0, 0, 0];
    const IO = IOS; IO.set(Ifix);
    const Id = IdS; Id.fill(0);
    const h = [0, 0, 0], hd = [0, 0, 0];
    const parts = new Array(nA);
    let moving = false;
    for (let ia = 0; ia < nA; ia++) {
      const a = asm[ia];
      const d = servo ? servo[a.j] || 0 : 0, w = rate ? rate[a.j] || 0 : 0;
      const k = a.k, ct = Math.cos(d), st = Math.sin(d), t = 1 - ct, kx = k[0], ky = k[1], kz = k[2];
      const R0 = ct + t * kx * kx, R1 = t * kx * ky - st * kz, R2 = t * kx * kz + st * ky;
      const R3 = t * kx * ky + st * kz, R4 = ct + t * ky * ky, R5 = t * ky * kz - st * kx;
      const R6 = t * kx * kz - st * ky, R7 = t * ky * kz + st * kx, R8 = ct + t * kz * kz;
      const q0 = a.rel0[0], q1 = a.rel0[1], q2 = a.rel0[2];
      const r = a.r;
      r[0] = R0 * q0 + R1 * q1 + R2 * q2; r[1] = R3 * q0 + R4 * q1 + R5 * q2; r[2] = R6 * q0 + R7 * q1 + R8 * q2;
      const cj = a.c;
      cj[0] = a.p[0] + r[0]; cj[1] = a.p[1] + r[1]; cj[2] = a.p[2] + r[2];
      // I_j = R I0 Rᵀ
      const A = a.I0, Ij = a.I, Rm = RmS;
      Rm[0] = R0; Rm[1] = R1; Rm[2] = R2; Rm[3] = R3; Rm[4] = R4; Rm[5] = R5; Rm[6] = R6; Rm[7] = R7; Rm[8] = R8;
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
        let v = 0;
        for (let u = 0; u < 3; u++) { const Riu = Rm[3 * i + u]; if (!Riu) continue; for (let x = 0; x < 3; x++) v += Riu * A[3 * u + x] * Rm[3 * j + x]; }
        Ij[3 * i + j] = v;
      }
      const c2 = cj[0] * cj[0] + cj[1] * cj[1] + cj[2] * cj[2];
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) IO[3 * i + j] += Ij[3 * i + j] + a.m * ((i === j ? c2 : 0) - cj[i] * cj[j]);
      const fm = a.m / m;
      c[0] += fm * (cj[0] - a.c0[0]); c[1] += fm * (cj[1] - a.c0[1]); c[2] += fm * (cj[2] - a.c0[2]);
      // relative motion: ċ_j = w k × r, c̈_j = w² k × (k × r)
      const ve = a.cd, ac = a.cdd;
      ve[0] = w * (ky * r[2] - kz * r[1]); ve[1] = w * (kz * r[0] - kx * r[2]); ve[2] = w * (kx * r[1] - ky * r[0]);
      ac[0] = w * (ky * ve[2] - kz * ve[1]); ac[1] = w * (kz * ve[0] - kx * ve[2]); ac[2] = w * (kx * ve[1] - ky * ve[0]);
      parts[ia] = { c: [cj[0], cj[1], cj[2]], r: [r[0], r[1], r[2]], cd: [ve[0], ve[1], ve[2]], cdd: [ac[0], ac[1], ac[2]],
        I: [Ij[0], Ij[1], Ij[2], Ij[3], Ij[4], Ij[5], Ij[6], Ij[7], Ij[8]] };
      if (w === 0) continue;
      moving = true;
      cd[0] += fm * ve[0]; cd[1] += fm * ve[1]; cd[2] += fm * ve[2];
      cdd[0] += fm * ac[0]; cdd[1] += fm * ac[1]; cdd[2] += fm * ac[2];
      // İ_j = [ω_j]× I_j − I_j [ω_j]×  plus  m_j (2 c_j·ċ_j E − ċ_j c_jᵀ − c_j ċ_jᵀ)
      const wx = w * kx, wy = w * ky, wz = w * kz;
      const W = [0, -wz, wy, wz, 0, -wx, -wy, wx, 0];
      const cdot = 2 * (cj[0] * ve[0] + cj[1] * ve[1] + cj[2] * ve[2]);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
        let v = 0;
        for (let u = 0; u < 3; u++) v += W[3 * i + u] * Ij[3 * u + j] - Ij[3 * i + u] * W[3 * u + j];
        Id[3 * i + j] += v + a.m * ((i === j ? cdot : 0) - ve[i] * cj[j] - cj[i] * ve[j]);
      }
      // h_rel += I_j ω_j + m_j c_j × ċ_j;  ḣ_rel += ω_j × I_j ω_j + m_j c_j × c̈_j
      const Iwx = Ij[0] * wx + Ij[1] * wy + Ij[2] * wz, Iwy = Ij[3] * wx + Ij[4] * wy + Ij[5] * wz, Iwz = Ij[6] * wx + Ij[7] * wy + Ij[8] * wz;
      h[0] += Iwx + a.m * (cj[1] * ve[2] - cj[2] * ve[1]);
      h[1] += Iwy + a.m * (cj[2] * ve[0] - cj[0] * ve[2]);
      h[2] += Iwz + a.m * (cj[0] * ve[1] - cj[1] * ve[0]);
      hd[0] += wy * Iwz - wz * Iwy + a.m * (cj[1] * ac[2] - cj[2] * ac[1]);
      hd[1] += wz * Iwx - wx * Iwz + a.m * (cj[2] * ac[0] - cj[0] * ac[2]);
      hd[2] += wx * Iwy - wy * Iwx + a.m * (cj[0] * ac[1] - cj[1] * ac[0]);
    }
    // about the CG: I = I_O − m (|c|² E − c cᵀ);  İ −= m (2 c·ċ E − ċ cᵀ − c ċᵀ);  h_rel −= m c × ċ;  ḣ_rel −= m c × c̈
    const c2 = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) IO[3 * i + j] -= m * ((i === j ? c2 : 0) - c[i] * c[j]);
    if (moving) {
      const ccd = 2 * (c[0] * cd[0] + c[1] * cd[1] + c[2] * cd[2]);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Id[3 * i + j] -= m * ((i === j ? ccd : 0) - cd[i] * c[j] - c[i] * cd[j]);
      h[0] -= m * (c[1] * cd[2] - c[2] * cd[1]); h[1] -= m * (c[2] * cd[0] - c[0] * cd[2]); h[2] -= m * (c[0] * cd[1] - c[1] * cd[0]);
      hd[0] -= m * (c[1] * cdd[2] - c[2] * cdd[1]); hd[1] -= m * (c[2] * cdd[0] - c[0] * cdd[2]); hd[2] -= m * (c[0] * cdd[1] - c[1] * cdd[0]);
    }
    const Im = [[IO[0], IO[1], IO[2]], [IO[3], IO[4], IO[5]], [IO[6], IO[7], IO[8]]];
    return { c, cd, cdd, I: Im, Iinv: m3Inverse(Im), Id: moving ? [[Id[0], Id[1], Id[2]], [Id[3], Id[4], Id[5]], [Id[6], Id[7], Id[8]]] : null, h, hd, moving, parts };
  }
  const MS_REF = { c: [0, 0, 0], cd: [0, 0, 0], cdd: [0, 0, 0], I, Iinv, Id: null, h: [0, 0, 0], hd: [0, 0, 0], moving: false };

  const ambientC = (env) => (env && Number.isFinite(env.tempC) ? env.tempC : 25);

  // reusable state / derivative buffers (performance: Float64Array(N) lives outside the JS heap, ~10 allocations per step):
  // the RK4 workspace of step() and the evaluate() pair. Neither is re-entrant (step and evaluate never call themselves).
  const rkWs = rk4Workspace(N), stepX0 = new Float64Array(N), evalX = new Float64Array(N), evalDx = new Float64Array(N);

  /** State vector of `s` (into `out` when given: every element is written). */
  function pack(s, env, out) {
    const x = out || new Float64Array(N);
    x.set(s.pos, IP); x.set(s.vel, IV); x.set(s.q, IQ); x.set(s.omega, IW);
    x.set(s.rotorW, IR);
    x[IAH] = s.usedAh; x[IJ] = s.usedJ;
    x[IT] = Number.isFinite(s.battTempC) ? s.battTempC : ambientC(env);
    x[IEC] = s.usedChemJ || 0; x[IOH] = s.ohmicJ || 0; x[IRGM] = s.regenEscJ || 0; x[IRG] = s.regenAcceptedJ || 0;
    x[IDP] = s.regenDissipatedJ || 0; x[ISH] = s.shedJ || 0;
    x[IBO] = s.battStats && s.battStats.flags && s.battStats.flags.brownout ? 1 : 0;
    if (nAero) {
      // aerodynamic states (F15); absent / wrong size → NaN = not initialised (see header)
      const a = s.aeroState;
      if (a && a.length === nAero) x.set(a, IDS); else x.fill(NaN, IDS, N);
    }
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
    // pose-dependent mass properties (F07): CG offset c from the airframe origin O; airframe kinematics from the CG state
    const ms = nA ? massState(servo, servoRate) : MS_REF;
    const cOff = ms.c;
    const vO = nA ? vSub(vSub(vBody, vCross(w, cOff)), ms.cd) : vBody;   // velocity of O (body axes)
    const airVelO = nA ? vSub(vO, windBody) : airVelBody;
    const posO = nA ? vSub(pos, qRotate(q, cOff)) : pos;
    // aerodynamic moments of the assemblies about their pivots (shared scratch: valid until the next forces() call)
    const hingeAcc = nA ? hingeScr.fill(0) : null;

    const batt = env.battery;
    const Tamb = ambientC(env);
    const Tp = Number.isFinite(x[IT]) ? x[IT] : Tamb;
    const usedAh = x[IAH];
    // pack state: OCV from the conserved charge (electrochemical SoC), R from the pack temperature and the deliverable
    // SoC, operating limits (battery.js limitsAt); a minimal battery object without the conserved-charge API (tests)
    // falls back to the one-SoC helpers and no limits; no battery = stiff 25 V bus
    let E = 25, Rp = 0, soc = 1, socEc = 1, lim = NO_LIMITS;
    const qApi = !!(batt && batt.ocvQ && batt.limitsAt);
    if (qApi) {
      lim = batt.limitsAt(usedAh, Tp, limBuf);
      E = batt.ocvQ(usedAh); Rp = batt.packRQ(usedAh, Tp);
      soc = clamp(lim.socDel, 0, 1); socEc = 1 - usedAh / batt.nominalAh;
    } else if (batt) {
      soc = batt.soc(usedAh); socEc = soc; E = batt.packOCV(soc); Rp = batt.packR(soc);
    }

    // third row of R(q) (body → world z) for hub heights and axis tilt (ground effect)
    const qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const r20 = 2 * (qx * qz - qw * qy), r21 = 2 * (qy * qz + qw * qx), r22 = 1 - 2 * (qx * qx + qy * qy);

    const F = [0, 0, 0], M = [0, 0, 0], hRot = [0, 0, 0];
    const rotorStates = details ? new Array(nR) : rsRec;
    const rotorOut = details ? new Array(nR) : null;
    const wDot = new Float64Array(nR);
    let Pbus = 0;
    for (let i = 0; i < nR; i++) {
      const r = model.rotors[i];
      const { axis, hub } = rotorAxisAndHub(r, servo);
      const Om = Math.max(0, x[IR + i]);
      const vHub = vAdd(airVelO, vCross(w, hub));
      const ts = r.tiltServo;
      const tRate = servoRate && ts !== undefined && ts !== null && ts >= 0 ? servoRate[ts] || 0 : 0;
      if (tRate) {
        // hinge-induced hub velocity δ̇ k × (hub − pivot) (F06)
        const k = r.hinge || [0, -1, 0], pv = r.pivot || r.hub;
        vAccum(vHub, vCross(k, vSub(hub, pv)), tRate);
      }
      // ground effect: distance from the hub to the ground along −a (rotors thrusting upward only)
      const cz = -(r20 * axis[0] + r21 * axis[1] + r22 * axis[2]);
      let gd = Infinity;
      if (cz > GE_MIN_COS) {
        const hHub = -(posO[2] + r20 * hub[0] + r21 * hub[1] + r22 * hub[2]);
        gd = (hHub > 0 ? hHub : 0) / cz;
      }
      const a = rotorAero(r, Om, vHub, axis, rho, gd, details ? undefined : aeroRec[i]);
      const OmCmd = cmd ? cmd.rotorOmegaCmd[i] : 0;
      escPrepare(r, OmCmd, Om, a.Q, preps[i]);            // bus-voltage-independent ESC/governor part
      aeroBuf[i] = a; axisBuf[i] = axis; omBuf[i] = Om; gdBuf[i] = gd;
      vAccum(F, a.F);
      vAccum(M, vCross(hub, a.F));
      vAccum(M, a.Mhub);                                   // rigid-rotor hub moment
      if (hingeAcc && ts >= 0 && servoAsm[ts] >= 0) {
        // rotor aerodynamic moment about its assembly pivot (servo load, F22): (hub − p) × F + M_hub
        const pv = asm[servoAsm[ts]].p, j = 3 * ts;
        const dx = hub[0] - pv[0], dy = hub[1] - pv[1], dz = hub[2] - pv[2], f = a.F;
        hingeAcc[j] += dy * f[2] - dz * f[1] + a.Mhub[0];
        hingeAcc[j + 1] += dz * f[0] - dx * f[2] + a.Mhub[1];
        hingeAcc[j + 2] += dx * f[1] - dy * f[0] + a.Mhub[2];
      }
      const sJO = r.spin * r.J * Om;
      vAccum(hRot, axis, sJO);
      if (tRate && sJO !== 0) {
        // tilt gyroscopics: −s J Ω ȧ, ȧ = δ̇ k × a
        vAccum(M, vCross(r.hinge || [0, -1, 0], axis), -sJO * tRate);
      }
      if (details) {
        rotorStates[i] = { hub, axis, R: r.R, vi: a.vi, wakeDir: a.wakeDir, Vax: a.Vax, name: r.name };
        if (swirlOn) { rotorStates[i].Q = a.Q; rotorStates[i].rho = rho; rotorStates[i].spin = r.spin; rotorStates[i].V = vNorm(vHub); rotorStates[i].fold = a.foldFrac; }
      } else {
        const rs = rsRec[i];
        rs.hub = hub; rs.axis = axis; rs.R = r.R; rs.vi = a.vi; rs.wakeDir = a.wakeDir; rs.Vax = a.Vax; rs.name = r.name;
        if (swirlOn) { rs.Q = a.Q; rs.rho = rho; rs.spin = r.spin; rs.V = vNorm(vHub); rs.fold = a.foldFrac; }
      }
    }
    // ---- electrical network: simultaneous pack/bus/ESC solve at this rotor state (propulsion.solveBus), then the motor
    // currents, torques and rotor accelerations from the FINAL bus voltage
    const Pav = model.avionicsPowerW || 0;
    const bus = solveBus(preps, nR, { E, R: Rp, Photel: Pav, Vmin: lim.Vmin, IdisMax: lim.IdisMax, IchgMax: lim.IchgMax, Vmax: lim.Vmax, powered: !(x[IBO] > 0.5) }, {});
    const pw = bus.status !== 'brownout';
    let PescRegen = 0;
    for (let i = 0; i < nR; i++) {
      const r = model.rotors[i], a = aeroBuf[i], Om = omBuf[i], axis = axisBuf[i];
      const op = escAtBus(preps[i], bus.V, bus.k, pw, details ? null : opBuf[i]);
      let dOm = (op.Qm - a.Q) / r.J;
      if (Om <= 0 && dOm < 0) dOm = 0;                    // a stopped rotor cannot turn backwards (unilateral stop)
      wDot[i] = dOm;
      vAccum(M, axis, -r.spin * (a.Q + r.J * dOm));       // reaction torque on the airframe (= −s Q_m a)
      Pbus += op.Pbus;
      if (op.Pbus < 0) PescRegen -= op.Pbus;
      if (details) {
        const hub = rotorStates[i].hub;
        rotorOut[i] = { T: a.T, Q: a.Q, Qm: op.Qm, Omega: Om, I: op.I, Pbus: op.Pbus, duty: op.duty, V: op.Vapplied, axis, hub, vi: a.vi, F: a.F,
          Pmech: a.Pmech, H: a.Hvec, Mhub: a.Mhub, kGE: a.kGE, groundDist: gdBuf[i], braking: op.braking,
          // motor energy balance: Pelec (terminals) = Pshaft + Pcopper + Pnoload; Pesc = Pbus − Pelec (ESC loss, bus side)
          Pelec: op.Pelec, Pshaft: op.Pshaft, Pcopper: op.Pcopper, Pnoload: op.Pnoload, Pesc: op.Pesc, omegaDot: dOm, Ireq: preps[i].Ireq };
      }
    }
    const washAt = washFn(rotorStates);

    // reference wing angle of attack (for tail downwash)
    let alphaWing = 0, sigmaWing = 0;
    if (wingRef) {
      const Vx = airVelO[0], Vz = airVelO[2];
      alphaWing = Math.atan2(Vz, Vx) + (wingRef.incidence || 0);
      if (wingRef.tiltServo >= 0) alphaWing += servo[wingRef.tiltServo];
      sigmaWing = sigmoidBlend(alphaWing, wingRef.airfoil.alphaStall);
    }
    const ctx = { vBody: vO, omega: w, windBody, rho, servoPos: servo, servoRate, washAt, alphaWing, sigmaWing, hingeM: hingeAcc, noAlphaMean: true };
    // aerodynamic states (F15): dynamic when initialised, equilibrium output on request, static otherwise
    const dsActive = nAero > 0 && !dsInitBuf && x[IDS] === x[IDS];
    if (nAero > 0 && (dsActive || dsInitBuf)) {
      DS.x = x; DS.init = dsInitBuf; DS.dot = dsActive ? dsDot : null;
      if (dsActive) dsDot.fill(0);
      ctx.ds = DS;
    }
    const surfOut = details ? [] : null;
    let wingLiftBody = [0, 0, 0];
    let ksf = 0;
    for (const s of model.surfaces) {
      const det = details ? [] : undefined;
      if (ctx.ds) { ctx.dsOff = dsOffA[ksf]; ctx.dwOff = dwOffA[ksf]; ctx.dwArm = dwArmA[ksf]; }
      ksf++;
      const r = surfaceForces(s, ctx, det, details ? undefined : surfRec);
      vAccum(F, r.F); vAccum(M, r.M);
      if (hingeAcc && s.tiltServo >= 0 && servoAsm[s.tiltServo] >= 0) {
        // tilting surface: moment about its pivot M_O − p × F (F22)
        const pv = s.pivot || asm[servoAsm[s.tiltServo]].p, j = 3 * s.tiltServo, f = r.F;
        hingeAcc[j] += r.M[0] - (pv[1] * f[2] - pv[2] * f[1]);
        hingeAcc[j + 1] += r.M[1] - (pv[2] * f[0] - pv[0] * f[2]);
        hingeAcc[j + 2] += r.M[2] - (pv[0] * f[1] - pv[1] * f[0]);
      }
      if (s.group === 'wing' || s.group === 'rearwing' || s.group === 'canard') wingLiftBody = vAdd(wingLiftBody, r.F);
      if (details) surfOut.push({ name: s.name, group: s.group, F: r.F, M: r.M, strips: det, eps: r.eps, epsQS: r.epsQS });
    }
    const bd = bodyDragForces(model.bodies, ctx);
    vAccum(F, bd.F); vAccum(M, bd.M);

    // gear contact at the airframe points: x_O = x_cg − R c, v_O = v_cg − R (ω × c + ċ)
    const gear = nA ? contactForces(model.contacts, posO, q, qRotate(q, vO), w) : contactForces(model.contacts, pos, q, vel, w);
    vAccum(F, gear.F); vAccum(M, gear.M);
    // all moments so far are about O; about the CG: M_cg = M_O − c × F (gravity acts at the CG)
    if (nA) vAccum(M, vCross(cOff, F), -1);

    // pack temperature rate (cell I²R at the solved current) and the electrical record of this evaluation
    const Ibatt = bus.I, Vbus = bus.V;
    let Tdot = 0;
    if (qApi && batt.tempRateQ) Tdot = batt.tempRateQ(Tp, Ibatt, Tamb, usedAh);
    else if (batt && batt.tempRate) Tdot = batt.tempRate(Tp, Ibatt, Tamb, soc);
    const elec = bus;
    elec.E = E; elec.R = Rp; elec.PescRegen = PescRegen; elec.PescSum = Pbus;
    elec.IdisCont = lim.IdisCont; elec.IdisMax = lim.IdisMax; elec.IchgMax = lim.IchgMax; elec.Vcut = lim.Vcut; elec.Vmin = lim.Vmin;
    elec.Vmax = lim.Vmax; elec.exhausted = lim.exhausted; elec.full = lim.full; elec.socDel = lim.socDel;

    return { pos, vel, q, w, F, M, hRot, wDot, Pbus: bus.Pterm, Preq: bus.Preq, Ibatt, Vbus, soc, socEc, Tp, Tdot, elec, rotorStates, rotorOut, surfOut,
      gear, airVelBody, vBody, windBody, wingLiftBody, alphaWing, ms, hingeAcc, servo, servoRate, dsActive,
      // per-rotor buffers of THIS evaluation for hingeTorques (shared scratch: valid until the next forces() call)
      aeroBuf: nA ? aeroBuf : null, axisBuf: nA ? axisBuf : null, rotorOm: nA ? omBuf : null };
  }

  /** State derivative from a forces() result (into `out` when given: every element is written). */
  function derivFromForces(f, out) {
    const dx = out || new Float64Array(N);
    const aW = qRotate(f.q, vScale(f.F, 1 / m));
    dx[0] = f.vel[0]; dx[1] = f.vel[1]; dx[2] = f.vel[2];
    dx[3] = aW[0]; dx[4] = aW[1]; dx[5] = aW[2] + G0;
    const qd = qDerivative(f.q, f.w);
    dx[6] = qd[0]; dx[7] = qd[1]; dx[8] = qd[2]; dx[9] = qd[3];
    const ms = f.ms;
    let wd;
    if (!nA) {
      const Iw = m3MulV(I, f.w);
      const gyro = vCross(f.w, vAdd(Iw, f.hRot));
      wd = m3MulV(Iinv, vSub(f.M, gyro));
    } else {
      // I(δ) ω̇ = M_cg − ω × (I ω + h_rel + h_rot) − İ ω − ḣ_rel   (F07, see header)
      const Iw = m3MulV(ms.I, f.w);
      const rhs = vSub(f.M, vCross(f.w, vAdd(vAdd(Iw, f.hRot), ms.h)));
      if (ms.moving) { vAccum(rhs, m3MulV(ms.Id, f.w), -1); vAccum(rhs, ms.hd, -1); }
      wd = m3MulV(ms.Iinv, rhs);
    }
    dx[10] = wd[0]; dx[11] = wd[1]; dx[12] = wd[2];
    for (let i = 0; i < nR; i++) dx[IR + i] = f.wDot[i];
    dx[IAH] = f.Ibatt / 3600;
    dx[IJ] = f.Pbus;
    dx[IT] = f.Tdot;
    const e = f.elec;
    dx[IEC] = e.Pchem; dx[IOH] = e.Pohm; dx[IRGM] = e.PescRegen; dx[IRG] = e.Pterm < 0 ? -e.Pterm : 0;
    dx[IDP] = e.Pdump; dx[ISH] = e.Pshed; dx[IBO] = 0;
    if (nAero && f.dsActive) dx.set(dsDot, IDS);   // aerodynamic states (F15); 0 when static
    else if (out && nAero) dx.fill(0, IDS, N);
    return dx;
  }

  /** Static equilibrium of the aerodynamic states (F15) at the flow of state vector x (written into x in place). */
  function initAeroStates(x, servo, servoRate, cmd, env) {
    const buf = new Float64Array(nAero);
    dsInitBuf = buf;
    try { forces(x, servo, servoRate, cmd, env, false); } finally { dsInitBuf = null; }
    x.set(buf, IDS);
  }

  /**
   * RK4 right-hand side over one step [t0, t0 + dt]: the servo angles move linearly from servo0 to servo1
   * (rate = servoRate, may be null when nothing moves).
   */
  function derivFactory(servo0, servo1, servoRate, cmd, env, t0, dt, onStage) {
    const moving = servoRate !== null && servo0 !== servo1;
    return (t, x, out) => {
      let sv = servo1;
      if (moving) {
        const fr = dt > 0 ? clamp((t - t0) / dt, 0, 1) : 1;
        sv = new Float64Array(nS);
        for (let j = 0; j < nS; j++) sv[j] = servo0[j] + fr * (servo1[j] - servo0[j]);
      }
      const f = forces(x, sv, servoRate, cmd, env, false);
      const dx = derivFromForces(f, out);
      if (onStage) onStage(f, dx);
      return dx;
    };
  }

  /**
   * Torque (N·m about +k_j) that each tilt servo must apply to its assembly at the evaluation `f` with state derivative
   * `dx` (see header, TILT-SERVO LOADS), servo accelerations `acc` (rad/s², may be null). Writes `outStatic` (without the
   * δ̈ inertia term I_k δ̈) and `outTotal` (Float64Array(nS); servos without an assembly: 0).
   */
  function hingeTorques(f, dx, acc, outStatic, outTotal) {
    outStatic.fill(0); if (outTotal) outTotal.fill(0);
    if (!nA) return;
    // scalar form (allocation-free: evaluated at every RK4 stage)
    const ms = f.ms, w = f.w, c = ms.c, w0 = w[0], w1 = w[1], w2 = w[2];
    const a0 = dx[10], a1 = dx[11], a2 = dx[12];
    const im = 1 / m, fs0 = f.F[0] * im, fs1 = f.F[1] * im, fs2 = f.F[2] * im;   // specific force (non-gravitational), body
    const rate = f.servoRate, mcd = ms.cd, mcdd = ms.cdd, HA = f.hingeAcc;
    for (let ia = 0; ia < nA; ia++) {
      const a = asm[ia], P = ms.parts[ia];
      const j = a.j, k = a.k, k0 = k[0], k1 = k[1], k2 = k[2], dd = rate ? rate[j] || 0 : 0;
      const cj = P.c, r = P.r, Ij = P.I;
      // rotational: k·[I_j α + ω' × I_j ω'], ω' = ω + δ̇ k, α = ω̇ + δ̇ ω × k (δ̈ = 0: static part)
      const wa0 = w0 + dd * k0, wa1 = w1 + dd * k1, wa2 = w2 + dd * k2;
      const al0 = a0 + dd * (w1 * k2 - w2 * k1), al1 = a1 + dd * (w2 * k0 - w0 * k2), al2 = a2 + dd * (w0 * k1 - w1 * k0);
      const I0 = Ij[0] * al0 + Ij[1] * al1 + Ij[2] * al2, I1 = Ij[3] * al0 + Ij[4] * al1 + Ij[5] * al2, I2 = Ij[6] * al0 + Ij[7] * al1 + Ij[8] * al2;
      const J0 = Ij[0] * wa0 + Ij[1] * wa1 + Ij[2] * wa2, J1 = Ij[3] * wa0 + Ij[4] * wa1 + Ij[5] * wa2, J2 = Ij[6] * wa0 + Ij[7] * wa1 + Ij[8] * wa2;
      let tau = k0 * (I0 + wa1 * J2 - wa2 * J1) + k1 * (I1 + wa2 * J0 - wa0 * J2) + k2 * (I2 + wa0 * J1 - wa1 * J0);
      // translational: k·[(c_j − p) × m_j (a_cj − g)], a_cj − g = f + ω̇×ρ + ω×(ω×ρ) + 2ω×(ċ_j − ċ) + (c̈_j − c̈), ρ = c_j − c
      const p0 = cj[0] - c[0], p1 = cj[1] - c[1], p2 = cj[2] - c[2];
      const wp0 = w1 * p2 - w2 * p1, wp1 = w2 * p0 - w0 * p2, wp2 = w0 * p1 - w1 * p0;
      const v0 = P.cd[0] - mcd[0], v1 = P.cd[1] - mcd[1], v2 = P.cd[2] - mcd[2];
      const e0 = fs0 + (a1 * p2 - a2 * p1) + (w1 * wp2 - w2 * wp1) + 2 * (w1 * v2 - w2 * v1) + (P.cdd[0] - mcdd[0]);
      const e1 = fs1 + (a2 * p0 - a0 * p2) + (w2 * wp0 - w0 * wp2) + 2 * (w2 * v0 - w0 * v2) + (P.cdd[1] - mcdd[1]);
      const e2 = fs2 + (a0 * p1 - a1 * p0) + (w0 * wp1 - w1 * wp0) + 2 * (w0 * v1 - w1 * v0) + (P.cdd[2] - mcdd[2]);
      tau += a.m * (k0 * (r[1] * e2 - r[2] * e1) + k1 * (r[2] * e0 - r[0] * e2) + k2 * (r[0] * e1 - r[1] * e0));
      // spinning rotors on the assembly: k·(ω × h_spin) + s (Q + J Ω̇)(k·a)
      if (f.aeroBuf) {
        const ro = a.rotorsOn;
        for (let n = 0; n < ro.length; n++) {
          const ri = ro[n], rr = model.rotors[ri], ax = f.axisBuf[ri];
          const sJO = rr.spin * rr.J * f.rotorOm[ri];
          const kwa = k0 * (w1 * ax[2] - w2 * ax[1]) + k1 * (w2 * ax[0] - w0 * ax[2]) + k2 * (w0 * ax[1] - w1 * ax[0]);
          tau += sJO * kwa + rr.spin * (f.aeroBuf[ri].Q + rr.J * f.wDot[ri]) * (k0 * ax[0] + k1 * ax[1] + k2 * ax[2]);
        }
      }
      // aerodynamic moment about the pivot
      const hj = 3 * j;
      tau -= k0 * HA[hj] + k1 * HA[hj + 1] + k2 * HA[hj + 2];
      outStatic[j] += tau;
      if (outTotal) outTotal[j] += tau + a.Ik * (acc ? acc[j] || 0 : 0);
    }
  }

  /** Hinge-level torque–speed line of tilt servo s (F22): { Ts (stall torque, N·m), Wn (no-load speed, rad/s), V, act }. */
  function servoLine(s) {
    const a = s.actuator;
    if (!a || !(a.stallTorque > 0) || !(a.noLoadSpeed > 0)) return null;
    const V = (a.supplyV > 0 ? a.supplyV : a.Vnom) / (a.Vnom > 0 ? a.Vnom : 1);
    const N = a.linkageRatio > 0 ? a.linkageRatio : 1, eta = a.efficiency > 0 ? Math.min(1, a.efficiency) : 1;
    return { Ts: a.stallTorque * V * N * eta, Wn: (a.noLoadSpeed * V) / N, V: V * (a.Vnom > 0 ? a.Vnom : 1), act: a };
  }
  const servoLines = model.servos.map((sv) => (sv.kind === 'tilt' ? servoLine(sv) : null));

  /**
   * Servo step: first-order lag + rate limit + travel clamp; a tilt servo with an actuator model is further limited by its
   * torque–speed line under the hinge load `load` (static hinge torque, N·m about +k, end of the previous step) and the
   * assembly inertia I_k: τ_s (1 − ω/ω_nl) ≥ load + I_k (ω − ω0)/dt, i.e. ω ∈ [ω_min, ω_max] with
   *   ω_max = (τ_s − load + I_k ω0/dt)/(τ_s/ω_nl + I_k/dt),  ω_min = (−τ_s − load + I_k ω0/dt)/(τ_s/ω_nl + I_k/dt)
   * (a load beyond the stall torque back-drives the servo along the same line). `info` (optional) receives the per-servo
   * saturation flag and the delivered torque / speed.
   */
  function stepServos(servo, servoCmd, dt, load, rate0, info) {
    const out = new Float64Array(nS);
    for (let j = 0; j < nS; j++) {
      // the record is read every step: fault injection replaces model.servos[j] (sim/faults.js); the line follows it
      const s = model.servos[j];
      const tgt = clamp(servoCmd ? servoCmd[j] : s.init ?? 0, s.min, s.max);
      const tau = Math.max(s.tau ?? 0.03, 1e-4);
      let d = (tgt - servo[j]) * (1 - Math.exp(-dt / tau));
      const lim = (s.rate ?? 5) * dt;
      d = clamp(d, -lim, lim);
      const ln = isTilt[j] ? (s.actuator === (servoLines[j] && servoLines[j].act) ? servoLines[j] : servoLine(s)) : null;
      if (ln && dt > 0) {
        const Ik = servoIk[j], w0 = rate0 ? rate0[j] || 0 : 0, TL = load ? load[j] || 0 : 0;
        const den = ln.Ts / ln.Wn + Ik / dt, base = (Ik * w0) / dt - TL;
        const wMax = (ln.Ts + base) / den, wMin = (-ln.Ts + base) / den;
        const wd = d / dt, wc = wd > wMax ? wMax : wd < wMin ? wMin : wd;
        if (info) {
          info.sat[j] = wc !== wd ? 1 : 0;
          info.torque[j] = TL + (Ik * (wc - w0)) / dt;
          info.Ts[j] = ln.Ts;
        }
        if (wc !== wd) d = wc * dt;
        // the first-order lag reaches its target only asymptotically: a servo of a moving assembly within SERVO_SNAP of
        // an unclipped target is put on it, so a resting assembly really rests (no endless 1e-60 rad "motion" that would
        // re-evaluate the multibody terms every stage)
        else if (servoAsm[j] >= 0 && Math.abs(tgt - servo[j] - d) < SERVO_SNAP) d = tgt - servo[j];
      } else if (info) { info.sat[j] = 0; info.torque[j] = 0; info.Ts[j] = 0; }
      out[j] = clamp(servo[j] + d, s.min, s.max);
    }
    return out;
  }

  /** Electrical current / power of tilt servo j delivering hinge torque tq (N·m) at rate w (linear current model, F22). */
  function servoElec(j, tq, w) {
    const ln = servoLines[j];
    if (!ln) return { I: 0, P: 0, frac: 0 };
    const a = ln.act, frac = Math.abs(tq) / ln.Ts, Vr = ln.V / (a.Vnom > 0 ? a.Vnom : ln.V);
    const Is = (a.stallCurrent > 0 ? a.stallCurrent : 0) * Vr, I0 = a.idleCurrent > 0 ? a.idleCurrent : 0;
    const Ia = I0 + Math.max(0, Is - I0) * frac;
    return { I: Ia, P: ln.V * Ia, frac, Pmech: tq * w };
  }
  /**
   * Cumulative tilt-servo statistics (per servo index; non-tilt servos stay 0): peak |hinge torque| over the RK4 stages
   * (peakHingeNm, incl. the assembly inertia × the step's servo acceleration I_k δ̈ — a rate change within one physics step
   * is an impulse-like δ̈, so this part depends on dt), peak |static hinge torque| (peakStaticNm: the load the servo must
   * hold / move against, without I_k δ̈), peak torque fraction of the hinge stall torque, peak mechanical / electrical power, electrical energy, time limited by
   * the torque–speed line (saturated) and time with a static load beyond the stall torque (overload / back-driven).
   */
  function updateServoStats(prev, dt, rate, hPeak, hMean, hLast, sinfo, hsPeak) {
    const st = prev && prev.peakHingeNm ? {
      peakHingeNm: prev.peakHingeNm.slice(), peakStaticNm: prev.peakStaticNm ? prev.peakStaticNm.slice() : new Float64Array(nS), peakTorqueFrac: prev.peakTorqueFrac.slice(),
      peakPmechW: prev.peakPmechW.slice(), peakPelecW: prev.peakPelecW.slice(), energyJ: prev.energyJ.slice(),
      timeSaturatedS: prev.timeSaturatedS.slice(), timeOverloadS: prev.timeOverloadS.slice(),
      peakRate: prev.peakRate.slice(), steps: prev.steps,
    } : newServoStats(nS);
    for (let j = 0; j < nS; j++) {
      if (!servoLines[j] || servoAsm[j] < 0) continue;
      const ln = servoLines[j];
      if (hPeak[j] > st.peakHingeNm[j]) st.peakHingeNm[j] = hPeak[j];
      if (hsPeak && hsPeak[j] > st.peakStaticNm[j]) st.peakStaticNm[j] = hsPeak[j];
      const e = servoElec(j, hMean[j], rate[j]);
      const fr = hPeak[j] / ln.Ts;
      if (fr > st.peakTorqueFrac[j]) st.peakTorqueFrac[j] = fr;
      const pm = Math.abs(hMean[j] * rate[j]);
      if (pm > st.peakPmechW[j]) st.peakPmechW[j] = pm;
      if (e.P > st.peakPelecW[j]) st.peakPelecW[j] = e.P;
      st.energyJ[j] += e.P * dt;
      if (sinfo && sinfo.sat[j]) st.timeSaturatedS[j] += dt;
      if (Math.abs(hLast[j]) > ln.Ts) st.timeOverloadS[j] += dt;
      const ar = Math.abs(rate[j]);
      if (ar > st.peakRate[j]) st.peakRate[j] = ar;
    }
    st.steps = (st.steps || 0) + 1;
    return st;
  }

  /** evaluate() tilt-servo load records (see the evaluate() output comment). */
  function servoLoadReport(f, dx, state) {
    if (!nA) return [];
    const hs = new Float64Array(nS), ht = new Float64Array(nS);
    hingeTorques(f, dx, state.servoAcc || null, hs, ht);
    const outRec = [];
    for (let j = 0; j < nS; j++) {
      if (servoAsm[j] < 0) continue;
      const ln = servoLines[j], w = state.servoRate ? state.servoRate[j] || 0 : 0;
      const e = servoElec(j, ht[j], w);
      outRec.push({ servo: j, name: model.servos[j].name, hingeNm: ht[j], staticNm: hs[j], stallNm: ln ? ln.Ts : null, noLoadSpeed: ln ? ln.Wn : null,
        rate: w, torqueFrac: ln ? Math.abs(ht[j]) / ln.Ts : null, currentA: e.I, PelecW: e.P, PmechW: ht[j] * w,
        saturated: !!(state.servoSat && state.servoSat[j]), overload: ln ? Math.abs(hs[j]) > ln.Ts : false });
    }
    return outRec;
  }

  /** Static hinge torques (N·m, servo load) at `state` (one extra evaluation; used when state.servoLoad is absent). */
  function servoLoadAt(state, cmd, env) {
    const out = new Float64Array(nS);
    if (!nA) return out;
    const x = pack(state, env);
    const f = forces(x, state.servo, state.servoRate || null, cmd, env, false);
    hingeTorques(f, derivFromForces(f), null, out, null);
    return out;
  }

  function aeroStateOut(x1) {
    const a = x1.slice(IDS, N);
    for (let j = 0; j < nSepStates; j++) a[j] = a[j] < 0 ? 0 : a[j] > 1 ? 1 : a[j];
    return a;
  }

  /** Wing separation measures (F15) of a detailed forces() result: q·A-weighted over the 'wing' / 'rearwing' strips. */
  function wingSeparation(f) {
    let num = 0, numS = 0, den = 0;
    if (f.surfOut) {
      for (let k = 0; k < f.surfOut.length; k++) {
        const so = f.surfOut[k];
        if ((so.group !== 'wing' && so.group !== 'rearwing') || !so.strips) continue;
        const ms = model.surfaces[k];
        for (let i = 0; i < so.strips.length; i++) {
          const d = so.strips[i], wq = (d.q || 0) * (ms && ms.strips[i] ? ms.strips[i].area : 1);
          num += wq * (d.sigma || 0); numS += wq * (d.sigmaStatic ?? d.sigma ?? 0); den += wq;
        }
      }
    }
    return den > 0 ? { dyn: num / den, stat: numS / den } : { dyn: 0, stat: 0 };
  }

  const api = {
    model, nR, nS, N,
    /** Aerodynamic-state layout and switches (F15): { dynamicStall, downwashLag, nStates, base (index in the RK4 vector) }. */
    aeroStates: { dynamicStall: dynStall, downwashLag: dwLag, nStates: nAero, nSeparation: nSepStates, base: IDS,
      stripOffsets: Array.from(dsOffA), downwashOffsets: Array.from(dwOffA), downwashArms: Array.from(dwArmA) },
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
        // electrical energy accumulators (J): chemical E·I, ohmic I²R, regeneration produced by the ESCs / accepted by the
        // pack / dissipated (surplus beyond the charge limit), unserved (shed) load; battStats: protection state + extrema
        usedChemJ: 0, ohmicJ: 0, regenEscJ: 0, regenAcceptedJ: 0, regenDissipatedJ: 0, shedJ: 0, battStats: newBattStats(),
        ...(nA ? { servoStats: newServoStats(nS) } : {}),
        // aerodynamic states (F15): null = static equilibrium of the flow at the first step (see header)
        aeroState: null,
      };
    },
    /**
     * CG height (NED z, the state's pos[2]) at which the lowest gear contact touches the ground for attitude q at servo
     * positions `servo` (default: the servos' init positions; the CG offset of moving assemblies is included, F07).
     */
    restingZ(q = [1, 0, 0, 0], servo) {
      let maxZ = -Infinity;
      for (const c of model.contacts) maxZ = Math.max(maxZ, qRotate(q, c.pos)[2]);
      const zO = isFinite(maxZ) ? -maxZ : 0;
      if (!nA) return zO;
      const sv = servo || Float64Array.from(model.servos.map((sv0) => sv0.init ?? 0));
      return zO + qRotate(q, massState(sv, null).c)[2];
    },
    /**
     * Pose-dependent mass properties at servo positions (F07): { cg (offset from the body origin), inertia (about the CG),
     * hRel (relative angular momentum of the assemblies about the CG), cgRate ċ, and for constant servo rates (δ̈ = 0)
     * cgAcc c̈, inertiaRate İ (zeros when nothing moves), hRelRate ḣ_rel }.
     */
    massProperties(servo, rate = null) {
      const msx = nA ? massState(servo, rate) : MS_REF;
      return { cg: msx.c.slice(), inertia: msx.I.map((r) => r.slice()), hRel: msx.h.slice(), cgRate: msx.cd.slice(),
        cgAcc: msx.cdd.slice(), inertiaRate: msx.Id ? msx.Id.map((r) => r.slice()) : [[0, 0, 0], [0, 0, 0], [0, 0, 0]], hRelRate: msx.hd.slice() };
    },
    /** Static hinge torques the tilt servos must apply at `state` (N·m about +hinge; Float64Array per servo). */
    servoLoadAt,
    step(state, cmd, env, dt) {
      const servo0 = state.servo;
      const rate0 = state.servoRate || ZERO_RATE;
      // tilt-servo load: explicit discrete state (static hinge torque at the end of the previous step); computed from the
      // state only when absent (first step of a fresh state)
      let load = null;
      if (nA) load = state.servoLoad instanceof Float64Array && state.servoLoad.length === nS ? state.servoLoad : servoLoadAt(state, cmd, env);
      const sinfo = nA ? { sat: new Uint8Array(nS), torque: new Float64Array(nS), Ts: new Float64Array(nS) } : null;
      const servo = stepServos(servo0, cmd && cmd.servoCmd, dt, load, rate0, sinfo);
      const servoRate = new Float64Array(nS);
      let moving = false;
      for (let j = 0; j < nS; j++) { servoRate[j] = (servo[j] - servo0[j]) / dt; if (servoRate[j] !== 0) moving = true; }
      const x0 = pack(state, env, stepX0);
      if (nAero && !(x0[IDS] === x0[IDS])) initAeroStates(x0, servo0, state.servoRate || null, cmd, env);
      let servoAcc = null;
      if (nA) {
        servoAcc = new Float64Array(nS);
        let changed = false;
        for (let j = 0; j < nS; j++) { servoAcc[j] = (servoRate[j] - (rate0[j] || 0)) / dt; if (servoAsm[j] >= 0 && servoAcc[j] !== 0) changed = true; }
        if (changed) {
          // internal impulse of the servos at the step boundary conserves H: ω⁺ = ω⁻ − I⁻¹ (h_rel(δ̇⁺) − h_rel(δ̇⁻))
          const m0 = massState(servo0, rate0), m1 = massState(servo0, servoRate);
          const dw = m3MulV(m0.Iinv, vSub(m1.h, m0.h));
          x0[IW] -= dw[0]; x0[IW + 1] -= dw[1]; x0[IW + 2] -= dw[2];
        }
      }
      const stages = [];
      const hs = nA ? new Float64Array(nS) : null, ht = nA ? new Float64Array(nS) : null;
      const hPeak = nA ? new Float64Array(nS) : null, hMean = nA ? new Float64Array(nS) : null, hLast = nA ? new Float64Array(nS) : null;
      const hsPeak = nA ? new Float64Array(nS) : null;
      let nst = 0;
      const deriv = derivFactory(servo0, servo, moving ? servoRate : null, cmd, env, state.t, dt, (f, dx) => {
        stages.push(f.elec);
        if (nA) {
          hingeTorques(f, dx, servoAcc, hs, ht);
          const wgt = RK4W[nst] ?? 0.25;
          for (let j = 0; j < nS; j++) {
            const a = Math.abs(ht[j]); if (a > hPeak[j]) hPeak[j] = a; hMean[j] += wgt * ht[j];
            const b = Math.abs(hs[j]); if (b > hsPeak[j]) hsPeak[j] = b;
          }
          hLast.set(hs);
          nst++;
        }
      });
      const x1 = rk4StepInto(deriv, state.t, x0, dt, rkWs);   // rkWs.out: copied into the new state below
      if (stages.length) lastIbatt = stages[stages.length - 1].I;
      const battStats = updateBattStats(state.battStats, stages, dt, x1[IAH], x1[IT], x1[IBO] > 0.5, env);
      const servoStats = nA ? updateServoStats(state.servoStats, dt, servoRate, hPeak, hMean, hLast, sinfo, hsPeak) : state.servoStats;
      const q = qNormalize([x1[6], x1[7], x1[8], x1[9]]);
      const rotorW = new Float64Array(nR);
      for (let i = 0; i < nR; i++) rotorW[i] = Math.max(0, x1[IR + i]);
      return {
        t: state.t + dt,
        pos: [x1[0], x1[1], x1[2]], vel: [x1[3], x1[4], x1[5]], q,
        omega: [x1[10], x1[11], x1[12]], rotorW, servo, servoRate,
        usedAh: x1[IAH], usedJ: x1[IJ], battTempC: x1[IT],
        usedChemJ: x1[IEC], ohmicJ: x1[IOH], regenEscJ: x1[IRGM], regenAcceptedJ: x1[IRG], regenDissipatedJ: x1[IDP], shedJ: x1[ISH],
        battStats,
        // tilt-servo load state (F22): static hinge torque at the end of the step (next step's servo limit), servo
        // acceleration of this step, saturation flags, cumulative statistics
        ...(nA ? { servoLoad: hLast, servoAcc, servoHinge: hMean, servoSat: sinfo.sat, servoStats } : {}),
        // aerodynamic states (F15): separation states clamped to [0, 1] (projection of the RK4 result), downwash angles
        aeroState: nAero ? aeroStateOut(x1) : null,
      };
    },
    /** Full evaluation for sensors/telemetry. */
    evaluate(state, cmd, env) {
      const x = pack(state, env, evalX);
      const sr = state.servoRate || null;
      const f = forces(x, state.servo, sr, cmd, env, true);
      const dx = derivFromForces(f, evalDx);   // scratch: everything returned below is copied out of it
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
      const el = f.elec;
      const bst = state.battStats;
      const wsep = wingSeparation(f);
      const wShare = clamp(1 - rotorLiftUp / (m * G0), 0, 1);
      return {
        Fbody: f.F, Mbody: f.M, specificForce,
        omegaDot: [dx[10], dx[11], dx[12]], vDotNED: [dx[3], dx[4], dx[5]],
        airVelBody: f.airVelBody, airspeed: V, alpha, beta,
        rotors: f.rotorOut, rotorStates: f.rotorStates, surfaces: f.surfOut, gear: f.gear,
        Pbus: f.Pbus, Ibatt: f.Ibatt, Vbatt: f.Vbus, soc: f.soc,
        // battery thermal state and current rating (exceedance is reported, not enforced)
        battTempC: f.Tp, battTempRate: f.Tdot, battImax: Imax, battIcell: batt && batt.P ? f.Ibatt / batt.P : f.Ibatt,
        battOverCurrent: Math.abs(f.Ibatt) > Imax, battCurrentRatio: Number.isFinite(Imax) ? Math.abs(f.Ibatt) / Imax : 0,
        // power limited = the bus protection is shedding motor load (requested > delivered)
        battPowerLimited: el.Pshed > 1e-6,
        // conserved-charge state (F19): usedAh drawn, electrochemical SoC (OCV); soc above = deliverable fraction at T_pack
        usedAh: state.usedAh, socEc: f.socEc, battOCV: el.E, battR: el.R,
        rotorOmegaDot: Array.from(f.wDot),
        // electrical network record (F01/F02): bus solve status ('ok' | 'limited' | 'regen-limited' | 'brownout'), active
        // limit, shed factor k, requested vs delivered power, terminal / chemical / ohmic / dissipated power, solver
        // residual, the operating limits in force and the protection state of the last physics step
        elec: {
          status: el.status, limit: el.limit, Vbus: el.V, Ibatt: el.I, k: el.k, Preq: el.Preq, Pdelivered: el.Pload, Pshed: el.Pshed,
          Photel: el.Phot, Pterm: el.Pterm, Pchem: el.Pchem, Pohm: el.Pohm, Pdump: el.Pdump, PescRegen: el.PescRegen,
          residualW: el.residualW, residualRel: el.residualRel, iterations: el.iterations,
          limits: { IdisCont: el.IdisCont, IdisMax: el.IdisMax, IchgMax: el.IchgMax, Vcut: el.Vcut, Vmin: el.Vmin, Vmax: el.Vmax },
          exhausted: el.exhausted, full: el.full, socDel: el.socDel,
        },
        battProtection: bst ? bst.state : 'ok',
        wingLift: wingLiftUp, rotorLift: rotorLiftUp, alphaWing: f.alphaWing,
        nz: -specificForce[2] / G0,
        // pose-dependent mass properties (F07): CG offset from the body origin (body axes, m), inertia about the CG
        cgOffset: f.ms.c.slice(), inertiaCG: f.ms.I.map((r) => r.slice()),
        // tilt-servo loads (F22): per tilt servo with an assembly { servo, name, hingeNm (torque the servo must apply
        // about +hinge, incl. the assembly inertia × δ̈ of the last step), staticNm, stallNm, noLoadSpeed, rate, torqueFrac,
        // currentA, PelecW, PmechW, saturated (rate limited by the torque–speed line in the last step), overload }
        servoLoads: servoLoadReport(f, dx, state),
        servoStats: state.servoStats || null,
        // wing separation / stall load (F15): q·A-weighted separated fraction of the lift-carrying wing ('wing', 'rearwing')
        // from the separation actually used by the forces (dynamic state when model.aero.dynamicStall; = static otherwise)
        // and from the static blend at the instantaneous α; stallLoad = separation × wing share of the weight
        // (1 − rotor vertical thrust / W, clamped to [0, 1]); aeroModel: switches and whether the states were active
        wingSeparation: wsep.dyn, wingSeparationStatic: wsep.stat,
        stallLoad: wsep.dyn * wShare, stallLoadStatic: wsep.stat * wShare,
        aeroModel: { dynamicStall: dynStall, downwashLag: dwLag, flapStall: aeroOpt.flapStall !== false, statesActive: !!f.dsActive },
        // time derivative of state.aeroState (layout: api.aeroStates; null while the states are not initialised), e.g. for
        // a linearisation that includes the aerodynamic states
        aeroStateDot: nAero && f.dsActive ? dx.slice(IDS, N) : null,
      };
    },
    /**
     * { Fbody, Mbody } of evaluate(state, cmd, env), bit-identical: the same forces() evaluation without the per-element
     * detail records and the telemetry (performance: the trim Jacobian's finite-difference columns read nothing else).
     */
    wrench(state, cmd, env) {
      const f = forces(pack(state, env, evalX), state.servo, state.servoRate || null, cmd, env, false);
      return { Fbody: f.F, Mbody: f.M };
    },
    /**
     * Static equilibrium of the aerodynamic states (F15) at the flow of `state` (separation states = static attached
     * weight, downwash angles = quasi-steady value): what step() starts from when state.aeroState is null. null when the
     * model has no aerodynamic states.
     */
    aeroEquilibrium(state, cmd, env) {
      if (!nAero) return null;
      const x = pack({ ...state, aeroState: null }, env);
      initAeroStates(x, state.servo, state.servoRate || null, cmd, env);
      return x.slice(IDS, N);
    },
    /**
     * Actuator-only force/moment for control-effectiveness computation: rotor thrusts `T` acting along
     * their axes at servo positions `servo` (with reaction torque ratio kQ) plus all lifting surfaces at
     * those servo positions, at the current kinematic state. Returns { F, M } in body frame. Controller-side model:
     * moments about the body origin, fixed-geometry kinematics (no CG shift, no hinge-rate flow); the wake selectors of
     * the surfaces are honoured exactly as in the plant (F08).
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
      const washAt = rotorStates ? washFn(rotorStates) : undefined;
      let alphaWing = 0, sigmaWing = 0;
      if (wingRef) {
        const av = vSub(vBody, windBody);
        alphaWing = Math.atan2(av[2], av[0]) + (wingRef.incidence || 0) + (wingRef.tiltServo >= 0 ? servo[wingRef.tiltServo] : 0);
        sigmaWing = sigmoidBlend(alphaWing, wingRef.airfoil.alphaStall);
      }
      const ctx = { vBody, omega: state.omega, windBody, rho: env.rho, servoPos: servo, washAt, alphaWing, sigmaWing, noAlphaMean: true };
      for (const s of model.surfaces) {
        const r = surfaceForces(s, ctx, undefined, surfRec);
        vAccum(F, r.F); vAccum(M, r.M);
      }
      return { F, M };
    },
    surfacesWrench(state, env, servo, rotorStates, surfaceIdx) {
      const q = state.q;
      const vBody = qRotateInv(q, state.vel);
      const windBody = qRotateInv(q, env.windNED || [0, 0, 0]);
      const washAt = rotorStates ? washFn(rotorStates) : undefined;
      let alphaWing = 0, sigmaWing = 0;
      if (wingRef) {
        const av = vSub(vBody, windBody);
        alphaWing = Math.atan2(av[2], av[0]) + (wingRef.incidence || 0) + (wingRef.tiltServo >= 0 ? servo[wingRef.tiltServo] : 0);
        sigmaWing = sigmoidBlend(alphaWing, wingRef.airfoil.alphaStall);
      }
      const ctx = { vBody, omega: state.omega, windBody, rho: env.rho, servoPos: servo, washAt, alphaWing, sigmaWing, noAlphaMean: true };
      const F = [0, 0, 0], M = [0, 0, 0];
      for (const k of surfaceIdx) {
        const r = surfaceForces(model.surfaces[k], ctx, undefined, surfRec);
        vAccum(F, r.F); vAccum(M, r.M);
      }
      return { F, M };
    },
    /** Deprecated no-op (kept for API compatibility): the bus is solved without a current guess (F01). */
    setBatteryCurrentHint() {},
    /** Pack current of the last RK4 stage of the last step (information only; it does not enter any evaluation). */
    get lastIbatt() { return lastIbatt; },
  };
  return api;
}

// ------------------------------------------------------------------------------------------ battery protection / stats
// Discrete protection states with hysteresis and the electrical extrema at RK4-stage resolution (physics audit F02/F29),
// updated once per physics step from the four stage records of propulsion.solveBus:
//   warning (cutoff)   any stage below the OPERATING cutoff Vcut; cleared when the end-of-step voltage is ≥ Vcut + 0.1 V/cell
//   warning (current)  any stage above the continuous discharge rating; cleared below 95 % of it
//   limiting           the bus solve shed motor load (current / voltage floor / maximum power) in any stage
//   regen-limited      regeneration beyond the charge acceptance was dissipated in any stage
//   brownout (latched) a stage could not serve even the avionics load above the absolute floor (charge exhausted / OCV
//                      below the floor) → BMS disconnect: every ESC open, no avionics; released only when the deliverable
//                      charge is back above the exhaustion band AND the OCV is ≥ S·(V_min,cell + 0.3 V)
// Times are integrated with the RK4 stage weights (1/6, 1/3, 1/3, 1/6); counts are entries into a state.
const RK4W = [1 / 6, 1 / 3, 1 / 3, 1 / 6];
/** Empty tilt-servo statistics record for nS servos (see updateServoStats in createPhysics). */
export function newServoStats(nS) {
  const z = () => new Float64Array(nS);
  return { peakHingeNm: z(), peakStaticNm: z(), peakTorqueFrac: z(), peakPmechW: z(), peakPelecW: z(), energyJ: z(), timeSaturatedS: z(), timeOverloadS: z(), peakRate: z(), steps: 0 };
}
export function newBattStats() {
  return {
    state: 'ok', flags: { warnV: false, warnI: false, limiting: false, regen: false, brownout: false },
    events: { cutoffWarning: 0, currentWarning: 0, currentLimiting: 0, voltageLimiting: 0, powerLimiting: 0, regenLimiting: 0, brownout: 0 },
    peakDischargeA: 0, peakChargeA: 0, minLoadedV: Infinity, maxResidualW: 0, maxResidualRel: 0, maxIterations: 0, minShedK: 1,
    timeAboveContS: 0, timeCurrentLimitS: 0, timeVoltageLimitS: 0, timePowerLimitS: 0, timeBelowCutoffS: 0, timeRegenLimitedS: 0,
    timeBrownoutS: 0, maxPdumpW: 0, maxPshedW: 0, steps: 0,
  };
}
export function updateBattStats(prev, stages, dt, usedAh, TpC, wasBrownout, env) {
  const p = prev || newBattStats();
  const st = { ...p, flags: { ...p.flags }, events: { ...p.events } };
  const n = stages.length;
  if (!n) return st;
  const batt = env.battery;
  const S = batt && batt.S ? batt.S : 1;
  let anyLow = false, anyHighI = false, anyLim = false, anyRegen = false, anyBrown = false, limKind = null;
  for (let k = 0; k < n; k++) {
    const e = stages[k], w = (n === 4 ? RK4W[k] : 1 / n) * dt;
    if (e.I > st.peakDischargeA) st.peakDischargeA = e.I;
    if (-e.I > st.peakChargeA) st.peakChargeA = -e.I;
    const brown = e.status === 'brownout';
    if (!brown && e.V < st.minLoadedV) st.minLoadedV = e.V;
    const ar = Math.abs(e.residualW);
    if (ar > st.maxResidualW) st.maxResidualW = ar;
    if (e.residualRel > st.maxResidualRel) st.maxResidualRel = e.residualRel;
    if (e.iterations > st.maxIterations) st.maxIterations = e.iterations;
    if (e.k < st.minShedK) st.minShedK = e.k;
    if (e.Pdump > st.maxPdumpW) st.maxPdumpW = e.Pdump;
    if (e.Pshed > st.maxPshedW) st.maxPshedW = e.Pshed;
    if (e.I > e.IdisCont * (1 + 1e-9)) { st.timeAboveContS += w; anyHighI = true; }
    if (!brown && e.V < e.Vcut) { st.timeBelowCutoffS += w; anyLow = true; }
    if (e.status === 'limited') {
      anyLim = true; limKind = e.limit;
      if (e.limit === 'current') st.timeCurrentLimitS += w; else if (e.limit === 'voltage') st.timeVoltageLimitS += w; else st.timePowerLimitS += w;
    }
    if (e.status === 'regen-limited') { st.timeRegenLimitedS += w; anyRegen = true; }
    if (brown) { st.timeBrownoutS += w; anyBrown = true; }
  }
  const last = stages[n - 1], f = st.flags, ev = st.events;
  // warnings with hysteresis
  if (anyLow && !f.warnV) { f.warnV = true; ev.cutoffWarning++; } else if (f.warnV && !anyLow && last.V >= last.Vcut + 0.1 * S) f.warnV = false;
  if (anyHighI && !f.warnI) { f.warnI = true; ev.currentWarning++; } else if (f.warnI && !anyHighI && last.I < 0.95 * last.IdisCont) f.warnI = false;
  if (anyLim && !f.limiting) { ev[limKind === 'current' ? 'currentLimiting' : limKind === 'voltage' ? 'voltageLimiting' : 'powerLimiting']++; }
  f.limiting = anyLim;
  if (anyRegen && !f.regen) ev.regenLimiting++;
  f.regen = anyRegen;
  // brownout latch: entered on a stage-level brownout while powered; released with hysteresis (see above)
  if (!f.brownout && anyBrown && !wasBrownout) { f.brownout = true; ev.brownout++; }
  else if (f.brownout && batt && batt.ocvQ) {
    const sDel = 1 - usedAh / batt.capacityAhAt(Number.isFinite(TpC) ? TpC : 25);
    if (sDel > 2 * EXHAUST_BAND && batt.ocvQ(usedAh) >= S * ((batt.minCellV ?? 2.5) + 0.3)) f.brownout = false;
  }
  st.steps = p.steps + 1;
  st.state = f.brownout ? 'brownout' : f.limiting ? `${limKind || 'current'}-limiting` : f.regen ? 'regen-limited' : f.warnV || f.warnI ? 'warning' : 'ok';
  return st;
}

export { G0, DEG };
