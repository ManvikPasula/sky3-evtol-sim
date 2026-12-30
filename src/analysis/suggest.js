// Configuration hints from the model and from flown results: where the CG sits against the static-margin band, how
// evenly the hover rotors are loaded, and what a flight summary (transitions, energy, thermal, flown loads, avionics
// mounts) says about the airframe, avionics or mass layout (docs/CAD_AND_SUGGESTIONS.md).
//
//   massReport(model, { trim })                → mass, CG (datum), %MAC, neutral point, static margin, hover thrust per
//                                                rotor, hover throttle, thrust imbalance, T/W, inertia, components
//                                                (the numbers of `node scripts/parts.js report`)
//   suggestionTargets(model)                   → the default targets (static-margin band, CG target, limits)
//   suggestChanges(model, { summary, trim, targets, log, verify }) → [{ id, severity, area, title, detail, evidence,
//                                                change, expected? }]
//   optimizePlacement(components, { movable, targetCg, fixedMass, weights, ballastAt }) → minimum-movement placement
//   applyChange(params, change)                → a copy of the design params with a suggestion's change applied
//
// WORDING (CLAUDE.md "no aggregate winner"): every item is a hint with its evidence and one concrete option; several
// options for the same problem are listed separately, and none is called the best. The team decides.
//
// FRAMES. Positions are the datum frame (front wing-root quarter chord, body FRD axes, m) unless stated: change.delta is
// a displacement in body FRD (x forward, y right, z down). The model's components are about the CG; massReport adds
// model.cgDatum back. massReport.cg is the δ = 0 (hover-pose for tilt-rotors) CG; the static margin is the builder's,
// at the cruise-pose CG (builder.js header, physics audit F07): dSM/dx_cg = 1/c̄.
//
// CG FOLLOWER. The builder places the generated wiring + misc allowance at the CG of the known masses (builder.js
// "wiring + misc"), so it moves with the CG: a move of item i by Δx shifts the CG by m_i Δx / (M − m_wiring), not / M.
// massReport marks that component `follow: true`; optimizePlacement drops followers (the CG of the rest IS the CG).
//
// OPTIMAL PLACEMENT (exact). minimise Σ w_i |d_i|² s.t. Σ m_i d_i = M_eff (c_target − c) and lo_i ≤ d_i ≤ hi_i. The
// problem separates by axis; per axis the KKT conditions give d_i = clamp(λ m_i / w_i, lo_i, hi_i) with one multiplier
// λ, and g(λ) = Σ m_i d_i(λ) is piecewise linear and non-decreasing: λ is found exactly from the sorted breakpoints
// (an active-set solution without iteration). A target outside [Σ m lo, Σ m hi] is infeasible: then every item sits at
// the bound on that side, which is the unique least-squares CG solution. An axis whose target is null is left free
// (d = 0 unless a bound forces a move).
//
// VERIFICATION. With `verify` (default true) and model.params present, every move / mass / parameter option is applied to
// a copy of the params and the vehicle is rebuilt (≈ 10 ms per build): `expected` then holds the rebuilt static margin,
// %MAC, T/W, packaging check, … (expected.verified = true), and single-item CG moves are refined by one secant step so
// the rebuilt static margin lands on the aim (the neutral-point estimate moves a little with the CG). Thermal, loads and
// flight items cannot be verified without re-flying: their `expected` holds first-order estimates (expected.verified false).
//
// RULES AND THRESHOLDS (defaults in suggestionTargets; each threshold's source in brackets):
//   cg          SM outside 5–25 % MAC [SKY3-007, requirements.js]: warn (critical when SM ≤ 0); aim = band edge ± 3 % MAC.
//               Options: move each movable item alone (battery / payload / avionics, CAD parts with those roles) if it fits
//               its free packaging interval; the minimum-movement combination (optimizePlacement); nose or tail ballast
//               (mass.extra / mass.extraX). CG outside the wing root chord band (builder cgWithinWing): warn.
//   hover       moment-balanced T/W < 1.3 → critical [SKY3-008]; T/W < 1.8 → warn [SKY3-009a]; hover thrust utilisation
//               spread (max − min)/mean of T_hover/T_max > 0.15 → info. Options: CG shift to the capacity-weighted thrust
//               centre (equal utilisation), higher motor KV for the most loaded group (T ∝ (KV·V)² at the same prop), one
//               more series cell. A hover trim (trim: trimHover result) that is infeasible → critical; utilisation > 0.85 → warn.
//   transition  crash → critical; quad-chute / abort events → warn (knob by event type and reason); front-transition
//               altitude loss or back-transition balloon > 3 m, stalled-lift load at V ≥ 1.1 V_s > 0.25, steady-cruise
//               speed margin < 1.15 V_s (critical < 1.0) [scripts/validate.js LIMITS]; attitude deviation > 30° warn,
//               > 45° critical; touchdown > 1.5 m/s [SKY3-020]; airborne load factor > 2.5 g [SKY3-004]; gust hold
//               > 4 m [SKY3-009b]; actuator saturation (log frames, saturation > 0.98) > 5 % of a phase.
//   power       pack over-current episode > 10 s → critical, any time above the continuous rating → warn (option: more
//               parallel cells, P' = ⌈P · I_cell,peak / I_cont⌉); brownout / below cutoff → critical; tip Mach > 0.7 → warn;
//               tilt-servo overload → warn (stall torque ≥ peak hinge moment / 0.6).
//   endurance   finished run with deliverable charge left < 20 % → warn (< 5 % critical) [SKY3-001 reserve]: shorten the
//               cruise by ΔWh / (cruise W / 60) min, or add parallel strings (energy scaled by (m'/m)^1.5 for rotor-borne
//               phases and m'/m for cruise); > 50 % left after a run of ≥ 10 min → info (fewer strings, never below the
//               strings the flown peak pack current needs at the cell's continuous rating).
//   thermal     node peak ≥ limit → critical, ≥ warn level → warn, within 10 K of it → info [thermal.js limits]. Required
//               conductance factor k = (T_peak − T_amb)/(T_target − T_amb), T_target = warn − 10 K: ESC in the bay → move
//               it to the slipstream, ESC in the slipstream → k × cooling area; winding / stator → motor with R_m / k;
//               battery → P' = ⌈k P⌉ (pack heat ∝ 1/P); bay → k × inlet area.
//   loads       flown MoS < 0 → critical, < 0.25 → warn; fatigue flights-to-failure < 1000 → warn; gear MoS < 0 →
//               warn. Option: bending capacity × (1 + 0.25)/(1 + MoS) (thin-wall tube: wall thickness × that), or the
//               manoeuvre at the peak time (its phase).
//   avionics    IMU lever arm > 2 cm → info (EKF2_IMU_POS_*), > 0.25 m → warn; magnetometer interference from the hover
//               motor currents and the pack current (sensors/mag.js dipole model, RSS of the sources): heading error
//               ≥ 1.5° info, ≥ 3° warn, ≥ 10° critical (option: raise it until < 1°, mast ≤ 0.3 m); GNSS lever arm → info
//               (EKF2_GPS_POS_*); GNSS antenna within 0.15 m of a companion computer / radio / camera → warn; antenna below
//               the fuselage top → warn. IMU and magnetometer findings that rest on the assumed default mount
//               (sensors/suite.js: avionics bay + mast; no CAD sensor part) are reported one severity level lower.
//   structure   builder packaging check failed → warn.
//
// DEVIATIONS / LIMITS. Hints only: thresholds are the project's requirement and validation gates where they exist and
// engineering defaults otherwise (marked in suggestionTargets). Thermal / loads / flight knobs are first-order
// heuristics: re-fly to confirm. No DOM / fs: runs in Node and the browser.

import { G0, rodrigues, rotateAboutPivot } from '../core/math.js';
import { kvToKt } from '../physics/motor.js';
import { THERMAL_DEFAULTS } from '../physics/thermal.js';
import { buildVehicle, staticThrustToWeight } from '../vehicle/builder.js';
import { sensorMountsFromModel } from '../vehicle/parts.js';

const DEG = Math.PI / 180;
const r3 = (x) => (x == null || !Number.isFinite(x) ? x : +x.toFixed(3));
const r4 = (x) => (x == null || !Number.isFinite(x) ? x : +x.toFixed(4));
const mm = (x) => `${(x * 1000).toFixed(0)} mm`;
const pct = (x, d = 1) => `${(100 * x).toFixed(d)} %`;
const deepCopy = (o) => JSON.parse(JSON.stringify(o));
const isObj = (v) => v && typeof v === 'object' && !Array.isArray(v);
function merge(a, b) {
  const o = { ...a };
  for (const [k, v] of Object.entries(b || {})) o[k] = isObj(v) && isObj(a[k]) ? merge(a[k], v) : v;
  return o;
}
const MOVABLE_GROUPS = new Set(['battery', 'payload', 'avionics']);
const GEN_BOX = { battery: null, payload: null, avionics: [0.16, 0.10, 0.05] };   // avionics box: builder.js / packagingCheck

// ------------------------------------------------------------------------------------------ mass report

/** Hover-pose rotor axes and hubs (body frame about the CG), as builder.js hoverAxes. */
function hoverAxes(model) {
  return model.rotors.map((r) => {
    if (r.tiltServo >= 0) {
      const s = model.servos[r.tiltServo];
      const d = s.hoverAngle ?? s.init ?? 0;
      return { axis: rodrigues(r.axis, r.hinge, d), hub: rotateAboutPivot(r.hub, r.pivot, r.hinge, d) };
    }
    return { axis: r.axis.slice(), hub: r.hub.slice() };
  });
}
const upAxis = (model) => ((model.vtolType || '').startsWith('tail') ? [1, 0, 0] : [0, 0, -1]);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

/**
 * The mass / balance numbers of `node scripts/parts.js report` for one built vehicle (shared by the CLI and the GUI).
 * @param {object} model built vehicle (buildVehicle)
 * @param {{trim?:object}} [opts] trim: a hover trim (analysis/trim.js trimHover) → hoverThrottle from its duty
 */
export function massReport(model, { trim = null } = {}) {
  const d = model.derived || {};
  const cg = model.cgDatum.slice();
  const shares = Array.isArray(d.hoverShares) ? d.hoverShares.slice() : model.rotors.map(() => 0);
  const Tstat = Array.isArray(d.staticThrust) ? d.staticThrust.slice() : model.rotors.map(() => 0);
  const ha = hoverAxes(model), up = upAxis(model);
  let tw = null;
  try { tw = staticThrustToWeight(model); } catch { tw = null; }
  const rotors = model.rotors.map((r, i) => {
    const T = shares[i] || 0, Tm = Tstat[i] || 0, frac = Tm > 0 ? T / Tm : null;
    let throttle = null, current = null;
    const pr = tw && tw.perRotor[i];
    if (pr && pr.T > 0 && r.motor && frac != null) {
      // Q ∝ Ω² ∝ T at the static operating line: I = I0 + (I_full − I0)·T/T_full, duty = (K_t Ω + I R_m)/V_bus
      const Kt = kvToKt(r.motor.Kv), I0 = r.motor.I0 ?? 0;
      current = I0 + (pr.I - I0) * frac;
      throttle = Math.min(1, (Kt * pr.Omega * Math.sqrt(frac) + current * r.motor.Rm) / tw.Vbus);
    }
    return {
      name: r.name, role: r.role, group: r.group, hub: [0, 1, 2].map((k) => ha[i].hub[k] + cg[k]), axis: ha[i].axis,
      hoverThrust: T, staticThrust: Tm, hoverThrustFrac: frac, hoverThrottle: throttle, hoverCurrentA: current,
      vertical: Math.max(0, dot(ha[i].axis, up)),
    };
  });
  const hov = rotors.filter((r) => r.role !== 'cruise' && r.hoverThrust > 1e-3 * model.mass * G0 && r.hoverThrustFrac != null);
  const fr = hov.map((r) => r.hoverThrustFrac);
  const mean = fr.length ? fr.reduce((a, b) => a + b, 0) / fr.length : 0;
  const thrustImbalance = fr.length > 1 && mean > 0 ? (Math.max(...fr) - Math.min(...fr)) / mean : 0;
  let hoverThrottle = rotors.map((r) => r.hoverThrottle), hoverThrottleSource = 'estimate';
  if (trim && Array.isArray(trim.duty)) { hoverThrottle = trim.duty.slice(); hoverThrottleSource = 'trim'; }
  const components = (model.components || []).map((c) => ({
    name: c.name, group: c.group, role: c.role || null, mass: c.mass, pos: [c.pos[0] + cg[0], c.pos[1] + cg[1], c.pos[2] + cg[2]],
    dims: c.dims ? c.dims.slice() : null, cad: !!c.cad, ...(Number.isInteger(c.tiltServo) ? { tiltServo: c.tiltServo } : {}),
    follow: c.group === 'wiringMisc' && !c.cad, massFrac: c.mass / model.mass,
  }));
  return {
    model: model.id, mass: model.mass, cg, cgDatum: cg, cgMacPct: d.cgPercentMAC, cgPercentMAC: d.cgPercentMAC, cgMacPctCruise: d.cgPercentMACCruise,
    neutralPoint: d.neutralPointX, mac: d.mac, macLE: d.macLE, staticMargin: d.staticMargin, staticMarginRefPose: d.staticMarginRefPose,
    cgWithinWing: d.cgWithinWing, cgShiftCruiseMm: d.cgShiftCruiseMm,
    hoverThrustPerRotor: shares, hoverShares: shares, staticThrustPerRotor: Tstat,
    hoverThrustFrac: rotors.map((r) => r.hoverThrustFrac), hoverThrottle, hoverThrottleSource,
    thrustImbalance, TW: d.TW, TWbalanced: d.TWbalanced, TWsag: d.TWsag, inertia: model.inertia,
    rotors, components, packaging: d.packaging || null, sensorMounts: sensorMountsFromModel(model),
  };
}

// ------------------------------------------------------------------------------------------ targets

/** Default targets and limits the GUI shows (and suggestChanges uses unless overridden). */
export function suggestionTargets(model) {
  const d = model.derived || {};
  const sm = { min: 0.05, max: 0.25, target: 0.15, aimBuffer: 0.03, source: 'SKY3-007 static margin 5–25 % MAC (requirements.js); target = band centre; aim = band edge ± 3 % MAC (default)' };
  const dx = Number.isFinite(d.staticMargin) && d.mac > 0 ? (sm.target - d.staticMargin) * d.mac : 0;
  const cgTarget = [model.cgDatum[0] + dx, 0, model.cgDatum[2]];
  return {
    staticMargin: sm,
    cgTarget, cgMacPctTarget: Number.isFinite(d.cgPercentMAC) ? d.cgPercentMAC - (100 * dx) / d.mac : null,
    hover: { TWmin: 1.8, TWbalancedMin: 1.3, utilisationWarn: 0.85, imbalanceInfo: 0.15, source: 'SKY3-009a T/W ≥ 1.8, SKY3-008 balanced ≥ 1.3; imbalance and utilisation thresholds are defaults' },
    flight: { altLossM: 3, balloonM: 3, stallLoad: 0.25, speedMargin: 1.15, attitudeWarnDeg: 30, attitudeCriticalDeg: 45, touchdownVz: 1.5, loadG: 2.5, gustFailM: 4, saturationFrac: 0.05, source: 'scripts/validate.js LIMITS, SKY3-004/-020/-009b; attitude and saturation thresholds are defaults' },
    power: { overCurrentS: 10, tipMach: 0.7, servoStallFrac: 0.6, source: 'simulator RESULT_LIMITS; servo margin default' },
    endurance: { reserveSoc: 0.2, criticalSoc: 0.05, highSoc: 0.5, surplusMinMissionS: 600, source: 'SKY3-001 20 % reserve; 5 % / 50 % / 600 s defaults' },
    thermal: { marginK: 10, limits: THERMAL_DEFAULTS.limits, source: 'thermal.js limits (warn / limit, °C); 10 K margin default' },
    loads: { mosWarn: 0.25, mosCritical: 0, flightsToFailureMin: 1000, source: 'flownLoads.js MoS ≥ 0 passes; 0.25 and 1000 flights defaults' },
    avionics: { imuInfoM: 0.02, imuWarnM: 0.25, refRateDegS: 90, magHorizontalGauss: 0.2, magInfoDeg: 1.5, magWarnDeg: 3, magCriticalDeg: 10, magAimDeg: 1, magMastMaxM: 0.3, gnssRfClearanceM: 0.15, source: 'engineering defaults (sensors/mag.js interference model)' },
  };
}

// ------------------------------------------------------------------------------------------ optimal placement

/** Exact minimum-movement solution on one axis (see header). Returns { d:[...], feasible }. */
function solveAxis(m, w, lo, hi, b) {
  const n = m.length;
  const gAt = (lam) => { let s = 0; for (let i = 0; i < n; i++) s += m[i] * Math.min(hi[i], Math.max(lo[i], (lam * m[i]) / w[i])); return s; };
  let sLo = 0, sHi = 0;
  for (let i = 0; i < n; i++) { sLo += m[i] * lo[i]; sHi += m[i] * hi[i]; }
  const tol = 1e-12 * (Math.abs(sLo) + Math.abs(sHi) + Math.abs(b) + 1e-12);
  if (b <= sLo + tol) return { d: lo.slice(), feasible: b >= sLo - tol };
  if (b >= sHi - tol) return { d: hi.slice(), feasible: b <= sHi + tol };
  // breakpoints of g(λ): λ = lo_i w_i / m_i and hi_i w_i / m_i (items with m_i = 0 never move)
  const bp = [];
  for (let i = 0; i < n; i++) if (m[i] > 0) { bp.push((lo[i] * w[i]) / m[i], (hi[i] * w[i]) / m[i]); }
  bp.sort((a, c) => a - c);
  let a = bp[0], ga = gAt(a);
  for (let k = 1; k < bp.length; k++) {
    const c = bp[k], gc = gAt(c);
    if (gc >= b) {
      const lam = gc > ga ? a + ((b - ga) * (c - a)) / (gc - ga) : c;
      return { d: m.map((mi, i) => Math.min(hi[i], Math.max(lo[i], (lam * mi) / w[i]))), feasible: true };
    }
    a = c; ga = gc;
  }
  return { d: hi.slice(), feasible: false };
}

/**
 * Minimum-movement placement of movable components for a CG target (exact; see header).
 * @param {{name:string, mass:number, pos:number[], follow?:boolean}[]} components kg, m (datum)
 * @param {{movable:{name:string, min:number[], max:number[]}[], targetCg:(number|null)[], fixedMass?:boolean,
 *          weights?:Object<string,number>|number[], ballastAt?:number[]}} opts
 * @returns {{positions:Object<string,number[]>, cg:number[], residual:number[], moves:{name:string, delta:number[]}[],
 *            feasible:boolean, feasibleAxes:boolean[], ballast?:{mass:number, pos:number[]}}}
 */
export function optimizePlacement(components, { movable = [], targetCg, fixedMass = true, weights = null, ballastAt = null } = {}) {
  const comps = components.filter((c) => !c.follow && c.mass > 0);
  const M = comps.reduce((s, c) => s + c.mass, 0);
  if (!(M > 0)) throw new Error('optimizePlacement: no mass');
  const cg0 = [0, 1, 2].map((k) => comps.reduce((s, c) => s + c.mass * c.pos[k], 0) / M);
  const tgt = Array.isArray(targetCg) ? targetCg : [targetCg, null, null];
  const mov = movable.map((mv, j) => {
    const c = comps.find((x) => x.name === mv.name);
    if (!c) throw new Error(`optimizePlacement: movable '${mv.name}' is not a component`);
    const w = Array.isArray(weights) ? weights[j] : weights && weights[mv.name] != null ? weights[mv.name] : 1;
    if (!(w > 0)) throw new Error(`optimizePlacement: weight of '${mv.name}' must be > 0`);
    const lo = [0, 1, 2].map((k) => (mv.min && Number.isFinite(mv.min[k]) ? mv.min[k] : c.pos[k]) - c.pos[k]);
    const hi = [0, 1, 2].map((k) => (mv.max && Number.isFinite(mv.max[k]) ? mv.max[k] : c.pos[k]) - c.pos[k]);
    for (let k = 0; k < 3; k++) if (lo[k] > hi[k]) throw new Error(`optimizePlacement: '${mv.name}' has min > max on axis ${'xyz'[k]}`);
    return { c, w, lo, hi };
  });
  const d = mov.map(() => [0, 0, 0]);
  const feasibleAxes = [true, true, true];
  for (let k = 0; k < 3; k++) {
    const m = mov.map((x) => x.c.mass), w = mov.map((x) => x.w), lo = mov.map((x) => x.lo[k]), hi = mov.map((x) => x.hi[k]);
    let res;
    if (tgt[k] == null || !Number.isFinite(tgt[k])) res = { d: mov.map((_, i) => Math.min(hi[i], Math.max(lo[i], 0))), feasible: true };
    else res = solveAxis(m, w, lo, hi, M * (tgt[k] - cg0[k]));
    feasibleAxes[k] = res.feasible;
    res.d.forEach((v, i) => { d[i][k] = v; });
  }
  const positions = {};
  mov.forEach((x, i) => { positions[x.c.name] = [0, 1, 2].map((k) => x.c.pos[k] + d[i][k]); });
  const cg = [0, 1, 2].map((k) => cg0[k] + mov.reduce((s, x, i) => s + x.c.mass * d[i][k], 0) / M);
  const residual = [0, 1, 2].map((k) => (tgt[k] == null || !Number.isFinite(tgt[k]) ? 0 : cg[k] - tgt[k]));
  const out = {
    positions, cg, residual, moves: mov.map((x, i) => ({ name: x.c.name, delta: d[i].slice() })).filter((mv) => mv.delta.some((v) => Math.abs(v) > 1e-12)),
    feasible: feasibleAxes.every(Boolean), feasibleAxes,
  };
  // ballast alternative (fixedMass false): the point mass at ballastAt that removes the remaining x residual
  if (!fixedMass && Array.isArray(ballastAt) && Number.isFinite(tgt[0]) && Math.abs(residual[0]) > 1e-12) {
    const den = ballastAt[0] - tgt[0];
    const mb = Math.abs(den) > 1e-9 ? (M * (tgt[0] - cg[0])) / den : NaN;
    if (mb > 0) out.ballast = { mass: mb, pos: ballastAt.slice() };
  }
  return out;
}

// ------------------------------------------------------------------------------------------ params edits

function setPath(obj, path, value) {
  const keys = path.replace(/\[(\d+)\]/g, '.$1').split('.');
  let o = obj;
  for (let i = 0; i < keys.length - 1; i++) {
    if (o[keys[i]] == null || typeof o[keys[i]] !== 'object') o[keys[i]] = /^\d+$/.test(keys[i + 1]) ? [] : {};
    o = o[keys[i]];
  }
  o[keys[keys.length - 1]] = value;
}
function getPath(obj, path) {
  return path.replace(/\[(\d+)\]/g, '.$1').split('.').reduce((o, k) => (o == null ? undefined : o[k]), obj);
}

/**
 * A copy of design params with a suggestion's change applied (move / mass / param kinds; swap / note return a plain copy;
 * simulator options such as thermal.* are not design params and are skipped).
 */
export function applyChange(params, change) {
  const p = deepCopy(params);
  if (!change) return p;
  const one = (c) => {
    if (!c.param || /^(thermal|sim|px4)\./.test(c.param) || /^[A-Z0-9_]+$/.test(c.param)) return;
    const mItem = /^parts\.items\[(\d+)\]\.pos$/.exec(c.param);
    if (mItem && Array.isArray(c.delta)) {
      const it = p.parts.items[+mItem[1]];
      it.pos = it.pos.map((v, k) => v + c.delta[k]);
    } else if (c.to !== undefined) setPath(p, c.param, c.to);
  };
  if (change.kind === 'move' || change.kind === 'mass' || change.kind === 'param') {
    for (const c of change.moves || [change]) one(c);
    for (const [k, v] of Object.entries(change.params || {})) setPath(p, k, v);
  }
  return p;
}

function rebuild(model, change) {
  if (!model.params) return null;
  try { return buildVehicle(applyChange(model.params, change)); } catch { return null; }
}
function expectedOf(m2, extra = {}) {
  const d = m2.derived;
  return {
    verified: true, mass: r4(m2.mass), cg: m2.cgDatum.map(r4), staticMargin: r4(d.staticMargin), cgMacPct: r3(d.cgPercentMAC), TW: r3(d.TW), TWbalanced: r3(d.TWbalanced),
    packagingOk: d.packaging ? d.packaging.ok : null, packagingIssues: d.packaging ? d.packaging.issues.slice() : [], ...extra,
  };
}

// ------------------------------------------------------------------------------------------ movable items

/** Movable mass items with their x bounds (fuselage interior, free of the other packaging boxes) and param paths. */
function movableItems(model, rep) {
  const p = model.params || {};
  const f = p.fuselage || null;
  const items = [];
  const boxes = [];
  for (const c of rep.components) {
    if (!c.dims) continue;
    if (MOVABLE_GROUPS.has(c.group) || ['battery', 'payload', 'avionics'].includes(c.role)) boxes.push(c);
  }
  rep.components.forEach((c) => {
    const isMov = (!c.cad && MOVABLE_GROUPS.has(c.group) && c.name === c.group) || (c.cad && (['battery', 'payload', 'avionics'].includes(c.role) || MOVABLE_GROUPS.has(c.group)));
    if (!isMov || !(c.mass > 0)) return;
    let param = null;
    if (!c.cad) {
      if (c.group === 'battery' && p.battery && p.battery.autoPosition) return;   // the builder places it
      param = `${c.group}.x`;
    } else if (p.parts && Array.isArray(p.parts.items)) {
      const i = p.parts.items.findIndex((it) => it.name === c.name);
      if (i < 0) return;
      param = `parts.items[${i}].pos`;
    } else return;
    const dims = c.dims || GEN_BOX[c.group] || [0.05, 0.05, 0.05];
    let lo = c.pos[0] - 0.05, hi = c.pos[0] + 0.05;
    if (f && Number.isFinite(f.xNose) && Number.isFinite(f.length)) {
      const inside = Math.abs(c.pos[1]) <= f.width / 2 && c.pos[0] <= f.xNose && c.pos[0] >= f.xNose - f.length;
      if (inside) { lo = f.xNose - f.length + dims[0] / 2 + 0.02; hi = f.xNose - dims[0] / 2 - 0.05; }   // builder battery clamp margins
    }
    // free interval along x against the other boxes that overlap in y and z
    const forb = [];
    for (const o of boxes) {
      if (o === c || !o.dims) continue;
      const ov = [1, 2].every((k) => Math.abs(o.pos[k] - c.pos[k]) < (o.dims[k] + dims[k]) / 2 - 1e-9);
      if (!ov) continue;
      const half = (o.dims[0] + dims[0]) / 2;
      if (Math.abs(o.pos[0] - c.pos[0]) < half - 1e-9) continue;   // already overlapping: not a constraint here
      forb.push([o.pos[0] - half, o.pos[0] + half]);
    }
    for (const [a, b] of forb) {
      if (b <= c.pos[0]) lo = Math.max(lo, b);
      else if (a >= c.pos[0]) hi = Math.min(hi, a);
    }
    if (lo > c.pos[0]) lo = c.pos[0];
    if (hi < c.pos[0]) hi = c.pos[0];
    items.push({ name: c.name, mass: c.mass, pos: c.pos.slice(), dims, param, cad: c.cad, lo, hi, from: c.cad ? null : getPath(p, param) });
  });
  return items.sort((a, b) => b.mass - a.mass);
}

const followMass = (rep) => rep.components.filter((c) => c.follow).reduce((s, c) => s + c.mass, 0);

function moveChange(it, dx) {
  const delta = [dx, 0, 0];
  return it.cad ? { kind: 'move', component: it.name, delta, param: it.param } : { kind: 'move', component: it.name, delta, param: it.param, from: r4(it.from), to: r4(it.from + dx) };
}

// ------------------------------------------------------------------------------------------ rules

function cgRules(model, rep, T, out, verify) {
  const S = T.staticMargin, sm = rep.staticMargin;
  if (!Number.isFinite(sm) || !(rep.mac > 0)) return;
  if (rep.cgWithinWing === false) {
    out.push({ id: 'cg-outside-wing-chord', severity: 'warn', area: 'cg', title: 'CG outside the wing root chord band',
      detail: `The CG (${mm(rep.cg[0])} datum x, ${rep.cgMacPct.toFixed(1)} % MAC) lies outside the wing root chord band the builder checks. See the static-margin items for moves.`,
      evidence: { cgX: r4(rep.cg[0]), cgMacPct: r3(rep.cgMacPct) }, change: { kind: 'note' } });
  }
  if (sm >= S.min && sm <= S.max) return;
  const aim = sm < S.min ? S.min + S.aimBuffer : S.max - S.aimBuffer;
  const dxCg = (aim - sm) * rep.mac;
  const sev = sm <= 0 ? 'critical' : 'warn';
  const Meff = rep.mass - followMass(rep);
  const dir = dxCg > 0 ? 'forward' : 'aft';
  const ev = { staticMargin: r4(sm), band: [S.min, S.max], aim: r4(aim), requiredCgShiftM: r4(dxCg), mac: r4(rep.mac), cgMacPct: r3(rep.cgMacPct), neutralPoint: r4(rep.neutralPoint), effectiveMassKg: r4(Meff) };
  out.push({ id: 'cg-static-margin', severity: sev, area: 'cg', title: `Static margin ${pct(sm)} MAC is outside ${pct(S.min, 0)}–${pct(S.max, 0)}`,
    detail: `${sm <= 0 ? 'The CG is behind the neutral point: unstable in wing-borne flight. ' : sm < S.min ? 'Low margin: little pitch stiffness in cruise. ' : 'High margin: heavy elevator trim and drag in cruise. '}Bringing it to ${pct(aim)} MAC needs the CG ${mm(Math.abs(dxCg))} ${dir} (ΔSM = Δx_cg / c̄, c̄ = ${mm(rep.mac)}). Options follow as separate items.`,
    evidence: ev, change: { kind: 'note' }, expected: { staticMargin: r4(aim) } });
  const items = movableItems(model, rep);
  const baseNoSM = (m2) => m2 && Number.isFinite(m2.derived.staticMargin);
  // (1) each item alone, refined by one secant step on the rebuilt static margin
  for (const it of items.slice(0, 4)) {
    let dx = (dxCg * Meff) / it.mass;
    if (it.pos[0] + dx < it.lo - 1e-9 || it.pos[0] + dx > it.hi + 1e-9) {
      out.push({ id: `cg-move-${slug(it.name)}-blocked`, severity: 'info', area: 'cg', title: `Moving the ${it.name} alone cannot reach the aim`,
        detail: `It would have to move ${mm(Math.abs(dx))} ${dir}; its free interval inside the fuselage (other boxes kept) is ${mm(it.lo)} … ${mm(it.hi)} datum x (now ${mm(it.pos[0])}).`,
        evidence: { ...ev, item: it.name, itemMassKg: r4(it.mass), neededDeltaM: r4(dx), bounds: [r4(it.lo), r4(it.hi)] }, change: { kind: 'note', component: it.name } });
      continue;
    }
    let expected = { verified: false, staticMargin: r4(aim) };
    if (verify && model.params) {
      const m1 = rebuild(model, moveChange(it, dx));
      if (baseNoSM(m1)) {
        const slope = (m1.derived.staticMargin - sm) / dx;
        if (Math.abs(slope) > 1e-9) {
          const dx2 = dx + (aim - m1.derived.staticMargin) / slope;
          if (it.pos[0] + dx2 >= it.lo - 1e-9 && it.pos[0] + dx2 <= it.hi + 1e-9) dx = dx2;
        }
        const m2 = rebuild(model, moveChange(it, dx));
        if (m2) expected = expectedOf(m2);
      }
    }
    out.push({ id: `cg-move-${slug(it.name)}`, severity: sev, area: 'cg', title: `Option: move the ${it.name} ${mm(Math.abs(dx))} ${dir}`,
      detail: `${it.name} (${(it.mass * 1000).toFixed(0)} g) from ${mm(it.pos[0])} to ${mm(it.pos[0] + dx)} datum x moves the CG ${mm(Math.abs((dx * it.mass) / Meff))} ${dir}.${expected.verified ? ` Rebuilt: SM ${pct(expected.staticMargin)} MAC${expected.packagingOk === false ? `; packaging: ${expected.packagingIssues.join('; ')}` : ''}.` : ''}`,
      evidence: { ...ev, item: it.name, itemMassKg: r4(it.mass), bounds: [r4(it.lo), r4(it.hi)] }, change: moveChange(it, r4(dx)), expected });
  }
  // (2) minimum-movement combination of every movable item
  if (items.length > 1) {
    const comps = rep.components.map((c) => ({ name: c.name, mass: c.mass, pos: c.pos, follow: c.follow }));
    const opt = optimizePlacement(comps, { movable: items.map((it) => ({ name: it.name, min: [it.lo, null, null], max: [it.hi, null, null] })), targetCg: [rep.cg[0] + dxCg, null, null] });
    if (opt.moves.length > 1) {
      const moves = opt.moves.map((mv) => moveChange(items.find((it) => it.name === mv.name), r4(mv.delta[0])));
      const change = { ...moves[0], moves };
      let expected = { verified: false, staticMargin: r4(aim + opt.residual[0] / rep.mac) };
      if (verify && model.params) { const m2 = rebuild(model, change); if (m2) expected = expectedOf(m2); }
      out.push({ id: 'cg-move-combined', severity: sev, area: 'cg', title: `Option: move ${opt.moves.length} items together (smallest total movement)`,
        detail: `${moves.map((c) => `${c.component} ${mm(Math.abs(c.delta[0]))} ${c.delta[0] > 0 ? 'forward' : 'aft'}`).join(', ')}${opt.feasible ? '' : ` (bounds reached: ${mm(Math.abs(opt.residual[0]))} of the shift remains)`}.`,
        evidence: { ...ev, feasible: opt.feasible, residualM: r4(opt.residual[0]) }, change, expected });
    }
  }
  // (3) ballast at the nose or the tail end of the fuselage
  const f = model.params && model.params.fuselage;
  const extra0 = model.params && model.params.mass ? Number(model.params.mass.extra) || 0 : 0;
  if (f && Number.isFinite(f.xNose) && extra0 === 0) {
    const xb = dxCg > 0 ? f.xNose - 0.03 : f.xNose - f.length + 0.03;
    const xt = rep.cg[0] + dxCg;
    const mb = (Meff * (xt - rep.cg[0])) / (xb - xt);
    if (mb > 0 && Number.isFinite(mb)) {
      let mbs = mb;
      const change = (m) => ({ kind: 'mass', component: 'ballast', param: 'mass.extra', from: 0, to: r4(m), pos: [r4(xb), 0, r4(f.z ?? 0)], params: { 'mass.extraX': r4(xb) } });
      let expected = { verified: false, staticMargin: r4(aim) };
      if (verify && model.params) {
        const m1 = rebuild(model, change(mb));
        if (baseNoSM(m1)) {
          const slope = (m1.derived.staticMargin - sm) / mb;
          if (Math.abs(slope) > 1e-12) mbs = Math.max(0, mb + (aim - m1.derived.staticMargin) / slope);
          const m2 = rebuild(model, change(mbs));
          if (m2) expected = expectedOf(m2, { massDeltaKg: r4(m2.mass - model.mass) });
        }
      }
      out.push({ id: 'cg-ballast', severity: 'info', area: 'cg', title: `Option: ${(mbs * 1000).toFixed(0)} g ballast at the ${dxCg > 0 ? 'nose' : 'tail end of the fuselage'}`,
        detail: `A point mass at ${mm(xb)} datum x reaches the aim without moving parts, at the cost of ${(mbs * 1000).toFixed(0)} g (more with the wiring allowance, which scales with mass) and hover / cruise power.`,
        evidence: { ...ev, ballastX: r4(xb) }, change: change(r4(mbs)), expected });
    }
  }
}

function hoverRules(model, rep, T, out, verify, trim) {
  const H = T.hover, hov = rep.rotors.filter((r) => r.role !== 'cruise' && r.hoverThrustFrac != null && r.hoverThrust > 0);
  if (!hov.length) return;
  const worst = hov.reduce((a, r) => (r.hoverThrustFrac > a.hoverThrustFrac ? r : a));
  const ev = { TW: r3(rep.TW), TWbalanced: r3(rep.TWbalanced), hoverThrustFrac: Object.fromEntries(hov.map((r) => [r.name, r3(r.hoverThrustFrac)])), thrustImbalance: r3(rep.thrustImbalance), worstRotor: worst.name };
  let sev = null, why = '';
  if (rep.TWbalanced < H.TWbalancedMin) { sev = 'critical'; why = `moment-balanced T/W ${rep.TWbalanced.toFixed(2)} < ${H.TWbalancedMin} (SKY3-008: < 30 % control headroom on the most loaded rotor)`; }
  else if (rep.TW < H.TWmin) { sev = 'warn'; why = `T/W ${rep.TW.toFixed(2)} < ${H.TWmin} (SKY3-009a)`; }
  else if (rep.thrustImbalance > H.imbalanceInfo) { sev = 'info'; why = `hover rotors run at ${Math.min(...hov.map((r) => r.hoverThrustFrac)).toFixed(2)}–${worst.hoverThrustFrac.toFixed(2)} of their static thrust (spread ${pct(rep.thrustImbalance, 0)} of the mean)`; }
  if (trim && trim.V != null && trim.V < 0.5) {
    if (trim.feasible === false) out.push({ id: 'hover-trim-infeasible', severity: 'critical', area: 'hover', title: 'Hover trim is infeasible', detail: `trim: ${trim.statusReason || trim.status}.`, evidence: { status: trim.status, statusReason: trim.statusReason }, change: { kind: 'note' } });
    else if (Array.isArray(trim.thrust) && Array.isArray(trim.Tmax)) {
      const u = trim.thrust.map((t, i) => (trim.Tmax[i] > 0 ? t / trim.Tmax[i] : 0));
      const k = u.indexOf(Math.max(...u));
      if (u[k] > H.utilisationWarn) out.push({ id: 'hover-trim-utilisation', severity: 'warn', area: 'hover', title: `${model.rotors[k].name} at ${pct(u[k], 0)} of its full-throttle thrust in the hover trim`,
        detail: 'Little headroom for attitude control and gusts on that rotor. See the hover items for options.', evidence: { utilisation: u.map(r3), duty: trim.duty ? trim.duty.map(r3) : null }, change: { kind: 'note', component: model.rotors[k].name } });
    }
  }
  if (!sev) return;
  out.push({ id: 'hover-balance', severity: sev, area: 'hover', title: `Hover thrust: ${why.split(' (')[0]}`, detail: `${why}. Options follow as separate items.`, evidence: ev, change: { kind: 'note' } });
  // (a) CG shift to the capacity-weighted thrust centre (every rotor at the same fraction of its static thrust)
  const wsum = hov.reduce((s, r) => s + r.staticThrust * r.vertical, 0);
  if (wsum > 0 && !(model.vtolType || '').startsWith('tail')) {
    const cEq = [0, 1].map((k) => hov.reduce((s, r) => s + r.staticThrust * r.vertical * r.hub[k], 0) / wsum);
    const dCg = [cEq[0] - rep.cg[0], cEq[1] - rep.cg[1]];
    const smAfter = rep.staticMargin + dCg[0] / rep.mac;
    const okSM = smAfter >= T.staticMargin.min && smAfter <= T.staticMargin.max;
    const fracEq = (rep.mass * G0) / wsum;
    const items = okSM ? movableItems(model, rep) : [];
    let change = { kind: 'note' }, expected = { verified: false, maxHoverThrustFrac: r3(fracEq), staticMargin: r4(smAfter) };
    if (items.length) {
      const comps = rep.components.map((c) => ({ name: c.name, mass: c.mass, pos: c.pos, follow: c.follow }));
      const opt = optimizePlacement(comps, { movable: items.map((it) => ({ name: it.name, min: [it.lo, null, null], max: [it.hi, null, null] })), targetCg: [cEq[0], null, null] });
      if (opt.moves.length) {
        const moves = opt.moves.map((mv) => moveChange(items.find((it) => it.name === mv.name), r4(mv.delta[0])));
        change = { ...moves[0], moves };
        if (verify) { const m2 = rebuild(model, change); if (m2) { const r2 = massReport(m2); expected = expectedOf(m2, { maxHoverThrustFrac: r3(Math.max(...r2.hoverThrustFrac.filter((x) => x != null))) }); } }
      }
    }
    out.push({ id: 'hover-cg-equal-utilisation', severity: sev === 'critical' ? 'warn' : 'info', area: 'hover', title: `Option: CG ${mm(Math.abs(dCg[0]))} ${dCg[0] > 0 ? 'forward' : 'aft'} loads every hover rotor equally`,
      detail: `The capacity-weighted thrust centre is at ${mm(cEq[0])} datum x; with the CG there every hover rotor runs at ${pct(fracEq, 0)} of its static thrust (now up to ${pct(worst.hoverThrustFrac, 0)}). Static margin would become ${pct(smAfter)} MAC${okSM ? '' : `, outside ${pct(T.staticMargin.min, 0)}–${pct(T.staticMargin.max, 0)}: the two goals conflict, so a propulsion change is the other route`}.`,
      evidence: { ...ev, thrustCentreX: r4(cEq[0]), requiredCgShiftM: r4(dCg[0]), staticMarginAfter: r4(smAfter) }, change, expected });
  }
  // (b) motor KV of the most loaded group; (c) one more series cell
  const key = model.params && model.params.rotors && model.params.rotors[worst.group] ? worst.group : null;
  const fracTarget = 1 / 1.5;
  if (key && model.params.rotors[key].motor && worst.hoverThrustFrac > fracTarget) {
    const kv0 = model.params.rotors[key].motor.Kv;
    const kv1 = Math.ceil(kv0 * Math.sqrt(worst.hoverThrustFrac / fracTarget) / 10) * 10;
    const change = { kind: 'param', component: `${key} motors`, param: `rotors.${key}.motor.Kv`, from: kv0, to: kv1 };
    let expected = { verified: false };
    if (verify) {
      const m2 = rebuild(model, change);
      if (m2) {
        const r2 = massReport(m2);
        const idx = m2.rotors.map((r, i) => (r.group === key ? i : -1)).filter((i) => i >= 0);
        expected = expectedOf(m2, { groupHoverThrustFrac: r3(Math.max(...idx.map((i) => r2.hoverThrustFrac[i]))), groupHoverCurrentA: r3(Math.max(...idx.map((i) => r2.rotors[i].hoverCurrentA))) });
      }
    }
    out.push({ id: `hover-kv-${slug(key)}`, severity: 'info', area: 'hover', title: `Option: ${key} motors KV ${kv0} → ${kv1}`,
      detail: `Static thrust ∝ (KV·V)² at the same prop; aims at ≤ ${pct(fracTarget, 0)} hover utilisation on the ${key} rotors. Check the motor current (Imax ${model.params.rotors[key].motor.Imax ?? '—'} A), the ESC rating and the tip Mach of the faster prop.`,
      evidence: ev, change, expected });
  }
  const bt = model.params && model.params.battery;
  if (bt && Number.isFinite(bt.S) && worst.hoverThrustFrac > fracTarget) {
    const change = { kind: 'param', component: 'battery', param: 'battery.S', from: bt.S, to: bt.S + 1 };
    let expected = { verified: false };
    if (verify) { const m2 = rebuild(model, change); if (m2) expected = expectedOf(m2, { maxHoverThrustFrac: r3(Math.max(...massReport(m2).hoverThrustFrac.filter((x) => x != null))) }); }
    out.push({ id: 'hover-cells-series', severity: 'info', area: 'hover', title: `Option: ${bt.S}S → ${bt.S + 1}S pack`,
      detail: 'A higher bus voltage raises the full-throttle rpm of every rotor (motor, ESC and servo voltage ratings permitting); the pack gets heavier by one cell per string.', evidence: ev, change, expected });
  }
}

const slug = (s) => String(s).toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '');
const phaseAt = (summary, t) => (summary.phases || []).find((p) => t >= p.t0 - 1e-9 && t <= p.t1 + 1e-9)?.name ?? null;
const tr = (model) => (model.params && model.params.transition) || model.transition || {};
const ctl = (model) => (model.params && model.params.control) || model.control || {};
const paramChange = (component, param, from, to) => ({ kind: 'param', component, param, from, to });

function flightRules(model, s, T, out, log) {
  const F = T.flight, tt = tr(model), cc = ctl(model);
  const rr = (x, d = 2) => +(+x).toFixed(d);
  if (s.crashed) {
    const why = String(s.crashReason || 'unknown');
    const mode = (/mode (\w+)/.exec(why) || [])[1] || null;
    const area = /front|back|fw/.test(mode || '') ? 'transition' : /numerical/.test(why) ? 'structure' : 'hover';
    const tCrash = (s.events || []).find((e) => e.type === 'crash')?.t ?? s.simTime;
    out.push({ id: 'flight-crash', severity: 'critical', area, title: `Crash: ${why}`,
      detail: `The run ended at t = ${(+tCrash).toFixed(1)} s${mode ? ` in ${mode} mode` : ''}. Look at the events and the log just before it; the transition / hover items below name the knobs the evidence points to.${/numerical/.test(why) ? ' A numerical failure is a model problem, not a design result.' : ''}`,
      evidence: { crashReason: why, t: tCrash, mode, phase: phaseAt(s, tCrash) }, change: { kind: 'note' } });
  }
  for (const e of s.quadChuteEvents || []) {
    let change = { kind: 'note' }, detail = '';
    if (e.type === 'front-transition-abort' && e.reason === 'timeout') {
      change = paramChange('transition', 'transition.accelFront', tt.accelFront, rr((tt.accelFront ?? 2) * 1.25));
      detail = `The front transition did not reach the transition speed within ${tt.frontTimeout ?? '—'} s. Option: a higher acceleration command (more forward thrust); check that the tilt rotors have the thrust for it.`;
    } else if (e.type === 'front-transition-abort') {
      change = paramChange('transition', 'transition.tiltRate', tt.tiltRate, rr((tt.tiltRate ?? 0.3) * 0.7, 3));
      detail = `Front transition aborted (${e.reason}${e.quadChute ? `, quad-chute: ${e.quadChute}` : ''}). Option: a slower tilt keeps more vertical thrust while the wing builds lift.`;
    } else if (e.type === 'back-transition-abort') {
      change = paramChange('transition', 'transition.decelBack', tt.decelBack, rr((tt.decelBack ?? 2) * 0.75));
      detail = `Back transition aborted (${e.reason}). Option: a gentler deceleration keeps the wing flying longer and the pitch-up smaller.`;
    } else if (e.type === 'fw-abort') {
      const V0 = cc.cruiseSpeed ?? 17;
      change = paramChange('control', 'control.cruiseSpeed', V0, rr(V0 + 1, 1));
      detail = `Wing-borne flight aborted (${e.reason}${e.hErr != null ? `, altitude error ${(+e.hErr).toFixed(1)} m` : ''}). Option: a faster cruise (more lift margin); also check cruise power and the elevator authority.`;
    }
    out.push({ id: `flight-${e.type}-${(+e.t).toFixed(0)}`, severity: 'warn', area: 'transition', title: `Quad-chute / abort at t = ${(+e.t).toFixed(1)} s (${e.type}, ${e.reason ?? '—'})`, detail, evidence: { ...e, qcPeaks: s.qcPeaks || null }, change });
  }
  if (s.front && s.front.altLoss > F.altLossM) {
    out.push({ id: 'transition-front-alt-loss', severity: 'warn', area: 'transition', title: `Front transition lost ${s.front.altLoss.toFixed(1)} m`,
      detail: `Above the ${F.altLossM} m gate (scripts/validate.js). Option: slower tilting (tiltRate) so the rotors carry the weight until the wing does; alternatively a higher first tilt stage speed.`,
      evidence: { altLossM: r3(s.front.altLoss), durationS: r3(s.front.duration), maxAlphaDeg: r3(s.front.maxAlphaDeg) }, change: paramChange('transition', 'transition.tiltRate', tt.tiltRate, rr((tt.tiltRate ?? 0.3) * 0.75, 3)) });
  }
  if (s.back && s.back.altGain > F.balloonM) {
    out.push({ id: 'transition-back-balloon', severity: 'warn', area: 'transition', title: `Back transition ballooned ${s.back.altGain.toFixed(1)} m`,
      detail: `Above the ${F.balloonM} m gate. Option: a lower pitch-up limit during the deceleration (pitchBackMax) or a gentler deceleration (decelBack).`,
      evidence: { altGainM: r3(s.back.altGain), durationS: r3(s.back.duration) }, change: paramChange('transition', 'transition.pitchBackMax', tt.pitchBackMax, tt.pitchBackMax != null ? rr(tt.pitchBackMax * 0.8, 4) : null) });
  }
  for (const [k, ph] of [['front', s.front], ['back', s.back]]) {
    if (ph && ph.maxStallLoadAtVs > F.stallLoad) {
      out.push({ id: `transition-${k}-stall`, severity: 'warn', area: 'transition', title: `${k === 'front' ? 'Front' : 'Back'} transition: stalled wing carries ${pct(ph.maxStallLoadAtVs, 0)} of the weight at V ≥ 1.1 V_s`,
        detail: `Above the ${pct(F.stallLoad, 0)} gate. Option: complete the transition at a higher speed (vTrans), so the wing is further from stall when the rotors unload.`,
        evidence: { maxStallLoadAtVs: r3(ph.maxStallLoadAtVs), maxAlphaAtVsDeg: r3(ph.maxAlphaAtVsDeg) }, change: paramChange('transition', 'transition.vTrans', tt.vTrans, tt.vTrans != null ? rr(tt.vTrans + 1, 1) : null) });
    }
  }
  if (s.cruiseSpeedMargin != null && s.cruiseSpeedMargin < F.speedMargin) {
    const Vs = s.cruiseVminSteady / s.cruiseSpeedMargin, V0 = cc.cruiseSpeed ?? null, V1 = Math.ceil(1.25 * Vs * 2) / 2;
    out.push({ id: 'transition-cruise-speed-margin', severity: s.cruiseSpeedMargin < 1 ? 'critical' : 'warn', area: 'transition', title: `Steady cruise at ${s.cruiseSpeedMargin.toFixed(2)} V_s`,
      detail: `Minimum filtered airspeed ${s.cruiseVminSteady.toFixed(1)} m/s against V_s ≈ ${Vs.toFixed(1)} m/s (gate ${F.speedMargin} V_s). Option: cruise at ${V1} m/s (1.25 V_s); or more wing area / lower mass to lower V_s.`,
      evidence: { speedMargin: r3(s.cruiseSpeedMargin), vMinSteady: r3(s.cruiseVminSteady), vStall: r3(Vs) }, change: paramChange('control', 'control.cruiseSpeed', V0, V0 != null ? Math.max(V0, V1) : V1) });
  }
  if (Number.isFinite(s.maxAttitudeDeg) && s.maxAttitudeDeg > F.attitudeWarnDeg) {
    const by = (s.attitudeDev && s.attitudeDev.byPhase) || {};
    let ph = null, v = -1;
    for (const [k, x] of Object.entries(by)) { const m = Math.max(x.rollDeg || 0, x.pitchDeg || 0); if (m > v) { v = m; ph = k; } }
    const change = ph === 'front' ? paramChange('transition', 'transition.tiltRate', tt.tiltRate, rr((tt.tiltRate ?? 0.3) * 0.75, 3))
      : ph === 'back' ? paramChange('transition', 'transition.decelBack', tt.decelBack, rr((tt.decelBack ?? 2) * 0.75))
        : ph === 'cruise' ? paramChange('control', 'control.rollMaxDeg', cc.rollMaxDeg, cc.rollMaxDeg != null ? Math.round(cc.rollMaxDeg * 0.8) : null)
          : { kind: 'note' };
    out.push({ id: 'flight-attitude-deviation', severity: s.maxAttitudeDeg > F.attitudeCriticalDeg ? 'critical' : 'warn', area: ph === 'front' || ph === 'back' ? 'transition' : 'hover', title: `Attitude deviation up to ${s.maxAttitudeDeg.toFixed(0)}°${ph ? ` (${ph})` : ''}`,
      detail: `Largest roll / pitch deviation from the mode's nominal attitude while airborne. ${change.kind === 'param' ? `Option: ${change.param} ${change.from} → ${change.to}.` : 'Check gains and the CG / hover balance items.'}`,
      evidence: { maxAttitudeDeg: r3(s.maxAttitudeDeg), byPhase: by }, change });
  }
  if (s.touchdownVz != null && Math.abs(s.touchdownVz) > F.touchdownVz) {
    const v0 = cc.landFinalDescent ?? 0.6;
    out.push({ id: 'flight-touchdown', severity: 'warn', area: 'transition', title: `Touchdown at ${Math.abs(s.touchdownVz).toFixed(2)} m/s`,
      detail: `Above ${F.touchdownVz} m/s (SKY3-020). Option: a slower final descent.`, evidence: { touchdownVz: r3(s.touchdownVz) }, change: paramChange('control', 'control.landFinalDescent', v0, rr(Math.min(v0, 0.5) * 0.8)) });
  }
  const nz = Math.max(s.maxLoadG ?? 0, s.maxNzAir ?? 0);
  if (nz > F.loadG) {
    out.push({ id: 'flight-load-factor', severity: 'warn', area: 'loads', title: `Airborne load factor ${nz.toFixed(2)} g`, detail: `Above the ${F.loadG} g limit load (SKY3-004). Option: gentler manoeuvres (bank limit) or check gusts; see the flown-loads items for which member is affected.`,
      evidence: { maxLoadG: r3(s.maxLoadG), maxNzAir: r3(s.maxNzAir) }, change: paramChange('control', 'control.rollMaxDeg', cc.rollMaxDeg, cc.rollMaxDeg != null ? Math.round(cc.rollMaxDeg * 0.8) : null) });
  }
  if (s.gustHold && s.gustHold.maxM > F.gustFailM) {
    out.push({ id: 'hover-gust-hold', severity: 'warn', area: 'hover', title: `Gust hold error ${s.gustHold.maxM.toFixed(1)} m`, detail: `Above ${F.gustFailM} m (SKY3-009b). Options: more hover thrust headroom (see hover items) or higher position / velocity gains.`,
      evidence: { ...s.gustHold }, change: paramChange('control', 'control.velKp', cc.velKp, Array.isArray(cc.velKp) ? cc.velKp.map((v) => rr(v * 1.2)) : null) });
  }
  if (Array.isArray(log) && log.length) {
    const by = {};
    for (const f of log) { const p = f.phase || f.mode || '?'; const b = by[p] || (by[p] = { n: 0, sat: 0 }); b.n++; if ((f.saturation || 0) > 0.98) b.sat++; }
    for (const [p, b] of Object.entries(by)) {
      const fr = b.sat / b.n;
      if (b.n >= 10 && fr > F.saturationFrac) out.push({ id: `flight-saturation-${slug(p)}`, severity: 'warn', area: p === 'front' || p === 'back' ? 'transition' : p === 'cruise' ? 'transition' : 'hover', title: `Actuators saturated ${pct(fr, 0)} of the ${p} phase`,
        detail: 'The allocator ran out of authority (log frames with saturation > 0.98). Options: thrust headroom (hover items), surface area, or less aggressive gains / setpoints in that phase.', evidence: { phase: p, frames: b.n, saturatedFrames: b.sat }, change: { kind: 'note' } });
    }
  }
}

function powerRules(model, s, T, out) {
  const P = T.power, ex = s.limitExposure || {}, b = ex.battery, bt = (model.params && model.params.battery) || {};
  if (b) {
    const Pn = bt.P ?? model.battery?.P ?? 1;
    const peakCell = s.battery ? s.battery.peakCellCurrentA : null, cont = b.continuousCellA;
    const P2 = peakCell && cont ? Math.ceil((Pn * peakCell) / cont) : Pn + 1;
    if (b.overCurrentEpisodeMaxS > P.overCurrentS || b.timeAboveContinuousS > 0) {
      out.push({ id: 'power-overcurrent', severity: b.overCurrentEpisodeMaxS > P.overCurrentS ? 'critical' : 'warn', area: 'power', title: `Cell current above its continuous rating for ${(+b.timeAboveContinuousS).toFixed(1)} s`,
        detail: `Peak ${peakCell != null ? peakCell.toFixed(1) : '—'} A per cell against ${cont ?? '—'} A continuous (longest episode ${(+b.overCurrentEpisodeMaxS).toFixed(1)} s, limit ${P.overCurrentS} s). Option: ${P2}P instead of ${Pn}P (pack current shared by more strings), or a higher-rated cell.`,
        evidence: { peakCellCurrentA: r3(peakCell), continuousCellA: cont, timeAboveContinuousS: r3(b.timeAboveContinuousS), overCurrentEpisodeMaxS: r3(b.overCurrentEpisodeMaxS) }, change: paramChange('battery', 'battery.P', Pn, Math.max(P2, Pn + 1)) });
    }
    if ((b.brownouts || 0) > 0 || (b.timeBelowCutoffS || 0) > 0) {
      out.push({ id: 'power-brownout', severity: 'critical', area: 'power', title: (b.brownouts || 0) > 0 ? `${b.brownouts} brownout(s)` : `Loaded voltage below cutoff for ${(+b.timeBelowCutoffS).toFixed(1)} s`,
        detail: 'The pack could not hold the bus voltage at the demanded power. Options: more cells in parallel (lower sag), a lower-resistance cell, or less peak power (gentler climbs and transitions).',
        evidence: { brownouts: b.brownouts, timeBelowCutoffS: r3(b.timeBelowCutoffS), minLoadedCellV: r3(b.minLoadedCellV) }, change: paramChange('battery', 'battery.P', bt.P ?? null, bt.P != null ? bt.P + 1 : null) });
    }
  }
  const rv = s.rotorValidity;
  if (rv && rv.maxTipMach > P.tipMach) {
    out.push({ id: 'power-tip-mach', severity: 'warn', area: 'power', title: `Tip Mach ${rv.maxTipMach.toFixed(2)}`, detail: `Above ${P.tipMach}: the rotor polars are incompressible there (model domain) and noise / losses rise. Options: lower KV or a larger, slower prop.`,
      evidence: { maxTipMach: r3(rv.maxTipMach), worstRotor: rv.worstRotor ? rv.worstRotor.tipMach : null }, change: { kind: 'note' } });
  }
  for (const x of s.servoLoads || []) {
    if ((x.timeOverloadS || 0) > 0 || (x.peakTorqueFrac || 0) > 1) {
      const need = x.peakHingeNm / P.servoStallFrac;
      out.push({ id: `power-servo-${slug(x.name)}`, severity: 'warn', area: 'power', title: `Tilt servo ${x.name} overloaded for ${(+x.timeOverloadS).toFixed(2)} s`,
        detail: `Peak hinge moment ${(+x.peakHingeNm).toFixed(2)} N·m against ${(+x.stallNm).toFixed(2)} N·m stall. Option: a servo with ≥ ${need.toFixed(2)} N·m stall torque (peak at ${pct(P.servoStallFrac, 0)} of stall), or move the tilt pivot closer to the assembly CG.`,
        evidence: { peakHingeNm: r3(x.peakHingeNm), stallNm: r3(x.stallNm), timeOverloadS: r3(x.timeOverloadS) }, change: { kind: 'swap', component: x.name, from: r3(x.stallNm), to: r3(need) } });
    }
  }
}

function enduranceRules(model, s, T, out, verify) {
  const E = T.endurance, b = s.battery;
  if (!b || s.crashed || !s.finished || b.finalSocDeliverable == null) return;
  const soc = b.finalSocDeliverable, bt = (model.params && model.params.battery) || {};
  const capWh = model.derived && model.derived.batteryWh;
  const used = s.totalWh ?? b.terminalWh;
  const byPh = s.energyByPhaseWh || {};
  const rotorWh = ['takeoff', 'hover', 'front', 'back', 'land'].reduce((a, k) => a + (byPh[k] || 0), 0);
  const cruiseWh = byPh.cruise || 0, otherWh = Math.max(0, used - rotorWh - cruiseWh);
  const cruiseWhPerMin = s.cruiseSteadyPowerW ? s.cruiseSteadyPowerW / 60 : s.cruiseAvgPowerW ? s.cruiseAvgPowerW / 60 : null;
  // energy-to-charge factor of this run: used Wh / (nominal Wh × charge fraction used); maps scaled energies back to SoC
  const k0 = capWh > 0 && used > 0 && soc < 1 ? used / capWh / (1 - soc) : 1;
  const ev = { finalSoc: r3(soc), reserveSoc: E.reserveSoc, usedWh: r3(used), batteryWh: r3(capWh), rotorBorneWh: r3(rotorWh), cruiseWh: r3(cruiseWh), cruiseWhPerMin: r3(cruiseWhPerMin) };
  if (soc < E.reserveSoc && capWh > 0) {
    const sev = soc < E.criticalSoc ? 'critical' : 'warn';
    const needWh = (E.reserveSoc - soc) * capWh;
    out.push({ id: 'endurance-reserve', severity: sev, area: 'endurance', title: `${pct(soc, 0)} charge left at the end (target ≥ ${pct(E.reserveSoc, 0)})`,
      detail: `${needWh.toFixed(0)} Wh short of the reserve. Options follow as separate items.`, evidence: { ...ev, shortWh: r3(needWh) }, change: { kind: 'note' } });
    if (cruiseWhPerMin > 0 && cruiseWh > 0) {
      const dmin = needWh / cruiseWhPerMin;
      out.push({ id: 'endurance-shorter-cruise', severity: 'info', area: 'endurance', title: `Option: ${dmin.toFixed(1)} min less cruise`, detail: `Cruise costs ${cruiseWhPerMin.toFixed(1)} Wh/min in this run (steady cruise power / 60).`, evidence: ev, change: { kind: 'note' }, expected: { verified: false, finalSoc: r3(E.reserveSoc) } });
    }
    // parallel strings: energy demand scales with mass (rotor-borne ∝ m^1.5, cruise ∝ m)
    if (Number.isFinite(bt.S) && Number.isFinite(bt.P) && bt.cellAh > 0 && bt.cellMass > 0) {
      const strWh = bt.S * bt.cellAh * 3.6, strKg = bt.S * bt.cellMass * (1 + (bt.overheadFrac ?? 0.1));
      let found = null;
      for (let k = 1; k <= 8 && !found; k++) {
        const m2 = model.mass + k * strKg, f = m2 / model.mass;
        const E2 = rotorWh * f ** 1.5 + cruiseWh * f + otherWh;
        const soc2 = 1 - E2 / ((capWh + k * strWh) * k0);
        if (soc2 >= E.reserveSoc) found = { k, soc2, m2 };
      }
      if (found) {
        const change = paramChange('battery', 'battery.P', bt.P, bt.P + found.k);
        let expected = { verified: false, finalSoc: r3(found.soc2), massKg: r4(found.m2) };
        if (verify) { const m3 = rebuild(model, change); if (m3) expected = expectedOf(m3, { finalSocEstimate: r3(found.soc2), verifiedFields: 'mass, CG, static margin, T/W (rebuilt); finalSocEstimate scaled, not flown' }); }
        out.push({ id: 'endurance-parallel-strings', severity: 'info', area: 'endurance', title: `Option: ${bt.S}S${bt.P}P → ${bt.S}S${bt.P + found.k}P`,
          detail: `+${(found.k * strWh).toFixed(0)} Wh and +${(found.k * strKg * 1000).toFixed(0)} g of cells; with rotor-borne energy scaled by (m'/m)^1.5 and cruise by m'/m the run would end at ≈ ${pct(found.soc2, 0)}. Re-fly to confirm.`,
          evidence: { ...ev, stringWh: r3(strWh), stringKg: r3(strKg) }, change, expected });
      }
    }
  } else if (soc > E.highSoc && Number.isFinite(bt.P) && bt.P > 1 && capWh > 0 && (s.missionTimeS ?? s.simTime ?? 0) >= E.surplusMinMissionS) {
    const strWh = bt.S * bt.cellAh * 3.6, strKg = bt.S * bt.cellMass * (1 + (bt.overheadFrac ?? 0.1));
    // keep enough strings for the flown peak pack current at the cell's continuous rating
    const cont = (s.limitExposure && s.limitExposure.battery && s.limitExposure.battery.continuousCellA) || bt.maxCellA;
    const pMin = cont > 0 && b.peakCurrentA > 0 ? Math.ceil(b.peakCurrentA / cont) : bt.P;
    let k = 0;
    for (let j = 1; j < bt.P && bt.P - j >= pMin; j++) {
      const f = (model.mass - j * strKg) / model.mass;
      const soc2 = 1 - (rotorWh * f ** 1.5 + cruiseWh * f + otherWh) / ((capWh - j * strWh) * k0);
      if (soc2 >= E.reserveSoc + 0.05) k = j; else break;
    }
    if (k > 0) out.push({ id: 'endurance-surplus', severity: 'info', area: 'endurance', title: `${pct(soc, 0)} charge left: ${k} string${k > 1 ? 's' : ''} fewer would still keep the reserve on this mission`,
      detail: `−${(k * strKg * 1000).toFixed(0)} g of cells (lower hover and cruise power) if this mission is the design case; a longer mission needs the capacity.`, evidence: { ...ev, minStringsForPeakCurrent: pMin, peakPackCurrentA: r3(b.peakCurrentA) }, change: paramChange('battery', 'battery.P', bt.P, bt.P - k), expected: { verified: false } });
  }
}

function thermalRules(model, s, T, out) {
  const th = s.thermal;
  if (!th) return;
  const L = th.limits || T.thermal.limits, margin = T.thermal.marginK;
  const amb = s.provenance && s.provenance.env ? s.provenance.env.tempC : 25;
  const bt = (model.params && model.params.battery) || {};
  const escPlacement = (rotor) => {
    const c = (model.components || []).find((x) => x.role === 'esc' && x.rotor === rotor);
    return c ? (c.group === 'avionics' || c.group === 'fuselage' ? 'bay' : 'slipstream') : THERMAL_DEFAULTS.esc.placement;
  };
  const nodes = [];
  for (const k of ['winding', 'stator', 'esc']) for (const n of th[k] || []) nodes.push({ kind: k, id: `${k}[${n.rotor}]`, rotor: n.rotor, maxC: n.maxC, t: n.t });
  for (const k of ['battCore', 'battSurf', 'bay']) if (th[k]) nodes.push({ kind: k, id: k, maxC: th[k].maxC, t: th[k].t });
  const seen = new Set();
  for (const n of nodes) {
    const lim = L[n.kind];
    if (!lim) continue;
    const [warn, limit] = lim;
    let sev = null;
    if (n.maxC >= limit) sev = 'critical'; else if (n.maxC >= warn) sev = 'warn'; else if (n.maxC >= warn - margin) sev = 'info';
    if (!sev) continue;
    const key = n.kind === 'battSurf' ? 'battCore' : n.kind;   // one battery item
    if (key === 'battCore' && seen.has('batt')) continue;
    if (key === 'battCore') seen.add('batt');
    const target = warn - margin;
    const k = Math.max(1, (n.maxC - amb) / Math.max(1, target - amb));
    let change, opt;
    if (n.kind === 'esc') {
      const pl = escPlacement(n.rotor);
      if (pl === 'bay') { change = { kind: 'param', component: `esc ${n.rotor}`, param: 'thermal.esc.placement', from: 'bay', to: 'slipstream' }; opt = 'move the ESC out of the bay into the rotor slipstream (on the boom under the prop): the doc example shows bay-mounted ESCs passing 105 °C in a 4-min hover'; }
      else { change = { kind: 'param', component: `esc ${n.rotor}`, param: 'thermal.esc.area', from: THERMAL_DEFAULTS.esc.area, to: r4(THERMAL_DEFAULTS.esc.area * k) }; opt = `${k.toFixed(2)}× the ESC cooling area (heat sink / larger ESC), or an ESC with lower bridge loss`; }
    } else if (n.kind === 'winding' || n.kind === 'stator') {
      const r = model.rotors.find((x) => x.name === n.rotor);
      const key2 = r && model.params && model.params.rotors && model.params.rotors[r.group] ? r.group : null;
      const Rm = key2 ? model.params.rotors[key2].motor.Rm : r?.motor?.Rm;
      change = { kind: 'swap', component: `motor ${n.rotor}`, param: key2 ? `rotors.${key2}.motor.Rm` : undefined, from: Rm, to: Rm != null ? r4(Rm / k) : undefined };
      opt = `a motor with ≈ ${(1 / k).toFixed(2)}× the winding resistance (copper loss ∝ I² R_m) or a larger motor of the same KV; more airflow over the bell also helps`;
    } else if (key === 'battCore') {
      const P2 = Number.isFinite(bt.P) ? Math.ceil(bt.P * k) : null;
      change = paramChange('battery', 'battery.P', bt.P ?? null, P2 != null ? Math.max(P2, bt.P + 1) : null);
      opt = `${P2 != null ? `${bt.S}S${Math.max(P2, bt.P + 1)}P` : 'more parallel strings'} (pack heat I²R_pack ∝ 1/P at the same current), or more bay ventilation`;
    } else {
      change = { kind: 'param', component: 'bay', param: 'thermal.bay.inletArea', from: THERMAL_DEFAULTS.bay.inletArea, to: r4(THERMAL_DEFAULTS.bay.inletArea * k * 1e4) / 1e4 };
      opt = `${k.toFixed(2)}× the bay inlet area (ventilation conductance ∝ inlet area), or move heat sources (ESCs, companion computer) out of the bay`;
    }
    const nodeName = n.kind === 'battCore' || n.kind === 'battSurf' ? 'battery' : n.kind === 'bay' ? 'bay air' : `${n.kind} of ${n.rotor}`;
    out.push({ id: `thermal-${slug(n.id)}`, severity: sev, area: 'thermal', title: `${nodeName[0].toUpperCase()}${nodeName.slice(1)} peaked at ${n.maxC.toFixed(0)} °C (warn ${warn} / limit ${limit} °C)`,
      detail: `At t = ${(+n.t).toFixed(0)} s${phaseAt(s, n.t) ? ` (${phaseAt(s, n.t)})` : ''}, ambient ${amb} °C. Holding ${target} °C needs ≈ ${k.toFixed(2)}× the heat conductance to ambient (first order: ΔT ∝ 1/(hA)). Option: ${opt}.`,
      evidence: { node: n.id, maxC: n.maxC, t: n.t, warnC: warn, limitC: limit, ambientC: amb, timeOverLimitS: th.timeOverLimitS ? th.timeOverLimitS[n.id] ?? 0 : 0, conductanceFactor: r3(k) }, change, expected: { verified: false, peakC: target } });
  }
}

function loadsRules(model, s, T, out) {
  const ld = s.loads;
  if (!ld) return;
  const Ld = T.loads;
  for (const sec of ld.sections || []) {
    if (sec.mosFlown == null) continue;
    let sev = null;
    if (sec.mosFlown < Ld.mosCritical) sev = 'critical'; else if (sec.mosFlown < Ld.mosWarn) sev = 'warn';
    const ph = phaseAt(s, sec.t);
    if (sev) {
      const k = (1 + Ld.mosWarn) / (1 + sec.mosFlown);
      out.push({ id: `loads-${slug(sec.id)}`, severity: sev, area: 'loads', title: `${sec.id}: flown margin ${sec.mosFlown >= 0 ? '+' : ''}${(100 * sec.mosFlown).toFixed(0)} %`,
        detail: `Peak bending ${(+sec.peakBendingNm).toFixed(1)} N·m at t = ${(+sec.t).toFixed(1)} s${ph ? ` (${ph})` : ''} against ${(+sec.allowableNm).toFixed(1)} N·m allowable (preliminary screening). Options: ${k.toFixed(2)}× the bending capacity of this member (thin-wall tube: wall thickness × ${k.toFixed(2)}, or diameter × ${Math.sqrt(k).toFixed(2)}) for MoS ${Ld.mosWarn}; or soften the manoeuvre in the ${ph || 'phase'} at that time.`,
        evidence: { section: sec.id, kind: sec.kind, peakBendingNm: sec.peakBendingNm, allowableNm: sec.allowableNm, mosFlown: sec.mosFlown, t: sec.t, phase: ph, governingDesignCase: sec.governingDesignCase }, change: { kind: 'note', component: sec.id, factor: r3(k) }, expected: { verified: false, mosFlown: Ld.mosWarn } });
    }
    if (sec.fatigue && sec.fatigue.flightsToFailure != null && sec.fatigue.flightsToFailure < Ld.flightsToFailureMin) {
      out.push({ id: `loads-fatigue-${slug(sec.id)}`, severity: 'warn', area: 'loads', title: `${sec.id}: ≈ ${sec.fatigue.flightsToFailure} flights to fatigue failure (screening)`,
        detail: `Damage-equivalent load ${sec.fatigue.DEL} N·m. Options: reinforce the member, or reduce the cyclic load (vibration, turbulence response, gain tuning).`, evidence: { section: sec.id, ...sec.fatigue }, change: { kind: 'note', component: sec.id } });
    }
  }
  if (ld.gear && ld.gear.mos != null && ld.gear.mos < 0) {
    const cc = ctl(model), v0 = cc.landFinalDescent ?? 0.6;
    out.push({ id: 'loads-gear', severity: 'warn', area: 'loads', title: `Landing gear: load factor ${(+ld.gear.landingFactor).toFixed(2)} above LC3 ${ld.gear.designLC3}`,
      detail: `Peak gear normal force ${(+ld.gear.peakNormalN).toFixed(0)} N at t = ${(+ld.gear.t).toFixed(1)} s. Options: a slower final descent, or gear sized for the flown factor.`, evidence: { ...ld.gear }, change: paramChange('control', 'control.landFinalDescent', v0, +(Math.min(v0, 0.5) * 0.8).toFixed(2)) });
  }
}

function avionicsRules(model, rep, T, out) {
  const A = T.avionics;
  const cad = sensorMountsFromModel(model);
  const av = (model.components || []).find((c) => c.group === 'avionics');
  const base = av ? av.pos : [0, 0, 0];
  const dflt = { imu: [base[0], base[1], base[2]], mag: [base[0], base[1], base[2] - 0.12], gnss: [base[0], base[1], base[2] - 0.15] };
  const mount = (k) => ({ pos: cad[k] || dflt[k], source: cad[k] ? 'CAD part' : 'default mounting (sensors/suite.js: avionics bay, mag / GNSS mast above it)' });
  const imu = mount('imu'), mag = mount('mag'), gnss = mount('gnss');
  const norm = (v) => Math.hypot(v[0], v[1], v[2]);
  // a finding that rests on the assumed default mount (no CAD sensor part) is reported one level lower
  const soften = (sev, assumed) => (!sev || !assumed ? sev : sev === 'critical' ? 'warn' : sev === 'warn' ? 'info' : 'info');
  // IMU lever arm
  const rI = norm(imu.pos), w = (A.refRateDegS * DEG);
  if (rI > A.imuInfoM) {
    const cadImu = (model.components || []).find((c) => c.role === 'imu');
    out.push({ id: 'avionics-imu-lever-arm', severity: soften(rI > A.imuWarnM ? 'warn' : 'info', !cad.imu) || 'info', area: 'avionics', title: `IMU ${mm(rI)} from the CG`,
      detail: `At ${A.refRateDegS}°/s the centripetal acceleration at the IMU is ${(w * w * rI).toFixed(2)} m/s²; the EKF removes it only with the lever arm set (PX4 EKF2_IMU_POS_X/Y/Z = ${imu.pos.map((v) => v.toFixed(3)).join(', ')} m, body FRD from the CG). ${rI > A.imuWarnM ? 'Mounting the flight controller nearer the CG also lowers vibration and bending pickup.' : ''} Mount from: ${imu.source}.`,
      evidence: { leverArmM: r4(rI), pos: imu.pos.map(r4), centripetalMs2: r3(w * w * rI), source: imu.source },
      change: cadImu && rI > A.imuWarnM ? { kind: 'move', component: cadImu.name, delta: imu.pos.map((v) => r4(-v * (1 - A.imuWarnM / rI))), param: (() => { const i = (model.params?.parts?.items || []).findIndex((it) => it.name === cadImu.name); return i >= 0 ? `parts.items[${i}].pos` : undefined; })() }
        : { kind: 'param', param: 'EKF2_IMU_POS', to: imu.pos.map(r4) } });
  }
  // magnetometer interference: dipole model of sensors/mag.js at the hover currents, RSS over the sources
  {
    const K0 = 0.0006, Kb = 0.0003, d0 = 0.3;   // MAG_DEFAULTS motorGaussPerA, battGaussPerA, refDistance
    const srcs = [];
    let Ibus = 0;
    rep.rotors.forEach((r, i) => {
      if (!(r.hoverCurrentA > 0)) return;
      const hub = model.rotors[i].hub;
      const dd = Math.max(0.05, Math.hypot(hub[0] - mag.pos[0], hub[1] - mag.pos[1], hub[2] - mag.pos[2]));
      srcs.push({ name: r.name, B: K0 * (d0 / dd) ** 3 * r.hoverCurrentA, d: dd, I: r.hoverCurrentA, pos: hub });
      Ibus += r.hoverCurrentA / (model.rotors[i].escEff ?? 0.95);
    });
    const batt = (model.components || []).filter((c) => c.group === 'battery' || c.role === 'battery').reduce((a, c) => (!a || c.mass > a.mass ? c : a), null);
    if (batt && Ibus > 0) {
      const dd = Math.max(0.05, Math.hypot(batt.pos[0] - mag.pos[0], batt.pos[1] - mag.pos[1], batt.pos[2] - mag.pos[2]));
      srcs.push({ name: 'battery leads', B: Kb * (d0 / dd) ** 3 * Ibus, d: dd, I: Ibus, pos: batt.pos });
    }
    const headErr = (p) => {
      let s2 = 0;
      for (const x of srcs) { const dd = Math.max(0.05, Math.hypot(x.pos[0] - p[0], x.pos[1] - p[1], x.pos[2] - p[2])); const B = (x.name === 'battery leads' ? Kb : K0) * (d0 / dd) ** 3 * x.I; s2 += B * B; }
      return Math.atan(Math.sqrt(s2) / A.magHorizontalGauss) / DEG;
    };
    if (srcs.length) {
      const err = headErr(mag.pos);
      const sev = soften(err >= A.magCriticalDeg ? 'critical' : err >= A.magWarnDeg ? 'warn' : err >= A.magInfoDeg ? 'info' : null, !cad.mag);
      if (sev) {
        let dz = 0;
        while (dz < A.magMastMaxM - 1e-9 && headErr([mag.pos[0], mag.pos[1], mag.pos[2] - dz]) > A.magAimDeg) dz += 0.01;
        const mastOk = headErr([mag.pos[0], mag.pos[1], mag.pos[2] - dz]) <= A.magAimDeg;
        const battDom = srcs.length && srcs.reduce((a, x) => (x.B > a.B ? x : a)).name === 'battery leads';
        const cadMag = (model.components || []).find((c) => c.role === 'mag');
        const iMag = cadMag ? (model.params?.parts?.items || []).findIndex((it) => it.name === cadMag.name) : -1;
        const top = srcs.slice().sort((a, b) => b.B - a.B).slice(0, 3);
        out.push({ id: 'avionics-mag-interference', severity: sev, area: 'avionics', title: `Magnetometer: ≈ ${err.toFixed(1)}° heading error from motor / pack currents in hover`,
          detail: `RSS of the current-induced fields at the magnetometer (${top.map((x) => `${x.name} ${(x.B * 1000).toFixed(1)} mG at ${mm(x.d)}`).join(', ')}) against a ${A.magHorizontalGauss} G horizontal field (sensors/mag.js dipole coefficients). ${mastOk ? `Option: raise it ${mm(dz)} on a mast for ≤ ${A.magAimDeg}°.` : `A mast of up to ${mm(A.magMastMaxM)} does not reach ${A.magAimDeg}°${battDom ? ': the pack leads dominate, so twisting and routing them away from the magnetometer, or moving it away from the pack, is the stronger option' : ''}.`} PX4 current-based compensation (CAL_MAG_COMP_TYP) helps further. Mount from: ${mag.source}${cad.mag ? '' : ' (assumed: severity lowered one level)'}.`,
          evidence: { headingErrDeg: r3(err), sources: srcs.map((x) => ({ name: x.name, mG: r3(x.B * 1000), distanceM: r3(x.d), currentA: r3(x.I) })), pos: mag.pos.map(r4), source: mag.source },
          change: mastOk ? { kind: 'move', component: cadMag ? cadMag.name : 'magnetometer', delta: [0, 0, r4(-dz)], ...(iMag >= 0 ? { param: `parts.items[${iMag}].pos` } : {}) } : { kind: 'note' } });
      }
    }
  }
  // GNSS: lever arm, RF clearance, sky view
  const rG = norm(gnss.pos);
  if (rG > A.imuInfoM) out.push({ id: 'avionics-gnss-lever-arm', severity: 'info', area: 'avionics', title: `GNSS antenna ${mm(rG)} from the CG`, detail: `Set PX4 EKF2_GPS_POS_X/Y/Z = ${gnss.pos.map((v) => v.toFixed(3)).join(', ')} m (body FRD from the CG). Mount from: ${gnss.source}.`, evidence: { pos: gnss.pos.map(r4), source: gnss.source }, change: { kind: 'param', param: 'EKF2_GPS_POS', to: gnss.pos.map(r4) } });
  const rf = (model.components || []).filter((c) => c.role !== 'gnss' && c.role !== 'mag' && (/jetson|companion|raspberry|computer|vtx|video|telemetry|radio|camera|lidar/i.test(c.name) || c.role === 'radio'));
  for (const c of rf) {
    const dd = Math.hypot(c.pos[0] - gnss.pos[0], c.pos[1] - gnss.pos[1], c.pos[2] - gnss.pos[2]);
    if (dd < A.gnssRfClearanceM) {
      const cadG = (model.components || []).find((x) => x.role === 'gnss');
      const iG = cadG ? (model.params?.parts?.items || []).findIndex((it) => it.name === cadG.name) : -1;
      out.push({ id: `avionics-gnss-rf-${slug(c.name)}`, severity: 'warn', area: 'avionics', title: `GNSS antenna ${mm(dd)} from ${c.name}`,
        detail: `Companion computers, video / telemetry radios and cameras radiate in the GNSS bands; keep ≥ ${mm(A.gnssRfClearanceM)} (or shield them). Option: raise the antenna ${mm(A.gnssRfClearanceM - dd + 0.02)}.`,
        evidence: { distanceM: r4(dd), source: c.name }, change: { kind: 'move', component: cadG ? cadG.name : 'GNSS antenna', delta: [0, 0, r4(-(A.gnssRfClearanceM - dd + 0.02))], ...(iG >= 0 ? { param: `parts.items[${iG}].pos` } : {}) } });
    }
  }
  const f = model.params && model.params.fuselage;
  if (f && Number.isFinite(f.z) && Number.isFinite(f.height)) {
    const topBody = f.z - f.height / 2 - model.cgDatum[2];   // fuselage top (body z, down positive)
    if (gnss.pos[2] > topBody + 1e-6) out.push({ id: 'avionics-gnss-sky-view', severity: 'warn', area: 'avionics', title: 'GNSS antenna below the fuselage top', detail: `The antenna (body z ${mm(gnss.pos[2])}) sits ${mm(gnss.pos[2] - topBody)} below the fuselage top: the airframe shadows part of the sky. Option: mount it on top, clear of carbon structure.`, evidence: { gnssZ: r4(gnss.pos[2]), fuselageTopZ: r4(topBody) }, change: { kind: 'move', component: 'GNSS antenna', delta: [0, 0, r4(topBody - gnss.pos[2] - 0.03)] } });
  }
}

function structureRules(model, rep, out) {
  if (rep.packaging && rep.packaging.ok === false) {
    out.push({ id: 'structure-packaging', severity: 'warn', area: 'structure', title: 'Packaging check failed', detail: `${rep.packaging.issues.join('; ')} (builder packaging check: payload bay, battery and avionics boxes inside the fuselage, no overlap).`, evidence: { issues: rep.packaging.issues.slice() }, change: { kind: 'note' } });
  }
}

/**
 * Configuration suggestions from the model and (optionally) a flight summary, a trim and a log (see header).
 * @param {object} model built vehicle
 * @param {{summary?:object, trim?:object, targets?:object, log?:object[], verify?:boolean}} [opts]
 * @returns {{id:string, severity:'info'|'warn'|'critical', area:string, title:string, detail:string, evidence:object,
 *            change:{kind:'move'|'param'|'mass'|'swap'|'note', component?:string, delta?:number[], param?:string, from?:*, to?:*, moves?:object[], params?:object},
 *            expected?:object}[]}
 */
export function suggestChanges(model, { summary = null, trim = null, targets = {}, log = null, verify = true } = {}) {
  const T = merge(suggestionTargets(model), targets || {});
  const rep = massReport(model, { trim });
  const out = [];
  cgRules(model, rep, T, out, verify);
  hoverRules(model, rep, T, out, verify, trim);
  if (summary) {
    flightRules(model, summary, T, out, log);
    powerRules(model, summary, T, out);
    enduranceRules(model, summary, T, out, verify);
    thermalRules(model, summary, T, out);
    loadsRules(model, summary, T, out);
  }
  avionicsRules(model, rep, T, out);
  structureRules(model, rep, out);
  const rank = { critical: 0, warn: 1, info: 2 };
  // stable order: severity, then the order the rules produced them
  return out.map((x, i) => ({ x, i })).sort((a, b) => rank[a.x.severity] - rank[b.x.severity] || a.i - b.i).map((o) => o.x);
}
