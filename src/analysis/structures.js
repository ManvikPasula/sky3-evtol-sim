/**
 * E11: PRELIMINARY STRUCTURES and the MANUFACTURABILITY RUBRIC of the tilt-2p2 motor-placement study
 * (docs/placement-study/PLAN.md §5, binding, incl. its "Review changes").
 *
 *   PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27).
 *
 * Every number here is a screening estimate from beam / thin-wall formulas on the builder geometry with the fixed
 * materials and assumptions below. Audit F27 requires measured geometry, measured materials (coupon / tube tests),
 * an approved load-case set, a static test of the wing, booms and tilt hinges, and qualified review before any of
 * it can be used to clear the aircraft. What must be measured is listed in MUST_MEASURE.
 *
 * Contents
 *   1. Fixed constants: materials, factors, load-case constants, stated geometric assumptions, rubric weights / prices.
 *   2. Validated primitives (tests/structures.test.js): thin-wall tube sections, cantilever deflection / moment by
 *      superposition and by numerical integration (variable EI), Rayleigh first bending / torsion frequency,
 *      the exact Euler–Bernoulli cantilever-with-tip-mass frequency, Dunkerley, Bredt–Batho D-box, Pratt gust,
 *      landing factor, the fixed whirl-flutter screen.
 *   3. structuresInputs(model): the expensive simulator quantities (static thrust at full SOC, hover / max rpm,
 *      cruise strip loads, V_max level, rotor torque ratio). Computed once per design, plain JSON.
 *   4. analyzeStructures(model, inputs, opts): load cases LC1–LC6 on every rotor-carrying member (booms split at the
 *      wing, pod beams, tail boom, cross-shaft) and on the wing spar (cantilever from the centreline), margins of
 *      safety, deflections, modes vs 1P / 2P and the controller bandwidth, the whirl screen, tilt-hinge moments,
 *      re-sizing (spar caps, shear web, D-box skin, panel joints → structure.wingFactor; tube walls in 0.5 mm steps),
 *      harness routing (F9). Material / stiffness perturbations through opts.perturb, fixed sections through opts.fixed.
 *   5. buildBOM / rubricProxies / scoreRubric / rubricWeightSensitivity: the §5.6 part graph and the fixed rubric.
 *
 * Coordinates: the builder's body frame (x forward, y right, z down, origin at the CG) is moved to the datum frame
 * (body + model.cgDatum, the frame of the preset parameters). Forces in the load cases are written "up positive".
 */
import { G0, DEG, rodrigues } from '../core/math.js';
import { makeTrimContext, trimHover, fwTrim, evaluateTrim, bestTrimAt } from './trim.js';
import { staticThrustToWeight } from './performance.js';
import { estimateStaticThrust } from '../vehicle/builder.js';

export const STRUCTURES_LABEL = 'PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27)';
export const STRUCTURES_VERSION = 'e11-3';

// ------------------------------------------------------------------------------------------------ 1. constants
/** Materials (PLAN §5.2, fixed). G and ρ of the ±45° glass, ρ of the caps and Al are stated assumptions (not in §5.2). */
export const MATERIALS = Object.freeze({
  tube: { label: 'Pultruded CFRP tube', E: 80e9, G: 4e9, sigma: 250e6, tau: 30e6, rho: 1550 },
  rollWrapped: { label: 'Roll-wrapped CFRP tube (torsion-critical)', E: 55e9, G: 15e9, sigma: 300e6, tau: 90e6, rho: 1550 },
  wing: { label: 'UD carbon caps + ±45° glass web / D-box skin', Ecap: 110e9, sigmaCap: 600e6, rhoCap: 1550, Gglass: 11e9, tauGlass: 60e6, rhoGlass: 1900 },
  al: { label: 'Al 6061-T6 fittings', E: 69e9, sigmaY: 240e6, sigmaU: 290e6, tauU: 0.6 * 290e6, bearing: 1.5 * 240e6, rho: 2700 },
});
/** Material classes perturbed ±20 % one at a time (PLAN §4.4): every property of the class is scaled. */
export const MATERIAL_CLASSES = Object.freeze(['tube', 'rollWrapped', 'wing', 'al']);
export const FACTORS = Object.freeze({ fos: 1.5, fitting: 1.15, bearing: 1.25 });

/** Load-case constants (PLAN §5.1). */
export const LOADS = Object.freeze({
  tempC: 15, soc: 1.0,                     // LC1: maximum static thrust at 15 °C, full SOC
  nManoeuvre: 2.5, VC: 17, UdeC: 7.5, UdeD: 5, VDFactor: 1.25, rho0: 1.225,   // LC2 (Pratt)
  vTouch: 1.5, sEff: 0.029, oneLegFactor: 1.25, oneLegRollDeg: 5,             // LC3
  transportG: 3, handV: 100, handLat: 50,                                     // LC5
  tiltRate: 90 * DEG, bodyRate: 2.0, hForceFrac: 0.10, cruiseAlphaDeg: 5, propCNalpha: 0.15,   // LC6 analytic terms
});

/** Stated geometric / modelling assumptions (fixed for every design; listed in structures.md). */
export const ASSUMPTIONS = Object.freeze({
  tubeD: 0.025, tubeWall: 0.001,           // reference boom / pod-beam / tail-boom section Ø25 × 23 mm (PLAN §5.2)
  wallStep: 0.0005, wallMax: 0.004,        // F11 tube-wall steps
  sparFrac: 0.25,                          // spar web at 25 % chord (= the c/4 line); D-box = LE to the web
  depthEff: 0.85,                          // cap-centroid separation / airfoil depth at the spar
  capWidth: 0.012, capMin: 0.0002,         // UD cap width, minimum cap thickness (one ply)
  webMin: 0.0003, skinRef: 0.0005,         // minimum web; reference D-box skin 0.5 mm (PLAN §5.2)
  joinerDFrac: 0.75, joinerLength: 0.30, joinerWallMin: 0.0005,   // panel joint: CFRP joiner tube in the spar
  pinD: 0.006, lugT: 0.003, pinSpacingFrac: 0.5,                   // joint torsion pins (Al 6061), spacing × chord
  joinClear: 0.04,                         // member attachments within 40 mm outboard of a cut load the inboard panel
  post: { b: 0.025, t: 0.002 },            // tilt post / motor post: Al 6061 square tube 25 × 25 × 2 mm
  motorHeight: 0.03,                       // fixed-motor post height = hub height − 0.03 m
  hingePinD: 0.006, hingePinArm: 0.008,    // tilt-hinge pin (Al 6061, double shear) and its bending arm
  shaftODs: [0.012, 0.016, 0.020, 0.025],  // cross-shaft re-size catalogue (roll-wrapped), if wind-up fails
  windupMaxDeg: 0.5,                       // E5: differential pod tilt under the LC6 hinge moments
  servoK: 20,                              // N·m/rad tilt-servo + hinge holding stiffness (pre-registered, ±50 %)
  whirl: { gs: 0.03, C: 0.25, rho: 1.225 },
  resonanceBand: 0.15, couplingWarn: 2.0, couplingCrit: 1.2,
  deflLimitFracL: 0.01, deflLimitFracClear: 0.25, twistLimitDeg: 2.0, misalignLimitDeg: 1.5,
  harnessKgPerM: 0.06,                     // F9: rotor power harness (DC pair 2 × 12 AWG + ESC signal)
  servoLeadKgPerM: 0.012,                  // servo / signal-only lead (3 × 22 AWG); see structures.md
});

/** What must be measured / tested before any of this is more than screening (audit F27). */
export const MUST_MEASURE = Object.freeze([
  'Boom, pod-beam, tail-boom and cross-shaft tubes: actual OD / wall, E, G and the clamp-edge failure moment (4-point bend and torsion coupons from the purchased batch).',
  'Wing: as-built spar cap area, web and D-box skin layup; a static wing test to LC2 / LC3 limit with the tip / boom point loads; measured tip twist under a known torque (GJ).',
  'Panel joints and boom-to-wing clamps: proof test of each joint type to 1.5 × limit including the fitting factor.',
  'Tilt hinge: servo holding stiffness and backlash on the bench (replaces the pre-registered 20 N·m/rad), hinge pin / bearing play, and the hinge moments in flight (servo current logging).',
  'Modes: tap test of each rotor-carrying member and of the wing on the assembled aircraft (first bending / torsion) against the rotor 1P / 2P bands.',
  'Landing: gear + skid compliance (s_eff) and the touchdown load factor from a drop test.',
  'Whirl flutter: if any pod is flagged, a proper whirl-flutter analysis (pod pitch / yaw stiffness and damping from the measurements above) before high-speed flight.',
]);

/** Rubric (PLAN §5.6, weights FIXED). anchor = score change per unit of (proxy − reference proxy). */
export const RUBRIC = Object.freeze([
  { k: 1, key: 'uniqueParts', label: 'Unique part count', weight: 10, unit: 'parts (mirrored pair 1.5)', anchor: -0.5 },
  { k: 2, key: 'sharedShare', label: 'Identical / mirrored modules', weight: 6, unit: 'share of parts', anchor: 10 },   // +1 per +10 %
  { k: 3, key: 'joints', label: 'Joints and fasteners', weight: 8, unit: 'structural joints', anchor: -0.25 },
  { k: 4, key: 'tiltMech', label: 'Tilt mechanisms', weight: 10, unit: 'actuators / bearings + linkages', anchor: null },
  { k: 5, key: 'wiringM', label: 'Wiring length', weight: 6, unit: 'm', anchor: -2 },
  { k: 6, key: 'precision', label: 'Precision interfaces', weight: 8, unit: 'interfaces', anchor: -1 },
  { k: 7, key: 'assemblyS', label: 'Field assembly time (SKY3-015, 7.5 min)', weight: 10, unit: 's', anchor: -1 / 30 },
  { k: 8, key: 'transport', label: 'Transport (SKY3-014)', weight: 8, unit: 'pieces / layers', anchor: null },
  { k: 9, key: 'crash', label: 'Crash / prop-strike exposure', weight: 12, unit: 'composite', anchor: null },
  { k: 10, key: 'repair', label: 'Field repairability', weight: 10, unit: 'parts removed / spare types', anchor: null },
  { k: 11, key: 'costEur', label: 'Cost (BOM delta)', weight: 12, unit: '€', anchor: -1 / 25 },
]);
export const PRICES = Object.freeze({ tube25PerM: 18, tube12PerM: 8, tiltServo: 60, bearing: 4, machinedFitting: 15, printedBracket: 3, cantWedge: 2, connectorPair: 3, wirePerM: 2, crossShaftAssembly: 40 });
export const ASSEMBLY_TIMES = Object.freeze({ plug: 10, pin: 20, connector: 15, boltedClamp: 45, functionalCheck: 30, limitS: 450 });

// ------------------------------------------------------------------------------------------------ 2. primitives
const sq = (x) => x * x;
const fin = (x, d = null) => (Number.isFinite(x) ? x : d);
const r3 = (x) => (Number.isFinite(x) ? Math.round(x * 1000) / 1000 : x);

/** Thin-wall circular tube: A, I = π(D⁴−d⁴)/64, J = π(D⁴−d⁴)/32, Z = I/(D/2). A solid rod when wall ≥ D/2. */
export function tubeSection(D, wall) {
  const ro = D / 2, ri = Math.max(0, ro - wall);
  const I = (Math.PI * (ro ** 4 - ri ** 4)) / 4;
  return { D, wall: ro - ri, ro, ri, A: Math.PI * (ro * ro - ri * ri), I, J: 2 * I, Z: I / ro };
}
/** Closed-form cantilever checks (used by the tests). */
export const cantileverTip = (P, L, EI) => ({ deflection: (P * L ** 3) / (3 * EI), slope: (P * L * L) / (2 * EI), rootMoment: P * L });
export const cantileverUdl = (w, L, EI) => ({ deflection: (w * L ** 4) / (8 * EI), slope: (w * L ** 3) / (6 * EI), rootMoment: (w * L * L) / 2 });
export const torsionTwist = (T, L, GJ) => (T * L) / GJ;

/**
 * Cantilever (root at x = 0) under point loads {a, P} and couples {a, C}, uniform EI, superposition:
 * deflection v(x) and slope at x. Positive P and C bend the same way.
 */
export function cantileverDeflection(loads, x, EI) {
  let v = 0, th = 0;
  for (const l of loads) {
    const a = l.a;
    if (l.P) {
      if (x <= a) { v += (l.P * x * x * (3 * a - x)) / (6 * EI); th += (l.P * x * (2 * a - x)) / (2 * EI); }
      else { v += (l.P * a * a * (3 * x - a)) / (6 * EI); th += (l.P * a * a) / (2 * EI); }
    }
    if (l.C) {
      if (x <= a) { v += (l.C * x * x) / (2 * EI); th += (l.C * x) / EI; }
      else { v += (l.C * a * (2 * x - a)) / (2 * EI); th += (l.C * a) / EI; }
    }
  }
  return { v, slope: th };
}
/** Bending moment, shear and torque at x of a cantilever (root at 0) from loads {a, P, C, T} outboard of x. */
export function cantileverResultants(loads, x) {
  let M = 0, V = 0, T = 0;
  for (const l of loads) {
    if (l.a < x - 1e-12) continue;
    if (l.P) { M += l.P * (l.a - x); V += l.P; }
    if (l.C) M += l.C;
    if (l.T) T += l.T;
  }
  return { M, V, T };
}
/**
 * Static solution of a cantilever with variable stiffness by numerical integration on a grid (trapezoid):
 * curvature M/EI → slope → deflection. EIfn(x). Loads {a, P, C}. Returns { x[], M[], slope[], v[] }.
 */
export function cantileverStatic(grid, EIfn, loads) {
  const n = grid.length, M = new Array(n), th = new Array(n).fill(0), v = new Array(n).fill(0);
  for (let i = 0; i < n; i++) M[i] = cantileverResultants(loads, grid[i]).M;
  for (let i = 1; i < n; i++) {
    const dx = grid[i] - grid[i - 1];
    th[i] = th[i - 1] + 0.5 * dx * (M[i - 1] / EIfn(grid[i - 1]) + M[i] / EIfn(grid[i]));
    v[i] = v[i - 1] + 0.5 * dx * (th[i - 1] + th[i]);
  }
  return { x: grid, M, slope: th, v };
}
const interpGrid = (grid, arr, x) => {
  if (x <= grid[0]) return arr[0];
  for (let i = 1; i < grid.length; i++) if (x <= grid[i]) { const t = (x - grid[i - 1]) / (grid[i] - grid[i - 1]); return arr[i - 1] + t * (arr[i] - arr[i - 1]); }
  return arr[arr.length - 1];
};
const makeGrid = (L, extra = [], n = 80) => {
  const g = new Set();
  for (let i = 0; i <= n; i++) g.add(+((L * i) / n).toFixed(6));
  for (const a of extra) if (a >= 0 && a <= L) g.add(+a.toFixed(6));
  return [...g].sort((a, b) => a - b);
};

/**
 * Rayleigh first bending frequency of a cantilever (root clamped) carrying point masses {a, m} (distributed mass
 * already lumped by the caller), with the static deflection under their own weights as the trial shape:
 * ω² = g Σ m v / Σ m v². EI may be a number or a function of x. Upper bound of the exact frequency.
 */
export function rayleighBending({ L, EI, masses }) {
  const EIfn = typeof EI === 'function' ? EI : () => EI;
  const loads = masses.filter((p) => p.m > 0).map((p) => ({ a: Math.min(Math.max(p.a, 0), L), P: p.m * G0 }));
  const grid = makeGrid(L, loads.map((l) => l.a));
  const st = cantileverStatic(grid, EIfn, loads);
  let num = 0, den = 0;
  for (const l of loads) { const v = interpGrid(grid, st.v, l.a); num += (l.P / G0) * v; den += (l.P / G0) * v * v; }
  return den > 0 ? Math.sqrt((G0 * num) / den) / (2 * Math.PI) : null;
}
/** Rayleigh first torsion frequency of a shaft (root clamped) with polar inertias {a, I}: ω² = Σ I θ / Σ I θ². */
export function rayleighTorsion({ L, GJ, inertias }) {
  const GJfn = typeof GJ === 'function' ? GJ : () => GJ;
  const items = inertias.filter((p) => p.I > 0).map((p) => ({ a: Math.min(Math.max(p.a, 0), L), I: p.I }));
  if (!items.length) return null;
  const grid = makeGrid(L, items.map((p) => p.a));
  const T = grid.map((x) => items.reduce((s, p) => s + (p.a >= x - 1e-12 ? p.I : 0), 0));
  const th = [0];
  for (let i = 1; i < grid.length; i++) th.push(th[i - 1] + 0.5 * (grid[i] - grid[i - 1]) * (T[i - 1] / GJfn(grid[i - 1]) + T[i] / GJfn(grid[i])));
  let num = 0, den = 0;
  for (const p of items) { const t = interpGrid(grid, th, p.a); num += p.I * t; den += p.I * t * t; }
  return den > 0 ? Math.sqrt(num / den) / (2 * Math.PI) : null;
}
/**
 * Exact first frequency (Hz) of a uniform Euler–Bernoulli cantilever (mass/length mu, length L) with a tip point mass M
 * (no rotary inertia): 1 + cos β cosh β + (M/(mu L)) β (cos β sinh β − sin β cosh β) = 0, ω = β² √(EI/(mu L⁴)).
 */
export function ebTipMassFrequency({ L, EI, mu, M = 0 }) {
  const r = M / (mu * L);
  const f = (b) => 1 + Math.cos(b) * Math.cosh(b) + r * b * (Math.cos(b) * Math.sinh(b) - Math.sin(b) * Math.cosh(b));
  let lo = 1e-6, hi = 1.8751040687;
  if (f(hi) > 0) { while (f(hi) > 0 && hi < 4) hi += 0.01; }
  for (let i = 0; i < 200; i++) { const mid = 0.5 * (lo + hi); if (Math.sign(f(mid)) === Math.sign(f(lo))) lo = mid; else hi = mid; }
  const b = 0.5 * (lo + hi);
  return (b * b * Math.sqrt(EI / (mu * L ** 4))) / (2 * Math.PI);
}
/** Dunkerley estimate (lower bound): 1/f² = 1/f_beam² + 1/f_tip², f_beam = 1.8751²√(EI/(μL⁴))/2π, f_tip = √(3EI/(ML³))/2π. */
export function dunkerleyFrequency({ L, EI, mu, M = 0 }) {
  const fb = (1.8751040687 ** 2 * Math.sqrt(EI / (mu * L ** 4))) / (2 * Math.PI);
  if (!(M > 0)) return fb;
  const fm = Math.sqrt((3 * EI) / (M * L ** 3)) / (2 * Math.PI);
  return 1 / Math.sqrt(1 / (fb * fb) + 1 / (fm * fm));
}

/** NACA 4-digit half-thickness y_t/c at x/c (closed TE), scaled to the airfoil's t/c (SD7062 approximated). */
export const nacaHalfThickness = (x, tc) => 5 * tc * (0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4);
/**
 * D-box (LE to the spar web at sparFrac·c) of a chord-c section: enclosed area A, skin arc length, web depth,
 * Bredt–Batho J = 4A²/∮ds/t with skin t on the arc and web thickness on the web.
 */
export function dBoxSection(c, tc, skin, web = skin, sparFrac = ASSUMPTIONS.sparFrac) {
  const n = 200;
  let A = 0, arc = 0, xp = 0, yp = 0;
  for (let i = 1; i <= n; i++) {
    const u = (i / n) ** 2 * sparFrac;                 // clustered at the LE
    const y = nacaHalfThickness(u, tc);
    A += 2 * 0.5 * (y + yp) * (u - xp);
    arc += 2 * Math.hypot(u - xp, y - yp);
    xp = u; yp = y;
  }
  const h = 2 * nacaHalfThickness(sparFrac, tc) * c;
  const Aen = A * c * c, s = arc * c;
  return { A: Aen, arc: s, h, J: (4 * Aen * Aen) / (s / skin + h / web) };
}
/** Bredt–Batho shear stress of a single closed cell. */
export const bredtShear = (T, A, t) => Math.abs(T) / (2 * A * t);

/** Pratt gust load factor (EAS, sea-level density): μ = 2(W/S)/(ρ c̄ a g), K_g = 0.88μ/(5.3+μ), Δn = ρ K_g U V a / (2 W/S). */
export function prattGust({ WS, a, cbar, V, Ude, rho = LOADS.rho0 }) {
  const mu = (2 * WS) / (rho * cbar * a * G0);
  const Kg = (0.88 * mu) / (5.3 + mu);
  const dn = (rho * Kg * Ude * V * a) / (2 * WS);
  return { mu, Kg, dn, n: 1 + dn };
}
/** Touchdown impact factor n_L = 1 + v²/(2 g s_eff). */
export const landingFactor = (v = LOADS.vTouch, s = LOADS.sEff) => 1 + (v * v) / (2 * G0 * s);
/** Fixed whirl-flutter screen (PLAN §5.3): q_wf = g_s K/(C A R), V_wf = √(2 q_wf/ρ). Comparative, order of magnitude. */
export function whirlScreen(K, R, o = ASSUMPTIONS.whirl) {
  const A = Math.PI * R * R;
  const q = (o.gs * K) / (o.C * A * R);
  return { q, V: Math.sqrt((2 * q) / o.rho) };
}
/** Springs in series (ignores non-finite / non-positive entries). */
export const seriesK = (...ks) => { const v = ks.filter((k) => Number.isFinite(k) && k > 0); return v.length ? 1 / v.reduce((s, k) => s + 1 / k, 0) : null; };
/** Thin-airfoil flap effectiveness τ for a plain flap of chord fraction cf. */
export const flapEffectiveness = (cf) => { const th = Math.acos(2 * cf - 1); return 1 - (th - Math.sin(th)) / Math.PI; };

// ------------------------------------------------------------------------------------------------ materials / perturbation
function materials(perturb = {}) {
  const m = JSON.parse(JSON.stringify(MATERIALS));
  const mc = perturb.material || {};
  for (const [cls, f] of Object.entries(mc)) {
    if (!m[cls]) continue;
    for (const k of Object.keys(m[cls])) if (typeof m[cls][k] === 'number' && !k.startsWith('rho')) m[cls][k] *= f;
  }
  return m;
}

// ------------------------------------------------------------------------------------------------ 3. inputs (expensive)
/**
 * Simulator quantities used by the load cases (computed once per design; plain JSON so it can be cached):
 * static thrust per rotor at 15 °C / full SOC (LC1) and the moment-balanced factor, hover shares, hover / max rpm,
 * wing and tail strip loads at the 17 m/s cruise trim (LC2 shape), V_max level (V_D), rotor torque/thrust ratio.
 * rpmBands (reported beside the pre-registered hover-to-max 1P / 2P check, never counted as a §5.3 flag): the trim rpm
 * of every rotor through the transition (best trim at 2–10 m/s), in the cruise configuration from the lowest feasible
 * fixed-wing speed up to V_max level, and the rotors stopped in cruise (they spin down through every lower frequency).
 */
export function structuresInputs(model, o = {}) {
  const tempC = o.tempC ?? LOADS.tempC, soc = o.soc ?? LOADS.soc;
  const ctx = makeTrimContext(model, { tempC, soc });
  const tw = staticThrustToWeight(model, { tempC }, { ctx, soc });
  const hv = trimHover(ctx);
  const fw = fwTrim(ctx, LOADS.VC);
  const cgD = model.cgDatum;
  const strips = [], tail = [];
  if (fw && fw.feasible) {
    const ev = evaluateTrim(ctx, fw).ev;
    for (const s of ev.surfaces || []) {
      const ms = model.surfaces.find((q) => q.name === s.name);
      if (!s.strips || !ms) continue;
      s.strips.forEach((st, i) => {
        const g = ms.strips[i];
        const rec = { x: g.pos[0] + cgD[0], y: g.pos[1] + cgD[1], z: g.pos[2] + cgD[2], up: -st.F[2], chord: g.chord, area: g.area, q: st.q, Cm: st.Cm ?? 0 };
        if (s.group === 'wing') strips.push(rec); else if (s.group === 'htail') tail.push(rec);
      });
    }
  }
  // V_max level by bisection on the trim (V_D = 1.25 V_max, PLAN §5.1; G5 flown speeds replace it when available)
  let lo = LOADS.VC, hi = 50, warm = fw?.warm;
  for (let k = 0; k < 9; k++) { const mid = 0.5 * (lo + hi); const r = fwTrim(ctx, mid, { warm }); if (r && r.feasible) { lo = mid; warm = r.warm; } else hi = mid; }
  const rpmBands = rpmBandsOf(ctx, model, fw, fwTrim(ctx, lo, { warm }), lo, hv);
  const Vbus = model.derived?.twBusVoltage;
  const qRatio = model.rotors.map((r) => { const e = estimateStaticThrust(r, ctx.rho, { Vbus }); return e.T > 0 ? e.Qm / e.T : 0; });
  return {
    version: STRUCTURES_VERSION, tempC, soc, rho: ctx.rho, mass: model.mass,
    thrustMaxN: tw.perRotorN.slice(), twMax: tw.tw, twBalanced: tw.twBalanced, hoverSharesN: (model.derived?.hoverShares || []).slice(),
    rpmHover: (hv?.rpm || []).slice(), rpmMax: (hv?.rpmMax || []).slice(), hoverFeasible: !!hv?.feasible,
    cruiseFeasible: !!fw?.feasible, cruiseThrustN: (fw?.thrust || []).slice(), strips, tailStrips: tail,
    vMaxLevel: lo, qRatio, rpmBands,
  };
}

/** Trim rpm bands through the transition and in cruise (see structuresInputs). Plain JSON. */
function rpmBandsOf(ctx, model, fwC, fwMax, vMax, hv) {
  const n = model.rotors.length;
  const transition = [], cruise = [];
  for (const V of [2, 4, 6, 8, 10, 12, 14]) {
    const b = bestTrimAt(ctx, V);
    const t = b.best;
    if (!t || !t.feasible) continue;
    (t.modeLabel === 'fw' ? cruise : transition).push({ V, rpm: t.rpm.slice(), mode: t.modeLabel });
  }
  for (const [V, t] of [[LOADS.VC, fwC], [vMax, fwMax]]) if (t && t.feasible) cruise.push({ V, rpm: t.rpm.slice(), mode: 'fw' });
  const range = (list, i) => { const v = list.map((q) => q.rpm[i]).filter((x) => x > 1); return v.length ? [Math.min(...v), Math.max(...v)] : null; };
  const rotors = model.rotors.map((r, i) => {
    const tr = range(transition, i), cr = range(cruise, i);
    const stopped = cruise.length > 0 && cruise.every((q) => !(q.rpm[i] > 1));
    return { name: r.name, transition: tr, cruise: cr, stoppedInCruise: stopped, hover: hv?.rpm?.[i] ?? null, max: hv?.rpmMax?.[i] ?? null };
  });
  return { speedsTransition: transition.map((q) => q.V), speedsCruise: cruise.map((q) => q.V), rotors, n };
}

// ------------------------------------------------------------------------------------------------ 4. geometry extraction
function wingGeom(p) {
  const w = p.wing, bh = w.span / 2;
  const yc = Math.min(Math.max((w.centerSpan ?? 0) / 2, 0), bh * 0.98);
  const cr = w.rootChord, ct = w.tipChord ?? cr;
  const chord = (y) => (Math.abs(y) <= yc ? cr : cr + ((ct - cr) * (Math.abs(y) - yc)) / (bh - yc));
  const tL = Math.tan(w.sweepC4 ?? 0);
  const xSpar = (y) => (w.x ?? 0) - tL * Math.abs(y);                          // spar web on the c/4 line (sparFrac 0.25)
  const xLE = (y) => xSpar(y) + 0.25 * chord(y), xTE = (y) => xSpar(y) - 0.75 * chord(y);
  const zAt = (y) => (w.z ?? 0) - Math.abs(y) * Math.tan(w.dihedral ?? 0);
  const n = Math.max(1, Math.round(w.panels ?? 1));
  const cuts = [];
  if (n > 1) {
    if (n % 2 === 0) { for (let i = 1; i < n / 2; i++) cuts.push((bh * i) / (n / 2)); cuts.push(0); }
    else { const k = (n - 1) / 2; for (let i = 0; i < k; i++) cuts.push(yc + ((bh - yc) * i) / k); }
  }
  return { bh, yc, cr, ct, chord, xSpar, xLE, xTE, zAt, tc: w.airfoil?.tc ?? 0.12, cuts: cuts.filter((y) => y > 1e-6).sort((a, b) => a - b), panels: n };
}

/**
 * Member pieces (cantilevers): twin booms split at the wing (front piece clamped at the LE, rear at the TE), pod beams
 * (clamped at the wing LE / TE at their station), the tail boom (clamped at the fuselage aft end). Masses (components)
 * and gear attachments are assigned to the piece that carries them; the cross-shaft (E5) is a separate member whose
 * weight reacts half on each front piece at its pivot.
 */
function extractPieces(model, wg) {
  const cg = model.cgDatum, D = (q) => [q[0] + cg[0], q[1] + cg[1], q[2] + cg[2]];
  const p = model.params;
  const pieces = [];
  let shaft = null;
  for (const b of model.geometry.parts.filter((q) => q.type === 'boom' && !q.id.startsWith('pylon'))) {
    const s = D(b.start), e = D(b.end), y = 0.5 * (s[1] + e[1]), z = 0.5 * (s[2] + e[2]);
    const xMax = Math.max(s[0], e[0]), xMin = Math.min(s[0], e[0]);
    const dia = 2 * b.radius;
    if (b.role === 'crossShaft') {
      const cs = p.rotors?.tilt?.crossShaft || {};
      shaft = { id: b.id, x: s[0], z, yHalf: Math.abs(e[1] - s[1]) / 2, span: Math.abs(e[1] - s[1]), D: b.shaftDiameter ?? cs.diameter ?? 0.012, wall: cs.wall ?? 0.001, chord: b.chord ?? 0, servo: b.tiltServoDriven, masses: [] };
      continue;
    }
    // fresh arrays per piece (the front and rear pieces of one boom must not share them)
    const base = () => ({ part: b.id, y, z, D: Math.abs(dia - 0.025) < 1e-6 ? ASSUMPTIONS.tubeD : dia, wallBuilt: ASSUMPTIONS.tubeWall, masses: [], gear: [], rotors: [] });
    if (b.role === 'podBeam') {
      const front = s[0] > wg.xSpar(y) || e[0] > wg.xSpar(y);
      if (front) pieces.push({ ...base(), id: `${b.id}`, role: 'podBeam', rootX: wg.xLE(y), dir: 1, tipX: xMax });
      else pieces.push({ ...base(), id: `${b.id}`, role: 'podBeam', rootX: wg.xTE(y), dir: -1, tipX: xMin });
    } else if (b.id === 'tailboom') {
      pieces.push({ ...base(), id: 'tailboom', role: 'tailBoom', rootX: xMax, dir: -1, tipX: xMin });
    } else {
      const xle = wg.xLE(y), xte = wg.xTE(y);
      if (xMax > xle + 0.05) pieces.push({ ...base(), id: `${b.id} (front)`, role: 'boom', rootX: xle, dir: 1, tipX: xMax });
      if (xMin < xte - 0.05) pieces.push({ ...base(), id: `${b.id} (rear)`, role: 'boom', rootX: xte, dir: -1, tipX: xMin });
    }
  }
  for (const pc of pieces) pc.L = Math.abs(pc.tipX - pc.rootX);
  const onPiece = (q, pc, tol = 0.06) => Math.abs(q[1] - pc.y) <= tol && (pc.dir > 0 ? q[0] >= pc.rootX - 0.03 && q[0] <= pc.tipX + 0.06 : q[0] <= pc.rootX + 0.03 && q[0] >= pc.tipX - 0.06);
  const stationOf = (pc, x) => Math.min(Math.max((x - pc.rootX) * pc.dir, 0), pc.L);
  const tailCarrier = pieces.find((q) => q.role === 'tailBoom');
  const rearBooms = pieces.filter((q) => q.role === 'boom' && q.dir < 0);
  const wingItems = [], fuselageItems = [];
  const fusHalf = (p.fuselage?.width ?? 0.2) / 2;
  for (const c of model.components) {
    const q = D(c.pos);
    if (['payload', 'battery', 'avionics', 'fuselage', 'wiringMisc', 'extra'].includes(c.group)) { fuselageItems.push({ name: c.name, m: c.mass, x: q[0], y: q[1], z: q[2] }); continue; }
    if (c.group === 'booms') continue;                                   // tube masses: distributed by the sizing rule below
    if (c.group === 'wing') { wingItems.push({ name: c.name, m: c.mass, x: q[0], y: q[1], z: q[2], chord: c.chord ?? null, span: c.span ?? null, panel: true }); continue; }
    if (shaft && c.group === 'tilt' && Math.abs(q[0] - shaft.x) < 0.06 && Math.abs(q[1]) < shaft.yHalf - 0.06) { shaft.masses.push({ name: c.name, m: c.mass, y: q[1], z: q[2] }); continue; }
    const isTail = c.group === 'tail' || /^servo (elevator|rudder)/.test(c.name);
    if (isTail) {
      if (tailCarrier) { tailCarrier.masses.push({ name: c.name, m: c.mass, a: stationOf(tailCarrier, q[0]), h: tailCarrier.z - q[2], kind: 'tail', x: q[0], y: q[1] }); continue; }
      if (rearBooms.length) {
        const same = rearBooms.filter((b) => Math.sign(b.y) === Math.sign(q[1]) && Math.abs(q[1]) > 0.02);
        const tgt = same.length ? same : rearBooms;
        for (const b of tgt) b.masses.push({ name: c.name, m: c.mass / tgt.length, a: stationOf(b, q[0]), h: b.z - q[2], kind: 'tail', x: q[0], y: q[1] });
        continue;
      }
    }
    const pc = pieces.find((x) => onPiece(q, x));
    if (pc) { pc.masses.push({ name: c.name, m: c.mass, a: stationOf(pc, q[0]), h: pc.z - q[2], kind: c.group, x: q[0], y: q[1] }); continue; }
    if (Math.abs(q[1]) > fusHalf) wingItems.push({ name: c.name, m: c.mass, x: q[0], y: q[1], z: q[2] });
    else fuselageItems.push({ name: c.name, m: c.mass, x: q[0], y: q[1], z: q[2] });
  }
  // cross-shaft weight: simply supported between the pivots → half on each front piece at the shaft station
  if (shaft) {
    const tot = shaft.masses.reduce((s, x) => s + x.m, 0);
    for (const side of [1, -1]) {
      const pc = pieces.find((x) => onPiece([shaft.x, side * shaft.yHalf, shaft.z], x, 0.08));
      if (pc) pc.masses.push({ name: 'cross-shaft assembly (half)', m: tot / 2, a: stationOf(pc, shaft.x), h: pc.z - shaft.z, kind: 'shaft', x: shaft.x, y: side * shaft.yHalf });
    }
  }
  // gear attachments
  const gearPart = model.geometry.parts.find((q) => q.type === 'gear');
  const gear = [];
  for (const a of gearPart?.attach || []) {
    const q = D(a);
    const pc = pieces.find((x) => onPiece(q, x));
    gear.push({ x: q[0], y: q[1], piece: pc ? pc.id : null });
    if (pc) pc.gear.push({ a: stationOf(pc, q[0]), x: q[0], y: q[1] });
  }
  // rotors
  model.rotors.forEach((r, i) => {
    const hub = D(r.hub), piv = r.pivot ? D(r.pivot) : hub;
    const tilting = r.tiltServo >= 0;
    const xs = tilting ? piv[0] : hub[0];
    const pc = pieces.find((x) => onPiece([xs, hub[1], hub[2]], x, 0.06));
    const g = p.rotors?.[r.group] || {};
    const rec = { i, name: r.name, group: r.group, tilting, hub, pivot: piv, axis: r.axis.slice(), R: r.R, J: r.J ?? 0, blades: r.blades ?? 2, spin: r.spin, mount: g.mount || 'boom', cant: g.cant ?? 0, servo: r.tiltServo, hinge: r.hinge, pusher: !!r.pusher, piece: pc ? pc.id : null };
    if (pc) { rec.a = stationOf(pc, xs); rec.hHub = pc.z - hub[2]; rec.hPivot = pc.z - piv[2]; pc.rotors.push(rec); }
  });
  const rotors = model.rotors.map((r, i) => pieces.flatMap((pc) => pc.rotors).find((x) => x.i === i) || { i, name: r.name, group: r.group, tilting: r.tiltServo >= 0, hub: D(r.hub), pivot: r.pivot ? D(r.pivot) : D(r.hub), axis: r.axis.slice(), R: r.R, J: r.J ?? 0, piece: null, servo: r.tiltServo });
  return { pieces, shaft, wingItems, fuselageItems, gear, rotors, D };
}

/** Tube pieces with their distributed tube mass lumped into 10 points (for loads and modes) at the given wall. */
function pieceMassPoints(pc, wall, mat) {
  const sec = tubeSection(pc.D, wall);
  const mPerL = mat.tube.rho * sec.A;
  const pts = pc.masses.map((m) => ({ ...m }));
  const n = 10;
  for (let k = 0; k < n; k++) pts.push({ name: 'tube', m: (mPerL * pc.L) / n, a: ((k + 0.5) * pc.L) / n, h: 0, kind: 'tube', x: pc.rootX + pc.dir * ((k + 0.5) * pc.L) / n, y: pc.y });
  return pts;
}

// ------------------------------------------------------------------------------------------------ 4b. analysis
const MEMBER_MAT = (role) => (role === 'crossShaft' ? 'rollWrapped' : 'tube');

/**
 * Structural analysis of one design. inputs = structuresInputs(model). opts:
 *   ref:      the reference design's result (its sized spar / joints / tube excess; null for the reference itself),
 *   perturb:  { material: { tube|rollWrapped|wing|al: factor }, servoK: factor, dboxGJ: factor },
 *   fixed:    a previous result of the same design: evaluate its sized sections (no re-sizing) — perturbation runs,
 *   hingeSim: [{ name, peakHingeNm, stallNm, n }] tilt-servo hinge moments from flown runs (LC6, sim side).
 */
export function analyzeStructures(model, inputs, opts = {}) {
  const perturb = opts.perturb || {};
  const mat = materials(perturb);
  const p = model.params, W = model.mass * G0;
  const wg = wingGeom(p);
  const ex = extractPieces(model, wg);
  const { pieces, shaft, wingItems, gear, rotors } = ex;
  const cgD = model.cgDatum;
  const FOS = FACTORS.fos, FF = FACTORS.fitting;
  const ctrlBW = Math.max(...[...(p.control?.mcRateBW || [12]), ...(p.control?.fwRateBW || [])]);
  const fCtrl = ctrlBW / (2 * Math.PI);
  const Tmax = inputs.thrustMaxN, Tsum = Tmax.reduce((s, t) => s + t, 0);
  const n1 = Tsum / W;
  const Tbal = inputs.hoverSharesN.map((s) => (inputs.twBalanced ?? 1) * s);
  const n1b = inputs.twBalanced ?? 1;
  const nL = landingFactor();
  // LC2 load factor (Pratt at V_C and V_D with each design's own W/S and lift slope)
  const S = model.derived?.wingArea ?? 0.7, WS = W / S, cbar = model.derived?.mac ?? 0.28;
  const wingSurf = model.surfaces.filter((s) => s.group === 'wing');
  const aWing = wingSurf.length ? wingSurf.reduce((s, q) => s + q.CLalpha, 0) / wingSurf.length : 5;
  const VD = LOADS.VDFactor * inputs.vMaxLevel;
  const gC = prattGust({ WS, a: aWing, cbar, V: LOADS.VC, Ude: LOADS.UdeC });
  const gD = prattGust({ WS, a: aWing, cbar, V: VD, Ude: LOADS.UdeD });
  const n2 = Math.max(LOADS.nManoeuvre, gC.n, gD.n);
  // gear reaction shares (rigid plane on the legs, CG station)
  const legShare = (() => {
    if (!gear.length) return [];
    const xb = gear.reduce((s, g) => s + g.x, 0) / gear.length, yb = gear.reduce((s, g) => s + g.y, 0) / gear.length;
    const sxx = gear.reduce((s, g) => s + sq(g.x - xb), 0), syy = gear.reduce((s, g) => s + sq(g.y - yb), 0);
    return gear.map((g) => 1 / gear.length + (sxx > 0 ? ((g.x - xb) * (cgD[0] - xb)) / sxx : 0) + (syy > 0 ? ((g.y - yb) * (cgD[1] - yb)) / syy : 0));
  })();
  // fin load at full rudder (LC4 cruise)
  const fin0 = model.surfaces.find((s) => s.group === 'fin' || s.group === 'vtail');
  const qC = 0.5 * LOADS.rho0 * LOADS.VC ** 2;
  const finForce = fin0 ? qC * (p.tail?.finArea ?? 0.06) * fin0.CLalpha * flapEffectiveness(p.tail?.rudderChord ?? 0.35) * (p.tail?.max ?? 25 * DEG) : 0;
  const gyroOmega = (i) => ((inputs.rpmMax[i] || 0) * 2 * Math.PI) / 60;
  const shaftOf = (r) => (shaft && r.tilting && r.servo === shaft.servo ? shaft : null);

  // ---------------------------------------------------------------- per-piece load cases
  const fixedPiece = (id) => opts.fixed?.pieces?.find((q) => q.id === id);
  const pieceRes = [];
  for (const pc of pieces) {
    const side = Math.sign(pc.y) || 1;
    const matK = MEMBER_MAT(pc.role);
    const buildLCs = (wall) => {
      const pts = pieceMassPoints(pc, wall, mat);
      const inertia = (n) => pts.map((m) => ({ a: m.a, P: -n * m.m * G0 }));
      const LC = [];
      const rotorLoads = (Ti) => pc.rotors.flatMap((r) => {
        const T = Ti[r.i] || 0, Q = T * (inputs.qRatio[r.i] || 0), c = r.cant || 0;
        return [{ a: r.a, P: T * Math.cos(c) }, { a: r.a, PL: T * Math.sin(c), T: T * Math.sin(c) * (r.hHub ?? 0) }, { a: r.a, CL: Q }];
      });
      LC.push({ lc: 'LC1', label: 'hover, max static thrust', loads: [...rotorLoads(Tmax), ...inertia(n1)] });
      LC.push({ lc: 'LC1b', label: 'hover, moment-balanced max', loads: [...rotorLoads(Tbal), ...inertia(n1b)] });
      const tailUp = pts.some((m) => m.kind === 'tail') ? (inputs.tailStrips || []).filter((s) => pc.role === 'tailBoom' || Math.sign(s.y) === side || Math.abs(s.y) < 0.02).reduce((s, q) => s + q.up, 0) : 0;
      const tailA = pts.filter((m) => m.kind === 'tail').reduce((s, m, _, arr) => s + m.a / arr.length, 0);
      LC.push({ lc: 'LC2', label: `manoeuvre / gust n = ${n2.toFixed(2)}`, loads: [...inertia(n2), ...(tailUp ? [{ a: tailA, P: tailUp * n2 }] : [])] });
      const gearLoads = (fac) => pc.gear.map((gq) => { const k = gear.findIndex((g) => Math.abs(g.x - gq.x) < 1e-6 && Math.abs(g.y - gq.y) < 1e-6); return { a: gq.a, P: fac * nL * W * (legShare[k] ?? 0) }; });
      LC.push({ lc: 'LC3', label: `touchdown n_L = ${nL.toFixed(2)}`, loads: [...inertia(nL), ...gearLoads(1)] });
      const tan5 = Math.tan(LOADS.oneLegRollDeg * DEG), f1 = LOADS.oneLegFactor;
      LC.push({ lc: 'LC3b', label: 'one side first (1.25 n_L, 5° roll)', loads: [...inertia(nL), ...gearLoads(1)].flatMap((l) => [{ a: l.a, P: f1 * l.P }, { a: l.a, PL: f1 * l.P * tan5 }]) });
      // LC4 hover motor-out: each other rotor out, the rest at max (bound of the allocator's worst-case trim)
      for (const k of model.rotors.map((_, i) => i)) {
        if (!pc.rotors.length) break;
        const Ti = Tmax.map((t, i) => (i === k ? 0 : t));
        const nk = Ti.reduce((s, t) => s + t, 0) / W;
        LC.push({ lc: 'LC4', label: `hover motor-out (${model.rotors[k].name})`, loads: [...rotorLoads(Ti), ...inertia(nk)] });
      }
      // LC4 cruise: one tilt rotor out, the other at max thrust axially, full rudder
      const cruiseL = [];
      for (const r of pc.rotors.filter((q) => q.tilting)) cruiseL.push({ a: r.a, C: Tmax[r.i] * (r.hPivot ?? 0) * (r.pusher ? -1 : 1) });
      if (pts.some((m) => m.kind === 'tail') && finForce > 0) {
        const fins = pts.filter((m) => m.kind === 'tail' && /fin/.test(m.name));
        const share = pc.role === 'tailBoom' ? 1 : 1 / Math.max(1, pieces.filter((q) => q.role === 'boom' && q.dir < 0).length);
        const hcp = fins.length ? fins.reduce((s, m) => s + m.h * m.m, 0) / fins.reduce((s, m) => s + m.m, 0) : 0.1;
        cruiseL.push({ a: tailA, PL: finForce * share, T: finForce * share * hcp });
      }
      cruiseL.push(...inertia(1));
      LC.push({ lc: 'LC4c', label: 'cruise tilt-rotor out, full rudder', loads: cruiseL });
      LC.push({ lc: 'LC5a', label: 'transport 3 g', loads: inertia(LOADS.transportG) });
      for (const r of pc.rotors) LC.push({ lc: 'LC5b', label: `hand load at ${r.name} mount`, loads: [{ a: r.a, P: LOADS.handV }, { a: r.a, PL: LOADS.handLat, T: LOADS.handLat * (r.hHub ?? 0) }] });
      return { LC, pts };
    };
    const evalWall = (wall, m = mat) => {
      const sec = tubeSection(pc.D, wall);
      const { LC, pts } = buildLCs(wall);
      const M = m[matK];
      const out = [];
      for (const c of LC) {
        const stations = [0, ...c.loads.map((l) => l.a)];
        let worst = null;
        for (const x of stations) {
          const vert = c.loads.filter((l) => l.P || l.C).map((l) => ({ a: l.a, P: l.P || 0, C: l.C || 0, T: l.T || 0 }));
          const lat = c.loads.filter((l) => l.PL || l.CL).map((l) => ({ a: l.a, P: l.PL || 0, C: l.CL || 0 }));
          const rv = cantileverResultants(vert, x), rl = cantileverResultants(lat, x);
          const T = c.loads.reduce((s, l) => s + (l.a >= x - 1e-12 && l.T ? l.T : 0), 0);
          const ff = x < 1e-9 ? FF : 1;
          const sig = (FOS * ff * Math.hypot(rv.M, rl.M)) / sec.Z;
          const tau = FOS * ff * ((Math.abs(T) * sec.ro) / sec.J + (2 * Math.hypot(rv.V, rl.V)) / sec.A);
          const R = Math.hypot(sig / M.sigma, tau / M.tau);
          if (!worst || R > worst.R) worst = { R, x, M: Math.hypot(rv.M, rl.M), T, sigmaMPa: sig / 1e6, tauMPa: tau / 1e6 };
        }
        out.push({ lc: c.lc, label: c.label, ...worst, mos: 1 / worst.R - 1 });
      }
      const gov = out.reduce((a, b) => (b.R > a.R ? b : a));
      return { sec, out, gov, LC, pts };
    };
    const fixedW = fixedPiece(pc.id)?.wallSized;
    const built = evalWall(pc.wallBuilt);
    let wall = fixedW ?? pc.wallBuilt;
    if (fixedW == null) { while (evalWall(wall).gov.mos < 0 && wall < ASSUMPTIONS.wallMax - 1e-9) wall += ASSUMPTIONS.wallStep; }
    const sized = evalWall(wall);
    const M = mat[matK];
    const EI = M.E * sized.sec.I, GJ = M.G * sized.sec.J;
    // LC1 deflection / slope at each rotor station (vertical + lateral planes)
    const lc1 = sized.LC.find((c) => c.lc === 'LC1');
    const vert = lc1.loads.filter((l) => l.P || l.C).map((l) => ({ a: l.a, P: l.P || 0, C: l.C || 0 }));
    const lat = lc1.loads.filter((l) => l.PL || l.CL).map((l) => ({ a: l.a, P: l.PL || 0, C: l.CL || 0 }));
    const defl = pc.rotors.map((r) => {
      const dv = cantileverDeflection(vert, r.a, EI), dl = cantileverDeflection(lat, r.a, EI);
      return { rotor: r.name, a: r.a, deflMm: 1000 * Math.hypot(dv.v, dl.v), slopeDeg: Math.hypot(dv.slope, dl.slope) / DEG };
    });
    const tipA = pc.rotors.length ? Math.max(...pc.rotors.map((r) => r.a)) : pc.L;
    // modes: Rayleigh bending (all masses incl. tube), Rayleigh torsion (masses offset from the axis + prop diametral inertia)
    const masses = sized.pts.map((m) => ({ a: m.a, m: m.m }));
    const fBend = rayleighBending({ L: pc.L, EI, masses });
    const fBendBuilt = rayleighBending({ L: pc.L, EI: M.E * built.sec.I, masses: built.pts.map((m) => ({ a: m.a, m: m.m })) });
    const inert = sized.pts.filter((m) => m.kind !== 'tube').map((m) => ({ a: m.a, I: m.m * sq(m.h || 0) + (/^motor\+prop/.test(m.name) ? 0.5 * (rotors.find((r) => m.name.endsWith(r.name))?.J || 0) : 0) }));
    const fTors = rayleighTorsion({ L: pc.L, GJ, inertias: inert });
    pieceRes.push({
      id: pc.id, role: pc.role, side, y: pc.y, rootX: pc.rootX, L: pc.L, D: pc.D, material: matK,
      wallBuilt: pc.wallBuilt, wallSized: wall, rotors: pc.rotors.map((r) => r.name), gearLegs: pc.gear.length,
      lcBuilt: built.out.map((o) => ({ lc: o.lc, label: o.label, mos: o.mos, M: o.M, T: o.T, x: o.x })),
      mosBuilt: built.gov.mos, govBuilt: built.gov.lc, govBuiltLabel: built.gov.label, mosSized: sized.gov.mos, govSized: sized.gov.lc,
      EI, GJ, deflection: defl, tipStation: tipA, fBend, fBendBuilt, fTors,
      massKgBuilt: mat.tube.rho * tubeSection(pc.D, pc.wallBuilt).A * pc.L, massKgSized: mat[matK].rho * sized.sec.A * pc.L,
      centroidX: pc.rootX + pc.dir * pc.L / 2, sumML: sized.pts.filter((m) => m.kind !== 'tube').reduce((s, m) => s + m.m * m.a, 0),
      _pc: pc, _pts: sized.pts,
    });
  }
  const pieceById = (id) => pieceRes.find((q) => q.id === id);

  // ---------------------------------------------------------------- wing (right half, cantilever from the centreline)
  const yGrid = (() => { const g = new Set(); for (let k = 0; k <= Math.round(wg.bh / 0.01); k++) g.add(+Math.min(k * 0.01, wg.bh).toFixed(4)); for (const c of wg.cuts) g.add(+c.toFixed(4)); for (const pc of pieces) if (pc.y > 0) g.add(+pc.y.toFixed(4)); return [...g].sort((a, b) => a - b); })();
  const rightPieces = pieceRes.filter((q) => q.y > 0 && q.role !== 'tailBoom');
  const wingR = wingItems.filter((w) => w.y > 0);
  const xs = (y) => wg.xSpar(y);
  // every load on a piece enters the wing at (x_load, y_piece) as a vertical force and a torque about the spar
  const pieceToWing = (pr, lcName, filter = null) => {
    const pc = pr._pc;
    const L = [];
    const cases = rebuildPieceLC(pr, lcName);
    for (const c of cases) {
      if (filter && !filter(c)) continue;
      const loads = [];
      for (const l of c.loads) {
        const x = pc.rootX + pc.dir * l.a;
        if (l.P) loads.push({ y: pc.y, F: l.P, tq: l.P * (x - xs(pc.y)) });
        if (l.C) loads.push({ y: pc.y, F: 0, tq: l.C * pc.dir });
      }
      L.push({ label: c.label, loads });
    }
    return L;
  };
  function rebuildPieceLC(pr, lcName) {
    // reconstruct the load cases of a sized piece (same rules as above)
    const pc = pr._pc;
    const pts = pr._pts;
    const inertia = (n) => pts.map((m) => ({ a: m.a, P: -n * m.m * G0 }));
    const rotorLoads = (Ti) => pc.rotors.flatMap((r) => { const T = Ti[r.i] || 0, c = r.cant || 0; return [{ a: r.a, P: T * Math.cos(c) }]; });
    const gearLoads = (fac) => pc.gear.map((gq) => { const k = gear.findIndex((g) => Math.abs(g.x - gq.x) < 1e-6 && Math.abs(g.y - gq.y) < 1e-6); return { a: gq.a, P: fac * nL * W * (legShare[k] ?? 0) }; });
    const tailA = pts.filter((m) => m.kind === 'tail').reduce((s, m, _, arr) => s + m.a / arr.length, 0);
    const tailUp = pts.some((m) => m.kind === 'tail') ? (inputs.tailStrips || []).filter((s) => pc.role === 'tailBoom' || Math.sign(s.y) === Math.sign(pc.y) || Math.abs(s.y) < 0.02).reduce((s, q) => s + q.up, 0) : 0;
    switch (lcName) {
      case 'LC1': return [{ label: 'LC1', loads: [...rotorLoads(Tmax), ...inertia(n1)] }];
      case 'LC1b': return [{ label: 'LC1b', loads: [...rotorLoads(Tbal), ...inertia(n1b)] }];
      case 'LC2': return [{ label: 'LC2', loads: [...inertia(n2), ...(tailUp ? [{ a: tailA, P: tailUp * n2 }] : [])] }];
      case 'LC3': return [{ label: 'LC3', loads: [...inertia(nL), ...gearLoads(1)] }];
      case 'LC4': return model.rotors.map((_, k) => { const Ti = Tmax.map((t, i) => (i === k ? 0 : t)); return { label: `LC4-${k}`, k, loads: [...rotorLoads(Ti), ...inertia(Ti.reduce((s, t) => s + t, 0) / W)] }; });
      case 'LC4c': return [{ label: 'LC4c', loads: [...pc.rotors.filter((q) => q.tilting).map((r) => ({ a: r.a, C: Tmax[r.i] * (r.hPivot ?? 0) * (r.pusher ? -1 : 1) })), ...inertia(1)] }];
      case 'LC5a': return [{ label: 'LC5a', loads: inertia(LOADS.transportG) }];
      default: return [];
    }
  }
  const wingSelf = (n) => wingR.map((w) => ({ y: w.y, F: -n * w.m * G0, tq: -n * w.m * G0 * (w.x - xs(w.y)) }));
  const liftLoads = (n) => (inputs.strips || []).filter((s) => s.y > 0).map((s) => ({ y: s.y, F: n * s.up, tq: n * (s.up * (s.x - xs(s.y)) + s.Cm * s.q * s.area * s.chord) }));
  const wingLCs = [];
  const combine = (label, lc, parts, extra = {}) => wingLCs.push({ label, lc, loads: parts.flat(), ...extra });
  const piecesLC = (name) => rightPieces.map((pr) => pieceToWing(pr, name)[0]?.loads || []);
  combine('hover, max static thrust', 'LC1', [wingSelf(n1), ...piecesLC('LC1')]);
  combine('hover, moment-balanced max', 'LC1b', [wingSelf(n1b), ...piecesLC('LC1b')]);
  combine(`manoeuvre / gust n = ${n2.toFixed(2)}`, 'LC2', [wingSelf(n2), liftLoads(n2), ...piecesLC('LC2')]);
  combine(`touchdown n_L = ${nL.toFixed(2)}`, 'LC3', [wingSelf(nL), ...piecesLC('LC3')]);
  combine('one side first (1.25 n_L)', 'LC3b', [wingSelf(nL), ...piecesLC('LC3')].map((arr) => arr.map((l) => ({ ...l, F: l.F * LOADS.oneLegFactor, tq: l.tq * LOADS.oneLegFactor }))));
  for (let k = 0; k < model.rotors.length; k++) {
    const Ti = Tmax.map((t, i) => (i === k ? 0 : t)), nk = Ti.reduce((s, t) => s + t, 0) / W;
    combine(`hover motor-out (${model.rotors[k].name})`, 'LC4', [wingSelf(nk), ...rightPieces.map((pr) => (pieceToWing(pr, 'LC4')[k]?.loads || []))]);
  }
  combine('cruise tilt-rotor out (1 g)', 'LC4c', [wingSelf(1), liftLoads(1), ...piecesLC('LC4c')]);
  // hand loads at each motor mount on this side, reacted at the centreline (aircraft held at the fuselage)
  for (const pr of rightPieces) for (const r of pr._pc.rotors) {
    const x = pr._pc.rootX + pr._pc.dir * r.a;
    combine(`hand load at ${r.name} mount`, 'LC5b', [[{ y: pr.y, F: LOADS.handV, tq: LOADS.handV * (x - xs(pr.y)) }]]);
  }
  // transport 3 g of each outer panel (with what stays on it: pod beams), cantilevered from its root joint
  for (const yc of wg.cuts) {
    const onPanel = pieceRes.filter((q) => q.role === 'podBeam' && q.y > yc);
    combine(`transport 3 g, panel outboard of y = ${yc.toFixed(2)}`, 'LC5a', [wingSelf(LOADS.transportG).filter((l) => l.y > yc), ...onPanel.map((pr) => pieceToWing(pr, 'LC5a')[0].loads)], { minY: yc });
  }
  // resultants on the grid
  const isCut = (y) => wg.cuts.some((c) => Math.abs(c - y) < 1e-6);
  const resultantsAt = (c, y) => {
    let M = 0, V = 0, T = 0;
    if (c.minY != null && y < c.minY - 1e-9) return { M: 0, V: 0, T: 0 };
    for (const l of c.loads) {
      if (l.y < y - 1e-9) continue;
      if (isCut(y) && l.y > y && l.y <= y + ASSUMPTIONS.joinClear && rightPieces.some((q) => Math.abs(q.y - l.y) < 1e-6)) continue;   // attached at the joint: inboard panel
      M += l.F * (l.y - y); V += l.F; T += l.tq;
    }
    return { M, V, T };
  };
  const envelope = yGrid.map((y) => {
    let best = { M: 0, V: 0, T: 0, lcM: null, lcT: null, lcV: null };
    for (const c of wingLCs) {
      const r = resultantsAt(c, y);
      if (Math.abs(r.M) > Math.abs(best.M)) { best.M = r.M; best.lcM = c.lc; best.labelM = c.label; }
      if (Math.abs(r.V) > Math.abs(best.V)) { best.V = r.V; best.lcV = c.lc; }
      if (Math.abs(r.T) > Math.abs(best.T)) { best.T = r.T; best.lcT = c.lc; best.labelT = c.label; }
    }
    return { y, ...best };
  });
  const W_ = mat.wing;
  const sect = (y, skin, web) => dBoxSection(wg.chord(y), wg.tc, skin, web);
  const sizeWing = (env) => env.map((e) => {
    const c = wg.chord(e.y), d0 = sect(e.y, ASSUMPTIONS.skinRef, ASSUMPTIONS.webMin);
    const hEff = ASSUMPTIONS.depthEff * d0.h;
    const tCap = Math.max((FOS * Math.abs(e.M)) / (hEff * W_.sigmaCap * ASSUMPTIONS.capWidth), ASSUMPTIONS.capMin);
    const tSkin = Math.max((FOS * Math.abs(e.T)) / (2 * d0.A * W_.tauGlass), ASSUMPTIONS.skinRef);
    const tWeb = Math.max((FOS * (Math.abs(e.V) / d0.h + Math.abs(e.T) / (2 * d0.A))) / W_.tauGlass, ASSUMPTIONS.webMin);
    return { y: e.y, c, h: d0.h, hEff, tCap, tSkin, tWeb };
  });
  function nearest(arr, y) { return arr.reduce((a, b) => (Math.abs(b.y - y) < Math.abs(a.y - y) ? b : a)); }
  const sparMass = (sp) => {
    let m = 0;
    for (let i = 1; i < sp.length; i++) {
      const a = sp[i - 1], b = sp[i], dy = b.y - a.y;
      const per = (s) => { const d = sect(s.y, s.tSkin, s.tWeb); return 2 * W_.rhoCap * ASSUMPTIONS.capWidth * s.tCap + W_.rhoGlass * s.tWeb * d.h + W_.rhoGlass * s.tSkin * d.arc; };
      m += 0.5 * dy * (per(a) + per(b));
    }
    return 2 * m;    // both halves
  };
  // joints at the panel cuts: CFRP joiner tube (wall stepped), 2 torsion pins
  const jointEval = (yc, wall, m = mat) => {
    const e = envelope.find((q) => Math.abs(q.y - yc) < 1e-6);
    const d0 = sect(yc, ASSUMPTIONS.skinRef, ASSUMPTIONS.webMin);
    const Dj = ASSUMPTIONS.joinerDFrac * d0.h;
    const sec = tubeSection(Dj, wall);
    const sig = (FOS * FF * Math.abs(e.M)) / sec.Z;
    const dPins = ASSUMPTIONS.pinSpacingFrac * wg.chord(yc);
    const Fpin = FOS * FF * (Math.abs(e.T) / dPins + Math.abs(e.V) / 2);
    const Ap = Math.PI * sq(ASSUMPTIONS.pinD) / 4;
    const tauPin = Fpin / (2 * Ap), brg = (FACTORS.bearing * Fpin) / (ASSUMPTIONS.pinD * ASSUMPTIONS.lugT);
    const R = Math.max(sig / m.tube.sigma, tauPin / m.al.tauU, brg / m.al.bearing);
    return { y: yc, M: e.M, V: e.V, T: e.T, lcM: e.lcM, lcT: e.lcT, Dj, wall, sigmaMPa: sig / 1e6, mos: 1 / R - 1, massKg: 2 * m.tube.rho * sec.A * ASSUMPTIONS.joinerLength };
  };
  const refWing = opts.ref?.wing || null;
  let spar, joints;
  if (opts.fixed?.wing) { spar = opts.fixed.wing.spar; joints = opts.fixed.wing.joints.map((j) => jointEval(j.y, j.wall)); }
  else {
    spar = sizeWing(envelope);
    joints = wg.cuts.map((yc) => {
      let w = ASSUMPTIONS.joinerWallMin;
      while (jointEval(yc, w).mos < 0 && w < ASSUMPTIONS.wallMax) w += ASSUMPTIONS.wallStep;
      return jointEval(yc, w);
    });
  }
  // as-built wing = the reference-sized spar / joints (the builder's areal rule represents the reference sizing)
  const asBuiltSpar = refWing ? spar.map((s) => { const r = nearest(refWing.spar, s.y); return { ...s, tCap: r.tCap, tSkin: r.tSkin, tWeb: r.tWeb }; }) : spar;
  const wingMoS = (sp) => envelope.map((e, i) => {
    const s = sp[i], d = sect(e.y, s.tSkin, s.tWeb);
    const capR = (FOS * Math.abs(e.M)) / (s.hEff * W_.sigmaCap * ASSUMPTIONS.capWidth * s.tCap);
    const skinR = bredtShear(FOS * e.T, d.A, s.tSkin) / W_.tauGlass;
    const webR = (FOS * (Math.abs(e.V) / d.h + Math.abs(e.T) / (2 * d.A))) / (s.tWeb * W_.tauGlass);
    const R = Math.max(capR, skinR, webR);
    return { y: e.y, mos: 1 / R - 1, member: R === capR ? 'spar cap' : R === skinR ? 'D-box skin' : 'shear web', lc: R === capR ? e.lcM : e.lcT, label: R === capR ? e.labelM : e.labelT };
  });
  const mosBuiltArr = wingMoS(asBuiltSpar), mosSizedArr = wingMoS(spar);
  const govWingBuilt = mosBuiltArr.reduce((a, b) => (b.mos < a.mos ? b : a));
  const govWingSized = mosSizedArr.reduce((a, b) => (b.mos < a.mos ? b : a));
  const jointsBuilt = refWing ? wg.cuts.map((yc) => { const rj = refWing.joints.reduce((a, b) => (Math.abs(b.y - yc) < Math.abs(a.y - yc) ? b : a), refWing.joints[0] || { wall: ASSUMPTIONS.joinerWallMin }); return jointEval(yc, rj ? rj.wall : ASSUMPTIONS.joinerWallMin); }) : joints;
  const mSpar = sparMass(spar) + joints.reduce((s, j) => s + j.massKg, 0);
  const arealMass = model.components.filter((c) => c.group === 'wing' && c.shape === 'panel').reduce((s, c) => s + c.mass, 0) / (p.structure?.wingFactor ?? 1);
  const dWing = refWing ? mSpar - refWing.mSpar : 0;
  const wingFactor = 1 + dWing / arealMass;
  // stiffness: EI (caps), GJ (D-box, sized)
  const gjF = perturb.dboxGJ ?? 1;
  const EIw = (y) => { const s = nearest(spar, y); return W_.Ecap * ASSUMPTIONS.capWidth * s.tCap * sq(s.hEff) / 2; };
  const GJw = (y) => { const s = nearest(spar, y); return gjF * W_.Gglass * sect(y, s.tSkin, s.tWeb).J; };
  // LC1 twist and bending deflection
  const lc1w = wingLCs.find((c) => c.lc === 'LC1');
  const twistAt = (yy, c = lc1w) => { let th = 0; for (let i = 1; i < yGrid.length && yGrid[i] <= yy + 1e-9; i++) { const ya = yGrid[i - 1], yb = yGrid[i]; th += 0.5 * (yb - ya) * (resultantsAt(c, ya).T / GJw(ya) + resultantsAt(c, yb).T / GJw(yb)); } return th; };
  const tipTwistLC1 = Math.max(...wingLCs.filter((c) => c.lc === 'LC1' || c.lc === 'LC1b').map((c) => Math.abs(twistAt(wg.bh, c)))) / DEG;
  const wingStatic = cantileverStatic(yGrid, EIw, lc1w.loads.map((l) => ({ a: l.y, P: l.F })));
  // wing modes (symmetric, cantilever from the centreline): bending Rayleigh, torsion Rayleigh
  const wMass = [...wingR.map((w) => ({ a: w.y, m: w.m })), ...rightPieces.flatMap((pr) => pr._pts.map((m) => ({ a: pr.y, m: m.m })))];
  const fWingBend = rayleighBending({ L: wg.bh, EI: EIw, masses: wMass });
  const wInert = [
    ...wingR.map((w) => ({ a: w.y, I: w.m * ((w.chord ? sq(w.chord) / 12 : 0) + sq(w.x - xs(w.y))) })),
    ...rightPieces.flatMap((pr) => pr._pts.map((m) => ({ a: pr.y, I: m.m * (sq(m.x - xs(pr.y)) + sq(m.h || 0)) }))),
  ];
  const fWingTors = rayleighTorsion({ L: wg.bh, GJ: GJw, inertias: wInert });
  const wingTorsionK = (y) => { let s = 0; for (let i = 1; i < yGrid.length && yGrid[i] <= y + 1e-9; i++) s += 0.5 * (yGrid[i] - yGrid[i - 1]) * (1 / GJw(yGrid[i - 1]) + 1 / GJw(yGrid[i])); return s > 0 ? 1 / s : Infinity; };

  // ---------------------------------------------------------------- cross-shaft (E5)
  const post = (() => { const b = ASSUMPTIONS.post.b, t = ASSUMPTIONS.post.t, bi = b - 2 * t; const I = (b ** 4 - bi ** 4) / 12; return { I, Z: I / (b / 2) }; })();
  const hingeAnalytic = rotors.filter((r) => r.tilting).map((r) => {
    const e = Math.hypot(r.hub[0] - r.pivot[0], r.hub[2] - r.pivot[2]);
    const mPod = model.components.filter((c) => c.name === `motor+prop ${r.name}`).reduce((s, c) => s + c.mass, 0);
    const Om = gyroOmega(r.i);
    const weight = mPod * n2 * G0 * e;
    const hForce = LOADS.hForceFrac * Tmax[r.i] * e;
    const gyroPlan = r.J * Om * (LOADS.tiltRate + LOADS.bodyRate);
    const gyroHinge = r.J * Om * LOADS.bodyRate;
    const aero = qC * Math.PI * r.R * r.R * LOADS.propCNalpha * LOADS.cruiseAlphaDeg * DEG * e;
    return { rotor: r.name, i: r.i, servo: r.servo, e, mPod, weight, hForce, gyroPlan, gyroHinge, aero, sumPlan: weight + hForce + gyroPlan + aero, sumResolved: weight + hForce + gyroHinge + aero };
  });
  let shaftRes = null;
  if (shaft) {
    const pods = hingeAnalytic.filter((h) => h.servo === shaft.servo);
    // differential hinge moment: counter-rotating pods → the body-rate gyro moments are opposite (servo sees their
    // sum ≈ 0, each half-shaft carries its own); the weight / H terms are common-mode. Differential = 2·gyro + 0.
    const Mdiff = pods.length === 2 ? Math.abs(pods[0].gyroHinge + pods[1].gyroHinge * (rotors[pods[0].i].spin === rotors[pods[1].i].spin ? -1 : 1)) : 0;
    const Mhalf = Math.max(...pods.map((h) => h.sumResolved), 0);
    const Ls = shaft.span;
    const mTot = shaft.masses.reduce((s, x) => s + x.m, 0);
    const centre = shaft.masses.filter((x) => /servo|coupling/.test(x.name)).reduce((s, x) => s + x.m, 0);
    const distrib = mTot - centre;
    const evalShaft = (D, wall, m = mat) => {
      const sec = tubeSection(D, wall), M = m.rollWrapped;
      const Mb = (n) => n * G0 * (centre * Ls / 4 + distrib * Ls / 8);
      const qW = rotors.filter((r) => r.tilting && r.servo === shaft.servo).map((r) => Tmax[r.i] / (Math.PI * r.R * r.R));
      const Rw = Math.min(...rotors.filter((r) => r.servo === shaft.servo).map((r) => r.R));
      const download = qW.length ? 1.2 * (shaft.chord || D) * Rw * Math.max(...qW) : 0;
      // the shaft is simply supported at the hinges (Mb above: PL/4, wL²/8); the slipstream washes a length R inboard of
      // each support, so the two symmetric downloads act at a = R/2 from the supports and add F·a at mid-span
      // (e11-1 used F·(L/2 − 0.1), the cantilever-from-centre arm: conservative by ≈ ×3, never governing)
      const aW = Math.min(Rw / 2, Ls / 2);
      const cases = [
        { lc: 'LC1', M: Mb(n1) + download * aW, T: Mhalf },
        { lc: 'LC2', M: Mb(n2), T: Mhalf },
        { lc: 'LC3', M: Mb(nL), T: 0 },
        { lc: 'LC5a', M: Mb(LOADS.transportG), T: 0 },
      ].map((c) => { const sig = (FOS * Math.abs(c.M)) / sec.Z, tau = (FOS * Math.abs(c.T) * sec.ro) / sec.J; const R = Math.hypot(sig / M.sigma, tau / M.tau); return { ...c, mos: 1 / R - 1 }; });
      const gov = cases.reduce((a, b) => (b.mos < a.mos ? b : a));
      const GJ = M.G * sec.J;
      const windup = (Mdiff * (Ls / 2)) / GJ / DEG;
      return { D, wall, sec, cases, gov, GJ, windupDeg: windup, massKg: M.rho * sec.A * (Ls + 0.04), downloadN: download, downloadArm: aW };
    };
    const base = evalShaft(shaft.D, shaft.wall);
    let pick = base;
    if (opts.fixed?.shaft) pick = evalShaft(opts.fixed.shaft.sizedD, opts.fixed.shaft.sizedWall);
    else if (base.gov.mos < 0 || base.windupDeg > ASSUMPTIONS.windupMaxDeg) {
      pick = null;
      for (const D of ASSUMPTIONS.shaftODs.filter((d) => d >= shaft.D - 1e-9)) {
        for (let w = shaft.wall; w <= D / 2 + 1e-9; w += ASSUMPTIONS.wallStep) { const r = evalShaft(D, w); if (r.gov.mos >= 0 && r.windupDeg <= ASSUMPTIONS.windupMaxDeg) { pick = r; break; } }
        if (pick) break;
      }
      pick = pick || evalShaft(ASSUMPTIONS.shaftODs.at(-1), ASSUMPTIONS.shaftODs.at(-1) / 2);
    }
    shaftRes = {
      span: Ls, D: shaft.D, wall: shaft.wall, material: 'rollWrapped', MdiffNm: Mdiff, MhalfNm: Mhalf,
      built: { mos: base.gov.mos, gov: base.gov.lc, windupDeg: base.windupDeg, GJ: base.GJ, massKg: base.massKg, downloadN: base.downloadN, downloadArm: base.downloadArm, cases: base.cases.map(({ lc, M, T, mos }) => ({ lc, M, T, mos })) },
      sizedD: pick.D, sizedWall: pick.wall, sized: { mos: pick.gov.mos, gov: pick.gov.lc, windupDeg: pick.windupDeg, GJ: pick.GJ, massKg: pick.massKg },
      windupOk: base.windupDeg <= ASSUMPTIONS.windupMaxDeg, dMassKg: pick.massKg - base.massKg,
      fairingNote: pick.D > (p.rotors?.tilt?.crossShaft?.fairingThickness ?? 0) - 0.003 ? `fairing thickness ${(1000 * (p.rotors?.tilt?.crossShaft?.fairingThickness ?? 0)).toFixed(0)} mm does not enclose a Ø${(1000 * pick.D).toFixed(0)} mm shaft` : null,
    };
  }

  // ---------------------------------------------------------------- tilt hinges: posts, pins, servo check (LC6)
  const hinge = hingeAnalytic.map((h) => {
    const r = rotors[h.i];
    const pr = r.piece ? pieceById(r.piece) : null;
    const hPost = Math.max(0.01, r.hPivot ?? 0.03);
    const Mpost = Math.max(LOADS.handLat * Math.max(r.hHub ?? hPost, hPost), Tmax[h.i] * hPost);
    const postSig = (FOS * FF * Mpost) / post.Z;
    const Fpin = FOS * FF * Math.max(Tmax[h.i], LOADS.handV);
    const Ap = Math.PI * sq(ASSUMPTIONS.hingePinD) / 4;
    const pinTau = Fpin / (2 * Ap), pinSig = (Fpin * ASSUMPTIONS.hingePinArm) / ((Math.PI * ASSUMPTIONS.hingePinD ** 3) / 32);
    const brg = (FACTORS.bearing * Fpin / 2) / (ASSUMPTIONS.hingePinD * ASSUMPTIONS.lugT);
    const Rpin = Math.max(pinTau / mat.al.tauU, pinSig / mat.al.sigmaY, brg / mat.al.bearing);
    const servo = model.servos[r.servo];
    const act = servo?.actuator || {};
    const stall = (act.stallTorque ?? 3.43) * (act.efficiency ?? 0.9) * (act.linkageRatio ?? 1);
    // the bare rated (catalogue stall) torque through the linkage ratio, without the linkage efficiency (D-E11-16:
    // PLAN §5.1 "servo rated torque"; D4 item 10 shows both)
    const rated = (act.stallTorque ?? 3.43) * (act.linkageRatio ?? 1);
    const shared = (servo?.rotors?.length || 1) > 1;
    // opts.hingeSim: the deciding sim basis (PLAN §5.1 LC6 "over all flown runs", D4 item 11); opts.hingeSimInfo: an
    // information basis beside it (the flown runs without the sensitivity group S, post-hoc, D4 item 11)
    const sim = (opts.hingeSim || []).filter((s) => s.name === servo?.name);
    const simPeak = sim.length ? quantile(sim.map((s) => Math.abs(s.peakHingeNm)), 0.999) : null;
    const simInfo = (opts.hingeSimInfo || []).filter((s) => s.name === servo?.name);
    const simPeakInfo = simInfo.length ? quantile(simInfo.map((s) => Math.abs(s.peakHingeNm)), 0.999) : null;
    const mosAt = (T, M) => (M != null && M > 0 ? T / (FOS * M) - 1 : null);
    const analyticServo = shared ? hingeAnalytic.filter((q) => q.servo === h.servo).reduce((s, q) => s + (q.weight + q.hForce + q.aero), 0) + Math.abs(hingeAnalytic.filter((q) => q.servo === h.servo).reduce((s, q) => s + q.gyroHinge * (rotors[q.i].spin || 1), 0)) : h.sumResolved;
    return {
      ...h, servoName: servo?.name, shared, stallNm: stall, postHeight: hPost, postMoS: mat.al.sigmaY / postSig - 1, pinMoS: 1 / Rpin - 1,
      analyticServoNm: analyticServo, analyticServoPlanNm: shared ? hingeAnalytic.filter((q) => q.servo === h.servo).reduce((s, q) => s + q.sumPlan, 0) : h.sumPlan,
      ratedNm: rated,
      simPeakNm: simPeak, simRuns: sim.length, simMoS: simPeak != null ? stall / (FOS * simPeak) - 1 : null, simMoSRated: mosAt(rated, simPeak),
      simPeakInfoNm: simPeakInfo, simRunsInfo: simInfo.length, simMoSInfo: mosAt(stall, simPeakInfo), simMoSInfoRated: mosAt(rated, simPeakInfo),
      analyticMoS: stall / (FOS * analyticServo) - 1, analyticPlanMoS: stall / (FOS * (shared ? hingeAnalytic.filter((q) => q.servo === h.servo).reduce((s, q) => s + q.sumPlan, 0) : h.sumPlan)) - 1,
      kPost: mat.al.E * post.I / hPost, piece: pr ? pr.id : null,
    };
  });

  // ---------------------------------------------------------------- whirl flutter screen (tilting rotors)
  const kServo = ASSUMPTIONS.servoK * (perturb.servoK ?? 1);
  // PLAN §5.3 flags V_wf < 1.5 V_D OR V_wf < 0.75 V_wf,ref. The reference value is the (same-perturbation) reference
  // design's minimum; opts.refVwf overrides it (the perturbation loop passes the perturbed reference), null disables it.
  const refVwf = 'refVwf' in opts ? opts.refVwf : opts.ref?.summary?.VwfMin ?? null;
  const whirl = rotors.filter((r) => r.tilting).map((r) => {
    const pr = r.piece ? pieceById(r.piece) : null;
    const h = hinge.find((q) => q.i === r.i);
    const kArm = pr ? pr.EI / Math.max(1e-3, r.a) : null;
    const wingMounted = pr && pr.role === 'podBeam';
    const kWing = wingMounted ? wingTorsionK(Math.abs(pr.y)) : null;
    const kWingAll = pr && pr.role !== 'tailBoom' ? wingTorsionK(Math.abs(pr.y)) : null;
    const sh = shaftOf(r);
    const kShaft = sh && shaftRes ? (mat.rollWrapped.G * tubeSection(shaftRes.sizedD, shaftRes.sizedWall).J) / (shaftRes.span / 2) : null;
    const K = seriesK(kArm, h?.kPost, kWing, kShaft);
    const w0 = whirlScreen(K, r.R), wS = whirlScreen(seriesK(K, kServo), r.R), wA = whirlScreen(seriesK(kArm, h?.kPost, kWingAll, kShaft), r.R);
    const flagAbs = w0.V < 1.5 * VD, flagRel = refVwf > 0 ? w0.V < 0.75 * refVwf : false;
    return { rotor: r.name, K, kArm, kPost: h?.kPost ?? null, kWing, kShaft, Vwf: w0.V, VwfServo: wS.V, VwfWingAll: wA.V, VD, refVwf, flagAbs, flagRel, flag: flagAbs || flagRel };
  });

  // ---------------------------------------------------------------- modes vs 1P / 2P and the control bandwidth
  const band = (i) => ({ p1: [(inputs.rpmHover[i] || 0) / 60, (inputs.rpmMax[i] || 0) / 60] });
  const near = (f, i) => {
    const b = band(i).p1, B = ASSUMPTIONS.resonanceBand;
    const hits = [];
    for (const [k, mult] of [['1P', 1], ['2P', 2]]) { const lo = b[0] * mult * (1 - B), hi = b[1] * mult * (1 + B); if (f >= lo && f <= hi) hits.push(`${k} ${model.rotors[i].name}`); }
    return hits;
  };
  // beside the pre-registered hover-to-max band: transition and cruise trim rpm (inputs.rpmBands; information only, not
  // a §5.3 flag, not counted in resonanceFlags). Rotors stopped in cruise spin down through every lower frequency.
  const nearExt = (f, i) => {
    const rb = inputs.rpmBands?.rotors?.[i], B = ASSUMPTIONS.resonanceBand, hits = [];
    if (!rb) return hits;
    for (const [phase, rg] of [['transition', rb.transition], ['cruise', rb.cruise]]) {
      if (!rg) continue;
      for (const [k, mult] of [['1P', 1], ['2P', 2]]) { const lo = (rg[0] / 60) * mult * (1 - B), hi = (rg[1] / 60) * mult * (1 + B); if (f >= lo && f <= hi) hits.push(`${k} ${model.rotors[i].name} ${phase}`); }
    }
    return hits;
  };
  const modes = [];
  const addMode = (member, kind, f, rotorIdx) => {
    if (!Number.isFinite(f)) return;
    const res = rotorIdx.flatMap((i) => near(f, i));
    const ext = rotorIdx.flatMap((i) => nearExt(f, i)).filter((h) => !res.some((q) => h.startsWith(q)));
    const spinDown = rotorIdx.filter((i) => inputs.rpmBands?.rotors?.[i]?.stoppedInCruise && f <= (2 * (inputs.rpmBands.rotors[i].hover || 0) / 60) * (1 + ASSUMPTIONS.resonanceBand)).map((i) => model.rotors[i].name);
    modes.push({ member, kind, f, resonance: res.length ? [...new Set(res)] : null, extended: ext.length ? [...new Set(ext)] : null, spinDownCrossing: spinDown.length ? spinDown : null, coupling: f < ASSUMPTIONS.couplingCrit * fCtrl ? 'critical' : f < ASSUMPTIONS.couplingWarn * fCtrl ? 'warning' : null });
  };
  const allIdx = model.rotors.map((_, i) => i);
  // rotor-carrying members (PLAN §5.3) on the right side (symmetric), against their own rotors' bands; the wing against all
  for (const pr of pieceRes) {
    if (pr.side < 0 || !pr._pc.rotors.length) continue;
    const idx = pr._pc.rotors.map((r) => r.i);
    addMode(pr.id, 'bending', pr.fBend, idx);
    addMode(pr.id, 'torsion', pr.fTors, idx);
  }
  addMode('wing', 'bending', fWingBend, allIdx);
  addMode('wing', 'torsion', fWingTors, allIdx);

  // ---------------------------------------------------------------- deflection checks (LC1)
  const clr = model.derived?.propClearance?.minStructure ?? null;
  const deflChecks = [];
  for (const pr of pieceRes) for (const d of pr.deflection) {
    const r = rotors.find((q) => q.name === d.rotor);
    // wing twist at the station adds to the disc misalignment (wing-mounted pods; boom stations: LC1 twist is tiny)
    const twist = pr.role !== 'tailBoom' ? Math.abs(twistAt(Math.abs(pr.y))) / DEG : 0;
    deflChecks.push({ member: pr.id, rotor: d.rotor, deflMm: d.deflMm, ratioL: d.deflMm / 1000 / Math.max(1e-3, d.a) / ASSUMPTIONS.deflLimitFracL, ratioClear: clr ? d.deflMm / 1000 / (ASSUMPTIONS.deflLimitFracClear * clr) : null, misalignDeg: d.slopeDeg + twist });
  }

  // ---------------------------------------------------------------- harness routing (F9, rubric criterion 5)
  const harness = harnessRouting(model, ex, wg);

  // ---------------------------------------------------------------- tube mass deltas (F11)
  const tubeExcess = pieceRes.reduce((s, q) => s + (q.massKgSized - q.massKgBuilt), 0) + (shaftRes ? shaftRes.dMassKg : 0);
  const tubeExcessM1 = pieceRes.reduce((s, q) => s + (q.massKgSized - q.massKgBuilt) * q.centroidX, 0) + (shaftRes ? shaftRes.dMassKg * shaft.x : 0);
  const dTube = tubeExcess - (opts.ref?.tubes?.excessKg ?? tubeExcess);
  const dTubeM1 = tubeExcessM1 - (opts.ref?.tubes?.excessM1 ?? tubeExcessM1);

  // ---------------------------------------------------------------- summary
  const memberMoS = [
    ...pieceRes.map((q) => ({ member: q.id, mosBuilt: q.mosBuilt, lcBuilt: q.govBuilt, label: q.govBuiltLabel, mosSized: q.mosSized })),
    { member: `wing ${govWingBuilt.member} y=${govWingBuilt.y.toFixed(2)}`, mosBuilt: govWingBuilt.mos, lcBuilt: govWingBuilt.lc, label: govWingBuilt.label, mosSized: govWingSized.mos },
    ...jointsBuilt.map((j, k) => ({ member: `panel joint y=${j.y.toFixed(2)}`, mosBuilt: j.mos, lcBuilt: j.lcM, label: j.lcM, mosSized: joints[k]?.mos })),
    ...(shaftRes ? [{ member: 'cross-shaft', mosBuilt: shaftRes.built.mos, lcBuilt: shaftRes.built.gov, mosSized: shaftRes.sized.mos }] : []),
    ...hinge.map((h) => ({ member: `tilt post / pin ${h.rotor}`, mosBuilt: Math.min(h.postMoS, h.pinMoS), lcBuilt: 'LC5b/LC1', mosSized: Math.min(h.postMoS, h.pinMoS) })),
  ];
  const govB = memberMoS.reduce((a, b) => (b.mosBuilt < a.mosBuilt ? b : a));
  const govS = memberMoS.reduce((a, b) => ((b.mosSized ?? 9) < (a.mosSized ?? 9) ? b : a));
  const sumML = sumMLload(model, ex, wg);
  const summary = {
    label: STRUCTURES_LABEL,
    minMoSBuilt: govB.mosBuilt, governing: govB.member, governingLC: govB.lcBuilt, governingLabel: govB.label,
    minMoSSized: govS.mosSized, governingSized: govS.member,
    fails: memberMoS.filter((q) => q.mosBuilt < 0).length,
    // of those, the ones within 2 % of zero (the as-built wing is the reference-sized spar, which has zero margin by construction)
    failsMarginal: memberMoS.filter((q) => q.mosBuilt < 0 && q.mosBuilt >= -0.02).length,
    resonanceFlags: modes.filter((q) => q.resonance).length, couplingFlags: modes.filter((q) => q.coupling).length,
    extendedBandHits: modes.filter((q) => q.extended).length,
    whirlFlags: whirl.filter((q) => q.flag).length, whirlFlagsAbs: whirl.filter((q) => q.flagAbs).length, whirlFlagsRel: whirl.filter((q) => q.flagRel).length,
    windupFail: shaftRes ? !shaftRes.windupOk : false,
    maxDeflRatio: Math.max(0, ...deflChecks.map((d) => Math.max(d.ratioL, d.ratioClear ?? 0))),
    deflectionFlags: deflChecks.filter((d) => d.ratioL > 1 || (d.ratioClear ?? 0) > 1 || d.misalignDeg > ASSUMPTIONS.misalignLimitDeg).length + (tipTwistLC1 > ASSUMPTIONS.twistLimitDeg ? 1 : 0),
    twistFlag: tipTwistLC1 > ASSUMPTIONS.twistLimitDeg,
    maxMisalignDeg: Math.max(0, ...deflChecks.map((d) => d.misalignDeg)),
    tipTwistLC1Deg: tipTwistLC1,
    wingFactor, dWingKg: dWing, dTubeKg: dTube, dTubeX: Math.abs(dTube) > 1e-6 ? dTubeM1 / dTube : null,
    hingeMaxAnalyticNm: Math.max(0, ...hinge.map((h) => h.analyticServoNm)), hingeMinMoS: hinge.length ? Math.min(...hinge.map((h) => h.simMoS ?? h.analyticMoS)) : null,
    // e11-3: the SKY3-003 servo check on both torques (hinge-referred = rated × η; rated) and, when given, on the
    // information basis (opts.hingeSimInfo); servo counts below FoS 1.5 (a shared servo counts once)
    hingeMinMoSRated: hinge.some((h) => h.simMoSRated != null) ? Math.min(...hinge.filter((h) => h.simMoSRated != null).map((h) => h.simMoSRated)) : null,
    hingeMinMoSInfo: hinge.some((h) => h.simMoSInfo != null) ? Math.min(...hinge.filter((h) => h.simMoSInfo != null).map((h) => h.simMoSInfo)) : null,
    hingeMinMoSInfoRated: hinge.some((h) => h.simMoSInfoRated != null) ? Math.min(...hinge.filter((h) => h.simMoSInfoRated != null).map((h) => h.simMoSInfoRated)) : null,
    servoFails: (() => {
      const seen = new Set(), u = hinge.filter((h) => (seen.has(h.servoName) ? false : seen.add(h.servoName)));
      const n = (k) => u.filter((h) => h[k] != null && h[k] < 0).length;
      return { servos: u.length, deciding: { hingeReferred: n('simMoS'), rated: n('simMoSRated') }, info: { hingeReferred: n('simMoSInfo'), rated: n('simMoSInfoRated') } };
    })(),
    sumML,
    frontF1: (() => { const fr = pieceRes.filter((q) => q.side > 0 && q.rotors.some((n) => rotors.find((r) => r.name === n)?.tilting)); return fr.length ? Math.min(...fr.map((q) => q.fBend)) : null; })(),
    frontF1Built: (() => { const fr = pieceRes.filter((q) => q.side > 0 && q.rotors.some((n) => rotors.find((r) => r.name === n)?.tilting)); return fr.length ? Math.min(...fr.map((q) => q.fBendBuilt)) : null; })(),
    tiltArmMoSBuilt: (() => { const fr = pieceRes.filter((q) => q.rotors.some((n) => rotors.find((r) => r.name === n)?.tilting)); return fr.length ? Math.min(...fr.map((q) => q.mosBuilt)) : null; })(),
    VwfMin: whirl.length ? Math.min(...whirl.map((w) => w.Vwf)) : null,
  };
  return {
    id: p.placement ?? model.id, label: STRUCTURES_LABEL, version: STRUCTURES_VERSION,
    conditions: { W, n1, n1b, n2, nGustC: gC.n, nGustD: gD.n, VD, vMaxLevel: inputs.vMaxLevel, nL, fCtrl, ctrlBW, finForce, WS, aWing },
    pieces: pieceRes.map(({ _pc, _pts, ...q }) => q),
    wing: {
      stations: envelope.map((e, i) => ({ y: e.y, M: e.M, T: e.T, V: e.V, lcM: e.lcM, lcT: e.lcT, mosBuilt: mosBuiltArr[i].mos, mosSized: mosSizedArr[i].mos })),
      spar, joints, jointsBuilt, mSpar, arealMass, dWingKg: dWing, wingFactor, govBuilt: govWingBuilt, govSized: govWingSized,
      tipTwistLC1Deg: tipTwistLC1, tipDeflLC1Mm: 1000 * Math.abs(wingStatic.v.at(-1)), fBend: fWingBend, fTors: fWingTors,
      rootM: { lc: envelope[0].lcM, M: envelope[0].M, T: envelope[0].T },
      rootByLC: Object.fromEntries([...new Set(wingLCs.map((c) => c.lc))].map((lc) => [lc, Math.max(...wingLCs.filter((c) => c.lc === lc).map((c) => Math.abs(resultantsAt(c, 0).M)))])),
    },
    shaft: shaftRes, hinge, whirl, modes, deflection: deflChecks, harness,
    tubes: { excessKg: tubeExcess, excessM1: tubeExcessM1, dKg: dTube, dX: summary.dTubeX },
    summary,
  };
}

function quantile(a, q) {
  if (!a.length) return null;
  const s = a.slice().sort((x, y) => x - y);
  const pos = (s.length - 1) * q, lo = Math.floor(pos), hi = Math.ceil(pos);
  return s[lo] + (s[hi] - s[lo]) * (pos - lo);
}
export { quantile };

/**
 * Landing-load exposure Σ m·L (rubric 9d, §5.5): every cantilevered mass (rotor assemblies, tilt units, ESCs, tail,
 * cross-shaft items, pod beams) × its load-path distance to the nearest gear attachment (Manhattan: along its member to
 * the clamp, along the spar, along the gear's member).
 */
function sumMLload(model, ex, wg) {
  const legs = ex.gear;
  if (!legs.length) return 0;
  const path = (x, y, onMember) => Math.min(...legs.map((g) => (onMember && Math.abs(y - g.y) < 0.06 ? Math.abs(x - g.x) : Math.abs(x - wg.xSpar(y)) + Math.abs(y - g.y) + Math.abs(g.x - wg.xSpar(g.y)))));
  let s = 0;
  for (const pc of ex.pieces) for (const m of pc.masses) if (m.kind !== 'gear') s += m.m * path(m.x, m.y, true);
  for (const pc of ex.pieces) if (pc.role === 'podBeam') s += MATERIALS.tube.rho * tubeSection(pc.D, pc.wallBuilt).A * pc.L * path(pc.rootX + pc.dir * pc.L / 2, pc.y, false);
  for (const w of ex.wingItems) if (/^esc/.test(w.name)) s += w.m * path(w.x, w.y, false);
  return s;
}

/**
 * Harness routing (PLAN §5.6 criterion 5, fixed rule): Manhattan path from the PDB (battery station, centreline)
 * along the fuselage to the spar, along the spar to the mount station, then along the member to the target
 * (+ the vertical leg up the post). Servo / signal runs start at the FC (avionics station). One power run per rotor
 * (DC pair + ESC signal; the ESC sits on the route), one servo run per servo (shared tilt: one).
 */
export function harnessRouting(model, ex, wg) {
  const p = model.params, cg = model.cgDatum;
  const xPdb = (p.battery?.x ?? 0), xFc = p.avionics?.x ?? 0.36;
  const members = model.geometry.parts.filter((q) => q.type === 'boom' && !q.id.startsWith('pylon')).map((b) => {
    const s = [b.start[0] + cg[0], b.start[1] + cg[1], b.start[2] + cg[2]], e = [b.end[0] + cg[0], b.end[1] + cg[1], b.end[2] + cg[2]];
    return { id: b.id, role: b.role || (b.id === 'tailboom' ? 'tailBoom' : 'boom'), y: 0.5 * (s[1] + e[1]), z: 0.5 * (s[2] + e[2]), x0: Math.min(s[0], e[0]), x1: Math.max(s[0], e[0]) };
  }).filter((m) => m.role !== 'crossShaft');
  const memberFor = (x, y, isTail) => {
    const cand = members.filter((m) => x >= m.x0 - 0.06 && x <= m.x1 + 0.06);
    const direct = cand.filter((m) => Math.abs(m.y - y) <= 0.06);
    if (direct.length) return direct[0];
    if (isTail && cand.length) return cand.reduce((a, b) => (Math.abs(b.y - y) < Math.abs(a.y - y) ? b : a));
    return null;
  };
  const route = (x0, tgt, isTail) => {
    const m = memberFor(tgt[0], tgt[1], isTail);
    const xs0 = wg.xSpar(0);
    const yM = m ? m.y : tgt[1];
    const xsM = wg.xSpar(yM);
    const legs = [
      { len: Math.abs(x0 - xs0), x: 0.5 * (x0 + xs0) },
      { len: Math.abs(yM), x: 0.5 * (xs0 + xsM) },
      { len: Math.abs(tgt[0] - xsM), x: 0.5 * (tgt[0] + xsM) },
      { len: Math.abs(tgt[1] - yM), x: tgt[0] },
      { len: m ? Math.abs(tgt[2] - m.z) : 0, x: tgt[0] },
    ];
    const len = legs.reduce((s, l) => s + l.len, 0);
    return { len, m1: legs.reduce((s, l) => s + l.len * l.x, 0), member: m ? m.id : 'wing' };
  };
  const power = model.rotors.map((r) => { const hub = [r.hub[0] + cg[0], r.hub[1] + cg[1], r.hub[2] + cg[2]]; return { to: r.name, ...route(xPdb, hub, false) }; });
  const servo = model.servos.map((s) => {
    const c = model.components.find((q) => q.name === `servo ${s.name}` || q.name === `tilt unit ${s.name}` || q.name === `tilt servo ${s.name}`);
    if (!c) return null;
    const q = [c.pos[0] + cg[0], c.pos[1] + cg[1], c.pos[2] + cg[2]];
    return { to: s.name, ...route(xFc, q, /elevator|rudder/.test(s.name)) };
  }).filter(Boolean);
  const Lp = power.reduce((s, r) => s + r.len, 0), Ls = servo.reduce((s, r) => s + r.len, 0);
  const kg = ASSUMPTIONS.harnessKgPerM * Lp + ASSUMPTIONS.servoLeadKgPerM * Ls;
  const m1 = ASSUMPTIONS.harnessKgPerM * power.reduce((s, r) => s + r.m1, 0) + ASSUMPTIONS.servoLeadKgPerM * servo.reduce((s, r) => s + r.m1, 0);
  return { powerM: Lp, servoM: Ls, totalM: Lp + Ls, kg, m1, runs: { power, servo } };
}

/** Harness hook for the registry (F9): Δ mass vs the reference and the first-moment-preserving station. */
export function harnessHook(h, href, mtow) {
  const dKg = h.kg - href.kg, dM1 = h.m1 - href.m1;
  const negligible = Math.abs(dKg) < 0.001;
  let x = negligible ? 0 : dM1 / dKg;
  if (!Number.isFinite(x)) x = 0;
  x = Math.min(Math.max(x, -1.1), 0.9);
  return { harnessKg: negligible ? 0 : dKg, harnessX: negligible ? 0 : x, dPowerM: h.powerM - href.powerM, dServoM: h.servoM - href.servoM, belowF9Threshold: Math.abs(dKg) < 0.001 * mtow };
}

// ------------------------------------------------------------------------------------------------ 5. BOM / rubric
/**
 * Part graph / BOM by fixed rules (identical for every design) from the builder geometry and the structures result.
 * Entries: { key, name, qty, mirrored, cat, cost (each) }. Plus counts used by the rubric proxies.
 */
export function buildBOM(model, res) {
  const p = model.params, cg = model.cgDatum, D = (q) => [q[0] + cg[0], q[1] + cg[1], q[2] + cg[2]];
  const wg = wingGeom(p);
  const items = [];
  const add = (key, name, qty, o = {}) => { const e = items.find((q) => q.key === key); if (e) e.qty += qty; else items.push({ key, name, qty, mirrored: !!o.mirrored, cat: o.cat || 'structure', cost: o.cost ?? 0 }); };
  const tp = model.derived?.transport || { parts: [] };
  // wing panels and fuselage
  const nPanels = wg.panels;
  if (nPanels === 1) add('wing', 'wing (one piece)', 1);
  else { if (nPanels % 2 === 1) add('wing-centre', 'wing centre panel', 1); add('wing-outer', 'wing outer panel L/R', nPanels - (nPanels % 2), { mirrored: true }); }
  add('fuselage', 'fuselage', 1);
  // tube pieces (by diameter × length, 5 mm), clamps
  const tubes = [];
  for (const pr of res.pieces) tubes.push({ id: pr.id, role: pr.role, D: pr.D, L: pr.L, y: pr.y });
  for (const t of tubes) {
    const key = `tube Ø${Math.round(t.D * 1000)}×${Math.round(t.L * 200) * 5} (${t.role})`;
    add(key, key, 1, { cost: (t.D >= 0.02 ? PRICES.tube25PerM : PRICES.tube12PerM) * t.L });
  }
  // the boom tube length under the wing (between LE and TE) is part of the boom stock: priced as tube
  for (const b of model.geometry.parts.filter((q) => q.type === 'boom' && !q.role && q.id.startsWith('boom'))) {
    const y = b.start[1] + cg[1];
    const chordSpan = Math.max(0, Math.min(wg.xLE(y), Math.max(b.start[0], b.end[0]) + cg[0]) - Math.max(wg.xTE(y), Math.min(b.start[0], b.end[0]) + cg[0]));
    if (chordSpan > 0) add('tube Ø25 wing saddle section', 'boom section under the wing (bonded to the panel)', 1, { cost: PRICES.tube25PerM * chordSpan });
  }
  const shaft = res.shaft;
  // clamps / fittings: every boom piece and the tail boom clamp to the airframe (machined Al)
  const nClamps = res.pieces.filter((q) => q.role === 'boom' || q.role === 'tailBoom').length;
  add('clamp Ø25', 'tube clamp Ø25 (machined)', nClamps, { cost: PRICES.machinedFitting, cat: 'fitting' });
  const podBeams = res.pieces.filter((q) => q.role === 'podBeam').length;
  if (podBeams) add('podbeam-socket', 'pod-beam-to-spar socket fitting (machined)', podBeams, { mirrored: true, cost: PRICES.machinedFitting, cat: 'fitting' });
  // saddles: boom axis more than 20 mm below the wing lower surface at its station
  let saddles = 0;
  for (const pr of res.pieces.filter((q) => q.role === 'boom' && q.y > 0)) {
    const c = wg.chord(pr.y), zLower = wg.zAt(pr.y) + 0.5 * wg.tc * c;
    const boomTop = (p.booms?.z ?? 0.02) - (p.booms?.diameter ?? 0.025) / 2;
    if (boomTop - zLower > 0.02) saddles = 2;
  }
  if (saddles) add('saddle', 'wing-to-boom saddle (machined)', saddles, { mirrored: true, cost: PRICES.machinedFitting, cat: 'fitting' });
  // rotors: motors, props, mounts / tilt units
  const rotorRecs = model.rotors.map((r, i) => ({ r, i, g: p.rotors[r.group] }));
  add('motor', `motor ${rotorRecs[0].r.motor?.name || 'MN501-S'}`, rotorRecs.length, { cat: 'propulsion' });
  const propTypes = new Map();
  for (const { r, g } of rotorRecs) { const k = `${g.prop?.name || r.D}`; propTypes.set(k, (propTypes.get(k) || 0) + 1); }
  for (const [k, n] of propTypes) add(`prop ${k}`, `prop ${k} (CW/CCW)`, n, { mirrored: true, cat: 'propulsion' });
  const tiltServos = model.servos.filter((s) => s.kind === 'tilt');
  let hingeAxes = 0, hingeBearings = 0, linkages = 0, wedges = 0;
  for (const { r, g } of rotorRecs) {
    if (r.tiltServo >= 0) { hingeAxes++; hingeBearings += 2; add('tilt-yoke', 'tilt hinge yoke + post (machined)', 1, { mirrored: true, cost: PRICES.machinedFitting, cat: 'mechanism' }); }
    else add('motor-mount', 'fixed motor mount + post (machined)', 1, { cost: PRICES.machinedFitting, cat: 'fitting' });
    if (Math.abs(g.cant || 0) > 1e-6) { wedges++; add(`wedge-${r.group}`, `cant wedge ${r.group}`, 1, { mirrored: true, cost: PRICES.cantWedge, cat: 'fitting' }); }
  }
  add('hinge-bearing', 'hinge bearing', hingeBearings, { cost: PRICES.bearing, cat: 'mechanism' });
  for (const s of tiltServos) { add('tilt-servo', 'tilt servo', 1, { cost: PRICES.tiltServo, cat: 'mechanism' }); if (!(s.rotors?.length > 1)) { linkages++; add('tilt-linkage', 'tilt servo linkage', 1, { cat: 'mechanism' }); } }
  let shaftBearings = 0;
  if (shaft) {
    const cs = p.rotors?.tilt?.crossShaft || {};
    shaftBearings = cs.bearings ?? 4;
    add('shaft-bearing', 'cross-shaft bearing', shaftBearings, { cost: PRICES.bearing, cat: 'mechanism' });
    add('cross-shaft', 'cross-shaft assembly price (tube halves, coupling, cranks, fairing)', 1, { cost: PRICES.crossShaftAssembly, cat: 'kit' });
    add('shaft-half', 'cross-shaft tube half', 2, { cat: 'mechanism' });
    add('shaft-crank', 'shaft crank', 2, { mirrored: true, cat: 'mechanism' });
    add('shaft-coupling', 'shaft field coupling', 1, { cat: 'mechanism' });
    add('shaft-fairing', 'shaft fairing half', 2, { cat: 'structure' });
    linkages += 3;
  }
  // gear, tail, surface servos
  const nLegs = model.geometry.parts.find((q) => q.type === 'gear')?.attach?.length || 0;
  add('gear-leg', 'gear leg', nLegs, { cat: 'structure' });
  add('gear-fitting', 'gear leg fitting (machined)', nLegs, { cost: PRICES.machinedFitting, cat: 'fitting' });
  const tail = p.tail || {};
  add('stab', 'horizontal stabiliser', 1);
  const fins = model.surfaces.filter((s) => s.group === 'fin').length;
  if (fins >= 2) add('fin', 'fin L/R', fins, { mirrored: true }); else if (fins === 1) add('fin-c', 'central fin', 1);
  const surfServos = model.servos.filter((s) => s.kind === 'surface');
  add('surface-servo', 'surface servo', surfServos.length, { cat: 'mechanism' });
  const rudders = model.surfaces.filter((s) => s.group === 'fin' && (s.flaps || []).length).length;
  add('surface-linkage', 'surface linkage', surfServos.length + Math.max(0, rudders - 1), { cat: 'mechanism' });
  // tail attachments (H-tail on the two boom ends, conventional tail on the tail boom)
  const tailJoints = res.pieces.some((q) => q.role === 'tailBoom') ? 1 : 2;
  add('tail-fitting', 'tail attachment fitting (machined)', tailJoints, { cost: PRICES.machinedFitting, cat: 'fitting' });
  // electrical runs crossing transport cuts → connector pairs (removable boom / tail-boom piece: 1; each wing cut: 1)
  const h = res.harness;
  const yOf = (name) => { const r = model.rotors.find((q) => q.name === name); if (r) return Math.abs(r.hub[1] + cg[1]); const c = model.components.find((q) => q.name === `servo ${name}` || q.name === `tilt unit ${name}` || q.name === `tilt servo ${name}`); return c ? Math.abs(c.pos[1] + cg[1]) : 0; };
  let connectors = 0;
  const wingCutCross = [];
  const runsAll = [...h.runs.power.map((r) => ({ ...r, kind: 'power' })), ...h.runs.servo.map((r) => ({ ...r, kind: 'servo' }))];
  for (const run of runsAll) {
    const pieceRemovable = run.member !== 'wing' && !/^podbeam/.test(run.member);   // pod beams stay on their panel
    let k = pieceRemovable ? 1 : 0;
    const y = yOf(run.to);
    for (const yc of wg.cuts) if (y > yc + ASSUMPTIONS.joinClear) { k++; wingCutCross.push({ yc, run: run.to }); }
    run.connectors = k; connectors += k;
  }
  add('connector', 'connector pair', connectors, { cost: PRICES.connectorPair, cat: 'electrical' });
  return {
    items, hingeAxes, hingeBearings, shaftBearings, linkages, wedges, saddles, podBeams, connectors, wingCutCross, tailJoints,
    tiltActuators: tiltServos.length, surfaceActuators: surfServos.length, clamps: nClamps, legs: nLegs, runs: runsAll,
  };
}

/** Rubric proxies (§5.6) of one design from its model, structures result and BOM. */
export function rubricProxies(model, res, bom) {
  const p = model.params, cg = model.cgDatum, D = (q) => [q[0] + cg[0], q[1] + cg[1], q[2] + cg[2]];
  const wg = wingGeom(p);
  const mech = bom.items.filter((q) => q.cat !== 'electrical' && q.cat !== 'kit');
  const uniqueParts = mech.reduce((s, q) => s + (q.mirrored ? 1.5 : 1), 0);
  const totalQty = mech.reduce((s, q) => s + q.qty, 0);
  const sharedQty = mech.filter((q) => q.qty >= 2).reduce((s, q) => s + q.qty, 0);
  // joints: tube clamps, bolted fittings (tilt posts, motor mounts, gear fittings, saddles ×2, shaft bearing housings,
  // tail attachments), bonded inserts (pod-beam sockets), wing panel joints
  const tailJoints = bom.tailJoints;
  const joints = bom.clamps + model.rotors.length + bom.legs + 2 * bom.saddles + (bom.shaftBearings || 0) + tailJoints + bom.podBeams + 2 * wg.cuts.length;
  const tiltMech = { actuators: bom.tiltActuators, bearings: bom.hingeBearings + (bom.shaftBearings || 0), linkages: bom.linkages };
  const wiringM = res.harness.totalM;
  // precision interfaces: hinge axes, shaft bearings, cant wedges, wing joints carrying rotor loads, pod-beam joints
  const rotorMembersY = res.pieces.filter((q) => q.rotors.length && q.role !== 'tailBoom').map((q) => Math.abs(q.y));
  const loadedJoints = 2 * wg.cuts.filter((yc) => rotorMembersY.some((y) => y > yc + ASSUMPTIONS.joinClear)).length;
  const precision = bom.hingeAxes + (bom.shaftBearings || 0) + bom.wedges + loadedJoints + bom.podBeams;
  // field assembly (fixed step list)
  const A = ASSEMBLY_TIMES;
  const tubeJoints = bom.clamps + (res.shaft ? 1 : 0) + tailJoints;
  const wingPins = 2 * 2 * wg.cuts.length;
  const actuators = bom.tiltActuators + bom.surfaceActuators;
  const assemblyS = wingPins * A.pin + bom.connectors * A.connector + tubeJoints * A.boltedClamp + actuators * A.functionalCheck + (res.shaft ? A.functionalCheck : 0) + A.plug;
  // transport
  const tp = model.derived?.transport || {};
  const transport = { ok: !!tp.ok, pieces: tp.pieces, layers: tp.layers, stackMm: Math.round(1000 * (tp.stackHeight || 0)) };
  // crash / prop-strike exposure
  const xNose = p.fuselage?.xNose ?? 0.55, bh = p.wing.span / 2;
  let beyond = 0;
  for (const r of model.rotors) {
    const hub = D(r.hub);
    if (hub[0] + r.R > xNose) beyond++;
    if (Math.abs(hub[1]) + r.R > bh + 1e-6) beyond++;
  }
  const groundMm = Math.round(1000 * (model.derived?.propClearance?.minGround ?? 0));
  const tiltG = Object.values(p.rotors).find((g) => g.tilt);
  // criterion 9(c) is the E4 *strike-free* back-tilt range (PLAN §5.6): the flown servo minimum, limited by the 10 mm strike
  // angle where a design flies past it (only the unclipped ref-asbuilt does: flown −20°, strike-free −15°)
  const sfLo = (model.derived?.propClearance?.tilt?.servos || []).map((q) => q.strikeFreeRange?.[0]).filter(Number.isFinite);
  const backTiltDeg = sfLo.length ? Math.max(0, -Math.max(...sfLo)) : tiltG ? Math.max(0, -(tiltG.tilt.min ?? 0) / DEG) : 0;
  const shaftPart = model.geometry.parts.find((q) => q.role === 'crossShaft');
  const exposedMech = shaftPart && shaftPart.start[0] + cg[0] > xNose ? 1 : 0;     // a mechanism spanning the centreline ahead of the nose
  const crash = { discsBeyond: beyond, groundMm, backTiltDeg: Math.round(backTiltDeg * 10) / 10, sumML: res.summary.sumML, exposedMech };
  // repairability: parts removed (prop, motor, rotor-carrying member (mean), tail) and spare types
  const rotorPieces = res.pieces.filter((q) => q.rotors.length);
  const tailOnBooms = !res.pieces.some((q) => q.role === 'tailBoom');
  const memberRemoved = rotorPieces.map((q) => {
    let n = 1 + 4 * q.rotors.length + q.gearLegs;                 // the member; prop, motor, mount / tilt unit, ESC; gear legs
    if (q.role === 'boom' && q.id.endsWith('(rear)') && tailOnBooms) n += 1;                       // the H-tail rides on the rear booms
    if (res.shaft && q.role === 'boom' && q.rotors.some((nm) => model.rotors.find((r) => r.name === nm)?.tiltServo === model.geometry.parts.find((z) => z.role === 'crossShaft')?.tiltServoDriven)) n += 2;   // shaft half + coupling
    if (q.role === 'podBeam') n += 2;                             // bonded into its wing panel: the panel + its aileron servo
    return n;
  });
  const memberMean = memberRemoved.length ? memberRemoved.reduce((s, x) => s + x, 0) / memberRemoved.length : 1;
  const tailRemoved = tailOnBooms ? 1 + 2 : 1 + 1;                // tail + its clamps
  const repairMean = (1 + 2 + memberMean + tailRemoved) / 4;
  const spareTypes = new Set();
  for (const r of model.rotors) spareTypes.add(`prop ${p.rotors[r.group].prop?.name || r.D} ${r.spin}`);
  spareTypes.add('motor');
  for (const q of rotorPieces) spareTypes.add(q.role === 'podBeam' ? 'wing outer panel (pod beam bonded)' : `tube ${q.role} ${Math.round(q.L * 200) * 5}`);
  spareTypes.add('tail');
  const repair = { meanRemoved: repairMean, spareTypes: spareTypes.size, memberRemoved };
  const costEur = bom.items.reduce((s, q) => s + q.qty * (q.cost || 0), 0) + PRICES.wirePerM * wiringM;
  return { uniqueParts, sharedShare: totalQty ? sharedQty / totalQty : 0, joints, tiltMech, wiringM, precision, assemblyS, transport, crash, repair, costEur };
}

/** Criterion scores (0–10, reference = 5, linear anchors, clamped). */
export function criterionScores(px, ref) {
  const c = (x) => Math.min(10, Math.max(0, x));
  const s = {};
  s.uniqueParts = c(5 - 0.5 * (px.uniqueParts - ref.uniqueParts));
  s.sharedShare = c(5 + 10 * (px.sharedShare - ref.sharedShare));
  s.joints = c(5 - 0.25 * (px.joints - ref.joints));
  s.tiltMech = c(5 - 1.5 * (px.tiltMech.actuators - ref.tiltMech.actuators) - 0.5 * (px.tiltMech.bearings + px.tiltMech.linkages - ref.tiltMech.bearings - ref.tiltMech.linkages));
  s.wiringM = c(5 - 2 * (px.wiringM - ref.wiringM));
  s.precision = c(5 - (px.precision - ref.precision));
  // "over 7.5 min scores 0" applies only while the reference itself is inside 7.5 min; otherwise the criterion would be
  // degenerate (every design 0, reference ≠ 5) and the linear anchor from the reference is used (structures.md, D-E11).
  s.assemblyS = px.assemblyS > ASSEMBLY_TIMES.limitS && ref.assemblyS <= ASSEMBLY_TIMES.limitS ? 0 : c(5 - (px.assemblyS - ref.assemblyS) / 30);
  s.transport = !px.transport.ok ? 0 : c(5 - 0.5 * (px.transport.pieces - ref.transport.pieces) - (px.transport.layers - ref.transport.layers));
  const k = px.crash, r = ref.crash;
  s.crash = c(5 - (k.discsBeyond - r.discsBeyond) + 0.5 * ((k.groundMm - r.groundMm) / 50) + 0.1 * (k.backTiltDeg - r.backTiltDeg) - (r.sumML > 0 ? (k.sumML / r.sumML - 1) / 0.2 : 0) - (k.exposedMech - r.exposedMech));
  s.repair = c(5 - 0.5 * (px.repair.meanRemoved - ref.repair.meanRemoved) - (px.repair.spareTypes - ref.repair.spareTypes));
  s.costEur = c(5 - (px.costEur - ref.costEur) / 25);
  return s;
}
/** Total score Σ w·s/10 (out of 100; reference 50) with the given weights (renormalised to 100). */
export function rubricTotal(scores, weights = null) {
  const w = weights || Object.fromEntries(RUBRIC.map((q) => [q.key, q.weight]));
  const sw = Object.values(w).reduce((s, x) => s + x, 0);
  return RUBRIC.reduce((s, q) => s + (w[q.key] * 100 / sw) * scores[q.key], 0) / 10;
}
/** Scores of every design against refId; plus the 22 one-at-a-time ±50 % weight perturbations (ordering vs ref). */
export function scoreRubric(proxies, refId = 'ref') {
  const ref = proxies[refId];
  const out = {};
  for (const [id, px] of Object.entries(proxies)) { const s = criterionScores(px, ref); out[id] = { scores: s, total: rubricTotal(s) }; }
  return out;
}
export function rubricWeightSensitivity(scored, refId = 'ref') {
  const base = Object.fromEntries(RUBRIC.map((q) => [q.key, q.weight]));
  const perts = [];
  for (const q of RUBRIC) for (const f of [1.5, 0.5]) perts.push({ key: q.key, f, w: { ...base, [q.key]: base[q.key] * f } });
  const res = {};
  for (const [id, s] of Object.entries(scored)) {
    const deltas = perts.map((pt) => rubricTotal(s.scores, pt.w) - rubricTotal(scored[refId].scores, pt.w));
    const d0 = s.total - scored[refId].total;
    const sameSign = deltas.every((d) => Math.sign(d) === Math.sign(d0) && d !== 0);
    res[id] = { delta: d0, minDelta: Math.min(...deltas), maxDelta: Math.max(...deltas), robustOrdering: id === refId ? null : sameSign, verdict: id === refId ? 'ref' : Math.abs(d0) >= 5 && sameSign ? (d0 > 0 ? 'better' : 'worse') : 'tie' };
  }
  return { perturbations: perts.map(({ key, f }) => ({ key, f })), byDesign: res };
}

/**
 * Structural layout of a model for time-history (flown) loads, src/analysis/flownLoads.js: the member pieces with their
 * lumped mass points (tube mass at the as-built wall) and rotors, the wing geometry, wing / fuselage items and the
 * materials. Same assignment rules as analyzeStructures. Datum frame (body + model.cgDatum).
 */
export function structuralLayout(model, opts = {}) {
  const mat = materials(opts.perturb || {});
  const wg = wingGeom(model.params);
  const ex = extractPieces(model, wg);
  for (const pc of ex.pieces) pc.points = pieceMassPoints(pc, pc.wallBuilt, mat);
  return { ...ex, wg, mat };
}
