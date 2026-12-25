// Decision-level uncertainty study (physics audit F26): which design-ranking conclusions survive the uncertainty in
// the model's inputs? A registry of every uncertain input that moves mission energy, endurance, T/W, hover power,
// cruise power or stall speed (with category, distribution, correlation across designs, justification and
// provenance), Latin-hypercube PAIRED draws through the same quick trim/performance path as tradestudy.evaluatePreset,
// and decision statistics: per-design distributions, PAIRWISE differences with intervals and P(diff > 0),
// P(rank 1), P(requirement met) and a rank-regression attribution of every pairwise difference.
//
// CORRELATION (the reason the study is paired). Every registry entry has a scope:
//   'shared'     one LHS dimension for all designs: a systematic error of a method or a common part (BEMT model form,
//                drag build-up method, the same battery cells, the same avionics stack, the same ESC family). Within a
//                draw it moves every design the same way, so it largely cancels in a pairwise difference.
//   'design'     one dimension per design: installation / manufacturing / layout effects that are specific to one
//                airframe (its stopped-rotor indexing, nacelle and boom junctions, wiring mass, CG, pack cooling).
//   'component'  one dimension per distinct component (a prop type, a motor type, an airfoil, a wing planform, a
//                fuselage geometry): two designs that use the same part share the draw, designs with different parts
//                do not (e.g. tilt-2p2 and quadplane share the main wing and fuselage; the tailsitter does not).
// Infeasible draws (no trim, no endurance) are COUNTED, never dropped: energy-type metrics are +∞ (worst rank),
// endurance is 0 (the evaluatePreset convention).
//
// HOW A DRAW IS APPLIED (no existing source file is modified): stage 'params' edits a deep copy of the preset
// params before buildVehicle (masses, CG, airfoil c_d0 / c_l,max, Oswald e, motor R_m / I_0, ESC efficiency, battery
// cells, avionics power); stage 'model' edits the built VehicleModel (drag-body CdA, stopped/folded rotor drag,
// propeller torque coefficient = shaft power at fixed thrust, by replacing model.rotors[i].table with a scaled COPY:
// the BEMT tables are cached and shared, they are never mutated); stage 'eval' passes factors to the evaluator
// (transition-energy estimate, −10 °C intrinsic capacity). A preset-level hook `opts.modelHook(model)` in
// tradestudy.evaluatePreset would let the study reuse evaluatePreset directly; until then evaluateModel() below mirrors
// its quick path and a test pins the two together at zero perturbation.
//
// Browser-compatible (no Node imports); the Node CLI with worker threads is scripts/uncertainty-study.js.

import { buildVehicle, CROSS_SHAFT_DEFAULT } from '../vehicle/builder.js';
import { makeTrimContext, fwTrim, evaluateTrim } from './trim.js';
import {
  powerCurve, transitionEnergyEstimate, hoverEfficiency, enduranceStudy, enduranceEstimate, coldEnduranceStudy,
  missionEnergy, staticThrustToWeight, trimEnergyBreakdown,
} from './performance.js';
import { REQ } from './tradestudy.js';
import { buildRotorTable, rotorWashVelocity, resolveWashSelector } from '../physics/rotor.js';
import { bodyPose } from '../physics/aero.js';
import { packThermal } from '../physics/battery.js';
import { compareWing } from './liftingline.js';
import { createRng } from '../core/rng.js';
import { solveLinear } from '../core/math.js';

export const MAIN_DESIGNS = Object.freeze(['tilt-2p2', 'quadplane', 'tailsitter-quad']);

// ================================================================================================ distributions

/** Inverse standard-normal CDF (Acklam's rational approximation, |rel. error| < 1.2e-9). */
export function normInv(p) {
  const a = [-3.969683028665376e1, 2.209460984245205e2, -2.759285104469687e2, 1.383577518672690e2, -3.066479806614716e1, 2.506628277459239];
  const b = [-5.447609879822406e1, 1.615858368580409e2, -1.556989798598866e2, 6.680131188771972e1, -1.328068155288572e1];
  const c = [-7.784894002430293e-3, -3.223964580411365e-1, -2.400758277161838, -2.549732539343734, 4.374664141464968, 2.938163982698783];
  const d = [7.784695709041462e-3, 3.224671290700398e-1, 2.445134137142996, 3.754408661907416];
  const pl = 0.02425;
  if (!(p > 0)) return -Infinity;
  if (!(p < 1)) return Infinity;
  if (p < pl) { const q = Math.sqrt(-2 * Math.log(p)); return (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1); }
  if (p > 1 - pl) { const q = Math.sqrt(-2 * Math.log(1 - p)); return -(((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1); }
  const q = p - 0.5, r = q * q;
  return ((((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q) / (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1);
}
/** Standard-normal CDF (Abramowitz–Stegun 7.1.26 via erf, |error| < 1.5e-7). */
export function normCdf(x) {
  const t = 1 / (1 + 0.3275911 * Math.abs(x) / Math.SQRT2);
  const y = 1 - ((((1.061405429 * t - 1.453152027) * t + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * Math.exp(-(x * x) / 2);
  return 0.5 * (1 + (x >= 0 ? y : -y));
}

/**
 * Distribution constructors: each returns { type, params, text, inv(u) } (inverse CDF on u ∈ (0, 1)).
 * normal / lognormal are truncated at ±k σ (default 2.5) so no draw is physically absurd.
 */
export const D = {
  uniform: (lo, hi) => ({ type: 'uniform', lo, hi, text: `U[${fmt(lo)}, ${fmt(hi)}]`, inv: (u) => lo + (hi - lo) * u }),
  loguniform: (lo, hi) => ({ type: 'log-uniform', lo, hi, text: `logU[${fmt(lo)}, ${fmt(hi)}]`, inv: (u) => lo * Math.pow(hi / lo, u) }),
  triangular: (lo, mode, hi) => {
    const m = Math.min(Math.max(mode, lo), hi);
    const Fc = hi > lo ? (m - lo) / (hi - lo) : 0.5;
    return {
      type: 'triangular', lo, mode: m, hi, text: `Tri(${fmt(lo)}, ${fmt(m)}, ${fmt(hi)})`,
      inv: (u) => (hi <= lo ? lo : u < Fc ? lo + Math.sqrt(u * (hi - lo) * (m - lo)) : hi - Math.sqrt((1 - u) * (hi - lo) * (hi - m))),
    };
  },
  normal: (mu, sd, k = 2.5) => {
    const a = normCdf(-k), b = normCdf(k);
    return { type: 'normal', mu, sd, k, text: `N(${fmt(mu)}, ${fmt(sd)}) ±${k}σ`, inv: (u) => mu + sd * normInv(a + (b - a) * u) };
  },
  lognormal: (median, sigmaLn, k = 2.5) => {
    const a = normCdf(-k), b = normCdf(k);
    return { type: 'lognormal', median, sigmaLn, k, text: `LogN(median ${fmt(median)}, σln ${fmt(sigmaLn)}) ±${k}σ`, inv: (u) => median * Math.exp(sigmaLn * normInv(a + (b - a) * u)) };
  },
};
function fmt(v) { return Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : Math.abs(v) >= 1 ? v.toFixed(3).replace(/0+$/, '').replace(/\.$/, '') : v.toPrecision(3); }

// ================================================================================================ helpers

const isFin = Number.isFinite;
const smooth = (a, b, x) => { const t = Math.min(Math.max((x - a) / (b - a), 0), 1); return t * t * (3 - 2 * t); };
const clone = (o) => (typeof structuredClone === 'function' ? structuredClone(o) : JSON.parse(JSON.stringify(o)));
const bodyKind = (b) => {
  const n = b.name || '';
  if (n === 'fuselage') return 'fuselage';
  if (n.startsWith('boom') || n.startsWith('pylon') || n.startsWith('tail boom') || n.startsWith('tailBoom')) return 'boom';
  if (n.startsWith('nacelle') || n.startsWith('hub')) return 'nacelle';
  if (n === 'gear') return 'gear';
  if (n.startsWith('misc')) return 'misc';
  // placement study (E1 segmented tubes, E2 pod beams, E5 cross-shaft): these bodies exist only in the tilt-2p2@<placement>
  // designs (structure.boomDragSegment > 0, rotors.<g>.podBeam, tilt.shared), so every existing preset classifies as before.
  // A segmented body is classified by the tube it belongs to (segment.of); pod beams and a segmented tail boom are boom
  // tube stock; the cross-shaft fairing is its own kind (its drag is a stand-in, registry placement.standInDrag).
  const of = b.segment && typeof b.segment.of === 'string' ? b.segment.of : null;
  const base = of ?? n;
  if (base.startsWith('podbeam') || (of && base.startsWith('tailboom'))) return 'boom';
  if (base.startsWith('crossshaft')) return 'shaft';
  return 'other';
};
const scaleBodies = (model, kind, f, axes = [0, 1, 2]) => {
  for (const b of model.bodies) if (kind === '*' || bodyKind(b) === kind || (Array.isArray(kind) && kind.includes(bodyKind(b)))) for (const k of axes) b.CdA[k] *= f;
};
const rotorGroups = (p) => Object.entries(p.rotors || {}).filter(([, r]) => r);
const propKey = (r) => r.prop?.name || `prop ${r.prop?.D}/${r.prop?.pitch}`;
const motorKey = (r) => r.motor?.name || `motor KV${r.motor?.Kv}`;
const wingKey = (p) => `${p.wing.airfoil?.name || 'wing'} b${p.wing.span} c${p.wing.rootChord}/${p.wing.tipChord} Λ${(p.wing.sweepC4 || 0).toFixed(3)} tw${(p.wing.washout || 0).toFixed(3)}`;
const gearKey = (p) => (Number.isFinite(p.gear?.CdA) || Array.isArray(p.gear?.CdA) ? `gear CdA ${JSON.stringify(p.gear.CdA)}` : 'default skids');
const fuselageKey = (p) => (p.fuselage ? `fuselage ${p.fuselage.length}×${p.fuselage.width}×${p.fuselage.height}` : 'no fuselage');
const STRUCT_FIELDS = ['wingAreal', 'wingJoint', 'tailAreal', 'fuselageAreal', 'fuselageFixed', 'boomLinear', 'boomClamp', 'motorMount'];

// ================================================================================================ registry

/**
 * Registry of uncertain inputs. Fields:
 *   id, label, category ('shared systematic' | 'design-specific installation' | 'component' | 'manufacturing' |
 *   'environment' | 'model-form'), scope ('shared' | 'design' | 'component'), stage ('params' | 'model' | 'eval'),
 *   applies(ctx), keys(ctx) (component scope: the component keys a design uses), dist(ctx, key) or dist,
 *   apply(target, value, ctx, acc) (value: number, or Map key → number for component scope),
 *   nominal (the model's current value, text), correlation (text), justification, provenance, affects[].
 * ctx: the prepared design context (prepareDesign): { id, params, model0, mass, battMass, hAWK, wingCal, ... }.
 */
export const REGISTRY = [
  // ---------------------------------------------------------------- parasite drag (bodies)
  {
    id: 'drag.buildup', label: 'Drag build-up method (all body CdA)', category: 'model-form', scope: 'shared', stage: 'model',
    dist: D.lognormal(1, 0.10), apply: (m, v) => scaleBodies(m, '*', v),
    nominal: 'builder C_f·FF·S_wet (×1.10) and CdA estimates', correlation: 'shared: one method for every design',
    justification: 'Component build-up (Raymer) against wind-tunnel totals for small UAVs is typically within 10–15 % (Monash quadplane build-up validated by incremental tunnel build-up).',
    provenance: 'research 02 §5 (build-up method, Wang & Chan 2019 anchor) — spread assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'drag.podExcrescence', label: 'Fuselage pod pressure drag / excrescences (axial CdA)', category: 'shared systematic', scope: 'shared', stage: 'model',
    dist: D.uniform(0.6, 1.4), apply: (m, v) => scaleBodies(m, 'fuselage', v, [0]),
    nominal: 'fuselage CdA_x ≈ 0.0037 m² (FUSE_MAIN: fully turbulent skin friction × Raymer form factor × 1.10)', correlation: 'shared: same pod construction (canopy seams, payload window, cooling) on every design',
    justification: 'D-G2 (docs/PARAMETER_SET.md): the builder value now uses fully turbulent skin friction (no laminar run on a hand-built pod with hatches; Raymer §12.5.3 gives 20–35 % laminar fuselage flow even for a carefully built composite airframe, most aircraft fuselages are turbulent): ×1.49 on the old transitional value. What remains (non-circular section pressure drag, hatch seams, payload window) has no quantitative source (Götten et al. 2020: square sections have higher pressure drag than bodies of revolution, direction only; research 02 §5 guide 0.005–0.009 m² is an estimate) and is judgement: range re-centred on the builder value with the width of the earlier U[1, 2.2] (in old-builder units). Lower end ≈ a pod with ≈ 35 % laminar run.',
    provenance: 'Raymer, Aircraft Design §12.5.3 (laminar fraction); Scholz, HAW Hamburg Aircraft Design ch. 13; Götten et al., J. Aircraft 2020 (doi 10.2514/1.C036032); research 02 §5 CdA guide — residual range assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'drag.fuselageShape', label: 'Fuselage geometry-specific drag', category: 'component', scope: 'component', stage: 'model',
    keys: (ctx) => [fuselageKey(ctx.params)], dist: D.lognormal(1, 0.15), apply: (m, vals) => { for (const v of vals.values()) scaleBodies(m, 'fuselage', v); },
    nominal: '1', correlation: 'component: tilt-2p2 and quadplane share FUSE_MAIN; the tailsitter centre body is its own draw',
    justification: 'Form-factor correlations (1 + 60/f³ + f/400) for short, non-axisymmetric pods are uncertain by ~15 %.',
    provenance: 'Raymer eq. 12.31 via research 02 §5 — spread assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'drag.booms', label: 'Boom / pylon drag (estimate for the tube stock and end fittings)', category: 'shared systematic', scope: 'shared', stage: 'model',
    applies: (ctx) => ctx.model0.bodies.some((b) => bodyKind(b) === 'boom'), dist: D.uniform(0.71, 1.29), apply: (m, v) => scaleBodies(m, 'boom', v),
    nominal: 'C_f·1.1·πdL ×1.10 + 0.0001 m² axial, fully turbulent C_f (D-G2)', correlation: 'shared: the same Ø22 carbon tube stock, clamps and end caps on every boom/pylon; design-specific junction effects are in drag.interferenceQ',
    justification: 'D-G2: the builder value uses fully turbulent skin friction (motor clamps and cable exits trip transition; same rule as the pod), ≈ ×1.2 on the old transitional value. The rest (clamps, end caps, faired ends) is judgement: range re-centred on the builder value with the width of the earlier U[0.8, 1.5] (in old-builder units).',
    provenance: 'Raymer, Aircraft Design §12.5.3 (laminar fraction); research 02 §5 CdA guide — residual range assumed', affects: ['cruise', 'energy'],
  },
  {
    id: 'drag.nacelles', label: 'Motor nacelle / hub drag (estimating method)', category: 'shared systematic', scope: 'shared', stage: 'model',
    dist: D.uniform(0.55, 1.45), apply: (m, v) => scaleBodies(m, 'nacelle', v),
    nominal: 'hub 0.0012 m², nacelle 0.35·A_frontal + 0.0003 m²', correlation: 'shared: one estimating rule and the same exposed-outrunner construction on every design (the COUNT of nacelles is in the model); design-specific placement is in drag.interferenceQ',
    justification: 'Exposed outrunner nacelle Ø55: 0.0012–0.002 m² each in the research guide (C_D,front 0.5–0.8), an engineering estimate without test data; the model (C_D,front ≈ 0.46 incl. mount) sits at its low end. D-G2: judgement, so the range is re-centred on the builder value with the width of the earlier U[0.8, 1.7]; lower end ≈ a spinner-faired pod (C_D,front ≈ 0.25).',
    provenance: 'research 02 §5 CdA guide (exposed nacelle 0.0012–0.002 m²) [M/C] — range assumed', affects: ['cruise', 'energy'],
  },
  {
    id: 'drag.interferenceQ', label: 'Wing–boom/nacelle interference factor Q', category: 'design-specific installation', scope: 'design', stage: 'model',
    dist: D.uniform(0.85, 1.15), apply: (m, v) => scaleBodies(m, ['boom', 'nacelle'], v),
    nominal: '1.0 on nacelles/hubs, 1.10 in the builder on booms and the fuselage', correlation: 'design-specific (number of junctions on the wing)',
    justification: 'Raymer §12.5.5 interference factors: a nacelle more than about one diameter from the wing Q = 1.0 (every nacelle and stopped-rotor hub here is ≥ 5 diameters from the wing), mounted directly on the wing 1.5; a boom crosses the wing over ≈ 20 % of its length, so the builder\'s 1.10 on booms is the pro-rated value. Which category a long boom or a tailsitter pylon belongs to is judgement (D-G2): range re-centred on the builder value with the width of the earlier U[1, 1.3].',
    provenance: 'Raymer, Aircraft Design §12.5.5 (Q factors); research 02 §5 — pro-rating assumed', affects: ['cruise', 'energy'],
  },
  {
    id: 'drag.gear', label: 'Landing gear drag', category: 'component', scope: 'component', stage: 'model',
    keys: (ctx) => [gearKey(ctx.gearParams || ctx.params)], dist: D.uniform(0.4, 1.6), apply: (m, vals) => { for (const v of vals.values()) scaleBodies(m, 'gear', v); },
    nominal: 'default skids 0.0025 m²; tailsitter integrated 0.0005 m²', correlation: 'component: per gear type (tilt-2p2 and quadplane share the default skid gear; the tailsitter\'s fin-tip pads are their own draw)',
    justification: 'Fixed skid / strut gear 0.002–0.005 m² (research guide estimate). The gear geometry is not specified: four round Ø10 mm legs ≈ 0.11 m below the pod give ≈ 0.005 m² (subcritical cylinders, C_D ≈ 1.1), streamlined struts ≈ 0.001 m². D-G2: judgement, range re-centred on the builder value with the width of the earlier U[0.8, 2]. The builder value is the research 05 §2.2 drag BUDGET for faired legs; the upper end (0.004 m²) is below bare round legs (0.005 m²; the builder\'s drawn legs, Ø12 mm × 0.23 m, would be 0.012 m² unfaired): the comparison holds only for faired gear (docs/PARAMETER_SET.md §11.3: the tilt-2p2 / tailsitter energy break-even is at 0.0053 m², the quadplane / tailsitter one at 0.0042 m²).',
    provenance: 'research 02 §5 CdA guide; cylinder C_D (Hoerner, Fluid-Dynamic Drag ch. 3) — range assumed', affects: ['cruise', 'energy'],
  },
  {
    id: 'drag.misc', label: 'Antennas, pitot, payload window, cooling (common items)', category: 'shared systematic', scope: 'shared', stage: 'model',
    dist: D.uniform(0.55, 1.45), apply: (m, v) => scaleBodies(m, 'misc', v),
    nominal: '0.0015 m²', correlation: 'shared: the same avionics antennas, pitot, payload window and cooling inlets on every design',
    justification: 'Antennas, pitot, linkages, tilt servos: 0.001–0.002 m² (guide); the common items are most of it. D-G2: judgement, range re-centred on the builder value with the width of the earlier U[0.7, 1.6].',
    provenance: 'research 02 §5 CdA guide — split shared / design assumed', affects: ['cruise', 'energy'],
  },
  {
    id: 'drag.miscDesign', label: 'Design-specific excrescences (tilt linkages, servo horns, cable exits)', category: 'design-specific installation', scope: 'design', stage: 'model',
    dist: D.uniform(0.85, 1.15), apply: (m, v) => scaleBodies(m, 'misc', v),
    nominal: '1 (in the misc 0.0015 m²)', correlation: 'design-specific (tilt servos and linkages on the tilt design, elevon horns on the tailsitter, lift-rotor cable exits on the quadplane)',
    justification: 'Exposed tilt linkages and servo horns can add up to ≈ 0.0005 m² on top of the common items (assumed +0…30 % of the misc CdA); D-G2: judgement, re-centred on the builder value (±15 %).',
    provenance: 'research 02 §5 CdA guide — range assumed', affects: ['cruise', 'energy'],
  },
  // ---------------------------------------------------------------- stopped / folded rotors
  {
    id: 'rotor.stoppedModel', label: 'Stopped-blade drag model form (non-folding stopped rotors)', category: 'model-form', scope: 'shared', stage: 'model',
    applies: (ctx) => ctx.stoppedIdx.length > 0, dist: D.lognormal(1, 0.30), apply: (m, v, ctx, acc) => { for (const i of ctx.stoppedIdx) acc.stopped[i] *= v; },
    nominal: 'rotor.js stopped-blade strip model, random parking azimuth (CdA ≈ 0.0007–0.0009 m² per prop)', correlation: 'shared: one strip model for every stopped rotor',
    justification: 'Section data at 90° incidence, hub/blade-root interference and the azimuth average are not validated; Westcott et al. measured +30 % total drag for perpendicular vs parallel lift props.',
    provenance: 'rotor.js header; research 02 §5 (Westcott et al. 2023) — σ assumed', affects: ['cruise', 'energy'],
  },
  {
    id: 'rotor.stoppedIndexing', label: 'Stopped-rotor parking azimuth / indexing (per design)', category: 'design-specific installation', scope: 'design', stage: 'model',
    applies: (ctx) => ctx.stoppedIdx.length > 0, dist: D.triangular(0.294, 0.694, 2.194), apply: (m, v, ctx, acc) => { for (const i of ctx.stoppedIdx) acc.stopped[i] *= v; },
    nominal: '1 (random-azimuth average)', correlation: 'design-specific: tilt-2p2 2 stopped 20×6.5, quadplane 4 stopped 18×6.1',
    justification: 'Indexed (aligned) blades: 0.0005–0.001 m² each (≈ 0.6–1.1× the model average); blades across the flow: 0.003–0.006 m² (≈ 4–7×); with N independent random azimuths the mean factor is ≈ 1–2.5 for the research guide values (engineering estimates, no test data). The model value is the random-azimuth average although both designs are specified to index their stopped rotors fore-aft. D-G2: judgement, the earlier Tri(0.6, 1, 2.5) (median 1.31) is shifted so that its median is the builder value (same width and shape).',
    provenance: 'research 02 §5 CdA guide and "rear props must be indexed" requirement; recommended C_D0 quadplane 0.040–0.050 (0.055 not aligned)', affects: ['cruise', 'energy'],
  },
  {
    id: 'rotor.foldedCdA', label: 'Folded-blade drag area', category: 'design-specific installation', scope: 'design', stage: 'model',
    applies: (ctx) => ctx.foldedIdx.length > 0, dist: D.loguniform(0.548, 1.826), apply: (m, v, ctx, acc) => { for (const i of ctx.foldedIdx) acc.folded[i] *= v; },
    nominal: 'rotor.js foldedBladeCdA ≈ 3.6e-4 m² per 18″ prop', correlation: 'design-specific (only the tailsitter parks folded props in cruise)',
    justification: 'Chord-based flat-plate estimate with K_i = 1.5 is deliberately conservative (span-wise Re would give 0.6×); partial unfolding at low q and hinge yokes can double it. D-G2: judgement, the earlier logU[0.6, 2] (median 1.095) is re-centred on the builder value (same log-width).',
    provenance: 'rotor.js folding header; research 02 §5 (nacelle + folded blades ≈ 8e-4 m²)', affects: ['cruise', 'energy'],
  },
  // ---------------------------------------------------------------- wing aerodynamics
  {
    id: 'aero.finish', label: 'Section profile drag: surface finish / low-Re bubble (all surfaces)', category: 'manufacturing', scope: 'shared', stage: 'params',
    dist: D.uniform(0.9, 1.1), apply: (p, v) => { if (p.wing?.airfoil) p.wing.airfoil.cd0 *= v; if (p.tail?.airfoil) p.tail.airfoil.cd0 *= v; if (p.rearWing?.airfoil) p.rearWing.airfoil.cd0 *= v; },
    nominal: 'airfoil c_d0 (smooth-model data)', correlation: 'shared: same builders, same construction method',
    justification: 'Hand-built foam/composite wings at Re ≈ 2–4·10⁵ can show c_d above smooth-model data (waviness, seams, transition strips), and the section data are themselves wind-tunnel models of finite accuracy; no team data. D-G2: judgement, the earlier U[1, 1.2] is re-centred on the builder value (±10 %).',
    provenance: 'assumed (no team hardware data); research 02 §3 airfoil c_d0 ranges', affects: ['cruise', 'energy'],
  },
  {
    id: 'aero.airfoilCd0', label: 'Airfoil c_d0 data spread', category: 'component', scope: 'component', stage: 'params',
    keys: (ctx) => [ctx.params.wing?.airfoil?.name, ctx.params.tail?.airfoil?.name].filter(Boolean),
    dist: (ctx, key) => (/SD7062/.test(key) ? D.uniform(0.91, 1.09) : /MH ?45/.test(key) ? D.uniform(0.895, 1.105) : D.uniform(0.875, 1.125)),
    apply: (p, vals) => {
      if (p.wing?.airfoil && vals.has(p.wing.airfoil.name)) p.wing.airfoil.cd0 *= vals.get(p.wing.airfoil.name);
      if (p.tail?.airfoil && vals.has(p.tail.airfoil.name)) p.tail.airfoil.cd0 *= vals.get(p.tail.airfoil.name);
    },
    nominal: 'SD7062 0.011, MH45 0.0095, NACA 0009 0.011', correlation: 'component: per airfoil (SD7062 shared by tilt-2p2 and quadplane wings)',
    justification: 'SD7062 c_d0 0.010–0.012, MH45 0.008–0.010 at the cruise Reynolds number (research 02 ranges, no primary polar cited for MH45 / NACA 0009). D-G2: the MH45 and NACA 0009 ranges are re-centred on the builder values (same widths); SD7062 was already centred.',
    provenance: 'research 02 (airfoil c_d0 ranges)', affects: ['cruise', 'energy'],
  },
  {
    id: 'wing.e', label: 'Main-wing Oswald factor (strip-model calibration, F14)', category: 'model-form', scope: 'shared', stage: 'params',
    dist: (ctx) => ctx.wingCal.dist, apply: (p, v) => { p.wing.e = v; },
    nominal: 'e = 0.87 (main wing, Osprey), 0.91 (tailsitter): the lifting-line calibration adopted by D-G2', correlation: 'shared model-form: ONE quantile u for every wing (the same method error and viscous term K_v act on all of them); the distribution parameters come from each design\'s own wing and trim',
    justification: 'Independent Weissinger lifting line × Kroo fuselage factor s = 1 − 2(d/b)² + Kroo viscous drag-due-to-lift (K_v 0.2–0.6 on the section c_d0) gives the value of params.wing.e that reproduces the lift-dependent drag at the cruise trim C_L, with the trim\'s control deflections seen by both models (docs/verification/lifting-line.md). Triangular: low end = min(current value, Weissinger at K_v 0.6, classical Prandtl lifting line at K_v 0.6), mode = Weissinger at K_v 0.38, high end = max(current, Weissinger at K_v 0.2). Computed at run time from the current geometry and trim.',
    provenance: 'src/analysis/liftingline.js (F14); Kroo AA241 / Raymer §12.6', affects: ['cruise', 'energy', 'endurance', 'vStall'],
  },
  {
    id: 'wing.eInstall', label: 'Span-loading loss at boom / pylon / nacelle junctions on the wing', category: 'design-specific installation', scope: 'design', stage: 'params',
    dist: D.uniform(0.98, 1.02), apply: (p, v) => { p.wing.e *= v; },
    nominal: '1 (neither wing model represents the junctions)', correlation: 'design-specific (tilt-2p2: 2 booms + 2 tilt nacelles; quadplane: 2 booms; tailsitter: 4 pylons on the wing)',
    justification: 'Junctions and nacelles on the span perturb the loading locally; a few per cent of e at most for faired junctions (assumed 0–4 %; tip-mounted bodies can also raise e). D-G2: judgement, re-centred on the builder value (±2 %).',
    provenance: 'assumed (no data); Kroo AA241 span-efficiency notes', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'wing.clmax', label: 'Wing C_Lmax (2-D c_l,max at low Re and 3-D factor)', category: 'component', scope: 'component', stage: 'params',
    keys: (ctx) => [wingKey(ctx.params)], dist: (ctx) => ctx.wingCal.clmaxDist,
    apply: (p, vals) => { for (const v of vals.values()) p.wing.clmaxFactor = (p.wing.clmaxFactor ?? 0.9) * v; },
    nominal: 'clmaxFactor 0.92 (main), 0.90 (tailsitter)', correlation: 'component: per wing planform',
    justification: 'Critical-section lifting line gives 0.920 (main, agrees) and 0.927 (tailsitter, model 3 % low); 2-D c_l,max at Re ≈ 3·10⁵ is uncertain by about ±8 % (laminar separation). D-G2: the bracket [0.92·min(1, r), 1.05·max(1, r)] (r = lifting line / model) keeps its width and is centred on the builder value.',
    provenance: 'liftingline.js clmaxCritical (F14); spread assumed', affects: ['vStall'],
  },
  // ---------------------------------------------------------------- propellers / motors / ESC
  {
    id: 'prop.bemtHover', label: 'BEMT model form, hover torque (FM)', category: 'model-form', scope: 'shared', stage: 'model',
    dist: D.normal(1, 0.04), apply: (m, v, ctx, acc) => { for (let i = 0; i < m.rotors.length; i++) acc.kH[i] *= v; },
    nominal: 'rotor.js BEMT tables', correlation: 'shared: one BEMT for every prop',
    justification: 'The calibrated BEMT reproduces the APC reference points within +9 % C_P and −6 % static C_T; UIUC static data scatter ±10–15 % on C_P. σ = 4 % on hover torque at fixed thrust.',
    provenance: 'research 01 §3 (BEMT calibration table P1–P9)', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'prop.bemtCruise', label: 'BEMT model form, cruise torque (η_p)', category: 'model-form', scope: 'shared', stage: 'model',
    dist: D.normal(1, 0.05), apply: (m, v, ctx, acc) => { for (let i = 0; i < m.rotors.length; i++) acc.kC[i] *= v; },
    nominal: 'rotor.js BEMT tables', correlation: 'shared',
    justification: '"±0.05 in η_p gives ±7 % power; check prop η_p first: it is the largest uncertainty" (research 05). σ = 5 % on cruise torque at fixed thrust.',
    provenance: 'research 05 §7 / sizing notes; research 01 §3', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'prop.typeHover', label: 'Prop-specific hover torque (blade shape vs generic geometry)', category: 'component', scope: 'component', stage: 'model',
    keys: (ctx) => rotorGroups(ctx.params).map(([, r]) => propKey(r)), dist: D.normal(1, 0.03),
    apply: (m, vals, ctx, acc) => { m.rotors.forEach((r, i) => { const k = ctx.rotorProp[i]; if (vals.has(k)) acc.kH[i] *= vals.get(k); }); },
    nominal: 'generic blade geometry per style (apcE, carbon)', correlation: 'component: per prop type',
    justification: 'Blade chord/twist are generic per style, not measured: ±3 % (1σ) torque per prop type.',
    provenance: 'research 01 §3 (FM bands per family) — σ assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'prop.typeCruise', label: 'Prop-specific cruise torque', category: 'component', scope: 'component', stage: 'model',
    keys: (ctx) => rotorGroups(ctx.params).map(([, r]) => propKey(r)), dist: D.normal(1, 0.04),
    apply: (m, vals, ctx, acc) => { m.rotors.forEach((r, i) => { const k = ctx.rotorProp[i]; if (vals.has(k)) acc.kC[i] *= vals.get(k); }); },
    nominal: 'generic blade geometry', correlation: 'component: per prop type',
    justification: 'Folding props (hinge yoke, root cut-out) and the APC-E pusher differ from the generic geometry; ±4 % (1σ).',
    provenance: 'assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'hover.installation', label: 'Hover installation (download / rotor–airframe interference) beyond the modelled wake', category: 'design-specific installation', scope: 'design', stage: 'model',
    dist: (ctx) => (ctx.id === 'quadplane' ? D.uniform(0.96, 1.04) : ctx.id === 'tailsitter-quad' ? D.uniform(0.98, 1.02) : D.uniform(0.965, 1.035)),
    apply: (m, v, ctx, acc) => { m.rotors.forEach((r, i) => { if (r.role !== 'cruise') acc.kH[i] *= v; }); },
    nominal: '1 (download from the skewed-cylinder wake on the wing strips and bodies)', correlation: 'design-specific',
    justification: 'Download fraction estimates: 2+2 1–4 %, quadplane 2–6 %, tailsitter ≈ 0 % of thrust; power ∝ (1 + d)^1.5. The model computes download from its wake model; the factor is the model error band. D-G2: the estimates are formula-based (research 02 §6.2 [C]), not measured, so the bands are re-centred on the model value (same widths).',
    provenance: 'research 02 §6.2 (download table)', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'motor.Rm', label: 'Motor winding resistance (temperature, tolerance)', category: 'component', scope: 'component', stage: 'params',
    keys: (ctx) => rotorGroups(ctx.params).map(([, r]) => motorKey(r)), dist: D.uniform(0.825, 1.175),
    apply: (p, vals) => { for (const [, r] of rotorGroups(p)) if (r.motor && vals.has(motorKey(r))) r.motor = { ...r.motor, Rm: r.motor.Rm * vals.get(motorKey(r)) }; },
    nominal: 'listed R_m (≈ 25 °C); MN501-S KV300 63 mΩ / KV360 45 mΩ, the per-variant listing (D-G2 review, docs/PARAMETER_SET.md §11)', correlation: 'component: per motor type',
    justification: 'Copper +0.393 %/K (windings warm in hover, sit near the 15 °C field temperature at take-off and in light-load cruise) and datasheet tolerance ±5 %. MN501-S: the per-variant table (Electric Wingman: KV240 85, KV300 63, KV360 45 mΩ; KV300 63 also on three other reseller listings) is used for the two windings that fly, which agree with each other under R ∝ Kv⁻² (63·(300/360)² = 43.8 vs 45); the T-Motor store\'s 45 mΩ on the KV300 page duplicates its KV360 page. No winding-temperature measurement: D-G2 judgement, the earlier U[0.95, 1.3] is re-centred on the listed value (same width). The range spans the alternative R ∝ Kv⁻² scaling from the unused KV240 listing (KV300 54.4, KV360 37.8 mΩ), not the duplicated-page reading (KV300 45 → KV360 31 mΩ).',
    provenance: 'copper temperature coefficient (physics); presets MOTORS (T-Motor / Electric Wingman / reseller listings, see docs/PARAMETER_SET.md §11) — temperature range assumed', affects: ['hover', 'cruise', 'tw'],
  },
  {
    id: 'motor.I0', label: 'Motor no-load current', category: 'component', scope: 'component', stage: 'params',
    keys: (ctx) => rotorGroups(ctx.params).map(([, r]) => motorKey(r)), dist: D.loguniform(0.683, 1.464),
    apply: (p, vals) => { for (const [, r] of rotorGroups(p)) if (r.motor && vals.has(motorKey(r))) r.motor = { ...r.motor, I0: r.motor.I0 * vals.get(motorKey(r)) }; },
    nominal: 'presets I_0 (mostly [M], no measured value)', correlation: 'component: per motor type',
    justification: 'I_0 is quoted at one test voltage; it grows with speed (iron losses). No measured data for these motors, and the reseller listings conflict (0.9 / 1.1 / 1.4 A at 15 or 18 V). D-G2: judgement, re-centred on the builder value (geometric centre 1, same log width; was logU[0.7, 1.5], median 1.025).',
    provenance: 'presets MOTORS ([M] tags) — range assumed', affects: ['cruise', 'hover'],
  },
  {
    id: 'esc.eff', label: 'ESC efficiency', category: 'shared systematic', scope: 'shared', stage: 'params',
    dist: D.uniform(0.925, 0.975), apply: (p, v) => { for (const [, r] of rotorGroups(p)) r.escEff = v; },
    nominal: '0.95 constant', correlation: 'shared: same ESC family',
    justification: 'ESC efficiency 0.95–0.97 at mid–high load, falling to ~0.90 at low load (cruise motors run at light load); research estimate [M], no ESC map. D-G2: re-centred on the builder value (same width).',
    provenance: 'research 01 summary table (ESC efficiency)', affects: ['hover', 'cruise', 'energy', 'endurance'],
  },
  {
    id: 'avionics.power', label: 'Avionics + payload power', category: 'shared systematic', scope: 'shared', stage: 'params',
    dist: D.uniform(22.5, 37.5), apply: (p, v) => { p.avionics = { ...p.avionics, powerW: v }; },
    nominal: '30 W', correlation: 'shared: same avionics stack',
    justification: 'Compute 15 W (RPi 5) to 30 W (Jetson Orin Nano) average (research 01 summary table); the model\'s 30 W presumes the Jetson. BEC conversion losses and servo holding/transients add an assumed 0–10 W on the battery side (servo power is not on the modelled bus), and a lighter compute load an assumed −5 W. D-G2: judgement, the earlier U[25, 40] is re-centred on the builder 30 W (same width).',
    provenance: 'research 01 summary table and §6 avionics budget; BEC/servo share assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  // ---------------------------------------------------------------- mass and CG
  {
    id: 'mass.structureShared', label: 'Structure areal/linear densities (method)', category: 'shared systematic', scope: 'shared', stage: 'params',
    dist: D.uniform(0.85, 1.15), apply: (p, v) => { for (const k of STRUCT_FIELDS) if (isFin(p.structure?.[k])) p.structure[k] *= v; },
    nominal: 'presets STRUCTURE densities', correlation: 'shared: one estimating method, one construction method',
    justification: 'Areal densities are estimates without a built article (research 05: foam-core glass/carbon 1.25 kg/m², molded sandwich 0.8–1.1, EPO + CF spar 0.9–1.2); first builds often come out heavy, but no data quantify it for this construction. D-G2: judgement, the earlier U[0.95, 1.25] is re-centred on the builder densities (±15 %).',
    provenance: 'research 05 mass budget [M] — range assumed', affects: ['hover', 'cruise', 'energy', 'tw', 'vStall'],
  },
  {
    id: 'mass.structureDesign', label: 'Structure mass, design-specific', category: 'manufacturing', scope: 'design', stage: 'params',
    dist: D.uniform(0.925, 1.075), apply: (p, v) => { for (const k of STRUCT_FIELDS) if (isFin(p.structure?.[k])) p.structure[k] *= v; },
    nominal: '1', correlation: 'design-specific (different load paths: boom-mounted tilt pods, flying-wing pylons)',
    justification: 'Design-specific joints, reinforcements and load paths (assumed ±); D-G2: re-centred on 1 (same width).',
    provenance: 'assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'mass.tiltHardware', label: 'Tilt mechanism mass', category: 'design-specific installation', scope: 'design', stage: 'params',
    applies: (ctx) => ctx.model0.servos.some((s) => s.kind === 'tilt'), dist: D.uniform(0.65, 1.35),
    apply: (p, v) => { if (p.structure) { p.structure.tiltHardware *= v; p.structure.tiltServo *= v; } },
    nominal: '81 g servo + 70 g hardware per tilt unit', correlation: 'design-specific (tilt designs only)',
    justification: 'Tilt hinges, bearings and linkages are the least-mature mass items (no BOM); D-G2: judgement, the earlier U[0.9, 1.6] is re-centred on the builder value (±35 %).',
    provenance: 'presets STRUCTURE (tiltServo, tiltHardware) — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'mass.avionics', label: 'Avionics mass', category: 'shared systematic', scope: 'shared', stage: 'params',
    dist: D.uniform(0.875, 1.125), apply: (p, v) => { p.mass.avionics *= v; }, nominal: '0.554 kg', correlation: 'shared',
    justification: 'Same stack on every design; cabling and mounts may add, a lighter compute module subtracts. D-G2: judgement, re-centred (same width).', provenance: 'presets MASS — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'mass.wiringFrac', label: 'Wiring mass fraction', category: 'design-specific installation', scope: 'design', stage: 'params',
    dist: D.uniform(0.025, 0.055), apply: (p, v) => { p.mass.wiringFrac = v; }, nominal: '0.04', correlation: 'design-specific (wire runs to 4–5 motors, boom lengths)',
    justification: 'Wiring 3–6 % of the known mass for small electric VTOL (assumed); D-G2: re-centred on 0.04 (same width).', provenance: 'presets MASS (wiringFrac) — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'mass.miscFrac', label: 'Miscellaneous mass fraction', category: 'shared systematic', scope: 'shared', stage: 'params',
    dist: D.uniform(0.0075, 0.0325), apply: (p, v) => { p.mass.miscFrac = v; }, nominal: '0.02', correlation: 'shared: the same fasteners, connectors, adhesive and finish practice on every design (design-specific structure is in mass.structureDesign)',
    justification: 'Fasteners, connectors, glue, paint (assumed); D-G2: re-centred on 0.02 (same width).', provenance: 'presets MASS (miscFrac) — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'mass.batteryOverhead', label: 'Battery pack overhead fraction', category: 'shared systematic', scope: 'shared', stage: 'params',
    dist: D.uniform(0.06, 0.14), apply: (p, v) => { p.battery.overheadFrac = v; }, nominal: '0.10', correlation: 'shared: same 6S4P pack design',
    justification: 'Research 01 gives +12–18 % of cell mass for 21700 packs as an estimate [M]. A vendor-built 6S4P P45B pack is listed at ≈ 1834 g (fioparts.com), i.e. +9.2 % over 24 × 70 g cells (+11–12 % with the typical 67–69 g cells); the builder 24 × 70 g × 1.10 = 1848 g is within 1 % of it. D-G2: the data support the builder value; the range is re-centred on it (same width).',
    provenance: 'vendor pack listing (fioparts.com, 6S4P P45B ≈ 1834 g); Molicel P45B data sheet (70 g max); research 01 summary table', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'cg.x', label: 'CG position error (as built)', category: 'manufacturing', scope: 'design', stage: 'params',
    dist: D.uniform(-0.01, 0.01), apply: (p, v, ctx) => { p.battery.x = (p.battery.x ?? 0) + (v * ctx.mass) / ctx.battMass; },
    nominal: 'builder CG', correlation: 'design-specific', justification: '±10 mm as-built CG error, applied by moving the pack (Δx_batt = Δx_cg·m/m_batt): trim drag and moment-balanced hover shares.',
    provenance: 'assumed', affects: ['cruise', 'twBalanced'],
  },
  // ---------------------------------------------------------------- battery
  {
    id: 'battery.cellAh', label: 'Cell capacity (lot, delivered at 1–2C)', category: 'component', scope: 'shared', stage: 'params',
    dist: D.uniform(4.375, 4.625), apply: (p, v) => { p.battery.cellAh = v; }, nominal: '4.5 Ah', correlation: 'shared: same cells in every design',
    justification: 'P45B rated 4.5 Ah typical (4.3 Ah minimum); lot-to-lot and rate effects ±3 % (assumed). D-G2: re-centred on the typical value.', provenance: 'presets P45B; research 01 §5', affects: ['energy', 'endurance'],
  },
  {
    id: 'battery.cellR0', label: 'Cell DC resistance (25 °C)', category: 'component', scope: 'shared', stage: 'params',
    dist: D.uniform(0.0115, 0.0185), apply: (p, v) => { p.battery.cellR0 = v; }, nominal: '15 mΩ', correlation: 'shared',
    justification: '10-s DCR 12 mΩ (P45B/P50B class) new, < 15 mΩ data-sheet maximum; ageing and connections raise it. D-G2: re-centred on the builder value (same width).', provenance: 'research 01 summary table (Li-ion DCR)', affects: ['endurance', 'tw'],
  },
  {
    id: 'battery.arrheniusB', label: 'Resistance temperature sensitivity B', category: 'component', scope: 'shared', stage: 'params',
    dist: D.uniform(1250, 2750), apply: (p, v) => { p.battery.arrheniusB = v; }, nominal: '2000 K', correlation: 'shared',
    justification: 'Impedance activation energies 20–31 kJ/mol (B = 2400–3700 K, charge transfer); total DCR is less temperature-sensitive (ohmic part), so research 01 allows 1500–3000 K for the total. D-G2: no total-DCR data, judgement: re-centred on the builder 2000 K (same width).', provenance: 'research 01 §5.2', affects: ['endurance cold', 'tw cold'],
  },
  {
    id: 'battery.coldCapacity', label: 'Intrinsic capacity factor at −10 °C', category: 'component', scope: 'shared', stage: 'eval',
    dist: D.triangular(0.853, 0.903, 0.943), apply: (o, v) => { o.coldCapacityScale = v / 0.90; }, nominal: '0.90 (battery.js CAP_T)', correlation: 'shared',
    justification: 'Research table 0.93 at −10 °C; code 0.90; datasheet curves ≈ 0.85 include sag (double count). Applied as a cell-capacity scale in the −10 °C evaluations only (hook needed: battery.js has no capacity-table override). D-G2: shifted so that the median is the code value 0.90.',
    provenance: 'research 01 §5.2 capacity-vs-temperature table', affects: ['endurance cold'],
  },
  {
    id: 'battery.wiringR', label: 'Pack wiring / connector resistance', category: 'design-specific installation', scope: 'design', stage: 'params',
    dist: D.uniform(0.0015, 0.0045), apply: (p, v) => { p.battery.wiringR = v; }, nominal: '3 mΩ', correlation: 'design-specific (lead lengths)',
    justification: 'Connectors, leads and bus bars 2–5 mΩ (assumed); D-G2: re-centred on 3 mΩ (same width).', provenance: 'battery.js default wiringR — range assumed', affects: ['endurance', 'tw'],
  },
  {
    id: 'battery.packHA', label: 'Pack thermal conductance hA', category: 'design-specific installation', scope: 'design', stage: 'params',
    dist: D.loguniform(0.5, 2.0), apply: (p, v, ctx) => { p.battery.packHA = ctx.hAWK * v; }, nominal: 'h = 15 W/m²K × pack box area', correlation: 'design-specific (bay ventilation)',
    justification: 'Weak forced convection in a closed bay: h ≈ 5–30 W/m²K (assumed ×0.5–2).', provenance: 'battery.js thermal header — range assumed', affects: ['endurance cold'],
  },
  // ---------------------------------------------------------------- environment / operations
  {
    id: 'ops.extraHover', label: 'Extra hover time per mission (gusty-day landings, re-approaches, position holds) — SENSITIVITY ONLY, not sampled by default', category: 'environment', scope: 'shared', stage: 'eval',
    sampled: false,   // D-G2: an operations scenario, not a parameter estimate; kept out of the design point and of the default study
    dist: D.uniform(0, 60), apply: (o, v) => { o.extraHoverS = v; },
    nominal: '0 s (reference mission: calm-air hover segments; the design point)', correlation: 'shared: the same mission rules and weather for every design; its energy differs by design through the hover power',
    justification: 'The reference mission and the endurance estimate assume calm-air hover segments; wind and gusts at the landing site, a go-around or a hold add hover time (assumed 0–60 s). Energy = P_hover·t, charged to mission energy and deducted from the energy available for cruise. D-G2: a one-sided operations scenario (it cannot be centred on 0 s), so it is reported as a separate sensitivity and not sampled in the default study (makePlan opts.only / opts.includeUnsampled adds it).',
    provenance: 'assumed; trade-study "hover exposure" break-even table (docs/trade-study/results.md)', affects: ['energy', 'endurance'],
  },
  // ---------------------------------------------------------------- transition
  {
    id: 'transition.energy', label: 'Transition energy (power-curve estimate vs flown)', category: 'model-form', scope: 'design', stage: 'eval',
    dist: D.uniform(0.7, 1.3), apply: (o, v) => { o.transitionFactor = v; }, nominal: 'performance.transitionEnergyEstimate', correlation: 'design-specific (schedules differ)',
    justification: 'The quick path integrates the trimmed power curve; the flown controller schedules (pitch-up, altitude hold, back-transition braking) add or save energy (assumed −20…+40 %, no flown-vs-estimate comparison on the current physics yet). D-G2: re-centred on the estimate (±30 %).',
    provenance: 'assumed; compare transitionEnergyFlownWh in the campaign results', affects: ['energy', 'endurance'],
  },
];

// ================================================================================================ placement registry (E12)

/**
 * Placement-study entries (docs/placement-study/PLAN.md §4.5; extension E12). Used ONLY by makePlan(…, { scope:
 * 'placement' }) — they are not in REGISTRY, so the three-design study, the G11 joint draws and docs/PARAMETER_REGISTRY.md's
 * main tables are unchanged. Scope 'placement' = one independent dimension per variant (installation inputs that exist only
 * in that variant); drag.boomDownload is the shared model-form E1 coefficient (one dimension for all 11 designs). Every
 * entry acts on the DIFFERENCE of the variant to the reference design (tilt-2p2@ref), whose context makePlan attaches as
 * ctx.ref; ctx.pinfo holds the nominal items (placementInfo). Order matters for the params stage: the harness factor is
 * applied before the structure factor, which books its signed point masses through the same harness-delta slot.
 */
const DEG_U = Math.PI / 180;
const numU = (x, d = 0) => (Number.isFinite(x) ? x : d);
const tubeBase = (b) => (b.segment && typeof b.segment.of === 'string' ? b.segment.of : b.name || '');
/**
 * Book a signed point mass dm (kg) at datum station x (m, centre line) through the builder's harness-delta slot
 * (mass.harnessDelta / mass.harnessX: folded into the wiring + misc component, mass and first moment exact), combined with
 * the delta already there so that the total mass and the x-moment are both preserved.
 */
export function bookSignedMass(p, dm, x) {
  if (!(Math.abs(dm) > 0) || !Number.isFinite(x)) return p;
  p.mass = p.mass || {};
  const h = numU(p.mass.harnessDelta, 0), xh = numU(p.mass.harnessX, 0);
  const tot = h + dm;
  p.mass.harnessDelta = tot;
  p.mass.harnessX = Math.abs(tot) > 1e-9 ? (h * xh + dm * x) / tot : (Math.abs(dm) >= Math.abs(h) ? x : xh);
  return p;
}
/** Nominal placement items of a design relative to the reference context (PLACEMENT_REGISTRY inputs). */
export function placementInfo(ctx, ref) {
  const p = ctx.params, r = ref.params, m0 = ctx.model0, comps = m0.components || [];
  const wf = numU(p.structure?.wingFactor, 1), wfRef = numU(r.structure?.wingFactor, 1);
  // signed-mass items: tube structure absent on the reference (pod beams, central tail boom) and the cross-shaft assembly
  const boomItems = [], shaftItems = [];
  const refNames = new Set((ref.model0.components || []).map((c) => c.name));
  // the builder folds the F11 tube-wall delta (mass.tubeDelta) into the boom-tube components in proportion to their mass;
  // the item masses below are taken without it (the delta is not new structure: see placement.structureMass)
  const dTube = numU(p.mass?.tubeDelta, 0), mTubes = comps.filter((c) => c.group === 'booms').reduce((a, c) => a + c.mass, 0);
  const unfold = dTube && mTubes > 0 ? (mTubes - dTube) / mTubes : 1;
  for (const c of comps) {
    if (c.group === 'booms' && (c.name.startsWith('podbeam') || c.name === 'tailboom') && !refNames.has(c.name)) boomItems.push({ name: c.name, mass: c.mass * unfold, x: c.pos[0] });
    if (/^(cross-shaft|shaft fairing|shaft crank \+ bearings|shaft coupling) /.test(c.name)) shaftItems.push({ name: c.name, mass: c.mass, x: c.pos[0] });
  }
  for (const [g, rg] of Object.entries(p.rotors || {})) {
    if (!rg || !rg.tilt || !rg.tilt.shared) continue;
    const up = Math.max(0, numU(rg.crossShaft?.servoUpsize, CROSS_SHAFT_DEFAULT.servoUpsize));
    const sv = comps.find((c) => c.name.startsWith('tilt servo '));
    if (up > 0 && sv) shaftItems.push({ name: `servo up-size (${g})`, mass: up, x: sv.pos[0] });
  }
  const extraDelta = Math.max(0, numU(p.mass?.extra, 0) - numU(r.mass?.extra, 0));
  const tiltExtraDelta = Math.max(0, numU(p.structure?.tiltExtra, 0) - numU(r.structure?.tiltExtra, 0));
  const gx = (mm) => { const b = mm.bodies.find((q) => q.name === 'gear'); return b ? b.CdA[0] : 0; };
  const gearRefX = gx(ref.model0), gearIncrX = gx(m0) - gearRefX;
  const wingNacelles = m0.rotors.filter((ro) => { const g = p.rotors?.[ro.group]; return g && (g.mount === 'wing' || g.mount === 'wingtip'); }).map((ro) => `nacelle ${ro.name}`);
  const sumM = (xs) => xs.reduce((a, q) => a + q.mass, 0);
  const cx = (xs) => (sumM(xs) > 0 ? xs.reduce((a, q) => a + q.mass * q.x, 0) / sumM(xs) : 0);
  const structure = {
    wingFactor: wf, wingFactorRef: wfRef, boomItems, boomKg: sumM(boomItems), boomX: cx(boomItems), shaftItems, shaftKg: sumM(shaftItems), shaftX: cx(shaftItems),
    extraDelta, tiltExtraDelta, extraRef: numU(r.mass?.extra, 0), tiltExtraRef: numU(r.structure?.tiltExtra, 0),
  };
  structure.any = Math.abs(wf - wfRef) > 1e-9 || structure.boomKg > 0 || structure.shaftKg > 0 || extraDelta > 0 || tiltExtraDelta > 0;
  return {
    structure,
    podBeamBodies: m0.bodies.filter((b) => tubeBase(b).startsWith('podbeam')).length, wingNacelles,
    shaftBodies: m0.bodies.filter((b) => bodyKind(b) === 'shaft').length, gearRefX, gearIncrX: gearIncrX > 1e-12 ? gearIncrX : 0,
    harnessKg: numU(p.mass?.harnessDelta, 0),
    pusherIdx: m0.rotors.map((ro, i) => (ro.pusher && ro.fwMode !== 'off' ? i : -1)).filter((i) => i >= 0),
    cantGroups: Object.entries(p.rotors || {}).filter(([, g]) => g && Math.abs(numU(g.cant, 0)) > 1e-9).map(([k]) => k),
  };
}
/** Structure-mass factor v on the new / changed structure of a design (params stage; see placement.structureMass). */
function applyStructureFactor(p, v, ctx) {
  const s = ctx.pinfo.structure;
  p.structure = p.structure || {};
  if (Math.abs(s.wingFactor - s.wingFactorRef) > 1e-9) p.structure.wingFactor = s.wingFactorRef + (s.wingFactor - s.wingFactorRef) * v;
  if (s.extraDelta > 0) p.mass.extra = s.extraRef + s.extraDelta * v;
  if (s.tiltExtraDelta > 0) p.structure.tiltExtra = s.tiltExtraRef + s.tiltExtraDelta * v;
  // tube items scale with the (shared × design) boom density the earlier params entries already applied
  const kB = numU(ctx.params.structure?.boomLinear, 0) > 0 ? numU(p.structure.boomLinear, 0) / ctx.params.structure.boomLinear : 1;
  if (s.boomKg > 0) bookSignedMass(p, (v - 1) * kB * s.boomKg, s.boomX);
  if (s.shaftKg > 0) bookSignedMass(p, (v - 1) * s.shaftKg, s.shaftX);
}
const hasP = (ctx) => !!(ctx && ctx.pinfo);

export const PLACEMENT_REGISTRY = [
  {
    id: 'drag.boomDownload', label: 'Tube download coefficient in the rotor wash (E1 segmented booms, rotor bars, pod beams, tail boom, cross-shaft)', category: 'model-form', scope: 'shared', stage: 'model',
    applies: (ctx) => ctx.model0.bodies.some((b) => b.segment), dist: D.uniform(0.7, 1.3),
    apply: (m, v) => { for (const b of m.bodies) if (b.segment) { b.CdA[1] *= v; b.CdA[2] *= v; } },
    nominal: 'cross-flow 1.1·d·L per 50 mm segment (sub-critical circular cylinder; faired cross-shaft 1.2·chord·L), wash from the rotor wake model', correlation: 'shared model-form: ONE dimension for all 11 designs — the same cross-flow law acts on every boom, bar, pod beam, tail boom and shaft segment (PLAN.md §4.5, review)',
    justification: 'The hover download of a tube is its cross-flow drag in the rotor wash (E1: only the segments inside a wash see it). The 2-D sub-critical cylinder coefficient is ≈ 1.0–1.2 (Re_d ≈ 1.5·10⁴ for Ø22 mm in a 10 m/s wash); the effective value in a slipstream is uncertain through the wash non-uniformity and swirl, the wake contraction at 0.1–0.3 R below the disc, the tube–wing / tube–nacelle junctions and end effects. ±30 % covers the 2-D coefficient range and the spread between formula-based and measured download fractions (research 02 §6.2). Drawn once per draw for all designs: an independent draw per variant would add noise that does not exist between the designs (review).',
    provenance: 'PLAN.md §4.5 (pre-registered ±30 %); Hoerner, Fluid-Dynamic Drag ch. 3 (cylinder C_D); research 02 §6.2 (download estimates) — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'placement.nacelleDrag', label: 'Wing-mounted nacelle + pod-beam installation drag (wingtip / outer-wing pods)', category: 'design-specific installation', scope: 'placement', stage: 'model',
    applies: (ctx) => hasP(ctx) && ctx.pinfo.podBeamBodies > 0, dist: D.uniform(0.5, 2.0),
    apply: (m, v, ctx) => { for (const b of m.bodies) if (tubeBase(b).startsWith('podbeam') || ctx.pinfo.wingNacelles.includes(b.name)) for (let k = 0; k < 3; k++) b.CdA[k] *= v; },
    nominal: 'pod beam C_f·1.1·πdL ×1.10 (+ 1.1·dL across); nacelle 0.35·A_motor + 0.0003 m² (the boom-mounted reference rules)', correlation: 'placement: independent per variant (only the wingtip-tilt design and its outer-wing sensitivity have pod beams)',
    justification: 'A tip nacelle on a pod beam is a junction the reference does not have: pod beam to wing tip / outer panel, nacelle in the tip-vortex flow, beam-to-nacelle fairing. Junction and tip-installation drag of small nacelles varies by a factor of 2 either way between clean faired and poorly faired installations (Raymer §12.5.5 interference factors 1.0–1.5 for wing-mounted nacelles; Hoerner ch. 8–9 junction drag), and no faired design exists yet: 0.5–2.0 (log-symmetric about the estimate is not needed: the range is pre-registered).',
    provenance: 'PLAN.md §4.5 (pre-registered 0.5–2.0); Raymer, Aircraft Design §12.5.5; Hoerner, Fluid-Dynamic Drag ch. 8 — range assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'placement.harnessMass', label: 'Rotor-harness mass delta (F9 routing rule)', category: 'design-specific installation', scope: 'placement', stage: 'params',
    applies: (ctx) => hasP(ctx) && Math.abs(ctx.pinfo.harnessKg) > 0, dist: D.uniform(0.7, 1.3),
    apply: (p, v) => { p.mass.harnessDelta = numU(p.mass.harnessDelta, 0) * v; },
    nominal: 'mass.harnessDelta = harness length difference to the reference routing × 0.06 kg/m (placements.js hooks; E11 replaces the screening numbers)', correlation: 'placement: independent per variant (routing lengths differ)',
    justification: 'The harness delta is a routing length × a mass per metre (2 × 12 AWG + signal, 0.06 kg/m). The routing rule fixes the path but not the slack, connectors, strain reliefs and the as-built gauge: ±30 % (pre-registered).',
    provenance: 'PLAN.md §4.5 and §5.6 (F9 routing rule) — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'placement.structureMass', label: 'Mass of new or changed structure (wing re-sizing of wing-mounted pods, pod beams, central tail boom, cross-shaft assembly, wing saddles and taller tilt posts)', category: 'design-specific installation', scope: 'placement', stage: 'params',
    applies: (ctx) => hasP(ctx) && ctx.pinfo.structure.any, dist: D.uniform(0.8, 1.3),
    apply: (p, v, ctx) => applyStructureFactor(p, v, ctx),
    nominal: 'builder masses of the items: structure.wingFactor increment (F11), pod beams / tail boom by the boom rules, cross-shaft tube + fairing + cranks + bearings + coupling + servo up-size (E5), saddles (mass.extra) and post extension (structure.tiltExtra) relative to the reference', correlation: 'placement: independent per variant (different parts and load paths); the shared density method (mass.structureShared) still acts on all designs alike',
    justification: 'Parts that do not exist on the reference carry an estimate without a design: the wing re-sizing factor comes from the preliminary E11 spar sizing, the pod beams and tail boom follow the boom rules but need end fittings and a wing / fuselage joint, the shaft assembly and the saddles are first estimates. First builds of new structure come out heavier more often than lighter: 0.8–1.3 (pre-registered, skewed high). Applied to the DIFFERENCE only (the item mass, or the wing-factor increment): the common structure is in mass.structureShared / mass.structureDesign. The F11 tube-wall delta (mass.tubeDelta) is not scaled: it is the difference of two re-sizings of existing tube stock by the same rule, so its method error is common to the variant and the reference.',
    provenance: 'PLAN.md §4.5 (pre-registered 0.8–1.3); research 05 mass budget — range assumed', affects: ['hover', 'energy', 'tw'],
  },
  {
    id: 'placement.standInDrag', label: 'Stand-in drag estimates (low-boom saddle fairings as a gear-CdA increment; collective-shaft fairing x and z CdA)', category: 'design-specific installation', scope: 'placement', stage: 'model',
    applies: (ctx) => hasP(ctx) && (ctx.pinfo.gearIncrX > 0 || ctx.pinfo.shaftBodies > 0), dist: D.uniform(0.5, 2.0),
    apply: (m, v, ctx) => {
      const pi = ctx.pinfo;
      if (pi.gearIncrX > 0) { const f = (pi.gearRefX + pi.gearIncrX * v) / (pi.gearRefX + pi.gearIncrX); for (const b of m.bodies) if (b.name === 'gear') b.CdA[0] *= f; }
      for (const b of m.bodies) if (bodyKind(b) === 'shaft') { b.CdA[0] *= v; b.CdA[2] *= v; }
    },
    nominal: 'saddle fairings +0.0006 m² on the gear x-CdA (low-boom); cross-shaft fairing x-CdA = fairingCdA 0.0012 m², z-CdA = 1.2·chord·L (collective-shaft)', correlation: 'placement: independent per variant',
    justification: 'Both are stand-in numbers for parts without a drawing: a faired saddle (two per side) and a faired shaft at the pivots, 0.15 m ahead of the nose. Faired vs poorly faired small excrescences differ by about a factor of 2 either way (Hoerner ch. 8, 13): 0.5–2.0 on the increment only (pre-registered).',
    provenance: 'PLAN.md §4.5 (pre-registered 0.5–2.0); Hoerner, Fluid-Dynamic Drag ch. 8 / 13 — range assumed', affects: ['cruise', 'hover', 'energy'],
  },
  {
    id: 'placement.pusherWake', label: 'Pusher propellers in the wing / boom wake: cruise propeller-efficiency loss', category: 'design-specific installation', scope: 'placement', stage: 'model',
    applies: (ctx) => hasP(ctx) && ctx.pinfo.pusherIdx.length > 0, dist: D.uniform(0, 0.06),
    apply: (m, L, ctx, acc) => { for (const i of ctx.pinfo.pusherIdx) acc.kC[i] *= 1 / (1 - L); },
    nominal: '0 (the BEMT sees the free stream; no wake ingestion modelled)', correlation: 'placement: independent per variant (only the swap-pusher design flies pushers in cruise)',
    justification: 'A pusher behind a wing / boom ingests a velocity deficit and periodic blade loading: installed efficiency losses of a few per cent are typical for small pusher UAVs and general-aviation pushers (Veldhuis 2005 thesis ch. 2; Sinnige et al. 2019). Modelled as η_p × (1 − L) at fixed thrust, i.e. the cruise torque coefficient × 1/(1 − L) faded in with the axial inflow (commitRotorFactors), L ∈ [0, 6 %] (pre-registered).',
    provenance: 'PLAN.md §4.5 (pre-registered 0–6 %); Veldhuis, Propeller wing aerodynamic interference, TU Delft 2005; Sinnige et al., J. Aircraft 56(1) 2019 — range assumed', affects: ['cruise', 'energy', 'endurance'],
  },
  {
    id: 'placement.cantError', label: 'Cant installation error of canted rotors (one jig error for every canted group of the design)', category: 'manufacturing', scope: 'placement', stage: 'params',
    applies: (ctx) => hasP(ctx) && ctx.pinfo.cantGroups.length > 0, dist: { ...D.uniform(-DEG_U, DEG_U), text: 'U[−1°, +1°]' },
    apply: (p, v, ctx) => { for (const g of ctx.pinfo.cantGroups) p.rotors[g].cant = numU(p.rotors[g].cant, 0) + v; },
    nominal: 'rotors.<group>.cant as designed (canted-lift 10° rear; collective-shaft 15° rear, 6° front)', correlation: 'placement: independent per variant; one value per design for every canted group (a common jig / mount error, mirrored on both sides)',
    justification: 'A printed or machined cant wedge and motor mount hold the angle to about ±1° as built (tolerance stack of wedge, mount face and boom clamp); assumed, pre-registered.',
    provenance: 'PLAN.md §4.5 (pre-registered ±1°) — range assumed', affects: ['hover', 'tw', 'twBalanced'],
  },
];

/**
 * makePlan scope 'placement': attach the reference context (tilt-2p2@ref, from the presets or opts.reference) and each
 * design's nominal placement items; the gear component key is the reference's (the same faired gear legs; the low-boom
 * saddle increment is a stand-in entry of its own).
 */
function attachPlacementReference(designs, presets, env, opts) {
  let ref = designs.find((d) => d.placement === 'ref');
  if (!ref) {
    if (!opts.reference) throw new Error("makePlan scope 'placement': include the reference design (tilt-2p2@ref) or pass opts.reference (its params)");
    ref = prepareDesign(opts.reference, env);
  }
  for (const d of designs) { d.ref = ref; d.gearParams = ref.params; d.pinfo = placementInfo(d, ref); }
}

/** Placement pairs [variant, ref] for summarize (every design of the plan except the reference). */
export function placementPairs(ids, ref = null) {
  const r = ref ?? ids.find((id) => /@ref$/.test(id));
  if (!r) return [];
  return ids.filter((id) => id !== r).map((id) => [id, r]);
}
/** Markers of the generated placement section of docs/PARAMETER_REGISTRY.md (scripts/placement-campaign.js --registry). */
export const PLACEMENT_REGISTRY_MARKERS = Object.freeze({ begin: '<!-- placement-registry:begin (generated by node scripts/placement-campaign.js --registry) -->', end: '<!-- placement-registry:end -->' });
/**
 * Markdown section of the placement scope (PLAN.md §4.5, E12) for docs/PARAMETER_REGISTRY.md: every PLACEMENT_REGISTRY entry
 * with its range, the designs it applies to (from a scope-'placement' plan when given) and its justification, plus how the
 * existing shared / design / component entries are paired across the 11 designs. Pure (no I/O).
 */
export function placementRegistryMarkdown(plan = null) {
  const cell = (v) => String(v ?? '—').replace(/\|/g, '\\|').replace(/\n/g, ' ');
  const short = (id) => String(id).replace(/^tilt-2p2@/, '');
  const rows = (plan ? registryTable(plan).filter((r) => PLACEMENT_REGISTRY.some((e) => e.id === r.id)) : PLACEMENT_REGISTRY.map((e) => ({ ...e, distributions: [{ key: e.scope, dist: (typeof e.dist === 'function' ? e.dist({}, null) : e.dist).text }] })));
  const L = [PLACEMENT_REGISTRY_MARKERS.begin, '', '## Placement study scope (E12; docs/placement-study/PLAN.md §4.5)', ''];
  L.push('Used only by the paired placement uncertainty run (`makePlan(…, { scope: \'placement\' })`, `node scripts/placement-campaign.js --uncertainty-run`: 512 draws, seed 26, the 11 designs `tilt-2p2@<placement>`). The tables above are unchanged and keep their meaning for the three-design study. In the placement run:', '');
  L.push('- **shared and component entries** take one value per draw for all 11 designs (the same parts and methods);');
  L.push('- **design-scope entries of tilt-2p2** also take one value per draw for all 11 designs: they are keyed by the airframe, because every placement is the same airframe (only the placement changes);');
  L.push('- **placement-scope entries** (below) are drawn independently per variant: installation inputs that exist only in that variant. Each acts on the difference to the reference design (the nominal items of `placementInfo`), so the reference itself carries none;');
  L.push('- **`drag.boomDownload`** (E1 segmented tube download, ±30 %) is a model-form input of the same cross-flow law on every boom, bar, pod beam, tail boom and shaft: ONE shared dimension for all 11 designs (review change 18). Its effect on each difference is reported as the Spearman correlation of the paired Δ with its draw, not as interval width;');
  L.push('- **E10 swirl** is not an input of this run: it is a separate model-form sensitivity (on for the reference and every tractor design together, campaign group S).', '');
  if (plan) {
    const by = {};
    for (const d of plan.dims) { const e = plan.registry.find((x) => x.id === d.entry); by[e.scope] = (by[e.scope] || 0) + 1; }
    L.push(`Dimensions of the placement plan (${plan.ids.length} designs): ${plan.dims.length} (${Object.entries(by).map(([k, v]) => `${v} ${k}`).join(', ')}).`, '');
  }
  L.push('| Id | Input | Scope / stage | Nominal (model) | Distribution | Applies to | Correlation | Justification | Provenance | Moves |', '|---|---|---|---|---|---|---|---|---|---|');
  for (const r of rows) {
    const e = PLACEMENT_REGISTRY.find((x) => x.id === r.id) || r;
    const dist = [...new Set((r.distributions || []).map((x) => x.dist))].join('<br>');
    const designs = plan ? (e.scope === 'shared' ? `shared (${(r.distributions || []).length ? 'all designs with segmented tubes' : '—'})` : (r.distributions || []).map((x) => short(x.design ?? x.key)).join(', ') || 'none') : '—';
    L.push(`| \`${e.id}\` | ${cell(e.label)} | ${e.scope} / ${e.stage} | ${cell(e.nominal)} | ${cell(dist)} | ${cell(designs)} | ${cell(e.correlation)} | ${cell(e.justification)} | ${cell(e.provenance)} | ${cell((e.affects || []).join(', '))} |`);
  }
  L.push('', 'Ranges are the pre-registered ones (PLAN.md §4.5); their widths are assumptions, justified per row. The #5 inverted-mount item was removed in review (not booked). Infeasible draws are counted, never dropped.', '', PLACEMENT_REGISTRY_MARKERS.end);
  return L.join('\n');
}
/** Replace (or append) the generated placement section in the registry document text. */
export function withPlacementRegistrySection(docText, section) {
  const { begin, end } = PLACEMENT_REGISTRY_MARKERS;
  const i = docText.indexOf(begin), j = docText.indexOf(end);
  if (i >= 0 && j > i) return docText.slice(0, i) + section + docText.slice(j + end.length);
  return `${docText.replace(/\s*$/, '')}\n\n${section}\n`;
}
export const PLACEMENT_PAIR_METRICS = Object.freeze(['missionEnergyWh', 'enduranceMin', 'enduranceColdMin', 'cruisePowerW', 'hoverPowerW', 'tw', 'twBalanced', 'twBalancedWorst', 'vStall', 'mtow']);

/**
 * Placement decision statistics (§4.5): summarize() over the [variant, ref] pairs plus, per pair and metric, the paired
 * difference in % of the reference (per draw: v/ref − 1; central interval at opts.level, 95 % interval, nominal Δ %) and
 * the Spearman correlation of the difference with the shared E1 download coefficient's quantile (reported, PLAN §4.5).
 */
export function summarizePlacement(plan, draws, nominal = {}, opts = {}) {
  const level = opts.level ?? 0.9, a = (1 - level) / 2;
  const pairs = opts.pairs || placementPairs(plan.ids, opts.ref);
  const base = summarize(plan, draws, nominal, { ...opts, level, pairs, pairMetrics: opts.pairMetrics || PLACEMENT_PAIR_METRICS });
  const kE1 = plan.index.get('drag.boomDownload|shared');
  const rel = [];
  for (const [A, B] of pairs) {
    const out = { a: A, b: B, metrics: {} };
    for (const k of opts.pairMetrics || PLACEMENT_PAIR_METRICS) {
      const xs = [], us = [];
      for (const d of draws) {
        const va = valueOf(d.results[A], k), vb = valueOf(d.results[B], k);
        if (!isFin(va) || !isFin(vb) || vb === 0) continue;
        xs.push(100 * (va / vb - 1));
        if (kE1 != null && d.u) us.push(d.u[kE1]);
      }
      const s = xs.slice().sort((x, y) => x - y);
      const na = nominal[A]?.metrics?.[k], nb = nominal[B]?.metrics?.[k];
      out.metrics[k] = {
        n: xs.length, infeasibleOrMissing: draws.length - xs.length,
        nominalPct: isFin(na) && isFin(nb) && nb !== 0 ? 100 * (na / nb - 1) : null,
        medianPct: s.length ? quantileSorted(s, 0.5) : null,
        intervalPct: s.length ? [quantileSorted(s, a), quantileSorted(s, 1 - a)] : null, level,
        interval95Pct: s.length ? [quantileSorted(s, 0.025), quantileSorted(s, 0.975)] : null,
        e1Rho: us.length === xs.length && xs.length >= 10 && new Set(xs.map((x) => x.toPrecision(9))).size > 2 ? spearman(us, xs) : null,
      };
    }
    rel.push(out);
  }
  return { ...base, placement: { ref: pairs[0]?.[1] ?? null, level, pairs: rel, e1Dim: kE1 ?? null } };
}

// ================================================================================================ preparation

/**
 * Wing calibration from the lifting line (F14) at the nominal model's cruise trim: the wing C_L of the trim and its
 * control deflections (the tailsitter trims with ≈ +3° of elevon, which both models then see). Falls back to C_L = W/(qS)
 * without deflections if the trim fails.
 */
export function wingCalibration(params, model, env = {}) {
  const V = model.control?.cruiseSpeed ?? params.control?.cruiseSpeed ?? 17;
  const S = model.ref?.S;
  const tctx = makeTrimContext(model, env);
  const rho = tctx.rho;
  let CL = (model.mass * 9.80665) / (0.5 * rho * V * V * S), servoPos = null;
  try {
    const tr = fwTrim(tctx, V);
    if (tr && tr.feasible && isFin(tr.wingLift)) { CL = tr.wingLift / (0.5 * rho * V * V * S); servoPos = tr.servo; }
  } catch { /* fall back to W/(qS) */ }
  const c = compareWing(params, model, { CLcruise: CL, servoPos });
  const pt = c.points[0];
  const eModel = c.strip.e;
  const eCal = pt.eCal;
  // low end: the classical lifting line with the strongest viscous term (or the current model value if lower)
  const lo = Math.min(eModel, eCal.high, pt.eCalPrandtl?.high ?? Infinity), hi = Math.max(eModel, eCal.low);
  const llFactor = c.ll.clmaxCrit?.factor, modelFactor = params.wing?.clmaxFactor ?? 0.9;
  const r = isFin(llFactor) && modelFactor > 0 ? llFactor / modelFactor : 1;
  return {
    CL, servoPos, eModel, eCal, eCalPrandtl: pt.eCalPrandtl, eInv: pt.ll.eInv, dist: D.triangular(lo, eCal.nominal, hi),
    // D-G2: the bracket [0.92·min(1, r), 1.05·max(1, r)] keeps its width and is centred on the builder value (factor 1)
    clmaxLL: llFactor, clmaxModel: modelFactor, clmaxDist: (() => { const w = 1.05 * Math.max(1, r) - 0.92 * Math.min(1, r); return D.uniform(1 - w / 2, 1 + w / 2); })(),
  };
}

/** Per-design context used by the registry (deterministic: built from the preset alone). */
export function prepareDesign(params, env = {}) {
  const model0 = buildVehicle(params);
  const comp = (model0.components || []).find((c) => c.name === 'battery');
  const battMass = comp?.mass ?? model0.battery?.mass ?? 1.8;
  const rho = makeTrimContext(model0, env).rho;
  const rotorProp = model0.rotors.map((r) => propKey(params.rotors?.[r.group] || {}));
  // placement study (E7/E12): 'tilt-2p2@<placement>' designs carry params.placement; the context id is the full design id,
  // airframe the base preset (the key of the design-scope entries under makePlan scope 'placement'). Unchanged otherwise.
  const placement = typeof params.placement === 'string' && params.placement ? params.placement : null;
  return {
    id: placement ? `${params.id}@${placement}` : params.id, airframe: params.id, placement, params, model0, mass: model0.mass, battMass, rho,
    hAWK: packThermal(model0.battery).hAWK,
    wingCal: wingCalibration(params, model0, env),
    rotorProp,
    stoppedIdx: model0.rotors.map((r, i) => (r.fwMode === 'off' && !r.fold ? i : -1)).filter((i) => i >= 0),
    foldedIdx: model0.rotors.map((r, i) => (r.fwMode === 'off' && r.fold ? i : -1)).filter((i) => i >= 0),
  };
}

/**
 * Study plan: the designs' contexts and the LHS dimensions. dims[k] = { entry, key, designs[] } where key is
 * 'shared', the design id, or the component key. Deterministic given (presets, registry, env).
 *   presets: array of params; opts.registry (default REGISTRY), opts.only / opts.exclude (entry ids).
 */
export function makePlan(presets, env = {}, opts = {}) {
  const placementScope = opts.scope === 'placement';
  let reg = opts.registry || REGISTRY;
  // placement study (§4.5, E12): the placement entries (scope 'placement', one independent dimension per variant) and the
  // shared E1 download coefficient are added; design-scope entries are keyed by the AIRFRAME (one value per draw for all
  // tilt-2p2@<placement> designs: the same airframe). Without opts.scope nothing changes.
  if (placementScope) reg = [...reg, ...(opts.placementRegistry || PLACEMENT_REGISTRY)];
  if (opts.only) reg = reg.filter((e) => opts.only.includes(e.id));
  if (opts.exclude) reg = reg.filter((e) => !opts.exclude.includes(e.id));
  reg = reg.filter((e) => e.enabled !== false);
  // D-G2: entries marked sampled: false (operations scenarios such as ops.extraHover) stay in the registry table but get
  // no LHS dimension unless named in opts.only or opts.includeUnsampled = true / [ids]
  const inc = opts.includeUnsampled;
  const unsampled = new Set(reg.filter((e) => e.sampled === false && !(opts.only && opts.only.includes(e.id)) && !(inc === true || (Array.isArray(inc) && inc.includes(e.id)))).map((e) => e.id));
  const designs = presets.map((p) => prepareDesign(p, env));
  if (placementScope) attachPlacementReference(designs, presets, env, opts);
  const designKey = (ctx) => (placementScope ? ctx.airframe : ctx.id);
  const dims = [];
  const index = new Map();
  const addDim = (entry, key, did) => {
    const k = `${entry.id}|${key}`;
    if (!index.has(k)) { index.set(k, dims.length); dims.push({ id: k, entry: entry.id, key, designs: [] }); }
    const d = dims[index.get(k)];
    if (!d.designs.includes(did)) d.designs.push(did);
  };
  for (const e of reg) {
    if (unsampled.has(e.id)) continue;
    for (const ctx of designs) {
      if (e.applies && !e.applies(ctx)) continue;
      if (e.scope === 'shared') addDim(e, 'shared', ctx.id);
      else if (e.scope === 'design') addDim(e, designKey(ctx), ctx.id);
      else if (e.scope === 'placement') addDim(e, ctx.id, ctx.id);
      else for (const key of new Set(e.keys(ctx))) addDim(e, key, ctx.id);
    }
  }
  return { env, designs, registry: reg, dims, index, unsampled, ids: designs.map((d) => d.id), scope: placementScope ? 'placement' : null, designKey };
}

// ================================================================================================ sampling

/** Latin hypercube: N × Dn matrix of u ∈ (0, 1), one stratum per draw in every dimension (seeded, reproducible). */
export function latinHypercube(N, Dn, seed = 1) {
  const rng = createRng(seed >>> 0 || 1);
  const U = Array.from({ length: N }, () => new Float64Array(Dn));
  const perm = new Int32Array(N);
  for (let d = 0; d < Dn; d++) {
    for (let i = 0; i < N; i++) perm[i] = i;
    for (let i = N - 1; i > 0; i--) { const j = Math.floor(rng.next() * (i + 1)); const t = perm[i]; perm[i] = perm[j]; perm[j] = t; }
    for (let i = 0; i < N; i++) U[i][d] = (perm[i] + rng.next()) / N;
  }
  return U;
}

/** The value of every applicable entry for one design in one draw: Map entryId → number | Map(key → number). */
export function drawValues(plan, ctx, u) {
  const vals = new Map();
  for (const e of plan.registry) {
    if (e.applies && !e.applies(ctx)) continue;
    if (plan.unsampled && plan.unsampled.has(e.id)) continue;
    const distOf = (key) => (typeof e.dist === 'function' ? e.dist(ctx, key) : e.dist);
    if (e.scope === 'shared' || e.scope === 'design' || e.scope === 'placement') {
      const k = plan.index.get(`${e.id}|${e.scope === 'shared' ? 'shared' : e.scope === 'design' && plan.designKey ? plan.designKey(ctx) : ctx.id}`);
      vals.set(e.id, distOf(null).inv(u ? u[k] : 0.5));
    } else {
      const m = new Map();
      for (const key of new Set(e.keys(ctx))) m.set(key, distOf(key).inv(u ? u[plan.index.get(`${e.id}|${key}`)] : 0.5));
      vals.set(e.id, m);
    }
  }
  return vals;
}

/** Build the perturbed model and evaluation options of one design for given values (null → the unperturbed model). */
export function applyValues(plan, ctx, vals) {
  if (!vals) return { model: buildVehicle(ctx.params), evalOpts: {} };
  const p = clone(ctx.params);
  for (const e of plan.registry) if (e.stage === 'params' && vals.has(e.id)) e.apply(p, vals.get(e.id), ctx);
  const model = buildVehicle(p);
  const n = model.rotors.length;
  const acc = { kH: new Float64Array(n).fill(1), kC: new Float64Array(n).fill(1), stopped: new Float64Array(n).fill(1), folded: new Float64Array(n).fill(1) };
  for (const e of plan.registry) if (e.stage === 'model' && vals.has(e.id)) e.apply(model, vals.get(e.id), ctx, acc);
  commitRotorFactors(model, acc);
  const evalOpts = {};
  for (const e of plan.registry) if (e.stage === 'eval' && vals.has(e.id)) e.apply(evalOpts, vals.get(e.id), ctx);
  return { model, evalOpts, params: p };
}

/**
 * Rotor perturbations on a built model, without touching the shared table cache: torque coefficient CQ scaled by
 * k(λc) = kH + (kC − kH)·smoothstep(0.03, 0.12, λc) (hover → cruise inflow; λc < 0 uses kH) — shaft power at fixed
 * thrust, and through the motor torque balance the full-throttle speed and static thrust; stopped-blade drag
 * coefficients (kIp, kAxPos, kAxNeg) × stopped factor; folded-blade CdA × folded factor.
 */
export function commitRotorFactors(model, acc) {
  model.rotors.forEach((r, i) => {
    const kH = acc.kH[i], kC = acc.kC[i], fs = acc.stopped[i], ff = acc.folded[i];
    if (kH === 1 && kC === 1 && fs === 1 && ff === 1) return;
    const t0 = r.table || buildRotorTable(r);
    const t = { ...t0 };
    if (kH !== 1 || kC !== 1) {
      const CQ = Float64Array.from(t0.CQ);
      for (let a = 0; a < t0.nLam; a++) {
        const k = kH + (kC - kH) * smooth(0.03, 0.12, t0.lam[a]);
        for (let b = 0; b < t0.nMu; b++) CQ[a * t0.nMu + b] *= k;
      }
      t.CQ = CQ;
      t.CQ0 = t0.CQ0 * kH;
      t.FM0 = t0.FM0 / kH;
    }
    if (fs !== 1 && t0.stopped) t.stopped = { ...t0.stopped, kIp: t0.stopped.kIp * fs, kAxPos: t0.stopped.kAxPos * fs, kAxNeg: t0.stopped.kAxNeg * fs };
    if (ff !== 1) r.foldedCdA = ff * (r.foldedCdA > 0 ? r.foldedCdA : t0.stopped?.foldedCdA || 0);
    t.key = `${t0.key}|unc:${kH.toFixed(6)}:${kC.toFixed(6)}:${fs.toFixed(6)}`;
    r.table = t;
  });
}

// ================================================================================================ evaluation

/**
 * Decision metrics of one model on the quick path of tradestudy.evaluatePreset (same functions, same order, same
 * options): power curve, static T/W at the field / −10 / 40 °C, transition estimate, hover efficiency, endurance
 * study (isothermal), cold-soaked endurance, reference-mission energy.
 *   evalOpts: { transitionFactor = 1, coldCapacityScale = 1, extraHoverS = 0, vMax = 26, step = 1 }
 * Returns { feasible, reason, metrics }.
 */
export function evaluateModel(model, env = {}, evalOpts = {}) {
  const ctx = makeTrimContext(model, env);
  const pc = powerCurve(model, env, { vMax: evalOpts.vMax ?? 26, step: evalOpts.step ?? 1, ctx });
  const tField = env.tempC ?? 15;
  const temps = [REQ.coldC, REQ.hotC];
  const tw = staticThrustToWeight(model, env, { ctx });
  const twT = temps.map((t) => staticThrustToWeight(model, { ...env, tempC: t }));
  const trEst0 = transitionEnergyEstimate(model, pc);
  const fT = evalOpts.transitionFactor ?? 1;
  const trEst = fT === 1 ? trEst0 : { ...trEst0, frontWh: trEst0.frontWh * fT, backWh: trEst0.backWh * fT, totalWh: trEst0.totalWh * fT };
  const he = pc.points[0]?.feasible ? hoverEfficiency(model, ctx, pc.points[0]) : null;
  const cruiseV = model.control?.cruiseSpeed ?? 17;
  // extra hover (registry ops.extraHover): charged like a transition energy (deducted before cruise) and to the mission
  const eHov = (evalOpts.extraHoverS ?? 0) > 0 && isFin(pc.pHover) ? (pc.pHover * evalOpts.extraHoverS) / 3600 : 0;
  const eTr = (isFin(trEst.totalWh) ? trEst.totalWh : 0) + eHov;
  const es = enduranceStudy(model, env, { temps: [tField, ...temps], cruiseV, ctx, pHover: pc.pHover ?? undefined, pCruise: pc.pCruise ?? undefined, transitionEnergyWh: eTr });
  const nom = es.nominal;
  const m = {
    mtow: model.mass,
    hoverPowerW: fin(pc.pHover), cruisePowerW: fin(pc.pCruise), vStall: fin(pc.vStall),
    tw: fin(tw.tw), twBalanced: fin(tw.twBalanced), twCold: fin(twT[0].tw), twHot: fin(twT[1].tw),
    transitionEnergyWh: fin(trEst.totalWh),
    enduranceMin: nom.feasible ? nom.cruiseMinutes : 0,
    availableWh: fin(nom.availableWh),
  };
  const all = [tw.tw, ...twT.map((x) => x.tw)].filter(isFin);
  m.twWorst = all.length ? Math.min(...all) : null;
  m.twBalancedWorst = isFin(tw.twBalanced) && tw.tw > 0 && m.twWorst != null ? (tw.twBalanced * m.twWorst) / tw.tw : null;
  // −10 °C: isothermal and cold-soaked (pack self-heating) endurance; optional intrinsic-capacity scale
  const sC = evalOpts.coldCapacityScale ?? 1;
  const modelCold = sC === 1 || !model.battery ? model : { ...model, battery: { ...model.battery, cellAh: model.battery.cellAh * sC } };
  const c = es.cases.find((x) => x.tempC === REQ.coldC);
  const pHref = pc.pHover;
  const trAt = (cc) => (isFin(cc?.hoverPowerW) && pHref > 0 ? (eTr * cc.hoverPowerW) / pHref : eTr);
  let cIso = c;
  if (modelCold !== model && c) cIso = enduranceEstimate(modelCold, { ...env, tempC: REQ.coldC }, { cruiseV, transitionEnergyWh: trAt(c), pHover: c.hoverPowerW, pCruise: c.cruisePowerW ?? undefined });
  m.enduranceIsoColdMin = cIso && cIso.feasible ? cIso.cruiseMinutes : 0;
  m.enduranceColdMin = null;
  if (model.battery && c) {
    const cs = coldEnduranceStudy(modelCold, env, { tempC: REQ.coldC, prewarmC: REQ.prewarmC, cruiseV, pHover: c.hoverPowerW, pCruise: c.cruisePowerW, transitionEnergyWh: trAt(c) });
    m.enduranceColdMin = cs.soaked && cs.soaked.feasible ? cs.soaked.cruiseMinutes : 0;
  }
  const me = missionEnergy(model, { pHover: pc.pHover, pCruise: pc.pCruise, cruiseV, hoverEff: he, transition: trEst, flown: null, availableWh: nom.availableWh });
  m.missionEnergyWh = fin(isFin(me.totalWh) ? me.totalWh + eHov : me.totalWh);
  m.extraHoverWh = eHov;
  m.batteryMarginPct = fin(me.batteryMarginPct);
  const reasons = [];
  if (!isFin(m.hoverPowerW)) reasons.push('no hover trim');
  if (!isFin(m.cruisePowerW)) reasons.push('no cruise trim');
  if (!nom.feasible) reasons.push(`endurance: ${nom.reason || 'infeasible'}`);
  if (!isFin(m.missionEnergyWh)) reasons.push('mission energy unavailable');
  return { feasible: reasons.length === 0, reason: reasons.join('; ') || null, metrics: m };
}
function fin(v) { return isFin(v) ? v : null; }

/** Evaluate one design in one draw (u = null: the unperturbed model). Never throws: failures are infeasible draws. */
export function evaluateDraw(plan, designId, u, evalExtra = {}) {
  const ctx = plan.designs.find((d) => d.id === designId);
  const vals = u ? drawValues(plan, ctx, u) : null;
  try {
    const { model, evalOpts } = applyValues(plan, ctx, vals);
    const r = evaluateModel(model, plan.env, { ...evalExtra, ...evalOpts });
    return { design: designId, ...r };
  } catch (err) {
    return { design: designId, feasible: false, reason: `error: ${err && err.message ? err.message : String(err)}`, metrics: {} };
  }
}

// ================================================================================================ cruise drag budget (F17)

const BODY_SOURCE = {
  fuselage: 'builder: C_f·FF·S_wet ×1.10 (fully turbulent flat-plate C_f, Raymer eq. 12.31 FF); broadside 0.7·projected area',
  boom: 'builder: C_f·1.1·πdL ×1.10 + 0.0001 m² axial (fully turbulent C_f), 1.1·dL across (sub-critical cylinder; pylons faired: 0.1·dL)',
  nacelle: 'builder: running-motor nacelle 0.35·A_motor + 0.0003 m² axial, 0.002 + 0.4·A_motor across (estimate)',
  hub: 'builder: stopped-rotor motor hub 0.0012 m² axial (estimate)',
  gear: 'builder default skids 0.0025 m² axial (or preset gear.CdA)',
  misc: 'builder: antennas, payload window, cooling 0.0015 m² axial (estimate)',
  shaft: 'builder (placement E5): faired cross-shaft, x = fairingCdA, z = 1.2·chord·L (stand-in estimate)',
  other: 'builder',
};
const BODY_REG = { fuselage: ['drag.buildup', 'drag.fuselageShape', 'drag.podExcrescence (x only)'], boom: ['drag.buildup', 'drag.booms', 'drag.interferenceQ'], nacelle: ['drag.buildup', 'drag.nacelles', 'drag.interferenceQ'], gear: ['drag.buildup', 'drag.gear'], misc: ['drag.buildup', 'drag.misc', 'drag.miscDesign'], shaft: ['drag.buildup', 'placement.standInDrag'], other: ['drag.buildup'] };

/** Sample quantiles of a function of independent registry draws (u → value), seeded. */
function mcRange(f, nDims, n = 4000, seed = 17) {
  const rng = createRng(seed);
  const vals = new Float64Array(n);
  const u = new Float64Array(nDims);
  for (let i = 0; i < n; i++) { for (let k = 0; k < nDims; k++) u[k] = rng.next(); vals[i] = f(u); }
  const s = Array.from(vals).sort((a, b) => a - b);
  return { p5: quantileSorted(s, 0.05), p50: quantileSorted(s, 0.5), p95: quantileSorted(s, 0.95) };
}

/**
 * Cruise power budget of one design at its design speed (audit F17): every drag component's CdA (body axes), its
 * equivalent CdA in the trimmed flow (drag along the free stream / q∞, local rotor wash included), drag power D·V,
 * bus-equivalent power (D·V·(P_bus − P_av)/ΣF_rotor·v: the trim's rotor and motor/ESC losses allocated in proportion
 * to drag power, so the components sum to P_bus), a REMOVAL A/B re-trim (component deleted, ΔP_bus = marginal cost,
 * bodies and stopped/folded rotors), and the registry's 5–95 % range of the bus-equivalent power (Monte Carlo of the
 * registry factors that act on that component). Also: wing/tail split into profile (Σ q c_d0 S per strip) and
 * lift-dependent drag, running-rotor losses, motor/ESC losses, avionics.
 *   params: preset params; env; opts: { V, ctx (prepareDesign result), removal = true }
 * Returns { id, V, rho, q, PbusW, etaChain, busPerDragW, wPerCm2, rows[], totals, closureW }.
 */
export function cruiseDragBudget(params, env = {}, opts = {}) {
  const dctx = opts.ctx || prepareDesign(params, env);
  const model = buildVehicle(params);
  const tctx = makeTrimContext(model, env);
  const V = opts.V ?? model.control?.cruiseSpeed ?? 17;
  const tr = fwTrim(tctx, V);
  if (!tr || !tr.feasible) return { id: params.id, feasible: false, V };
  const bd = trimEnergyBreakdown(tctx, tr);
  const { ev, state: tst } = evaluateTrim(tctx, tr);
  const v = ev.airVelBody, Vm = Math.hypot(v[0], v[1], v[2]);
  const u = v.map((x) => x / Vm);
  const rho = tctx.rho, q = 0.5 * rho * Vm * Vm;
  const avW = bd.avionicsW, PbusW = bd.PbusW;
  // running props deliver the drag power of the whole airframe INCLUDING the stopped/folded rotors (which
  // trimEnergyBreakdown books as negative rotor useful power): drag power total = Σ_running F·v
  const running = model.rotors.map((r) => r.fwMode !== 'off');
  const runUseful = bd.rotors.reduce((a, r, i) => a + (running[i] ? r.usefulW : 0), 0);
  const runLoss = bd.rotors.reduce((a, r, i) => a + (running[i] ? r.lossW : 0), 0);
  const runPmech = bd.rotors.reduce((a, r, i) => a + (running[i] ? r.PmechW : 0), 0);
  const dragPowerTotal = runUseful;
  const busPerDragW = (PbusW - avW) / dragPowerTotal;
  const rows = [];
  const retrim = (mutate) => {
    if (opts.removal === false) return null;
    const m = buildVehicle(params);
    mutate(m);
    const t = fwTrim(makeTrimContext(m, env), V);
    return t && t.feasible ? t.Pbus - PbusW : null;
  };
  const washAt = (p, sel, owner) => rotorWashVelocity(ev.rotorStates, p, resolveWashSelector(sel, model.rotors, owner));
  const regDist = (id, key = null) => { const e = REGISTRY.find((x) => x.id === id) || PLACEMENT_REGISTRY.find((x) => x.id === id); if (!e) return null; return typeof e.dist === 'function' ? e.dist(dctx, key) : e.dist; };
  // ---- bodies
  model.bodies.forEach((b, i) => {
    const kind = bodyKind(b);
    // same pose and local-axis drag law as the plant (aero.bodyDragForces, audit F05): a body attached to a tilt
    // assembly is moved and turned with the trim servo position; its CdA is in its own (δ = 0 pose) axes
    const ps = bodyPose(b, tst.servo);
    let Vx = v[0], Vy = v[1], Vz = v[2];
    if (b.washFrom !== 'none') { const w = washAt(ps.pos, b.washFrom, b); if (w) { Vx -= w[0]; Vy -= w[1]; Vz -= w[2]; } }
    const Vn = Math.hypot(Vx, Vy, Vz);
    const R = ps.R;   // local → body; local components a_l = Rᵀ a_b (identity when not tilted)
    const loc = (a) => (R ? [R[0] * a[0] + R[3] * a[1] + R[6] * a[2], R[1] * a[0] + R[4] * a[1] + R[7] * a[2], R[2] * a[0] + R[5] * a[1] + R[8] * a[2]] : a);
    const vl = loc([Vx, Vy, Vz]), ul = loc(u);
    const Dk = vl.map((vk, k) => 0.5 * rho * Vn * b.CdA[k] * vk * ul[k]);   // drag along the free stream per local axis
    const D = Dk[0] + Dk[1] + Dk[2];
    const P = D * Vm * busPerDragW;
    const dists = BODY_REG[kind].map((id) => regDist(id.split(' ')[0]));
    const range = mcRange((uu) => {
      let mAll = 1, mX = 1;
      BODY_REG[kind].forEach((id, k) => { const val = dists[k].inv(uu[k]); if (id.includes('(x only)')) mX *= val; else mAll *= val; });
      return (Dk[0] * mX + Dk[1] + Dk[2]) * mAll * Vm * busPerDragW;
    }, dists.length, 4000, 17 + i);
    rows.push({
      group: 'body', kind, name: b.name, CdA: b.CdA.slice(), CdAeq: D / q, dragN: D, dragPowerW: D * Vm, busW: P,
      removalW: retrim((m) => { m.bodies[i].CdA = [0, 0, 0]; }), range, registry: BODY_REG[kind], source: (b.name || '').startsWith('hub') ? BODY_SOURCE.hub : BODY_SOURCE[kind],
    });
  });
  // ---- stopped / folded rotors
  model.rotors.forEach((r, i) => {
    const rs = ev.rotors[i];
    if (!(r.fwMode === 'off')) return;
    const F = rs.F, D = -(F[0] * u[0] + F[1] * u[1] + F[2] * u[2]);
    const P = D * Vm * busPerDragW;
    const folded = !!r.fold;
    const ids = folded ? ['rotor.foldedCdA'] : ['rotor.stoppedModel', 'rotor.stoppedIndexing'];
    const dists = ids.map((id) => regDist(id));
    const range = mcRange((uu) => dists.reduce((a, d, k) => a * d.inv(uu[k]), 1) * P, dists.length, 4000, 101 + i);
    const n = model.rotors.length;
    rows.push({
      group: 'rotor', kind: folded ? 'folded rotor' : 'stopped rotor', name: `${folded ? 'folded' : 'stopped'} ${r.name}`, CdA: null, CdAeq: D / q, dragN: D, dragPowerW: D * Vm, busW: P,
      liftN: -F[2],   // body −z force (lift of the stopped blades at the trim attitude)
      removalW: retrim((m) => { const acc = { kH: new Float64Array(n).fill(1), kC: new Float64Array(n).fill(1), stopped: new Float64Array(n).fill(1), folded: new Float64Array(n).fill(1) }; if (folded) acc.folded[i] = 1e-9; else acc.stopped[i] = 1e-9; commitRotorFactors(m, acc); }),
      range, registry: ids,
      source: folded ? 'rotor.js: folded blades lying streamwise, chord-based flat plate (foldedBladeCdA)' : 'rotor.js: stopped-blade strip model, random parking azimuth (kIp ⟨|sinψ|³⟩)',
    });
  });
  // ---- lifting surfaces: profile vs lift-dependent split of each group's drag power (strip-local decomposition)
  const groups = {};
  const afName = (grp) => (grp === 'wing' ? dctx.params.wing?.airfoil?.name : grp === 'rearwing' ? dctx.params.rearWing?.airfoil?.name ?? dctx.params.wing?.airfoil?.name : dctx.params.tail?.airfoil?.name);
  ev.surfaces.forEach((s, k) => {
    const surf = model.surfaces[k];
    const g = groups[s.group] || (groups[s.group] = { dragW: 0, prof: 0, tot: 0, area: 0, airfoil: surf.airfoil?.name ?? afName(s.group), e: surf.e, AR: surf.AR, cd0: surf.airfoil?.cd0 });
    g.dragW += -(s.F[0] * v[0] + s.F[1] * v[1] + s.F[2] * v[2]);
    (s.strips || []).forEach((d, j) => { const a = surf.strips[j].area; g.area += a; g.prof += d.q * a * (surf.airfoil?.cd0 || 0); g.tot += d.q * a * d.CD; });
  });
  const wingKeyName = dctx.params.wing?.airfoil?.name;
  for (const [gname, g] of Object.entries(groups)) {
    const fp = g.tot > 0 ? Math.min(1, g.prof / g.tot) : 0;
    const Pprof = g.dragW * fp * busPerDragW, Pld = g.dragW * (1 - fp) * busPerDragW;
    const isWing = gname === 'wing';
    const afKey = g.airfoil;
    const dFin = regDist('aero.finish'), dAf = regDist('aero.airfoilCd0', afKey || '');
    rows.push({
      group: 'surface', kind: `${gname} profile`, name: `${gname} profile drag (c_d0 ${g.cd0})`, CdA: null, CdAeq: (g.dragW * fp) / Vm / q, dragN: (g.dragW * fp) / Vm, dragPowerW: g.dragW * fp, busW: Pprof,
      removalW: null, range: mcRange((uu) => dFin.inv(uu[0]) * dAf.inv(uu[1]) * Pprof, 2, 4000, 211), registry: ['aero.finish', 'aero.airfoilCd0'],
      source: `airfoil ${afKey} c_d0 (research 02); strip-local q incl. prop wash`,
    });
    const eDist = isWing ? regDist('wing.e', wingKeyName) : null;
    rows.push({
      group: 'surface', kind: `${gname} lift-dependent`, name: `${gname} lift-dependent drag (e ${g.e}, A ${g.AR?.toFixed(2)})`, CdA: null, CdAeq: (g.dragW * (1 - fp)) / Vm / q, dragN: (g.dragW * (1 - fp)) / Vm, dragPowerW: g.dragW * (1 - fp), busW: Pld,
      removalW: null, range: eDist ? mcRange((uu) => (g.e / eDist.inv(uu[0])) * Pld, 1, 4000, 307) : null, registry: eDist ? ['wing.e'] : [],
      source: isWing ? 'strip C_L²/(π e A) per strip with assumed e; lifting-line calibration in docs/verification/lifting-line.md' : 'strip C_L²/(π e A), e assumed (not in the registry: small)',
    });
  }
  // ---- propulsion and systems: absolute loss powers (lossW); in the bus-equivalent column they are already
  // allocated to the drag rows, so their busW is null (Σ busW over drag rows + avionics = P_bus)
  const dBc = regDist('prop.bemtCruise'), dTc = regDist('prop.typeCruise');
  rows.push({
    group: 'propulsion', kind: 'rotor losses', name: 'running-prop induced + profile loss (P_shaft − T·V)', CdA: null, CdAeq: null, dragN: null, dragPowerW: null, lossW: runLoss, busW: null,
    removalW: null, range: mcRange((uu) => runPmech * dBc.inv(uu[0]) * dTc.inv(uu[1]) - runUseful, 2, 4000, 401), rangeOf: 'lossW', registry: ['prop.bemtCruise', 'prop.typeCruise'],
    source: 'rotor.js BEMT tables (shaft power at the trim thrust); range: torque factor on the whole shaft power',
  });
  let elecRange = null;
  if (opts.removal !== false) {
    // registry corner bounds (not percentiles): R_m ×0.95 / I_0 ×0.7 / ESC 0.97 and R_m ×1.30 / I_0 ×1.5 / ESC 0.92
    const corner = (fR, fI, esc) => {
      const pp = clone(params);
      for (const [, r] of rotorGroups(pp)) { if (r.motor) r.motor = { ...r.motor, Rm: r.motor.Rm * fR, I0: r.motor.I0 * fI }; r.escEff = esc; }
      const m = buildVehicle(pp), c = makeTrimContext(m, env), t = fwTrim(c, V);
      if (!t || !t.feasible) return null;
      const b2 = trimEnergyBreakdown(c, t);
      return b2.elecLossW;
    };
    const lo = corner(0.95, 0.7, 0.97), hi = corner(1.30, 1.5, 0.92);
    elecRange = lo != null && hi != null ? { p5: lo, p50: bd.elecLossW, p95: hi, bounds: true } : null;
  }
  rows.push({
    group: 'propulsion', kind: 'motor/ESC losses', name: 'motor copper/no-load + ESC losses', CdA: null, CdAeq: null, dragN: null, dragPowerW: null, lossW: bd.elecLossW, busW: null,
    removalW: null, range: elecRange, rangeOf: 'lossW', registry: ['motor.Rm', 'motor.I0', 'esc.eff'], source: 'motor.js DC model (datasheet R_m, I_0), ESC η 0.95; range = registry corner bounds (re-trimmed)',
  });
  const dAv = regDist('avionics.power');
  rows.push({
    group: 'systems', kind: 'avionics', name: 'avionics + payload', CdA: null, CdAeq: null, dragN: null, dragPowerW: null, lossW: avW, busW: avW,
    removalW: null, range: { p5: dAv.inv(0.05), p50: dAv.inv(0.5), p95: dAv.inv(0.95) }, rangeOf: 'busW', registry: ['avionics.power'], source: 'research 01 §6 avionics budget',
  });
  const dragRows = rows.filter((r) => r.dragPowerW != null);
  const sumDragPower = dragRows.reduce((a, r) => a + r.dragPowerW, 0);
  const parasiteCdA = rows.filter((r) => r.group === 'body' || r.group === 'rotor').reduce((a, r) => a + r.CdAeq, 0);
  // marginal cost of equivalent drag area: +10 cm² of axial CdA on the misc body (at the fuselage), re-trimmed
  let marginalWPerCm2 = null;
  if (opts.removal !== false) {
    const k = model.bodies.findIndex((b) => bodyKind(b) === 'misc');
    const dP = retrim((m) => { const b = m.bodies[k >= 0 ? k : 0]; b.CdA = [b.CdA[0] + 0.001, b.CdA[1], b.CdA[2]]; });
    marginalWPerCm2 = dP != null ? dP / 10 : null;
  }
  return {
    id: params.id, feasible: true, V, Vair: Vm, rho, q, PbusW, avionicsW: avW, elecLossW: bd.elecLossW, runningRotorLossW: runLoss, runningPmechW: runPmech,
    dragPowerW: dragPowerTotal, etaChain: dragPowerTotal / (PbusW - avW), busPerDragW, wPerCm2Average: (q * Vm * busPerDragW) / 1e4, marginalWPerCm2,
    alphaDeg: (tr.alphaWing ?? NaN) * (180 / Math.PI), wingLiftShare: bd.wingLiftShare,
    rows, totals: { dragPowerW: sumDragPower, parasiteCdAeq: parasiteCdA, totalCdAeq: sumDragPower / Vm / q, busFromDragW: sumDragPower * busPerDragW },
    closureW: sumDragPower - dragPowerTotal,
    closurePbusW: sumDragPower + runLoss + bd.elecLossW + avW - PbusW,
  };
}

// ================================================================================================ statistics

/** Quantile (type 7, linear interpolation) of a SORTED array; ±Infinity entries allowed. */
export function quantileSorted(s, q) {
  if (!s.length) return null;
  const h = (s.length - 1) * q, lo = Math.floor(h), hi = Math.ceil(h);
  if (lo === hi || s[lo] === s[hi]) return s[lo];
  if (!isFin(s[lo]) || !isFin(s[hi])) return h - lo < 0.5 ? s[lo] : s[hi];
  return s[lo] + (h - lo) * (s[hi] - s[lo]);
}
export function quantiles(arr, qs = [0.05, 0.25, 0.5, 0.75, 0.95]) {
  const s = arr.filter((v) => v != null && !Number.isNaN(v)).slice().sort((a, b) => a - b);
  return Object.fromEntries(qs.map((q) => [`p${Math.round(q * 1000) / 10}`, quantileSorted(s, q)]));
}
/** Average ranks (1-based), ties shared. */
export function ranks(a) {
  const idx = a.map((v, i) => i).sort((i, j) => a[i] - a[j]);
  const r = new Float64Array(a.length);
  for (let k = 0; k < idx.length;) {
    let l = k;
    while (l + 1 < idx.length && a[idx[l + 1]] === a[idx[k]]) l++;
    const avg = (k + l) / 2 + 1;
    for (let t = k; t <= l; t++) r[idx[t]] = avg;
    k = l + 1;
  }
  return Array.from(r);
}
function pearson(x, y) {
  const n = x.length;
  let mx = 0, my = 0;
  for (let i = 0; i < n; i++) { mx += x[i]; my += y[i]; }
  mx /= n; my /= n;
  let sxy = 0, sxx = 0, syy = 0;
  for (let i = 0; i < n; i++) { const dx = x[i] - mx, dy = y[i] - my; sxy += dx * dy; sxx += dx * dx; syy += dy * dy; }
  return sxx > 0 && syy > 0 ? sxy / Math.sqrt(sxx * syy) : 0;
}
/** Spearman rank correlation. */
export function spearman(x, y) { return pearson(ranks(x), ranks(y)); }
/** Wilson score interval for a binomial proportion (z = 1.645 → 90 %). */
export function wilson(k, n, z = 1.645) {
  if (!n) return [null, null];
  const p = k / n, z2 = z * z, den = 1 + z2 / n;
  const c = (p + z2 / (2 * n)) / den, h = (z * Math.sqrt((p * (1 - p)) / n + z2 / (4 * n * n))) / den;
  return [Math.max(0, c - h), Math.min(1, c + h)];
}

/**
 * Standardized rank-regression coefficients of y on the columns of X (rank-transformed): { coef[], r2 }. The squared
 * coefficients approximate each input's share of the rank variance when the inputs are independent (LHS) and R² is
 * high. Returns null when there are fewer than 2·(p + 1) samples.
 */
export function rankRegression(X, y) {
  const n = y.length, p = X.length;
  if (n < 2 * (p + 1)) return null;
  const z = (a) => { const r = ranks(a); const m = r.reduce((s, v) => s + v, 0) / n; const sd = Math.sqrt(r.reduce((s, v) => s + (v - m) ** 2, 0) / n) || 1; return r.map((v) => (v - m) / sd); };
  const Z = X.map(z), yz = z(y);
  const A = Array.from({ length: p }, () => new Array(p).fill(0)), b = new Array(p).fill(0);
  for (let i = 0; i < p; i++) {
    for (let j = i; j < p; j++) { let s = 0; for (let k = 0; k < n; k++) s += Z[i][k] * Z[j][k]; A[i][j] = A[j][i] = s; }
    let s = 0; for (let k = 0; k < n; k++) s += Z[i][k] * yz[k]; b[i] = s;
  }
  for (let i = 0; i < p; i++) A[i][i] += 1e-9 * n;
  const coef = solveLinear(A, b);
  if (!coef || coef.some((v) => !isFin(v))) return null;
  let ssr = 0;
  for (let k = 0; k < n; k++) { let f = 0; for (let i = 0; i < p; i++) f += coef[i] * Z[i][k]; ssr += (yz[k] - f) ** 2; }
  return { coef: Array.from(coef), r2: 1 - ssr / n };
}

/** Metric definitions: direction (lower = better or higher = better) and the value of an infeasible draw. */
export const METRICS = Object.freeze({
  missionEnergyWh: { label: 'Reference-mission energy', unit: 'Wh', better: 'lower', infeasible: Infinity },
  enduranceMin: { label: 'Endurance 15 °C (SKY3-001)', unit: 'min', better: 'higher', infeasible: 0 },
  enduranceColdMin: { label: 'Endurance −10 °C cold-soaked', unit: 'min', better: 'higher', infeasible: 0 },
  enduranceIsoColdMin: { label: 'Endurance −10 °C isothermal', unit: 'min', better: 'higher', infeasible: 0 },
  cruisePowerW: { label: 'Cruise power (design speed)', unit: 'W', better: 'lower', infeasible: Infinity },
  hoverPowerW: { label: 'Hover power', unit: 'W', better: 'lower', infeasible: Infinity },
  tw: { label: 'Static T/W (15 °C)', unit: '', better: 'higher', infeasible: 0 },
  twBalanced: { label: 'Moment-balanced T/W (15 °C)', unit: '', better: 'higher', infeasible: 0 },
  twBalancedWorst: { label: 'Moment-balanced T/W, worst corner', unit: '', better: 'higher', infeasible: 0 },
  vStall: { label: 'Stall speed', unit: 'm/s', better: 'lower', infeasible: Infinity },
  mtow: { label: 'MTOW', unit: 'kg', better: 'lower', infeasible: Infinity },
});
export const PAIRS = Object.freeze([['quadplane', 'tilt-2p2'], ['tailsitter-quad', 'tilt-2p2'], ['tailsitter-quad', 'quadplane']]);

const valueOf = (res, key) => {
  const def = METRICS[key];
  const v = res?.metrics?.[key];
  if (key === 'tw' || key === 'twBalanced' || key === 'twBalancedWorst' || key === 'mtow' || key === 'hoverPowerW' || key === 'vStall') return isFin(v) ? v : def.infeasible;
  if (!res?.feasible) return def.infeasible;
  return isFin(v) ? v : def.infeasible;
};

/**
 * Decision statistics from evaluated draws.
 *   draws: [{ i, u (Float64Array or array), results: { designId: evaluateDraw result } }]
 *   nominal: { designId: evaluateDraw result } (unperturbed), opts: { level = 0.90, topK = 8 }
 */
export function summarize(plan, draws, nominal = {}, opts = {}) {
  const level = opts.level ?? 0.9, a = (1 - level) / 2, topK = opts.topK ?? 8;
  const ids = plan.ids, N = draws.length;
  const keys = Object.keys(METRICS);
  const perDesign = {};
  for (const id of ids) {
    const res = draws.map((d) => d.results[id]);
    const infeasible = res.filter((r) => !r?.feasible);
    const reasons = {};
    for (const r of infeasible) reasons[r?.reason || 'unknown'] = (reasons[r?.reason || 'unknown'] || 0) + 1;
    const stats = {};
    for (const k of keys) {
      const vals = res.map((r) => valueOf(r, k));
      const fv = vals.filter(isFin);
      const mean = fv.length ? fv.reduce((s, v) => s + v, 0) / fv.length : null;
      const sd = fv.length > 1 ? Math.sqrt(fv.reduce((s, v) => s + (v - mean) ** 2, 0) / (fv.length - 1)) : null;
      stats[k] = { nominal: fin(nominal[id]?.metrics?.[k]), mean, sd, ...quantiles(vals, [a, 0.05, 0.25, 0.5, 0.75, 0.95, 1 - a]) };
    }
    const n001 = res.filter((r) => r?.feasible && r.metrics.enduranceMin >= REQ.enduranceMin).length;
    const n001c = res.filter((r) => r?.feasible && r.metrics.enduranceColdMin >= REQ.enduranceMin).length;
    const n009 = res.filter((r) => isFin(r?.metrics?.tw) && r.metrics.tw >= REQ.tw).length;
    const n009w = res.filter((r) => isFin(r?.metrics?.twWorst) && r.metrics.twWorst >= REQ.tw).length;
    const n008 = res.filter((r) => isFin(r?.metrics?.twBalancedWorst) && r.metrics.twBalancedWorst >= REQ.twBalancedMin).length;
    const pr = (k) => ({ p: N ? k / N : null, ci90: wilson(k, N) });
    perDesign[id] = {
      infeasible: infeasible.length, infeasibleReasons: reasons, stats,
      requirements: {
        'SKY3-001 endurance ≥ 45 min (15 °C)': pr(n001), 'SKY3-001 at −10 °C cold-soaked (context)': pr(n001c),
        'SKY3-009a static T/W ≥ 1.8 (15 °C)': pr(n009), 'SKY3-009a static T/W ≥ 1.8 (worst corner)': pr(n009w),
        'SKY3-008 balanced T/W ≥ 1.3 (worst corner)': pr(n008),
      },
    };
  }
  // P(rank 1)
  const rank1 = {};
  for (const k of ['missionEnergyWh', 'enduranceMin', 'enduranceColdMin', 'cruisePowerW', 'hoverPowerW']) {
    const lower = METRICS[k].better === 'lower';
    const wins = Object.fromEntries(ids.map((id) => [id, 0]));
    for (const d of draws) {
      let best = null, bv = lower ? Infinity : -Infinity;
      for (const id of ids) { const v = valueOf(d.results[id], k); if (lower ? v < bv : v > bv) { bv = v; best = id; } }
      if (best && isFin(bv) && !(k.startsWith('endurance') && bv <= 0)) wins[best]++;
    }
    rank1[k] = Object.fromEntries(ids.map((id) => [id, { p: N ? wins[id] / N : null, ci90: wilson(wins[id], N) }]));
  }
  // pairwise differences
  const pairs = [];
  const pairList = (opts.pairs || PAIRS).filter(([x, y]) => ids.includes(x) && ids.includes(y));
  for (const [A, B] of pairList) {
    const rel = plan.dims.map((dm, k) => ({ dm, k })).filter(({ dm }) => dm.designs.includes(A) || dm.designs.includes(B));
    const out = { a: A, b: B, label: `${A} − ${B}`, metrics: {} };
    for (const k of opts.pairMetrics || ['missionEnergyWh', 'enduranceMin', 'enduranceColdMin', 'cruisePowerW', 'hoverPowerW', 'tw', 'twBalancedWorst', 'vStall', 'mtow']) {
      const diffs = [], us = [];
      let both = 0;
      for (const d of draws) {
        const va = valueOf(d.results[A], k), vb = valueOf(d.results[B], k);
        if (!isFin(va) && !isFin(vb)) { both++; continue; }
        const df = va - vb;
        diffs.push(df);
        us.push(d.u);
      }
      const s = diffs.slice().sort((x, y) => x - y);
      const lo = quantileSorted(s, a), hi = quantileSorted(s, 1 - a);
      const lo95 = quantileSorted(s, 0.025), hi95 = quantileSorted(s, 0.975);
      const nPos = diffs.filter((v) => v > 0).length;
      const lower = METRICS[k].better === 'lower';
      let verdict = 'inconclusive';
      if (lo > 0) verdict = lower ? `${B} better` : `${A} better`;
      else if (hi < 0) verdict = lower ? `${A} better` : `${B} better`;
      const nominalDiff = isFin(nominal[A]?.metrics?.[k]) && isFin(nominal[B]?.metrics?.[k]) ? nominal[A].metrics[k] - nominal[B].metrics[k] : null;
      const fd = diffs.filter(isFin);
      const mean = fd.length ? fd.reduce((x, y) => x + y, 0) / fd.length : null;
      // attribution: Spearman per dimension and rank regression on the dimensions that matter to this pair
      const finIdx = diffs.map((v, i) => i).filter((i) => isFin(diffs[i]));
      const yv = finIdx.map((i) => diffs[i]);
      let attribution = [];
      let r2 = null;
      if (yv.length >= 10 && new Set(yv.map((v) => v.toPrecision(10))).size > 2) {
        const cols = rel.map(({ k: kk }) => finIdx.map((i) => us[i][kk]));
        const rho = cols.map((c) => spearman(c, yv));
        const rr = rankRegression(cols, yv);
        r2 = rr ? rr.r2 : null;
        attribution = rel.map(({ dm }, j) => ({ dim: dm.id, entry: dm.entry, key: dm.key, rho: rho[j], srrc: rr ? rr.coef[j] : null, share: rr ? rr.coef[j] * rr.coef[j] : rho[j] * rho[j] }))
          .sort((x, y) => Math.abs(y.share) - Math.abs(x.share)).slice(0, topK);
      }
      out.metrics[k] = {
        n: diffs.length, bothInfeasible: both, nominal: nominalDiff, mean, median: quantileSorted(s, 0.5),
        interval: [lo, hi], level, interval95: [lo95, hi95], pPositive: diffs.length ? nPos / diffs.length : null, pPositiveCi90: wilson(nPos, diffs.length),
        verdict, r2, attribution,
      };
    }
    pairs.push(out);
  }
  return { N, designs: ids, perDesign, rank1, pairs, dims: plan.dims.map((d) => ({ id: d.id, entry: d.entry, key: d.key, designs: d.designs })) };
}

/** Registry as plain data (docs / JSON): one row per entry with the distribution text per design / component. */
export function registryTable(plan) {
  return plan.registry.map((e) => {
    const dists = [];
    for (const ctx of plan.designs) {
      if (e.applies && !e.applies(ctx)) continue;
      if (e.scope === 'component') for (const key of new Set(e.keys(ctx))) dists.push({ design: ctx.id, key, dist: (typeof e.dist === 'function' ? e.dist(ctx, key) : e.dist).text });
      else dists.push({ design: ctx.id, key: e.scope === 'shared' ? 'shared' : e.scope === 'design' && plan.designKey ? plan.designKey(ctx) : ctx.id, dist: (typeof e.dist === 'function' ? e.dist(ctx, null) : e.dist).text });
    }
    const uniq = [];
    for (const d of dists) if (!uniq.some((x) => x.key === d.key && x.dist === d.dist)) uniq.push(d);
    return {
      id: e.id, label: e.label, category: e.category, scope: e.scope, stage: e.stage, nominal: e.nominal, correlation: e.correlation,
      justification: e.justification, provenance: e.provenance, affects: e.affects, distributions: uniq,
    };
  });
}
