// Design-comparison campaign: tilt-2p2 (MAIN) vs quadplane vs tailsitter-quad over a wide grid of aircraft variants,
// mission plans and environments. Pure module (no fs / process: SPEC); scripts/campaign.js is the CLI, worker pool and
// resumable cache. docs/campaign/README.md is the method document (metrics, criteria and tie rules were fixed there
// BEFORE any campaign result was looked at).
//
//   SCENARIO REGISTRY   GROUPS (G1 … G13): id, title, the question it answers, method, grid, metrics, and
//                       expand(ctx) → run specs, aggregate(ctx) → summary rows + derived tables.
//   VARIANT BUILDERS    applyVariant(params, { payloadKg, emptyGrowth, batteryP, scale, spanDelta }) → { params, info }
//   RUN SPECS           makeRun({...}) → plain, structured-clone-safe spec with a stable cache key (runKey)
//   EXECUTORS           executeRun(spec, deps) → { metrics, outcome } — trim methods (evaluatePreset & co.) and flown
//                       missions (Simulator); deps.evaluateRun = scripts/validate.js evaluateRun (pass/fail, same LIMITS)
//   STATISTICS          wilson(), decideRate() (robustness: win only if 95 % Wilson intervals do not overlap),
//                       decideEnergy() (energy/power: win only if > 3 % better), decideContinuous() (hold error, altitude
//                       loss: win only if > 25 % better AND the seed spreads do not overlap), decideEnvelope()
//   COMPOSED ENERGY     composePlanEnergy(): mission-plan energy from per-design flown segment energies (take-off, hover
//                       power, front transition to steady cruise, back transition, station capture, landing) and trimmed
//                       cruise / loiter power, item by item over buildMission's plan; verified against full flown plans.
//
// Every design flies at its own design cruise speed (tailsitter 18 m/s, others 17 m/s) unless the group varies speed.
// Off-design variants keep each design's own motors and props. Nothing is tuned per design.
//
// campaign-3 (re-run on the audited physics, docs/campaign-updated/README.md):
//   SCORING (lead decision D-G1)  every flown run records its result status, missionPass, operational-limit violations and VRS
//                       exposure; success = the row's criterion (mission criteria, hold < 2 m, safe landing) AND no operational-
//                       limit violation AND no numerical / solver failure; a run whose only problem is a rotor-model-domain
//                       flag (DOMAIN-only) is scored on its criterion, and every decision is re-taken with those runs counted
//                       as failures: a row whose verdict changes reads "not established (model domain)" and is not counted.
//   NEW GROUPS          G14 servo faults, G15 model-form sensitivity (not scored), G16 low-charge cold-soaked landing,
//                       G17 reported margins (not scored); G11 adds paired Latin-hypercube joint plant draws from the
//                       uncertainty registry; G8 / G9 seeds 3 → 6 and 2 → 4 (appended; common random numbers).
//   UNCERTAINTY         attachUncertainty(): the uncertainty study's paired interval and P(rank 1) next to every energy /
//                       endurance row (docs/uncertainty/results.json; the 3 % tie floor stays the decision rule).

import { G0 } from '../core/math.js';
import { getPreset } from '../vehicle/presets.js';
import { buildVehicle } from '../vehicle/builder.js';
import { createBattery } from '../physics/battery.js';
import { Simulator, scoreRun, statusCounts } from '../sim/simulator.js';
import { createPhysics } from '../physics/model.js';
import { buildMission, estimateMissionTime } from '../sim/mission.js';
import { makeTrimContext, trimHover, fwTrim } from './trim.js';
import {
  powerCurve, enduranceEstimate, enduranceBudget, enduranceThermal, coldEnduranceStudy, transitionEnergyEstimate, packThermalModel,
} from './performance.js';
import { evaluatePreset, MISSION_SENSORS } from './tradestudy.js';
import { checkRequirements } from './requirements.js';
import { makePlan, latinHypercube, drawValues, applyValues, REGISTRY as UNC_REGISTRY } from './uncertainty.js';
import { designAuthority } from './authority.js';

// ------------------------------------------------------------------------------------------------ constants
/** Bump when the run executors / metric extraction change (part of every cache key, with the simulator source hash). */
export const CAMPAIGN_VERSION = 'campaign-3';
export const DESIGNS = Object.freeze(['tilt-2p2', 'quadplane', 'tailsitter-quad']);
export const DESIGN_SHORT = Object.freeze({ 'tilt-2p2': 'tilt-2p2', quadplane: 'quadplane', 'tailsitter-quad': 'tailsitter' });
export const DEFAULT_SEEDS = Object.freeze([0, 5, 9]);
/**
 * campaign-3 seed extensions (appended; the first seeds are the campaign-2 ones, so every previously scored cell keeps its
 * runs). New offsets avoid validate.js's robustness seeds (0/5/9/13), the probe's fresh seeds (17/23) and any collision of
 * the per-direction wind seeds (base + offset, windEnv) with another direction's.
 */
export const G8_SEEDS = Object.freeze([0, 5, 9, 101, 211, 307]);
export const G9_SEEDS = Object.freeze([0, 5, 101, 401]);
export const OPS_WIND = 6.5;                 // m/s, normal-operations wind (team requirement)
/** Decision rules (fixed before the campaign was run; docs/campaign/README.md §Statistics). */
export const RULES = Object.freeze({
  wilsonZ: 1.96,             // 95 % Wilson score interval for pass rates
  energyTieFrac: 0.03,       // energy / power / endurance / range: win only if > 3 % better (model uncertainty 2–5 %)
  continuousTieFrac: 0.25,   // hold error, altitude loss, touchdown speed: > 25 % better AND seed spreads disjoint (pack ΔT uses the 3 % rule, README)
  envelopePass: 2 / 3,       // wind envelope: success ≥ 2/3 of the seeds in EVERY direction at every wind up to it
  holdLimitM: 2,             // SKY3-009 hover hold target (2 m)
  touchdownMs: 1.5,          // SKY3-020
  touchdownTiltDeg: 15,      // validate.js tip-over proxy (upright)
  verifyTolFrac: 0.02,       // composed vs flown plan energy: flagged above 2 %
});
/** Sensor option of the flown ENERGY missions (G5, G6): realistic without the pitot calibration error (as tradestudy). */
export const ENERGY_SENSORS = Object.freeze({ ...MISSION_SENSORS });

const fin = (x) => (typeof x === 'number' && Number.isFinite(x) ? x : null);
const r3 = (x) => (Number.isFinite(x) ? Math.round(x * 1000) / 1000 : x);
const clone = (o) => JSON.parse(JSON.stringify(o));

const designCache = new Map();
/** Design cruise speed (m/s) of a preset. */
export function designSpeed(id) { return nominalInfo(id).cruiseV; }
/** Nominal (preset) build facts of a design, cached: mass, CG, static margin, cruise speed, battery mass. */
export function nominalInfo(id) {
  if (!designCache.has(id)) {
    const p = getPreset(id);
    const m = buildVehicle(p);
    designCache.set(id, {
      id, mass: m.mass, cgX: m.cgDatum[0], cgZ: m.cgDatum[2], staticMargin: m.derived.staticMargin ?? m.derived.staticMarginEst ?? null,
      cruiseV: p.control?.cruiseSpeed ?? 17, payload: p.mass?.payload ?? 1.5, batteryP: p.battery?.P ?? null, batteryMass: m.derived.batteryMass, nRotors: m.rotors.length,
      vStallCtrl: m.derived.vStall ?? null, fwVsFloor: m.control?.fwVsFloor ?? 1.25, fwDiffThrust: m.control?.fwDiffThrust ?? p.control?.fwDiffThrust ?? null,
    });
  }
  return designCache.get(id);
}

/**
 * Lowest airspeed the design's own controller flies (src/control/controller.js fixed-wing outer loop: airspeed-setpoint
 * floor = fwVsFloor (1.25) × the builder's V_s × √n, at 15 °C sea level; its + 1.5 σ_V turbulence / sensor-noise term
 * — ≈ 0.3–0.5 m/s with the realistic sensors — is left out), rounded up to 0.1 m/s. In a level turn of radius R,
 * n = √(1 + (V²/(g R))²). The builder's V_s is the controller's (conservative) stall-speed parameter; the trim power
 * curve's V_s is lower, so a trim best-endurance / best-range speed can lie below what the autopilot will fly.
 */
export function controllerMinSpeed(design, R = null) {
  const nom = nominalInfo(design);
  if (!(nom.vStallCtrl > 0)) return null;
  const f = nom.fwVsFloor ?? 1.25;
  let V = f * nom.vStallCtrl;
  if (R > 0) for (let i = 0; i < 4; i++) V = f * nom.vStallCtrl * Math.sqrt(Math.sqrt(1 + ((V * V) / (G0 * R)) ** 2));
  return Math.ceil(V * 10 - 1e-9) / 10;
}

// ------------------------------------------------------------------------------------------------ variant builders
/** Length parameters scaled by k in a geometric airframe scale (datum frame; areas scale by k², see scaleAirframe). */
export const SCALE_LENGTH_PATHS = Object.freeze([
  'wing.span', 'wing.rootChord', 'wing.tipChord', 'wing.centerSpan', 'wing.x', 'wing.z',
  'tail.x', 'tail.z', 'tail.span', 'tail.finHeight', 'tail.finY', 'tail.finRootChord', 'tail.finTipChord', 'tail.finXRootLE',
  'fuselage.length', 'fuselage.width', 'fuselage.height', 'fuselage.xNose', 'fuselage.z',
  'booms.y', 'booms.z', 'tailBoom.z',
  'battery.x', 'battery.z', 'payload.x', 'payload.z', 'avionics.x', 'avionics.z',
  'gear.xFront', 'gear.xRear', 'gear.y', 'gear.yRear', 'gear.z', 'mass.extraX',
]);
export const SCALE_AREA_PATHS = Object.freeze(['tail.area', 'tail.finArea']);

function getPath(o, path) { return path.split('.').reduce((a, k) => (a == null ? undefined : a[k]), o); }
function setPath(o, path, v) {
  const ks = path.split('.');
  let a = o;
  for (let i = 0; i < ks.length - 1; i++) { if (a[ks[i]] == null) return false; a = a[ks[i]]; }
  a[ks[ks.length - 1]] = v;
  return true;
}

/**
 * Geometric airframe scale by k: wing span / chords / position, tail (lengths ×k, areas ×k²), fuselage length / width /
 * height / position, boom lateral position, every rotor hub position (x, y, z), gear contact geometry and the positions
 * (not the sizes) of battery, payload bay and avionics. NOT scaled: motors, props, tilt-pod pivot offset, tube diameters,
 * the payload bay / battery / avionics boxes, angles, airfoils, controller and transition parameters. Structural masses
 * follow from the builder's areal / linear densities (wing, tail, fuselage shell ∝ k², booms ∝ k).
 */
export function scaleAirframe(params, k) {
  const p = clone(params);
  const changed = [];
  for (const path of SCALE_LENGTH_PATHS) {
    const v = getPath(p, path);
    if (typeof v === 'number' && Number.isFinite(v) && v !== 0) { setPath(p, path, v * k); changed.push(path); }
  }
  for (const path of SCALE_AREA_PATHS) {
    const v = getPath(p, path);
    if (typeof v === 'number' && Number.isFinite(v) && v !== 0) { setPath(p, path, v * k * k); changed.push(path); }
  }
  for (const [g, r] of Object.entries(p.rotors || {})) {
    if (!r) continue;
    for (const ax of ['x', 'y', 'z']) if (typeof r[ax] === 'number' && r[ax] !== 0) { r[ax] *= k; changed.push(`rotors.${g}.${ax}`); }
  }
  if (p.gear) {
    for (const key of ['points', 'extra']) {
      if (Array.isArray(p.gear[key]) && p.gear[key].length) { p.gear[key] = p.gear[key].map((q) => q.map((x) => x * k)); changed.push(`gear.${key}`); }
    }
  }
  return { params: p, changed };
}

/** Airframe (empty) mass of a built model: MTOW − payload − battery (structure, propulsion, avionics, wiring). */
export function airframeMass(model) {
  const pay = model.params?.mass?.payload ?? 0;
  return model.mass - pay - (model.derived?.batteryMass ?? 0);
}

/**
 * Empty-mass growth g (0.10 = +10 %): extra structural mass placed at the nominal CG (x = the unmodified variant's CG,
 * builder ballast at the fuselage reference height), iterated so that the AIRFRAME mass (MTOW − payload − battery, incl.
 * the builder's wiring / misc fraction that grows with it) is exactly (1 + g) × nominal. A point mass at the CG adds no
 * inertia (slightly optimistic for control; documented).
 */
export function applyEmptyGrowth(params, g) {
  const p = clone(params);
  const m0 = buildVehicle(p);
  const e0 = airframeMass(m0), target = (1 + g) * e0;
  p.mass = { ...(p.mass || {}), extra: (p.mass?.extra || 0), extraX: m0.cgDatum[0] };
  let extra = g * e0;
  let m = m0;
  for (let it = 0; it < 6; it++) {
    p.mass.extra = Math.max(0, extra);
    m = buildVehicle(p);
    const err = target - airframeMass(m);
    if (Math.abs(err) < 1e-5) break;
    extra += err * 0.94;   // wiring + misc grow with the extra mass (f/(1 − f) ≈ 6 %)
  }
  return { params: p, info: { airframeKg0: e0, airframeKg: airframeMass(m), extraKg: p.mass.extra, extraX: p.mass.extraX, cgShiftX: m.cgDatum[0] - m0.cgDatum[0] } };
}

/** Canonical variant object (only non-default fields; key order fixed). */
export function canonicalVariant(v = {}) {
  const out = {};
  if (v.scale != null && Math.abs(v.scale - 1) > 1e-9) out.scale = r3(v.scale);
  if (v.spanDelta) out.spanDelta = r3(v.spanDelta);
  if (v.batteryP != null) out.batteryP = v.batteryP;
  if (v.payloadKg != null) out.payloadKg = r3(v.payloadKg);
  if (v.emptyGrowth) out.emptyGrowth = r3(v.emptyGrowth);
  return out;
}

/**
 * Apply a variant to preset params, in the order scale → span → battery → payload → empty-mass growth.
 * Returns { params, info: { changed[], growth? } }.
 */
export function applyVariant(params, variant = {}) {
  const v = canonicalVariant(variant);
  let p = clone(params);
  const info = { changed: [] };
  if (v.scale != null) { const s = scaleAirframe(p, v.scale); p = s.params; info.changed.push(...s.changed); }
  if (v.spanDelta) { p.wing.span += v.spanDelta; info.changed.push('wing.span'); }
  if (v.batteryP != null) { p.battery = { ...p.battery, P: v.batteryP }; info.changed.push('battery.P'); }
  if (v.payloadKg != null) { p.mass = { ...(p.mass || {}), payload: v.payloadKg }; info.changed.push('mass.payload'); }
  if (v.emptyGrowth) { const g = applyEmptyGrowth(p, v.emptyGrowth); p = g.params; info.growth = g.info; info.changed.push('mass.extra', 'mass.extraX'); }
  return { params: p, info };
}

export function variantLabel(v = {}) {
  const c = canonicalVariant(v), parts = [];
  if (c.scale != null) parts.push(`scale ×${c.scale}`);
  if (c.spanDelta) parts.push(`span ${c.spanDelta > 0 ? '+' : ''}${c.spanDelta} m`);
  if (c.batteryP != null) parts.push(`6S${c.batteryP}P`);
  if (c.payloadKg != null) parts.push(`payload ${c.payloadKg} kg`);
  if (c.emptyGrowth) parts.push(`empty +${Math.round(c.emptyGrowth * 100)} %`);
  return parts.join(', ') || 'nominal';
}

// ------------------------------------------------------------------------------------------------ environments
const TRANSITION_WIND_SEED = { 0: 11, 90: 12, 180: 13 };   // = scripts/validate.js wind0/90/180 (seed offset K added)
const HOVER_WIND_SEED = { 90: 3, 0: 4 };                    // = validate.js gust / gust0

/** Calm air (validate.js 'calm'): no wind, no turbulence. */
export function calmEnv(tempC = 15, elevation = 0) {
  return { tempC, elevation, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } };
}

/**
 * Mean wind FROM dirDeg (meteorological; heading 0 = north, so 0° is a head wind in cruise) with Dryden turbulence and
 * optional discrete gusts. Turbulence seed = per-direction base + seed offset s (validate.js convention for 0/90/180°);
 * the same seeds are used for every design (common random numbers).
 */
export function windEnv(speed, dirDeg, o = {}) {
  const { tempC = 15, elevation = 0, turbulence = 'auto', gusts = [], seed = 0, hover = false } = o;
  const base = hover ? (HOVER_WIND_SEED[dirDeg] ?? 30 + Math.round(dirDeg)) : (TRANSITION_WIND_SEED[dirDeg] ?? 20 + Math.round(dirDeg));
  return canonicalEnv({ tempC, elevation, wind: { meanSpeed: speed, meanDirDeg: dirDeg, turbulence, gusts, seed: base + seed } });
}

/** Canonical environment: still air with no turbulence and no gusts collapses to calmEnv (direction / seed irrelevant). */
export function canonicalEnv(env) {
  const e = clone(env);
  e.tempC = e.tempC ?? 15; e.elevation = e.elevation ?? 0;
  const w = e.wind || {};
  const gusts = (w.gusts || []).filter((g) => g && g.amplitude > 0);
  const turbOff = w.turbulence === 'none' || w.turbulence === 'auto' || w.turbulence === 0 || w.turbulence == null;
  if (!(w.meanSpeed > 0) && turbOff && !gusts.length) return calmEnv(e.tempC, e.elevation);
  e.wind = { meanSpeed: w.meanSpeed || 0, meanDirDeg: w.meanDirDeg || 0, turbulence: w.turbulence ?? 'auto', gusts, seed: w.seed };
  return e;
}

export function envLabel(env) {
  const w = env.wind || {};
  const parts = [];
  if (env.tempC !== 15) parts.push(`${env.tempC} °C`);
  if (env.elevation) parts.push(`${env.elevation} m elev.`);
  if (w.meanSpeed > 0) parts.push(`${w.meanSpeed} m/s from ${w.meanDirDeg}°`);
  if (w.turbulence && w.turbulence !== 'auto' && w.turbulence !== 'none') parts.push(`turb. ${w.turbulence}`);
  if (w.turbulence === 'none' && w.meanSpeed > 0) parts.push('no turb.');
  for (const g of w.gusts || []) parts.push(`gust ${g.amplitude} m/s`);
  return parts.join(', ') || 'calm';
}

// ------------------------------------------------------------------------------------------------ run specs & keys
/** JSON with object keys sorted recursively and numbers rounded to 1e-9 (stable cache keys). */
export function stableStringify(x) {
  if (x === undefined) return 'null';
  if (x === null || typeof x !== 'object') return typeof x === 'number' ? JSON.stringify(Number.isFinite(x) ? Math.round(x * 1e9) / 1e9 : null) : JSON.stringify(x);
  if (Array.isArray(x)) return `[${x.map(stableStringify).join(',')}]`;
  return `{${Object.keys(x).filter((k) => x[k] !== undefined).sort().map((k) => `${JSON.stringify(k)}:${stableStringify(x[k])}`).join(',')}}`;
}

/** 106-bit string hash (two cyrb53 lanes), hex. Not cryptographic; collision-safe for campaign-sized key sets. */
export function hashString(str) {
  const lane = (seed) => {
    let h1 = 0xdeadbeef ^ seed, h2 = 0x41c6ce57 ^ seed;
    for (let i = 0; i < str.length; i++) {
      const ch = str.charCodeAt(i);
      h1 = Math.imul(h1 ^ ch, 2654435761);
      h2 = Math.imul(h2 ^ ch, 1597334677);
    }
    h1 = Math.imul(h1 ^ (h1 >>> 16), 2246822507) ^ Math.imul(h2 ^ (h2 >>> 13), 3266489909);
    h2 = Math.imul(h2 ^ (h2 >>> 16), 2246822507) ^ Math.imul(h1 ^ (h1 >>> 13), 3266489909);
    return (4294967296 * (2097151 & h2) + (h1 >>> 0)).toString(16).padStart(14, '0');
  };
  return lane(0) + lane(0x9e3779b9);
}

/** The fields that determine a run's result (cache key input). Group / scenario / tags are NOT part of it. */
export function keyFields(spec) {
  return {
    design: spec.design, variant: canonicalVariant(spec.variant), method: spec.method, trim: spec.trim ?? null,
    env: spec.env ? canonicalEnv(spec.env) : null, mission: spec.mission ?? null, seed: spec.seed ?? 0,
    sensors: spec.sensors ?? null, faults: spec.faults?.length ? spec.faults : null, plant: spec.plant ?? null,
    maxTime: spec.maxTime ?? null, steady: !!spec.steady,
    // campaign-3: model-form switches (G15: params paths set before the build) and the initial battery state (G16); absent
    // (undefined, dropped by stableStringify) on every other run
    modelForm: spec.modelForm ?? undefined, initial: spec.initial ?? undefined,
  };
}
export function runKey(spec, versionTag = CAMPAIGN_VERSION) { return hashString(`${versionTag}|${stableStringify(keyFields(spec))}`); }

/**
 * Wall-clock cost of a run (s, one core) for ETA and longest-first scheduling. Calibrated on the audited physics (campaign-3
 * smoke run and the speed-up engineer's timing, one worker on this 4-core machine): flown = 0.6 s set-up + wall seconds per
 * simulated second of the design (tilt-2p2 ≈ 0.089, quadplane ≈ 0.066, tailsitter ≈ 0.065: the tilt-2p2 has the most strips
 * and servos); trim kinds measured (quick evaluatePreset ≈ 2.3–2.9 s; designAuthority 3–9 s).
 */
export const COST_FLOWN_S_PER_SIM_S = Object.freeze({ 'tilt-2p2': 0.089, quadplane: 0.066, 'tailsitter-quad': 0.065 });
export const COST_TRIM_S = Object.freeze({ design: 3.2, speeds: 2.0, basis: 3.5, thermal: 2.5, margins: 9.5 });
/** Pessimistic planning factor for --list (not part of any result): the two campaign-3 quick smokes (119 runs, 2 workers;
 *  Σ run walls vs 776 s estimated) ran 1.35× (1047 s, other jobs holding the 4-core load average at ≈ 6.5) and 0.92×
 *  (718 s, load ≈ 5) of this calibration on the shared machine. */
export const COST_SHARED_FACTOR = 1.35;
export function estimateCost(spec) {
  if (spec.method === 'trim') return COST_TRIM_S[spec.trim?.kind] ?? 3;
  const t = spec.expectSimS ?? spec.maxTime ?? 120;
  return 0.6 + t * (COST_FLOWN_S_PER_SIM_S[spec.design] ?? 0.08) + (spec.plant?.joint ? 2 : 0);
}

/**
 * Build a run spec. method 'trim' (trim.kind: 'design' | 'speeds' | 'basis' | 'thermal') or 'flown' (mission { type,
 * opts }, sensors, seed → Simulator seed 1 + seed, faults, plant, maxTime). `steady` adds validate.js's limit-cycle
 * checks (calm robustness runs with a 60 s cruise). tags: descriptors used by the aggregation.
 */
/** Design-aware variant canonicalisation: a payload / pack equal to the design's own is the nominal aircraft. */
export function designVariant(design, v = {}) {
  const c = canonicalVariant(v);
  const nom = DESIGNS.includes(design) ? nominalInfo(design) : null;
  if (nom && c.payloadKg != null && Math.abs(c.payloadKg - nom.payload) < 1e-9) delete c.payloadKg;
  if (nom && c.batteryP != null && c.batteryP === nom.batteryP) delete c.batteryP;
  return c;
}

export function makeRun(o, versionTag = CAMPAIGN_VERSION) {
  const spec = {
    group: o.group, scenario: o.scenario, design: o.design, variant: designVariant(o.design, o.variant), method: o.method,
    trim: o.trim ?? null, env: o.env ? canonicalEnv(o.env) : null, mission: o.mission ?? null, seed: o.seed ?? 0,
    sensors: o.method === 'flown' ? (o.sensors ?? 'realistic') : null, faults: o.faults ?? [], plant: o.plant ?? null,
    maxTime: o.method === 'flown' ? (o.maxTime ?? 300) : null, steady: !!o.steady, tags: o.tags ?? {}, expectSimS: o.expectSimS ?? null,
    ...(o.modelForm ? { modelForm: o.modelForm } : {}), ...(o.initial ? { initial: o.initial } : {}),
  };
  spec.key = runKey(spec, versionTag);
  spec.cost = estimateCost(spec);
  return spec;
}

// ------------------------------------------------------------------------------------------------ executors
/** Trim-method metrics of one design variant at one environment (G1–G4, G7): quick evaluatePreset + checks. */
export function trimDesignMetrics(design, variant, env, opts = {}) {
  const base = getPreset(design);
  const { params, info } = applyVariant(base, variant);
  const r = evaluatePreset(params, env, { quick: true, cache: false });
  const model = buildVehicle(params);
  const m = r.metrics, d = model.derived || {};
  const nom = nominalInfo(design);
  const reqs = checkRequirements(model, m, null);
  const out = {
    mtow: m.mtow, airframeKg: airframeMass(model), payloadKg: m.payloadKg, batteryKg: d.batteryMass, batteryWh: d.batteryWh,
    cgX: model.cgDatum[0], cgShiftCm: 100 * (model.cgDatum[0] - nom.cgX), staticMarginPct: fin(d.staticMargin ?? d.staticMarginEst) != null ? 100 * (d.staticMargin ?? d.staticMarginEst) : null,
    cgPercentMAC: fin(d.cgPercentMAC), span: d.span, wingArea: d.wingArea, wingLoadingKgm2: fin(d.wingLoadingKg),
    hoverW: m.hoverPowerW, cruiseW: m.cruisePowerW, cruiseV: m.cruiseV,
    tw: m.tw, twBalanced: m.twBalanced, twCold: m.twCold, twHot: m.twHot, twWorst: m.twWorst, twBalancedWorst: m.twBalancedWorst,
    cellA: m.fullThrottleCellA, maxCellA: m.maxCellA, cellCurrentRatio: m.fullThrottleCellA != null && m.maxCellA ? m.fullThrottleCellA / m.maxCellA : null, currentLimitOk: m.currentLimitOk,
    enduranceMin: m.enduranceMin, enduranceColdMin: m.enduranceColdMin, enduranceColdWarmMin: m.enduranceColdWarmMin, enduranceHotMin: m.enduranceHotMin,
    missionEnergyWh: m.missionEnergyWh, missionEnergySource: m.missionEnergySource, batteryMarginPct: m.batteryMarginPct, availableWh: m.availableWh,
    vStall: m.vStall, vBestEndurance: m.vBestEnduranceConstrained, vBestRange: m.vBestRangeConstrained, cruiseWhPerKm: m.cruiseWhPerKm, LDmax: m.LDmax,
    windOk: m.windOk, windAllDirOk: m.windAllDirOk, windMarginWorst: m.windMarginWorst, windHeadMargin: m.windHeadMargin, windSideMargin: m.windSideMargin,
    propClearanceOk: d.propClearance ? !!d.propClearance.ok : null, clearanceStructMm: d.propClearance ? 1000 * d.propClearance.minStructure : null,
    clearanceGroundMm: d.propClearance ? 1000 * d.propClearance.minGround : null, clearanceRotorMm: d.propClearance?.minRotor != null ? 1000 * d.propClearance.minRotor : null,
    clearanceNote: d.propClearance?.note ?? null,
    transportOk: d.transport ? !!d.transport.ok : null, transportSummary: d.transport?.summary ?? null, transportFailures: d.transport?.failures ?? null,
    packagingOk: d.packaging ? !!d.packaging.ok : null, packagingIssues: d.packaging?.issues ?? [],
    packTempHotMaxC: m.packTempHotMaxC,
    // campaign-3 (audit F20 / F25: landing-state thrust margin and endurance feasibility of the endurance study)
    twLanding: fin(m.twLanding), twBalancedLanding: fin(m.twBalancedLanding), twLandingMin: fin(m.twLandingMin),
    reserveHoverMin: fin(m.reserveHoverMin), reserveWh: fin(m.reserveWh), enduranceStatus: m.enduranceStatus ?? null,
    enduranceLimitsOk: m.enduranceLimitsOk ?? null, enduranceViolations: m.enduranceViolations ?? [], landingSocEc: fin(m.landingSocEc),
    landingPackTempC: fin(m.landingPackTempC), hoverTrimStatus: m.hoverTrimStatus ?? null, cruiseTrimStatus: m.cruiseTrimStatus ?? null,
    reqFail: reqs.filter((q) => q.status === 'fail').map((q) => q.id), reqWarn: reqs.filter((q) => q.status === 'warn').map((q) => q.id),
    variantInfo: info.growth ? { growth: info.growth } : null,
  };
  if (opts.packTemp) {
    // pack temperature over a full-endurance mission at this condition (take-off → cruise to the reserve → landing)
    const th = enduranceThermal(model, env, { cruiseV: m.cruiseV, pHover: m.hoverPowerW, pCruise: m.cruisePowerW, transitionEnergyWh: m.transitionEnergyWh ?? 0 });
    out.packTempMaxC = fin(th.packTempMaxC);
    out.enduranceThermalMin = th.feasible ? th.cruiseMinutes : 0;
  }
  return out;
}

/** G5: airplane-mode power, Wh/km, endurance and range over a speed grid (trim). */
export function trimSpeedMetrics(design, env, speeds) {
  const model = buildVehicle(getPreset(design));
  const ctx = makeTrimContext(model, env);
  const pc = powerCurve(model, env, { vMax: Math.max(26, ...speeds), step: 1, ctx });
  const tr = transitionEnergyEstimate(model, pc);
  const eTr = Number.isFinite(tr.totalWh) ? tr.totalWh : 0;
  const pFwAt = (V) => {
    const p = pc.points.find((q) => Math.abs(q.V - V) < 1e-6);
    if (p && Number.isFinite(p.pFw)) return p.pFw;
    const t = fwTrim(ctx, V);
    return t && t.feasible ? t.Pbus : null;
  };
  const rows = speeds.map((V) => {
    const P = pFwAt(V);
    if (!Number.isFinite(P) || V < pc.vStall) return { V, P: null, whPerKm: null, enduranceMin: null, rangeKm: null, speedMargin: pc.vStall > 0 ? V / pc.vStall : null };
    const e = enduranceEstimate(model, env, { cruiseV: V, ctx, pHover: pc.pHover, pCruise: P, transitionEnergyWh: eTr });
    return { V, P, whPerKm: P / (3.6 * V), enduranceMin: e.feasible ? e.cruiseMinutes : 0, rangeKm: e.feasible ? e.rangeKm : 0, speedMargin: V / pc.vStall };
  });
  const at = (V) => (Number.isFinite(V) ? (() => { const P = pFwAt(V); const e = Number.isFinite(P) ? enduranceEstimate(model, env, { cruiseV: V, ctx, pHover: pc.pHover, pCruise: P, transitionEnergyWh: eTr }) : null; return { V, P, whPerKm: Number.isFinite(P) ? P / (3.6 * V) : null, enduranceMin: e?.feasible ? e.cruiseMinutes : null, rangeKm: e?.feasible ? e.rangeKm : null }; })() : null);
  return {
    vStall: pc.vStall, hoverW: pc.pHover, rows,
    bestEndurance: at(pc.vBestEnduranceConstrained), bestRange: at(pc.vBestRangeConstrained),
    bestEnduranceUnconstrained: { V: pc.vBestEndurance, P: pc.pAtVbe }, bestRangeUnconstrained: { V: pc.vBestRange, P: pc.pAtVbr },
    vMaxFw: pc.vMaxFw, transitionEstWh: eTr,
  };
}

/** η_p (thrust power / shaft power) and power of a fixed-wing trim at V. */
function fwPoint(ctx, model, V) {
  const t = fwTrim(ctx, V);
  if (!t || !t.feasible) return null;
  const shaft = t.Pbus - (model.avionicsPowerW || 0);
  return { V, P: t.Pbus, etaP: shaft > 1 && t.propPowerW > 0 ? t.propPowerW / shaft : null, dragN: t.dragN };
}

/**
 * G6 trim basis of one design: power curve at 15 °C, fixed-wing power at every plan speed (design speed, 22 m/s, the
 * constrained best-endurance and best-range speeds rounded to 0.1 m/s), hover power, drag-polar k for the loiter turn
 * correction, the same powers at −10 °C, battery spec and the controller parameters of the PX4-style stop lead.
 */
export function trimBasisMetrics(design, extraSpeeds = []) {
  const params = getPreset(design);
  const model = buildVehicle(params);
  const env = calmEnv(15), cold = calmEnv(-10);
  const ctx = makeTrimContext(model, env), cctx = makeTrimContext(model, cold);
  const pc = powerCurve(model, env, { vMax: 26, step: 1, ctx });
  const Vd = params.control.cruiseSpeed;
  const vbe = Math.round(pc.vBestEnduranceConstrained * 10) / 10, vbr = Math.round(pc.vBestRangeConstrained * 10) / 10;
  const speeds = [...new Set([Vd, 22, vbe, vbr, ...extraSpeeds].filter(Number.isFinite).map((v) => Math.round(v * 10) / 10))].sort((a, b) => a - b);
  const fw = {}, fwCold = {};
  for (const V of speeds) { fw[V] = fwPoint(ctx, model, V); fwCold[V] = fwPoint(cctx, model, V); }
  const hov = trimHover(ctx), hovC = trimHover(cctx);
  const tr = model.transition || {}, c = model.control || {};
  return {
    design, mass: model.mass, W: model.mass * G0, S: model.ref?.S, rho: ctx.rho, rhoCold: cctx.rho, polarK: pc.polar?.k ?? null, avionicsW: model.avionicsPowerW || 0,
    vStall: pc.vStall, Vd, vBestEndurance: vbe, vBestRange: vbr, speeds, fw, fwCold, hoverW: hov.Pbus, hoverWCold: hovC.Pbus,
    battery: { ...model.battery }, decelBack: tr.decelBack ?? 2, vHover: tr.vHover ?? 4, accMaxH: c.accMaxH ?? 3.5,
  };
}

/** Pack current at bus power P (V = OCV − I R, P = V I, lower root). */
function packCurrentAt(bat, soc, P) {
  const E = bat.packOCV(soc), R = bat.packR(soc);
  const disc = E * E - 4 * R * P;
  return disc > 0 ? (E - Math.sqrt(disc)) / (2 * R) : NaN;
}

/** Pack temperature during a constant-power hover of tS seconds from full charge at ambient Ta (lumped thermal model). */
export function hoverPackTemperature(spec, P, tS, Ta) {
  const th = packThermalModel(spec);
  let T = Ta, q = 0, Tmax = Ta;
  for (let t = 0; t < tS; t += 1) {
    const bat = createBattery(spec, T);
    const soc = Math.max(0, 1 - q / bat.capacityAh);
    const I = packCurrentAt(bat, soc, P);
    if (!Number.isFinite(I)) return { feasible: false, TmaxC: Tmax, dTC: Tmax - Ta, tS: t };
    T += th.rate(T, I, Ta, soc) * 1; q += I / 3600; Tmax = Math.max(Tmax, T);
  }
  return { feasible: true, TmaxC: Tmax, dTC: Tmax - Ta, tS, thermal: th.source };
}

/** G13: cold-soaked vs pre-warmed endurance at −10 and 0 °C, and pack temperature after a 5-min hover at 40 °C (trim). */
export function trimThermalMetrics(design, opts = {}) {
  const model = buildVehicle(getPreset(design));
  const out = { cold: {} };
  for (const T of opts.temps ?? [-10, 0]) {
    const env = calmEnv(T), ctx = makeTrimContext(model, env);
    const pc = powerCurve(model, env, { vMax: 26, step: 1, ctx });
    const tr = transitionEnergyEstimate(model, pc);
    const cs = coldEnduranceStudy(model, env, { tempC: T, prewarmC: 20, cruiseV: model.control.cruiseSpeed, pHover: pc.pHover, pCruise: pc.pCruise, transitionEnergyWh: tr.totalWh ?? 0 });
    out.cold[T] = {
      soakedMin: cs.soaked.feasible ? cs.soaked.cruiseMinutes : 0, prewarmedMin: cs.prewarmed.feasible ? cs.prewarmed.cruiseMinutes : 0,
      isothermalMin: cs.isothermal?.feasible ? cs.isothermal.cruiseMinutes : 0, soakedLandC: fin(cs.soaked.packTempLandC), prewarmedLandC: fin(cs.prewarmed.packTempLandC),
      hoverW: pc.pHover, cruiseW: pc.pCruise,
    };
  }
  const hot = calmEnv(40), hctx = makeTrimContext(model, hot);
  const ph = trimHover(hctx).Pbus;
  const h = hoverPackTemperature(model.battery, ph, opts.hoverS ?? 300, 40);
  out.hotHover = { hoverW: ph, ...h };
  return out;
}

/**
 * G17: control-authority margins of the nominal design (src/analysis/authority.js designAuthority: trimmed points over the
 * hover / transition corridor / airplane envelope, available ÷ required moment per axis, collective margin, linearised modes,
 * cruise motor-out trim). Reduced to the reported quantities: hover yaw, +15 % mass collective, end-of-conversion pitch, the
 * worst transition / airplane axis, the speed–pitch divergence of the cruise modes and the motor-out verdict.
 */
export function trimMarginsMetrics(design) {
  const model = buildVehicle(getPreset(design));
  const a = designAuthority(model, { buildVehicle });
  const pt = (re) => (a.points || []).find((p) => re.test(p.label || '')) || null;
  const fr = (p, k, side = 'min') => (p && p.fraction && Array.isArray(p.fraction[side]) ? fin(p.fraction[side][k]) : null);
  const hn = pt(/^hover nominal/), hm = pt(/^hover \+15/), hc = pt(/^hover -10/), p2 = pt(/^P2 end/);
  const ax = (s) => (s ? Object.fromEntries(['roll', 'pitch', 'yaw'].map((k) => [k, s[k] ? { fraction: fin(s[k].fraction), point: s[k].point ?? null } : null])) : null);
  const sumOf = (k) => { const s = a.summary?.[k]; return s ? { ...ax(s), collectiveG: fin(s.collective?.g), collectivePoint: s.collective?.point ?? null, noTrim: s.noTrim ?? [], insufficient: (s.insufficient || []).map((x) => ({ point: x.point, axis: x.axis, fraction: fin(x.fraction) })) } : null; };
  const lon = a.modes?.['cruise 1']?.longitudinal || [];
  const div = lon.find((x) => x.stable === false && !(Math.abs(x.im) > 1e-9));
  const mo = a.motorOut || null;
  return {
    hoverNominal: hn ? { roll: fr(hn, 0), pitch: fr(hn, 1), yaw: fr(hn, 2), collectiveG: fin(hn.collective?.g) } : null,
    hoverMass15: hm ? { roll: fr(hm, 0), pitch: fr(hm, 1), yaw: fr(hm, 2), collectiveG: fin(hm.collective?.g) } : null,
    hoverColdLowSoc: hc ? { roll: fr(hc, 0), pitch: fr(hc, 1), yaw: fr(hc, 2), collectiveG: fin(hc.collective?.g) } : null,
    endOfConversion: p2 ? { label: p2.label, pitchUp: fr(p2, 1, 'pos'), pitchDown: fr(p2, 1, 'neg'), roll: fr(p2, 0), yaw: fr(p2, 2) } : null,
    summary: { hover: sumOf('hover'), transition: sumOf('transition'), airplane: sumOf('airplane') },
    speedPitchDivergence: div ? { label: div.label ?? null, sigma: fin(div.re), doubleS: fin(div.doubleS) } : null,
    cruiseModes: lon.map((x) => ({ label: x.label ?? null, re: fin(x.re), im: fin(x.im), stable: !!x.stable, doubleS: fin(x.doubleS) })),
    motorOut: mo ? { applicable: !!mo.applicable, rotorName: mo.rotorName ?? null, verdict: mo.verdict ?? null, reason: mo.reason ?? null, trimFeasible: mo.trim ? !!mo.trim.feasible : null, minFraction: fin(mo.fraction?.minAll), axis: mo.fraction?.axis ?? null, fwPolicy: mo.trim?.fwPolicy ? { mode: mo.trim.fwPolicy.mode ?? null, stage2: mo.trim.fwPolicy.stage2 ?? null } : null } : null,
    authorityWallS: fin(a.wallS),
  };
}

/**
 * Post-touchdown spin-down tip-over (diagnostic): crash 'inverted near ground' within 3 s after a touchdown whose first
 * contact was soft (≤ 1.5 m/s sink) and upright (≤ 15°) — the aircraft tipped over on its gear during the controller's
 * open-loop 'landed' collective ramp (see G12 sensitivity table), not in flight.
 */
export function spinDownTipOver(m) {
  if (!m || !m.crashed || !/inverted/.test(m.crashReason || '')) return false;
  const ev = m.events || [];
  const tOf = (e) => parseFloat(String(e).split('@')[1]);
  const iC = ev.findIndex((e) => String(e).startsWith('crash@'));
  const iT = ev.findIndex((e) => String(e).startsWith('touchdown@'));
  if (iC < 0 || iT < 0 || iT > iC || !(tOf(ev[iC]) - tOf(ev[iT]) < 3)) return false;
  const L = (m.landings || []).filter((x) => Number.isFinite(x.tdVz)).pop();
  return !!L && L.tdVz <= RULES.touchdownMs && m.tdWorstTiltDeg != null && m.tdWorstTiltDeg <= RULES.touchdownTiltDeg;
}

/**
 * Instant back hand-over (diagnostic): the back transition started and the hover loop took over in the same step
 * (controller: non-tailsitter with χ ≤ 0.02 and ground speed already < vHover, e.g. a quadplane in a head wind ≈ its
 * cruise airspeed), so the run has no 'back' phase and validate.js scores the back-transition checks on null metrics.
 * Returns the excursion of the hover phase that follows (an upper bound on the hand-over transient) or null.
 */
export function instantBackHandover(m) {
  if (!m || !Array.isArray(m.phases) || !Array.isArray(m.events)) return null;
  if (m.phases.some((p) => p.name === 'back')) return null;
  const evT = (type) => { const e = m.events.find((x) => String(x).startsWith(type + '@')); return e ? parseFloat(String(e).slice(type.length + 1)) : null; };
  const tb = evT('back-transition-start'), th = evT('hover-mode');
  if (tb == null || th == null || Math.abs(th - tb) > 0.05) return null;
  const h = m.phases.find((p) => p.name === 'hover' && p.t0 >= tb - 0.1);
  return { t: tb, hoverAltLoss: h?.altLoss ?? null, hoverAltGain: h?.altGain ?? null };
}
const BACK_CHECKS = new Set(['back-alt-loss', 'back-balloon', 'back-stall', 'transitions']);
const BACK_LIMIT_M = 3;   // validate.js LIMITS.backAltLoss / backAltGain (diagnostic comparison only; not used to score)

/** Not-scored table: runs with an instant back hand-over, per design × condition (empty when there are none). */
export function instantBackTable(ctx, runs, condOf, title) {
  const rows = [];
  const conds = [...new Set(runs.map(condOf))];
  for (const d of ctx.designs) for (const c of conds) {
    const ms = runs.filter((s) => s.design === d && condOf(s) === c).map((s) => M(ctx, s)).filter(Boolean);
    const ib = ms.map((m) => ({ m, h: instantBackHandover(m) })).filter((x) => x.h);
    if (!ib.length) continue;
    // campaign-3 (D-G1): failures can now hold operational-limit, model-domain, numerical and solver gate names next to the
    // mission checks. "Failing only on the back checks" = every MISSION-category failure is a back-transition check, no
    // operational-limit violation, no numerical / solver failure and no abort; a model-domain flag is ignored here as in the
    // primary pass (the domain-robustness of the scored rows is checked on the rows themselves)
    const onlyBack = ib.filter(({ m }) => {
      const sc = scoreRun(m);
      const mf = (m.reasons ? m.reasons.filter((r) => r.category === 'mission').map((r) => r.name) : (m.failures || []));
      return !!sc && !sc.passIgnoringDomain && !sc.limitViolation && !sc.invalid && mf.length > 0 && mf.every((f) => BACK_CHECKS.has(f)) && !(m.aborts || []).length;
    });
    const within = onlyBack.filter(({ h }) => h.hoverAltLoss != null && h.hoverAltLoss < BACK_LIMIT_M && h.hoverAltGain != null && h.hoverAltGain < BACK_LIMIT_M);
    const k = ms.filter(passOk).length;
    const mx = (f) => fmt(Math.max(...ib.map(({ h }) => f(h) ?? -Infinity)), 1);
    rows.push([DESIGN_SHORT[d], c, `${ib.length}/${ms.length}`, `${onlyBack.length}`, `${mx((h) => h.hoverAltLoss)} / ${mx((h) => h.hoverAltGain)}`, `${k}/${ms.length} → ${k + within.length}/${ms.length}`]);
  }
  return rows.length ? tbl(title, ['design', 'condition', 'instant hand-overs', 'failing only on the (null) back-transition checks', 'following hover-phase alt loss / gain m (worst)', 'pass: scored → if the hover excursion < 3 m stood in (back-stall unmeasurable)'], rows,
    'No back phase exists when the hover loop takes over in the step the back transition starts (ground speed already below vHover in a head wind of about the cruise airspeed). validate.js then scores back-alt-loss, back-balloon, back-stall and transitions on null metrics. The scored pass rates above keep that rule; this table only shows how many failures depend on it.') : null;
}

/** Outcome class of a flown run (G12 definition, applied to every flown run). */
export function outcomeClass(m) {
  if (m.crashed) return 'loss of aircraft';
  if (!m.landed || m.tdWorstVz == null) return 'loss of aircraft';      // not landed by maxTime
  if (m.tdWorstTiltDeg != null && m.tdWorstTiltDeg > RULES.touchdownTiltDeg) return 'loss of aircraft';   // tip-over / prop strike
  if (m.tdWorstVz > RULES.touchdownMs || (m.tdWorstSpeed ?? 0) > RULES.touchdownMs) return 'hard landing';
  return 'safe landing';
}

/** Reduce a Simulator summary (+ log) to the campaign's flown-run metrics. */
export function flownMetrics(s, sim, log, spec, evaluateRun) {
  const ph = s.phases || [];
  const tdw = s.touchdownWorst;
  const lastPhase = ph.length ? ph[ph.length - 1].name : null;
  const m = {
    finished: !!s.finished, crashed: !!s.crashed, crashReason: s.crashReason || null, simTime: s.simTime,
    landed: !s.crashed && (s.finished || (sim && sim.ctrl && sim.ctrl.mode === 'landed') || lastPhase === 'landed'),
    totalWh: s.totalWh, missionTimeS: fin(s.missionTimeS) ?? s.simTime,
    frontDur: s.front?.duration ?? null, backDur: s.back?.duration ?? null, frontWh: s.front?.energyWh ?? null, backWh: s.back?.energyWh ?? null,
    frontAltLoss: s.front?.altLoss ?? null, backAltLoss: s.back?.altLoss ?? null, frontAltGain: s.front?.altGain ?? null, backAltGain: s.back?.altGain ?? null,
    tdVz: s.touchdownVz ?? null, tdWorstVz: tdw?.vz ?? null, tdWorstSpeed: tdw?.speed ?? null, tdWorstTiltDeg: tdw?.tiltDeg ?? null, tdContacts: tdw?.n ?? 0,
    touchdownPosErrM: fin(s.touchdownPosErrM), quadChutes: fin(s.quadChutes), minAltAGL: fin(s.minAltAGL), maxAttitudeDeg: fin(s.maxAttitudeDeg),
    maxLoadG: Math.max(s.maxLoadG ?? -Infinity, s.maxNzAir ?? -Infinity, Number.isFinite(s.minNzAir) ? -s.minNzAir : -Infinity),
    hoverW: fin(s.hoverSteadyPowerW) ?? fin(s.hoverAvgPowerW), hoverAvgW: fin(s.hoverAvgPowerW), cruiseW: fin(s.cruiseSteadyPowerW), cruiseRawW: fin(s.cruiseSteadyPowerRawW),
    speedMargin: fin(s.cruiseSpeedMargin), backStallLoad: s.back?.maxStallLoadAtVs ?? null,
    gustCtrlMaxM: s.gustHold?.ctrlMaxM ?? null, gustTrueMaxM: s.gustHold?.maxM ?? null, gustRmsM: s.gustHold?.rmsM ?? null, gustAltMaxM: s.gustHold?.altMaxM ?? null,
    hoverMaxTiltDeg: ph.filter((p) => p.name === 'hover').reduce((a, p) => Math.max(a, p.maxTiltDeg ?? 0), 0) || null,
    aborts: (s.events || []).filter((e) => /abort|quad-?chute/i.test(e.type)).map((e) => `${e.type}@${e.t.toFixed(1)}${e.reason ? `:${e.reason}` : ''}`),
    faults: s.faults ?? null,
    phases: ph.map((p) => ({ name: p.name, t0: r3(p.t0), duration: r3(p.duration), energyWh: p.energyWh, distance: r3(p.distance), avgPowerW: r3(p.avgPowerW), altStart: r3(p.altStart), altEnd: r3(p.altEnd), altLoss: r3(p.altLoss), altGain: r3(p.altGain) })),
    // diagnostics (campaign-2): landing geometry (stop-lead overshoot / fly-back), worst landing miss, quad-chute reasons,
    // attitude tracking, energy split, steady-window statistics (validate.js limit-cycle inputs), event trail
    landings: (s.landings || []).map((L) => ({ targetSource: L.targetSource ?? null, gotoDistM: fin(L.gotoDistM), gotoOvershootM: fin(L.gotoOvershootM), backLeadM: fin(L.backLeadM), gotoTimedOut: L.gotoTimedOut ?? null, posErrM: fin(L.posErrM), tdVz: fin(L.td?.vz), tdT: fin(L.td?.t) })),
    touchdownPosErrMaxM: fin(s.touchdownPosErrMaxM),
    quadChuteEvents: s.quadChuteEvents ?? null,
    attitude: s.attitudeDev ? { maxRollDeg: fin(s.attitudeDev.maxRollDeg), maxPitchDeg: fin(s.attitudeDev.maxPitchDeg), mcTiltErrDeg: fin(s.attitudeDev.mcTiltErrDeg) } : null,
    energyByPhaseWh: s.energyByPhaseWh ?? null,
    hoverSteady: s.hoverSteady ?? null, cruiseSteady: s.cruiseSteady ?? null,
    events: (s.events || []).filter((e) => !/^(mission-item-done|mode)$/.test(e.type)).slice(0, 60).map((e) => `${e.type}@${Number.isFinite(e.t) ? e.t.toFixed(1) : e.t}${e.reason ? `:${e.reason}` : ''}`),
  };
  m.altLossMax = Math.max(m.frontAltLoss ?? -Infinity, m.backAltLoss ?? -Infinity);
  if (!Number.isFinite(m.altLossMax)) m.altLossMax = null;
  m.transitionTimeS = m.frontDur != null && m.backDur != null ? m.frontDur + m.backDur : null;
  if (!Number.isFinite(m.maxLoadG)) m.maxLoadG = null;
  if (log && log.length) {
    let tMax = -Infinity;
    for (const f of log) if (Number.isFinite(f.battTempC) && f.battTempC > tMax) tMax = f.battTempC;
    m.peakPackTempC = Number.isFinite(tMax) ? tMax : null;
    const last = log[log.length - 1];
    m.socEnd = fin(last.soc);
  }
  if (typeof evaluateRun === 'function') {
    // plan missions with transitions (delivery, inspection, go-around, survey) get the transition checks on their worst
    // front / back phase (evaluateRun transitionChecks); hover-only missions get the generic checks.
    const withTransitions = ph.some((p) => p.name === 'front') || ['delivery', 'inspection', 'go-around', 'survey'].includes(spec.mission.type);
    const ev = evaluateRun(s, { mission: spec.mission.type, steady: !!spec.steady, transitionChecks: spec.mission.type !== 'transition-test' && spec.mission.type !== 'hover-gust' && withTransitions });
    m.pass = !!ev.pass;
    m.failures = (ev.failures || []).map((f) => (typeof f === 'string' ? f : f.name || JSON.stringify(f)));
    // result status (validate.js evaluateRun: numerical / solver / model-domain / mission / operational-limit gates, audit F29):
    // pass = status 'pass'; missionPass = the mission criteria alone (the pre-F29 verdict)
    m.status = ev.status ?? (ev.pass ? 'pass' : 'mission-fail');
    m.missionPass = ev.missionPass ?? !!ev.pass;
    m.reasons = (ev.reasons || []).map((r) => ({ name: r.name, category: r.category, value: r.value ?? null }));
  } else { m.pass = null; m.failures = ['evaluateRun unavailable']; }
  // limit / validity exposure behind the status (src/sim/simulator.js summary diagnostics)
  m.integrityOk = s.integrity ? !!s.integrity.ok : null;
  m.rotorValidityWs = s.rotorValidity?.weightSeconds ?? null;
  m.limitExposure = s.limitExposure ?? null;
  m.peakCellCurrentA = fin(s.extrema?.peakCellCurrentA);
  m.maxLoadGStep = fin(s.extrema?.physicsStep?.maxLoadGAir);
  m.outcome = outcomeClass(m);
  // campaign-3 (D-G1 / D-G1b): scoring flags, limit violations, VRS exposure, servo loads and the initial battery state
  const sc = m.pass == null && !m.status ? null : scoreRun(m);
  m.score = sc ? { outcome: sc.outcome, passIgnoringDomain: sc.passIgnoringDomain, limitViolation: sc.limitViolation, modelDomain: sc.modelDomain, domainOnly: sc.domainOnly, invalid: sc.invalid } : null;
  const fl = runFlags(m);
  m.limitViolations = fl.limits; m.domainFlags = fl.domain;
  const va = s.rotorValidity?.vrsAveraged;
  m.vrs = va ? {
    avgWs: fin(va.weightSeconds), longWs: fin(va.weightSecondsLongWindow), instWs: fin(va.instantaneousWeightSeconds), coreWs: fin(va.coreWeightSeconds),
    coreInstWs: fin(va.coreWeightSecondsInstant), minDescentRatio: fin(va.minDescentRatio), minDescentRatioAvg: fin(va.minDescentRatioAvg), worstRotor: va.worstRotor?.rotor ?? null,
  } : null;
  m.servoLoads = (s.servoLoads || []).map((x) => ({
    name: x.name, stallNm: r3(x.stallNm), peakHingeNm: r3(x.peakHingeNm), peakStaticNm: r3(x.peakStaticNm), peakTorqueFrac: r3(x.peakTorqueFrac),
    staticTorqueFrac: r3(x.staticTorqueFrac), timeSaturatedS: r3(x.timeSaturatedS), timeOverloadS: r3(x.timeOverloadS),
  }));
  const b = s.battery;
  m.battery = b ? {
    initialSocEc: fin(b.initialSocEc), initialPackTempC: fin(b.initialPackTempC), finalSocEc: fin(b.finalSocEc), minLoadedCellV: fin(b.minLoadedCellV),
    cutoffCellV: fin(b.cutoffCellV), timeBelowCutoffS: fin(b.timeBelowCutoffS), timeVoltageLimitS: fin(b.timeVoltageLimitS), timeAboveContinuousS: fin(b.timeAboveContinuousS),
    timeAtCurrentLimitS: fin(b.timeAtCurrentLimitS), shedWh: fin(b.shedWh), packTempEndC: fin(b.packTempEndC), limitsOk: b.limitsOk ?? null,
    protectionEvents: b.protectionEvents ?? null, brownout: !!b.brownout,
  } : null;
  m.plant = s.plant ? { massKg: fin(s.plant.massKg), nominalMassKg: fin(s.plant.nominalMassKg), cgShiftX: fin(s.plant.cgShiftX ?? s.plant.cgShift?.[0]), joint: s.plant.joint ?? null } : null;
  return m;
}

// ---- G11 joint plant draws (uncertainty registry, paired Latin hypercube)
/** Registry entries that act on the evaluation only (eval stage: cold-capacity scale, extra hover, transition-energy factor): not flown. */
export const JOINT_EXCLUDE = Object.freeze(UNC_REGISTRY.filter((e) => e.stage === 'eval').map((e) => e.id));
const jointPlans = new Map();
/**
 * The joint-draw plan: makePlan over ALL three presets (independent of --designs, so a design's draw never depends on which
 * other designs are selected) without the eval-stage entries, and an lhsN × dims Latin hypercube (seed lhsSeed). Draw i uses
 * the same u row for every design: a shared-scope parameter takes the same quantile in every design (the same value unless
 * its distribution is design-specific, e.g. an Oswald factor calibrated per wing), a component-scope one the same value in
 * every design that uses that component, a design-scope one (installation items) is independent per design, exactly as in
 * the uncertainty study (paired comparison, common random numbers).
 */
export function jointPlan(lhsN, lhsSeed) {
  const k = `${lhsN}|${lhsSeed}`;
  if (!jointPlans.has(k)) {
    const plan = makePlan(DESIGNS.map((d) => getPreset(d)), {}, { exclude: [...JOINT_EXCLUDE] });
    jointPlans.set(k, { plan, U: latinHypercube(lhsN, plan.dims.length, lhsSeed) });
  }
  return jointPlans.get(k);
}
/** Perturbed plant model of one design in joint draw joint.draw ({ lhsN, lhsSeed, draw }); values: Map entry → value. */
export function jointPlantModel(design, joint) {
  const { plan, U } = jointPlan(joint.lhsN, joint.lhsSeed);
  const pctx = plan.designs.find((d) => d.id === design);
  if (!pctx) throw new Error(`jointPlantModel: design ${design} not in the plan`);
  if (!(joint.draw >= 0 && joint.draw < U.length)) throw new Error(`jointPlantModel: draw ${joint.draw} outside 0…${U.length - 1}`);
  const values = drawValues(plan, pctx, U[joint.draw]);
  const { model } = applyValues(plan, pctx, values);
  return { plant: model, values };
}

/**
 * Fly a different PLANT model than the controller's (the Simulator's opts.plant covers only the parametric mismatch cases of
 * perturbPlantModel): the Simulator is built on the nominal model, then its plant side is replaced the way the constructor
 * builds a perturbed plant — plant physics instance (the controller keeps its own instance of the nominal model), the plant
 * rotor / servo records the faults restore on reset, the IMU lever arm (the IMU stays at the nominal CG: offset −Δcg) and
 * the battery (Simulator._buildEnv builds it from the controller's model; here from the plant's pack). reset() then rebuilds
 * the state, controller, sensors and mission from scratch. Pinned by tests/campaign.test.js (a plant rebuilt from the same
 * params reproduces the nominal run exactly; a heavier plant draws more hover power).
 */
export function installPlant(sim, plant, info = {}) {
  const model = sim.model;
  const cg0 = model.cgDatum || [0, 0, 0], cg1 = plant.cgDatum || cg0;
  const cgShift = [cg1[0] - cg0[0], cg1[1] - cg0[1], cg1[2] - cg0[2]];
  let p = plant;
  if (sim.faultSpecs && sim.faultSpecs.length) p = { ...p, rotors: p.rotors.map((r) => ({ ...r })), servos: p.servos.map((x) => ({ ...x })) };
  sim.plantModel = p;
  sim._plantRotors0 = p.rotors.slice();
  sim._plantServos0 = p.servos.slice();
  sim.physics = createPhysics(p);
  sim.plantInfo = { ...info, massKg: p.mass, nominalMassKg: model.mass, cgShift, cgShiftX: cgShift[0], imuOffset: [-cgShift[0], -cgShift[1], -cgShift[2]] };
  sim.plantPerturbation = { plantModel: info.label || 'replaced' };
  sim.setSensors(sim.opts.sensors);
  const base = Object.getPrototypeOf(sim)._buildEnv;
  sim._buildEnv = function buildEnvPlantBattery() {
    base.call(this);
    this.battery = p.battery ? createBattery(p.battery, this.env0.tempC) : null;
  };
  sim.reset();
  return sim;
}

/** Vehicle params with the run's model-form switches (G15: { 'aero.dynamicStall': false, ... } paths set before the build). */
export function applyModelForm(params, modelForm) {
  if (!modelForm) return params;
  const p = clone(params);
  for (const [path, v] of Object.entries(modelForm)) {
    const ks = path.split('.');
    let a = p;
    for (let i = 0; i < ks.length - 1; i++) { if (a[ks[i]] == null || typeof a[ks[i]] !== 'object') a[ks[i]] = {}; a = a[ks[i]]; }
    a[ks[ks.length - 1]] = v;
  }
  return p;
}

/**
 * Fly one mission. Uses the Simulator directly (= runMission) with two additions that do not change the physics:
 * a lower telemetry rate for long missions (memory) and, for fault runs, an early stop once the vehicle has been
 * landed for 5 s (a quad-chute landing would otherwise idle on the ground until maxTime). campaign-3: spec.modelForm
 * (model-form switches applied to the vehicle as built: plant and controller model alike, as a params.aero setting would be),
 * spec.initial ({ soc, packTempC }: Simulator initialSoc / packTempC) and spec.plant.joint (a joint registry draw flown as the
 * plant; the controller keeps the nominal model).
 */
export function executeFlown(spec, deps = {}) {
  const { params } = applyVariant(getPreset(spec.design), spec.variant);
  const model = buildVehicle(applyModelForm(params, spec.modelForm));
  const longRun = (spec.expectSimS ?? spec.maxTime ?? 0) > 900;
  const opts = {
    env: spec.env, missionType: spec.mission.type, missionOpts: spec.mission.opts || {}, sensors: spec.sensors ?? 'realistic',
    seed: 1 + (spec.seed || 0), maxTime: spec.maxTime, logHz: longRun ? 2 : 10,
  };
  const joint = spec.plant && spec.plant.joint;
  if (spec.plant && !joint) opts.plant = spec.plant;
  if (spec.faults && spec.faults.length) opts.faults = spec.faults;
  if (spec.initial) { if (spec.initial.soc != null) opts.initialSoc = spec.initial.soc; if (spec.initial.packTempC != null) opts.packTempC = spec.initial.packTempC; }
  const sim = new Simulator(model, opts);
  if (joint) {
    if (Object.keys(spec.variant || {}).length || spec.modelForm) throw new Error('joint plant draws are defined on the nominal design only');
    const { plant } = jointPlantModel(spec.design, joint);
    installPlant(sim, plant, { label: `joint draw ${joint.draw} (LHS ${joint.lhsN}, seed ${joint.lhsSeed})`, joint: { ...joint } });
  }
  sim.start();
  const maxTime = spec.maxTime ?? 400;
  let landedFor = 0;
  const earlyStop = !!(spec.faults && spec.faults.length);
  while (!sim.finished && !sim.crashed && sim.state.t < maxTime) {
    sim.step(0.5);
    if (earlyStop) {
      landedFor = sim.ctrl.mode === 'landed' ? landedFor + 0.5 : 0;
      if (landedFor >= 5) break;
    }
  }
  const s = sim.summary();
  return flownMetrics(s, sim, sim.log, spec, deps.evaluateRun);
}

/** Execute one run spec (worker side). deps: { evaluateRun }. */
export function executeRun(spec, deps = {}) {
  const t0 = Date.now();
  let metrics;
  if (spec.method === 'trim') {
    const k = spec.trim?.kind;
    if (k === 'design') metrics = trimDesignMetrics(spec.design, spec.variant, spec.env, spec.trim);
    else if (k === 'speeds') metrics = trimSpeedMetrics(spec.design, spec.env, spec.trim.speeds);
    else if (k === 'basis') metrics = trimBasisMetrics(spec.design, spec.trim.extraSpeeds || []);
    else if (k === 'thermal') metrics = trimThermalMetrics(spec.design, spec.trim);
    else if (k === 'margins') metrics = trimMarginsMetrics(spec.design);
    else throw new Error(`unknown trim kind ${k}`);
  } else if (spec.method === 'flown') metrics = executeFlown(spec, deps);
  else throw new Error(`unknown method ${spec.method}`);
  return { key: spec.key, metrics: JSON.parse(JSON.stringify(metrics, (k, v) => (typeof v === 'number' && !Number.isFinite(v) ? null : v))), wallS: (Date.now() - t0) / 1000 };
}

// ------------------------------------------------------------------------------------------------ statistics
/** Wilson score interval for k successes in n trials. */
export function wilson(k, n, z = RULES.wilsonZ) {
  if (!(n > 0)) return { k, n, p: null, lo: null, hi: null };
  const p = k / n, z2 = z * z, den = 1 + z2 / n;
  const c = (p + z2 / (2 * n)) / den;
  const h = (z * Math.sqrt((p * (1 - p)) / n + z2 / (4 * n * n))) / den;
  return { k, n, p, lo: Math.max(0, c - h), hi: Math.min(1, c + h) };
}
const pctS = (x, d = 0) => (x == null ? '—' : `${(100 * x).toFixed(d)} %`);
const overlap = (a, b) => a.lo <= b.hi && b.lo <= a.hi;

/**
 * Robustness decision on pass counts { design: { k, n } } (higher rate better): the best design (highest rate, then
 * highest lower bound) WINS only if its 95 % Wilson interval does not overlap the runner-up's; otherwise 'tie' between
 * the best and every design whose interval overlaps the best's.
 */
export function decideRate(counts) {
  const items = Object.entries(counts).filter(([, c]) => c && c.n > 0).map(([d, c]) => ({ d, ...wilson(c.k, c.n) }));
  if (!items.length) return { result: 'n/a', winner: null, tie: [], margin: null, text: 'no runs' };
  items.sort((a, b) => b.p - a.p || b.lo - a.lo);
  const best = items[0];
  if (items.length === 1) return { result: 'win', winner: best.d, tie: [], margin: null, text: `only ${best.d} has runs` };
  const runner = items[1];
  const tie = items.filter((x) => x === best || overlap(x, best)).map((x) => x.d);
  const ci = (x) => `[${pctS(x.lo)}, ${pctS(x.hi)}]`;
  return {
    result: tie.length === 1 ? 'win' : 'tie', winner: tie.length === 1 ? best.d : null, tie: tie.length > 1 ? tie : [],
    margin: best.p - runner.p,
    text: `${pctS(best.p)} vs ${pctS(runner.p)} (95 % CI ${ci(best)} vs ${ci(runner)}${overlap(best, runner) ? ', overlap' : ', disjoint'})`,
  };
}

/**
 * Energy-class decision on values { design: v } ('low' = lower better: energy, power, Wh/km; 'high': endurance, range,
 * hover minutes): the best WINS only if the runner-up is worse by more than tieFrac (3 %; worse/better − 1); otherwise
 * 'tie' between the best and every design within tieFrac of it. Designs without a value are excluded (n/a).
 */
export function decideEnergy(values, better = 'low', tieFrac = RULES.energyTieFrac) {
  const items = Object.entries(values).filter(([, v]) => Number.isFinite(v)).map(([d, v]) => ({ d, v }));
  if (!items.length) return { result: 'n/a', winner: null, tie: [], margin: null, text: 'no values' };
  items.sort((a, b) => (better === 'low' ? a.v - b.v : b.v - a.v));
  const best = items[0];
  if (items.length === 1) return { result: 'win', winner: best.d, tie: [], margin: null, text: `only ${best.d} has a value` };
  const gap = (x) => (better === 'low' ? x.v / best.v - 1 : best.v / x.v - 1);
  const tie = items.filter((x) => x === best || !(gap(x) > tieFrac)).map((x) => x.d);
  const runner = items[1];
  return {
    result: tie.length === 1 ? 'win' : 'tie', winner: tie.length === 1 ? best.d : null, tie: tie.length > 1 ? tie : [],
    margin: gap(runner), text: `${best.d} ${gap(runner) >= 0 ? 'better' : 'worse'} by ${(100 * gap(runner)).toFixed(1)} % than ${runner.d} (rule > ${(100 * tieFrac).toFixed(0)} %)`,
  };
}

/**
 * Continuous robustness decision on samples { design: [x per run] } ('low' better: hold error, altitude loss): central
 * value = mean over the runs; the best WINS only if it is better than the runner-up by more than tieFrac (25 %,
 * (worse − better)/worse) AND the spreads [min, max] do not overlap; else 'tie' with every design failing either test.
 */
export function decideContinuous(samples, better = 'low', tieFrac = RULES.continuousTieFrac) {
  const items = Object.entries(samples).map(([d, xs]) => [d, (xs || []).filter(Number.isFinite)]).filter(([, xs]) => xs.length)
    .map(([d, xs]) => ({ d, mean: xs.reduce((a, b) => a + b, 0) / xs.length, min: Math.min(...xs), max: Math.max(...xs), n: xs.length }));
  if (!items.length) return { result: 'n/a', winner: null, tie: [], margin: null, text: 'no samples' };
  items.sort((a, b) => (better === 'low' ? a.mean - b.mean : b.mean - a.mean));
  const best = items[0];
  if (items.length === 1) return { result: 'win', winner: best.d, tie: [], margin: null, text: `only ${best.d} has samples` };
  const rel = (x) => (better === 'low' ? (x.mean > 0 ? (x.mean - best.mean) / x.mean : 0) : (x.mean !== 0 ? (best.mean - x.mean) / Math.abs(x.mean) : 0));
  const disjoint = (x) => (better === 'low' ? best.max < x.min : best.min > x.max);
  const beats = (x) => rel(x) > tieFrac && disjoint(x);
  const tie = items.filter((x) => x === best || !beats(x)).map((x) => x.d);
  const runner = items[1];
  const f = (x) => x.toFixed(2);
  return {
    result: tie.length === 1 ? 'win' : 'tie', winner: tie.length === 1 ? best.d : null, tie: tie.length > 1 ? tie : [],
    margin: rel(runner),
    text: `${f(best.mean)} vs ${f(runner.mean)} (${(100 * rel(runner)).toFixed(0)} % better; spreads [${f(best.min)}, ${f(best.max)}] vs [${f(runner.min)}, ${f(runner.max)}]${disjoint(runner) ? ' disjoint' : ' overlap'})`,
  };
}

/**
 * Envelope decision (max wind on a grid): the design with the highest envelope WINS if it is ≥ 2 grid steps above the
 * runner-up, or 1 step above with disjoint Wilson intervals of the pooled success rate at the runner-up's first failing
 * grid point (`pooled[design][w] = { k, n }`); otherwise 'tie'. envelopes: { design: value | null (fails at the first point) }.
 */
export function decideEnvelope(envelopes, grid, pooled = {}) {
  const idx = (v) => (v == null ? -1 : grid.indexOf(v));
  const items = Object.entries(envelopes).filter(([, v]) => v !== undefined).map(([d, v]) => ({ d, v, i: idx(v) }));
  if (!items.length) return { result: 'n/a', winner: null, tie: [], margin: null, text: 'no data' };
  items.sort((a, b) => b.i - a.i);
  const best = items[0];
  if (items.length === 1) return { result: 'win', winner: best.d, tie: [], margin: null, text: `only ${best.d}` };
  const beats = (x) => {
    const steps = best.i - x.i;
    if (steps >= 2) return true;
    if (steps < 1) return false;
    const wFail = grid[x.i + 1];
    const a = pooled[best.d]?.[wFail], b = pooled[x.d]?.[wFail];
    if (!a || !b) return false;
    const A = wilson(a.k, a.n), B = wilson(b.k, b.n);
    return !overlap(A, B) && A.p > B.p;
  };
  const tie = items.filter((x) => x === best || !beats(x)).map((x) => x.d);
  const runner = items[1];
  const lab = (x) => (x.v == null ? `< ${grid[0]}` : `${x.v}`);
  return {
    result: tie.length === 1 ? 'win' : 'tie', winner: tie.length === 1 ? best.d : null, tie: tie.length > 1 ? tie : [],
    margin: best.i - runner.i, text: `${lab(best)} vs ${lab(runner)} m/s (${best.i - runner.i} grid step${best.i - runner.i === 1 ? '' : 's'})`,
  };
}

// ------------------------------------------------------------------------------------------------ composed plan energy
/**
 * Per-design segment energies from a flown transition-test (basis A) and, optionally, a flown 1-leg delivery (basis B):
 *   E_TO   take-off phase (spin-up + climb to 30 m)            E_LD  landing + landed phases (to mission complete)
 *   P_H    mean hover power over the hover phases               tGate hover time beyond the commanded holds, per front transition
 *   E_FT   front transition booked to steady cruise: front phase + (first cruise phase − P_trim(V) × its duration)
 *   E_BT   back transition phase                                dF / dB  ground distance of the front / back transition
 *   E_CAP / tCap  station capture after a back transition onto a point (basis B: hover phases between back and land)
 * pTrim: trimmed airplane-mode power at the basis speed. hoverCmdS: commanded hold time of basis A (4 + 4 s).
 */
export function segmentEnergies(phasesA, pTrim, hoverCmdS = 8, phasesB = null) {
  const of = (ph, n) => ph.filter((p) => p.name === n);
  const sum = (l, k) => l.reduce((a, p) => a + (p[k] || 0), 0);
  const to = of(phasesA, 'takeoff'), hv = of(phasesA, 'hover'), fr = of(phasesA, 'front'), cr = of(phasesA, 'cruise'), bk = of(phasesA, 'back');
  const ld = [...of(phasesA, 'land'), ...of(phasesA, 'landed')];
  const cr1 = cr[0];
  const seg = {
    E_TO: sum(to, 'energyWh'), t_TO: sum(to, 'duration'),
    P_H: sum(hv, 'duration') > 0 ? (3600 * sum(hv, 'energyWh')) / sum(hv, 'duration') : null,
    tGate: Math.max(0, sum(hv, 'duration') - hoverCmdS),
    E_FT: sum(fr, 'energyWh') + (cr1 && Number.isFinite(pTrim) ? cr1.energyWh - (pTrim * cr1.duration) / 3600 : 0), t_FT: sum(fr, 'duration'),
    E_BT: sum(bk, 'energyWh'), t_BT: sum(bk, 'duration'), dF: sum(fr, 'distance'), dB: sum(bk, 'distance'),
    E_LD: sum(ld, 'energyWh'), t_LD: sum(ld, 'duration'), pTrim,
    E_CAP: null, t_CAP: null,
  };
  if (phasesB) {
    const iB = phasesB.findIndex((p) => p.name === 'back');
    const iL = phasesB.findIndex((p, i) => i > iB && p.name === 'land');
    if (iB >= 0 && iL > iB) {
      const capt = phasesB.slice(iB + 1, iL);
      seg.E_CAP = sum(capt, 'energyWh'); seg.t_CAP = sum(capt, 'duration');
    }
  }
  return seg;
}

/** Loiter (coordinated turn) power at V and radius R: P_trim + (n² − 1)·k·W²/(q S)·V/η_p (induced-drag increase). */
export function loiterPower(basis, V, R) {
  const p = basis.fw[V];
  if (!p) return null;
  const n2 = 1 + (V * V / (G0 * R)) ** 2;
  const q = 0.5 * basis.rho * V * V;
  const dD = basis.polarK > 0 && basis.S > 0 ? ((n2 - 1) * basis.polarK * basis.W * basis.W) / (q * basis.S) : 0;
  return p.P + (p.etaP > 0 ? (dD * V) / p.etaP : 0);
}

/**
 * Composed energy and time of a mission plan (buildMission items) for one design: walks the items, tracking the
 * position along the route, and books
 *   takeoff E_TO · hover P_H × duration · front-transition E_FT (+ P_H × tGate, + ½ m (V² − V_basis²)/η_p when the
 *   following wing-borne speed differs from the basis speed) · cruise P_trim(V) × duration or distance / V (a leg to a
 *   point ends at PX4's stop lead (V² − v_h²)/(2 a_dec) + v_h²/(2 a_h) before it) · loiter P_turn(V, R) × duration ·
 *   back-transition E_BT · goto E_CAP (station capture, basis B; P_H × 10 s if absent) · land E_LD · wait P_avionics.
 * seg: segmentEnergies(); basis: trimBasisMetrics(); powerAt(V) → { P, etaP } (15 °C or cold). Returns
 * { energyWh, timeS, vtolWh, cruiseWh, cruiseS, vtolS, counts, notes }.
 */
export function composePlanEnergy(items, seg, basis, opts = {}) {
  const powerAt = opts.powerAt || ((V) => basis.fw[V]);
  const hoverScale = opts.hoverScale ?? 1;   // VTOL-segment power ratio (cold air)
  const Vb = opts.basisSpeed ?? basis.Vd;
  let E = 0, t = 0, vtolE = 0, cruiseE = 0, cruiseT = 0;
  let x = [0, 0], heading = 0;
  const counts = { takeoff: 0, front: 0, back: 0, land: 0, hoverS: 0, goto: 0 };
  const notes = [];
  const addV = (e, dt) => { E += e * hoverScale; vtolE += e * hoverScale; t += dt; };
  const addC = (e, dt) => { E += e; cruiseE += e; cruiseT += dt; t += dt; };
  const nextSpeed = (i) => { for (let j = i + 1; j < items.length; j++) if (items[j].type === 'cruise' || items[j].type === 'loiter') return items[j].speed; return Vb; };
  const move = (d, h) => { x = [x[0] + d * Math.cos(h), x[1] + d * Math.sin(h)]; };
  items.forEach((it, i) => {
    switch (it.type) {
      case 'takeoff': addV(seg.E_TO, seg.t_TO); counts.takeoff++; break;
      case 'hover': addV((seg.P_H * it.duration) / 3600, it.duration); counts.hoverS += it.duration; break;
      case 'front-transition': {
        heading = it.heading ?? heading;
        const V = nextSpeed(i);
        let e = seg.E_FT + (seg.P_H * seg.tGate) / 3600;
        if (Math.abs(V - Vb) > 1e-6) {
          const p = powerAt(V);
          const eta = p?.etaP > 0 ? p.etaP : 0.55;
          e += (0.5 * basis.mass * (V * V - Vb * Vb)) / eta / 3600;
        }
        addV(e, seg.t_FT + seg.tGate); move(seg.dF, heading); counts.front++;
        break;
      }
      case 'cruise': {
        const V = it.speed, p = powerAt(V);
        if (!p) { notes.push(`no trim at ${V} m/s`); break; }
        let dt;
        if (it.to) {
          const f = it.from || x;
          const L = Math.hypot(it.to[0] - f[0], it.to[1] - f[1]) || 1;
          const u = [(it.to[0] - f[0]) / L, (it.to[1] - f[1]) / L];
          const remaining = (it.to[0] - x[0]) * u[0] + (it.to[1] - x[1]) * u[1];
          const vh = basis.vHover, lead = it.stopLead == null || it.stopLead === 'auto' ? (V * V - vh * vh) / (2 * basis.decelBack) + (vh * vh) / (2 * basis.accMaxH) : it.stopLead;
          const d = Math.max(0, remaining - lead);
          dt = d / V; heading = Math.atan2(u[1], u[0]); move(d, heading);
        } else if (it.distance != null) { dt = it.distance / V; move(it.distance, it.heading ?? heading); } else if (it.returnHome) {
          const d = Math.max(0, Math.hypot(x[0], x[1]) - Math.max(60, 4 * V));
          dt = d / V; heading = Math.atan2(-x[1], -x[0]); move(d, heading); notes.push('returnHome leg approximated');
        } else { dt = it.duration ?? 0; move(V * dt, it.heading ?? heading); }
        addC((p.P * dt) / 3600, dt);
        break;
      }
      case 'loiter': {
        const P = opts.loiterPowerAt ? opts.loiterPowerAt(it.speed, it.radius) : loiterPower(basis, it.speed, it.radius);
        if (!Number.isFinite(P)) { notes.push(`no loiter power at ${it.speed} m/s`); break; }
        addC((P * it.duration) / 3600, it.duration);
        break;
      }
      case 'back-transition': addV(seg.E_BT, seg.t_BT); move(seg.dB, heading); counts.back++; break;
      case 'goto': {
        if (Number.isFinite(seg.E_CAP)) addV(seg.E_CAP, seg.t_CAP);
        else { addV((seg.P_H * 10) / 3600, 10); notes.push('station capture not measured: 10 s hover assumed'); }
        if (it.pos) x = [...it.pos];
        counts.goto++;
        break;
      }
      case 'land': addV(seg.E_LD, seg.t_LD); counts.land++; break;
      case 'wait': addV(((basis.avionicsW || 0) * it.duration) / 3600, it.duration); break;
      default: notes.push(`item type '${it.type}' not composed`); break;
    }
  });
  return { energyWh: E, timeS: t, vtolWh: vtolE, cruiseWh: cruiseE, cruiseS: cruiseT, vtolS: t - cruiseT, counts, notes };
}

/**
 * Battery feasibility of a composed plan with the lumped-thermal pack model (enduranceThermal; the pack starts at
 * packTempC0, default = ambient, i.e. soaked at the flight temperature — the same model at 15 °C and −10 °C, with
 * self-heating): the plan's VTOL energy is flown as hover time at P_H (half before, half after the wing-borne part), the
 * wing-borne part at its mean power (or pCruise); feasible when the pack supplies the plan's wing-borne time with the
 * 20 % reserve intact. marginPct = 100·(energy available above the reserve along that profile / plan energy − 1).
 */
export function planFeasibility(comp, batterySpec, pH, tempC, packTempC0 = null, cruiseV = 17, pCruise = null) {
  const pC = Number.isFinite(pCruise) ? pCruise : comp.cruiseS > 0 ? (3600 * comp.cruiseWh) / comp.cruiseS : pH;
  const hoverS = (3600 * comp.vtolWh) / pH;
  const run = (h) => enduranceThermal({ battery: batterySpec, control: { cruiseSpeed: cruiseV } }, { tempC }, { cruiseV, pHover: pH, pCruise: pC, hoverTimeS: h, transitionEnergyWh: 0, packTempC0: packTempC0 ?? tempC });
  const th = run(hoverS);
  const availCruiseMin = th.feasible ? th.cruiseMinutes : 0;
  let availWh = comp.vtolWh + (pC * availCruiseMin * 60) / 3600;
  if (!th.feasible) {
    // the VTOL part alone already breaks the reserve: available energy = the longest feasible hover (bisection)
    let lo = 0, hi = hoverS;
    for (let i = 0; i < 24; i++) { const mid = 0.5 * (lo + hi); if (run(mid).feasible) lo = mid; else hi = mid; }
    availWh = (pH * lo) / 3600;
  }
  const needMin = comp.cruiseS / 60;
  return { feasible: th.feasible && availCruiseMin >= needMin, availCruiseMin, needCruiseMin: needMin, availWh, marginPct: 100 * (availWh / comp.energyWh - 1), packTempMaxC: fin(th.packTempMaxC) };
}

/** Pairwise crossovers of linear energy models E_d(x) = E0_d + a_d·x (x ≥ 0): where the order of two designs flips. */
export function crossovers(models, maxX = Infinity) {
  const ids = Object.keys(models).filter((d) => Number.isFinite(models[d]?.E0) && Number.isFinite(models[d]?.a));
  const out = [];
  for (let i = 0; i < ids.length; i++) for (let j = i + 1; j < ids.length; j++) {
    const A = models[ids[i]], B = models[ids[j]];
    const da = A.a - B.a;
    if (Math.abs(da) < 1e-12) continue;
    const x = (B.E0 - A.E0) / da;
    if (x > 0 && x <= maxX) {
      const cheaperBefore = A.E0 < B.E0 ? ids[i] : ids[j];
      out.push({ a: ids[i], b: ids[j], x, cheaperBefore, cheaperAfter: cheaperBefore === ids[i] ? ids[j] : ids[i] });
    }
  }
  return out.sort((p, q) => p.x - q.x);
}

// ------------------------------------------------------------------------------------------------ registry helpers
/** Seeds of a group: the CLI's --seeds override, else the group default (quick: its first seed only). */
const seedsFor = (ctx, def = DEFAULT_SEEDS) => (ctx.seeds && ctx.seeds.length ? ctx.seeds : ctx.quick ? [def[0]] : def);
const R = (ctx, o) => makeRun(o, ctx.versionTag);
const M = (ctx, spec) => (ctx.results.get(spec.key)?.metrics ?? null);
/** Standard robustness transition-test (validate.js wind cases: 30 s cruise at the design speed, 300 s max). */
const ttMission = (design, ctx, extra = {}) => ({ type: 'transition-test', opts: { cruiseSpeed: designSpeed(design), cruiseTime: ctx.quick ? 15 : 30, ...extra } });
const ttExpect = (mission) => 75 + (mission.opts.cruiseTime ?? 30) + Math.max(0, (mission.opts.hoverTime ?? 4) - 4);
/** Operations environments: 'calm' or 'w<dir>' = 6.5 m/s from <dir>° with Dryden 'auto'. */
function opsEnv(name, seed, o = {}) {
  if (name === 'calm') return calmEnv(o.tempC ?? 15, o.elevation ?? 0);
  return windEnv(o.speed ?? OPS_WIND, Number(name.slice(1)), { seed, tempC: o.tempC ?? 15, elevation: o.elevation ?? 0, turbulence: o.turbulence ?? 'auto' });
}
const ENV_NAME = { calm: 'calm', w0: '6.5 m/s head (0°)', w90: '6.5 m/s cross (90°)', w180: '6.5 m/s tail (180°)' };

// ---- D-G1 scoring (lead decision; src/sim/simulator.js scoreRun / domainRobustVerdict)
/** Mission criteria of a flown run (validate.js evaluateRun missionPass; pre-F29 metrics: pass). */
export const missionOk = (m) => (m.missionPass ?? m.pass) === true;
/**
 * D-G1 success of a flown run for a criterion crit(m) (mission criteria, hold < 2 m, safe landing ...): crit AND no
 * operational-limit violation (battery current / voltage floor / cutoff / temperature / brownout, servo overload, tilt prop
 * strike, structural load factor) AND no numerical / solver failure. strict = false (primary): a rotor-model-domain flag is
 * ignored (DOMAIN-only runs are scored on the criterion); strict = true: it fails the run (the robustness check).
 */
export const dg1Ok = (crit = missionOk, strict = false) => (m) => {
  const x = m ? scoreRun(m) : null;
  return !!x && !x.invalid && !x.limitViolation && (!strict || !x.modelDomain) && !!crit(m);
};
/** Operational-limit violations (names) and rotor-model-domain flags of a flown run's metrics. */
export function runFlags(m) {
  const rs = (m && (m.reasons || (m.failures || []).map((n) => ({ name: n, category: 'mission' })))) || [];
  return {
    limits: rs.filter((r) => r.category === 'operational-limit' || (r.category === 'mission' && r.name === 'load')).map((r) => r.name),
    domain: rs.filter((r) => r.category === 'model-domain').map((r) => r.name),
    invalid: rs.filter((r) => r.category === 'numerical' || r.category === 'solver').map((r) => r.name),
  };
}
const sameDecision = (a, b) => a.result === b.result && a.winner === b.winner && [...(a.tie || [])].sort().join() === [...(b.tie || [])].sort().join();
/**
 * D-G1 robustness: the primary decision (DOMAIN-only runs scored on their criterion) stands only if the decision with those
 * runs counted as failures (or, for a value row, left out) is the same; otherwise 'not established (model domain)'.
 */
export function robustDecision(primary, strict) {
  if (sameDecision(primary, strict)) return { decision: primary, robust: { established: true, primary: winnerText(primary), strict: winnerText(strict) } };
  return {
    decision: { result: 'not established', winner: null, tie: [], margin: null, text: `not established (model domain): DOMAIN-only runs as passes → ${winnerText(primary)} (${primary.text}); as failures → ${winnerText(strict)} (${strict.text})` },
    robust: { established: false, primary: winnerText(primary), strict: winnerText(strict), primaryText: primary.text, strictText: strict.text },
  };
}
const mx = (xs) => { const v = xs.filter(Number.isFinite); return v.length ? Math.max(...v) : null; };
const mn = (xs) => { const v = xs.filter(Number.isFinite); return v.length ? Math.min(...v) : null; };
/**
 * Pre-registered reported rows next to every pass rate (D-G1): per design the result-status counts, the operational-limit
 * violations and rotor-model-domain flags by name, and the VRS exposure (D-G1b: gated time-averaged 20-revolution weight-
 * seconds; diagnostics: 50-revolution window, instantaneous, Johnson-core exposure, minimum averaged descent ratio).
 */
export function exposureOf(ctx, runs) {
  const out = {};
  for (const d of ctx.designs) {
    const ms = runs.filter((s) => s.design === d).map((s) => M(ctx, s)).filter(Boolean);
    const lim = {}, dom = {};
    for (const m of ms) { const f = runFlags(m); for (const n of new Set(f.limits)) lim[n] = (lim[n] || 0) + 1; for (const n of new Set(f.domain)) dom[n] = (dom[n] || 0) + 1; }
    const v = ms.map((m) => m.vrs).filter(Boolean);
    const sc = statusCounts(ms);
    out[d] = {
      n: ms.length, status: sc, limits: lim, domain: dom,
      vrs: v.length ? {
        runsExposed: v.filter((x) => x.avgWs > 0).length, runsOverGate: ms.filter((m) => runFlags(m).domain.includes('rotor-vrs')).length,
        runsOverGateLong: v.filter((x) => x.longWs > 1.0).length, runsOverGateInstant: v.filter((x) => x.instWs > 1.0).length,
        maxAvgWs: mx(v.map((x) => x.avgWs)), maxLongWs: mx(v.map((x) => x.longWs)), maxInstWs: mx(v.map((x) => x.instWs)),
        maxCoreWs: mx(v.map((x) => x.coreWs)), minDescentRatioAvg: mn(v.map((x) => x.minDescentRatioAvg)), minDescentRatio: mn(v.map((x) => x.minDescentRatio)),
      } : null,
    };
  }
  return out;
}

/** Success counts { design: { k, n, missing } } over runs (default: D-G1 primary pass). */
function passCounts(ctx, runs, ok = dg1Ok()) {
  const c = {};
  for (const d of ctx.designs) c[d] = { k: 0, n: 0, missing: 0 };
  for (const s of runs) {
    const m = M(ctx, s);
    if (!c[s.design]) continue;
    if (!m) { c[s.design].missing++; continue; }
    c[s.design].n++;
    if (ok(m)) c[s.design].k++;
  }
  return c;
}
const fmt = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : '—');

/**
 * Rate row (Wilson rule) on the D-G1 success of crit (default: the mission criteria): primary decision with DOMAIN-only runs
 * as successes, robustness decision with them as failures; display k/n (+ the strict count where it differs).
 */
function rateRow(ctx, scenario, label, runs, metric = 'pass rate (D-G1: mission criteria, no operational-limit violation)', crit = missionOk) {
  const c = passCounts(ctx, runs, dg1Ok(crit)), cs = passCounts(ctx, runs, dg1Ok(crit, true));
  const values = {}, display = {}, n = {};
  for (const d of ctx.designs) {
    values[d] = c[d].n ? c[d].k / c[d].n : null;
    display[d] = c[d].n ? `${c[d].k}/${c[d].n}` + (cs[d].k !== c[d].k ? ` (${cs[d].k} if DOMAIN-only fail)` : '') + (c[d].missing ? ` (+${c[d].missing} missing)` : '') : '—';
    n[d] = c[d].n;
  }
  const rd = robustDecision(decideRate(c), decideRate(cs));
  return { scenario, label, metric, unit: '', better: 'high', rule: 'rate', values, display, n, decision: rd.decision, robust: rd.robust, exposure: exposureOf(ctx, runs) };
}

function energyRow(ctx, scenario, label, valuesIn, metric, unit, better = 'low', displayFn = null, notes = null, d = 1) {
  const values = {}, display = {}, n = {};
  for (const x of ctx.designs) {
    values[x] = fin(valuesIn[x]);
    display[x] = displayFn ? displayFn(x) : values[x] == null ? '—' : `${values[x].toFixed(d)}`;
    n[x] = values[x] == null ? 0 : 1;
  }
  const none = ctx.designs.filter((x) => values[x] == null);
  if (none.length && none.length < ctx.designs.length) notes = [notes, `no value for ${none.map((x) => DESIGN_SHORT[x] || x).join(', ')} (infeasible, no trim, or run missing): excluded from the decision`].filter(Boolean).join('; ');
  const dec = decideEnergy(values, better);
  return { scenario, label, metric, unit, better, rule: 'energy', values, display, n, decision: dec, robust: { established: true, basis: 'trim / composed (no flown model-domain flags)', primary: winnerText(dec), strict: winnerText(dec) }, notes };
}

/** Uncertainty-study metric of an energy-class row (attachUncertainty); exact = the row is the study's own quantity (nominal design). */
function markUc(row, metric, exact = false) { row.ucMetric = metric; row.ucExact = !!exact; return row; }

/**
 * Energy-rule row on flown runs: mean of pick(m) over the runs where it is defined (completed flights for doneWh), numerical /
 * solver failures left out; the robustness decision leaves the rotor-model-domain-flagged runs out as well (D-G1).
 */
function flownEnergyRow(ctx, scenario, label, runs, pick, metric, unit, better = 'low', d = 1) {
  const vals = {}, valsS = {}, nUsed = {}, nAll = {}, display = {}, n = {};
  for (const x of ctx.designs) {
    const ms = runs.filter((s) => s.design === x).map((s) => M(ctx, s)).filter(Boolean);
    const ok = ms.filter((m) => { const sc = scoreRun(m); return !(sc && sc.invalid) && Number.isFinite(pick(m)); });
    const okS = ok.filter((m) => !(scoreRun(m)?.modelDomain));
    vals[x] = mean(ok.map(pick)); valsS[x] = mean(okS.map(pick)); nUsed[x] = ok.length; nAll[x] = ms.length;
    display[x] = vals[x] != null ? `${vals[x].toFixed(d)} (${ok.length}/${ms.length})${okS.length !== ok.length ? ` [${fmt(valsS[x], d)} w/o DOMAIN-flagged]` : ''}` : '—';
    n[x] = ok.length;
  }
  const rd = robustDecision(decideEnergy(vals, better), decideEnergy(valsS, better));
  return { scenario, label, metric, unit, better, rule: 'energy', values: vals, display, n, decision: rd.decision, robust: rd.robust };
}

function contRow(ctx, scenario, label, runs, pick, metric, unit, better = 'low', d = 2) {
  const samples = {}, samplesS = {}, values = {}, display = {}, n = {};
  for (const x of ctx.designs) { samples[x] = []; samplesS[x] = []; }
  for (const s of runs) {
    const m = M(ctx, s);
    if (!m || !samples[s.design]) continue;
    const sc = scoreRun(m);
    if (sc && sc.invalid) continue;
    const v = pick(m);
    if (!Number.isFinite(v)) continue;
    samples[s.design].push(v);
    if (!(sc && sc.modelDomain)) samplesS[s.design].push(v);
  }
  for (const x of ctx.designs) {
    const xs = samples[x];
    values[x] = xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : null;
    display[x] = xs.length ? `${values[x].toFixed(d)} [${Math.min(...xs).toFixed(d)}–${Math.max(...xs).toFixed(d)}]${samplesS[x].length !== xs.length ? ` (${xs.length - samplesS[x].length} DOMAIN-flagged)` : ''}` : '—';
    n[x] = xs.length;
  }
  const rd = robustDecision(decideContinuous(samples, better), decideContinuous(samplesS, better));
  return { scenario, label, metric, unit, better, rule: 'continuous', values, display, n, decision: rd.decision, robust: rd.robust };
}

/** Envelope row (decideEnvelope) on the D-G1 success of crit, primary and robustness (DOMAIN-only as failures). */
function envelopeRow(ctx, scenario, label, runs, winds, crit, metric = 'max mean wind') {
  const envs = {}, pooled = {}, envsS = {}, pooledS = {}, worst = {};
  for (const d of ctx.designs) {
    const e = windEnvelope(ctx, runs, d, winds, dg1Ok(crit)), es = windEnvelope(ctx, runs, d, winds, dg1Ok(crit, true));
    envs[d] = e.env; pooled[d] = e.pooled; worst[d] = e.worstDir; envsS[d] = es.env; pooledS[d] = es.pooled;
  }
  const lab = (v) => (v == null ? `< ${winds[0]}` : `${v}`);
  const rd = robustDecision(decideEnvelope(envs, winds, pooled), decideEnvelope(envsS, winds, pooledS));
  return {
    row: {
      scenario, label, metric, unit: 'm/s', better: 'high', rule: 'envelope', values: envs,
      display: Object.fromEntries(ctx.designs.map((d) => [d, lab(envs[d]) + (envsS[d] !== envs[d] ? ` (${lab(envsS[d])} if DOMAIN-only fail)` : '')])),
      n: Object.fromEntries(ctx.designs.map((d) => [d, runs.filter((s) => s.design === d && M(ctx, s)).length])), decision: rd.decision, robust: rd.robust,
    },
    envs, envsStrict: envsS, pooled, worst,
  };
}

const byTag = (runs, pred) => runs.filter((s) => pred(s.tags || {}, s));
const mean = (xs) => { const v = xs.filter(Number.isFinite); return v.length ? v.reduce((a, b) => a + b, 0) / v.length : null; };
/**
 * Mission energy of a flight that flew the whole plan: finished, no crash and no quad-chute / transition abort. A crashed,
 * unfinished or aborted run (an abort skips the wing-borne part) has a truncated energy that would flatter the design.
 */
export const doneWh = (m) => (m && m.finished && !m.crashed && !(m.quadChutes > 0) && !(m.aborts && m.aborts.length) && Number.isFinite(m.totalWh) ? m.totalWh : null);
const tbl = (title, head, rows, note = null) => ({ title, head, rows, note });
const yes = (b) => (b == null ? '—' : b ? '✓' : '✗');

/** Trim-detail table rows shared by G1–G4 / G7 (one row per scenario × design). */
function trimDetailRows(ctx, runs, labelOf) {
  const rows = [];
  for (const s of runs) {
    const m = M(ctx, s);
    if (!m) { rows.push([labelOf(s), DESIGN_SHORT[s.design] || s.design, 'missing']); continue; }
    rows.push([
      labelOf(s), DESIGN_SHORT[s.design] || s.design, fmt(m.mtow, 2), fmt(m.hoverW, 0), fmt(m.cruiseW, 0), `${fmt(m.tw, 2)}${m.tw < 1.8 ? ' ✗' : ''}`,
      `${fmt(m.cellA, 1)}/${fmt(m.maxCellA, 0)}${m.currentLimitOk === false ? ' ✗' : ''}`, fmt(m.enduranceMin, 1), fmt(m.missionEnergyWh, 1), fmt(m.batteryMarginPct, 0),
      fmt(m.vStall, 1), m.windOk === false ? 'no trim' : fmt(m.windMarginWorst, 2), (m.reqFail || []).join(' ') || '—',
    ]);
  }
  return rows;
}
const TRIM_DETAIL_HEAD = ['scenario', 'design', 'MTOW kg', 'hover W', 'cruise W', 'T/W', 'cell A / rating', 'endurance 15 °C min', 'ref. mission Wh', 'battery margin %', 'V_s m/s', '10 m/s wind margin', 'requirement fails'];

// ------------------------------------------------------------------------------------------------ groups
export const GROUPS = {};
const defGroup = (g) => { GROUPS[g.id] = g; };

// ---- G1 payload
defGroup({
  id: 'G1', title: 'Payload (fixed hardware)', question: 'How does each design cope with less or more payload than the 1.5 kg design point, on the same motors, props and pack?',
  method: 'trim: quick evaluatePreset (power curve, endurance with sag and temperature, graded static T/W with pack sag, full-throttle cell current, 10 m/s wind hover trim, reference-mission energy with estimated transitions) and checkRequirements; flown: transition-test (30 s cruise), D-G1 scoring (validate.js mission criteria AND no operational-limit violation)',
  grid(ctx) { return { trim: ctx.quick ? [1.5, 3.0] : [0, 0.5, 1, 1.5, 2, 2.5, 3], flown: ctx.quick ? [3.0] : [0, 1.5, 2.5, 3], envs: ctx.quick ? ['calm'] : ['calm', 'w0', 'w90', 'w180'], seeds: seedsFor(ctx) }; },
  metrics: ['reference-mission energy (Wh) — deciding (trim)', 'pass rate — deciding (flown)', 'MTOW, hover / cruise W, T/W, cell current vs rating, endurance 15 °C, battery margin, V_s, wind margin, requirement status'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) {
      for (const kg of g.trim) out.push(R(ctx, { group: 'G1', scenario: `trim payload ${kg} kg`, design: d, variant: { payloadKg: kg }, method: 'trim', trim: { kind: 'design' }, env: calmEnv(), tags: { part: 'trim', kg } }));
      for (const kg of g.flown) for (const e of g.envs) for (const s of g.seeds) {
        const mission = ttMission(d, ctx);
        out.push(R(ctx, { group: 'G1', scenario: `flown payload ${kg} kg ${e}`, design: d, variant: { payloadKg: kg }, method: 'flown', env: opsEnv(e, s), mission, seed: s, expectSimS: ttExpect(mission), tags: { part: 'flown', kg, env: e } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    const trim = byTag(runs, (t) => t.part === 'trim');
    for (const kg of g.trim) {
      const rs = trim.filter((s) => s.tags.kg === kg), vals = {}, notes = [];
      for (const s of rs) { const m = M(ctx, s); vals[s.design] = m?.missionEnergyWh; if (m) { const f = (m.reqFail || []).filter((id) => id !== 'SKY3-017'); if (f.length) notes.push(`${DESIGN_SHORT[s.design]}: fails ${f.join(', ')}`); } }
      rows.push(markUc(energyRow(ctx, `payload ${kg} kg`, `payload ${kg} kg (trim)`, vals, 'reference-mission energy', 'Wh', 'low', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.missionEnergyWh)} (margin ${fmt(m.batteryMarginPct, 0)} %, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null), 'missionEnergyWh', ctx.designs.every((d) => Math.abs(nominalInfo(d).payload - kg) < 1e-9)));
    }
    tables.push(tbl('G1 trim detail (SKY3-017 fails by construction below 1.5 kg and is not listed in the row notes)', TRIM_DETAIL_HEAD, trimDetailRows(ctx, trim, (s) => `${s.tags.kg} kg`)));
    const flown = byTag(runs, (t) => t.part === 'flown');
    for (const kg of g.flown) rows.push(rateRow(ctx, `payload ${kg} kg flown`, `payload ${kg} kg, transition-test, ${g.envs.length} env × ${g.seeds.length} seeds`, flown.filter((s) => s.tags.kg === kg)));
    tables.push(tbl('G1 flown passes by environment', ['payload', 'environment', ...ctx.designs.map((d) => DESIGN_SHORT[d])],
      g.flown.flatMap((kg) => g.envs.map((e) => [`${kg} kg`, ENV_NAME[e], ...ctx.designs.map((d) => { const c = passCounts(ctx, flown.filter((s) => s.tags.kg === kg && s.tags.env === e && s.design === d))[d]; return c.n ? `${c.k}/${c.n}` : '—'; })]))));
    return { rows, tables };
  },
});

// ---- G2 empty-mass growth
defGroup({
  id: 'G2', title: 'Empty-mass growth', question: 'How sensitive is each design to the airframe coming out heavier than estimated?',
  method: 'airframe mass (MTOW − payload − battery) grown by g as a point mass at the nominal CG (builder ballast at the fuselage reference height; wiring/misc fraction grows with it; iterated to hit g exactly); trim metrics as G1; flown transition-test calm + 6.5 m/s from 90°',
  grid(ctx) { return { trim: ctx.quick ? [0, 0.3] : [0, 0.05, 0.1, 0.15, 0.2, 0.3], flown: ctx.quick ? [0.3] : [0, 0.15, 0.3], envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx) }; },
  metrics: ['reference-mission energy (Wh) — deciding (trim)', 'pass rate — deciding (flown)', 'T/W, endurance, battery margin, requirement status'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) {
      for (const gr of g.trim) out.push(R(ctx, { group: 'G2', scenario: `trim growth ${gr}`, design: d, variant: { emptyGrowth: gr }, method: 'trim', trim: { kind: 'design' }, env: calmEnv(), tags: { part: 'trim', gr } }));
      for (const gr of g.flown) for (const e of g.envs) for (const s of g.seeds) {
        const mission = ttMission(d, ctx);
        out.push(R(ctx, { group: 'G2', scenario: `flown growth ${gr} ${e}`, design: d, variant: { emptyGrowth: gr }, method: 'flown', env: opsEnv(e, s), mission, seed: s, expectSimS: ttExpect(mission), tags: { part: 'flown', gr, env: e } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    const trim = byTag(runs, (t) => t.part === 'trim');
    for (const gr of g.trim) {
      const rs = trim.filter((s) => s.tags.gr === gr), vals = {}, notes = [];
      for (const s of rs) { const m = M(ctx, s); vals[s.design] = m?.missionEnergyWh; if (m && (m.reqFail || []).length) notes.push(`${DESIGN_SHORT[s.design]}: fails ${m.reqFail.join(', ')}`); }
      rows.push(markUc(energyRow(ctx, `growth +${Math.round(gr * 100)} %`, `empty mass +${Math.round(gr * 100)} % (trim)`, vals, 'reference-mission energy', 'Wh', 'low', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.missionEnergyWh)} (margin ${fmt(m.batteryMarginPct, 0)} %, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null), 'missionEnergyWh', gr === 0));
    }
    tables.push(tbl('G2 trim detail', TRIM_DETAIL_HEAD, trimDetailRows(ctx, trim, (s) => `+${Math.round(s.tags.gr * 100)} %`)));
    const flown = byTag(runs, (t) => t.part === 'flown');
    for (const gr of g.flown) rows.push(rateRow(ctx, `growth +${Math.round(gr * 100)} % flown`, `empty +${Math.round(gr * 100)} %, transition-test calm + 6.5 m/s 90°`, flown.filter((s) => s.tags.gr === gr)));
    return { rows, tables };
  },
});

// ---- G3 battery
defGroup({
  id: 'G3', title: 'Battery pack size', question: 'Which pack does each design need, and what does a bigger or smaller pack do to endurance, CG and stability?',
  method: 'same P45B cells, 6S3P … 6S6P, battery position fixed (CG moves with the pack mass); trim metrics as G1 plus cold endurance (cold-soaked / pre-warmed, coldEnduranceStudy); flown transition-test calm at 3P and 6P',
  grid(ctx) { return { trim: ctx.quick ? [3, 6] : [3, 4, 5, 6], flown: ctx.quick ? [6] : [3, 6], seeds: seedsFor(ctx) }; },
  metrics: ['cruise endurance at 15 °C (min, after VTOL segments and 20 % reserve) — deciding (trim)', 'pass rate — deciding (flown)', 'CG shift, static margin, packaging, −10 °C endurance; smallest pack meeting 45 min'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) {
      for (const P of g.trim) out.push(R(ctx, { group: 'G3', scenario: `trim 6S${P}P`, design: d, variant: { batteryP: P }, method: 'trim', trim: { kind: 'design' }, env: calmEnv(), tags: { part: 'trim', P } }));
      for (const P of g.flown) for (const s of g.seeds) {
        const mission = ttMission(d, ctx);
        out.push(R(ctx, { group: 'G3', scenario: `flown 6S${P}P calm`, design: d, variant: { batteryP: P }, method: 'flown', env: calmEnv(), mission, seed: s, expectSimS: ttExpect(mission), tags: { part: 'flown', P } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    const trim = byTag(runs, (t) => t.part === 'trim');
    for (const P of g.trim) {
      const rs = trim.filter((s) => s.tags.P === P), vals = {};
      for (const s of rs) vals[s.design] = M(ctx, s)?.enduranceMin;
      rows.push(energyRow(ctx, `6S${P}P`, `6S${P}P pack (trim)`, vals, 'cruise endurance 15 °C', 'min', 'high', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.enduranceMin)} (MTOW ${fmt(m.mtow, 2)} kg, SM ${fmt(m.staticMarginPct, 0)} %)` : '—'; }));
    }
    tables.push(tbl('G3 pack detail', ['pack', 'design', 'MTOW kg', 'pack Wh', 'CG shift cm (+fwd)', 'static margin % MAC', 'packaging', 'T/W', 'endurance 15 °C', '−10 °C soaked', '−10 °C pre-warmed', 'ref. mission Wh', 'margin %', 'fails'],
      trim.map((s) => { const m = M(ctx, s); return m ? [`6S${s.tags.P}P`, DESIGN_SHORT[s.design], fmt(m.mtow, 2), fmt(m.batteryWh, 0), fmt(m.cgShiftCm, 1), fmt(m.staticMarginPct, 1), m.packagingOk ? '✓' : `✗ ${(m.packagingIssues || []).join('; ')}`, fmt(m.tw, 2), fmt(m.enduranceMin), fmt(m.enduranceColdMin), fmt(m.enduranceColdWarmMin), fmt(m.missionEnergyWh), fmt(m.batteryMarginPct, 0), (m.reqFail || []).join(' ') || '—'] : [`6S${s.tags.P}P`, s.design, 'missing']; })));
    // smallest pack meeting 45 min (+20 % reserve is inside the endurance definition)
    const smallest = (d, key) => { for (const P of g.trim) { const m = M(ctx, trim.find((s) => s.design === d && s.tags.P === P) || {}); if (m && m[key] >= 45) return `6S${P}P (${fmt(m[key])} min)`; } return `none ≤ 6S${g.trim[g.trim.length - 1]}P`; };
    tables.push(tbl('G3 smallest pack meeting 45 min cruise with 20 % reserve', ['design', '15 °C', '−10 °C cold-soaked', '−10 °C pre-warmed (+20 °C)'], ctx.designs.map((d) => [DESIGN_SHORT[d], smallest(d, 'enduranceMin'), smallest(d, 'enduranceColdMin'), smallest(d, 'enduranceColdWarmMin')])));
    const flown = byTag(runs, (t) => t.part === 'flown');
    for (const P of g.flown) rows.push(rateRow(ctx, `6S${P}P flown`, `6S${P}P transition-test calm`, flown.filter((s) => s.tags.P === P)));
    return { rows, tables };
  },
});

// ---- G4 size
defGroup({
  id: 'G4', title: 'Airframe size', question: 'How do the designs respond to a geometrically smaller / larger airframe, or only a shorter / longer wing, on the same propulsion?',
  method: 'geometric scale k of wing, tail, fuselage, booms, rotor and gear positions (scaleAirframe: lengths ×k, tail areas ×k², structural masses from the builder\'s densities; motors, props, pod offsets, tube diameters, payload bay / battery / avionics boxes fixed); span-only sweep (outer panels longer / shorter, chords fixed); trim metrics + SKY3-012 prop clearance + SKY3-014 transport + internal packaging; flown transition-test calm + 6.5 m/s 90° at the extremes',
  grid(ctx) { return { scale: ctx.quick ? [0.85, 1.15] : [0.85, 0.92, 1, 1.08, 1.15], span: ctx.quick ? [0.3] : [-0.3, -0.15, 0, 0.15, 0.3], flownScale: ctx.quick ? [1.15] : [0.85, 1.15], flownSpan: ctx.quick ? [] : [-0.3, 0.3], envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx) }; },
  metrics: ['reference-mission energy (Wh) — deciding (trim)', 'pass rate — deciding (flown)', 'MTOW, V_s, static margin, prop clearance, transport, packaging, requirement status'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    const vs = [...g.scale.map((k) => ({ v: { scale: k }, lab: `scale ×${k}`, kind: 'scale', val: k })), ...g.span.map((x) => ({ v: { spanDelta: x }, lab: `span ${x >= 0 ? '+' : ''}${x} m`, kind: 'span', val: x }))];
    for (const d of ctx.designs) {
      for (const x of vs) out.push(R(ctx, { group: 'G4', scenario: `trim ${x.lab}`, design: d, variant: x.v, method: 'trim', trim: { kind: 'design' }, env: calmEnv(), tags: { part: 'trim', kind: x.kind, val: x.val, lab: x.lab } }));
      const fl = [...g.flownScale.map((k) => ({ v: { scale: k }, lab: `scale ×${k}` })), ...g.flownSpan.map((x) => ({ v: { spanDelta: x }, lab: `span ${x >= 0 ? '+' : ''}${x} m` }))];
      for (const x of fl) for (const e of g.envs) for (const s of g.seeds) {
        const mission = ttMission(d, ctx);
        out.push(R(ctx, { group: 'G4', scenario: `flown ${x.lab} ${e}`, design: d, variant: x.v, method: 'flown', env: opsEnv(e, s), mission, seed: s, expectSimS: ttExpect(mission), tags: { part: 'flown', lab: x.lab, env: e } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), rows = [], tables = [];
    const trim = byTag(runs, (t) => t.part === 'trim');
    const labs = [...new Set(trim.map((s) => s.tags.lab))];
    for (const lab of labs) {
      const rs = trim.filter((s) => s.tags.lab === lab), vals = {}, notes = [];
      for (const s of rs) { const m = M(ctx, s); vals[s.design] = m?.missionEnergyWh; if (m && (m.reqFail || []).length) notes.push(`${DESIGN_SHORT[s.design]}: fails ${m.reqFail.join(', ')}`); if (m && m.packagingOk === false) notes.push(`${DESIGN_SHORT[s.design]}: packaging ✗`); }
      rows.push(markUc(energyRow(ctx, lab, `${lab} (trim)`, vals, 'reference-mission energy', 'Wh', 'low', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.missionEnergyWh)} (V_s ${fmt(m.vStall)}, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null), 'missionEnergyWh', lab === 'scale ×1' || lab === 'span 0 m' || lab === 'span +0 m'));
    }
    tables.push(tbl('G4 geometry checks', ['variant', 'design', 'MTOW kg', 'span m', 'wing m²', 'V_s m/s', 'SM % MAC', 'prop clearance (struct / ground / rotor mm)', 'SKY3-012', 'SKY3-014 transport', 'packaging', 'endurance min', 'fails'],
      trim.map((s) => { const m = M(ctx, s); return m ? [s.tags.lab, DESIGN_SHORT[s.design], fmt(m.mtow, 2), fmt(m.span, 2), fmt(m.wingArea, 3), fmt(m.vStall), fmt(m.staticMarginPct, 1), `${fmt(m.clearanceStructMm, 0)} / ${fmt(m.clearanceGroundMm, 0)} / ${fmt(m.clearanceRotorMm, 0)}`, yes(m.propClearanceOk), m.transportOk ? '✓' : `✗ ${(m.transportFailures || []).slice(0, 2).join('; ')}`, m.packagingOk ? '✓' : `✗ ${(m.packagingIssues || []).join('; ')}`, fmt(m.enduranceMin), (m.reqFail || []).join(' ') || '—'] : [s.tags.lab, s.design, 'missing']; })));
    tables.push(tbl('G4 trim detail', TRIM_DETAIL_HEAD, trimDetailRows(ctx, trim, (s) => s.tags.lab)));
    const flown = byTag(runs, (t) => t.part === 'flown');
    for (const lab of [...new Set(flown.map((s) => s.tags.lab))]) rows.push(rateRow(ctx, `${lab} flown`, `${lab}, transition-test calm + 6.5 m/s 90°`, flown.filter((s) => s.tags.lab === lab)));
    return { rows, tables };
  },
});

// ---- G5 cruise speed
defGroup({
  id: 'G5', title: 'Cruise speed', question: 'Which design is cheapest per km at each cruise speed, and where are the best-range / best-endurance speeds?',
  method: 'trim: airplane-mode power over 13 … 24 m/s (powerCurve), Wh/km = P/(3.6 V), endurance and range with the estimated VTOL segments and 20 % reserve; best speeds constrained to ≥ 1.25 V_s; flown: transition-test with a 60 s cruise at 15/17/20/22 m/s, calm, energy sensors (no pitot calibration error), energy-corrected steady cruise power vs trim',
  grid(ctx) { return { speeds: ctx.quick ? [15, 20] : [13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24], flown: ctx.quick ? [20] : [15, 17, 20, 22], seeds: seedsFor(ctx) }; },
  metrics: ['Wh/km (airplane mode, trim) — deciding', 'pass rate (flown)', 'endurance, range, V_be, V_br, flown vs trim cruise power'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) {
      out.push(R(ctx, { group: 'G5', scenario: 'trim speed sweep', design: d, method: 'trim', trim: { kind: 'speeds', speeds: g.speeds }, env: calmEnv(), tags: { part: 'trim' } }));
      for (const V of g.flown) for (const s of g.seeds) {
        const mission = { type: 'transition-test', opts: { cruiseSpeed: V, cruiseTime: ctx.quick ? 20 : 60 } };
        out.push(R(ctx, { group: 'G5', scenario: `flown ${V} m/s`, design: d, method: 'flown', env: calmEnv(), mission, seed: s, sensors: ENERGY_SENSORS, maxTime: 360, expectSimS: ttExpect(mission), tags: { part: 'flown', V } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    const trimOf = (d) => M(ctx, runs.find((s) => s.tags.part === 'trim' && s.design === d) || {});
    for (const V of g.speeds) {
      const vals = {};
      for (const d of ctx.designs) { const t = trimOf(d); vals[d] = t?.rows.find((r) => r.V === V)?.whPerKm ?? null; }
      rows.push(energyRow(ctx, `${V} m/s`, `${V} m/s (trim)`, vals, 'cruise energy per km', 'Wh/km', 'low', (d) => { const r = trimOf(d)?.rows.find((x) => x.V === V); return r && r.whPerKm != null ? `${fmt(r.whPerKm, 2)} (${fmt(r.P, 0)} W, ${fmt(r.enduranceMin, 0)} min, ${fmt(r.rangeKm, 0)} km)` : r ? `below stall (V/V_s ${fmt(r.speedMargin, 2)})` : '—'; }, null, 2));
    }
    tables.push(tbl('G5 best speeds (trim; constrained to ≥ 1.25 V_s of the trim power curve)', ['design', 'V_s m/s (trim)', 'V_be m/s', 'P(V_be) W', 'endurance at V_be min', 'V_br m/s', 'Wh/km at V_br', 'range at V_br km', 'unconstrained V_be / V_br', 'controller floor m/s (1.25 V_s,ctrl)'],
      ctx.designs.map((d) => { const t = trimOf(d); return t ? [DESIGN_SHORT[d], fmt(t.vStall), fmt(t.bestEndurance?.V), fmt(t.bestEndurance?.P, 0), fmt(t.bestEndurance?.enduranceMin), fmt(t.bestRange?.V), fmt(t.bestRange?.whPerKm, 2), fmt(t.bestRange?.rangeKm, 0), `${fmt(t.bestEnduranceUnconstrained?.V)} / ${fmt(t.bestRangeUnconstrained?.V)}`, fmt(controllerMinSpeed(d))] : [d, 'missing']; }),
      'Controller floor: the fixed-wing airspeed-setpoint floor of each design\'s autopilot (1.25 × the builder\'s V_s, which is above the trim power curve\'s V_s; + 1.5 σ_V of turbulence / sensor noise in flight). A commanded speed below it is flown at the floor (see the flown table); trim speeds below it are airframe capability the autopilot as configured does not use.'));
    const bestE = {}, bestR = {};
    for (const d of ctx.designs) { const t = trimOf(d); bestE[d] = t?.bestEndurance?.enduranceMin; bestR[d] = t?.bestRange?.rangeKm; }
    rows.push(energyRow(ctx, 'best endurance', 'maximum endurance at V_be (trim)', bestE, 'cruise endurance at V_be', 'min', 'high'));
    rows.push(energyRow(ctx, 'best range', 'maximum range at V_br (trim)', bestR, 'range at V_br', 'km', 'high'));
    const flown = byTag(runs, (t) => t.part === 'flown');
    for (const V of g.flown) rows.push(rateRow(ctx, `${V} m/s flown`, `${V} m/s commanded, transition-test (60 s cruise) calm`, flown.filter((s) => s.tags.V === V)));
    // flown airspeed over the SAME window as the steady power (last half of the main cruise): the minimum of the 0.5 s-
    // filtered airspeed there (summary cruiseSpeedMargin × V_s,ctrl(ρ); calm 15 °C sea level, nominal plant) — a lower
    // bound within ≈ 0.1 m/s of the window mean (re-flown: 15.37 vs 15.46, 21.94 vs 22.01 m/s). The whole-phase mean
    // (distance / duration) is biased by the speed change after the transition (21.56 m/s for a steady 22.0).
    const flownV = (m, d) => (Number.isFinite(m?.speedMargin) && nominalInfo(d).vStallCtrl > 0 ? m.speedMargin * nominalInfo(d).vStallCtrl : null);
    const trimP = (d, V) => { const rs = (trimOf(d)?.rows || []).filter((r) => Number.isFinite(r.P)); for (let i = 1; i < rs.length; i++) if (rs[i - 1].V <= V && V <= rs[i].V) return rs[i - 1].P + ((rs[i].P - rs[i - 1].P) * (V - rs[i - 1].V)) / (rs[i].V - rs[i - 1].V); return null; };
    tables.push(tbl('G5 flown energy-corrected steady cruise power vs trim at the flown airspeed', ['commanded speed', ...ctx.designs.map((d) => `${DESIGN_SHORT[d]}: flown m/s (steady-window min), flown W (trim W at that speed, Δ %)`)],
      g.flown.map((V) => [`${V} m/s`, ...ctx.designs.map((d) => { const ms = flown.filter((s) => s.design === d && s.tags.V === V).map((s) => M(ctx, s)).filter(Boolean); const f = mean(ms.map((m) => m.cruiseW)), vf = mean(ms.map((m) => flownV(m, d))); const t = Number.isFinite(vf) ? trimP(d, vf) : null; return f != null ? `${fmt(vf, 2)} m/s, ${fmt(f, 0)} W (${fmt(t, 0)}, ${t ? fmt(100 * (f / t - 1), 1) : '—'} %)` : '—'; })]),
      'Flown airspeed = minimum of the 0.5 s-filtered airspeed over the steady window (last half of the cruise, the window of the steady power); it is within ≈ 0.1 m/s below the window mean. A commanded speed below the controller floor is flown at the floor (+ 1.5 σ_V): "15 m/s" is ≈ 15.4–15.5 m/s for tilt-2p2 / quadplane and ≈ 17.3–17.4 m/s for the tailsitter (its 15 and 17 m/s runs are the same flight).'));
    return { rows, tables };
  },
});

// ---- G6 mission plans (composed energy, verified against full flown plans)
const G6_HOLD_CMD_S = 8;   // basis A commanded holds: 4 s after the climb + 4 s before the landing
const G6_SURVEY_R = 120;  // survey loiter radius (m)
/**
 * Plan speeds of the speed-optimal plans: the trim-optimal speed (constrained to ≥ 1.25 V_s of the trim power curve),
 * raised to the lowest speed the design's own controller flies (controllerMinSpeed; in the survey turn with its load
 * factor) — a plan is composed and flown at the speed the aircraft actually holds, the same rule for every design.
 */
function g6Speeds(d, b) {
  if (!b) return { survey: null, range: null };
  const fl = controllerMinSpeed(d), flT = controllerMinSpeed(d, G6_SURVEY_R);
  const up = (v, f) => Math.round(Math.max(v, Number.isFinite(f) ? f : -Infinity) * 10) / 10;
  return { survey: up(b.vBestEndurance, flT), range: up(b.vBestRange, fl), floor: fl, floorTurn: flT };
}
function g6BasisSpecs(ctx, d) {
  const Vd = designSpeed(d), out = {};
  out.trim = R(ctx, { group: 'G6', scenario: 'trim basis', design: d, method: 'trim', trim: { kind: 'basis', extraSpeeds: [controllerMinSpeed(d), controllerMinSpeed(d, G6_SURVEY_R)] }, tags: { part: 'basis-trim' } });
  const A = { type: 'transition-test', opts: { cruiseSpeed: Vd, cruiseTime: 30 } };
  out.A = R(ctx, { group: 'G6', scenario: 'basis A: transition-test at design speed', design: d, method: 'flown', env: calmEnv(), mission: A, seed: 0, sensors: ENERGY_SENSORS, expectSimS: 105, tags: { part: 'basisA' } });
  if (!ctx.quick) {
    const A22 = { type: 'transition-test', opts: { cruiseSpeed: 22, cruiseTime: 30 } };
    out.A22 = R(ctx, { group: 'G6', scenario: 'basis A22: transition-test at 22 m/s', design: d, method: 'flown', env: calmEnv(), mission: A22, seed: 0, sensors: ENERGY_SENSORS, expectSimS: 105, tags: { part: 'basisA22' } });
  }
  const B = { type: 'delivery', opts: { legs: 1, legDistance: ctx.quick ? 800 : 1500, groundTime: 0, cruiseSpeed: Vd } };
  out.B = R(ctx, { group: 'G6', scenario: 'basis B: one delivery leg', design: d, method: 'flown', env: calmEnv(), mission: B, seed: 0, sensors: ENERGY_SENSORS, maxTime: 500, expectSimS: 200, tags: { part: 'basisB' } });
  return out;
}

/** Per-design composition inputs: trim basis + flown segment energies (null parts while runs are missing). */
function g6Model(ctx, d) {
  const sp = g6BasisSpecs(ctx, d);
  const basis = M(ctx, sp.trim), A = M(ctx, sp.A), B = M(ctx, sp.B), A22 = sp.A22 ? M(ctx, sp.A22) : null;
  const okFlight = (m) => m && m.finished && !m.crashed;
  const out = { basis, specs: sp, seg: null, seg22: null, missing: [] };
  if (!basis) out.missing.push('trim basis');
  if (!okFlight(A)) out.missing.push(A ? 'basis A did not finish' : 'basis A');
  if (B && !okFlight(B)) out.missing.push('basis B did not finish');
  if (basis && okFlight(A)) out.seg = segmentEnergies(A.phases, basis.fw[basis.Vd]?.P, G6_HOLD_CMD_S, okFlight(B) ? B.phases : null);
  if (basis && okFlight(A22) && basis.fw[22]) out.seg22 = segmentEnergies(A22.phases, basis.fw[22].P, G6_HOLD_CMD_S, okFlight(B) ? B.phases : null);
  if (out.seg22 && out.seg) { out.seg22.E_CAP = out.seg.E_CAP; out.seg22.t_CAP = out.seg.t_CAP; }
  // a basis flight that completed but failed a validate.js check still gives valid segment energies; the plans built
  // on it are flagged (the energy is what the design needs, the flight itself was not within the pass criteria)
  const vf = (m, lab) => (m && m.pass === false ? `${lab} flight failed validate.js (${(m.failures || []).join(', ')})` : null);
  out.basisWarn = { A: vf(A, 'basis A'), A22: vf(A22, 'basis A22'), B: vf(B, 'basis B') };
  return out;
}
/** validate.js failures of the basis flights a plan's composition rests on (G6 notes). */
const g6PlanWarnings = (mod, p) => [p.basis22 ? mod.basisWarn?.A22 : mod.basisWarn?.A, mod.basisWarn?.B].filter(Boolean);

/** Cold (−10 °C) composition options: trimmed cold powers, VTOL segments scaled by the hover-power ratio. */
function g6ColdOpts(basis) {
  const cb = { ...basis, fw: basis.fwCold, rho: basis.rhoCold };
  return { powerAt: (V) => basis.fwCold[V], hoverScale: basis.hoverWCold / basis.hoverW, loiterPowerAt: (V, Rr) => loiterPower(cb, V, Rr) };
}

/** Mission plans of one design (definitions are fixed; max-range / hover-only durations follow from the battery). */
function g6Plans(ctx, d, mod) {
  const Vd = designSpeed(d), b = mod.basis, seg = mod.seg, sp = g6Speeds(d, b);
  const P = [
    { id: 'reference', label: 'reference: 45 min cruise at design speed', type: 'transition-test', opts: { cruiseSpeed: Vd, cruiseTime: 2700, hoverTime: 4 }, metric: 'energy' },
    { id: 'short-hop', label: 'short hop: 2 × 5 km with a landing', type: 'delivery', opts: { legs: 2, legDistance: 5000, groundTime: 0, cruiseSpeed: Vd }, metric: 'energy' },
    { id: 'delivery', label: 'delivery: 3 legs × 4 km, landing at each stop', type: 'delivery', opts: { legs: 3, legDistance: 4000, groundTime: 0, cruiseSpeed: Vd }, metric: 'energy' },
    { id: 'inspection', label: 'inspection: 3 stations × 120 s hover, 2 km legs, cruise home', type: 'inspection', opts: { stations: 3, stationHover: 120, legDistance: 2000, cruiseSpeed: Vd }, metric: 'energy' },
    { id: 'survey', label: 'survey: 60 min loiter (r 120 m) at V_be, ≥ the controller\'s turn floor', type: 'survey', opts: b ? { cruiseSpeed: sp.survey, loiterRadius: G6_SURVEY_R, loiterTime: 3600 } : null, metric: 'energy' },
    { id: 'dash', label: 'high-speed dash: 30 min at 22 m/s', type: 'transition-test', opts: { cruiseSpeed: 22, cruiseTime: 1800, hoverTime: 4 }, metric: 'energy', basis22: true },
    { id: 'go-around', label: 'go-around: reference + one aborted landing', type: 'go-around', opts: { cruiseSpeed: Vd, cruiseTime: 2700, goAroundTime: 30 }, metric: 'energy' },
    { id: 'max-range', label: 'max range: cruise at V_br (≥ the controller\'s floor) to the 20 % reserve', type: 'transition-test', opts: null, metric: 'range', V: sp.range },
    { id: 'hover-only', label: 'hover-only: hover to the 20 % reserve', type: 'hover-endurance', opts: null, metric: 'hoverMin' },
  ];
  if (b && seg) {
    const mr = P.find((p) => p.id === 'max-range'), ho = P.find((p) => p.id === 'hover-only');
    const vbr = sp.range, pbr = b.fw[vbr]?.P;
    if (Number.isFinite(pbr)) {
      const c0 = composePlanEnergy(buildMission('transition-test', { cruiseSpeed: vbr, cruiseTime: 0, hoverTime: 4 }), seg, b);
      const f = planFeasibility(c0, b.battery, seg.P_H, 15, null, vbr, pbr);
      mr.availMin = f.availCruiseMin;
      mr.opts = { cruiseSpeed: vbr, cruiseTime: Math.max(10, Math.floor((f.availCruiseMin * 60) / 10) * 10), hoverTime: 4 };
    }
    const h0 = composePlanEnergy(buildMission('hover-endurance', { hoverTime: 0 }), seg, b);
    const fh = planFeasibility(h0, b.battery, seg.P_H, 15, null, 1, seg.P_H);
    ho.availMin = fh.availCruiseMin;
    ho.opts = { hoverTime: Math.max(10, Math.floor((fh.availCruiseMin * 60) / 10) * 10) };
  }
  if (ctx.quick) {
    P.push({ id: 'reference-short', label: 'quick check: reference with a 2 min cruise', type: 'transition-test', opts: { cruiseSpeed: Vd, cruiseTime: 120, hoverTime: 4 }, metric: 'energy', quickOnly: true });
    P.push({ id: 'delivery-short', label: 'quick check: 2 delivery legs × 0.8 km', type: 'delivery', opts: { legs: 2, legDistance: 800, groundTime: 0, cruiseSpeed: Vd }, metric: 'energy', quickOnly: true });
  }
  return P;
}

/** Compose one plan (15 °C and −10 °C cold-soaked) with feasibility. */
function g6Compose(mod, plan) {
  const b = mod.basis, seg = plan.basis22 && mod.seg22 ? mod.seg22 : mod.seg;
  if (!b || !seg || !plan.opts) return null;
  const items = buildMission(plan.type, plan.opts);
  const basisSpeed = plan.basis22 && mod.seg22 ? 22 : b.Vd;
  const comp = composePlanEnergy(items, seg, b, { basisSpeed });
  const co = g6ColdOpts(b);
  const compCold = composePlanEnergy(items, seg, b, { basisSpeed, ...co });
  const V = plan.opts.cruiseSpeed ?? b.Vd;
  const feas = planFeasibility(comp, b.battery, seg.P_H, 15, null, V);
  const feasCold = planFeasibility(compCold, b.battery, seg.P_H * co.hoverScale, -10, null, V);
  return { items: items.length, comp, compCold, feas, feasCold, seg };
}

defGroup({
  id: 'G6', title: 'Mission plans', question: 'Which design needs the least energy for each kind of mission, which missions are feasible with the 20 % reserve (15 °C, −10 °C cold-soaked), and at how much extra hover / transitions / distance does the energy ranking flip?',
  method: 'composed energy: per-design segment energies from flown calm missions (basis A transition-test at the design speed and at 22 m/s: take-off, hover power, front transition to steady cruise, back transition, landing; basis B one delivery leg: station capture after the back transition) + trimmed airplane-mode / loiter power at the plan speed (loiter: coordinated-turn induced-drag increase), summed item by item over buildMission\'s plan; verified against full flown plans (every plan on tilt-2p2, the reference plan on all three); feasibility with the battery model (sag, temperature; −10 °C pack cold-soaked with self-heating, cold powers trimmed at −10 °C)',
  grid(ctx) { return { plans: ['reference', 'short-hop', 'delivery', 'inspection', 'survey', 'dash', 'go-around', 'max-range', 'hover-only'], verify: ctx.quick ? ['reference-short', 'delivery-short'] : 'all plans on tilt-2p2 + reference on all' }; },
  metrics: ['plan energy (Wh, composed) — deciding for energy plans', 'range (km) — max-range plan', 'hover minutes — hover-only plan', 'mission time, battery margin, feasible at 15 °C and −10 °C cold-soaked', 'crossovers: extra hover minutes, extra transition pairs, cruise distance'],
  expand(ctx) {
    const out = [];
    for (const d of ctx.designs) { const b = g6BasisSpecs(ctx, d); out.push(...Object.values(b)); }
    // campaign-3 (audit G12): the trim reference-mission energy of the nominal design (same key as G1's design-point trim) is
    // compared with the FLOWN 45-min reference plan below (it used to be compared with stored constants)
    for (const d of ctx.designs) out.push(R(ctx, { group: 'G6', scenario: 'trim nominal (reference-mission energy estimate)', design: d, variant: {}, method: 'trim', trim: { kind: 'design' }, env: calmEnv(), tags: { part: 'trim-nominal' } }));
    const verifier = ctx.designs.includes('tilt-2p2') ? 'tilt-2p2' : ctx.designs[0];
    for (const d of ctx.designs) {
      const mod = g6Model(ctx, d);
      for (const p of g6Plans(ctx, d, mod)) {
        if (!p.opts) continue;
        const want = ctx.quick ? (p.quickOnly && d === ctx.designs[0]) : (!p.quickOnly && (d === verifier || p.id === 'reference'));
        if (!want) continue;
        const c = g6Compose(mod, p);
        // maxTime from the plan alone (runMission's default rule), so the run key does not depend on the basis results
        const estPlan = estimateMissionTime(buildMission(p.type, p.opts), p.opts);
        const maxTime = Math.round(Math.max(400, 1.5 * estPlan + 300));
        out.push(R(ctx, { group: 'G6', scenario: `verify ${p.id}`, design: d, method: 'flown', env: calmEnv(), mission: { type: p.type, opts: p.opts }, seed: 0, sensors: ENERGY_SENSORS, maxTime, expectSimS: c ? c.comp.timeS : estPlan, tags: { part: 'verify', plan: p.id } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const rows = [], tables = [], notes = [];
    const mods = Object.fromEntries(ctx.designs.map((d) => [d, g6Model(ctx, d)]));
    for (const d of ctx.designs) if (mods[d].missing.length) notes.push(`${DESIGN_SHORT[d]}: ${mods[d].missing.join(', ')}`);
    const plans = Object.fromEntries(ctx.designs.map((d) => [d, g6Plans(ctx, d, mods[d])]));
    const comp = {};
    for (const d of ctx.designs) { comp[d] = {}; for (const p of plans[d]) comp[d][p.id] = g6Compose(mods[d], p); }
    const planIds = plans[ctx.designs[0]].filter((p) => !p.quickOnly).map((p) => p.id);
    const feasTxt = (f) => (f ? `${f.feasible ? '✓' : '✗'} ${f.marginPct >= 0 ? '+' : ''}${fmt(f.marginPct, 0)} %` : '—');
    for (const id of planIds) {
      const plan = plans[ctx.designs[0]].find((p) => p.id === id);
      if (plan.metric === 'energy') {
        const vals = {};
        for (const d of ctx.designs) vals[d] = comp[d][id]?.comp.energyWh;
        rows.push(energyRow(ctx, id, plan.label, vals, 'plan energy (composed)', 'Wh', 'low', (d) => { const c = comp[d][id]; const w = g6PlanWarnings(mods[d], plans[d].find((p) => p.id === id)); return c ? `${fmt(c.comp.energyWh)} (${fmt(c.comp.timeS / 60, 0)} min; 15 °C ${feasTxt(c.feas)}; −10 °C ${feasTxt(c.feasCold)})${w.length ? ` ⚠ ${w.join('; ')}` : ''}` : '—'; }));
      } else if (plan.metric === 'range') {
        const v = {}, vc = {};
        for (const d of ctx.designs) {
          const pl = plans[d].find((p) => p.id === id), b = mods[d].basis, seg = mods[d].seg, V = pl.V;
          v[d] = Number.isFinite(pl.availMin) && Number.isFinite(V) ? (pl.availMin * 60 * V) / 1000 : null;
          if (b && seg && Number.isFinite(V) && b.fwCold[V]) {
            const co = g6ColdOpts(b);
            const c0 = composePlanEnergy(buildMission('transition-test', { cruiseSpeed: V, cruiseTime: 0, hoverTime: 4 }), seg, b, co);
            const f = planFeasibility(c0, b.battery, seg.P_H * co.hoverScale, -10, null, V, b.fwCold[V].P);
            vc[d] = (f.availCruiseMin * 60 * V) / 1000;
          } else vc[d] = null;
        }
        rows.push(energyRow(ctx, 'max-range', `${plan.label} (15 °C)`, v, 'range', 'km', 'high', (d) => { const pl = plans[d].find((p) => p.id === id), b = mods[d].basis; return v[d] != null ? `${fmt(v[d])} km at ${fmt(pl.V)} m/s (trim V_br ${fmt(b?.vBestRange)})` : '—'; }));
        rows.push(energyRow(ctx, 'max-range cold', `${plan.label} (−10 °C cold-soaked)`, vc, 'range', 'km', 'high'));
      } else if (plan.metric === 'hoverMin') {
        const v = {}, vc = {};
        for (const d of ctx.designs) {
          const pl = plans[d].find((p) => p.id === id), b = mods[d].basis, seg = mods[d].seg;
          v[d] = Number.isFinite(pl.availMin) ? pl.availMin : null;
          if (b && seg) {
            const co = g6ColdOpts(b), pH = seg.P_H * co.hoverScale;
            const h0 = composePlanEnergy(buildMission('hover-endurance', { hoverTime: 0 }), seg, b, co);
            vc[d] = planFeasibility(h0, b.battery, pH, -10, null, 1, pH).availCruiseMin;
          } else vc[d] = null;
        }
        rows.push(energyRow(ctx, 'hover-only', `${plan.label} (15 °C)`, v, 'hover endurance', 'min', 'high'));
        rows.push(energyRow(ctx, 'hover-only cold', `${plan.label} (−10 °C cold-soaked)`, vc, 'hover endurance', 'min', 'high'));
      }
    }
    // plan table
    tables.push(tbl('G6 composed plan energies and feasibility (20 % reserve)', ['plan', 'design', 'energy Wh', 'time min', 'VTOL share', 'counts (TO/front/back/land)', '15 °C', '−10 °C cold-soaked', 'notes'],
      planIds.flatMap((id) => ctx.designs.map((d) => { const c = comp[d][id]; return c ? [id, DESIGN_SHORT[d], fmt(c.comp.energyWh), fmt(c.comp.timeS / 60, 1), `${fmt((100 * c.comp.vtolWh) / c.comp.energyWh, 0)} %`, `${c.comp.counts.takeoff}/${c.comp.counts.front}/${c.comp.counts.back}/${c.comp.counts.land}`, feasTxt(c.feas), feasTxt(c.feasCold), [...new Set([...c.comp.notes, ...g6PlanWarnings(mods[d], plans[d].find((p) => p.id === id))])].join('; ') || '—'] : [id, DESIGN_SHORT[d], '—']; }))));
    tables.push(tbl('G6 segment energies (flown basis, calm 15 °C, energy sensors, seed 0)', ['design', 'take-off Wh (s)', 'hover W', 'front Wh (to steady cruise)', 'back Wh', 'station capture Wh (s)', 'landing Wh (s)', 'cruise W at V_d', 'Wh/km at V_d', 'front / back distance m'],
      ctx.designs.map((d) => { const s = mods[d].seg, b = mods[d].basis; return s ? [DESIGN_SHORT[d], `${fmt(s.E_TO, 2)} (${fmt(s.t_TO, 1)})`, fmt(s.P_H, 0), fmt(s.E_FT, 2), fmt(s.E_BT, 2), s.E_CAP != null ? `${fmt(s.E_CAP, 2)} (${fmt(s.t_CAP, 1)})` : '—', `${fmt(s.E_LD, 2)} (${fmt(s.t_LD, 1)})`, fmt(s.pTrim, 1), fmt(s.pTrim / (3.6 * b.Vd), 2), `${fmt(s.dF, 0)} / ${fmt(s.dB, 0)}`] : [DESIGN_SHORT[d], 'missing']; })));
    // verification
    const ver = [];
    const vruns = this.expand(ctx).filter((s) => s.tags.part === 'verify');
    for (const s of vruns) {
      const m = M(ctx, s), pl = plans[s.design].find((p) => p.id === s.tags.plan);
      const c = pl ? g6Compose(mods[s.design], { ...pl, opts: s.mission.opts }) : null;
      const err = m && c && m.finished ? c.comp.energyWh / m.totalWh - 1 : null;
      ver.push({ plan: s.tags.plan, design: s.design, composedWh: c?.comp.energyWh ?? null, flownWh: m?.totalWh ?? null, errPct: err != null ? 100 * err : null, finished: m ? m.finished : null, composedMin: c ? c.comp.timeS / 60 : null, flownMin: m ? m.missionTimeS / 60 : null, ok: err != null ? Math.abs(err) <= RULES.verifyTolFrac : null });
    }
    tables.push(tbl(`G6 verification: composed vs full flown plan (flag > ${100 * RULES.verifyTolFrac} %)`, ['plan', 'design', 'composed Wh', 'flown Wh', 'error %', 'composed / flown min', 'within tolerance'],
      ver.map((v) => [v.plan, DESIGN_SHORT[v.design], fmt(v.composedWh), fmt(v.flownWh), fmt(v.errPct, 2), `${fmt(v.composedMin, 1)} / ${fmt(v.flownMin, 1)}`, v.finished === false ? '✗ flight did not finish' : yes(v.ok)])));
    // audit G12: trim reference-mission energy (quick evaluatePreset, estimated transitions) vs the FLOWN 45-min reference plan
    const exp = this.expand(ctx);
    const referenceCheck = ctx.designs.map((d) => {
      const t = M(ctx, exp.find((s) => s.design === d && s.tags.part === 'trim-nominal') || {});
      const f = M(ctx, vruns.find((s) => s.design === d && s.tags.plan === 'reference') || {});
      const v = ver.find((x) => x.design === d && x.plan === 'reference');
      const flownWh = f && f.finished && !f.crashed ? f.totalWh : null;
      return { design: d, trimWh: t?.missionEnergyWh ?? null, trimSource: t?.missionEnergySource ?? null, composedWh: v?.composedWh ?? comp[d]?.reference?.comp?.energyWh ?? null, flownWh, status: f?.status ?? (ctx.quick ? 'not flown in a quick run' : null),
        trimErrPct: flownWh && Number.isFinite(t?.missionEnergyWh) ? 100 * (t.missionEnergyWh / flownWh - 1) : null, composedErrPct: v?.errPct ?? null };
    });
    tables.push(tbl('G6 reference mission (45 min cruise at the design speed): trim estimate vs composed vs FLOWN', ['design', 'trim estimate Wh (source)', 'composed Wh', 'flown Wh (status)', 'trim vs flown %', 'composed vs flown %'],
      referenceCheck.map((r) => [DESIGN_SHORT[r.design], `${fmt(r.trimWh)} (${r.trimSource ?? '—'})`, fmt(r.composedWh), `${fmt(r.flownWh)} (${r.status ?? 'missing'})`, fmt(r.trimErrPct, 2), fmt(r.composedErrPct, 2)]),
      'The trim estimate is the reference-mission energy of the trade study (tradestudy.evaluatePreset quick path: power curve, estimated transitions, 20 % reserve not included in the energy); the flown value is the full 45-min reference plan flown by this campaign (energy sensors, calm, seed 0). This replaces the stored flown spot checks the trim-vs-flown claim used to rest on (audit G12).'));
    // crossovers (reference plan as the base)
    const ref = Object.fromEntries(ctx.designs.map((d) => [d, comp[d].reference]));
    const xs = [];
    const add = (what, unit, models, maxX) => { for (const c of crossovers(models, maxX)) xs.push([what, `${DESIGN_SHORT[c.a]} ↔ ${DESIGN_SHORT[c.b]}`, `${fmt(c.x, c.x < 10 ? 2 : 1)} ${unit}`, `${DESIGN_SHORT[c.cheaperBefore]} cheaper below, ${DESIGN_SHORT[c.cheaperAfter]} above`]); };
    const mk = (f) => Object.fromEntries(ctx.designs.map((d) => [d, ref[d] ? f(d, ref[d]) : null]));
    add('extra hover minutes on the reference plan', 'min', mk((d, r) => ({ E0: r.comp.energyWh, a: r.seg.P_H / 60 })), 120);
    add('extra transition pairs on the reference plan', 'pairs', mk((d, r) => ({ E0: r.comp.energyWh, a: r.seg.E_FT + r.seg.E_BT + (r.seg.P_H * r.seg.tGate) / 3600 })), 200);
    add('cruise distance after the reference VTOL segments', 'km', mk((d, r) => ({ E0: r.comp.vtolWh, a: r.seg.pTrim / (3.6 * mods[d].basis.Vd) })), 1000);
    tables.push(tbl('G6 crossovers: where the energy order of two designs flips (linear in the added quantity)', ['added quantity', 'pair', 'crossover', 'order'], xs.length ? xs : [['—', '—', 'no crossover in range', '—']],
      'Slopes: hover minute = P_H/60; transition pair = E_front + E_back + P_H × gate wait; cruise distance = P_cruise(V_d)/(3.6 V_d) from zero cruise. Ranges: ≤ 120 min, ≤ 200 pairs, ≤ 1000 km.'));
    return { rows, tables, notes, verification: ver, crossovers: xs, referenceCheck };
  },
});

// ---- shared helpers for the robustness groups
/** Success counts at one grid cell. */
function cellCounts(ctx, runs, ok) { const c = { k: 0, n: 0 }; for (const s of runs) { const m = M(ctx, s); if (!m) continue; c.n++; if (ok(m)) c.k++; } return c; }
/**
 * Envelope on a wind grid: the largest wind w such that at EVERY wind ≤ w and every direction flown at that wind the
 * success rate is ≥ 2/3 (RULES.envelopePass). Returns { env (null = fails at the first grid point), pooled: { w: {k,n} },
 * worstDir: { w: dir } }.
 */
function windEnvelope(ctx, runs, design, winds, ok) {
  const pooled = {}, worstDir = {};
  let env = null, broken = false;
  for (const w of winds) {
    const rw = runs.filter((s) => s.design === design && s.tags.w === w);
    pooled[w] = cellCounts(ctx, rw, ok);
    const dirs = [...new Set(rw.map((s) => s.tags.dir))];
    let allOk = dirs.length > 0, worst = null, worstP = 2;
    for (const d of dirs) {
      const c = cellCounts(ctx, rw.filter((s) => s.tags.dir === d), ok);
      const p = c.n ? c.k / c.n : 0;
      if (p < worstP) { worstP = p; worst = d; }
      if (!(c.n > 0 && p >= RULES.envelopePass - 1e-12)) allOk = false;
    }
    worstDir[w] = worst;
    if (!broken && allOk) env = w; else broken = true;
  }
  return { env, pooled, worstDir };
}
/** D-G1 primary pass (mission criteria, no operational-limit violation, no numerical / solver failure; DOMAIN-only scored on the mission criteria). */
const passOk = dg1Ok(missionOk);
const holdOk = (key) => (m) => !m.crashed && m.finished && Number.isFinite(m[key]) && m[key] < RULES.holdLimitM;

// ---- G7 temperature × elevation
defGroup({
  id: 'G7', title: 'Temperature and elevation', question: 'How do hot / cold / high conditions change power, thrust margin, endurance and pack temperature, and does every design still fly?',
  method: 'trim: quick evaluatePreset at ISA density for the surface temperature and elevation; endurance with the pack isothermal at ambient (the trade study\'s estimate — G13 has the self-heating thermal model); peak pack temperature over a full-endurance mission (enduranceThermal); flown: transition-test at the corners, calm + 6.5 m/s 90°',
  grid(ctx) {
    return {
      temps: ctx.quick ? [-10, 40] : [-10, 0, 15, 25, 40], elevs: ctx.quick ? [0, 3000] : [0, 1000, 2000, 3000],
      corners: ctx.quick ? [[40, 3000]] : [[-10, 0], [40, 0], [15, 2000], [40, 2000], [40, 3000]], envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx, [0, 5]),
    };
  },
  metrics: ['cruise endurance (min, 20 % reserve, pack at ambient) — deciding (trim)', 'pass rate — deciding (flown)', 'hover W, T/W (graded, with sag), reference-mission energy, peak pack temperature over a full-endurance mission'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) {
      for (const T of g.temps) for (const h of g.elevs) out.push(R(ctx, { group: 'G7', scenario: `trim ${T} °C ${h} m`, design: d, method: 'trim', trim: { kind: 'design', packTemp: true }, env: calmEnv(T, h), tags: { part: 'trim', T, h } }));
      for (const [T, h] of g.corners) for (const e of g.envs) for (const s of g.seeds) {
        const mission = ttMission(d, ctx);
        out.push(R(ctx, { group: 'G7', scenario: `flown ${T} °C ${h} m ${e}`, design: d, method: 'flown', env: opsEnv(e, s, { tempC: T, elevation: h }), mission, seed: s, expectSimS: ttExpect(mission), tags: { part: 'flown', T, h, env: e } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    const trim = byTag(runs, (t) => t.part === 'trim');
    for (const T of g.temps) for (const h of g.elevs) {
      const rs = trim.filter((s) => s.tags.T === T && s.tags.h === h), vals = {}, notes = [];
      for (const s of rs) { const m = M(ctx, s); vals[s.design] = m?.enduranceMin; if (m && m.tw < 1.8) notes.push(`${DESIGN_SHORT[s.design]}: T/W ${fmt(m.tw, 2)} < 1.8`); if (m && m.currentLimitOk === false) notes.push(`${DESIGN_SHORT[s.design]}: cell current over rating`); }
      rows.push(markUc(energyRow(ctx, `${T} °C ${h} m`, `${T} °C, ${h} m (trim)`, vals, 'cruise endurance', 'min', 'high', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.enduranceMin)} (hover ${fmt(m.hoverW, 0)} W, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null), T === -10 ? 'enduranceIsoColdMin' : 'enduranceMin', h === 0 && (T === 15 || T === -10)));
    }
    tables.push(tbl('G7 trim detail', ['condition', 'design', 'hover W', 'cruise W', 'T/W', 'cell A / rating', 'endurance min', 'ref. mission Wh', 'margin %', 'peak pack °C (full-endurance mission)', 'V_s m/s', 'fails'],
      trim.map((s) => { const m = M(ctx, s); return m ? [`${s.tags.T} °C ${s.tags.h} m`, DESIGN_SHORT[s.design], fmt(m.hoverW, 0), fmt(m.cruiseW, 0), `${fmt(m.tw, 2)}${m.tw < 1.8 ? ' ✗' : ''}`, `${fmt(m.cellA, 1)}/${fmt(m.maxCellA, 0)}${m.currentLimitOk === false ? ' ✗' : ''}`, fmt(m.enduranceMin), fmt(m.missionEnergyWh), fmt(m.batteryMarginPct, 0), fmt(m.packTempMaxC, 1), fmt(m.vStall), (m.reqFail || []).join(' ') || '—'] : [`${s.tags.T} °C ${s.tags.h} m`, s.design, 'missing']; })));
    const flown = byTag(runs, (t) => t.part === 'flown');
    for (const [T, h] of g.corners) rows.push(rateRow(ctx, `${T} °C ${h} m flown`, `${T} °C ${h} m, transition-test ${g.envs.join(' + ')}`, flown.filter((s) => s.tags.T === T && s.tags.h === h)));
    tables.push(tbl('G7 flown corners', ['condition', 'design', 'passes', 'mean energy Wh (completed runs)', `steady hover W (${g.envs.join(' / ')})`, 'max alt loss m', 'peak pack °C', 'failures'],
      g.corners.flatMap(([T, h]) => ctx.designs.map((d) => { const rs = flown.filter((s) => s.design === d && s.tags.T === T && s.tags.h === h); const ms = rs.map((s) => M(ctx, s)).filter(Boolean); const c = passCounts(ctx, rs)[d]; return [`${T} °C ${h} m`, DESIGN_SHORT[d], `${c.k}/${c.n}`, `${fmt(mean(ms.map(doneWh)))} (${ms.filter((m) => doneWh(m) != null).length})`, g.envs.map((e) => fmt(mean(rs.filter((s) => s.tags.env === e).map((s) => M(ctx, s)?.hoverW)), 0)).join(' / '), fmt(Math.max(...ms.map((m) => m.altLossMax ?? -Infinity)), 2), fmt(Math.max(...ms.map((m) => m.peakPackTempC ?? -Infinity)), 1), [...new Set(ms.flatMap((m) => m.failures || []))].join(', ') || '—']; }))));
    return { rows, tables };
  },
});

// ---- G8 wind envelope (transition-test)
defGroup({
  id: 'G8', title: 'Wind envelope (transition mission)', question: 'Up to which mean wind does each design complete the transition mission from every direction, and how heading-sensitive is it?',
  method: 'transition-test (30 s cruise at the design speed) with mean wind from 0/45/90/135/180°, Dryden turbulence \'auto\' (MIL-HDBK-1797 intensity from the mean wind), seeds 0/5/9 + 101/211/307 (campaign-3: 6 seeds, appended; common random numbers); D-G1 scoring (validate.js mission criteria, no operational-limit violation; DOMAIN-only runs scored on the mission criteria, every decision re-taken with them as failures)',
  grid(ctx) { return { winds: ctx.quick ? [6.5] : [0, 3, 5, 6.5, 8, 10, 12], dirs: ctx.quick ? [90] : [0, 45, 90, 135, 180], seeds: seedsFor(ctx, G8_SEEDS) }; },
  metrics: ['pass rate per wind (all directions × seeds) — deciding', 'wind envelope: max wind with ≥ 2/3 success from every direction (and at every lower wind) — deciding', 'altitude loss in the transitions (continuous rule)', 'energy, transition time, touchdown speed and position error, max load, quad-chutes, heading sensitivity'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) for (const w of g.winds) for (const dir of (w === 0 ? [0] : g.dirs)) for (const s of g.seeds) {
      const mission = ttMission(d, ctx);
      out.push(R(ctx, { group: 'G8', scenario: `wind ${w} m/s from ${dir}°`, design: d, method: 'flown', env: w === 0 ? calmEnv() : windEnv(w, dir, { seed: s }), mission, seed: s, expectSimS: ttExpect(mission), tags: { w, dir } }));
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    for (const w of g.winds) rows.push(rateRow(ctx, `${w} m/s`, `${w} m/s, ${w === 0 ? 'calm' : `${g.dirs.length} directions`} × ${g.seeds.length} seeds`, runs.filter((s) => s.tags.w === w)));
    const er = envelopeRow(ctx, 'envelope', 'wind envelope (≥ 2/3 pass from every direction)', runs, g.winds, missionOk);
    rows.push(er.row);
    const envs = er.envs, worst = er.worst;
    for (const w of g.winds.filter((x) => x === OPS_WIND || x === 10)) rows.push(contRow(ctx, `${w} m/s alt loss`, `${w} m/s: worst transition altitude loss (per run)`, runs.filter((s) => s.tags.w === w), (m) => m.altLossMax, 'transition altitude loss', 'm'));
    for (const w of g.winds.filter((x) => x === OPS_WIND)) {
      rows.push(contRow(ctx, `${w} m/s touchdown`, `${w} m/s: worst touchdown speed`, runs.filter((s) => s.tags.w === w), (m) => m.tdWorstSpeed, 'touchdown speed', 'm/s'));
      rows.push(flownEnergyRow(ctx, `${w} m/s energy`, `${w} m/s: mission energy (mean over the completed runs, directions × seeds; completed/flown in brackets)`, runs.filter((s) => s.tags.w === w), doneWh, 'transition-test energy', 'Wh', 'low'));
    }
    tables.push(tbl('G8 passes by wind and direction', ['design', 'wind m/s', ...g.dirs.map((x) => `${x}°`), 'worst direction'],
      ctx.designs.flatMap((d) => g.winds.map((w) => [DESIGN_SHORT[d], `${w}`, ...g.dirs.map((dir) => { const c = cellCounts(ctx, runs.filter((s) => s.design === d && s.tags.w === w && s.tags.dir === dir), passOk); return c.n ? `${c.k}/${c.n}` : '·'; }), worst[d][w] != null ? `${worst[d][w]}°` : '—']))));
    const metr = (m) => m;
    tables.push(tbl('G8 mean metrics by wind (all directions and seeds)', ['design', 'wind m/s', 'energy Wh (completed runs)', 'front + back s', 'max alt loss m', 'td speed m/s', 'td pos err m', 'max load g', 'quad-chutes', 'crashes'],
      ctx.designs.flatMap((d) => g.winds.map((w) => { const ms = runs.filter((s) => s.design === d && s.tags.w === w).map((s) => M(ctx, s)).filter(Boolean).map(metr); return [DESIGN_SHORT[d], `${w}`, fmt(mean(ms.map(doneWh))), fmt(mean(ms.map((m) => m.transitionTimeS))), fmt(Math.max(...ms.map((m) => m.altLossMax ?? -Infinity)), 2), fmt(Math.max(...ms.map((m) => m.tdWorstSpeed ?? -Infinity)), 2), fmt(mean(ms.map((m) => m.touchdownPosErrM)), 2), fmt(Math.max(...ms.map((m) => m.maxLoadG ?? -Infinity)), 2), `${ms.reduce((a, m) => a + (m.quadChutes || 0), 0)}`, `${ms.filter((m) => m.crashed).length}`]; }))));
    // heading sensitivity at the operations wind: spread of energy and altitude loss over the directions
    const hs = [];
    for (const d of ctx.designs) for (const w of g.winds.filter((x) => x > 0)) {
      const per = g.dirs.map((dir) => { const ms = runs.filter((s) => s.design === d && s.tags.w === w && s.tags.dir === dir).map((s) => M(ctx, s)).filter(Boolean); return { dir, e: mean(ms.map(doneWh)), a: mean(ms.map((m) => m.altLossMax)) }; }).filter((x) => x.e != null);
      if (!per.length) continue;
      const es = per.map((x) => x.e), as = per.map((x) => x.a).filter(Number.isFinite);
      hs.push([DESIGN_SHORT[d], `${w}`, `${fmt(Math.min(...es))}–${fmt(Math.max(...es))}`, `${fmt(100 * (Math.max(...es) / Math.min(...es) - 1), 0)} %`, as.length ? `${fmt(Math.min(...as), 2)}–${fmt(Math.max(...as), 2)}` : '—', `${per.reduce((a, x) => (x.a > a.a ? x : a), per[0]).dir}°`]);
    }
    tables.push(tbl('G8 heading sensitivity (per-direction means)', ['design', 'wind m/s', 'energy range Wh', 'energy spread', 'alt-loss range m', 'worst alt-loss direction'], hs));
    const ibt = instantBackTable(ctx, runs, (s) => `${s.tags.w} m/s from ${s.tags.dir}°`, 'G8 instant back hand-over (not scored)');
    if (ibt) tables.push(ibt);
    return { rows, tables, envelopes: { transition: envs, transitionStrict: er.envsStrict } };
  },
});

// ---- G9 hover gust hold
const G9_HOVER = { hoverTime: 40 };
defGroup({
  id: 'G9', title: 'Hover position hold in wind and gusts', question: 'How well does each design hold position in hover with mean wind plus a discrete gust, and up to which wind does it stay within 2 m?',
  method: 'hover-gust mission (40 s hover hold, validate.js gust case) with mean wind from 0/90/180°, Dryden \'auto\', a 1-cosine gust of 0 / 3.5 / 6 m/s at t = 25 s for 3 s from the wind direction; seeds 0/5 + 101/401 (campaign-3: 4 seeds, appended); hold error over the hold = controller (navigation estimate vs the hold point, design-dependent) and true (adds the GNSS/EKF drift); D-G1: hold success = hold < 2 m (not crashed, finished) AND no operational-limit violation, DOMAIN-only both ways',
  grid(ctx) { return { winds: ctx.quick ? [6.5] : [0, 4, 6.5, 8, 10, 12], gusts: ctx.quick ? [3.5] : [0, 3.5, 6], dirs: ctx.quick ? [90] : [0, 90, 180], seeds: seedsFor(ctx, G9_SEEDS) }; },
  metrics: ['controller hold error (m, max over the hold; continuous rule) — deciding', 'max wind with < 2 m controller hold from every direction (≥ 2/3 of seeds) per gust amplitude — deciding', 'true hold error, max attitude, hover power, crashes'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) for (const w of g.winds) for (const A of g.gusts) for (const dir of (w === 0 && A === 0 ? [0] : g.dirs)) for (const s of g.seeds) {
      const gusts = A > 0 ? [{ tStart: 25, duration: 3, amplitude: A, dirDeg: dir }] : [];
      out.push(R(ctx, { group: 'G9', scenario: `hover ${w} m/s + gust ${A} from ${dir}°`, design: d, method: 'flown', env: windEnv(w, dir, { seed: s, gusts, hover: true }), mission: { type: 'hover-gust', opts: G9_HOVER }, seed: s, maxTime: 150, expectSimS: 95, tags: { w, A, dir } }));
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [], envelopes = {};
    for (const A of g.gusts) {
      const ra = runs.filter((s) => s.tags.A === A);
      for (const [key, lab] of [['gustCtrlMaxM', 'controller'], ['gustTrueMaxM', 'true']]) {
        const er = envelopeRow(ctx, `gust ${A} envelope`, `max wind for < 2 m ${lab} hold, gust ${A} m/s`, ra, g.winds, holdOk(key));
        envelopes[`gust ${A} ${lab}`] = er.envs;
        if (lab === 'controller') rows.push(er.row);
      }
    }
    for (const [w, A] of [[OPS_WIND, 3.5], [10, 3.5], [OPS_WIND, 6]]) {
      const rs = runs.filter((s) => s.tags.w === w && s.tags.A === A);
      if (rs.length) rows.push(contRow(ctx, `${w}+${A} hold`, `${w} m/s + ${A} m/s gust: controller hold error (crashed runs excluded — see the hold-success row)`, rs, (m) => (m.crashed ? null : m.gustCtrlMaxM), 'controller hold error (max)', 'm'));
    }
    rows.push(rateRow(ctx, 'hold all', 'hold < 2 m (controller), all conditions', runs, 'hold success rate (D-G1)', holdOk('gustCtrlMaxM')));
    const cell = (d, w, A, f, agg = mean) => { const ms = runs.filter((s) => s.design === d && s.tags.w === w && s.tags.A === A).map((s) => M(ctx, s)).filter(Boolean); return ms.length ? agg(ms.map(f)) : null; };
    const maxOf = (xs) => { const v = xs.filter(Number.isFinite); return v.length ? Math.max(...v) : null; };
    tables.push(tbl('G9 controller hold error, mean of max over the hold (m) [worst]', ['design', 'wind m/s', ...g.gusts.map((A) => `gust ${A}`)],
      ctx.designs.flatMap((d) => g.winds.map((w) => [DESIGN_SHORT[d], `${w}`, ...g.gusts.map((A) => { const a = cell(d, w, A, (m) => m.gustCtrlMaxM), b = cell(d, w, A, (m) => m.gustCtrlMaxM, maxOf), c = cell(d, w, A, (m) => (m.crashed ? 1 : 0), (x) => x.reduce((p, q) => p + q, 0)); return a == null ? '·' : `${fmt(a, 2)} [${fmt(b, 2)}]${c ? ` ✗${c} crash` : ''}`; })]))));
    tables.push(tbl('G9 true hold error (m), max tilt in hover (deg) and mean hover power (W), means', ['design', 'wind m/s', ...g.gusts.map((A) => `gust ${A}: true / tilt / W`)],
      ctx.designs.flatMap((d) => g.winds.map((w) => [DESIGN_SHORT[d], `${w}`, ...g.gusts.map((A) => { const a = cell(d, w, A, (m) => m.gustTrueMaxM); return a == null ? '·' : `${fmt(a, 2)} / ${fmt(cell(d, w, A, (m) => m.hoverMaxTiltDeg ?? m.maxAttitudeDeg), 1)} / ${fmt(cell(d, w, A, (m) => m.hoverAvgW ?? m.hoverW), 0)}`; })]))));
    tables.push(tbl('G9 max wind for < 2 m hold (≥ 2/3 of seeds from every direction)', ['gust', 'hold measure', ...ctx.designs.map((d) => DESIGN_SHORT[d])],
      Object.entries(envelopes).map(([k, e]) => { const [, A, lab] = k.split(' '); return [`${A} m/s`, lab, ...ctx.designs.map((d) => (e[d] == null ? `< ${g.winds[0]}` : `${e[d]} m/s`))]; })));
    return { rows, tables, envelopes };
  },
});

// ---- G10 turbulence
defGroup({
  id: 'G10', title: 'Turbulence intensity', question: 'How does turbulence intensity at the operations wind affect transition-mission success and altitude keeping?',
  method: 'transition-test at 6.5 m/s mean wind from 0° and 90° with Dryden turbulence none / light / moderate / severe (MIL-HDBK-1797 W20 = 15 / 30 / 45 kt), seeds 0/5/9; D-G1 scoring (validate.js mission criteria AND no operational-limit violation)',
  grid(ctx) { return { levels: ctx.quick ? ['severe'] : ['none', 'light', 'moderate', 'severe'], dirs: ctx.quick ? [90] : [0, 90], seeds: seedsFor(ctx) }; },
  metrics: ['pass rate per level — deciding', 'worst transition altitude loss (continuous rule)', 'touchdown speed, max load, quad-chutes'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) for (const L of g.levels) for (const dir of g.dirs) for (const s of g.seeds) {
      const mission = ttMission(d, ctx);
      out.push(R(ctx, { group: 'G10', scenario: `turbulence ${L} from ${dir}°`, design: d, method: 'flown', env: windEnv(OPS_WIND, dir, { seed: s, turbulence: L }), mission, seed: s, expectSimS: ttExpect(mission), tags: { L, dir } }));
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    for (const L of g.levels) {
      const rs = runs.filter((s) => s.tags.L === L);
      rows.push(rateRow(ctx, `${L}`, `turbulence ${L}, ${g.dirs.length} dir × ${g.seeds.length} seeds`, rs));
      rows.push(contRow(ctx, `${L} alt loss`, `turbulence ${L}: worst transition altitude loss`, rs, (m) => m.altLossMax, 'transition altitude loss', 'm'));
    }
    tables.push(tbl('G10 metrics by turbulence level (means; worst in brackets)', ['design', 'level', 'passes', 'alt loss m', 'td speed m/s', 'max load g', 'quad-chutes', 'failures'],
      ctx.designs.flatMap((d) => g.levels.map((L) => { const rs = runs.filter((s) => s.design === d && s.tags.L === L); const ms = rs.map((s) => M(ctx, s)).filter(Boolean); const c = passCounts(ctx, rs)[d]; const mx = (f) => fmt(Math.max(...ms.map((m) => f(m) ?? -Infinity)), 2); return [DESIGN_SHORT[d], L, `${c.k}/${c.n}`, `${fmt(mean(ms.map((m) => m.altLossMax)), 2)} [${mx((m) => m.altLossMax)}]`, `${fmt(mean(ms.map((m) => m.tdWorstSpeed)), 2)} [${mx((m) => m.tdWorstSpeed)}]`, mx((m) => m.maxLoadG), `${ms.reduce((a, m) => a + (m.quadChutes || 0), 0)}`, [...new Set(ms.flatMap((m) => m.failures || []))].join(', ') || '—']; }))));
    const ibt = instantBackTable(ctx, runs, (s) => `${s.tags.L} from ${s.tags.dir}°`, 'G10 instant back hand-over (not scored)');
    if (ibt) tables.push(ibt);
    return { rows, tables };
  },
});

// ---- G11 plant mismatch and sensor quality
const G11_PLANTS = [
  { id: 'mass+15%', plant: { massFrac: 0.15 } }, { id: 'thrust−8%', plant: { thrustFrac: -0.08 } },
  { id: 'CG 3 cm fwd', plant: { cgShiftX: 0.03 } }, { id: 'CG 3 cm aft', plant: { cgShiftX: -0.03 } },
  { id: 'inertia+20%', plant: { inertiaFrac: 0.2 } }, { id: 'inertia−20%', plant: { inertiaFrac: -0.2 } },
];
/** G11 joint draws: N paired Latin-hypercube draws of the uncertainty registry (flight-acting entries), fixed seed. */
export const G11_JOINT = Object.freeze({ lhsN: 12, lhsSeed: 3101 });
defGroup({
  id: 'G11', title: 'Model mismatch and sensor quality', question: 'Does each design still fly when the real aircraft differs from the controller\'s model, or with worse sensors?',
  method: 'plant perturbations of validate.js\'s mismatch cases (controller keeps the nominal model; realistic sensors) and sensor profiles ideal / realistic / degraded on the nominal plant; each calm (60 s cruise, steady-flight limit-cycle checks as validate.js) and 6.5 m/s from 90° (30 s cruise); seeds 0/5/9 (ideal sensors in calm air are deterministic: one run). campaign-3 JOINT DRAWS: 12 paired Latin-hypercube draws of every flight-acting entry of the uncertainty registry (src/analysis/uncertainty.js: drag, airfoil / wing, rotor and propeller, motor, ESC, avionics power, mass, CG and battery entries; the eval-stage entries are not flown), the SAME draw (u row) for every design (shared parameters take the same value, component parameters the same value wherever that component is used), flown as the plant while the controller keeps the nominal model (IMU at the nominal CG); draw i uses seed i in every design (common random numbers); calm (60 s cruise, steady checks) and 6.5 m/s from 90°',
  grid(ctx) { return { plants: ctx.quick ? [G11_PLANTS[1]] : G11_PLANTS, sensors: ctx.quick ? ['degraded'] : ['ideal', 'realistic', 'degraded'], envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx), joint: { ...G11_JOINT, draws: ctx.quick ? 1 : G11_JOINT.lhsN } }; },
  metrics: ['pass rate per perturbation / sensor profile — deciding', 'pass rate over the joint registry draws (calm, crosswind) — deciding', 'failures, paired outcome per draw'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    const mk = (d, e, s, extra, tags, sensors = 'realistic') => {
      const calm = e === 'calm';
      const mission = ttMission(d, ctx, { cruiseTime: calm ? (ctx.quick ? 30 : 60) : (ctx.quick ? 15 : 30) });
      return R(ctx, { group: 'G11', scenario: `${tags.case} ${e}`, design: d, method: 'flown', env: opsEnv(e, s), mission, seed: s, sensors, steady: calm, expectSimS: ttExpect(mission), ...extra, tags: { ...tags, env: e } });
    };
    for (const d of ctx.designs) for (const e of g.envs) {
      for (const p of g.plants) for (const s of g.seeds) out.push(mk(d, e, s, { plant: p.plant }, { part: 'plant', case: p.id }));
      for (const sn of g.sensors) for (const s of (sn === 'ideal' && e === 'calm' ? g.seeds.slice(0, 1) : g.seeds)) out.push(mk(d, e, s, {}, { part: 'sensors', case: `sensors ${sn}` }, sn));
      for (let i = 0; i < g.joint.draws; i++) out.push(mk(d, e, i, { plant: { joint: { lhsN: g.joint.lhsN, lhsSeed: g.joint.lhsSeed, draw: i } } }, { part: 'joint', case: 'joint draws', draw: i }));
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    for (const p of g.plants) rows.push(rateRow(ctx, p.id, `plant ${p.id} (${g.envs.join(' + ')})`, runs.filter((s) => s.tags.case === p.id)));
    if (g.plants.length > 1) rows.push(rateRow(ctx, 'all mismatch', 'all plant perturbations pooled', runs.filter((s) => s.tags.part === 'plant')));
    for (const sn of g.sensors) rows.push(rateRow(ctx, `sensors ${sn}`, `sensors ${sn} (${g.envs.join(' + ')})`, runs.filter((s) => s.tags.case === `sensors ${sn}`)));
    const jr = runs.filter((s) => s.tags.part === 'joint');
    for (const e of g.envs) rows.push(rateRow(ctx, `joint draws ${e}`, `joint registry draws (${g.joint.draws} paired LHS draws), ${ENV_NAME[e]}`, jr.filter((s) => s.tags.env === e)));
    if (g.envs.length > 1) rows.push(rateRow(ctx, 'joint draws all', 'joint registry draws, calm + crosswind pooled', jr));
    // paired outcomes per draw (same plant-parameter draw and seed in every design)
    const outc = (m) => (!m ? '—' : dg1Ok()(m) ? 'pass' : (m.status === 'invalid-model-domain' && m.score?.passIgnoringDomain) ? 'pass (DOMAIN)' : m.crashed ? 'crash' : (m.limitViolations || []).length ? `limit: ${m.limitViolations.join(', ')}` : `fail: ${(m.reasons || []).filter((r) => r.category === 'mission').map((r) => r.name).join(', ') || m.status}`);
    tables.push(tbl('G11 joint registry draws: paired outcome per draw (D-G1; plant mass Δ % / CG shift cm in brackets)', ['draw', 'environment', ...ctx.designs.map((d) => DESIGN_SHORT[d])],
      [...Array(g.joint.draws).keys()].flatMap((i) => g.envs.map((e) => [`${i}`, ENV_NAME[e], ...ctx.designs.map((d) => { const m = M(ctx, jr.find((s) => s.design === d && s.tags.draw === i && s.tags.env === e) || {}); const pl = m?.plant; return m ? `${outc(m)}${pl && pl.massKg ? ` (${fmt(100 * (pl.massKg / pl.nominalMassKg - 1), 1)} % / ${fmt(100 * (pl.cgShiftX ?? 0), 1)} cm)` : ''}` : '—'; })])),
      'Each draw perturbs every flight-acting registry entry at once (uncertainty.js makePlan without the eval-stage entries; Latin hypercube, lhsSeed 3101); the controller keeps the nominal model. A draw that one design passes and another fails is a paired difference of the design (same parameter draw, same seed).'));
    const cases = [...new Set(runs.map((s) => s.tags.case))];
    tables.push(tbl('G11 passes and failing checks', ['case', 'environment', ...ctx.designs.map((d) => DESIGN_SHORT[d])],
      cases.flatMap((c) => g.envs.map((e) => [c, ENV_NAME[e], ...ctx.designs.map((d) => { const rs = runs.filter((s) => s.design === d && s.tags.case === c && s.tags.env === e); const ms = rs.map((s) => M(ctx, s)).filter(Boolean); const k = ms.filter(passOk).length; const f = [...new Set(ms.flatMap((m) => m.failures || []))]; return ms.length ? `${k}/${ms.length}${f.length ? ` (${f.join(', ')})` : ''}` : '—'; })]))));
    return { rows, tables };
  },
});

// ---- G12 single rotor failure / degradation
const G12_CONDITIONS = [
  { id: 'fail hover', kind: 'fail', at: { phase: 'hover', after: 5 } },
  { id: 'fail front', kind: 'fail', at: { phase: 'front', after: 2 } },
  { id: 'fail cruise', kind: 'fail', at: { phase: 'cruise', after: 10 } },
  { id: 'fail back', kind: 'fail', at: { phase: 'back', after: 2 } },
  { id: 'degrade 50% hover', kind: 'degrade', thrustFrac: 0.5, at: { phase: 'hover', after: 5 } },
  { id: 'degrade 50% cruise', kind: 'degrade', thrustFrac: 0.5, at: { phase: 'cruise', after: 10 } },
];
defGroup({
  id: 'G12', title: 'Single rotor failure', question: 'What happens when one motor fails (or one prop loses half its blade area) in each flight phase? NOTE: no design has fault detection or fault-tolerant control; this measures the inherent tolerance of airframe + INDI/WLS allocation + quad-chute logic.',
  method: 'transition-test (10 s hover so the hover fault fires 5 s into it, 30 s cruise) with a plant-only fault (src/sim/faults.js) on EVERY rotor in turn (each distinct role / side / position), at hover +5 s, front transition +2 s, cruise +10 s, back transition +2 s; 50 % blade-area degradation at hover and cruise; calm and 6.5 m/s from 90°; seeds 0/5; outcome: safe landing (landed — mission end or quad-chute landing — with touchdown ≤ 1.5 m/s and upright ≤ 15°), hard landing (landed upright faster), loss of aircraft (crash, tip-over or not landed). campaign-3: the audited cruise policy is in effect (control.fwDiffThrust \'auto\': control surfaces first, differential thrust of a running mirror pair only as the stage-2 effector when the surfaces saturate); D-G1: success = safe landing AND no operational-limit violation AND no numerical / solver failure (DOMAIN-only both ways); the outcome classes alone are reported next to it',
  grid(ctx) { return { conditions: ctx.quick ? [G12_CONDITIONS[2]] : G12_CONDITIONS, envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx, [0, 5]), rotors: ctx.quick ? 'first rotor of each role' : 'all' }; },
  metrics: ['safe-landing rate per fault condition (all rotors × environments × seeds; equal weight per rotor) — deciding', 'outcome counts per rotor role', 'alt loss, touchdown speed, max attitude'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    if (!ctx.roles) return out;   // rotor roles come from src/sim/faults.js (loaded by the CLI)
    for (const d of ctx.designs) {
      let roles = ctx.roles[d] || [];
      if (ctx.quick) { const seen = new Set(); roles = roles.filter((r) => (seen.has(r.role) ? false : (seen.add(r.role), true))); }
      for (const r of roles) for (const c of g.conditions) for (const e of g.envs) for (const s of g.seeds) {
        const mission = ttMission(d, ctx, { hoverTime: 10 });
        const fault = { rotor: r.index, kind: c.kind, ...(c.kind === 'degrade' ? { thrustFrac: c.thrustFrac } : {}), at: c.at };
        out.push(R(ctx, { group: 'G12', scenario: `${c.id} rotor ${r.index} (${r.role} ${r.side}) ${e}`, design: d, method: 'flown', env: opsEnv(e, s), mission, seed: s, faults: [fault], maxTime: 300, expectSimS: ttExpect(mission), tags: { cond: c.id, rotor: r.index, role: r.role, side: r.side, name: r.name, env: e } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const all = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [], notes = [];
    if (!ctx.roles) notes.push('rotor roles unavailable (src/sim/faults.js missing): group not run');
    // a run whose fault never fired (its trigger phase did not last long enough, or the flight ended first) measures
    // nothing about the fault: excluded from every rate and table and listed here
    const unfired = all.filter((s) => { const m = M(ctx, s); return m && !(m.faults || []).every((f) => f.fired); });
    const runs = all.filter((s) => !unfired.includes(s));
    notes.push(unfired.length ? `fault never fired in ${unfired.length} run(s), excluded: ${unfired.map((s) => `${DESIGN_SHORT[s.design]} ${s.scenario} seed ${s.seed}`).join('; ')}` : 'every fault fired (no run excluded)');
    const safe = (m) => m.outcome === 'safe landing';
    const pol = ctx.designs.map((d) => `${DESIGN_SHORT[d]} ${nominalInfo(d).fwDiffThrust ?? '—'}`).join(', ');
    notes.push(`cruise policy in effect (control.fwDiffThrust): ${pol}`);
    for (const c of g.conditions) rows.push(rateRow(ctx, c.id, `${c.id}: every rotor × ${g.envs.length} env × ${g.seeds.length} seeds`, runs.filter((s) => s.tags.cond === c.id), 'safe-landing rate (D-G1)', safe));
    const fails = runs.filter((s) => s.tags.cond.startsWith('fail'));
    if (g.conditions.length > 1) rows.push(rateRow(ctx, 'all motor failures', 'motor failure, all phases pooled', fails, 'safe-landing rate (D-G1)', safe));
    // pre-registered outcome classes alone (campaign-2 definition, no limit gating) next to the D-G1 rates
    tables.push(tbl('G12 safe-landing rate: D-G1 (no operational-limit violation) vs outcome class alone (campaign-2 definition)', ['condition', ...ctx.designs.map((d) => `${DESIGN_SHORT[d]}: D-G1 / outcome only (limit violations)`)],
      g.conditions.map((c) => [c.id, ...ctx.designs.map((d) => { const ms = runs.filter((s) => s.design === d && s.tags.cond === c.id).map((s) => M(ctx, s)).filter(Boolean); if (!ms.length) return '—'; const lim = {}; for (const m of ms.filter(safe)) for (const n of m.limitViolations || []) lim[n] = (lim[n] || 0) + 1; return `${ms.filter(dg1Ok(safe)).length}/${ms.length} / ${ms.filter(safe).length}/${ms.length}${Object.keys(lim).length ? ` (${Object.entries(lim).map(([k, v]) => `${k} ×${v}`).join(', ')})` : ''}`; })])));
    // cruise motor-out: did the vehicle continue wing-borne to the planned back transition, or convert / quad-chute early?
    const crs = runs.filter((s) => s.tags.cond === 'fail cruise');
    if (crs.length) {
      const cls = (m) => ((m.aborts || []).some((a) => /quad-?chute/i.test(a)) ? 'quad-chute' : (m.aborts || []).length ? 'abort / early conversion' : m.crashed ? 'crash in airplane mode' : 'continued to the planned back transition');
      const roles = [...new Set(crs.map((s) => `${s.design}|${s.tags.role}`))];
      tables.push(tbl('G12 cruise motor failure: continue wing-borne vs convert (fwDiffThrust auto; counts over rotors × environments × seeds)', ['design', 'rotor role', 'continued', 'abort / early conversion', 'quad-chute', 'crash in airplane mode', 'safe landings (D-G1)'],
        roles.map((k) => { const [d, role] = k.split('|'); const ms = crs.filter((s) => s.design === d && s.tags.role === role).map((s) => M(ctx, s)).filter(Boolean); const c = (lab) => ms.filter((m) => cls(m) === lab).length; return [DESIGN_SHORT[d], role, c('continued to the planned back transition'), c('abort / early conversion'), c('quad-chute'), c('crash in airplane mode'), `${ms.filter(dg1Ok(safe)).length}/${ms.length}`]; }),
        'Classification from the run events: a quad-chute event, any other abort (early back transition), a crash while wing-borne, else the mission continued to its planned back transition. The quadplane pusher is its only cruise thrust: its failure leaves no thrust (authority.js motor-out: not applicable).'));
    }
    const oc = (ms) => { const o = { 'safe landing': 0, 'hard landing': 0, 'loss of aircraft': 0 }; for (const m of ms) o[m.outcome] = (o[m.outcome] || 0) + 1; return `${o['safe landing']}/${o['hard landing']}/${o['loss of aircraft']}`; };
    const rk = [...new Set(runs.map((s) => `${s.design}|${s.tags.rotor}`))];
    tables.push(tbl('G12 outcomes per rotor (safe / hard / loss)', ['design', 'rotor', ...g.conditions.map((c) => c.id)],
      rk.map((k) => { const [d, ri] = k.split('|'); const r0 = runs.find((s) => s.design === d && String(s.tags.rotor) === ri); return [DESIGN_SHORT[d], `${ri} ${r0.tags.name || ''} (${r0.tags.role} ${r0.tags.side})`, ...g.conditions.map((c) => { const ms = runs.filter((s) => s.design === d && String(s.tags.rotor) === ri && s.tags.cond === c.id).map((s) => M(ctx, s)).filter(Boolean); return ms.length ? oc(ms) : '—'; })]; })));
    tables.push(tbl('G12 consequences (means over landed runs; crash reasons)', ['design', 'condition', 'safe / hard / loss', 'min height AGL m (mean)', 'td speed m/s', 'max attitude deg', 'quad-chutes', 'crash reasons'],
      ctx.designs.flatMap((d) => g.conditions.map((c) => { const ms = runs.filter((s) => s.design === d && s.tags.cond === c.id).map((s) => M(ctx, s)).filter(Boolean); return [DESIGN_SHORT[d], c.id, oc(ms), fmt(mean(ms.map((m) => m.minAltAGL)), 1), fmt(mean(ms.filter((m) => m.landed).map((m) => m.tdWorstSpeed)), 2), fmt(mean(ms.map((m) => m.maxAttitudeDeg)), 0), `${ms.reduce((a, m) => a + (m.quadChutes || 0), 0)}`, [...new Set(ms.map((m) => m.crashReason).filter(Boolean))].join('; ') || '—']; }))));
    // sensitivity (information only, not scored): tip-overs during the post-touchdown spin-down. After a soft, upright
    // touchdown the controller's 'landed' mode ramps an open-loop collective (equal-moment allocation on its NOMINAL
    // rotor model) down over ≈ 1.25 s; a degraded rotor then makes less thrust than allocated and the asymmetry tips
    // the aircraft over on its gear. An autopilot that cuts to idle on land detection would not (re-flown: upright).
    const tipOver = (m) => spinDownTipOver(m);
    const safeAdj = (m) => m.outcome === 'safe landing' || tipOver(m);
    tables.push(tbl('G12 sensitivity (not scored): safe-landing rate if post-touchdown spin-down tip-overs (simulator landed-mode artefact) counted as safe landings', ['condition', ...ctx.designs.map((d) => `${DESIGN_SHORT[d]}: scored → adjusted (spin-down tip-overs)`)],
      [...g.conditions.map((c) => [c.id, ...ctx.designs.map((d) => { const ms = runs.filter((s) => s.design === d && s.tags.cond === c.id).map((s) => M(ctx, s)).filter(Boolean); return ms.length ? `${ms.filter(safe).length}/${ms.length} → ${ms.filter(safeAdj).length}/${ms.length} (${ms.filter(tipOver).length})` : '—'; })])],
      'Spin-down tip-over = crash "inverted near ground" < 3 s after a touchdown whose first contact was soft (≤ 1.5 m/s) and upright (≤ 15°). Re-flown examples with an immediate cut to idle at land detection (PX4 / ArduPilot behaviour) stay upright (max tilt < 1°). The deciding rows above keep the pre-registered outcome classes.'));
    notes.push('Rates weight every rotor equally (a design with more rotors has more failure cases); the quadplane pusher is one of its five rotors.');
    return { rows, tables, notes };
  },
});

// ---- G13 battery thermal
defGroup({
  id: 'G13', title: 'Battery temperature', question: 'How much does cold-soaking vs pre-warming the pack cost, and how hot does the pack get hovering in heat?',
  method: 'trim: coldEnduranceStudy at −10 and 0 °C (pack cold-soaked at ambient vs pre-warmed to +20 °C, lumped thermal model with self-heating; isothermal for reference); constant-power 5-min hover at 40 °C from full charge (lumped thermal model); flown: hover-endurance 300 s at 40 °C calm (energy sensors), peak simulated pack temperature',
  grid(ctx) { return { temps: [-10, 0], hoverS: 300, flown: ctx.quick ? [] : [40] }; },
  metrics: ['cruise endurance cold-soaked / pre-warmed (min) — deciding (energy rule)', 'pack temperature rise in a 5-min hover at 40 °C (energy rule on ΔT)', 'flown peak pack temperature'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) {
      out.push(R(ctx, { group: 'G13', scenario: 'trim thermal', design: d, method: 'trim', trim: { kind: 'thermal', temps: g.temps, hoverS: g.hoverS }, tags: { part: 'trim' } }));
      for (const T of g.flown) out.push(R(ctx, { group: 'G13', scenario: `flown hover ${g.hoverS} s at ${T} °C`, design: d, method: 'flown', env: calmEnv(T), mission: { type: 'hover-endurance', opts: { hoverTime: g.hoverS } }, seed: 0, sensors: ENERGY_SENSORS, maxTime: g.hoverS + 200, expectSimS: g.hoverS + 60, tags: { part: 'flown', T } }));
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    const tm = (d) => M(ctx, runs.find((s) => s.tags.part === 'trim' && s.design === d) || {});
    for (const T of g.temps) for (const [k, lab] of [['soakedMin', 'cold-soaked'], ['prewarmedMin', 'pre-warmed +20 °C']]) {
      const v = {}; for (const d of ctx.designs) v[d] = tm(d)?.cold?.[T]?.[k];
      rows.push(markUc(energyRow(ctx, `${T} °C ${lab}`, `${T} °C, pack ${lab} (trim)`, v, 'cruise endurance', 'min', 'high'), k === 'soakedMin' && T === -10 ? 'enduranceColdMin' : T === -10 ? 'enduranceIsoColdMin' : 'enduranceMin', k === 'soakedMin' && T === -10));
    }
    const dT = {}; for (const d of ctx.designs) dT[d] = tm(d)?.hotHover?.dTC;
    rows.push(energyRow(ctx, '40 °C hover ΔT', `5-min hover at 40 °C: pack temperature rise (trim)`, dT, 'pack temperature rise', 'K', 'low', (d) => { const h = tm(d)?.hotHover; return h ? `+${fmt(h.dTC, 1)} K (peak ${fmt(h.TmaxC, 1)} °C, ${fmt(h.hoverW, 0)} W)` : '—'; }));
    const fl = byTag(runs, (t) => t.part === 'flown');
    if (fl.length) {
      const v = {}; for (const d of ctx.designs) { const m = M(ctx, fl.find((s) => s.design === d) || {}); v[d] = m && m.peakPackTempC != null ? m.peakPackTempC - 40 : null; }
      rows.push(energyRow(ctx, '40 °C hover flown', '5-min hover at 40 °C: flown pack temperature rise', v, 'pack temperature rise (flown)', 'K', 'low'));
    }
    tables.push(tbl('G13 cold endurance (min) and pack temperature at landing (°C)', ['design', ...g.temps.flatMap((T) => [`${T} °C soaked`, `${T} °C pre-warmed`, `${T} °C isothermal`])],
      ctx.designs.map((d) => { const m = tm(d); return [DESIGN_SHORT[d], ...g.temps.flatMap((T) => { const c = m?.cold?.[T]; return c ? [`${fmt(c.soakedMin)} (land ${fmt(c.soakedLandC, 0)} °C)`, `${fmt(c.prewarmedMin)} (land ${fmt(c.prewarmedLandC, 0)} °C)`, fmt(c.isothermalMin)] : ['—', '—', '—']; })]; })));
    tables.push(tbl('G13 hot hover (40 °C, 5 min)', ['design', 'hover W (trim)', 'trim ΔT K / peak °C', 'flown peak °C', 'flown hover W'],
      ctx.designs.map((d) => { const h = tm(d)?.hotHover; const m = M(ctx, fl.find((s) => s.design === d) || {}); return [DESIGN_SHORT[d], fmt(h?.hoverW, 0), h ? `${fmt(h.dTC, 1)} / ${fmt(h.TmaxC, 1)}` : '—', fmt(m?.peakPackTempC, 1), fmt(m?.hoverW, 0)]; })));
    return { rows, tables };
  },
});

// ---- G14 servo faults (campaign-3)
export const G14_ROLES = Object.freeze(['aileron', 'elevator', 'elevon', 'ruddervator', 'rudder', 'tilt']);
export const G14_KINDS = Object.freeze([{ id: 'jam', kind: 'servo-jam' }, { id: 'slow ×0.25', kind: 'servo-slow', rateFrac: 0.25 }]);
export const G14_PHASES = Object.freeze([
  { id: 'front', at: { phase: 'front', after: 2 } }, { id: 'cruise', at: { phase: 'cruise', after: 10 } }, { id: 'back', at: { phase: 'back', after: 2 } },
]);
/** Fault outcome counts 'safe/hard/loss' of a list of flown metrics. */
const outcomeCounts = (ms) => { const o = { 'safe landing': 0, 'hard landing': 0, 'loss of aircraft': 0 }; for (const m of ms) o[m.outcome] = (o[m.outcome] || 0) + 1; return `${o['safe landing']}/${o['hard landing']}/${o['loss of aircraft']}`; };
/** Runs whose faults all fired (a fault that never fired measures nothing about the fault). */
const firedOnly = (ctx, specs) => { const unfired = specs.filter((s) => { const m = M(ctx, s); return m && !(m.faults || []).every((f) => f.fired); }); return { runs: specs.filter((s) => !unfired.includes(s)), unfired }; };
defGroup({
  id: 'G14', title: 'Servo faults', question: 'What happens when a control-surface or tilt servo jams near its trim position or slows down, in the front transition, in cruise and in the back transition? No design has servo-fault detection: this measures the inherent tolerance of airframe + allocation (control surfaces, differential thrust as the stage-2 effector) + quad-chute logic.',
  method: 'transition-test (30 s cruise) with a plant-only servo fault (src/sim/faults.js, audit F28) on EVERY aileron, elevator / elevon / ruddervator, rudder and tilt servo in turn: servo-jam (output frozen at its position when the fault fires: the trim deflection in cruise, the scheduled position in a transition) and servo-slow (slew-rate limit × 0.25), injected 2 s into the front transition, 10 s into the cruise and 2 s into the back transition; calm and 6.5 m/s from 90°; seeds 0/5/9 (common random numbers); D-G1 success = safe landing AND no operational-limit violation; mission completion (D-G1 pass) reported',
  grid(ctx) { return { kinds: ctx.quick ? [G14_KINDS[0]] : G14_KINDS, phases: ctx.quick ? [G14_PHASES[1]] : G14_PHASES, envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx), servos: ctx.quick ? 'first servo of each role' : `every servo with role ${G14_ROLES.join(' / ')}` }; },
  metrics: ['safe-landing rate (D-G1) per fault kind × phase (every servo × environments × seeds; equal weight per servo) — deciding', 'mission completion (D-G1 pass), outcome per servo, consequences'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    if (!ctx.servoRoles) return out;   // servo roles from src/sim/faults.js (loaded by the CLI)
    for (const d of ctx.designs) {
      let sv = (ctx.servoRoles[d] || []).filter((x) => G14_ROLES.includes(x.role));
      if (ctx.quick) { const seen = new Set(); sv = sv.filter((x) => (seen.has(x.role) ? false : (seen.add(x.role), true))); }
      for (const x of sv) for (const k of g.kinds) for (const ph of g.phases) for (const e of g.envs) for (const s of g.seeds) {
        const mission = ttMission(d, ctx);
        const fault = { servo: x.index, kind: k.kind, ...(k.rateFrac != null ? { rateFrac: k.rateFrac } : {}), at: ph.at };
        out.push(R(ctx, { group: 'G14', scenario: `${k.id} ${ph.id} servo ${x.index} (${x.name}) ${e}`, design: d, method: 'flown', env: opsEnv(e, s), mission, seed: s, faults: [fault], maxTime: 300, expectSimS: ttExpect(mission), tags: { kind: k.id, phase: ph.id, cond: `${k.id} ${ph.id}`, servo: x.index, name: x.name, role: x.role, side: x.side, env: e } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const all = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [], notes = [];
    if (!ctx.servoRoles) { notes.push('servo roles unavailable (src/sim/faults.js missing): group not run'); return { rows, tables, notes }; }
    const { runs, unfired } = firedOnly(ctx, all);
    notes.push(unfired.length ? `fault never fired in ${unfired.length} run(s), excluded: ${unfired.map((s) => `${DESIGN_SHORT[s.design]} ${s.scenario} seed ${s.seed}`).join('; ')}` : 'every fault fired (no run excluded)');
    const safe = (m) => m.outcome === 'safe landing';
    const conds = g.kinds.flatMap((k) => g.phases.map((ph) => `${k.id} ${ph.id}`));
    for (const c of conds) rows.push(rateRow(ctx, `servo ${c}`, `servo ${c}: every servo × ${g.envs.length} env × ${g.seeds.length} seeds`, runs.filter((s) => s.tags.cond === c), 'safe-landing rate (D-G1)', safe));
    if (conds.length > 1) rows.push(rateRow(ctx, 'all servo faults', 'servo faults, all kinds and phases pooled', runs, 'safe-landing rate (D-G1)', safe));
    const sk = [...new Set(runs.map((s) => `${s.design}|${s.tags.servo}`))];
    tables.push(tbl('G14 outcomes per servo (safe / hard / loss; D-G1 mission passes in brackets)', ['design', 'servo', ...conds],
      sk.map((k) => { const [d, si] = k.split('|'); const r0 = runs.find((s) => s.design === d && String(s.tags.servo) === si); return [DESIGN_SHORT[d], `${si} ${r0.tags.name} (${r0.tags.role})`, ...conds.map((c) => { const ms = runs.filter((s) => s.design === d && String(s.tags.servo) === si && s.tags.cond === c).map((s) => M(ctx, s)).filter(Boolean); return ms.length ? `${outcomeCounts(ms)} (${ms.filter(passOk).length})` : '—'; })]; })));
    tables.push(tbl('G14 consequences per condition (means; crash reasons)', ['design', 'condition', 'safe / hard / loss', 'D-G1 safe', 'mission passes (D-G1)', 'max attitude deg', 'max alt loss m', 'quad-chutes', 'limit violations', 'crash reasons'],
      ctx.designs.flatMap((d) => conds.map((c) => { const ms = runs.filter((s) => s.design === d && s.tags.cond === c).map((s) => M(ctx, s)).filter(Boolean); const lim = [...new Set(ms.flatMap((m) => m.limitViolations || []))]; return [DESIGN_SHORT[d], c, ms.length ? outcomeCounts(ms) : '—', `${ms.filter(dg1Ok(safe)).length}/${ms.length}`, `${ms.filter(passOk).length}/${ms.length}`, fmt(mean(ms.map((m) => m.maxAttitudeDeg)), 0), fmt(mx(ms.map((m) => m.altLossMax)), 2), `${ms.reduce((a, m) => a + (m.quadChutes || 0), 0)}`, lim.join(', ') || '—', [...new Set(ms.map((m) => m.crashReason).filter(Boolean))].join('; ') || '—']; }))));
    notes.push('Rates weight every servo equally (tilt-2p2 has 6 servos: 2 ailerons, elevator, rudder, 2 tilt; quadplane 4: 2 ailerons, 2 ruddervators; tailsitter 2 elevons): a design with fewer servos has fewer, individually more critical, failure cases.');
    return { rows, tables, notes };
  },
});

// ---- G15 model-form sensitivity (campaign-3; reported, NOT scored)
export const G15_SWITCHES = Object.freeze([
  { id: 'dynamic stall off', modelForm: { 'aero.dynamicStall': false } },
  { id: 'downwash lag off', modelForm: { 'aero.downwashLag': false } },
  { id: 'flap-aware stall window off', modelForm: { 'aero.flapStall': false } },
  { id: 'wind estimator truth-lag', sensors: { profile: 'realistic', windEstimator: 'truth-lag' }, crosswindOnly: true },
]);
/** Baseline cells of G15 (identical specs, hence identical cache keys, to the G8 / G9 cells they reproduce). */
/** Switches flown in a QUICK (smoke) run: the first aero switch and the estimator switch. */
const g15Switches = (ctx) => (ctx.quick ? [G15_SWITCHES[0], G15_SWITCHES[G15_SWITCHES.length - 1]] : G15_SWITCHES);
function g15Cells(ctx) {
  const s8 = seedsFor(ctx, DEFAULT_SEEDS), s9 = seedsFor(ctx, [0, 5]);
  const out = [];
  for (const d of ctx.designs) {
    for (const [w, dir] of ctx.quick ? [[OPS_WIND, 90]] : [[0, 0], [OPS_WIND, 0], [OPS_WIND, 90], [OPS_WIND, 180]]) for (const s of s8) {
      const mission = ttMission(d, ctx);
      out.push({ fam: 'G8', w, dir, s, base: { group: 'G15', scenario: `G8 cell ${w} m/s from ${dir}°`, design: d, method: 'flown', env: w === 0 ? calmEnv() : windEnv(w, dir, { seed: s }), mission, seed: s, expectSimS: ttExpect(mission), tags: { fam: 'G8', w, dir } } });
    }
    for (const dir of ctx.quick ? [90] : [0, 90, 180]) for (const s of s9) {
      const gusts = [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: dir }];
      out.push({ fam: 'G9', w: OPS_WIND, dir, s, base: { group: 'G15', scenario: `G9 cell 6.5 m/s + gust 3.5 from ${dir}°`, design: d, method: 'flown', env: windEnv(OPS_WIND, dir, { seed: s, gusts, hover: true }), mission: { type: 'hover-gust', opts: G9_HOVER }, seed: s, maxTime: 150, expectSimS: 95, tags: { fam: 'G9', w: OPS_WIND, dir } } });
    }
  }
  return out;
}
defGroup({
  id: 'G15', title: 'Model-form sensitivity (not scored)', question: 'Would a different, defensible model form change a ranking? Dynamic stall, tail downwash lag and the flap-aware stall window switched off, the wind estimator replaced by the privileged truth-lag form (crosswind cells), and the VRS gate window (20 → 50 revolutions, re-scored).',
  method: 'reduced G8 grid (calm and 6.5 m/s from 0/90/180°, seeds 0/5/9) and G9 grid (6.5 m/s + 3.5 m/s gust from 0/90/180°, seeds 0/5) re-flown with one model-form switch at a time (params.aero dynamicStall / downwashLag / flapStall = false on the vehicle as built; sensors windEstimator \'truth-lag\' only in the 90° crosswind cells); baselines are the identical G8 / G9 runs; VRS-gate window re-scored on every G8 / G9 run without new flights. Reported as sensitivity: no row is scored',
  grid(ctx) { return { switches: g15Switches(ctx).map((x) => x.id), cells: ctx.quick ? 'G8 6.5 m/s 90°, G9 6.5+3.5 90°' : 'G8 calm + 6.5 m/s 0/90/180° (3 seeds), G9 6.5 m/s + 3.5 gust 0/90/180° (2 seeds)' }; },
  metrics: ['D-G1 pass / hold-success counts baseline vs switched, Δ energy, Δ altitude loss, Δ hold error', 'does the decision of the cell family change (same Wilson rule)?', 'VRS gate: strict counts with the 20-revolution (gated), 50-revolution and instantaneous exposure'],
  expand(ctx) {
    const out = [];
    for (const c of g15Cells(ctx)) {
      out.push(R(ctx, c.base));
      for (const sw of g15Switches(ctx)) {
        if (sw.crosswindOnly && !(c.w > 0 && c.dir === 90)) continue;
        out.push(R(ctx, { ...c.base, scenario: `${c.base.scenario} [${sw.id}]`, ...(sw.modelForm ? { modelForm: sw.modelForm } : {}), ...(sw.sensors ? { sensors: sw.sensors } : {}), tags: { ...c.base.tags, sw: sw.id } }));
      }
    }
    return out;
  },
  aggregate(ctx) {
    const tables = [], notes = [], sensitivity = [];
    const cells = g15Cells(ctx);
    const crit = { G8: missionOk, G9: holdOk('gustCtrlMaxM') };
    for (const sw of g15Switches(ctx)) {
      const trs = [];
      for (const fam of ['G8', 'G9']) {
        const cs = cells.filter((c) => c.fam === fam && (!sw.crosswindOnly || (c.w > 0 && c.dir === 90)));
        if (!cs.length) continue;
        const baseSpecs = cs.map((c) => R(ctx, c.base));
        const swSpecs = cs.map((c) => R(ctx, { ...c.base, ...(sw.modelForm ? { modelForm: sw.modelForm } : {}), ...(sw.sensors ? { sensors: sw.sensors } : {}) }));
        const cB = passCounts(ctx, baseSpecs, dg1Ok(crit[fam])), cS = passCounts(ctx, swSpecs, dg1Ok(crit[fam]));
        const dB = decideRate(cB), dS = decideRate(cS);
        const same = sameDecision(dB, dS);
        for (const d of ctx.designs) {
          const mb = baseSpecs.filter((s) => s.design === d).map((s) => M(ctx, s)).filter(Boolean), ms = swSpecs.filter((s) => s.design === d).map((s) => M(ctx, s)).filter(Boolean);
          const eB = fam === 'G8' ? mean(mb.map(doneWh)) : mean(mb.map((m) => (m.crashed ? null : m.gustCtrlMaxM)));
          const eS = fam === 'G8' ? mean(ms.map(doneWh)) : mean(ms.map((m) => (m.crashed ? null : m.gustCtrlMaxM)));
          const aB = fam === 'G8' ? mean(mb.map((m) => m.altLossMax)) : null, aS = fam === 'G8' ? mean(ms.map((m) => m.altLossMax)) : null;
          sensitivity.push({ switch: sw.id, family: fam, design: d, baseK: cB[d].k, baseN: cB[d].n, swK: cS[d].k, swN: cS[d].n, baseValue: eB, swValue: eS, valueKind: fam === 'G8' ? 'energyWh' : 'holdErrM', baseAltLoss: aB, swAltLoss: aS, decisionSame: same, baseWinner: winnerText(dB), swWinner: winnerText(dS) });
          trs.push([fam === 'G8' ? 'transition (G8 cells)' : 'hover hold (G9 cells)', DESIGN_SHORT[d], `${cB[d].k}/${cB[d].n} → ${cS[d].k}/${cS[d].n}`,
            fam === 'G8' ? `${fmt(eB)} → ${fmt(eS)} Wh (${eB && eS ? `${fmt(100 * (eS / eB - 1), 1)} %` : '—'})` : `${fmt(eB, 2)} → ${fmt(eS, 2)} m`,
            fam === 'G8' ? `${fmt(aB, 2)} → ${fmt(aS, 2)}` : '—', `${winnerText(dB)} → ${winnerText(dS)}${same ? ' (same)' : ' (CHANGES)'}`]);
        }
      }
      tables.push(tbl(`G15 ${sw.id}: baseline → switched (D-G1 counts; reported, not scored)`, ['cells', 'design', 'D-G1 successes', 'energy (completed) / controller hold error (mean)', 'max alt loss m (mean)', 'cell-family decision (Wilson rule)'], trs));
    }
    // VRS gate window (D-G1b): strict (DOMAIN-only as failure) counts with the gated 20-revolution, the 50-revolution and the
    // instantaneous exposure, on every G8 / G9 run of this campaign (no new flights)
    const g8 = GROUPS.G8.expand(ctx), g9 = GROUPS.G9.expand(ctx);
    const strictWith = (crit2, key) => (m) => {
      const x = scoreRun(m); if (!x || x.invalid || x.limitViolation || !crit2(m)) return false;
      const dom = runFlags(m).domain.filter((n) => n !== 'rotor-vrs');
      if (dom.length) return false;
      const v = m.vrs; if (!v) return !runFlags(m).domain.includes('rotor-vrs');
      return !((key === 'avg' ? v.avgWs : key === 'long' ? v.longWs : v.instWs) > 1.0);
    };
    const vr = [];
    for (const [fam, specs, c2] of [['G8 transition (all cells)', g8, missionOk], ['G9 hover hold (all cells)', g9, holdOk('gustCtrlMaxM')]]) {
      const cnt = (ok) => passCounts(ctx, specs, ok);
      const P = cnt(dg1Ok(c2)), A = cnt(strictWith(c2, 'avg')), L = cnt(strictWith(c2, 'long')), I = cnt(strictWith(c2, 'inst'));
      const dec = (c) => winnerText(decideRate(c));
      vr.push([fam, ...ctx.designs.map((d) => `${P[d].k} / ${A[d].k} / ${L[d].k} / ${I[d].k} of ${P[d].n}`), `${dec(P)} / ${dec(A)} / ${dec(L)} / ${dec(I)}`]);
      sensitivity.push({ switch: 'VRS gate window', family: fam, counts: Object.fromEntries(ctx.designs.map((d) => [d, { primary: P[d].k, avg20: A[d].k, long50: L[d].k, instant: I[d].k, n: P[d].n }])) });
    }
    tables.push(tbl('G15 VRS gate window: successes primary (DOMAIN ignored) / strict with the gated 20-rev average / strict with the 50-rev average / strict with the instantaneous flag', ['runs', ...ctx.designs.map((d) => DESIGN_SHORT[d]), 'pooled decision (Wilson) in the same order'], vr,
      'Strict = a DOMAIN flag fails the run (the D-G1 robustness side). The gate (D-G1b) is the 20-revolution time-averaged descent ratio; the 50-revolution window and the instantaneous flag are the pre-registered sensitivity / diagnostic.'));
    notes.push('Model-form switches apply to the vehicle as built (plant and the controller\'s model alike, as a params.aero setting would); the wind-estimator switch replaces the measured-signal estimator by a first-order lag of the TRUE wind (privileged information, audit F24) in the 90° crosswind cells only (lead decision D-G7).');
    return { rows: [], tables, notes, sensitivity };
  },
});

// ---- G16 low-charge, cold-soaked landing (campaign-3)
export const G16_CASES = Object.freeze([
  { id: 'SoC 0.25, pack 15 °C', tempC: 15, initial: { soc: 0.25 } },
  { id: 'SoC 0.25, cold-soaked −10 °C', tempC: -10, initial: { soc: 0.25, packTempC: -10 } },
]);
defGroup({
  id: 'G16', title: 'Low-charge, cold-soaked landing', question: 'Can each design still fly its back transition and landing from a nearly empty pack (25 % charge), warm and cold-soaked at −10 °C, in calm air and in the operations crosswind, without a battery protection event?',
  method: 'transition-test (30 s cruise at the design speed) started at 25 % electrochemical state of charge (Simulator initialSoc 0.25: back transition and landing at ≈ 20–23 %), pack at 15 °C (15 °C day) or cold-soaked at −10 °C on a −10 °C day; calm and 6.5 m/s from 90°; seeds 0/5/9; D-G1 scoring: battery protection events (cutoff, voltage floor, over-current, brownout, temperature) are operational-limit violations',
  grid(ctx) { return { cases: ctx.quick ? [G16_CASES[1]] : G16_CASES, envs: ctx.quick ? ['w90'] : ['calm', 'w90'], seeds: seedsFor(ctx) }; },
  metrics: ['pass rate (D-G1) per case — deciding', 'minimum loaded cell voltage, voltage-floor / cutoff time, protection events, final charge, pack temperature'],
  expand(ctx) {
    const g = this.grid(ctx), out = [];
    for (const d of ctx.designs) for (const c of g.cases) for (const e of g.envs) for (const s of g.seeds) {
      const mission = ttMission(d, ctx);
      out.push(R(ctx, { group: 'G16', scenario: `${c.id} ${e}`, design: d, method: 'flown', env: opsEnv(e, s, { tempC: c.tempC }), mission, seed: s, initial: c.initial, expectSimS: ttExpect(mission), tags: { case: c.id, env: e } }));
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    for (const c of g.cases) rows.push(rateRow(ctx, c.id, `${c.id}: transition-test, ${g.envs.join(' + ')} × ${g.seeds.length} seeds`, runs.filter((s) => s.tags.case === c.id)));
    tables.push(tbl('G16 battery state and protection (per case and environment)', ['design', 'case', 'environment', 'D-G1 passes', 'min loaded cell V (cutoff)', 'voltage-floor s (max)', 'below cutoff s (max)', 'final SoC (min)', 'pack °C at end', 'limit violations', 'mission failures'],
      ctx.designs.flatMap((d) => g.cases.flatMap((c) => g.envs.map((e) => {
        const ms = runs.filter((s) => s.design === d && s.tags.case === c.id && s.tags.env === e).map((s) => M(ctx, s)).filter(Boolean);
        const b = ms.map((m) => m.battery).filter(Boolean);
        return [DESIGN_SHORT[d], c.id, ENV_NAME[e], `${ms.filter(passOk).length}/${ms.length}`, `${fmt(mn(b.map((x) => x.minLoadedCellV)), 2)} (${fmt(b[0]?.cutoffCellV, 2)})`, fmt(mx(b.map((x) => x.timeVoltageLimitS)), 2), fmt(mx(b.map((x) => x.timeBelowCutoffS)), 2), fmt(mn(b.map((x) => x.finalSocEc)), 3), fmt(mean(b.map((x) => x.packTempEndC)), 1), [...new Set(ms.flatMap((m) => m.limitViolations || []))].join(', ') || '—', [...new Set(ms.flatMap((m) => (m.reasons || []).filter((r) => r.category === 'mission').map((r) => r.name)))].join(', ') || '—'];
      })))));
    return { rows, tables };
  },
});

// ---- G17 reported margins (campaign-3; reported, NOT scored)
const REPORTED = Object.freeze({ result: 'reported', winner: null, tie: [], margin: null, text: 'reported, not scored' });
/** A pre-registered reported row (no decision; excluded from the scoreboard). */
function reportedRow(ctx, scenario, label, values, metric, unit, better, display) {
  const v = {}, n = {}, disp = {};
  for (const d of ctx.designs) { v[d] = fin(values[d]); n[d] = v[d] == null ? 0 : 1; disp[d] = display ? display(d) : v[d] == null ? '—' : String(+v[d].toFixed(3)); }
  return { scenario, label, metric, unit, better, rule: 'reported', values: v, display: disp, n, decision: { ...REPORTED }, robust: null };
}
/** Every flown run of the selected groups other than G17 (deduplicated): input of the campaign-wide exposure rows. */
function campaignFlown(ctx) {
  const byKey = new Map();
  for (const id of ctx.groups) { if (id === 'G17' || !GROUPS[id]) continue; for (const s of GROUPS[id].expand(ctx)) if (s.method === 'flown' && !byKey.has(s.key)) byKey.set(s.key, s); }
  return [...byKey.values()];
}
defGroup({
  id: 'G17', title: 'Reported margins (not scored)', question: 'Pre-registered reported quantities of the audit (no new flights): landing-state thrust margin, endurance feasibility and reserve, battery-limit exposure, control-authority fractions, the tailsitter speed–pitch divergence, tilt-servo hinge loads and servo-fault outcomes.',
  method: 'trim: quick evaluatePreset of the nominal design (landing-state T/W plain and moment-balanced, endurance status / limitsOk / violations, reserve in hover minutes) and designAuthority (available ÷ required moment per axis and collective margin over hover, the transition corridor and the airplane envelope; linearised cruise modes; cruise motor-out trim); flown: limit, VRS and tilt-servo load exposure over every flown run of the campaign, servo-fault outcomes of G14',
  grid() { return { kind: 'nominal designs' }; },
  metrics: ['reported rows (no decision): landing T/W, reserve hover-minutes, hover yaw fraction, +15 % mass collective, end-of-conversion pitch, speed–pitch divergence, battery-limit and VRS exposure, tilt-servo torque fraction, servo-fault safe-landing rate'],
  expand(ctx) {
    const out = [];
    for (const d of ctx.designs) {
      out.push(R(ctx, { group: 'G17', scenario: 'trim nominal (= G1 payload at the design point)', design: d, variant: {}, method: 'trim', trim: { kind: 'design' }, env: calmEnv(), tags: { part: 'trim' } }));
      out.push(R(ctx, { group: 'G17', scenario: 'control-authority margins', design: d, method: 'trim', trim: { kind: 'margins' }, tags: { part: 'margins' } }));
    }
    return out;
  },
  aggregate(ctx) {
    const specs = this.expand(ctx), rows = [], tables = [], notes = [];
    const tr = (d) => M(ctx, specs.find((s) => s.design === d && s.tags.part === 'trim') || {});
    const mg = (d) => M(ctx, specs.find((s) => s.design === d && s.tags.part === 'margins') || {});
    const V = (f) => Object.fromEntries(ctx.designs.map((d) => [d, f(d)]));
    rows.push(reportedRow(ctx, 'landing T/W', 'landing-state T/W (end of the endurance study: reserve charge, landing pack temperature), moment-balanced', V((d) => tr(d)?.twBalancedLanding), 'moment-balanced T/W at landing', '', 'high', (d) => { const m = tr(d); return m ? `${fmt(m.twBalancedLanding, 2)} (plain ${fmt(m.twLanding, 2)}; worst corner ${fmt(m.twLandingMin, 2)})` : '—'; }));
    rows.push(reportedRow(ctx, 'reserve', 'endurance reserve in hover minutes (20 % reserve at landing)', V((d) => tr(d)?.reserveHoverMin), 'reserve', 'hover-min', 'high', (d) => { const m = tr(d); return m ? `${fmt(m.reserveHoverMin, 1)} min (${fmt(m.reserveWh, 0)} Wh; endurance ${m.enduranceStatus ?? '—'}, limits ${yes(m.enduranceLimitsOk)}${(m.enduranceViolations || []).length ? ` ${m.enduranceViolations.join(', ')}` : ''})` : '—'; }));
    rows.push(reportedRow(ctx, 'hover yaw', 'hover yaw authority (available ÷ required, nominal hover)', V((d) => mg(d)?.hoverNominal?.yaw), 'yaw authority fraction', '', 'high', (d) => { const m = mg(d); return m?.hoverNominal ? `${fmt(m.hoverNominal.yaw, 2)} (roll ${fmt(m.hoverNominal.roll, 2)}, pitch ${fmt(m.hoverNominal.pitch, 2)})` : '—'; }));
    rows.push(reportedRow(ctx, '+15 % mass collective', '+15 % mass hover: collective margin', V((d) => mg(d)?.hoverMass15?.collectiveG), 'collective margin', 'g', 'high', (d) => { const m = mg(d)?.hoverMass15; return m ? `${fmt(m.collectiveG, 2)} g (min axis ${fmt(Math.min(m.roll ?? Infinity, m.pitch ?? Infinity, m.yaw ?? Infinity), 2)})` : '—'; }));
    rows.push(reportedRow(ctx, 'end-of-conversion pitch', 'end of conversion (P2 end): nose-up pitch authority', V((d) => mg(d)?.endOfConversion?.pitchUp), 'pitch authority fraction', '', 'high', (d) => { const m = mg(d)?.endOfConversion; return m ? `${fmt(m.pitchUp, 2)} (${m.label})` : 'no P2 point (not a tilt conversion)'; }));
    rows.push(reportedRow(ctx, 'transition worst axis', 'transition corridor: worst axis (available ÷ required)', V((d) => { const t = mg(d)?.summary?.transition; return t ? Math.min(...['roll', 'pitch', 'yaw'].map((k) => t[k]?.fraction ?? Infinity)) : null; }), 'authority fraction', '', 'high', (d) => { const t = mg(d)?.summary?.transition; if (!t) return '—'; const k = ['roll', 'pitch', 'yaw'].reduce((a, b) => ((t[b]?.fraction ?? Infinity) < (t[a]?.fraction ?? Infinity) ? b : a)); return `${k} ${fmt(t[k]?.fraction, 2)} at ${t[k]?.point ?? '—'}${t.insufficient?.length ? ` (${t.insufficient.length} point-axes < 1)` : ''}`; }));
    rows.push(reportedRow(ctx, 'speed–pitch divergence', 'cruise (design speed) speed–pitch divergence: time to double', V((d) => mg(d)?.speedPitchDivergence?.doubleS), 'time to double', 's', 'high', (d) => { const m = mg(d); if (!m) return '—'; return m.speedPitchDivergence ? `${fmt(m.speedPitchDivergence.doubleS, 2)} s (σ ${fmt(m.speedPitchDivergence.sigma, 2)} 1/s)` : 'none (all cruise modes stable)'; }));
    // campaign-wide flown exposure
    const fl = campaignFlown(ctx);
    const by = (d) => fl.filter((s) => s.design === d).map((s) => M(ctx, s)).filter(Boolean);
    const battLim = (m) => (m.limitViolations || []).filter((n) => n.startsWith('batt-'));
    rows.push(reportedRow(ctx, 'battery-limit exposure', 'flown runs with a battery protection / limit violation (all groups)', V((d) => { const ms = by(d); return ms.length ? ms.filter((m) => battLim(m).length).length / ms.length : null; }), 'share of flown runs', '', 'low', (d) => { const ms = by(d); if (!ms.length) return '—'; const c = {}; for (const m of ms) for (const n of battLim(m)) c[n] = (c[n] || 0) + 1; return `${ms.filter((m) => battLim(m).length).length}/${ms.length}${Object.keys(c).length ? ` (${Object.entries(c).map(([k, v]) => `${k} ${v}`).join(', ')})` : ''}`; }));
    rows.push(reportedRow(ctx, 'VRS exposure', 'flown runs over the time-averaged VRS gate (D-G1b, all groups)', V((d) => { const ms = by(d); return ms.length ? ms.filter((m) => (m.domainFlags || []).includes('rotor-vrs')).length / ms.length : null; }), 'share of flown runs', '', 'low', (d) => { const ms = by(d); if (!ms.length) return '—'; const v = ms.map((m) => m.vrs).filter(Boolean); return `${ms.filter((m) => (m.domainFlags || []).includes('rotor-vrs')).length}/${ms.length} (max ${fmt(mx(v.map((x) => x.avgWs)), 2)} Ws avg, ${fmt(mx(v.map((x) => x.instWs)), 2)} instantaneous; ${v.filter((x) => x.longWs > 1).length} over at 50 rev)`; }));
    const sl = (d) => by(d).flatMap((m) => m.servoLoads || []);
    rows.push(reportedRow(ctx, 'tilt-servo load', 'tilt-servo peak static hinge moment ÷ stall torque (all flown runs)', V((d) => mx(sl(d).map((x) => x.staticTorqueFrac))), 'static torque fraction', '', 'low', (d) => { const x = sl(d); if (!x.length) return 'no tilt servo'; const w = x.reduce((a, b) => ((b.staticTorqueFrac ?? 0) > (a.staticTorqueFrac ?? 0) ? b : a)); return `${fmt(w.staticTorqueFrac, 2)} (${w.name}; peak ${fmt(mx(x.map((y) => y.peakTorqueFrac)), 2)}, overload max ${fmt(mx(x.map((y) => y.timeOverloadS)), 2)} s, saturated max ${fmt(mx(x.map((y) => y.timeSaturatedS)), 2)} s)`; }));
    const g14 = ctx.groups.includes('G14') && GROUPS.G14 ? firedOnly(ctx, GROUPS.G14.expand(ctx)).runs : [];
    if (g14.length) {
      const safe = (m) => m.outcome === 'safe landing';
      rows.push(reportedRow(ctx, 'servo-fault outcomes', 'servo faults (G14): safe landing without a limit violation', V((d) => { const ms = g14.filter((s) => s.design === d).map((s) => M(ctx, s)).filter(Boolean); return ms.length ? ms.filter(dg1Ok(safe)).length / ms.length : null; }), 'share of fault runs', '', 'high', (d) => { const ms = g14.filter((s) => s.design === d).map((s) => M(ctx, s)).filter(Boolean); return ms.length ? `${ms.filter(dg1Ok(safe)).length}/${ms.length} (safe/hard/loss ${outcomeCounts(ms)})` : '—'; }));
    }
    tables.push(tbl('G17 control authority (available ÷ required moment; ≥ 1 sufficient) and collective margin', ['design', 'hover nominal roll / pitch / yaw', 'hover +15 % mass roll / pitch / yaw, collective g', 'hover −10 °C SoC 0.2 yaw, collective g', 'end of conversion pitch up / down', 'transition worst', 'airplane worst', 'cruise motor-out'],
      ctx.designs.map((d) => { const m = mg(d); if (!m) return [DESIGN_SHORT[d], 'missing']; const h = m.hoverNominal, h5 = m.hoverMass15, hc = m.hoverColdLowSoc, e = m.endOfConversion; const worst = (t) => { if (!t) return '—'; const k = ['roll', 'pitch', 'yaw'].reduce((a, b) => ((t[b]?.fraction ?? Infinity) < (t[a]?.fraction ?? Infinity) ? b : a)); return `${k} ${fmt(t[k]?.fraction, 2)} (${t[k]?.point ?? '—'})`; }; const mo = m.motorOut;
        return [DESIGN_SHORT[d], h ? `${fmt(h.roll, 2)} / ${fmt(h.pitch, 2)} / ${fmt(h.yaw, 2)}` : '—', h5 ? `${fmt(h5.roll, 2)} / ${fmt(h5.pitch, 2)} / ${fmt(h5.yaw, 2)}, ${fmt(h5.collectiveG, 2)}` : '—', hc ? `${fmt(hc.yaw, 2)}, ${fmt(hc.collectiveG, 2)}` : '—', e ? `${fmt(e.pitchUp, 2)} / ${fmt(e.pitchDown, 2)}` : '—', worst(m.summary?.transition), worst(m.summary?.airplane), mo ? (mo.applicable ? `${mo.rotorName}: trim ${yes(mo.trimFeasible)}${mo.verdict ? `, ${mo.verdict}` : ''}${mo.minFraction != null ? `, min axis ${fmt(mo.minFraction, 2)}` : ''}` : `n/a (${mo.reason || '—'})`) : '—'];
      }),
      'src/analysis/authority.js designAuthority on the nominal model (15 °C sea level; the −10 °C / SoC 0.2 hover point is the cold low-charge corner). Fractions below 1 mean the axis cannot produce the required moment at that point with the configured allocation.'));
    tables.push(tbl('G17 cruise longitudinal modes at the design speed (linearised)', ['design', 'modes'],
      ctx.designs.map((d) => { const m = mg(d); return [DESIGN_SHORT[d], m ? (m.cruiseModes || []).map((x) => `${x.label}: ${fmt(x.re, 2)}${x.im ? ` ± ${fmt(Math.abs(x.im), 2)}i` : ''}${x.stable ? '' : ` UNSTABLE (doubles in ${fmt(x.doubleS, 2)} s)`}`).join('; ') : 'missing']; })));
    tables.push(tbl('G17 landing-state thrust margin and endurance feasibility (quick evaluatePreset, nominal design)', ['design', 'static T/W / balanced', 'landing T/W / balanced', 'landing T/W worst corner', 'endurance min', 'status', 'limitsOk', 'violations', 'reserve hover-min (Wh)', 'landing SoC / pack °C', 'hover / cruise trim'],
      ctx.designs.map((d) => { const m = tr(d); return m ? [DESIGN_SHORT[d], `${fmt(m.tw, 2)} / ${fmt(m.twBalanced, 2)}`, `${fmt(m.twLanding, 2)} / ${fmt(m.twBalancedLanding, 2)}`, fmt(m.twLandingMin, 2), fmt(m.enduranceMin, 1), m.enduranceStatus ?? '—', yes(m.enduranceLimitsOk), (m.enduranceViolations || []).join(', ') || '—', `${fmt(m.reserveHoverMin, 1)} (${fmt(m.reserveWh, 0)})`, `${fmt(m.landingSocEc, 3)} / ${fmt(m.landingPackTempC, 1)}`, `${m.hoverTrimStatus ?? '—'} / ${m.cruiseTrimStatus ?? '—'}`] : [DESIGN_SHORT[d], 'missing']; })));
    notes.push(`campaign-wide exposure rows: ${fl.length} flown runs of the selected groups (G17 itself flies nothing).`);
    return { rows, tables, notes };
  },
});

// ------------------------------------------------------------------------------------------------ campaign assembly
/** All run specs of the selected groups, deduplicated by cache key (a run shared by two groups is flown once). */
export function expandAll(ctx) {
  const byKey = new Map();
  for (const id of ctx.groups) {
    const g = GROUPS[id];
    if (!g) throw new Error(`unknown group ${id}`);
    for (const s of g.expand(ctx)) if (!byKey.has(s.key)) byKey.set(s.key, s);
  }
  return [...byKey.values()];
}

/** Campaign context: { designs, groups, seeds, quick, versionTag, results: Map(key → { metrics }), roles, servoRoles }. */
export function makeContext(o = {}) {
  return {
    designs: o.designs ?? [...DESIGNS], groups: o.groups ?? Object.keys(GROUPS), seeds: o.seeds ?? null, quick: !!o.quick,
    versionTag: o.versionTag ?? CAMPAIGN_VERSION, results: o.results ?? new Map(), roles: o.roles ?? null, servoRoles: o.servoRoles ?? null,
  };
}

function winnerText(dec) {
  if (!dec) return 'n/a';
  if (dec.result === 'win') return DESIGN_SHORT[dec.winner] || dec.winner;
  if (dec.result === 'tie') return `tie (${dec.tie.map((d) => DESIGN_SHORT[d] || d).join(', ')})`;
  if (dec.result === 'not established') return 'not established (model domain)';
  if (dec.result === 'reported') return 'reported (not scored)';
  return 'n/a';
}
/** Rows that take part in the scoreboard: decided (win / tie) and established both ways (D-G1). */
const scored = (r) => r.decision && (r.decision.result === 'win' || r.decision.result === 'tie');

// ------------------------------------------------------------------------------------------------ uncertainty attachment
/**
 * Energy-class row → uncertainty-study metric (src/analysis/uncertainty.js METRICS): explicit row.ucMetric, else by unit /
 * metric text. Rows with no study counterpart (pack temperature rise) get none.
 */
export function uncertaintyMetricOf(row) {
  if (row.ucMetric) return row.ucMetric;
  if (row.rule !== 'energy') return null;
  const t = `${row.metric} ${row.label}`.toLowerCase();
  if (row.unit === 'Wh') return 'missionEnergyWh';
  if (row.unit === 'Wh/km' || row.unit === 'km') return 'cruisePowerW';
  if (row.unit === 'min' && /hover/.test(t)) return 'hoverPowerW';
  if (row.unit === 'min' && /endurance/.test(t)) return /cold-soaked/.test(t) && /−10|-10/.test(t) ? 'enduranceColdMin' : 'enduranceMin';
  return null;
}
const UNC_DIRECTION = { missionEnergyWh: 'low', enduranceMin: 'high', enduranceColdMin: 'high', enduranceIsoColdMin: 'high', cruisePowerW: 'low', hoverPowerW: 'low' };

/**
 * Attach the uncertainty study (docs/uncertainty/results.json: { meta, nominal, summary: { N, rank1, pairs } }) to every
 * energy-class row of a summary (aggregateAll output; mutated and returned): P(rank 1) per design and the paired 90 %
 * interval of the difference to the row's best design, with the study's verdict. The decision rule stays the 3 % tie floor
 * (audit F26); a WIN is additionally counted as "robust to parameter uncertainty" when every paired interval of the winner
 * vs the others excludes zero in the winner's favour. The study evaluates the NOMINAL designs at 15 °C sea level: on any
 * other row (variant, temperature, plan, flown energy) its interval is a proxy (ucExact false), flagged as such. Staleness:
 * the study's nominal metrics are compared with this campaign's own nominal trim (summary.nominalTrim); > 0.5 % apart on any
 * design → stale (the study was run on other code / parameters); a 'PRELIMINARY' note in the study meta is passed on.
 * unc = null → every row gets uncertainty: null and summary.uncertainty = { available: false } (the report fills the columns
 * when the file is present).
 */
export function attachUncertainty(summary, unc) {
  const D = summary.designs;
  if (!unc || !unc.summary) {
    summary.uncertainty = { available: false, note: 'docs/uncertainty/results.json not found when this summary was written: the uncertainty columns are empty (scripts/campaign-report.js fills them once the study exists)' };
    for (const g of summary.groups || []) for (const r of g.rows || []) if (r.rule === 'energy') r.uncertainty = null;
    return summary;
  }
  const meta = unc.meta || {}, S = unc.summary;
  const stale = [];
  for (const d of D) {
    const sn = unc.nominal?.[d]?.metrics, cn = summary.nominalTrim?.[d];
    if (!sn || !cn) continue;
    for (const k of ['missionEnergyWh', 'enduranceMin', 'cruisePowerW', 'hoverPowerW']) {
      if (Number.isFinite(sn[k]) && Number.isFinite(cn[k]) && Math.abs(sn[k] / cn[k] - 1) > 0.005) stale.push(`${DESIGN_SHORT[d]} ${k}: study ${sn[k].toFixed(2)} vs campaign ${cn[k].toFixed(2)}`);
    }
  }
  const preliminary = /prelim/i.test(meta.note || '');
  summary.uncertainty = {
    available: true, generated: meta.generated ?? null, draws: S.N ?? meta.draws ?? null, level: meta.level ?? 0.9, note: meta.note ?? null,
    preliminary, stale: stale.length > 0, staleDetail: stale, checkedAgainstCampaign: !!summary.nominalTrim,
  };
  const pairOf = (a, b) => {
    for (const p of S.pairs || []) {
      if (p.a === a && p.b === b) return { p, sign: 1 };
      if (p.a === b && p.b === a) return { p, sign: -1 };
    }
    return null;
  };
  for (const d of D) summary.scoreboard[d].winsRobustUnc = 0;
  for (const g of summary.groups || []) {
    for (const d of D) if (g.scoreboard?.[d]) g.scoreboard[d].winsRobustUnc = 0;
    for (const r of g.rows || []) {
      if (r.rule !== 'energy') continue;
      const metric = uncertaintyMetricOf(r);
      if (!metric) { r.uncertainty = { metric: null, note: 'no counterpart in the uncertainty study' }; continue; }
      const rank1 = S.rank1?.[metric] ? Object.fromEntries(D.map((d) => [d, S.rank1[metric][d]?.p ?? null])) : null;
      // reference design of the paired intervals: the winner, else the best value
      const vals = D.filter((d) => Number.isFinite(r.values?.[d]));
      const better = r.better === 'high' ? 'high' : 'low';
      const best = r.decision?.winner || (vals.length ? vals.reduce((a, b) => ((better === 'low' ? r.values[b] < r.values[a] : r.values[b] > r.values[a]) ? b : a)) : null);
      const dirStudy = UNC_DIRECTION[metric];
      const pairs = [];
      let robust = best != null && vals.length > 1;
      for (const x of D) {
        if (!best || x === best) continue;
        const pr = pairOf(best, x);
        const pm = pr?.p?.metrics?.[metric];
        if (!pm) { robust = false; pairs.push({ a: best, b: x, interval: null, verdict: 'no study pair' }); continue; }
        // difference best − x in study units (pair stored as A − B; sign −1 swaps it)
        const iv = pm.interval ? (pr.sign === 1 ? pm.interval : [-pm.interval[1], -pm.interval[0]]) : null;
        const pBestBetter = pm.pPositive == null ? null : (dirStudy === 'low' ? (pr.sign === 1 ? 1 - pm.pPositive : pm.pPositive) : (pr.sign === 1 ? pm.pPositive : 1 - pm.pPositive));
        const bestBetter = iv ? (dirStudy === 'low' ? iv[1] < 0 : iv[0] > 0) : false;
        if (!bestBetter) robust = false;
        pairs.push({ a: best, b: x, interval: iv, level: pm.level ?? 0.9, nominal: pm.nominal == null ? null : pr.sign * pm.nominal, pBestBetter, verdict: bestBetter ? `${DESIGN_SHORT[best]} better` : (iv && (dirStudy === 'low' ? iv[0] > 0 : iv[1] < 0)) ? `${DESIGN_SHORT[x]} better` : 'inconclusive' });
      }
      const winRobust = r.decision?.result === 'win' && robust;
      r.uncertainty = { metric, exact: !!r.ucExact, proxy: !r.ucExact, rank1, ref: best, pairs, winRobust, stale: stale.length > 0, preliminary };
      if (winRobust && r.decision.winner) { summary.scoreboard[r.decision.winner].winsRobustUnc++; if (g.scoreboard?.[r.decision.winner]) g.scoreboard[r.decision.winner].winsRobustUnc++; }
    }
  }
  return summary;
}
/** docs/uncertainty/results.json → the parts attachUncertainty reads ({ meta, nominal, summary: { N, rank1, pairs } }), or null. */
export function reduceUncertainty(j) {
  if (!j || !j.summary) return null;
  const S = j.summary;
  return {
    meta: j.meta ?? null, nominal: j.nominal ?? null,
    summary: {
      N: S.N, rank1: S.rank1 ?? null,
      pairs: (S.pairs || []).map((p) => ({ a: p.a, b: p.b, label: p.label, metrics: Object.fromEntries(Object.entries(p.metrics || {}).map(([k, v]) => [k, { nominal: v.nominal, mean: v.mean, median: v.median, interval: v.interval, level: v.level, interval95: v.interval95, pPositive: v.pPositive, verdict: v.verdict }])) })),
    },
  };
}
/** Compact text of a row's uncertainty attachment (summary.md / tables.md). */
export function uncertaintyText(r) {
  const u = r.uncertainty;
  if (u === undefined) return '';
  if (!u) return 'study absent';
  if (!u.metric) return u.note || '—';
  const p = u.rank1 ? Object.entries(u.rank1).map(([d, v]) => `${DESIGN_SHORT[d]} ${v == null ? '—' : v.toFixed(2)}`).join(', ') : '—';
  const pr = (u.pairs || []).map((x) => `${DESIGN_SHORT[x.a]}−${DESIGN_SHORT[x.b]} ${x.interval ? `[${x.interval[0].toFixed(1)}, ${x.interval[1].toFixed(1)}]` : '—'} (${x.verdict})`).join('; ');
  return `${u.metric}${u.exact ? '' : ' (proxy: nominal designs)'}; P(rank 1) ${p}; 90 % paired ${pr || '—'}${u.winRobust ? '; win robust to parameter uncertainty' : ''}${u.stale ? '; STUDY STALE' : u.preliminary ? '; study preliminary' : ''}`;
}

/** Aggregate every selected group + a scoreboard of wins / ties per design. extra.uncertainty: the uncertainty study (optional). */
export function aggregateAll(ctx, extra = {}) {
  const groups = [];
  const board = {};
  for (const d of ctx.designs) board[d] = { wins: 0, ties: 0, rows: 0, notEstablished: 0 };
  const { uncertainty, ...rest } = extra;
  for (const id of ctx.groups) {
    const g = GROUPS[id];
    const specs = g.expand(ctx);
    const have = specs.filter((s) => ctx.results.has(s.key)).length;
    let agg;
    try { agg = g.aggregate(ctx); } catch (e) { agg = { rows: [], tables: [], notes: [`aggregation error: ${e && e.message}`] }; }
    const gb = {}; for (const d of ctx.designs) gb[d] = { wins: 0, ties: 0 };
    let decided = 0, notEst = 0, reported = 0;
    for (const r of agg.rows) {
      r.winner = winnerText(r.decision);
      if (r.decision.result === 'not established') notEst++;
      if (r.decision.result === 'reported') reported++;
      if (!scored(r)) continue;
      decided++;
      if (ctx.designs.length < 2) continue;   // a single design wins nothing
      for (const d of ctx.designs) {
        if (r.decision.winner === d) { gb[d].wins++; board[d].wins++; }
        if (r.decision.tie.includes(d)) { gb[d].ties++; board[d].ties++; }
      }
    }
    for (const d of ctx.designs) { board[d].rows += ctx.designs.length < 2 ? 0 : decided; board[d].notEstablished += notEst; }
    // result-status counts of this group's flown runs per design (D-G1 pre-registered reported rows)
    const status = {};
    for (const d of ctx.designs) status[d] = statusCounts(specs.filter((s) => s.method === 'flown' && s.design === d).map((s) => M(ctx, s)).filter(Boolean));
    groups.push({ id, title: g.title, question: g.question, method: g.method, metrics: g.metrics, grid: g.grid(ctx), runs: specs.length, runsDone: have, scoreboard: gb, rowsDecided: decided, rowsNotEstablished: notEst, rowsReported: reported, status, ...agg });
  }
  // result-status counts of the flown runs per design (validate.js evaluateRun status; missionPass = mission criteria alone)
  const resultStatus = {};
  for (const d of ctx.designs) resultStatus[d] = { flown: 0, missionPass: 0, dg1Pass: 0, domainOnly: 0, limitViolation: 0 };
  const seen = new Set();
  for (const id of ctx.groups) for (const sp of GROUPS[id].expand(ctx)) {
    if (seen.has(sp.key)) continue;
    seen.add(sp.key);
    const m = ctx.results.get(sp.key)?.metrics;
    if (sp.method !== 'flown' || !m || !resultStatus[sp.design]) continue;
    const c = resultStatus[sp.design], st = m.status ?? (m.pass === true ? 'pass' : m.pass === false ? 'mission-fail' : 'unknown');
    c.flown++; c[st] = (c[st] || 0) + 1; if (m.missionPass ?? m.pass) c.missionPass++;
    const sc = scoreRun(m);
    if (sc?.passIgnoringDomain) c.dg1Pass++;
    if (sc?.domainOnly) c.domainOnly++;
    if (sc?.limitViolation) c.limitViolation++;
  }
  // the campaign's own nominal trim (staleness check of the uncertainty study)
  const nominalTrim = {};
  for (const d of ctx.designs) {
    const m = M(ctx, makeRun({ group: 'G1', scenario: 'nominal', design: d, variant: {}, method: 'trim', trim: { kind: 'design' }, env: calmEnv() }, ctx.versionTag));
    if (m) nominalTrim[d] = { missionEnergyWh: m.missionEnergyWh, enduranceMin: m.enduranceMin, cruisePowerW: m.cruiseW, hoverPowerW: m.hoverW };
  }
  const sum = { version: ctx.versionTag, campaign: CAMPAIGN_VERSION, designs: ctx.designs, quick: ctx.quick, seeds: ctx.seeds, rules: RULES, scoring: SCORING_TEXT, scoreboard: board, resultStatus, nominalTrim: Object.keys(nominalTrim).length ? nominalTrim : null, groups, ...rest };
  return attachUncertainty(sum, uncertainty ?? null);
}
export const SCORING_TEXT = 'D-G1: success = the row criterion (mission criteria / hold < 2 m / safe landing) AND no operational-limit violation (battery over-current, voltage floor, cutoff, temperature, brownout; servo overload; tilt prop strike; structural load factor) AND no numerical / solver failure; DOMAIN-only runs (a rotor-model-domain flag is the only problem) are scored on the criterion, and every decision is re-taken with them counted as failures (value rows: left out) — a row whose decision changes reads "not established (model domain)" and is excluded from the scoreboard. VRS gate (D-G1b): descent ratio time-averaged over 20 rotor revolutions (50 revolutions = sensitivity; instantaneous, minimum descent ratio and Johnson-core exposure = diagnostics).';

const mdCell = (x) => String(x ?? '—').replace(/\|/g, '\\|').replace(/\n/g, ' ');
function mdTable(head, rows) {
  return [`| ${head.map(mdCell).join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${head.map((_, i) => mdCell(r[i])).join(' | ')} |`)].join('\n');
}
const ST_SHORT = [['pass', 'pass'], ['operational-limit-violation', 'limit'], ['mission-fail', 'fail'], ['invalid-model-domain', 'domain'], ['solver-nonconvergence', 'solver'], ['numerical-failure', 'numeric']];
/** Status counts text { pass: n, ... } → 'pass 5, fail 1 …'. */
export const statusText = (c) => (c && c.n ? ST_SHORT.filter(([k]) => c[k]).map(([k, l]) => `${l} ${c[k]}`).join(', ') + (c.domainOnly ? ` (DOMAIN-only ${c.domainOnly})` : '') : '—');
/** Exposure text of one rate row × design (status, limit violations, domain flags, VRS). */
export function exposureText(e) {
  if (!e || !e.n) return '—';
  const lim = Object.entries(e.limits || {}).map(([k, v]) => `${k} ${v}`).join(', ');
  const dom = Object.entries(e.domain || {}).map(([k, v]) => `${k} ${v}`).join(', ');
  const v = e.vrs;
  const vt = v ? `VRS gate ${v.runsOverGate}/${e.n} (50-rev ${v.runsOverGateLong}, inst ${v.runsOverGateInstant}); max ${fmt(v.maxAvgWs, 2)} Ws avg / ${fmt(v.maxInstWs, 2)} inst / ${fmt(v.maxCoreWs, 2)} core; min x̄ ${fmt(v.minDescentRatioAvg, 2)}` : 'VRS —';
  return `${statusText(e.status)}; limits: ${lim || 'none'}; domain: ${dom || 'none'}; ${vt}`;
}

/** Compact Markdown rendering of aggregateAll()'s summary. */
export function renderSummaryMd(sum) {
  const D = sum.designs, out = [];
  out.push('# Design-comparison campaign (updated physics) — summary', '');
  out.push(`Designs: ${D.map((d) => DESIGN_SHORT[d]).join(', ')} (tilt-2p2 = main). ${sum.quick ? '**QUICK run (reduced grids, 1 seed) — not the campaign result.** ' : ''}Code version tag: \`${sum.version}\`.${sum.generated ? ` Generated ${sum.generated}.` : ''}`, '');
  const pv = sum.provenance;
  if (pv) out.push(`Provenance: git ${pv.gitCommit ? pv.gitCommit.slice(0, 12) : 'unknown'}${pv.gitDirty ? ` + uncommitted changes in ${(pv.gitDirtyFiles || []).length} of its files` : ''}, code hash ${String(pv.codeHash).slice(0, 16)} (import closure of ${(pv.codeEntries || []).join(', ')}), node ${pv.node}, dt ${pv.dt} s, controller ${pv.ctrlHz} Hz, seeds ${pv.seeds && pv.seeds.length ? pv.seeds.join(',') : 'per group (G8 ' + G8_SEEDS.join('/') + ', G9 ' + G9_SEEDS.join('/') + ', others ' + DEFAULT_SEEDS.join('/') + '; quick: first seed)'}; command \`${pv.command}\`.`, '');
  if (sum.resultStatus) {
    out.push('Result status of the flown runs (validate.js evaluateRun status, precedence numerical > solver > model domain > mission > operational limit > pass; "D-G1 pass" = mission criteria and no operational-limit violation, DOMAIN-only included): ' +
      D.map((d) => { const c = sum.resultStatus[d] || {}; return `${DESIGN_SHORT[d]} ${ST_SHORT.filter(([k]) => c[k]).map(([k, l]) => `${l} ${c[k]}`).join(', ') || '—'} of ${c.flown ?? 0} (mission criteria ${c.missionPass ?? 0}, D-G1 pass ${c.dg1Pass ?? 0}, DOMAIN-only ${c.domainOnly ?? 0}, limit violation ${c.limitViolation ?? 0})`; }).join('; ') + '.', '');
  }
  out.push(`Scoring: ${sum.scoring || SCORING_TEXT}`, '');
  out.push('Decision rules (fixed before any result was looked at, docs/campaign/README.md; unchanged in campaign-3): pass / success rates — a design wins only if its 95 % Wilson interval does not overlap the runner-up\'s, else tie; energy / power / endurance / range — win only if better by > 3 %, else tie (the uncertainty study\'s paired interval and P(rank 1) are attached, audit F26); continuous robustness (hold error, altitude loss, touchdown speed) — win only if > 25 % better AND the seed spreads [min–max] do not overlap; envelopes — win if ≥ 2 grid steps higher, or 1 step with disjoint Wilson intervals at the runner-up\'s first failing point.', '');
  const u = sum.uncertainty;
  if (u) out.push(u.available ? `Uncertainty study: ${u.draws} draws, ${u.generated ?? '—'}${u.preliminary ? ', marked PRELIMINARY by its author' : ''}${u.stale ? `; **STALE against this campaign's nominal trim** (${u.staleDetail.slice(0, 4).join('; ')}${u.staleDetail.length > 4 ? '; …' : ''}): its intervals are not on the same physics` : u.checkedAgainstCampaign ? '; nominal metrics agree with this campaign\'s nominal trim (≤ 0.5 %)' : ''}.` : `Uncertainty study: ${u.note}`, '');
  out.push('## Scoreboard (rows won / tied, all groups)', '');
  const hasUnc = !!(u && u.available);
  out.push(mdTable(['group', ...D.map((d) => DESIGN_SHORT[d]), 'decided rows', 'not established (model domain)', 'reported (not scored)', 'runs'], [
    ...sum.groups.map((g) => [`${g.id} ${g.title}`, ...D.map((d) => `${g.scoreboard[d].wins} / ${g.scoreboard[d].ties}${hasUnc ? ` (${g.scoreboard[d].winsRobustUnc ?? 0} unc.-robust)` : ''}`), g.rowsDecided, g.rowsNotEstablished ?? 0, g.rowsReported ?? 0, `${g.runsDone}/${g.runs}`]),
    ['**all**', ...D.map((d) => `**${sum.scoreboard[d].wins} / ${sum.scoreboard[d].ties}**${hasUnc ? ` (${sum.scoreboard[d].winsRobustUnc ?? 0} unc.-robust)` : ''}`), sum.groups.reduce((a, g) => a + g.rowsDecided, 0), sum.groups.reduce((a, g) => a + (g.rowsNotEstablished ?? 0), 0), sum.groups.reduce((a, g) => a + (g.rowsReported ?? 0), 0), sum.groups.reduce((a, g) => a + g.runs, 0)],
  ]));
  out.push('', 'Wins count rows where one design is decisively better; ties count rows where the design is among the statistically tied best; rows whose decision depends on how DOMAIN-only runs are counted are listed as not established and not counted. "unc.-robust": energy-class wins whose paired 90 % interval of the uncertainty study excludes zero against every other design. Rows differ in importance — read the group tables.', '');
  for (const g of sum.groups) {
    out.push(`## ${g.id} — ${g.title}`, '', `**Question.** ${g.question}`, '', `**Method.** ${g.method}`, '');
    if (g.status) out.push(`Result status of the flown runs: ${D.map((d) => `${DESIGN_SHORT[d]} ${statusText(g.status[d])}`).join('; ')}.`, '');
    if (g.rows.length) {
      const uncCol = g.rows.some((r) => r.uncertainty !== undefined && r.rule === 'energy');
      out.push(mdTable(['scenario', 'deciding metric', ...D.map((d) => DESIGN_SHORT[d]), 'winner', 'margin / rule', 'n runs', ...(uncCol ? ['uncertainty study'] : [])],
        g.rows.map((r) => [r.label, `${r.metric}${r.unit ? ` (${r.unit})` : ''}${r.better === 'high' ? ' ↑' : ' ↓'}`, ...D.map((d) => r.display[d]), r.winner, r.decision.text, D.map((d) => r.n[d] ?? 0).join('/'), ...(uncCol ? [r.rule === 'energy' ? uncertaintyText(r) : ''] : [])])));
      const nn = g.rows.filter((r) => r.notes);
      if (nn.length) out.push('', ...nn.map((r) => `- ${r.label}: ${r.notes}`));
      out.push('');
      const er = g.rows.filter((r) => r.exposure);
      if (er.length) {
        out.push(`**${g.id} status, limit and VRS exposure of the rate rows (pre-registered reported rows, D-G1)**`, '');
        out.push(mdTable(['row', ...D.map((d) => DESIGN_SHORT[d])], er.map((r) => [r.label, ...D.map((d) => exposureText(r.exposure[d]))])), '');
      }
    }
    for (const t of g.tables || []) { out.push(`**${t.title}**`, '', mdTable(t.head, t.rows)); if (t.note) out.push('', t.note); out.push(''); }
    if (g.notes && g.notes.length) out.push(...g.notes.map((n) => `- ${n}`), '');
  }
  return out.join('\n');
}

/** results.jsonl line of one run. */
export function resultLine(spec, res) {
  const m = res?.metrics || null;
  const sc = m && spec.method === 'flown' ? scoreRun(m) : null;
  return {
    group: spec.group, scenario: spec.scenario, design: spec.design, key: spec.key, method: spec.method,
    variant: spec.variant, variantLabel: variantLabel(spec.variant), env: spec.env, envLabel: spec.env ? envLabel(spec.env) : null,
    mission: spec.mission, seed: spec.seed, sensors: spec.sensors, faults: spec.faults, plant: spec.plant, trim: spec.trim, tags: spec.tags,
    modelForm: spec.modelForm ?? null, initial: spec.initial ?? null,
    outcome: m ? (spec.method === 'flown' ? m.outcome : 'trim') : res?.error ? 'error' : 'missing', pass: m ? m.pass ?? null : null,
    status: m ? m.status ?? null : res?.error ? 'error' : null, missionPass: m ? m.missionPass ?? null : null,
    dg1Pass: sc ? sc.passIgnoringDomain : null, domainOnly: sc ? sc.domainOnly : null, limitViolations: m ? m.limitViolations ?? null : null, vrs: m ? m.vrs ?? null : null,
    metrics: m, error: res?.error ?? null, wallS: res?.wallS ?? null,
  };
}
