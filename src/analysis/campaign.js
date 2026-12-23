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

import { G0 } from '../core/math.js';
import { getPreset } from '../vehicle/presets.js';
import { buildVehicle } from '../vehicle/builder.js';
import { createBattery } from '../physics/battery.js';
import { Simulator } from '../sim/simulator.js';
import { buildMission, estimateMissionTime } from '../sim/mission.js';
import { makeTrimContext, trimHover, fwTrim } from './trim.js';
import {
  powerCurve, enduranceEstimate, enduranceBudget, enduranceThermal, coldEnduranceStudy, transitionEnergyEstimate, packThermalModel,
} from './performance.js';
import { evaluatePreset, MISSION_SENSORS } from './tradestudy.js';
import { checkRequirements } from './requirements.js';

// ------------------------------------------------------------------------------------------------ constants
/** Bump when the run executors / metric extraction change (part of every cache key, with the simulator source hash). */
export const CAMPAIGN_VERSION = 'campaign-2';
export const DESIGNS = Object.freeze(['tilt-2p2', 'quadplane', 'tailsitter-quad']);
export const DESIGN_SHORT = Object.freeze({ 'tilt-2p2': 'tilt-2p2', quadplane: 'quadplane', 'tailsitter-quad': 'tailsitter' });
export const DEFAULT_SEEDS = Object.freeze([0, 5, 9]);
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
      vStallCtrl: m.derived.vStall ?? null, fwVsFloor: m.control?.fwVsFloor ?? 1.25,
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
  };
}
export function runKey(spec, versionTag = CAMPAIGN_VERSION) { return hashString(`${versionTag}|${stableStringify(keyFields(spec))}`); }

/** Rough wall-clock cost of a run (s, one core) for ETA and longest-first scheduling. */
export function estimateCost(spec) {
  if (spec.method === 'trim') return { design: 1.5, speeds: 1.2, basis: 2.5, thermal: 1.5 }[spec.trim?.kind] ?? 1.5;
  const t = spec.expectSimS ?? spec.maxTime ?? 120;
  return 0.5 + t / 16;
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
function instantBackTable(ctx, runs, condOf, title) {
  const rows = [];
  const conds = [...new Set(runs.map(condOf))];
  for (const d of ctx.designs) for (const c of conds) {
    const ms = runs.filter((s) => s.design === d && condOf(s) === c).map((s) => M(ctx, s)).filter(Boolean);
    const ib = ms.map((m) => ({ m, h: instantBackHandover(m) })).filter((x) => x.h);
    if (!ib.length) continue;
    const onlyBack = ib.filter(({ m }) => m.pass === false && (m.failures || []).length && m.failures.every((f) => BACK_CHECKS.has(f)) && !(m.aborts || []).length);
    const within = onlyBack.filter(({ h }) => h.hoverAltLoss != null && h.hoverAltLoss < BACK_LIMIT_M && h.hoverAltGain != null && h.hoverAltGain < BACK_LIMIT_M);
    const k = ms.filter((m) => m.pass === true).length;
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
  return m;
}

/**
 * Fly one mission. Uses the Simulator directly (= runMission) with two additions that do not change the physics:
 * a lower telemetry rate for long missions (memory) and, for fault runs, an early stop once the vehicle has been
 * landed for 5 s (a quad-chute landing would otherwise idle on the ground until maxTime).
 */
export function executeFlown(spec, deps = {}) {
  const { params } = applyVariant(getPreset(spec.design), spec.variant);
  const model = buildVehicle(params);
  const longRun = (spec.expectSimS ?? spec.maxTime ?? 0) > 900;
  const opts = {
    env: spec.env, missionType: spec.mission.type, missionOpts: spec.mission.opts || {}, sensors: spec.sensors ?? 'realistic',
    seed: 1 + (spec.seed || 0), maxTime: spec.maxTime, logHz: longRun ? 2 : 10,
  };
  if (spec.plant) opts.plant = spec.plant;
  if (spec.faults && spec.faults.length) opts.faults = spec.faults;
  const sim = new Simulator(model, opts);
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

/** Pass counts { design: { k, n, missing } } over runs (m.pass === true is a success). */
function passCounts(ctx, runs, ok = (m) => m.pass === true) {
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

function rateRow(ctx, scenario, label, runs, metric = 'pass rate (validate.js criteria)', ok) {
  const c = passCounts(ctx, runs, ok);
  const values = {}, display = {}, n = {};
  for (const d of ctx.designs) {
    values[d] = c[d].n ? c[d].k / c[d].n : null;
    display[d] = c[d].n ? `${c[d].k}/${c[d].n}` + (c[d].missing ? ` (+${c[d].missing} missing)` : '') : '—';
    n[d] = c[d].n;
  }
  return { scenario, label, metric, unit: '', better: 'high', rule: 'rate', values, display, n, decision: decideRate(c) };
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
  return { scenario, label, metric, unit, better, rule: 'energy', values, display, n, decision: decideEnergy(values, better), notes };
}

function contRow(ctx, scenario, label, runs, pick, metric, unit, better = 'low', d = 2) {
  const samples = {}, values = {}, display = {}, n = {};
  for (const x of ctx.designs) samples[x] = [];
  for (const s of runs) { const m = M(ctx, s); if (m && samples[s.design]) { const v = pick(m); if (Number.isFinite(v)) samples[s.design].push(v); } }
  for (const x of ctx.designs) {
    const xs = samples[x];
    values[x] = xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : null;
    display[x] = xs.length ? `${values[x].toFixed(d)} [${Math.min(...xs).toFixed(d)}–${Math.max(...xs).toFixed(d)}]` : '—';
    n[x] = xs.length;
  }
  return { scenario, label, metric, unit, better, rule: 'continuous', values, display, n, decision: decideContinuous(samples, better) };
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
  method: 'trim: quick evaluatePreset (power curve, endurance with sag and temperature, graded static T/W with pack sag, full-throttle cell current, 10 m/s wind hover trim, reference-mission energy with estimated transitions) and checkRequirements; flown: transition-test (30 s cruise), validate.js pass criteria',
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
      rows.push(energyRow(ctx, `payload ${kg} kg`, `payload ${kg} kg (trim)`, vals, 'reference-mission energy', 'Wh', 'low', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.missionEnergyWh)} (margin ${fmt(m.batteryMarginPct, 0)} %, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null));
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
      rows.push(energyRow(ctx, `growth +${Math.round(gr * 100)} %`, `empty mass +${Math.round(gr * 100)} % (trim)`, vals, 'reference-mission energy', 'Wh', 'low', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.missionEnergyWh)} (margin ${fmt(m.batteryMarginPct, 0)} %, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null));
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
      rows.push(energyRow(ctx, lab, `${lab} (trim)`, vals, 'reference-mission energy', 'Wh', 'low', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.missionEnergyWh)} (V_s ${fmt(m.vStall)}, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null));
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
    return { rows, tables, notes, verification: ver, crossovers: xs };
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
const passOk = (m) => m.pass === true;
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
      rows.push(energyRow(ctx, `${T} °C ${h} m`, `${T} °C, ${h} m (trim)`, vals, 'cruise endurance', 'min', 'high', (d) => { const m = M(ctx, rs.find((s) => s.design === d) || {}); return m ? `${fmt(m.enduranceMin)} (hover ${fmt(m.hoverW, 0)} W, T/W ${fmt(m.tw, 2)})` : '—'; }, notes.join('; ') || null));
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
  method: 'transition-test (30 s cruise at the design speed) with mean wind from 0/45/90/135/180°, Dryden turbulence \'auto\' (MIL-HDBK-1797 intensity from the mean wind), seeds 0/5/9 (common random numbers); validate.js pass criteria',
  grid(ctx) { return { winds: ctx.quick ? [6.5] : [0, 3, 5, 6.5, 8, 10, 12], dirs: ctx.quick ? [90] : [0, 45, 90, 135, 180], seeds: seedsFor(ctx) }; },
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
    const envs = {}, pooled = {}, worst = {};
    for (const d of ctx.designs) { const e = windEnvelope(ctx, runs, d, g.winds, passOk); envs[d] = e.env; pooled[d] = e.pooled; worst[d] = e.worstDir; }
    rows.push({ scenario: 'envelope', label: 'wind envelope (≥ 2/3 pass from every direction)', metric: 'max mean wind', unit: 'm/s', better: 'high', rule: 'envelope', values: envs, display: Object.fromEntries(ctx.designs.map((d) => [d, envs[d] == null ? `< ${g.winds[0]}` : `${envs[d]}`])), n: Object.fromEntries(ctx.designs.map((d) => [d, runs.filter((s) => s.design === d && M(ctx, s)).length])), decision: decideEnvelope(envs, g.winds, pooled) });
    for (const w of g.winds.filter((x) => x === OPS_WIND || x === 10)) rows.push(contRow(ctx, `${w} m/s alt loss`, `${w} m/s: worst transition altitude loss (per run)`, runs.filter((s) => s.tags.w === w), (m) => m.altLossMax, 'transition altitude loss', 'm'));
    for (const w of g.winds.filter((x) => x === OPS_WIND)) {
      rows.push(contRow(ctx, `${w} m/s touchdown`, `${w} m/s: worst touchdown speed`, runs.filter((s) => s.tags.w === w), (m) => m.tdWorstSpeed, 'touchdown speed', 'm/s'));
      const vals = {}, nDone = {}, nAll = {};
      for (const d of ctx.designs) { const ms = runs.filter((s) => s.design === d && s.tags.w === w).map((s) => M(ctx, s)).filter(Boolean); vals[d] = mean(ms.map(doneWh)); nDone[d] = ms.filter((m) => doneWh(m) != null).length; nAll[d] = ms.length; }
      rows.push(energyRow(ctx, `${w} m/s energy`, `${w} m/s: mission energy (mean over the completed runs, directions × seeds)`, vals, 'transition-test energy', 'Wh', 'low', (d) => (vals[d] != null ? `${fmt(vals[d])} (${nDone[d]}/${nAll[d]} completed)` : '—')));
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
    return { rows, tables, envelopes: { transition: envs } };
  },
});

// ---- G9 hover gust hold
const G9_HOVER = { hoverTime: 40 };
defGroup({
  id: 'G9', title: 'Hover position hold in wind and gusts', question: 'How well does each design hold position in hover with mean wind plus a discrete gust, and up to which wind does it stay within 2 m?',
  method: 'hover-gust mission (40 s hover hold, validate.js gust case) with mean wind from 0/90/180°, Dryden \'auto\', a 1-cosine gust of 0 / 3.5 / 6 m/s at t = 25 s for 3 s from the wind direction; seeds 0/5; hold error over the hold = controller (navigation estimate vs the hold point, design-dependent) and true (adds the GNSS/EKF drift)',
  grid(ctx) { return { winds: ctx.quick ? [6.5] : [0, 4, 6.5, 8, 10, 12], gusts: ctx.quick ? [3.5] : [0, 3.5, 6], dirs: ctx.quick ? [90] : [0, 90, 180], seeds: seedsFor(ctx, [0, 5]) }; },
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
        const envs = {}, pooled = {};
        for (const d of ctx.designs) { const e = windEnvelope(ctx, ra, d, g.winds, holdOk(key)); envs[d] = e.env; pooled[d] = e.pooled; }
        envelopes[`gust ${A} ${lab}`] = envs;
        if (lab === 'controller') rows.push({ scenario: `gust ${A} envelope`, label: `max wind for < 2 m ${lab} hold, gust ${A} m/s`, metric: 'max mean wind', unit: 'm/s', better: 'high', rule: 'envelope', values: envs, display: Object.fromEntries(ctx.designs.map((d) => [d, envs[d] == null ? `< ${g.winds[0]}` : `${envs[d]}`])), n: Object.fromEntries(ctx.designs.map((d) => [d, ra.filter((s) => s.design === d && M(ctx, s)).length])), decision: decideEnvelope(envs, g.winds, pooled) });
      }
    }
    for (const [w, A] of [[OPS_WIND, 3.5], [10, 3.5], [OPS_WIND, 6]]) {
      const rs = runs.filter((s) => s.tags.w === w && s.tags.A === A);
      if (rs.length) rows.push(contRow(ctx, `${w}+${A} hold`, `${w} m/s + ${A} m/s gust: controller hold error (crashed runs excluded — see the hold-success row)`, rs, (m) => (m.crashed ? null : m.gustCtrlMaxM), 'controller hold error (max)', 'm'));
    }
    rows.push(rateRow(ctx, 'hold all', 'hold < 2 m (controller), all conditions', runs, 'hold success rate', holdOk('gustCtrlMaxM')));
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
  method: 'transition-test at 6.5 m/s mean wind from 0° and 90° with Dryden turbulence none / light / moderate / severe (MIL-HDBK-1797 W20 = 15 / 30 / 45 kt), seeds 0/5/9; validate.js pass criteria',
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
defGroup({
  id: 'G11', title: 'Model mismatch and sensor quality', question: 'Does each design still fly when the real aircraft differs from the controller\'s model, or with worse sensors?',
  method: 'plant perturbations of validate.js\'s mismatch cases (controller keeps the nominal model; realistic sensors) and sensor profiles ideal / realistic / degraded on the nominal plant; each calm (60 s cruise, steady-flight limit-cycle checks as validate.js) and 6.5 m/s from 90° (30 s cruise); seeds 0/5/9 (ideal sensors in calm air are deterministic: one run)',
  grid(ctx) { return { plants: ctx.quick ? [G11_PLANTS[1]] : G11_PLANTS, sensors: ctx.quick ? ['degraded'] : ['ideal', 'realistic', 'degraded'], envs: ctx.quick ? ['calm'] : ['calm', 'w90'], seeds: seedsFor(ctx) }; },
  metrics: ['pass rate per perturbation / sensor profile — deciding', 'failures'],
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
    }
    return out;
  },
  aggregate(ctx) {
    const runs = this.expand(ctx), g = this.grid(ctx), rows = [], tables = [];
    for (const p of g.plants) rows.push(rateRow(ctx, p.id, `plant ${p.id} (${g.envs.join(' + ')})`, runs.filter((s) => s.tags.case === p.id)));
    if (g.plants.length > 1) rows.push(rateRow(ctx, 'all mismatch', 'all plant perturbations pooled', runs.filter((s) => s.tags.part === 'plant')));
    for (const sn of g.sensors) rows.push(rateRow(ctx, `sensors ${sn}`, `sensors ${sn} (${g.envs.join(' + ')})`, runs.filter((s) => s.tags.case === `sensors ${sn}`)));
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
  method: 'transition-test (10 s hover so the hover fault fires 5 s into it, 30 s cruise) with a plant-only fault (src/sim/faults.js) on EVERY rotor in turn (each distinct role / side / position), at hover +5 s, front transition +2 s, cruise +10 s, back transition +2 s; 50 % blade-area degradation at hover and cruise; calm and 6.5 m/s from 90°; seeds 0/5; outcome: safe landing (landed — mission end or quad-chute landing — with touchdown ≤ 1.5 m/s and upright ≤ 15°), hard landing (landed upright faster), loss of aircraft (crash, tip-over or not landed)',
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
    for (const c of g.conditions) rows.push(rateRow(ctx, c.id, `${c.id}: every rotor × ${g.envs.length} env × ${g.seeds.length} seeds`, runs.filter((s) => s.tags.cond === c.id), 'safe-landing rate', safe));
    const fails = runs.filter((s) => s.tags.cond.startsWith('fail'));
    if (g.conditions.length > 1) rows.push(rateRow(ctx, 'all motor failures', 'motor failure, all phases pooled', fails, 'safe-landing rate', safe));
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
      rows.push(energyRow(ctx, `${T} °C ${lab}`, `${T} °C, pack ${lab} (trim)`, v, 'cruise endurance', 'min', 'high'));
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

/** Campaign context: { designs, groups, seeds, quick, versionTag, results: Map(key → { metrics }), roles }. */
export function makeContext(o = {}) {
  return {
    designs: o.designs ?? [...DESIGNS], groups: o.groups ?? Object.keys(GROUPS), seeds: o.seeds ?? null, quick: !!o.quick,
    versionTag: o.versionTag ?? CAMPAIGN_VERSION, results: o.results ?? new Map(), roles: o.roles ?? null,
  };
}

const winnerText = (dec) => (dec.result === 'win' ? DESIGN_SHORT[dec.winner] || dec.winner : dec.result === 'tie' ? `tie (${dec.tie.map((d) => DESIGN_SHORT[d] || d).join(', ')})` : 'n/a');

/** Aggregate every selected group + a scoreboard of wins / ties per design. */
export function aggregateAll(ctx, extra = {}) {
  const groups = [];
  const board = {};
  for (const d of ctx.designs) board[d] = { wins: 0, ties: 0, rows: 0 };
  for (const id of ctx.groups) {
    const g = GROUPS[id];
    const specs = g.expand(ctx);
    const have = specs.filter((s) => ctx.results.has(s.key)).length;
    let agg;
    try { agg = g.aggregate(ctx); } catch (e) { agg = { rows: [], tables: [], notes: [`aggregation error: ${e && e.message}`] }; }
    const gb = {}; for (const d of ctx.designs) gb[d] = { wins: 0, ties: 0 };
    let na = 0;
    for (const r of agg.rows) {
      r.winner = winnerText(r.decision);
      if (r.decision.result === 'n/a') { na++; continue; }
      if (ctx.designs.length < 2) continue;   // a single design wins nothing
      for (const d of ctx.designs) {
        if (r.decision.winner === d) { gb[d].wins++; board[d].wins++; }
        if (r.decision.tie.includes(d)) { gb[d].ties++; board[d].ties++; }
      }
    }
    for (const d of ctx.designs) board[d].rows += ctx.designs.length < 2 ? 0 : agg.rows.length - na;
    groups.push({ id, title: g.title, question: g.question, method: g.method, metrics: g.metrics, grid: g.grid(ctx), runs: specs.length, runsDone: have, scoreboard: gb, rowsDecided: agg.rows.length - na, ...agg });
  }
  // result-status counts of the flown runs per design (validate.js evaluateRun status; missionPass = mission criteria alone)
  const resultStatus = {};
  for (const d of ctx.designs) resultStatus[d] = { flown: 0, missionPass: 0 };
  for (const id of ctx.groups) for (const sp of GROUPS[id].expand(ctx)) {
    const m = ctx.results.get(sp.key)?.metrics;
    if (sp.method !== 'flown' || !m || !resultStatus[sp.design]) continue;
    const c = resultStatus[sp.design], st = m.status ?? (m.pass === true ? 'pass' : m.pass === false ? 'mission-fail' : 'unknown');
    c.flown++; c[st] = (c[st] || 0) + 1; if (m.missionPass ?? m.pass) c.missionPass++;
  }
  return { version: ctx.versionTag, designs: ctx.designs, quick: ctx.quick, seeds: ctx.seeds, rules: RULES, scoreboard: board, resultStatus, groups, ...extra };
}

const mdCell = (x) => String(x ?? '—').replace(/\|/g, '\\|').replace(/\n/g, ' ');
function mdTable(head, rows) {
  return [`| ${head.map(mdCell).join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${head.map((_, i) => mdCell(r[i])).join(' | ')} |`)].join('\n');
}

/** Compact Markdown rendering of aggregateAll()'s summary. */
export function renderSummaryMd(sum) {
  const D = sum.designs, out = [];
  out.push('# Design-comparison campaign — summary', '');
  out.push(`Designs: ${D.map((d) => DESIGN_SHORT[d]).join(', ')} (tilt-2p2 = main). ${sum.quick ? '**QUICK run (reduced grids, 1 seed) — not the campaign result.** ' : ''}Code version tag: \`${sum.version}\`.${sum.generated ? ` Generated ${sum.generated}.` : ''}`, '');
  const pv = sum.provenance;
  if (pv) out.push(`Provenance: git ${pv.gitCommit ? pv.gitCommit.slice(0, 12) : 'unknown'}${pv.gitDirty ? ` + uncommitted changes in ${(pv.gitDirtyFiles || []).length} of its files` : ''}, code hash ${String(pv.codeHash).slice(0, 16)} (import closure of ${(pv.codeEntries || []).join(', ')}), node ${pv.node}, dt ${pv.dt} s, controller ${pv.ctrlHz} Hz, seeds ${(pv.seeds || []).join(',')}; command \`${pv.command}\`.`, '');
  if (sum.resultStatus) {
    const ST = [['pass', 'pass'], ['operational-limit-violation', 'limit'], ['mission-fail', 'fail'], ['invalid-model-domain', 'domain'], ['solver-nonconvergence', 'solver'], ['numerical-failure', 'numeric']];
    out.push('Result status of the flown runs (validate.js evaluateRun; pass = no mission, numerical, solver, rotor-model-domain or operational-limit failure — the pass rates below use it; "mission criteria" = the mission checks alone): ' +
      D.map((d) => { const c = sum.resultStatus[d] || {}; return `${DESIGN_SHORT[d]} ${ST.filter(([k]) => c[k]).map(([k, l]) => `${l} ${c[k]}`).join(', ') || '—'} of ${c.flown ?? 0} (mission criteria ${c.missionPass ?? 0})`; }).join('; ') + '.', '');
  }
  out.push('Decision rules (fixed before any result was looked at, docs/campaign/README.md): pass / success rates — a design wins only if its 95 % Wilson interval does not overlap the runner-up\'s, else tie; energy / power / endurance / range — win only if better by > 3 %, else tie; continuous robustness (hold error, altitude loss, touchdown speed) — win only if > 25 % better AND the seed spreads [min–max] do not overlap; envelopes — win if ≥ 2 grid steps higher, or 1 step with disjoint Wilson intervals at the runner-up\'s first failing point.', '');
  out.push('## Scoreboard (rows won / tied, all groups)', '');
  out.push(mdTable(['group', ...D.map((d) => DESIGN_SHORT[d]), 'decided rows', 'runs'], [
    ...sum.groups.map((g) => [`${g.id} ${g.title}`, ...D.map((d) => `${g.scoreboard[d].wins} / ${g.scoreboard[d].ties}`), g.rowsDecided, `${g.runsDone}/${g.runs}`]),
    ['**all**', ...D.map((d) => `**${sum.scoreboard[d].wins} / ${sum.scoreboard[d].ties}**`), sum.groups.reduce((a, g) => a + g.rowsDecided, 0), sum.groups.reduce((a, g) => a + g.runs, 0)],
  ]));
  out.push('', 'Wins count rows where one design is decisively better; ties count rows where the design is among the statistically tied best. Rows differ in importance — read the group tables.', '');
  for (const g of sum.groups) {
    out.push(`## ${g.id} — ${g.title}`, '', `**Question.** ${g.question}`, '', `**Method.** ${g.method}`, '');
    if (g.rows.length) {
      out.push(mdTable(['scenario', 'deciding metric', ...D.map((d) => DESIGN_SHORT[d]), 'winner', 'margin / rule', 'n runs'],
        g.rows.map((r) => [r.label, `${r.metric}${r.unit ? ` (${r.unit})` : ''}${r.better === 'high' ? ' ↑' : ' ↓'}`, ...D.map((d) => r.display[d]), r.winner, r.decision.text, D.map((d) => r.n[d] ?? 0).join('/')])));
      const nn = g.rows.filter((r) => r.notes);
      if (nn.length) out.push('', ...nn.map((r) => `- ${r.label}: ${r.notes}`));
      out.push('');
    }
    for (const t of g.tables || []) { out.push(`**${t.title}**`, '', mdTable(t.head, t.rows)); if (t.note) out.push('', t.note); out.push(''); }
    if (g.notes && g.notes.length) out.push(...g.notes.map((n) => `- ${n}`), '');
  }
  return out.join('\n');
}

/** results.jsonl line of one run. */
export function resultLine(spec, res) {
  const m = res?.metrics || null;
  return {
    group: spec.group, scenario: spec.scenario, design: spec.design, key: spec.key, method: spec.method,
    variant: spec.variant, variantLabel: variantLabel(spec.variant), env: spec.env, envLabel: spec.env ? envLabel(spec.env) : null,
    mission: spec.mission, seed: spec.seed, sensors: spec.sensors, faults: spec.faults, plant: spec.plant, trim: spec.trim, tags: spec.tags,
    outcome: m ? (spec.method === 'flown' ? m.outcome : 'trim') : res?.error ? 'error' : 'missing', pass: m ? m.pass ?? null : null,
    status: m ? m.status ?? null : res?.error ? 'error' : null, missionPass: m ? m.missionPass ?? null : null,
    metrics: m, error: res?.error ?? null, wallS: res?.wallS ?? null,
  };
}
