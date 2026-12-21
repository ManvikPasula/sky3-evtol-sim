// Configuration trade study: evaluate every preset with the same physics, missions and environment,
// then score with user-adjustable weights.
//
// EVALUATION (evaluatePreset)
//   quick  (opts.quick, or missions === false && gust === false — what the UI's "Quick study" sends):
//          trim-only metrics — power curve, stall / best-endurance speeds, power at the design cruise speed,
//          charge-based endurance at −10 / field / 40 °C, static T/W with pack sag (field, hot, cold),
//          steady 10 m/s wind hover authority, transition energy estimated from the power curve.
//          ≈ 0.5–1.5 s per preset in Node.
//   full   (default): additionally flies the transition-test mission (flown transition energy, peak power,
//          touchdown speed, load factor; the flown transition energy then replaces the estimate in the
//          endurance budget) and the hover-gust mission (gust hold). ≈ 10 s per preset.
//   Results are cached per (params, env, mode) in a small in-memory LRU (clearEvaluationCache()).
//   Everything is synchronous: in a browser run it in a module Web Worker (src/ui/analysisView.js does) or
//   use evaluateAllAsync(), which yields to the event loop between presets and can be aborted.
//
// SCORING (scoreDesigns) — per criterion c a normalised score s_c ∈ [0, 1], then
//          score = 100 · Σ_c w_c s_c / Σ_c w_c        (sum over criteria with data for at least one design)
//   Normalisation depends on whether a requirement exists (CRITERIA[c].norm):
//   'threshold'  requirement minimum T and stretch goal G (higher is better):
//                s = clamp((x − T)/(G − T), 0, 1); x < T is a HARD FAIL (endurance: T = 45 min SKY3-001,
//                G = 90 min; T/W: T = 1.8 SKY3-009, G = 2.4).
//   'tolerance'  lower is better with a tolerance L and a goal g: s = clamp((L − x)/(L − g), 0, 1); x > L is
//                a HARD FAIL (gust hold: L = 4 m, the SKY3-009b fail limit, g = 0.5 m).
//   'passfail'   s = 1 if the requirement is met, else 0 and a HARD FAIL (transport, SKY3-014).
//   'relative'   no requirement: ratio to the best design, s = x_best / x (lower is better) or x / x_best
//                (higher is better). Unlike min–max this keeps proportions: a design that needs 5 % more
//                hover power than the best scores 0.95, not 0, and adding/removing a design does not
//                rescale the others' differences into the full 0…1 range.
//   A design without a value for a criterion that others have scores 0 there (listed in `missing`);
//   criteria without data for any design are dropped from the weight sum (listed in `excluded`).
//   HARD FAILS are not folded into the score: each result carries hardFails [{ id, metric, value, limit,
//   text }] and feasible = (none). With opts.hardFailMode = 'rank' (default) feasible designs rank ahead of
//   infeasible ones (scores unchanged); 'ignore' ranks by score only. Hard-fail checks use every metric
//   present: SKY3-001 endurance, 002 transition mission, 004 load factor, 007 static margin ≤ 0 or CG outside
//   the hover thrust polygon, 009a T/W, 009b gust hold and steady 10 m/s wind authority, 012 prop clearance,
//   014 transport, 017 payload, 019 payload footprint, 020 touchdown — the same conditions requirements.js
//   grades 'fail' (temperature corners, graded 'warn' there, are not hard fails).
//   Per-criterion raw values, normalised scores and weighted contributions are returned (raw, breakdown,
//   contributions). DEFAULT_WEIGHTS (SPEC §6) is a plain object: pass any weights; extra criteria in
//   CRITERIA (thrustToWeight) are used only when given a weight.

import { G0 } from '../core/math.js';
import { buildVehicle } from '../vehicle/builder.js';
import { runMission } from '../sim/simulator.js';
import { makeTrimContext } from './trim.js';
import { powerCurve, enduranceStudy, enduranceEstimate, staticThrustToWeight, windHoverCheck, transitionEnergyEstimate } from './performance.js';

export const DEFAULT_WEIGHTS = {
  endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10,
};

export const REQ = {
  enduranceMin: 45,        // SKY3-001, min of fixed-wing cruise after VTOL segments and 20 % reserve
  tw: 1.8,                 // SKY3-009
  gustHoldFailM: 4,        // SKY3-009b: hover hold error that counts as a failure (2 m = pass target)
  gustHoldTargetM: 2,
  touchdownVz: 1.5,        // SKY3-020
  loadFactor: 2.5,         // SKY3-004 limit load (×1.5 → 3.75 ultimate)
  payloadKg: 1.5,          // SKY3-017
  windHoverMs: 10,         // SKY3-008/009 gusts to 10 m/s
};

export const CRITERIA = {
  endurance: { label: 'Cruise endurance', key: 'enduranceMin', better: 'high', unit: 'min', norm: 'threshold', threshold: REQ.enduranceMin, goal: 90, req: 'SKY3-001' },
  hoverPower: { label: 'Hover power', key: 'hoverPowerW', better: 'low', unit: 'W', norm: 'relative' },
  transitionEnergy: { label: 'Transition energy (both ways)', key: 'transitionEnergyWh', better: 'low', unit: 'Wh', norm: 'relative' },
  gustHold: { label: 'Hover gust hold (max error)', key: 'gustHoldErrM', better: 'low', unit: 'm', norm: 'tolerance', limit: REQ.gustHoldFailM, goal: 0.5, req: 'SKY3-009' },
  complexity: { label: 'Mechanical complexity', key: 'complexityIndex', better: 'low', unit: '', norm: 'relative' },
  mass: { label: 'Takeoff mass', key: 'mtow', better: 'low', unit: 'kg', norm: 'relative' },
  transport: { label: 'Sedan-trunk transport', key: 'transportScore', better: 'high', unit: '', norm: 'passfail', req: 'SKY3-014' },
  thrustToWeight: { label: 'Static thrust-to-weight', key: 'tw', better: 'high', unit: '', norm: 'threshold', threshold: REQ.tw, goal: 2.4, req: 'SKY3-009' },
};

/** Complexity index: motors + 1.5 per tilt mechanism (+0.5 per heavy wing pivot) + 0.25 per surface servo. */
export function complexityIndex(model) {
  const tilts = model.servos.filter((s) => s.kind === 'tilt');
  const wingPivots = model.surfaces.filter((s) => s.tiltServo >= 0).map((s) => s.tiltServo);
  const heavy = new Set(wingPivots).size;
  const surf = model.servos.filter((s) => s.kind === 'surface').length;
  return model.rotors.length + 1.5 * tilts.length + 0.5 * heavy + 0.25 * surf;
}

// ------------------------------------------------------------------------------------------ cache
const CACHE_MAX = 32;
const cache = new Map();
export function clearEvaluationCache() { cache.clear(); }
function cacheGet(k) { if (!cache.has(k)) return null; const v = cache.get(k); cache.delete(k); cache.set(k, v); return v; }
function cachePut(k, v) { cache.set(k, v); while (cache.size > CACHE_MAX) cache.delete(cache.keys().next().value); }

const fin = (x) => (Number.isFinite(x) ? x : null);

/**
 * Evaluate one preset.
 * opts: { quick, missions = true, gust = true, vMax = 26, step = 1, cruiseV (default control.cruiseSpeed),
 *         cruiseTime = 30 (s, transition-test), gustWind = 6.5, gustAmp = 3.5, temps = [−10, 40], cache = true }
 * Returns { id, name, config, recommended, quick, metrics, powerCurve, endurance, enduranceStudy, tw,
 *           windHover, transitionEstimate, mission, gust, ms }. Metrics keys follow SPEC §6 plus extras.
 */
export function evaluatePreset(params, env = {}, opts = {}) {
  const quick = opts.quick ?? (opts.missions === false && opts.gust === false);
  const doMission = !quick && opts.missions !== false;
  const doGust = !quick && opts.gust !== false;
  const key = JSON.stringify([params, env, quick, doMission, doGust, opts.vMax, opts.step, opts.cruiseV, opts.cruiseTime, opts.gustWind, opts.gustAmp, opts.temps]);
  if (opts.cache !== false) { const c = cacheGet(key); if (c) return c; }
  const t0 = Date.now();
  const model = buildVehicle(params);
  const ctx = makeTrimContext(model, env);
  const pc = powerCurve(model, env, { vMax: opts.vMax ?? 26, step: opts.step ?? 1, ctx });
  const tField = env.tempC ?? 15;
  const temps = opts.temps || [-10, 40];
  const tw = staticThrustToWeight(model, env, { ctx });
  const twT = temps.map((t) => staticThrustToWeight(model, { ...env, tempC: t }));
  const wind = windHoverCheck(model, env, { ctx, V: REQ.windHoverMs });
  const trEst = transitionEnergyEstimate(model, pc);
  const cruiseV = opts.cruiseV ?? model.control?.cruiseSpeed ?? 17;
  const d = model.derived || {};
  const payload = params.mass?.payload ?? model.params?.mass?.payload ?? null;
  const metrics = {
    mtow: model.mass,
    emptyMass: model.mass - (payload ?? 0),
    payloadKg: payload,
    hoverPowerW: fin(pc.pHover),
    cruiseV, cruisePowerW: fin(pc.pCruise),
    vStall: fin(pc.vStall), vStallAero: fin(pc.vStallAero), fwLimit: pc.fwLimit,
    vMinPower: fin(pc.vMinPower), pMinPowerW: fin(pc.pMinPower),
    vBestEndurance: fin(pc.vBestEndurance), pAtVbeW: fin(pc.pAtVbe), vBestRange: fin(pc.vBestRange), vMaxFw: fin(pc.vMaxFw),
    vBestEnduranceConstrained: fin(pc.vBestEnduranceConstrained), pAtVbeConstrainedW: fin(pc.pAtVbeConstrained), vBestRangeConstrained: fin(pc.vBestRangeConstrained),
    LDmax: pc.polar ? pc.polar.LDmax : null, CD0: pc.polar ? pc.polar.CD0 : null, oswald: pc.polar ? pc.polar.e : null,
    tw: fin(tw.tw), twNoSag: fin(tw.twNoSag), twBalanced: fin(tw.twBalanced),
    fullThrottleCurrentA: fin(tw.Ibus), fullThrottleCellA: fin(tw.cellCurrentA), maxCellA: fin(tw.maxCellA), currentLimitOk: tw.currentLimitOk,
    windOk: wind.ok, windAllDirOk: wind.allDirOk, windHeadOk: !!wind.head?.feasible, windSideOk: !!wind.side?.feasible,
    windHeadMargin: wind.head?.feasible ? wind.head.thrustMargin : null, windSideMargin: wind.side?.feasible ? wind.side.thrustMargin : null,
    motorCount: model.rotors.length,
    servoCount: model.servos.length,
    tiltCount: model.servos.filter((s) => s.kind === 'tilt').length,
    actuatorCount: model.rotors.length + model.servos.length,
    complexityIndex: complexityIndex(model),
    transportOk: d.transport?.ok ?? null,
    transportScore: d.transport ? (d.transport.ok ? 1 : 0) : null,
    payloadBayOk: d.payloadBay ? d.payloadBay.length >= 0.3 && d.payloadBay.width >= 0.2 : null,
    propClearanceOk: d.propClearance ? !!d.propClearance.ok : null,
    staticMargin: d.staticMargin ?? d.staticMarginEst ?? null,
    hoverBalanceOk: Array.isArray(d.hoverShares) ? d.hoverShares.every((s) => s >= -1e-6) : null,
    usableWh: ctx.battery?.usableWh ?? null,
    transitionEnergyEstWh: fin(trEst.totalWh),
  };
  temps.forEach((t, i) => {
    if (t === -10) metrics.twCold = fin(twT[i].tw);
    else if (t === 40) metrics.twHot = fin(twT[i].tw);
    metrics[`tw_${t}C`] = fin(twT[i].tw);
  });
  let mission = null, gust = null;
  if (doMission) {
    const r = runMission(model, { env, missionType: 'transition-test', missionOpts: { cruiseSpeed: cruiseV, cruiseTime: opts.cruiseTime ?? 30 }, maxTime: 300 });
    const s = r.summary;
    mission = s;
    metrics.missionOk = !s.crashed && s.finished && !!s.front && !!s.back;
    const fe = s.front?.energyWh, be = s.back?.energyWh;
    metrics.frontEnergyWh = fin(fe);
    metrics.backEnergyWh = fin(be);
    metrics.transitionEnergyFlownWh = Number.isFinite(fe) && Number.isFinite(be) ? fe + be : null;
    metrics.frontDuration = s.front?.duration ?? null;
    metrics.frontAltLoss = s.front?.altLoss ?? null;
    metrics.peakPowerW = s.phases.length ? Math.max(...s.phases.map((p) => p.peakPowerW)) : null;
    metrics.touchdownVz = s.touchdownVz;
    // flight loads exclude gear contact (SKY3-004 is a flight-load limit; the landing impulse is a gear load)
    metrics.maxNz = s.maxNzAir ?? s.maxNz;
    metrics.minNz = s.minNzAir ?? s.minNz;
    metrics.maxLoadG = s.maxLoadG ?? null;
    metrics.maxNzWithGround = s.maxNz;
    metrics.missionHoverPowerW = s.hoverSteadyPowerW ?? null;
    metrics.missionCruisePowerW = s.cruiseSteadyPowerW ?? null;
  }
  if (doGust) {
    const genv = { ...env, wind: { meanSpeed: opts.gustWind ?? 6.5, meanDirDeg: 90, turbulence: 'auto', gusts: [{ tStart: 25, duration: 3, amplitude: opts.gustAmp ?? 3.5, dirDeg: 90 }], seed: 3 } };
    const r = runMission(model, { env: genv, missionType: 'hover-gust', missionOpts: { hoverTime: 40 }, maxTime: 120 });
    gust = r.summary;
    metrics.gustHoldErrM = r.summary.gustHold ? r.summary.gustHold.maxM : null;
    metrics.gustHoldRmsM = r.summary.gustHold ? r.summary.gustHold.rmsM : null;
    metrics.gustOk = !r.summary.crashed;
  }
  // transition energy for the budget and the criterion: flown when available, else the curve estimate
  const flown = metrics.transitionEnergyFlownWh;
  metrics.transitionEnergyWh = Number.isFinite(flown) ? flown : metrics.transitionEnergyEstWh;
  metrics.transitionEnergySource = Number.isFinite(flown) ? 'flown' : Number.isFinite(metrics.transitionEnergyEstWh) ? 'estimate' : null;
  const eTr = Number.isFinite(metrics.transitionEnergyWh) ? metrics.transitionEnergyWh : 0;
  const es = enduranceStudy(model, env, { temps: [tField, ...temps], cruiseV, ctx, pHover: pc.pHover ?? undefined, pCruise: pc.pCruise ?? undefined, transitionEnergyWh: eTr });
  const nom = es.nominal;
  metrics.enduranceMin = nom.feasible ? nom.cruiseMinutes : 0;
  metrics.enduranceTotalMin = nom.totalMinutes;
  metrics.rangeKm = nom.rangeKm;
  metrics.usableProfileWh = nom.usableWh;
  es.cases.slice(1).forEach((c) => {
    const v = c.feasible ? c.cruiseMinutes : 0;
    if (c.tempC === -10) metrics.enduranceColdMin = v;
    else if (c.tempC === 40) metrics.enduranceHotMin = v;
    metrics[`endurance_${c.tempC}C_Min`] = v;
  });
  metrics.enduranceWorstMin = Math.min(...es.cases.map((c) => (c.feasible ? c.cruiseMinutes : 0)));
  // maximum endurance at the best-endurance speed constrained to ≥ 1.25·Vs
  const ebe = Number.isFinite(pc.vBestEnduranceConstrained)
    ? enduranceEstimate(model, env, { cruiseV: pc.vBestEnduranceConstrained, ctx, pHover: pc.pHover ?? undefined, pCruise: pc.pAtVbeConstrained ?? undefined, transitionEnergyWh: eTr })
    : null;
  metrics.enduranceAtVbeMin = ebe && ebe.feasible ? ebe.cruiseMinutes : null;
  const result = {
    id: params.id, name: params.name, config: params.config, recommended: !!params.recommended, quick,
    metrics, powerCurve: pc, endurance: nom, enduranceStudy: es, enduranceAtVbe: ebe, tw: { field: tw, temps: twT.map((x, i) => ({ tempC: temps[i], ...x })) },
    windHover: wind, transitionEstimate: trEst, mission, gust, ms: Date.now() - t0,
  };
  if (opts.cache !== false) cachePut(key, result);
  return result;
}

function safeEvaluate(p, env, opts) {
  try {
    return evaluatePreset(p, env, opts);
  } catch (e) {
    return { id: p.id, name: p.name, error: String((e && e.stack) || e), metrics: {} };
  }
}

/** Evaluate a list of presets (synchronous). opts as evaluatePreset plus onProgress(i, n, id). */
export function evaluateAll(presetParamsList, env = {}, opts = {}) {
  return presetParamsList.map((p, i) => {
    if (opts.onProgress) opts.onProgress(i, presetParamsList.length, p.id);
    return safeEvaluate(p, env, opts);
  });
}

/**
 * Async variant for UI threads: yields to the event loop before each preset (so progress can render and a
 * cancel click can land) and stops early when opts.signal (AbortSignal) is aborted. Each preset is still one
 * synchronous block of ≈ 0.5–1.5 s (quick) / ≈ 10 s (full); for a responsive page use a Web Worker.
 */
export async function evaluateAllAsync(presetParamsList, env = {}, opts = {}) {
  const out = [];
  for (let i = 0; i < presetParamsList.length; i++) {
    if (opts.signal?.aborted) break;
    if (opts.onProgress) opts.onProgress(i, presetParamsList.length, presetParamsList[i].id);
    await new Promise((r) => setTimeout(r, 0));
    const r = safeEvaluate(presetParamsList[i], env, opts);
    out.push(r);
    if (opts.onResult) opts.onResult(r, i);
  }
  return out;
}

/** Hard-requirement failures visible in a metrics object (only metrics that were evaluated count). */
export function hardFailures(m = {}) {
  const f = [];
  const add = (id, metric, value, limit, text) => f.push({ id, metric, value, limit, text });
  if (Number.isFinite(m.enduranceMin) && m.enduranceMin < REQ.enduranceMin) add('SKY3-001', 'enduranceMin', m.enduranceMin, REQ.enduranceMin, `endurance ${m.enduranceMin.toFixed(1)} min < ${REQ.enduranceMin} min`);
  if (m.missionOk === false) add('SKY3-002', 'missionOk', false, true, 'transition mission failed or crashed');
  const nFlight = Math.max(m.maxNz ?? -Infinity, m.maxLoadG ?? -Infinity, Number.isFinite(m.minNz) ? -m.minNz : -Infinity);
  if (Number.isFinite(nFlight) && nFlight > REQ.loadFactor) add('SKY3-004', 'maxNz', nFlight, REQ.loadFactor, `flight load ${nFlight.toFixed(2)} g > ${REQ.loadFactor} g`);
  if (Number.isFinite(m.staticMargin) && m.staticMargin <= 0) add('SKY3-007', 'staticMargin', m.staticMargin, 0, `static margin ${(m.staticMargin * 100).toFixed(0)} % MAC ≤ 0 (unstable in fixed-wing flight)`);
  if (m.hoverBalanceOk === false) add('SKY3-007', 'hoverBalanceOk', false, true, 'CG outside the hover thrust polygon (a rotor would need negative thrust)');
  if (Number.isFinite(m.tw) && m.tw < REQ.tw) add('SKY3-009', 'tw', m.tw, REQ.tw, `T/W ${m.tw.toFixed(2)} < ${REQ.tw}`);
  if (m.gustOk === false) add('SKY3-009', 'gustOk', false, true, 'crashed in the hover-gust test');
  else if (Number.isFinite(m.gustHoldErrM) && m.gustHoldErrM > REQ.gustHoldFailM) add('SKY3-009', 'gustHoldErrM', m.gustHoldErrM, REQ.gustHoldFailM, `gust hold ${m.gustHoldErrM.toFixed(1)} m > ${REQ.gustHoldFailM} m`);
  if (m.windOk === false) add('SKY3-009', 'windOk', false, true, `no steady hover trim in ${REQ.windHoverMs} m/s wind in any orientation`);
  if (m.propClearanceOk === false) add('SKY3-012', 'propClearanceOk', false, true, 'propeller clearance to structure or ground ≤ 0');
  if (m.transportOk === false) add('SKY3-014', 'transportOk', false, true, 'does not fit the sedan trunk');
  if (Number.isFinite(m.payloadKg) && m.payloadKg < REQ.payloadKg) add('SKY3-017', 'payloadKg', m.payloadKg, REQ.payloadKg, `payload ${m.payloadKg} kg < ${REQ.payloadKg} kg`);
  if (m.payloadBayOk === false) add('SKY3-019', 'payloadBayOk', false, true, 'payload bay smaller than 300 × 200 mm');
  if (Number.isFinite(m.touchdownVz) && Math.abs(m.touchdownVz) > REQ.touchdownVz) add('SKY3-020', 'touchdownVz', Math.abs(m.touchdownVz), REQ.touchdownVz, `touchdown ${Math.abs(m.touchdownVz).toFixed(2)} m/s > ${REQ.touchdownVz} m/s`);
  return f;
}

/** Normalised score of one raw value for criterion def given the best value in the set (see header). */
export function normaliseCriterion(def, x, best, extra = {}) {
  if (!Number.isFinite(x)) return 0;
  switch (def.norm) {
    case 'threshold': return Math.max(0, Math.min(1, (x - def.threshold) / (def.goal - def.threshold)));
    case 'tolerance': return extra.failed ? 0 : Math.max(0, Math.min(1, (def.limit - x) / (def.limit - def.goal)));
    case 'passfail': return x >= 0.5 ? 1 : 0;
    default:
      if (!Number.isFinite(best) || best <= 0 || x <= 0) return 0;
      return def.better === 'high' ? Math.min(1, x / best) : Math.min(1, best / x);
  }
}

/**
 * Score designs (see the header for the method).
 * results: [{ id, name, metrics }]; weights: { criterion: w ≥ 0 }; opts: { hardFailMode: 'rank'|'ignore', criteria }
 * Returns [{ id, name, score 0..100, rank, breakdown {c: 0..1}, raw {c: x}, contributions {c: points},
 *            hardFails [], feasible, missing [], excluded [] }] sorted by rank.
 */
export function scoreDesigns(results, weights = DEFAULT_WEIGHTS, opts = {}) {
  const criteria = opts.criteria || CRITERIA;
  const valid = (results || []).filter((r) => r && r.metrics && !r.error);
  const active = Object.keys(criteria).filter((c) => (weights?.[c] ?? 0) > 0);
  const excluded = [], used = [];
  const best = {};
  for (const c of active) {
    const def = criteria[c];
    const vals = valid.map((r) => r.metrics[def.key]).filter((x) => Number.isFinite(x));
    if (!vals.length) { excluded.push(c); continue; }
    used.push(c);
    best[c] = def.better === 'high' ? Math.max(...vals) : Math.min(...vals);
  }
  const wsum = used.reduce((a, c) => a + weights[c], 0) || 1;
  const scored = valid.map((r) => {
    const m = r.metrics;
    const breakdown = {}, raw = {}, contributions = {}, missing = [];
    let s = 0;
    for (const c of used) {
      const def = criteria[c];
      const x = m[def.key];
      raw[c] = Number.isFinite(x) ? x : null;
      if (!Number.isFinite(x)) missing.push(c);
      const n = normaliseCriterion(def, x, best[c], { failed: c === 'gustHold' && m.gustOk === false });
      breakdown[c] = n;
      contributions[c] = (100 * weights[c] * n) / wsum;
      s += weights[c] * n;
    }
    for (const c of excluded) { breakdown[c] = 0; raw[c] = null; contributions[c] = 0; }
    const hardFails = hardFailures(m);
    return { id: r.id, name: r.name, score: (100 * s) / wsum, breakdown, raw, contributions, hardFails, feasible: hardFails.length === 0, missing, excluded: excluded.slice() };
  });
  const byRank = opts.hardFailMode === 'ignore' ? (a, b) => b.score - a.score : (a, b) => (b.feasible - a.feasible) || (b.score - a.score);
  scored.sort(byRank);
  scored.forEach((x, i) => (x.rank = i + 1));
  return scored;
}

export { G0 };
