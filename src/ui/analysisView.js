// "Analysis & Trade Study" view of the Sky 3-1 simulator UI.
//
// Panels
//  (a) Power required P_bus(V) from hover through transition to wing-borne cruise for the CURRENT
//      design (performance.powerCurve, SPEC §6): minimum-power feasible trim at each airspeed.
//      Markers: V_stall (lowest feasible FW trim), V_be = argmin P (best endurance, max flight time
//      per Wh) and V_br = argmin P/V (best range, tangent from the origin: d(P/V)/dV = 0 ⇔
//      dP/dV = P/V). Hover power is drawn as a reference line, and when a mission of the same design
//      has been flown the measured (V, P_bus) samples are overlaid for validation of trim vs dynamics.
//      Energy budget (performance.enduranceEstimate): usable Wh = hover + transitions + cruise +
//      reserve (20 %); endurance = cruise Wh / P(V_be).
//  (b) Transition corridor (performance.transitionCorridor): feasibility of steady level trim over
//      (V, tilt) with the cell colour = electrical power; the scheduled tilt-vs-airspeed path and the
//      flown front/back transition trajectories are overlaid. Only meaningful for tilt-rotor /
//      tilt-wing designs (a quadplane transitions with its pusher, a tailsitter by body pitch).
//  (c) Trade study over all presets (tradestudy.evaluateAll + scoreDesigns): min–max normalised
//      criteria (best = 1, worst = 0) weighted by user sliders, re-ranked live. "Quick" mode skips the
//      flown missions; criteria without data for any design are then excluded from the weighting
//      (effectiveWeights) instead of silently scoring 0.
//  (d) SKY3 requirement compliance (requirements.checkRequirements) from the design analysis, the
//      latest trade-study metrics of this design and the latest completed mission in the simulator.
//
// Heavy work (trim sweeps take ~10³–10⁴ full-plant evaluations; the trade study flies two missions
// per preset at 500 Hz) runs in a module Web Worker. To stay within this module's file ownership the
// same file is the worker entry: when loaded inside a DedicatedWorkerGlobalScope it installs a message
// handler and never touches the DOM. If module workers are unavailable the identical handler runs on
// the main thread with cooperative yields. The real analysis modules (src/analysis/*.js,
// src/vehicle/builder.js) are imported dynamically; if they are missing or throw, mock.js supplies
// first-order estimates and the UI labels the results as MOCK.

import { createXYChart, PHASE_COLORS, phaseColor } from './plots.js';
import { atmosphereFromSurfaceTemp } from '../core/atmosphere.js';
import {
  fmt, fmtMass, DASH, escapeHtml, hashString, normalizeWeights, humanizeKey,
} from './format.js';

// ------------------------------------------------------------------------------------------
// Pure helpers (exported for tests)

/** Corridor cell accessor that accepts both orientations (real module: [iTilt][iV]). */
export function corridorAt(c, iV, iT) {
  const nV = c.v.length, nT = c.tiltDeg.length;
  const rowsAreTilt = c.feasible.length === nT && (c.feasible[0]?.length ?? 0) === nV;
  const f = rowsAreTilt ? c.feasible[iT]?.[iV] : c.feasible[iV]?.[iT];
  const p = c.power ? (rowsAreTilt ? c.power[iT]?.[iV] : c.power[iV]?.[iT]) : null;
  return { feasible: !!f, power: Number.isFinite(p) ? p : null };
}

/**
 * Legend placement for the corridor heat map: the plot corner ('tl' | 'tr' | 'bl' | 'br') whose quadrant
 * holds the fewest feasible cells, so the legend covers the least information (top = high tilt).
 */
export function emptiestCorner(c) {
  const nV = c.v.length, nT = c.tiltDeg.length;
  const up = c.tiltDeg[nT - 1] >= c.tiltDeg[0];
  const count = { tl: 0, tr: 0, bl: 0, br: 0 };
  for (let i = 0; i < nV; i++) {
    for (let j = 0; j < nT; j++) {
      if (!corridorAt(c, i, j).feasible) continue;
      const top = up ? j >= nT / 2 : j < nT / 2;
      count[(top ? 't' : 'b') + (i < nV / 2 ? 'l' : 'r')]++;
    }
  }
  return ['tl', 'tr', 'bl', 'br'].reduce((a, k) => (count[k] < count[a] ? k : a), 'tl');
}

/** Split power-curve points into contiguous same-mode runs (boundary point shared, gaps at infeasible). */
export function splitByMode(points) {
  const runs = [];
  let cur = null, prev = null;
  for (const p of points) {
    if (!p.feasible || !Number.isFinite(p.Pbus)) { cur = null; prev = null; continue; }
    if (!cur || cur.mode !== p.mode) {
      cur = { mode: p.mode, points: prev ? [[prev.V, prev.Pbus]] : [] , src: prev ? [prev] : [] };
      runs.push(cur);
    }
    cur.points.push([p.V, p.Pbus]);
    cur.src.push(p);
    prev = p;
  }
  return runs;
}

/**
 * Weights actually used for scoring: criteria whose metric is not finite for ANY design get weight 0
 * (and are reported in `missing`), the rest are renormalised to sum 1.
 */
export function effectiveWeights(weights, results, criteria) {
  const out = {};
  const missing = [];
  for (const k of Object.keys(weights)) {
    const key = criteria[k]?.key;
    const has = key ? results.some((r) => r && r.metrics && Number.isFinite(r.metrics[key])) : true;
    out[k] = has ? Math.max(0, Number(weights[k]) || 0) : 0;
    if (!has) missing.push(k);
  }
  return { weights: normalizeWeights(out), missing };
}

/**
 * Effective weights for display and scoring. With the real tradestudy module this mirrors scoreDesigns exactly
 * (criteria without data are dropped, a criterion's `proxy` receives its weight when the criterion itself has no
 * data); otherwise the generic metric-presence rule of effectiveWeights(). Criteria absent from the results, or
 * absent from the module's CRITERIA, can never break the scores: they are reported in `missing`.
 * Returns { weights (normalised, 0 for missing), missing: [criterion], substituted: [{ from, to }] }.
 */
export function effectiveWeightsFor(trade, weights, results, criteria) {
  if (trade && typeof trade.criterionScores === 'function' && typeof trade.effectiveWeights === 'function') {
    try {
      const valid = (results || []).filter((r) => r && r.metrics && !r.error);
      const info = trade.criterionScores(valid, criteria).info;
      const e = trade.effectiveWeights(weights, info, criteria);
      const raw = {};
      for (const k of Object.keys(criteria)) raw[k] = e.w[k] || 0;
      const any = Object.values(raw).some((x) => x > 0);
      if (any) return { weights: normalizeWeights(raw), missing: e.excluded.slice(), substituted: e.substituted.map((x) => ({ from: x.from, to: x.to })) };
    } catch { /* fall through to the generic rule */ }
  }
  const g = effectiveWeights(weights, results, criteria);
  return { ...g, substituted: [] };
}

/** Tilt schedule (fractions of hover→cruise vs V) → [[V, tiltDeg]] for the first transition tilt servo. */
export function scheduleToTiltDeg(model, schedule) {
  if (!schedule || !schedule.length) return [];
  const ts = (model.servos || []).find((s) => s.kind === 'tilt' && (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? s.hoverAngle ?? 0));
  const h0 = ts ? ts.hoverAngle ?? 0 : 0, c0 = ts ? ts.cruiseAngle ?? Math.PI / 2 : Math.PI / 2;
  return schedule.map(([V, frac]) => [V, ((h0 + frac * (c0 - h0)) * 180) / Math.PI]);
}

/** Viridis-like sequential ramp (perceptually ordered, readable on a dark background). t ∈ [0,1]. */
const RAMP = [[59, 82, 139], [33, 145, 140], [94, 201, 98], [253, 231, 37]];
export function rampColor(t, alpha = 0.85) {
  const x = Math.max(0, Math.min(1, Number.isFinite(t) ? t : 0)) * (RAMP.length - 1);
  const i = Math.min(RAMP.length - 2, Math.floor(x));
  const f = x - i;
  const c = RAMP[i].map((v, k) => Math.round(v + (RAMP[i + 1][k] - v) * f));
  return `rgba(${c[0]},${c[1]},${c[2]},${alpha})`;
}

// Fallback criteria definition (mirrors src/analysis/tradestudy.js CRITERIA)
export const FALLBACK_CRITERIA = {
  endurance: { label: 'Cruise endurance', key: 'enduranceMin', better: 'high', unit: 'min' },
  hoverPower: { label: 'Hover power', key: 'hoverPowerW', better: 'low', unit: 'W' },
  transitionEnergy: { label: 'Transition energy (both ways)', key: 'transitionEnergyWh', better: 'low', unit: 'Wh' },
  gustHold: { label: 'Hover gust hold (controller error)', key: 'gustHoldErrM', better: 'low', unit: 'm' },
  complexity: { label: 'Mechanical complexity', key: 'complexityIndex', better: 'low', unit: '' },
  mass: { label: 'Takeoff mass', key: 'mtow', better: 'low', unit: 'kg' },
  transport: { label: 'Sedan-trunk transport', key: 'transportScore', better: 'high', unit: '' },
};
export const FALLBACK_WEIGHTS = { endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10 };

// ------------------------------------------------------------------------------------------
// Back-end (shared by worker and main thread)

let backendPromise = null;
export function loadBackend() {
  if (!backendPromise) {
    backendPromise = (async () => {
      const mock = await import('./mock.js');
      try {
        const [perf, trim, trade, req, builder] = await Promise.all([
          import('../analysis/performance.js'), import('../analysis/trim.js'), import('../analysis/tradestudy.js'),
          import('../analysis/requirements.js'), import('../vehicle/builder.js'),
        ]);
        return { real: true, perf, trim, trade, req, buildVehicle: builder.buildVehicle, mock };
      } catch (e) {
        let req = null;
        try { req = await import('../analysis/requirements.js'); } catch { /* optional */ }
        return { real: false, reason: String((e && e.message) || e), mock, req };
      }
    })();
  }
  return backendPromise;
}

const yieldNow = () => new Promise((r) => setTimeout(r, 0));

function stripResult(r) {
  if (!r) return r;
  const out = { id: r.id, name: r.name, config: r.config, recommended: r.recommended, metrics: r.metrics, error: r.error, mock: r.mock };
  if (r.mission) out.mission = { finished: r.mission.finished, crashed: r.mission.crashed, crashReason: r.mission.crashReason, touchdownVz: r.mission.touchdownVz, maxNz: r.mission.maxNz };
  if (r.gust) out.gust = { crashed: r.gust.crashed, gustHold: r.gust.gustHold };
  return out;
}

/**
 * First-order transition energy for the endurance budget (both directions), used when no flown mission
 * is available: during a transition the rotors carry a share of the weight that falls roughly linearly
 * from 1 to 0, so E ≈ ½ P_hover (t_front + t_back) with t_front = V_trans / a_front + p2Dur and
 * t_back = V_trans / a_back + btTiltDur (constant-acceleration ramps). Check against flown missions:
 * MAIN preset (1107 W hover) → 2.7 Wh estimated vs 3.3 Wh flown in the mock.
 */
export function estimateTransitionWh(model, pHover) {
  const tr = (model && model.transition) || {};
  if (!Number.isFinite(pHover) || model?.vtolType === 'tailsitter') {
    // tailsitter pitch-over: ≈ 4 s each way at hover power
    return Number.isFinite(pHover) ? (pHover * 8) / 3600 : 0;
  }
  const vT = tr.vTrans ?? 15, aF = tr.accelFront ?? 2, aB = tr.decelBack ?? 2;
  const tF = vT / aF + (tr.p2Dur ?? 1), tB = vT / aB + (tr.btTiltDur ?? 1.5);
  return (0.5 * pHover * (tF + tB)) / 3600;
}

/** Finite number or null (metrics must survive structured cloning to the main thread). */
const fin = (x) => (Number.isFinite(x) ? x : null);

/** Design analysis of one parameter set. post(kind, data) receives partial results. */
async function computeDesign({ params, env }, post) {
  const be = await loadBackend();
  const t0 = Date.now();
  if (be.real) {
    try {
      // each stage yields to the event loop (and reports progress): on the main-thread fallback (no Worker, e.g.
      // blocked by a CSP) the page stays responsive between stages; in a worker the yields cost nothing
      post('status', { text: 'Building vehicle model…' });
      await yieldNow();
      const model = be.buildVehicle(params);
      const ctx = be.trim.makeTrimContext(model, env);
      post('status', { text: 'Computing trim sweep (power curve)…' });
      await yieldNow();
      const pc = be.perf.powerCurve(model, env, { vMax: 28, step: 1, ctx });
      // SKY3-001 is defined at the DESIGN cruise speed (control.cruiseSpeed), not at V_be (which sits a few
      // percent above the stall speed for these wing loadings): endurance, cruise power and requirements use it
      const cruiseV = Number.isFinite(pc.cruiseV) ? pc.cruiseV : model.control?.cruiseSpeed ?? 17;
      const pCruise = Number.isFinite(pc.pCruise) ? pc.pCruise : undefined;
      const trEst = be.perf.transitionEnergyEstimate ? be.perf.transitionEnergyEstimate(model, pc) : null;
      const trWh = Number.isFinite(trEst?.totalWh) ? trEst.totalWh : estimateTransitionWh(model, pc.pHover);
      const base = { cruiseV, ctx, pHover: pc.pHover ?? undefined, transitionEnergyWh: trWh };
      const tField = env.tempC ?? 15;
      let study = null, endurance;
      try {
        study = be.perf.enduranceStudy(model, env, { ...base, temps: [tField, -10, 40], pCruise });
        endurance = study.nominal;
      } catch { endurance = be.perf.enduranceEstimate(model, env, { ...base, pCruise }); }
      // maximum endurance: best-endurance speed constrained to >= 1.25 Vs (usable operating point)
      let enduranceVbe = null;
      if (Number.isFinite(pc.vBestEnduranceConstrained)) {
        try { enduranceVbe = be.perf.enduranceEstimate(model, env, { ...base, cruiseV: pc.vBestEnduranceConstrained, pCruise: pc.pAtVbeConstrained ?? undefined }); } catch { /* optional */ }
      }
      post('status', { text: 'Static thrust-to-weight and wind checks…' });
      await yieldNow();
      const twF = be.perf.staticThrustToWeight(model, env, { ctx });
      let twHot = null, twCold = null;
      try {
        twHot = be.perf.staticThrustToWeight(model, { ...env, tempC: 40 }, {}).tw;
        twCold = be.perf.staticThrustToWeight(model, { ...env, tempC: -10 }, {}).tw;
      } catch { /* optional */ }
      let wind = null;
      try { wind = be.perf.windHoverCheck(model, env, { ctx, V: 10 }); } catch { /* optional */ }
      const cs = study ? study.cases.slice(1) : [];
      const caseMin = (t) => { const c = cs.find((x) => x.tempC === t); return c ? (c.feasible ? c.cruiseMinutes : 0) : null; };
      // cold corner exactly as tradestudy.evaluatePreset grades it: cold-soaked pack (starts at -10 C, self-heats) and
      // pre-warmed pack (starts at +20 C), with the powers of the study's cold case; the isothermal -10 C figure is only a bound
      let coldStudy = null;
      if (study && model.battery && be.perf.coldEnduranceStudy) {
        try {
          const cc = cs.find((x) => x.tempC === -10);
          const eTr = Number.isFinite(trWh) ? trWh : 0;
          const trCold = cc && Number.isFinite(cc.hoverPowerW) && pc.pHover > 0 ? (eTr * cc.hoverPowerW) / pc.pHover : eTr;
          coldStudy = be.perf.coldEnduranceStudy(model, env, { tempC: -10, prewarmC: be.trade.REQ?.prewarmC ?? 20, cruiseV, pHover: cc?.hoverPowerW, pCruise: cc?.cruisePowerW, transitionEnergyWh: trCold });
        } catch { coldStudy = null; }
      }
      const emin = (e) => (e ? (e.feasible ? e.cruiseMinutes : 0) : null);
      // reference-mission energy and battery margin (estimate from the power curve; the full trade study / a flown mission refines it)
      let mEnergy = null;
      try {
        const he = pc.points?.[0]?.feasible && be.perf.hoverEfficiency ? be.perf.hoverEfficiency(model, ctx, pc.points[0]) : null;
        mEnergy = be.perf.missionEnergy(model, { pHover: pc.pHover, pCruise: pc.pCruise, cruiseV, hoverEff: he, transition: trEst, availableWh: endurance.availableWh });
      } catch { /* optional */ }
      // the same metric names as tradestudy.evaluatePreset, so that requirements.checkRequirements grades
      // every check it can (SKY3-001 corners, SKY3-008 balanced T/W, wind hover, cell current …)
      const metrics = {
        enduranceMin: endurance.feasible ? endurance.cruiseMinutes : 0,
        enduranceColdMin: coldStudy ? emin(coldStudy.soaked) : caseMin(-10), enduranceHotMin: caseMin(40),
        enduranceColdWarmMin: coldStudy ? emin(coldStudy.prewarmed) : null,
        enduranceColdIsoMin: coldStudy ? emin(coldStudy.isothermal) : caseMin(-10),
        packTempColdLandC: coldStudy ? fin(coldStudy.soaked.packTempLandC) : null,
        missionEnergyWh: fin(mEnergy?.totalWh), missionVtolWh: fin(mEnergy?.vtolWh), missionCruiseWh: fin(mEnergy?.cruiseWh),
        batteryMarginPct: fin(mEnergy?.batteryMarginPct),
        enduranceAtVbeMin: enduranceVbe && enduranceVbe.feasible ? enduranceVbe.cruiseMinutes : null,
        enduranceTotalMin: fin(endurance.totalMinutes), rangeKm: fin(endurance.rangeKm),
        cruiseV, cruisePowerW: fin(pc.pCruise), hoverPowerW: fin(pc.pHover),
        vStall: fin(pc.vStall), vBestEndurance: fin(pc.vBestEndurance), vBestEnduranceConstrained: fin(pc.vBestEnduranceConstrained),
        tw: fin(twF.tw), twNoSag: fin(twF.twNoSag), twBalanced: fin(twF.twBalanced), twHot: fin(twHot), twCold: fin(twCold),
        fullThrottleCurrentA: fin(twF.Ibus), fullThrottleCellA: fin(twF.cellCurrentA), maxCellA: fin(twF.maxCellA), currentLimitOk: twF.currentLimitOk,
        transitionEnergyEstWh: fin(trWh),
      };
      if (wind) {
        metrics.windOk = wind.ok; metrics.windAllDirOk = wind.allDirOk;
        metrics.windHeadOk = !!wind.head?.feasible; metrics.windSideOk = !!wind.side?.feasible;
        metrics.windHeadMargin = wind.head?.feasible ? wind.head.thrustMargin : null;
        metrics.windSideMargin = wind.side?.feasible ? wind.side.thrustMargin : null;
      }
      const tw = { tw: twF.tw, twHot, twCold, twBalanced: twF.twBalanced ?? null };
      post('partial', { backend: 'real', powerCurve: pc, endurance, enduranceVbe, study, tw, metrics, ms: Date.now() - t0 });
      post('status', { text: `Power curve ready (${((Date.now() - t0) / 1000).toFixed(1)} s); computing transition corridor…` });
      await yieldNow();
      const corridor = be.perf.transitionCorridor(model, env, { ctx });
      return { backend: 'real', powerCurve: pc, endurance, enduranceVbe, study, tw, metrics, corridor, ms: Date.now() - t0 };
    } catch (e) {
      post('warning', { message: `Real analysis failed (${(e && e.message) || e}); showing mock estimates.` });
      return mockDesign(be, params, env, t0, String((e && e.message) || e));
    }
  }
  return mockDesign(be, params, env, t0, be.reason);
}

function mockDesign(be, params, env, t0, reason) {
  const m = be.mock;
  const model = m.mockBuildVehicle(params);
  const pc = m.mockPowerCurve(model, env, { vMax: 28, step: 1 });
  const cruiseV = model.control?.cruiseSpeed ?? pc.vBestEndurance;
  const endurance = m.mockEnduranceEstimate(model, env, { cruiseV, transitionEnergyWh: estimateTransitionWh(model, pc.pHover) });
  const corridor = m.mockTransitionCorridor(model, env);
  // static thrust at fixed rpm scales with density: T/W(T) = T/W(ref) · ρ(T)/ρ(ref)
  const tw = model.derived.TW;
  const rho = (tc) => atmosphereFromSurfaceTemp(tc, env.elevation ?? 0, 0).rho;
  const r0 = rho(env.tempC ?? 15);
  const twObj = { tw, twHot: (tw * rho(40)) / r0, twCold: (tw * rho(-10)) / r0 };
  const metrics = { enduranceMin: endurance.cruiseMinutes, cruiseV, tw: twObj.tw, twHot: twObj.twHot, twCold: twObj.twCold };
  return { backend: 'mock', reason, powerCurve: pc, endurance, corridor, tw: twObj, metrics, ms: Date.now() - t0 };
}

async function computeTrade({ paramsList, env, full, gustSeeds }, post) {
  const be = await loadBackend();
  const opts = { missions: !!full, gust: !!full };
  // one turbulence seed per gust direction (fast) or the trade study's four seeds (tradestudy.GUST_SEEDS, ~4x slower)
  if (full && gustSeeds === 4 && be.real && be.trade.GUST_SEEDS) opts.gustSeeds = [...be.trade.GUST_SEEDS];
  const results = [];
  let backend = be.real ? 'real' : 'mock';
  for (let i = 0; i < paramsList.length; i++) {
    const p = paramsList[i];
    post('progress', { i, n: paramsList.length, id: p.id, name: p.name });
    await yieldNow();
    let r;
    if (be.real) {
      try { r = be.trade.evaluatePreset(p, env, opts); } catch (e) {
        r = { ...be.mock.mockEvaluatePreset(p, env, opts), error: null, mock: true, fallbackReason: String((e && e.message) || e) };
        backend = 'mixed';
      }
    } else r = be.mock.mockEvaluatePreset(p, env, opts);
    results.push(stripResult(r));
    post('result', { index: i, result: stripResult(r) });
  }
  post('progress', { i: paramsList.length, n: paramsList.length });
  return { backend, reason: be.reason, full: !!full, results };
}

export async function handleRequest(kind, payload, post = () => {}) {
  if (kind === 'design') return computeDesign(payload, post);
  if (kind === 'trade') return computeTrade(payload, post);
  if (kind === 'ping') { const be = await loadBackend(); return { real: be.real, reason: be.reason }; }
  throw new Error(`unknown request ${kind}`);
}

// ------------------------------------------------------------------------------------------
// Worker entry

const IS_WORKER = typeof self !== 'undefined' && typeof WorkerGlobalScope !== 'undefined' && self instanceof WorkerGlobalScope; // eslint-disable-line no-undef
if (IS_WORKER) {
  self.onmessage = async (ev) => {
    const { id, kind, payload } = ev.data || {};
    const post = (type, data) => self.postMessage({ id, type, data });
    try {
      const result = await handleRequest(kind, payload, post);
      self.postMessage({ id, type: 'done', data: result });
    } catch (e) {
      self.postMessage({ id, type: 'error', data: String((e && e.stack) || e) });
    }
  };
}

/**
 * Worker factory. The single-file bundle (scripts/bundle.js) publishes the worker program as text in
 * globalThis.__SKY3_WORKER_SRC__ and the worker is started from a Blob URL (classic script: file:// and
 * sandboxed iframes cannot load module workers by URL). Served from source, the module itself is the
 * worker entry. Any failure (construction throws, CSP blocks blob:) makes the caller run the analysis
 * inline on the main thread (AnalysisChannel._spawn / onerror).
 */
function makeWorker(name) {
  const src = typeof globalThis !== 'undefined' ? globalThis.__SKY3_WORKER_SRC__ : null;
  if (typeof src === 'string' && src) {
    const url = URL.createObjectURL(new Blob([src], { type: 'text/javascript' }));
    try { return new Worker(url, { name }); } finally { setTimeout(() => URL.revokeObjectURL(url), 10000); }
  }
  return new Worker(new URL('./analysisView.js', import.meta.url), { type: 'module', name });
}

/** Request channel to a dedicated worker with transparent main-thread fallback. */
class AnalysisChannel {
  constructor(name) {
    this.name = name;
    this.seq = 0;
    this.pending = new Map();
    this.inline = false;
    this._spawn();
  }
  _spawn() {
    this.worker = null;
    if (this.inline || typeof Worker === 'undefined') { this.inline = true; return; }
    try {
      const w = makeWorker(`sky3-${this.name}`);
      w.onmessage = (ev) => this._onMessage(ev.data);
      w.onerror = (e) => {
        e.preventDefault?.();
        // module worker failed to load → run everything inline from now on
        this.inline = true;
        this.worker = null;
        const reqs = [...this.pending.values()];
        this.pending.clear();
        for (const r of reqs) this._runInline(r);
      };
      this.worker = w;
    } catch { this.inline = true; }
  }
  _onMessage({ id, type, data }) {
    const r = this.pending.get(id);
    if (!r) return;
    if (type === 'done') { this.pending.delete(id); r.resolve(data); }
    else if (type === 'error') { this.pending.delete(id); r.reject(new Error(data)); }
    else r.onEvent && r.onEvent(type, data);
  }
  _runInline(r) {
    handleRequest(r.kind, r.payload, (type, data) => r.onEvent && r.onEvent(type, data)).then(r.resolve, r.reject);
  }
  request(kind, payload, onEvent) {
    const id = ++this.seq;
    return new Promise((resolve, reject) => {
      const r = { id, kind, payload, onEvent, resolve, reject };
      if (this.inline || !this.worker) { this._runInline(r); return; }
      this.pending.set(id, r);
      this.worker.postMessage({ id, kind, payload });
    });
  }
  /** Abort everything in flight (terminates the worker; inline work cannot be interrupted). */
  cancel() {
    if (this.worker) {
      this.worker.terminate();
      for (const r of this.pending.values()) r.reject(new Error('cancelled'));
      this.pending.clear();
      this._spawn();
    }
  }
  get busy() { return this.pending.size > 0; }
}

// ------------------------------------------------------------------------------------------
// View (main thread only below)

const MODE_COLORS = { hover: PHASE_COLORS.hover, transition: PHASE_COLORS.front, conversion: PHASE_COLORS.loiter, fw: PHASE_COLORS.cruise };
const MODE_LABEL = { hover: 'hover', transition: 'transition (trim)', conversion: 'partly converted (wing-borne)', fw: 'wing-borne' };
const CRIT_COLORS = { endurance: '#60a5fa', hoverPower: '#f59e0b', transitionEnergy: '#f472b6', gustHold: '#34d399', complexity: '#a78bfa', mass: '#22d3ee', transport: '#a3e635' };

function el(tag, attrs = {}, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v == null || v === false) continue;
    if (k === 'class') e.className = v;
    else if (k === 'html') e.innerHTML = v;
    else if (k.startsWith('on') && typeof v === 'function') e.addEventListener(k.slice(2), v);
    else if (k === 'style' && typeof v === 'object') Object.assign(e.style, v);
    else e.setAttribute(k, v === true ? '' : String(v));
  }
  for (const c of children.flat(Infinity)) if (c != null && c !== false) e.appendChild(c instanceof Node ? c : document.createTextNode(String(c)));
  return e;
}

const lsGet = (k, d) => { try { const v = localStorage.getItem(`sky3:${k}`); return v == null ? d : JSON.parse(v); } catch { return d; } };
const lsSet = (k, v) => { try { localStorage.setItem(`sky3:${k}`, JSON.stringify(v)); } catch { /* quota / private */ } };

/**
 * createAnalysisView(root, ctx)
 * ctx = { getModel(), getParams(), getEnv() (simulator env), getPresets(set) (param objects of a design set: 'configs'
 *         (default), 'placements' (tilt-2p2 motor-placement study, ids 'tilt-2p2@<placement>'), 'all'),
 *         designSets()? → [{ id, label }], placementCard(id)? → { name, criterion, … } for 'tilt-2p2@<id>' ids,
 *         currentPresetId(), designKey(), getMissions() → { 'transition-test'?: {summary, log}, 'hover-gust'?: {summary} },
 *         loadPreset(id) }
 * → { show(), hide(), invalidate(), refreshRequirements() }
 */
export function createAnalysisView(root, ctx) {
  // optional: the controller's default tilt schedule (drawn in the corridor when the preset has none)
  let vtolMod = null;
  import('../control/vtol.js').then((m) => { vtolMod = m; if (typeof drawCorridor === 'function' && designState.data) drawCorridor(); }).catch(() => {});
  const designCh = new AnalysisChannel('design');
  const tradeCh = new AnalysisChannel('trade');
  let visible = false;
  let designState = { key: null, data: null, partial: null, running: false, error: null };
  let trade = { key: null, data: lsGet('tradeCache', null), running: false, progress: null };
  // design set of the trade study (PLAN.md §6: the compare view accepts the tilt-2p2 placement designs)
  const sets = () => (typeof ctx.designSets === 'function' ? ctx.designSets() : [{ id: 'configs', label: 'configurations' }]);
  let designSet = sets().some((x) => x.id === lsGet('designSet', 'configs')) ? lsGet('designSet', 'configs') : 'configs';
  const getList = () => ctx.getPresets(designSet);
  const tradeMem = new Map();        // key → finished study data (switching sets back does not recompute)
  if (trade.data?.key) tradeMem.set(trade.data.key, trade.data);
  let weights = { ...FALLBACK_WEIGHTS, ...lsGet('weights2', {}) };
  let defaultWeights = FALLBACK_WEIGHTS;
  let profiles = null;               // tradestudy.WEIGHT_PROFILES when the module provides it (feature-detected)
  let profileKey = lsGet('profile2', 'custom');
  const expanded = new Set();        // trade-table rows with the per-criterion breakdown open
  let criteria = FALLBACK_CRITERIA;
  let scoreFn = null;
  let tradeMod = null;               // real tradestudy module (null with the mock backend)
  let reqFn = null;
  let backendInfo = { real: null, reason: '' };
  let timer = null;

  // ---- static layout
  const backendChip = el('span', { class: 'chip' }, 'analysis: …');
  const designName = el('span', { class: 'an-design' });
  const envTxt = el('span', { class: 'muted small' });
  const recomputeBtn = el('button', { class: 'btn', onclick: () => { designState.key = null; runDesign(true); } }, '↻ Recompute design');
  const status = el('span', { class: 'muted small an-status' });

  const pcCanvas = el('canvas', { class: 'xy', role: 'img', 'aria-label': 'Electrical power required versus true airspeed' });
  const pcStats = el('div', { class: 'an-stats' });
  const budget = el('div', { class: 'budget' });
  const pcCard = el('section', { class: 'card an-card' },
    el('header', { class: 'card-head' }, el('h3', {}, 'Power required vs airspeed'), el('span', { class: 'muted small' }, 'minimum-power steady level trim at each speed (electrical, incl. avionics)')),
    el('div', { class: 'chart-wrap tall' }, pcCanvas), pcStats, budget);

  const corCanvas = el('canvas', { class: 'xy', role: 'img', 'aria-label': 'Transition corridor: feasible trim over airspeed and tilt angle' });
  const corNote = el('div', { class: 'muted small an-note' });
  const corCard = el('section', { class: 'card an-card' },
    el('header', { class: 'card-head' }, el('h3', {}, 'Transition corridor'), el('span', { class: 'muted small' }, 'feasible steady trim over airspeed × tilt; colour = bus power')),
    el('div', { class: 'chart-wrap tall' }, corCanvas), corNote);

  const weightBox = el('div', { class: 'weights' });
  const tradeTable = el('div', { class: 'table-wrap' });
  const tradeProgress = el('div', { class: 'progress', hidden: true }, el('span'));
  const tradeInfo = el('span', { class: 'muted small' });
  let gustSeeds = Number(lsGet('gustSeeds', 1)) === 4 ? 4 : 1;
  const seedSel = el('select', { class: 'select', 'aria-label': 'Gust seeds in the full study', title: 'Full study: number of Dryden turbulence seeds flown per gust direction. 1 is fast; 4 (seeds 0, 5, 9, 13 = tradestudy.GUST_SEEDS) takes about 4 times longer for the gust-hold part; the score uses the seed mean, SKY3-009b the worst true run.', onchange: () => { gustSeeds = Number(seedSel.value) === 4 ? 4 : 1; lsSet('gustSeeds', gustSeeds); } },
    el('option', { value: '1' }, 'gust seeds: 1'), el('option', { value: '4' }, 'gust seeds: 4'));
  seedSel.value = String(gustSeeds);
  const setSel = el('select', { class: 'select set-select', 'aria-label': 'Designs in the trade study', title: 'Designs compared in the trade study: the configuration presets, the tilt-2p2 motor-placement study (Reference + 10 variants) or both', onchange: () => setDesignSet(setSel.value) },
    sets().map((x) => el('option', { value: x.id }, x.label)));
  setSel.value = designSet;
  setSel.hidden = sets().length < 2;
  const tradeSub = el('span', { class: 'muted small' });
  const quickBtn = el('button', { class: 'btn', onclick: () => runTrade(false) }, 'Quick study (static)');
  const fullBtn = el('button', { class: 'btn primary', onclick: () => runTrade(true), title: 'Flies the transition-test and hover-gust missions for every preset (takes a while)' }, '▶ Full study (fly missions)');
  const cancelBtn = el('button', { class: 'btn', hidden: true, onclick: () => { tradeCh.cancel(); trade.running = false; tradeProgress.hidden = true; cancelBtn.hidden = true; tradeInfo.textContent = 'Cancelled.'; } }, 'Cancel');
  const tradeCard = el('section', { class: 'card an-card wide' },
    el('header', { class: 'card-head' }, el('h3', {}, 'Configuration trade study'), tradeSub,
      el('span', { class: 'grow' }), tradeInfo, setSel, seedSel, quickBtn, fullBtn, cancelBtn),
    tradeProgress,
    el('div', { class: 'trade-body' }, weightBox, tradeTable));

  const reqSummary = el('div', { class: 'req-summary' });
  const reqTable = el('div', { class: 'table-wrap' });
  const reqCard = el('section', { class: 'card an-card wide' },
    el('header', { class: 'card-head' }, el('h3', {}, 'SKY3 requirements compliance'), el('span', { class: 'muted small' }, 'current design · analysis + latest flown missions'), el('span', { class: 'grow' }), reqSummary),
    reqTable);

  root.replaceChildren(
    el('div', { class: 'an-header' }, el('div', {}, el('h2', {}, 'Analysis & Trade Study'), el('div', {}, designName, ' ', envTxt)), el('span', { class: 'grow' }), status, backendChip, recomputeBtn),
    el('div', { class: 'an-grid' }, pcCard, corCard, tradeCard, reqCard));
  setSubtitle();

  const pcChart = createXYChart(pcCanvas, { title: '', xLabel: 'True airspeed V (m/s)', yLabel: 'Electrical power P_bus (W)', xName: 'V', yName: 'P', formatX: (x) => `${x.toFixed(1)} m/s`, formatY: (y) => `${y.toFixed(0)} W` });
  const corChart = createXYChart(corCanvas, { title: '', xLabel: 'Airspeed V (m/s)', yLabel: 'Tilt angle (deg)', xName: 'V', yName: 'tilt', formatX: (x) => `${x.toFixed(1)} m/s`, formatY: (y) => `${y.toFixed(0)}°` });

  // dynamic modules for scoring / requirements on the main thread
  loadBackend().then((be) => {
    backendInfo = { real: be.real, reason: be.reason };
    if (be.real) {
      criteria = be.trade.CRITERIA || FALLBACK_CRITERIA;
      scoreFn = be.trade.scoreDesigns;
      tradeMod = be.trade;
      defaultWeights = be.trade.DEFAULT_WEIGHTS || FALLBACK_WEIGHTS;
      weights = { ...defaultWeights, ...lsGet('weights2', {}) };
      const wp = be.trade.WEIGHT_PROFILES;
      profiles = wp && typeof wp === 'object' && Object.keys(wp).length ? wp : null;
      if (profileKey !== 'custom' && !(profiles && profiles[profileKey])) profileKey = 'custom';
    } else {
      scoreFn = be.mock.mockScoreDesigns;
    }
    reqFn = be.req ? be.req.checkRequirements : be.mock.mockCheckRequirements;
    renderBackendChip();
    renderWeights();
    renderTrade();
    refreshRequirements();
  });

  function renderBackendChip(dataBackend) {
    const b = dataBackend || (backendInfo.real ? 'real' : backendInfo.real === false ? 'mock' : '…');
    backendChip.className = `chip ${b === 'real' ? 'chip-ok' : b === '…' ? '' : 'chip-warn'}`;
    backendChip.textContent = b === 'real' ? 'analysis: full physics' : b === '…' ? 'analysis: loading' : 'analysis: MOCK estimates';
    backendChip.title = b === 'real' ? 'src/analysis/*.js with the full vehicle model' : `Real analysis modules unavailable: ${backendInfo.reason || designState.data?.reason || ''}`;
  }

  // ---------------------------------------------------------------- design analysis
  function runDesign(force = false) {
    const key = ctx.designKey();
    if (!force && designState.key === key && (designState.data || designState.running)) return;
    if (designState.running) designCh.cancel();
    designState = { key, data: null, partial: null, running: true, error: null };
    status.textContent = 'Computing trim sweep…';
    status.classList.add('busy');
    drawPower();
    drawCorridor();
    const params = ctx.getParams(), env = ctx.getEnv();
    designCh.request('design', { params, env }, (type, data) => {
      if (designState.key !== key) return;
      if (type === 'partial') { designState.partial = data; drawPower(); refreshRequirements(); status.textContent = `Power curve ready (${(data.ms / 1000).toFixed(1)} s); computing corridor…`; }
      if (type === 'status') status.textContent = data.text;
      if (type === 'warning') status.textContent = data.message;
    }).then((data) => {
      if (designState.key !== key) return;
      designState.data = data; designState.running = false;
      status.textContent = `Design analysis ${data.backend === 'real' ? '' : '(mock) '}done in ${(data.ms / 1000).toFixed(1)} s`;
      status.classList.remove('busy');
      renderBackendChip(data.backend);
      drawPower(); drawCorridor(); refreshRequirements();
    }, (err) => {
      if (designState.key !== key || err.message === 'cancelled') return;
      designState.running = false; designState.error = err.message;
      status.textContent = `Analysis error: ${err.message.split('\n')[0]}`;
      status.classList.remove('busy');
    });
  }

  function designData() { return designState.data || designState.partial; }

  function drawPower() {
    const d = designData();
    const model = ctx.getModel();
    const plc = typeof ctx.placementCard === 'function' && String(ctx.currentPresetId()).includes('@') ? ctx.placementCard(ctx.currentPresetId()) : null;
    designName.textContent = model ? `${model.name || model.id}${plc ? ` · ${plc.id === 'ref' ? 'placement Reference' : plc.name}` : ''} · ${fmtMass(model.mass)}` : '';
    const env = ctx.getEnv();
    envTxt.textContent = `${fmt(env.tempC, 0)} °C · elevation ${fmt(env.elevation, 0)} m`;
    if (!d || !d.powerCurve) {
      pcChart.setData({ series: [], xRange: [0, 28], yRange: [0, 2000] });
      pcStats.replaceChildren(el('span', { class: 'muted' }, designState.running ? 'Computing…' : 'No data'));
      budget.replaceChildren();
      return;
    }
    const pc = d.powerCurve;
    const runs = splitByMode(pc.points);
    const seen = new Set();
    const series = runs.map((r) => {
      const first = !seen.has(r.mode);
      seen.add(r.mode);
      return {
        label: first ? MODE_LABEL[r.mode] || r.mode : '', noLegend: !first, color: MODE_COLORS[r.mode] || '#e2e8f0', points: r.points, width: 2.2, dots: true, radius: 2.5,
        tips: r.src.map((p) => [p.tiltDeg != null ? `tilt ${fmt(p.tiltDeg, 0)}°` : '', p.alphaDeg != null ? `α ${fmt(p.alphaDeg, 1)}°` : '', p.thetaDeg != null ? `θ ${fmt(p.thetaDeg, 1)}°` : '',
          p.wingLift != null && p.rotorLift != null ? `wing ${fmt((100 * p.wingLift) / Math.max(1e-6, p.wingLift + p.rotorLift), 0)} % of lift` : ''].filter(Boolean).join(' · ')),
      };
    });
    const infeasible = pc.points.filter((p) => !p.feasible).map((p) => p.V);
    // flown samples of the same design
    const fl = ctx.getMissions()?.['transition-test']?.log || ctx.getMissions()?.live?.log;
    if (fl && fl.length) {
      const pts = [], tips = [];
      let next = 0;
      for (const f of fl) {
        if (f.t < next || f.alt < 2 || !['hover', 'front', 'cruise', 'back'].includes(f.phase)) continue;
        next = f.t + 0.5;
        pts.push([f.airspeed, f.Pbus]);
        tips.push(`${f.phase} t=${f.t.toFixed(1)} s`);
      }
      if (pts.length) series.push({ label: 'flown mission (2 Hz)', kind: 'scatter', color: 'rgba(226,232,240,0.45)', points: pts, radius: 1.8, tips });
    }
    const yMax = Math.max(...pc.points.filter((p) => p.feasible && Number.isFinite(p.Pbus)).map((p) => p.Pbus), 100);
    const markers = [];
    const pAt = (V) => pc.points.find((p) => p.V === V)?.Pbus;
    if (Number.isFinite(pc.vStall)) markers.push({ x: pc.vStall, y: pAt(pc.vStall), label: `V_s ${fmt(pc.vStall, 0)}`, color: '#94a3b8' });
    if (Number.isFinite(pc.vBestEndurance)) markers.push({ x: pc.vBestEndurance, y: pc.pAtVbe, label: `V_be ${fmt(pc.vBestEndurance, 0)} m/s · ${fmt(pc.pAtVbe, 0)} W`, color: '#22c55e' });
    {
      const cv = d.metrics?.cruiseV, cp = d.metrics?.cruisePowerW;
      if (Number.isFinite(cv) && Number.isFinite(cp)) markers.push({ x: cv, y: cp, label: `cruise ${fmt(cv, 0)} m/s · ${fmt(cp, 0)} W`, color: '#38bdf8' });
    }
    if (Number.isFinite(pc.vBestRange)) markers.push({ x: pc.vBestRange, y: pAt(pc.vBestRange), label: `V_br ${fmt(pc.vBestRange, 0)} m/s`, color: '#eab308' });
    const lines = [];
    if (Number.isFinite(pc.pHover)) lines.push({ points: [[0, pc.pHover], [pc.points[pc.points.length - 1].V, pc.pHover]], color: 'rgba(20,184,166,0.5)', dash: [6, 4] });
    if (Number.isFinite(pc.vBestRange) && Number.isFinite(pAt(pc.vBestRange))) {
      const s = pAt(pc.vBestRange) / pc.vBestRange;
      lines.push({ points: [[0, 0], [pc.vBestRange * 1.35, s * pc.vBestRange * 1.35]], color: 'rgba(234,179,8,0.45)', dash: [3, 4] });
    }
    for (const V of infeasible) lines.push({ points: [[V, 0], [V, yMax * 0.04]], color: 'rgba(239,68,68,0.8)', dash: [], width: 3 });
    pcChart.setData({ series, markers, lines, xRange: [0, pc.points[pc.points.length - 1].V], yRange: [0, yMax * 1.12] });

    const e = d.endurance || {};
    const ev = d.enduranceVbe || null;
    const tw = d.tw || {};
    const dm = d.metrics || {};
    const cruiseV = Number.isFinite(dm.cruiseV) ? dm.cruiseV : pc.cruiseV;
    const pCr = Number.isFinite(dm.cruisePowerW) ? dm.cruisePowerW : pc.pCruise;
    const env0T = (ctx.getEnv() || {}).tempC ?? 15;
    const stat = (k, v, title) => el('div', { class: 'stat', title: title || '' }, el('div', { class: 'stat-k' }, k), el('div', { class: 'stat-v' }, v));
    const stats = [
      stat('Hover', `${fmt(pc.pHover, 0)} W`),
      stat('V_s (trim)', Number.isFinite(pc.vStall) ? `${fmt(pc.vStall, 0)} m/s` : DASH, 'Lowest airspeed with a feasible wing-borne TRIM of the whole aircraft (includes rotor / slipstream effects, trim drag and control authority). It differs from the clean-wing CLmax stall speed of the Design panel, which ignores them.'),
      stat('Design cruise', Number.isFinite(cruiseV) ? `${fmt(cruiseV, 1)} m/s` : DASH, 'Design cruise speed (control.cruiseSpeed): SKY3-001 endurance and the cruise power below are evaluated here'),
      stat('Cruise power', Number.isFinite(pCr) ? `${fmt(pCr, 0)} W` : DASH, 'Electrical power in steady level flight at the DESIGN cruise speed (not at V_be)'),
      stat('Cruise energy', Number.isFinite(pCr) && cruiseV > 0 ? `${fmt(pCr / (3.6 * cruiseV), 1)} Wh/km` : DASH, 'Cruise power / speed: electrical energy per km at the design cruise speed'),
      stat('V_be', Number.isFinite(pc.vBestEndurance) ? `${fmt(pc.vBestEndurance, 0)} m/s` : DASH, 'Unconstrained best-endurance speed (minimum power). Often close to stall, so not a usable operating point'),
      stat('V_be (≥1.25 V_s)', Number.isFinite(pc.vBestEnduranceConstrained) ? `${fmt(pc.vBestEnduranceConstrained, 0)} m/s` : DASH, 'Best-endurance speed constrained to at least 1.25 × the stall speed'),
      stat('V_br', Number.isFinite(pc.vBestRange) ? `${fmt(pc.vBestRange, 0)} m/s` : DASH, 'Best-range speed: minimum P/V'),
      stat('Hover/cruise', Number.isFinite(pc.pHover) && Number.isFinite(pCr) ? `${fmt(pc.pHover / pCr, 1)}×` : DASH, 'Hover power / cruise power at the design cruise speed'),
      stat('Cruise endurance', Number.isFinite(e.cruiseMinutes) ? `${fmt(e.cruiseMinutes, 0)} min` : DASH, `At the design cruise speed (${fmt(cruiseV, 1)} m/s) after hover + transitions, 20 % reserve (SKY3-001 ≥ 45 min)`),
      stat('Max endurance', ev && Number.isFinite(ev.cruiseMinutes) && ev.feasible ? `${fmt(ev.cruiseMinutes, 0)} min` : DASH, `At V_be constrained to ≥ 1.25 V_s (${fmt(pc.vBestEnduranceConstrained, 1)} m/s), same budget`),
      stat('Range', Number.isFinite(e.rangeKm) ? `${fmt(e.rangeKm, 0)} km` : DASH, 'Cruise range at the design cruise speed'),
      stat('T/W (sagged pack)', Number.isFinite(tw.tw) ? fmt(tw.tw, 2) : DASH, `The SKY3-009 graded value: static BEMT thrust of all lift-capable rotors at full throttle, mid-charge pack WITH voltage sag at full-throttle current, at the environment temperature (${fmt(env0T, 0)} °C). The Design panel's ideal static T/W (no sag) is higher. Hot (40 °C) ${fmt(tw.twHot, 2)}, cold (−10 °C) ${fmt(tw.twCold, 2)}${Number.isFinite(tw.twBalanced) ? `, moment-balanced ${fmt(tw.twBalanced, 2)}` : ''}`)];
    // optional metrics (present when the analysis module provides them)
    if (Number.isFinite(dm.enduranceColdMin)) stats.push(stat('Endurance −10 °C', `${fmt(dm.enduranceColdMin, 0)} min${Number.isFinite(dm.enduranceColdWarmMin) ? ` / ${fmt(dm.enduranceColdWarmMin, 0)}` : ''}`, `Cruise endurance with the pack cold-soaked to −10 °C (self-heating included)${Number.isFinite(dm.enduranceColdWarmMin) ? ` / pre-warmed to +20 °C` : ''}; isothermal bound ${Number.isFinite(dm.enduranceColdIsoMin) ? fmt(dm.enduranceColdIsoMin, 0) + ' min' : DASH}. Same definition as the requirements check and scripts/trade-study.js.`));
    if (Number.isFinite(dm.missionEnergyWh)) stats.push(stat('Mission energy', `${fmt(dm.missionEnergyWh, 1)} Wh`, 'Energy of the reference mission profile (45 min cruise + VTOL segments), as in the trade study / scripts/trade-study.js'));
    if (Number.isFinite(dm.batteryMarginPct)) stats.push(stat('Battery margin', `${fmt(dm.batteryMarginPct, 0)} %`, 'Usable energy left after the reference mission'));
    pcStats.replaceChildren(...stats);
    const b = e.budget;
    if (b && e.usableWh > 0) {
      const parts = [['hover', b.hoverWh, PHASE_COLORS.hover], ['transitions', b.transitionWh, PHASE_COLORS.front], ['cruise', b.cruiseWh, PHASE_COLORS.cruise], ['reserve', b.reserveWh, '#475569']];
      budget.replaceChildren(
        el('div', { class: 'budget-head muted small' }, `Energy budget · usable ${fmt(e.usableWh, 0)} Wh`),
        el('div', { class: 'budget-bar' }, parts.map(([n, v, c]) => el('span', { style: { width: `${Math.max(0, (100 * v) / e.usableWh)}%`, background: c }, title: `${n}: ${fmt(v, 1)} Wh` }))),
        el('div', { class: 'budget-legend small' }, parts.map(([n, v, c]) => el('span', {}, el('i', { style: { background: c } }), `${n} ${fmt(v, 1)} Wh`))));
    } else budget.replaceChildren();
  }

  function drawCorridor() {
    const d = designState.data;
    const model = ctx.getModel();
    const tiltType = model && (model.vtolType === 'tiltrotor' || model.vtolType === 'tiltwing');
    if (!d || !d.corridor) {
      corChart.setData({ series: [], xRange: [0, 22], yRange: [-5, 95] });
      corNote.textContent = designState.running ? 'Computing corridor (≈ 600 trims)…' : '';
      return;
    }
    const c = d.corridor;
    let pmin = Infinity, pmax = -Infinity, nFeas = 0;
    for (let i = 0; i < c.v.length; i++) for (let j = 0; j < c.tiltDeg.length; j++) {
      const cell = corridorAt(c, i, j);
      if (cell.feasible) nFeas++;
      if (cell.feasible && cell.power != null) { pmin = Math.min(pmin, cell.power); pmax = Math.max(pmax, cell.power); }
    }
    const values = c.v.map((_, i) => c.tiltDeg.map((_, j) => corridorAt(c, i, j)));
    const lp = (p) => (pmax > pmin ? (Math.log(p) - Math.log(pmin)) / (Math.log(pmax) - Math.log(pmin)) : 0.5);
    const heat = {
      x: c.v, y: c.tiltDeg, values,
      color: (cell) => (!cell ? null : cell.feasible ? rampColor(1 - lp(cell.power ?? pmax), 0.8) : 'rgba(239,68,68,0.10)'),
      tip: (i, j) => {
        const cell = values[i][j];
        return `V ${fmt(c.v[i], 1)} m/s · tilt ${fmt(c.tiltDeg[j], 0)}°<br>${cell.feasible ? `feasible · P ${fmt(cell.power, 0)} W` : '<span style="color:#f87171">no steady trim</span>'}`;
      },
      legend: [{ label: `feasible: low P → high P (${fmt(pmin, 0)}–${fmt(pmax, 0)} W)`, color: rampColor(0.85), swatch: 'box' }, { label: 'infeasible', color: 'rgba(239,68,68,0.45)', swatch: 'box' }],
    };
    const series = [];
    // the controller flies transition.tiltSchedule, or defaultTiltSchedule(transition) when it is null
    const schedSrc = model?.transition?.tiltSchedule || (vtolMod && model?.transition ? vtolMod.defaultTiltSchedule(model.transition) : null);
    const sched = scheduleToTiltDeg(model, schedSrc);
    if (sched.length && tiltType) series.push({ label: 'tilt schedule', color: '#e2e8f0', dash: [6, 4], width: 1.6, points: sched.filter((p) => p[0] <= c.v[c.v.length - 1] + 2), noTip: true });
    const fl = ctx.getMissions()?.['transition-test']?.log || ctx.getMissions()?.live?.log;
    if (fl && fl.length && tiltType) {
      const ts = (model.servos || []).filter((s) => s.kind === 'tilt');
      const k = Math.max(0, ts.findIndex((s) => (s.hoverAngle ?? 0) !== (s.cruiseAngle ?? s.hoverAngle ?? 0)));
      const pick = (ph) => fl.filter((f, i) => f.phase === ph && i % 5 === 0 && f.tiltDeg && Number.isFinite(f.tiltDeg[k])).map((f) => [f.airspeed, f.tiltDeg[k]]);
      const fr = pick('front'), bk = pick('back');
      if (fr.length) series.push({ label: 'flown front transition', color: PHASE_COLORS.front, width: 2, points: fr, noTip: true });
      if (bk.length) series.push({ label: 'flown back transition', color: PHASE_COLORS.back, width: 2, points: bk, noTip: true });
    }
    const dv = c.v.length > 1 ? (c.v[1] - c.v[0]) / 2 : 1;
    const dt = c.tiltDeg.length > 1 ? Math.abs(c.tiltDeg[1] - c.tiltDeg[0]) / 2 : 5;
    const tmin = Math.min(...c.tiltDeg), tmax = Math.max(...c.tiltDeg);
    corChart.setData({ series, heat, xRange: [c.v[0] - dv, c.v[c.v.length - 1] + dv], yRange: [tmin - dt, tmax + dt], legendPos: emptiestCorner(c) });
    corNote.textContent = tiltType
      ? `${nFeas} of ${c.v.length * c.tiltDeg.length} (V, tilt) cells have a steady trim. A good schedule stays inside the coloured band with margin on both sides.${d.backend === 'mock' ? ' (mock estimate)' : ''}`
      : model?.vtolType === 'standard'
        ? 'This design has no tilting rotors: the pusher accelerates it while the lift rotors hold altitude, so every row of the grid is the same.'
        : 'Tailsitter: the transition is a body pitch-over, so the rows of this grid do not apply. See the attitude strip chart in the simulator.';
  }

  // ---------------------------------------------------------------- trade study
  function tradeKey(full) {
    const list = getList();
    return hashString(JSON.stringify({ env: ctx.getEnv(), list, full, seeds: full ? gustSeeds : 0, v: 3 }));
  }

  function setSubtitle() {
    tradeSub.textContent = designSet === 'placements'
      ? 'tilt-2p2 motor placements (Reference + 10 variants), same physics and environment; Δ vs the Reference under each value. The rank uses the trade-study weights on the left, not the placement study\'s pre-registered evaluation (docs/placement-study/PLAN.md §4)'
      : designSet === 'all' ? 'configuration presets and tilt-2p2 placements, same physics and environment' : 'all presets, same physics and environment; drag the weights to re-rank';
  }

  /** Switch the compared design set; a finished study of that set (same environment) is reused, else a quick one runs. */
  function setDesignSet(id) {
    if (!sets().some((x) => x.id === id) || (id === designSet && setSel.value === id)) { setSel.value = designSet; return; }
    if (trade.running) { tradeCh.cancel(); trade.running = false; tradeProgress.hidden = true; cancelBtn.hidden = true; quickBtn.disabled = fullBtn.disabled = false; }
    designSet = id;
    setSel.value = id;
    lsSet('designSet', id);
    setSubtitle();
    expanded.clear();
    const kq = tradeKey(false), kf = tradeKey(true);
    trade.data = tradeMem.get(kf) || tradeMem.get(kq) || null;
    tradeInfo.textContent = trade.data ? 'Cached study for this design set.' : '';
    renderTrade();
    refreshRequirements();
    if (visible && !trade.data) runTrade(false);
  }

  function runTrade(full) {
    if (trade.running) return;
    const list = getList();
    const key = tradeKey(full);
    trade.running = true;
    trade.progress = { i: 0, n: list.length };
    tradeProgress.hidden = false;
    cancelBtn.hidden = false;
    quickBtn.disabled = fullBtn.disabled = true;
    const partial = [];
    const t0 = performance.now();
    tradeCh.request('trade', { paramsList: list, env: ctx.getEnv(), full, gustSeeds }, (type, data) => {
      if (type === 'progress') {
        trade.progress = data;
        tradeProgress.firstChild.style.width = `${(100 * data.i) / data.n}%`;
        tradeInfo.textContent = data.i < data.n ? `Evaluating ${data.name || data.id} (${data.i + 1}/${data.n})${full ? ' · flying missions' : ''}…` : 'Scoring…';
      } else if (type === 'result') {
        partial[data.index] = data.result;
        trade.data = { key, full, results: partial.filter(Boolean), backend: '…', partial: true };
        renderTrade();
      }
    }).then((res) => {
      trade = { key, data: { ...res, key, gustSeeds: full ? gustSeeds : 0, at: Date.now() }, running: false, progress: null };
      tradeMem.set(key, trade.data);
      lsSet('tradeCache', trade.data);
      tradeInfo.textContent = `${full ? `Full (${gustSeeds} gust seed${gustSeeds > 1 ? 's' : ''})` : 'Quick'} study · ${res.backend === 'real' ? 'full physics' : res.backend === 'mixed' ? 'partly mock' : 'MOCK'} · ${((performance.now() - t0) / 1000).toFixed(1)} s`;
      done();
      renderTrade();
      refreshRequirements();
    }, (err) => {
      if (err.message !== 'cancelled') tradeInfo.textContent = `Trade study failed: ${err.message.split('\n')[0]}`;
      trade.running = false;
      done();
    });
    function done() { tradeProgress.hidden = true; cancelBtn.hidden = true; quickBtn.disabled = fullBtn.disabled = false; }
  }

  const EXTRA_COLORS = ['#fb7185', '#fbbf24', '#2dd4bf', '#c084fc'];
  const critColor = (k) => CRIT_COLORS[k] || EXTRA_COLORS[parseInt(hashString(k), 16) % EXTRA_COLORS.length];
  /** Criteria that get a slider: the module's criteria that have a default weight or appear in a profile. */
  function shownCriteria() {
    const inProfile = new Set();
    if (profiles) for (const p of Object.values(profiles)) for (const [k, w] of Object.entries(p.weights || {})) if (w > 0) inProfile.add(k);
    return Object.keys(criteria).filter((k) => k in defaultWeights || k in FALLBACK_WEIGHTS || inProfile.has(k));
  }
  const saveWeights = () => { lsSet('weights2', weights); lsSet('profile2', profileKey); };

  function renderWeights() {
    const keys = shownCriteria();
    const rows = keys.map((k) => {
      const c = criteria[k];
      const val = el('span', { class: 'w-val' });
      const r = el('input', { type: 'range', min: 0, max: 100, step: 1, value: Math.round((weights[k] ?? 0) * 100), 'aria-label': `Weight: ${c.label}` });
      r.addEventListener('input', () => { weights[k] = Number(r.value) / 100; profileKey = 'custom'; if (profileSel) profileSel.value = 'custom'; saveWeights(); renderTrade(); updateVals(); });
      return { k, row: el('div', { class: 'w-row', 'data-k': k }, el('div', { class: 'w-line' }, el('i', { class: 'dot', style: { background: critColor(k) } }), el('span', { class: 'w-label', title: `${c.key} (${c.better === 'high' ? 'higher' : 'lower'} is better${c.req ? `; ${c.req}` : ''})` }, c.label), val), r), val, r };
    });
    function updateVals() {
      const results = trade.data?.results || [];
      const eff = effectiveWeightsFor(tradeMod, weights, results, criteria);
      const allZero = rows.every(({ r }) => !(Number(r.value) > 0));
      for (const { k, val, row } of rows) {
        // all sliders at 0: the scorer falls back to equal weights; say so instead of showing 0 % next to a ranking
        if (allZero) { val.textContent = 'equal'; row.title = 'All weights are 0: the criteria are weighted equally.'; row.classList.remove('missing'); continue; }
        // before any study has run, show the user's normalised weights rather than "no data" everywhere
        const miss = results.length > 0 && eff.missing.includes(k);
        const sub = eff.substituted.find((x) => x.from === k);
        if (results.length && sub) { val.textContent = 'proxy'; row.classList.remove('missing'); row.title = `No design has this metric: its weight goes to the proxy criterion "${criteria[sub.to]?.label || sub.to}".`; continue; }
        if (!results.length) { val.textContent = `${fmt(normalizeWeights({ ...weights })[k] * 100, 0)} %`; row.classList.remove('missing'); row.title = ''; continue; }
        val.textContent = miss ? 'n/a' : `${fmt(eff.weights[k] * 100, 0)} %`;
        row.classList.toggle('missing', miss);
        row.title = miss ? 'Not available: no design has this metric in this study (run the full study; criteria that need an offline validation sweep, e.g. transition robustness, are only available from scripts/trade-study.js). It is excluded from the score and the remaining weights are renormalised.' : '';
      }
    }
    const setAll = (w, key) => {
      weights = {}; for (const k of Object.keys(criteria)) weights[k] = 0;
      Object.assign(weights, w); profileKey = key; saveWeights(); renderWeights(); renderTrade();
    };
    let profileSel = null;
    let profileBox = null;
    if (profiles) {
      profileSel = el('select', { class: 'select', 'aria-label': 'Weight profile' },
        el('option', { value: 'custom' }, 'Custom (sliders)'),
        Object.entries(profiles).map(([k, p]) => el('option', { value: k }, p.label || k)));
      profileSel.value = profileKey;
      const desc = el('p', { class: 'muted small prof-desc' }, profiles[profileKey]?.description || 'Drag the sliders, or pick a profile.');
      profileSel.addEventListener('change', () => {
        const k = profileSel.value;
        if (k === 'custom') { profileKey = 'custom'; saveWeights(); desc.textContent = 'Drag the sliders, or pick a profile.'; return; }
        setAll(profiles[k].weights || {}, k);
        // setAll re-renders the weight box (this select included): keep keyboard focus on the new selector
        weightBox.querySelector('.profile-box select')?.focus();
      });
      profileBox = el('div', { class: 'profile-box' }, el('label', { class: 'subhead', for: '' }, 'Weight profile'), profileSel, desc);
    }
    weightBox.replaceChildren(...[profileBox, el('div', { class: 'subhead' }, 'Criteria weights'), ...rows.map((x) => x.row),
      el('div', { class: 'btn-row' },
        el('button', { class: 'btn small', onclick: () => setAll({ ...defaultWeights }, 'custom') }, 'Defaults'),
        el('button', { class: 'btn small', onclick: () => setAll(Object.fromEntries(keys.map((k) => [k, 0.15])), 'custom') }, 'Equal')),
      el('p', { class: 'muted small' }, backendInfo.real === false
        ? 'Mock scorer: each criterion is min–max normalised across the presets (best = 1, worst = 0), score = 100 · Σ wᵢ sᵢ / Σ wᵢ.'
        : 'Criteria with a requirement are scored against it: threshold criteria (endurance, T/W) run from the requirement (0) to a stretch goal (1), tolerance criteria (gust hold) from the fail limit (0) to a goal (1), transport is pass/fail. The others (hover power, transition energy, mass, complexity) are relative to the best design (best / x, so 5 % worse scores 0.95). Score = 100 · Σ wᵢ sᵢ / Σ wᵢ over criteria with data. A design that violates a requirement is a HARD FAIL: it keeps its score but ranks behind every feasible design. Click a row for its breakdown.')].filter(Boolean));
    weightBox._update = updateVals;
    updateVals();
  }

  /** Value of a criterion's raw metric for display, with unit. */
  function rawText(k, x) {
    const c = criteria[k];
    if (!Number.isFinite(x)) return DASH;
    if (c?.norm === 'passfail') return x >= 0.5 ? 'fits' : 'no';
    const d = Math.abs(x) >= 100 ? 0 : Math.abs(x) >= 10 ? 1 : 2;
    return `${fmt(x, d)}${c?.unit ? ` ${c.unit}` : ''}`;
  }

  function breakdownRow(r, s, eff, colSpan) {
    const keys = Object.keys(eff.weights);
    const wsum = keys.reduce((a, k) => a + eff.weights[k], 0) || 1;
    const lines = keys.map((k) => {
      const w = eff.weights[k] / wsum;
      const n = s?.breakdown?.[k];
      const contrib = s?.contributions?.[k] ?? (Number.isFinite(n) ? 100 * w * n : null);
      const raw = s?.raw?.[k] ?? r.metrics?.[criteria[k]?.key];
      const off = w <= 0;
      return el('tr', { class: off ? 'off' : '' },
        el('td', {}, el('i', { class: 'dot', style: { background: critColor(k) } }), ' ', criteria[k]?.label || k),
        el('td', { class: 'num' }, rawText(k, raw)),
        el('td', { class: 'num' }, Number.isFinite(n) ? fmt(n, 2) : DASH),
        el('td', { class: 'num' }, off ? DASH : `${fmt(100 * w, 0)} %`),
        el('td', { class: 'num' }, Number.isFinite(contrib) && !off ? fmt(contrib, 1) : DASH));
    });
    const m = r.metrics || {};
    const extra = [];
    const add = (label, v, d, u) => { if (Number.isFinite(v)) extra.push(`${label} ${fmt(v, d)}${u ? ` ${u}` : ''}`); };
    add('cruise endurance (−10 °C cold-soaked)', m.enduranceColdMin, 0, 'min'); add('(pre-warmed)', m.enduranceColdWarmMin, 0, 'min'); add('(40 °C)', m.enduranceHotMin, 0, 'min');
    add('max endurance at V_be', m.enduranceAtVbeMin, 0, 'min');
    add('cruise energy', Number.isFinite(m.cruisePowerW) && m.cruiseV > 0 ? m.cruisePowerW / (3.6 * m.cruiseV) : NaN, 1, 'Wh/km');
    add('mission energy', m.missionEnergyWh, 1, 'Wh'); add('battery margin', m.batteryMarginPct, 0, '%');
    add('T/W', m.tw, 2); add('T/W balanced', m.twBalanced, 2);
    const fails = s?.hardFails || [];
    return el('tr', { class: 'detail' }, el('td', { colspan: colSpan },
      el('div', { class: 'detail-box' },
        el('table', { class: 'data-table mini' },
          el('thead', {}, el('tr', {}, el('th', {}, 'Criterion'), el('th', { class: 'num' }, 'Raw value'), el('th', { class: 'num', title: 'Normalised score 0–1' }, 'Score'), el('th', { class: 'num' }, 'Weight'), el('th', { class: 'num', title: 'Points of the 0–100 total' }, 'Points'))),
          el('tbody', {}, lines)),
        el('div', { class: 'detail-side small' },
          fails.length ? el('div', {}, el('b', { class: 'bad' }, 'Hard fails'), el('ul', {}, fails.map((f) => el('li', {}, `${f.id}: ${f.text}`)))) : el('div', { class: 'good' }, 'No hard requirement failures in the evaluated metrics.'),
          extra.length ? el('div', { class: 'muted' }, extra.join(' · ')) : null))));
  }

  function renderTrade() {
    weightBox._update && weightBox._update();
    const data = trade.data;
    const curId = ctx.currentPresetId();
    if (!data || !data.results || !data.results.length) {
      tradeTable.replaceChildren(el('div', { class: 'empty' }, el('p', {}, 'No trade-study results yet.'), el('p', { class: 'muted small' }, 'Quick study: static metrics from trim (seconds). Full study: also flies the transition-test and hover-gust missions for every preset, which adds transition energy, peak power and gust hold (can take minutes).')));
      return;
    }
    const results = data.results.filter((r) => r && !r.error);
    const eff = effectiveWeightsFor(tradeMod, weights, results, criteria);
    let scores = [];
    try { scores = scoreFn ? scoreFn(results, eff.weights) : []; } catch (e) { scores = []; }
    const byId = new Map(scores.map((s) => [s.id, s]));
    const ordered = [...results].sort((a, b) => (byId.get(a.id)?.rank ?? 99) - (byId.get(b.id)?.rank ?? 99));
    const best = ordered.find((r) => byId.get(r.id)?.feasible !== false)?.id ?? ordered[0]?.id;
    const col = (label, title, cls = 'num') => el('th', { class: cls, title: title || '' }, label);
    const m = (r, k) => r.metrics?.[k];
    const cell = (v, d, cls = 'num', title) => el('td', { class: cls, title: title || '' }, Number.isFinite(v) ? fmt(v, d) : DASH);
    // per-column best value highlighting
    const bestOf = (key, better) => { const xs = results.map((r) => m(r, key)).filter(Number.isFinite); return xs.length ? (better === 'high' ? Math.max(...xs) : Math.min(...xs)) : NaN; };
    const bests = { mtow: bestOf('mtow', 'low'), missionEnergyWh: bestOf('missionEnergyWh', 'low'), hoverPowerW: bestOf('hoverPowerW', 'low'), cruisePowerW: bestOf('cruisePowerW', 'low'), enduranceMin: bestOf('enduranceMin', 'high'), transitionEnergyWh: bestOf('transitionEnergyWh', 'low'), peakPowerW: bestOf('peakPowerW', 'low'), gustHoldErrM: bestOf('gustHoldErrM', 'low') };
    // placement designs: Δ against the study Reference (same set, same physics) under each value
    const refRow = results.find((r) => r.id === 'tilt-2p2@ref');
    let rowNow = null;
    const hl = (key, v, d) => {
      const td = cell(v, d);
      if (Number.isFinite(v) && Math.abs(v - bests[key]) < 1e-9) td.classList.add('best-val');
      const rv = refRow ? m(refRow, key) : NaN;
      if (rowNow && refRow && rowNow !== refRow && String(rowNow.id).includes('@') && Number.isFinite(v) && Number.isFinite(rv) && Math.abs(rv) > 1e-9) {
        const pct = (100 * (v - rv)) / Math.abs(rv);
        td.appendChild(el('span', { class: `dv${Math.abs(pct) < 0.05 ? ' zero' : ''}`, title: `${fmt(pct, 1)} % vs the Reference (${fmt(rv, d)})` }, `${pct >= 0 ? '+' : ''}${fmt(pct, 1)}%`));
      }
      return td;
    };
    const critBadge = (id) => {
      const c = String(id).includes('@') && typeof ctx.placementCard === 'function' ? ctx.placementCard(id) : null;
      if (!c) return null;
      const cls = { P: 'p', M: 'm', 'P+M': 'pm' }[c.criterion] || 'ref';
      return el('span', { class: `badge badge-crit crit-${cls}`, title: `tilt-2p2 motor placement · ${c.criterion === '—' ? 'study Reference' : `criterion ${c.criterion}`}: ${c.why}` }, c.criterion === '—' ? 'ref' : c.criterion);
    };
    // per-row "mock" badges only when real and mock results are mixed (the status line covers all-mock)
    const mixed = data.results.some((r) => r && r.mock) && data.results.some((r) => r && !r.mock);
    const NCOL = 14;
    const rows = [];
    for (const r of ordered) {
      rowNow = r;
      const s = byId.get(r.id);
      const wsum = Object.values(eff.weights).reduce((a, b) => a + b, 0) || 1;
      const segs = Object.keys(eff.weights).map((k) => ({ k, v: s?.contributions ? (s.contributions[k] ?? 0) : (100 * eff.weights[k] * (s?.breakdown?.[k] ?? 0)) / wsum }));
      const scoreBar = el('div', { class: 'score-bar', title: segs.map((x) => `${criteria[x.k]?.label || x.k}: ${fmt(x.v, 1)}`).join('\n') }, segs.map((x) => el('span', { style: { width: `${Math.max(0, x.v)}%`, background: critColor(x.k) } })));
      const ok = m(r, 'transportOk');
      const fails = s?.hardFails || [];
      const open = expanded.has(r.id);
      const toggle = () => { if (expanded.has(r.id)) expanded.delete(r.id); else expanded.add(r.id); renderTrade(); };
      const tr = el('tr', { class: `trade-row${r.id === best ? ' best' : ''}${r.id === curId ? ' current' : ''}${fails.length ? ' infeasible' : ''}${open ? ' open' : ''}`, tabindex: 0, role: 'button', 'aria-expanded': open ? 'true' : 'false', title: 'Click for the per-criterion breakdown', onclick: (e) => { if (e.target.closest('a')) return; toggle(); }, onkeydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); toggle(); } } },
        el('td', { class: 'num rank' }, s ? String(s.rank) : DASH),
        el('td', {}, el('div', { class: 'dn' }, el('span', { class: 'caret', 'aria-hidden': 'true' }, open ? '▾' : '▸'), el('a', { href: '#', class: 'preset-link', onclick: (e) => { e.preventDefault(); ctx.loadPreset(r.id); }, title: 'Load this preset into the simulator' }, r.name || r.id),
          critBadge(r.id),
          r.recommended ? el('span', { class: 'badge badge-rec', title: "Team's main design (preset flag), not a result of these weights" }, 'Rec.') : null, r.id === best ? el('span', { class: 'badge badge-best', title: 'Rank 1 under the current weights (hard fails ranked last)' }, 'Best') : null,
          fails.length ? el('span', { class: 'badge badge-fail', title: fails.map((f) => `${f.id}: ${f.text}`).join('\n') }, `${fails.length} hard fail${fails.length > 1 ? 's' : ''}`) : null,
          r.mock && mixed ? el('span', { class: 'badge' }, 'mock') : null)),
        hl('mtow', m(r, 'mtow'), 2), hl('missionEnergyWh', m(r, 'missionEnergyWh'), 1),
        hl('hoverPowerW', m(r, 'hoverPowerW'), 0), hl('cruisePowerW', m(r, 'cruisePowerW'), 0),
        hl('enduranceMin', m(r, 'enduranceMin'), 0), hl('transitionEnergyWh', m(r, 'transitionEnergyWh'), 2),
        hl('peakPowerW', m(r, 'peakPowerW'), 0), hl('gustHoldErrM', m(r, 'gustHoldErrM'), 2),
        el('td', { class: 'num', title: `complexity index ${fmt(m(r, 'complexityIndex'), 2)} (motors + 1.5·tilts + 0.25·surface servos)` }, `${m(r, 'motorCount') ?? '?'}M + ${m(r, 'servoCount') ?? '?'}S`),
        el('td', { class: 'center' }, ok == null ? DASH : el('span', { class: `pill ${ok ? 'pass' : 'fail'}` }, ok ? 'fits' : 'no')),
        el('td', { class: 'score' }, el('div', { class: 'score-cell' }, el('b', {}, s ? fmt(s.score, 0) : DASH), scoreBar)));
      rows.push(tr);
      if (open) rows.push(breakdownRow(r, s, eff, NCOL));
    }
    const errs = data.results.filter((r) => r && r.error);
    // (replaceChildren would turn null into the text "null": filter the optional notes)
    tradeTable.replaceChildren(...[el('table', { class: 'data-table trade-table' },
      el('thead', {}, el('tr', {}, col('#', 'Rank (feasible designs first)', 'num'), col('Design', '', ''), col('MTOW kg'), col('Mission Wh', "Reference-mission energy: take-off and climb to 30 m, holds, both transitions, 45 min cruise at the design speed, landing. The efficiency profile's main criterion (VTOL segments flown in the full study, estimated in the quick study)."), col('Hover W', 'Electrical hover power'), col('Cruise W', 'Electrical power in level flight at the design cruise speed (not at V_be)'),
        col('Endur. min', 'Cruise endurance at the design cruise speed (SKY3-001 definition)'), col('Trans. Wh', 'Front + back transition energy (flown in the full study, else estimated from the power curve)'), col('Peak W', 'Peak bus power in the flown mission'), col('Gust m', 'Hover gust hold (scored): the controller\'s max hold error on its own navigation estimate, worse of side / head-on, mean over the gust seeds. The true drift incl. the GNSS/EKF error (graded by SKY3-009b) is in the row breakdown.'),
        col('Actuators', 'Motors + servos'), col('Transport', 'SKY3-014', 'center'), col('Score', 'Weighted score 0–100 (hard fails keep their score but rank last)', 'score'))),
      el('tbody', {}, rows)),
    errs.length ? el('p', { class: 'muted small' }, `Errors: ${errs.map((e) => `${e.id}: ${String(e.error).split('\n')[0]}`).join('; ')}`) : null,
    data.partial ? el('p', { class: 'muted small' }, 'Partial results; still evaluating…') : null,
    !data.full ? el('p', { class: 'muted small' }, 'Quick study: transition energy, peak power and gust hold need the full study (flown missions).')
      : el('p', { class: 'muted small' }, `Gust hold (controller error, worse direction): ${data.gustSeeds === 4 ? 'mean of 4 turbulence seeds (0, 5, 9, 13) per direction; SKY3-009b grades the worst true run' : 'one turbulence seed per direction (a single draw: use "gust seeds: 4" for the 4-seed mean the trade study scores)'}.`)].filter(Boolean));
  }

  // ---------------------------------------------------------------- requirements
  function refreshRequirements() {
    if (!reqFn) return;
    const model = ctx.getModel();
    if (!model) return;
    const d = designData();
    // Forward EVERY metric the design analysis produced (twBalanced, windOk, cruiseV, cell currents, endurance
    // corners …): requirements.checkRequirements grades SKY3-001/008/009a with them, and silently dropped keys
    // used to give e.g. a SKY3-008 "pass" that ignored the moment-balanced T/W.
    const metrics = {};
    if (d) {
      for (const [k, v] of Object.entries(d.metrics || {})) if (v != null) metrics[k] = v;
      if (Number.isFinite(d.endurance?.cruiseMinutes) && !Number.isFinite(metrics.enduranceMin)) metrics.enduranceMin = d.endurance.cruiseMinutes;
      if (d.tw) for (const k of ['tw', 'twHot', 'twCold', 'twBalanced']) if (d.tw[k] != null && !Number.isFinite(metrics[k])) metrics[k] = d.tw[k];
    }
    // trade-study metrics of the same, unmodified preset: flown-mission results always (they do not depend on
    // the design tab), everything else only when the study was run for the current environment
    const tr = trade.data?.results?.find((r) => r && r.id === ctx.currentPresetId());
    if (tr && ctx.isUnmodifiedPreset && ctx.isUnmodifiedPreset()) {
      const fresh = trade.data.key === tradeKey(false) || trade.data.key === tradeKey(true);
      const missionKeys = ['gustHoldErrM', 'gustHoldMaxM', 'gustHoldTrueErrM', 'gustHoldCtrlMaxM', 'gustHoldSideM', 'gustHoldHeadM', 'gustHoldSideMaxM', 'gustHoldHeadMaxM', 'gustSeeds', 'gustHoldRmsM', 'gustOk', 'missionOk', 'touchdownVz', 'maxNz', 'minNz', 'maxLoadG', 'maxNzWithGround', 'missionEnergyWh', 'batteryMarginPct', 'transitionEnergyFlownWh', 'peakPowerW'];
      for (const [k, v] of Object.entries(tr.metrics || {})) {
        if (v == null) continue;
        if (missionKeys.includes(k) || (fresh && metrics[k] == null)) metrics[k] = v;
      }
    }
    const ms = ctx.getMissions() || {};
    const gs = ms['hover-gust']?.summary;
    if (gs && gs.gustHold) { metrics.gustHoldErrM = Number.isFinite(gs.gustHold.ctrlMaxM) ? gs.gustHold.ctrlMaxM : gs.gustHold.maxM; metrics.gustHoldMaxM = gs.gustHold.maxM; metrics.gustOk = !gs.crashed; }
    const mission = ms['transition-test']?.summary || null;
    let list = [];
    try { list = reqFn(model, metrics, mission); } catch (e) { list = [{ id: 'error', title: 'Requirement check failed', status: 'fail', value: String(e.message || e), target: '', note: '' }]; }
    const counts = { pass: 0, warn: 0, fail: 0, 'n/a': 0 };
    for (const r of list) counts[r.status] = (counts[r.status] || 0) + 1;
    reqSummary.replaceChildren(...['pass', 'warn', 'fail', 'n/a'].map((k) => el('span', { class: `pill ${k === 'n/a' ? 'na' : k}` }, `${counts[k] || 0} ${k}`)));
    reqTable.replaceChildren(el('table', { class: 'data-table req-table' },
      el('thead', {}, el('tr', {}, el('th', {}, 'ID'), el('th', {}, 'Requirement'), el('th', { class: 'center' }, 'Status'), el('th', {}, 'Value'), el('th', {}, 'Target'), el('th', {}, 'Basis / note'))),
      el('tbody', {}, list.map((r) => el('tr', { class: `st-${r.status === 'n/a' ? 'na' : r.status}` },
        el('td', { class: 'mono' }, r.id), el('td', {}, r.title), el('td', { class: 'center' }, el('span', { class: `pill ${r.status === 'n/a' ? 'na' : r.status}` }, r.status)),
        el('td', { class: 'mono' }, r.value ?? ''), el('td', { class: 'muted' }, r.target ?? ''), el('td', { class: 'muted small' }, r.note ?? ''))))),
    el('p', { class: 'muted small' }, `Mission evidence: ${mission ? `transition test flown${mission.mock ? ' (mock simulator)' : ''}` : 'none (fly the transition test in the simulator tab)'} · ${gs ? 'hover-gust test flown' : 'no hover-gust test yet'}.`));
  }

  return {
    /** Compare set: 'configs' | 'placements' | 'all' (the placement panel's "Compare placements"). */
    setDesignSet(id) { setDesignSet(id); },
    get designSet() { return designSet; },
    show() {
      visible = true;
      runDesign(false);
      drawPower(); drawCorridor(); renderTrade(); refreshRequirements();
      // first visit (or design/environment changed since the cached study): run the quick static study in the worker
      if (!trade.running && !(trade.data && (trade.data.key === tradeKey(false) || trade.data.key === tradeKey(true)))) runTrade(false);
      requestAnimationFrame(() => { pcChart.resize(); corChart.resize(); });
    },
    hide() { visible = false; },
    /** Design / environment changed: recompute when visible (debounced). */
    invalidate() {
      if (!visible) return;
      clearTimeout(timer);
      timer = setTimeout(() => runDesign(false), 500);
      refreshRequirements();
    },
    missionsChanged() { if (visible) { drawPower(); drawCorridor(); refreshRequirements(); } },
    resize() { if (visible) { pcChart.resize(); corChart.resize(); } },
    get visible() { return visible; },
    /** 'worker' when the analysis runs in a Web Worker, 'inline' on the main-thread fallback. */
    get mode() { return designCh.inline || tradeCh.inline ? 'inline' : 'worker'; },
  };
}

export { phaseColor, escapeHtml, humanizeKey };
