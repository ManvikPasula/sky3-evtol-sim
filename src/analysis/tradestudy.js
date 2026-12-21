// Configuration trade study: evaluate every preset with the same physics, missions and environment,
// then score with user-adjustable weights. Metric normalisation is relative across the evaluated set
// (best = 1, worst = 0 per criterion), so scores answer "which design is best for THESE priorities".

import { G0 } from '../core/math.js';
import { buildVehicle } from '../vehicle/builder.js';
import { runMission } from '../sim/simulator.js';
import { makeTrimContext, trimHover } from './trim.js';
import { powerCurve, enduranceEstimate, staticThrustToWeight } from './performance.js';

export const DEFAULT_WEIGHTS = {
  endurance: 0.30, hoverPower: 0.10, transitionEnergy: 0.10, gustHold: 0.15, complexity: 0.15, mass: 0.10, transport: 0.10,
};

export const CRITERIA = {
  endurance: { label: 'Cruise endurance', key: 'enduranceMin', better: 'high', unit: 'min' },
  hoverPower: { label: 'Hover power', key: 'hoverPowerW', better: 'low', unit: 'W' },
  transitionEnergy: { label: 'Transition energy (both ways)', key: 'transitionEnergyWh', better: 'low', unit: 'Wh' },
  gustHold: { label: 'Hover gust hold (max error)', key: 'gustHoldErrM', better: 'low', unit: 'm' },
  complexity: { label: 'Mechanical complexity', key: 'complexityIndex', better: 'low', unit: '' },
  mass: { label: 'Takeoff mass', key: 'mtow', better: 'low', unit: 'kg' },
  transport: { label: 'Sedan-trunk transport', key: 'transportScore', better: 'high', unit: '' },
};

/** Complexity index: motors + 1.5 per tilt mechanism (+0.5 per heavy wing pivot) + 0.25 per surface servo. */
export function complexityIndex(model) {
  const tilts = model.servos.filter((s) => s.kind === 'tilt');
  const wingPivots = model.surfaces.filter((s) => s.tiltServo >= 0).map((s) => s.tiltServo);
  const heavy = new Set(wingPivots).size;
  const surf = model.servos.filter((s) => s.kind === 'surface').length;
  return model.rotors.length + 1.5 * tilts.length + 0.5 * heavy + 0.25 * surf;
}

/**
 * Evaluate one preset. opts: { env, missions: true|false, gust: true|false, vMax, step, cruiseV, onProgress }
 */
export function evaluatePreset(params, env = {}, opts = {}) {
  const model = buildVehicle(params);
  const ctx = makeTrimContext(model, env);
  const hover = trimHover(ctx);
  const pc = powerCurve(model, env, { vMax: opts.vMax ?? 28, step: opts.step ?? 1, ctx });
  const tw = staticThrustToWeight(model, env, { ctx });
  const metrics = {
    mtow: model.mass,
    emptyMass: model.mass - (params.mass?.payload ?? 0),
    hoverPowerW: hover.feasible ? hover.Pbus : pc.pHover,
    vBestEndurance: pc.vBestEndurance, vBestRange: pc.vBestRange, vStall: pc.vStall,
    cruisePowerW: pc.pAtVbe,
    tw: tw.tw,
    motorCount: model.rotors.length,
    servoCount: model.servos.length,
    tiltCount: model.servos.filter((s) => s.kind === 'tilt').length,
    actuatorCount: model.rotors.length + model.servos.length,
    complexityIndex: complexityIndex(model),
    transportOk: model.derived?.transport?.ok ?? null,
    transportScore: model.derived?.transport?.ok ? 1 : 0,
    staticMargin: model.derived?.staticMargin ?? model.derived?.staticMarginEst ?? null,
    usableWh: ctx.battery?.usableWh ?? null,
  };
  let mission = null, gust = null;
  if (opts.missions !== false) {
    const r = runMission(model, { env, missionType: 'transition-test', missionOpts: { cruiseSpeed: opts.cruiseV ?? model.control?.cruiseSpeed ?? pc.vBestEndurance ?? 18, cruiseTime: opts.cruiseTime ?? 30 }, maxTime: 300 });
    mission = r.summary;
    metrics.missionOk = !r.summary.crashed && r.summary.finished;
    metrics.transitionEnergyWh = (r.summary.front?.energyWh ?? NaN) + (r.summary.back?.energyWh ?? NaN);
    metrics.frontEnergyWh = r.summary.front?.energyWh ?? null;
    metrics.backEnergyWh = r.summary.back?.energyWh ?? null;
    metrics.frontDuration = r.summary.front?.duration ?? null;
    metrics.frontAltLoss = r.summary.front?.altLoss ?? null;
    metrics.peakPowerW = Math.max(...r.summary.phases.map((p) => p.peakPowerW));
    metrics.touchdownVz = r.summary.touchdownVz;
    metrics.maxNz = r.summary.maxNz;
  }
  if (opts.gust !== false) {
    const genv = { ...env, wind: { meanSpeed: opts.gustWind ?? 6.5, meanDirDeg: 90, turbulence: 'auto', gusts: [{ tStart: 25, duration: 3, amplitude: opts.gustAmp ?? 3.5, dirDeg: 90 }], seed: 3 } };
    const r = runMission(model, { env: genv, missionType: 'hover-gust', missionOpts: { hoverTime: 40 }, maxTime: 120 });
    gust = r.summary;
    metrics.gustHoldErrM = r.summary.gustHold ? r.summary.gustHold.maxM : null;
    metrics.gustHoldRmsM = r.summary.gustHold ? r.summary.gustHold.rmsM : null;
    metrics.gustOk = !r.summary.crashed;
  }
  const est = enduranceEstimate(model, env, { cruiseV: pc.vBestEndurance ?? 17, transitionEnergyWh: Number.isFinite(metrics.transitionEnergyWh) ? metrics.transitionEnergyWh : 0, ctx, pHover: metrics.hoverPowerW, pCruise: pc.pAtVbe ?? undefined });
  metrics.enduranceMin = est.cruiseMinutes;
  metrics.rangeKm = est.rangeKm;
  return { id: params.id, name: params.name, config: params.config, recommended: !!params.recommended, metrics, powerCurve: pc, mission, gust, endurance: est };
}

export function evaluateAll(presetParamsList, env = {}, opts = {}) {
  return presetParamsList.map((p, i) => {
    if (opts.onProgress) opts.onProgress(i, presetParamsList.length, p.id);
    try {
      return evaluatePreset(p, env, opts);
    } catch (e) {
      return { id: p.id, name: p.name, error: String(e && e.stack || e), metrics: {} };
    }
  });
}

export function scoreDesigns(results, weights = DEFAULT_WEIGHTS) {
  const valid = results.filter((r) => r && r.metrics && !r.error);
  const wsum = Object.values(weights).reduce((a, b) => a + Math.max(0, b), 0) || 1;
  const ranges = {};
  for (const [c, def] of Object.entries(CRITERIA)) {
    const vals = valid.map((r) => r.metrics[def.key]).filter((x) => Number.isFinite(x));
    ranges[c] = vals.length ? [Math.min(...vals), Math.max(...vals)] : [0, 0];
  }
  const scored = valid.map((r) => {
    const breakdown = {};
    let s = 0;
    for (const [c, def] of Object.entries(CRITERIA)) {
      const x = r.metrics[def.key];
      const [lo, hi] = ranges[c];
      let n;
      if (!Number.isFinite(x)) n = 0;
      else if (hi - lo < 1e-9) n = 1;
      else n = def.better === 'high' ? (x - lo) / (hi - lo) : (hi - x) / (hi - lo);
      // hard penalties: failed missions / requirements
      if (c === 'endurance' && Number.isFinite(x) && x < 45) n *= 0.5;
      breakdown[c] = n;
      s += Math.max(0, weights[c] ?? 0) * n;
    }
    if (r.metrics.missionOk === false) s *= 0.5;
    if (r.metrics.gustOk === false) s *= 0.7;
    if (Number.isFinite(r.metrics.tw) && r.metrics.tw < 1.8) s *= 0.85;
    return { id: r.id, name: r.name, score: (100 * s) / wsum, breakdown };
  });
  scored.sort((a, b) => b.score - a.score);
  scored.forEach((x, i) => (x.rank = i + 1));
  return scored;
}

export { G0 };
