// Configuration trade study for every preset: same physics, missions and environment for all designs.
//
//   node scripts/trade-study.js [--quick] [--out docs/trade-study] [--presets all|id1,id2,...] [--workers N]
//                               [--samples N] [--temp C] [--gust-seeds 0,5,9,13] [--conversion-cruise-s S] [--no-write]
//                               [--allow-stale-validation] [--spot-checks id1,id2|none]
//
//   full (default) flies, per preset, the transition-test mission (take-off 30 m → hover → front transition →
//                  30 s cruise → back transition → hover → land; flown segment energies feed the reference-mission
//                  energy) and the hover-gust mission from the side (90°) and head-on (0°) — the scenarios of
//                  scripts/validate.js 'gust' / 'gust0' — for each turbulence seed offset of --gust-seeds (default
//                  0,5,9,13 = validate.js --seeds: the gust criterion is the seed mean, SKY3-009b grades the worst
//                  run). ≈ 30–50 s per preset; presets run in worker threads. Designs whose design-speed optimum is
//                  a genuine partial conversion (Osprey) also fly the conversion-cruise FLOWN CHECK: the transition-test
//                  mission with the full 45 min cruise in airplane mode and with control.cruiseTiltDeg (≈ 2 × 3 min;
//                  --conversion-cruise-s S flies an S-second cruise instead, ≥ 60, for quick iterations).
//   --spot-checks  designs whose reference-mission energy is checked against a complete FLOWN 45-min transition-test
//                  mission (default tilt-2p2,quadplane,tailsitter-quad; 'none' skips; full mode only; ≈ 3–4 min per design).
//   --quick        trim-only metrics (power curve, endurance incl. the cold corner with pack self-heating,
//                  T/W, steady 10 m/s wind margin, estimated transition / mission energy). ≈ 1 s per preset.
//
// Writes <out>/results.json (all numbers) and <out>/results.md: metrics table, reference-mission energy by
// segment, UNSCORED hover / transition exposure (mission energy vs extra hover minutes and transition pairs, with
// break-even points between the lowest-energy designs), UNSCORED conversion-cruise variant (tilting designs: airplane
// mode vs the cheapest partially converted / re-trimmed configuration at 14–22 m/s, the term-by-term power audit
// behind it and the mission energy it would give; performance.conversionCruiseStudy + tradestudy.conversionCruiseVariant;
// ≈ 0.3–0.7 s per tilting preset, in both modes), UNSCORED prop-pitch matching check (tradestudy.propMatchingCheck: mission
// energy / cruise / hover power / T/W with only the thrust props' pitch changed, every design, ≈ 0.6 s), endurance / cold corner with the pack-cooling (hA) sensitivity and
// its justification, SKY3 requirement compliance matrix (src/analysis/requirements.js), hard failures, scores and
// ranks under every weight profile (src/analysis/tradestudy.js WEIGHT_PROFILES), rank robustness (Monte-Carlo over
// weights), sensitivity of the efficiency ranking to physical assumptions, the closed-loop validation sweep
// (docs/validation/robustness-seeds.json, written by scripts/validate.js --seeds: its wind-transition pass fraction,
// counted by lead decision D-G1 with a strict both-ways check, is
// the robustness-profile criterion transitionRobustness when the file covers every design, otherwise it is omitted
// for all designs; a sweep whose recorded code hash differs from the current code — or that has none — is STALE and not
// scored unless --allow-stale-validation), and a short factual summary. results.json meta.provenance / the results.md
// header carry git commit, code hash (import closure of this script), node, command line, dt, controller rate and seeds.
// The method (normalisations, hard-fail policy, sampling) is documented in the header of tradestudy.js.

import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { PRESETS, PRESET_IDS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { checkRequirements } from '../src/analysis/requirements.js';
import { coldEnduranceStudy, packThermalModel, conversionCruiseStudy, missionEnergy } from '../src/analysis/performance.js';
import * as BATTERY from '../src/physics/battery.js';
import {
  evaluatePreset, scoreDesigns, rankRobustness, sensitivityStudy, hardFailures, efficiencyAttribution, efficiencyExposure, windTransitionRobustness, conversionCruiseVariant, propMatchingCheck,
  conversionFlightApplies, flyConversionCruise,
  WEIGHT_PROFILES, CRITERIA, REQ, REFERENCE_MISSION, SENSITIVITY_CASES, GUST_SEEDS, CONVERSION_FLOWN_CRUISE_S, MISSION_SENSORS,
} from '../src/analysis/tradestudy.js';
import { SIM_DEFAULTS, runMission, scoreRun } from '../src/sim/simulator.js';
import { provenance, provenanceLine, checkStale } from './validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

// ------------------------------------------------------------------------------------------------ slimming
// Results cross the worker boundary and go to results.json: keep plain, bounded data only.
const plain = (x) => JSON.parse(JSON.stringify(x ?? null, (k, v) => {
  if (ArrayBuffer.isView(v)) return undefined;
  if (typeof v === 'number' && !Number.isFinite(v)) return null;
  if (Array.isArray(v) && v.length > 400) return undefined;
  return v;
}));
const pick = (o, keys) => (o ? Object.fromEntries(keys.filter((k) => o[k] !== undefined).map((k) => [k, o[k]])) : null);
const THERMAL_KEYS = ['feasible', 'reason', 'cruiseMinutes', 'totalMinutes', 'rangeKm', 'ambientC', 'packTempStartC', 'packTempLandC', 'packTempEndC', 'packTempMaxC', 'packTempMinC', 'socEnd', 'socCut', 'hoverPowerW', 'cruisePowerW'];

export function slimResult(r, requirements, extras = {}) {
  if (r.error) return { id: r.id, name: r.name, error: r.error, metrics: {} };
  const pc = r.powerCurve || {};
  const ms = r.mission;
  return plain({
    id: r.id, name: r.name, config: r.config, recommended: r.recommended, quick: r.quick, ms: r.ms,
    metrics: r.metrics,
    basis: r.basis,
    missionEnergy: pick(r.missionEnergy, ['totalWh', 'cruiseWh', 'vtolWh', 'cruiseV', 'cruiseMin', 'segments', 'source', 'flownUsed', 'cruiseWhPerKm', 'availableWh', 'batteryMarginPct', 'missing']),
    powerCurve: {
      ...pick(pc, ['cruiseV', 'pHover', 'pCruise', 'vStall', 'vStallAero', 'vMinPower', 'pMinPower', 'vBestEndurance', 'pAtVbe', 'vBestRange', 'vMaxFw', 'vBestEnduranceConstrained', 'pAtVbeConstrained', 'vBestRangeConstrained', 'cruiseBest', 'polar']),
      points: (pc.points || []).map((p) => pick(p, ['V', 'feasible', 'Pbus', 'pFw', 'mode', 'tiltDeg', 'chi', 'extra'])),
    },
    coldStudy: r.coldStudy && {
      tempC: r.coldStudy.tempC, prewarmC: r.coldStudy.prewarmC, thermal: r.coldStudy.thermal,
      soaked: pick(r.coldStudy.soaked, THERMAL_KEYS), prewarmed: pick(r.coldStudy.prewarmed, THERMAL_KEYS),
      isothermal: pick(r.coldStudy.isothermal, ['feasible', 'cruiseMinutes', 'totalMinutes', 'usableWh', 'availableWh']),
    },
    hotThermal: pick(r.hotThermal, THERMAL_KEYS),
    hoverEff: r.hoverEff,
    windHover: r.windHover && {
      ok: r.windHover.ok, allDirOk: r.windHover.allDirOk, worstMargin: r.windHover.worstMargin, bestMargin: r.windHover.bestMargin,
      head: pick(r.windHover.head, ['feasible', 'thrustMargin', 'face', 'theta', 'thetaDeg', 'Pbus']),
      side: pick(r.windHover.side, ['feasible', 'thrustMargin', 'face', 'theta', 'thetaDeg', 'Pbus']),
    },
    mission: ms && {
      finished: ms.finished, crashed: ms.crashed, crashReason: ms.crashReason, simTime: ms.simTime, totalWh: ms.totalWh,
      front: ms.front, back: ms.back, touchdownVz: ms.touchdownVz, maxNzAir: ms.maxNzAir, minNzAir: ms.minNzAir, maxLoadG: ms.maxLoadG,
      hoverSteadyPowerW: ms.hoverSteadyPowerW, cruiseSteadyPowerW: ms.cruiseSteadyPowerW, cruiseSpeedMargin: ms.cruiseSpeedMargin,
      phases: (ms.phases || []).map((p) => pick(p, ['name', 'duration', 'energyWh', 'avgPowerW', 'peakPowerW', 'altStart', 'altEnd'])),
    },
    gust: { side: r.gust ? { crashed: r.gust.crashed, ...r.gust.gustHold } : null, head: r.gustHead ? { crashed: r.gustHead.crashed, ...r.gustHead.gustHold } : null, runs: r.gustRuns ?? null },
    requirements,
    coldSensitivity: extras.coldSensitivity ?? null,
    conversionCruise: slimConversion(extras.conversionCruise),
    conversionFlown: extras.conversionFlown ?? null,
    propMatch: extras.propMatch ?? null,
    spotCheck: extras.spotCheck ?? null,
  });
}

/** conversionCruiseStudy result for results.json: the term-by-term breakdown (fw / conv / delta) only in `design` (the
 *  design-speed row, which the report renders); scalar columns for every speed in `rows` and in `best`. */
export function slimConversion(cc) {
  if (!cc) return null;
  const scalar = (r) => (r ? Object.fromEntries(Object.entries(r).filter(([k]) => !['fw', 'conv', 'delta'].includes(k))) : null);
  return { ...cc, rows: (cc.rows || []).map(scalar), design: cc.design ?? null, best: scalar(cc.best) };
}

/** Pack cooling factors for the cold-corner sensitivity: model default, half (pack enclosed in the fuselage), quarter. */
export const HA_FACTORS = [1, 0.5, 0.25];

/**
 * Cold-corner endurance (cold-soaked / pre-warmed pack, self-heating) for the pack's convective conductance
 * hA × HA_FACTORS, with the same powers and transition energy as the evaluated cold study. The SKY3-008 cold
 * verdict depends on this poorly known parameter (bare-pack convection vs a pack enclosed in the fuselage).
 */
export function coldPackSensitivity(model, r, env = {}) {
  const cs = r.coldStudy;
  if (!cs || !model.battery || !cs.soaked) return null;
  const th = packThermalModel(model.battery);
  const areaM2 = typeof BATTERY.packThermal === 'function' ? BATTERY.packThermal(model.battery).areaM2 : null;
  const m = r.metrics, ph = cs.soaked.hoverPowerW, pcr = cs.soaked.cruisePowerW;
  const eTr = Number.isFinite(m.transitionEnergyWh) && m.hoverPowerW > 0 && Number.isFinite(ph) ? (m.transitionEnergyWh * ph) / m.hoverPowerW : (m.transitionEnergyWh ?? 0);
  const v = (e) => (e && e.feasible ? e.cruiseMinutes : 0);
  return {
    source: th.source, heatCapJK: th.heatCapJK, hAWK: th.hAWK, areaM2, hWm2K: areaM2 > 0 ? th.hAWK / areaM2 : null,
    cases: HA_FACTORS.map((k) => {
      const c = coldEnduranceStudy(model, env, { tempC: cs.tempC, prewarmC: cs.prewarmC, cruiseV: m.cruiseV, pHover: ph, pCruise: pcr, transitionEnergyWh: eTr, thermal: { heatCapJK: th.heatCapJK, hAWK: th.hAWK * k } });
      return { hAFactor: k, hAWK: th.hAWK * k, soakedMin: v(c.soaked), prewarmedMin: v(c.prewarmed), soakedLandC: c.soaked.packTempLandC, prewarmedLandC: c.prewarmed.packTempLandC };
    }),
  };
}

/** Designs whose reference-mission energy is checked against a complete flown 45-min mission in every full run (audit G12). */
export const SPOT_CHECK_DEFAULT = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];

/**
 * FLOWN 45-min spot check of the reference-mission energy (audit response G12; replaces the dated FLOWN_SPOT_CHECKS record):
 * the transition-test mission with the full REFERENCE_MISSION cruise (2700 s) at the design speed, the study's sensors
 * (MISSION_SENSORS: realistic, no pitot scale error), seed 0, airplane mode. Flown Wh = the flown take-off, holds (scaled to
 * the reference 4 s), transitions and landing (performance.missionEnergy with the flown summary) + the flown cruise energy
 * (extended or trimmed to the reference cruise time at the flown steady power: a few seconds). studyWh = this run's
 * reference-mission energy (flown VTOL segments of the 30 s-cruise mission + trimmed cruise power × 45 min).
 * ≈ 3–4 min per design.
 */
function flySpotCheck(params, env, r) {
  const V = r.metrics.cruiseV, tReq = REFERENCE_MISSION.cruiseMin * 60;
  const model = buildVehicle(params);
  const { summary: s } = runMission(model, { env, missionType: 'transition-test', sensors: { ...MISSION_SENSORS }, missionOpts: { cruiseSpeed: V, cruiseTime: tReq }, maxTime: tReq + 400 });
  const aborts = (s.events || []).filter((e) => /abort/.test(e.type)).map((e) => `${e.type}${e.reason ? `(${e.reason})` : ''}`);
  const ok = !!(s.finished && !s.crashed && s.front && s.back && !aborts.length);
  const crs = (s.phases || []).filter((x) => x.name === 'cruise');
  const crWh = crs.reduce((a, x) => a + x.energyWh, 0), crS = crs.reduce((a, x) => a + x.duration, 0);
  const pc = s.cruiseSteadyPowerW;
  let flownWh = null;
  if (ok && Number.isFinite(pc) && crS > 0) {
    const me = missionEnergy(model, { pHover: r.metrics.hoverPowerW, pCruise: pc, cruiseV: V, hoverEff: r.hoverEff ?? null, flown: s });
    const other = me.segments.filter((x) => x.id !== 'cruise');
    if (other.every((x) => Number.isFinite(x.wh))) flownWh = other.reduce((a, x) => a + x.wh, 0) + crWh + (pc * (tReq - crS)) / 3600;
  }
  const studyWh = r.metrics.missionEnergyWh;
  const fin = (x) => (Number.isFinite(x) ? x : null);
  return {
    sensors: 'trade', seed: 0, cruiseV: V, ok, status: s.resultStatus?.status ?? null, statusReasons: s.resultStatus?.reasons ?? null, finished: !!s.finished, crashed: !!s.crashed, aborts,
    cruiseS: fin(crS), cruiseWh: fin(crWh), cruiseSteadyPowerW: fin(pc), trimCruisePowerW: fin(r.metrics.cruisePowerW),
    flownWh: fin(flownWh), studyWh: fin(studyWh), studySource: r.metrics.missionEnergySource ?? null,
    diffPct: Number.isFinite(flownWh) && studyWh > 0 ? (100 * (flownWh - studyWh)) / studyWh : null,
    simTimeS: fin(s.simTime), totalWh: fin(s.totalWh),
  };
}

function evaluateOne(id, quick, env, gustSeeds = GUST_SEEDS, conversionCruiseS = CONVERSION_FLOWN_CRUISE_S, spotIds = []) {
  const t0 = Date.now();
  try {
    const params = getPreset(id);
    const r = evaluatePreset(params, env, { quick, cache: false, gustSeeds });
    const model = buildVehicle(params);
    const reqs = checkRequirements(model, r.metrics, r.mission);
    // unscored conversion-cruise audit (tilting designs; ≈ 0.3–0.7 s): a failure here must not lose the design
    let conversionCruise = null;
    try { conversionCruise = conversionCruiseStudy(model, env); } catch (e) { conversionCruise = { applicable: false, reason: `error: ${String((e && e.message) || e)}`, rows: [] }; }
    // unscored prop-pitch matching check (every design with airplane-mode thrust props; ≈ 0.6 s): same failure policy
    let propMatch = null;
    try { propMatch = propMatchingCheck(params, env, { cruiseV: r.metrics.cruiseV, missionSegments: r.basis?.missionSegments }); } catch (e) { propMatch = { error: String((e && e.message) || e), rows: [] }; }
    // unscored FLOWN check of the conversion-cruise variant (full study; designs whose design-speed optimum is a genuine
    // partial conversion, tradestudy.conversionFlightApplies): airplane mode and control.cruiseTiltDeg, ≈ 2 × 8 s
    let conversionFlown = null;
    if (!quick && conversionFlightApplies(conversionCruise, model.vtolType)) {
      try {
        conversionFlown = flyConversionCruise(params, env, { tiltDeg: conversionCruise.design.shortOfCruiseDeg, cruiseV: r.metrics.cruiseV, pHover: r.metrics.hoverPowerW, hoverEff: r.hoverEff, cruiseTime: conversionCruiseS });
      } catch (e) { conversionFlown = { error: String((e && e.message) || e) }; }
    }
    let spotCheck = null;
    if (!quick && spotIds.includes(id)) {
      try { spotCheck = flySpotCheck(params, env, r); } catch (e) { spotCheck = { error: String((e && e.message) || e) }; }
    }
    const out = slimResult(r, reqs, { coldSensitivity: coldPackSensitivity(model, r, env), conversionCruise, propMatch, conversionFlown, spotCheck });
    out.wallS = (Date.now() - t0) / 1000;
    return out;
  } catch (e) {
    return { id, name: id, error: String((e && e.stack) || e), metrics: {}, wallS: (Date.now() - t0) / 1000 };
  }
}

// ------------------------------------------------------------------------------------------------ worker side
if (!isMainThread && workerData && workerData.tradeStudyWorker) {
  parentPort.on('message', (job) => {
    if (job === null) process.exit(0);
    parentPort.postMessage(evaluateOne(job.id, job.quick, job.env, job.gustSeeds, job.conversionCruiseS, job.spotIds || []));
  });
}

// ------------------------------------------------------------------------------------------------ main side
async function runAll(ids, quick, env, nWorkers, log, gustSeeds = GUST_SEEDS, conversionCruiseS = CONVERSION_FLOWN_CRUISE_S, spotIds = []) {
  if (nWorkers <= 1) return ids.map((id) => { const r = evaluateOne(id, quick, env, gustSeeds, conversionCruiseS, spotIds); log(r); return r; });
  return new Promise((resolve, reject) => {
    const results = new Array(ids.length);
    let next = 0, done = 0;
    const workers = [];
    const feed = (w) => {
      if (next >= ids.length) { w.postMessage(null); return; }
      w.idx = next++;
      w.postMessage({ id: ids[w.idx], quick, env, gustSeeds, conversionCruiseS, spotIds });
    };
    for (let k = 0; k < nWorkers; k++) {
      const w = new Worker(fileURLToPath(import.meta.url), { workerData: { tradeStudyWorker: true } });
      w.on('message', (r) => {
        results[w.idx] = r; done++; log(r);
        if (done === ids.length) resolve(results); else feed(w);
      });
      w.on('error', reject);
      workers.push(w);
      feed(w);
    }
  });
}

// ------------------------------------------------------------------------------------------------ formatting
const f = (x, d = 0) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(d));
const sgn = (x, d = 0) => (x == null || !Number.isFinite(x) ? '—' : `${x < 0 ? '−' : '+'}${Math.abs(x).toFixed(d)}`);
const p2 = (x) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(2));
// minutes: one decimal, two when the rounded value would hide that x is below the 45 min requirement
const fm = (x) => (x == null || !Number.isFinite(x) ? '—' : x < REQ.enduranceMin && x.toFixed(1) === REQ.enduranceMin.toFixed(1) ? x.toFixed(2) : x.toFixed(1));
const yn = (x) => (x == null ? '—' : x ? 'yes' : 'no');
const table = (head, rows, align) => {
  const al = align || head.map((_, i) => (i === 0 ? 'l' : 'r'));
  return [
    `| ${head.join(' | ')} |`,
    `|${al.map((a) => (a === 'l' ? ' :--- ' : ' ---: ')).join('|')}|`,
    ...rows.map((r) => `| ${r.map((c) => String(c).replace(/\|/g, '\\|')).join(' | ')} |`),
  ].join('\n');
};
const COLD = String(REQ.coldC).replace('-', '−');
const STATUS = { pass: 'PASS', warn: 'WARN', fail: 'FAIL', 'n/a': 'n/a' };

/** Factual summary sentences (no recommendation). */
export function factualSummary(designs, scores, rob, sens, eff = null, exposure = null, conversion = null) {
  const ok = designs.filter((d) => !d.error);
  const out = [];
  const by = (key, better) => ok.filter((d) => Number.isFinite(d.metrics[key])).sort((a, b) => (better === 'low' ? a.metrics[key] - b.metrics[key] : b.metrics[key] - a.metrics[key]));
  const me = by('missionEnergyWh', 'low');
  if (me.length) {
    const lo = me[0], hi = me[me.length - 1];
    out.push(`Reference-mission energy (${REFERENCE_MISSION.cruiseMin} min cruise at each design's cruise speed + VTOL segments): lowest ${lo.id} ${f(lo.metrics.missionEnergyWh, 0)} Wh, highest ${hi.id} ${f(hi.metrics.missionEnergyWh, 0)} Wh (${sgn(100 * (hi.metrics.missionEnergyWh / lo.metrics.missionEnergyWh - 1), 0)} %). Order: ${me.map((d) => `${d.id} ${f(d.metrics.missionEnergyWh, 0)}`).join(', ')}.`);
    const src = [...new Set(me.map((d) => d.metrics.missionEnergySource))];
    const word = { flown: 'flown', estimate: 'estimated', mixed: 'mixed (flown where the flown segment was usable)' };
    out.push(`Segment energies: ${src.map((x) => word[x] ?? x).join(' / ')} (flown = transition-test mission segments with the cruise extended to ${REFERENCE_MISSION.cruiseMin} min at the trimmed cruise power; estimated = momentum theory and the power curve).`);
  }
  const neg = ok.filter((d) => Number.isFinite(d.metrics.batteryMarginPct) && d.metrics.batteryMarginPct < 0);
  const bm = by('batteryMarginPct', 'high');
  if (bm.length) out.push(`Battery margin over the reference mission (energy above the ${100 * REFERENCE_MISSION.reserveFrac} % reserve / mission energy − 1): ${bm.map((d) => `${d.id} ${sgn(d.metrics.batteryMarginPct, 0)} %`).join(', ')}${neg.length ? `; negative for ${neg.map((d) => d.id).join(', ')}` : '; positive for all'}.`);
  const fails = ok.filter((d) => d.hardFails.length);
  out.push(fails.length
    ? `Hard requirement failures: ${fails.map((d) => `${d.id} (${d.hardFails.map((h) => `${h.id}: ${h.text}`).join('; ')})`).join('; ')}.`
    : 'No design has a hard requirement failure.');
  const tops = Object.entries(scores).map(([k, s]) => `${k} ${s.rank[0]?.id ?? '—'} (${f(s.rank[0]?.score, 1)})`);
  out.push(`Rank 1 per weight profile (hard fails ranked last): ${tops.join(', ')}.`);
  if (eff && !eff.same) out.push(efficiencySentence(eff));
  const xs = exposureSentence(exposure);
  if (xs) out.push(xs);
  const cs = conversionSentence(conversion, designs);
  if (cs) out.push(cs);
  const pms = propMatchSentence(designs);
  if (pms) out.push(pms);
  for (const scId of ['uniform', 'efficiency']) {
    const sc = rob?.schemes.find((s) => s.id === scId);
    if (!sc) continue;
    const pf = Object.entries(sc.modes.rank.pFirst).filter(([, p]) => p >= 0.005).sort((a, b) => b[1] - a[1]);
    out.push(`P(rank 1) with weights ${scId === 'uniform' ? 'uniform on the simplex' : 'sampled around the efficiency profile'} (${rob.samples} samples, hard fails last): ${pf.map(([id, p]) => `${id} ${p.toFixed(2)}`).join(', ') || '—'}.`);
  }
  if (sens) {
    const base = sens.baseline.order[0];
    const chg = sens.cases.filter((c) => c.order[0] !== base);
    out.push(`Efficiency-profile score order (hard fails ignored): ${sens.baseline.order.join(' > ')}. Rank 1 (${base}) unchanged in ${sens.cases.length - chg.length} of ${sens.cases.length} one-at-a-time perturbations${chg.length ? `; changed by ${chg.map((c) => `${c.id} → ${c.order[0]}`).join(', ')}` : ''}; min Kendall τ ${Math.min(...sens.cases.map((c) => c.tau)).toFixed(2)}.`);
  }
  const g = by('gustHoldErrM', 'low');
  const nS = Math.max(0, ...g.map((d) => d.metrics.gustSeeds ?? 0));
  if (g.length) out.push(`Hover gust hold, controller error on its navigation estimate (scored), worse of side / head-on${nS > 1 ? `, mean over ${nS} turbulence seeds` : ''}; true drift incl. GNSS/EKF position error (graded by SKY3-009b: target ${REQ.gustHoldTargetM} m, fail ${REQ.gustHoldFailM} m)${nS > 1 ? ', worst single run' : ''} in brackets: ${g.map((d) => `${d.id} ${f(d.metrics.gustHoldErrM, 2)} m (${f(d.metrics.gustHoldMaxM, 2)})`).join(', ')}.`);
  const wm = by('windMarginWorst', 'high');
  if (wm.length) out.push(`Steady ${REQ.windHoverMs} m/s wind hover thrust margin, worst orientation: ${wm.map((d) => `${d.id} ${p2(d.metrics.windMarginWorst)}`).join(', ')}.`);
  const trr = by('transitionRobustness', 'high');
  if (trr.length) out.push(`Wind-transition pass fraction (closed-loop validation sweep, 6.5 m/s + turbulence from 0° / 90° / 180°, all seeds; scored as transitionRobustness in the robustness profile only): ${trr.map((d) => `${d.id} ${p2(d.metrics.transitionRobustness)}${Array.isArray(d.metrics.transitionRobustnessRuns) ? ` (${d.metrics.transitionRobustnessRuns[0]}/${d.metrics.transitionRobustnessRuns[1]})` : ''}`).join(', ')}.`);
  const coldW = ok.filter((d) => Number.isFinite(d.metrics.enduranceColdWarmMin) && d.metrics.enduranceColdWarmMin < REQ.enduranceMin);
  const coldS = ok.filter((d) => Number.isFinite(d.metrics.enduranceColdMin) && d.metrics.enduranceColdMin < REQ.enduranceMin && !coldW.includes(d));
  out.push(`At ${COLD} °C: below ${REQ.enduranceMin} min even with a pre-warmed pack: ${coldW.map((d) => `${d.id} ${fm(d.metrics.enduranceColdWarmMin)} min`).join(', ') || 'none'}; below ${REQ.enduranceMin} min only when cold-soaked: ${coldS.map((d) => `${d.id} ${fm(d.metrics.enduranceColdMin)} min`).join(', ') || 'none'}.`);
  const flips = ok.filter((d) => d.coldSensitivity && Number.isFinite(d.metrics.enduranceColdWarmMin)).map((d) => {
    const pass = d.coldSensitivity.cases.map((c) => c.prewarmedMin >= REQ.enduranceMin);
    return pass.some((x) => x !== pass[0]) ? d : null;
  }).filter(Boolean);
  if (flips.length) out.push(`The ${COLD} °C pre-warmed verdict (SKY3-008, ${REQ.enduranceMin} min) depends on the pack cooling assumption for ${flips.map((d) => `${d.id} (${d.coldSensitivity.cases.map((c) => `hA ×${c.hAFactor}: ${fm(c.prewarmedMin)} min`).join(', ')})`).join('; ')}.`);
  return out;
}

/** One sentence: the efficiency profile's rank 1 vs the lowest-energy design, in physical terms (efficiencyAttribution). */
export function efficiencySentence(e) {
  const cd = Object.entries(e.contributionDiff).filter(([, v]) => Math.abs(v) >= 0.05).sort((a, b) => b[1] - a[1]).map(([c, v]) => `${c} ${sgn(v, 1)}`).join(', ');
  const be = [];
  if (Number.isFinite(e.breakEvenHoverS)) be.push(`≥ ${f(e.breakEvenHoverS, 0)} s (${f(e.breakEvenHoverS / 60, 1)} min) of extra hover per mission (hover ${f(e.hoverPowerTopW, 0)} vs ${f(e.hoverPowerLowW, 0)} W)`);
  if (Number.isFinite(e.breakEvenTransitionPairs)) be.push(`≥ ${f(e.breakEvenTransitionPairs, 0)} extra transition pairs (${f(e.transitionTopWh, 2)} vs ${f(e.transitionLowWh, 2)} Wh each)`);
  return `The efficiency profile's rank 1 (${e.top}, ${f(e.topScore, 1)}) is not the lowest-energy feasible design: ${e.lowestEnergy} needs ${f(e.missionEnergyLowWh, 1)} Wh for the reference mission vs ${f(e.missionEnergyTopWh, 1)} Wh (${sgn(-e.energyGapPct, 1)} %). Score points ${e.top} minus ${e.lowestEnergy}: ${cd}. ${e.top} would need less energy only with ${be.join(' or ') || 'no realistic change'}.`;
}

/**
 * Justification of the pack cooling assumption behind the −10 °C verdicts (d: a design with coldSensitivity).
 * Ranges: natural convection from a pack in a closed bay ≈ 3–10 W/(m²·K); light ram-air flow through the bay
 * ≈ 10–30 W/(m²·K). The default is reported, not tuned: the verdicts use hA × 1 and the sensitivity table shows the rest.
 */
export function packCoolingNote(d) {
  const c = d?.coldSensitivity;
  if (!c) return '';
  const h = c.hWm2K, A = c.areaM2, tau = c.heatCapJK > 0 && c.hAWK > 0 ? c.heatCapJK / c.hAWK / 60 : null;
  return `**Pack cooling assumption.** The lumped pack model (${c.source}) uses h ≈ ${f(h, 0)} W/(m²·K) on the bare outer surface of the cell block (${d.id}: A ≈ ${f(A, 3)} m², hA ≈ ${f(c.hAWK, 2)} W/K, heat capacity ≈ ${f(c.heatCapJK / 1000, 2)} kJ/K, time constant C/hA ≈ ${f(tau, 0)} min — the same order as the mission, so the assumption matters). Plausible range for a pack inside a fuselage bay: natural convection in still bay air h ≈ 3–10 W/(m²·K) (pack 10–30 K above the bay air; a wrap, foam or a closed bay lowers it), light ram-air flow through the bay (≈ 1–5 m/s over the pack) h ≈ 10–30 W/(m²·K). The default sits in the ventilated range, i.e. on the cold (pessimistic) side for the ${COLD} °C verdict: more cooling keeps the pack colder, its resistance higher and the cutoff earlier. hA ×0.5 (h ≈ ${f(h * 0.5, 1)}) ≈ an enclosed, unventilated bay; ×0.25 (h ≈ ${f(h * 0.25, 1)}) ≈ an insulated pack. For the ${REQ.hotC} °C peak pack temperature the direction reverses (less cooling → hotter pack). The default is not changed to move any verdict: the SKY3-008 grades and hard fails use hA ×1, and the summary names every design whose pre-warmed verdict changes within ×1 … ×0.25. A bay that is sealed for the cold season (or an insulating pack sleeve) is the operational lever; a measured cool-down curve of the real pack in its bay would replace this assumption.`;
}

/** Sentence on the unscored hover / transition exposure (efficiencyExposure): break-evens between the top designs. */
export function exposureSentence(x) {
  if (!x || !x.pairs.length) return null;
  const part = (p) => {
    const h = Number.isFinite(p.breakEvenHoverMin) ? `${f(p.breakEvenHoverMin, 1)} min of extra hover` : 'never on extra hover (it hovers at no lower power)';
    const t = Number.isFinite(p.breakEvenTransitionPairs) ? `${f(p.breakEvenTransitionPairs, 1)} extra transition pairs` : 'never on extra transitions';
    return `${p.high} (${sgn(p.energyGapWh, 1)} Wh) catches up with ${p.low} after ${h} / ${t}`;
  };
  return `Hover / transition exposure (unscored; both are already inside the mission energy): ${x.pairs.map(part).join('; ')}.`;
}

/** Sentence on the unscored prop-pitch matching check: lowest estimated mission energy per design with T/W ≥ REQ.tw. */
export function propMatchSentence(designs) {
  const rows = designs.filter((d) => !d.error && (d.propMatch?.rows || []).length).map((d) => {
    const r0 = d.propMatch.rows.find((x) => x.factor === 1);
    const b = d.propMatch.rows.filter((x) => x.twOk && Number.isFinite(x.missionWhEst)).sort((a, c) => a.missionWhEst - c.missionWhEst)[0];
    return { id: d.id, hf: (d.hardFails || []).length > 0, e0: r0?.missionWhEst, b };
  }).filter((x) => Number.isFinite(x.e0));
  if (!rows.length) return null;
  const txt = rows.map((x) => `${x.id} ${f(x.e0, 0)} → ${x.b ? `${f(x.b.missionWhEst, 0)} Wh (pitch ×${f(x.b.factor, 2)})` : `— (no pitch with T/W ≥ ${REQ.tw})`}`);
  const ord = rows.filter((x) => !x.hf && x.b).sort((a, c) => a.b.missionWhEst - c.b.missionWhEst).map((x) => x.id);
  return `Prop-pitch matching (unscored; only the pitch of the airplane-mode thrust props changed, T/W ≥ ${REQ.tw} kept; first-order mission energy): ${txt.join(', ')}.${ord.length > 1 ? ` Order of the designs without a hard failure at their best such pitch: ${ord.join(' < ')}.` : ''}`;
}

/** Sentence on the unscored conversion-cruise variant (tradestudy.conversionCruiseVariant). */
export function conversionSentence(c, designs = []) {
  // audit F05: the builder attaches every tilting nacelle drag body to its tilt assembly, so the plant already carries the
  // tilted-nacelle drag ('plant'); the legacy "nacelle-corrected" re-trim only applies to hand-built unattached models
  const legacyNac = (id) => designs.find((d) => d.id === id)?.conversionCruise?.nacelleCorrection === true;
  if (!c) return null;
  const byHf = Object.fromEntries(designs.filter((d) => !d.error).map((d) => [d.id, (d.hardFails || []).map((h) => h.id)]));
  // baseline pre-warmed −10 °C endurance per design (read only: c is the study's plain data, never mutated here)
  const coldWarm = Object.fromEntries(designs.filter((d) => !d.error).map((d) => [d.id, d.metrics?.enduranceColdWarmMin ?? null]));
  const gain = c.rows.filter((r) => r.savingW > 0);
  const none = c.rows.filter((r) => r.applicable && !(r.savingW > 0)).map((r) => r.id);
  const na = c.rows.filter((r) => !r.applicable).map((r) => r.id);
  const hfChange = (r) => {
    const gone = (byHf[r.id] || []).filter((h) => !r.variant.hardFails.includes(h));
    const goneN = (byHf[r.id] || []).filter((h) => !r.variantNacelle.hardFails.includes(h));
    if (!gone.length) return '';
    return `; its hard failure ${gone.join(', ')} disappears (${COLD} °C pre-warmed endurance ${fm(coldWarm[r.id])} → ${fm(r.variant.enduranceColdWarmMin)} min${!legacyNac(r.id) ? '' : goneN.length === gone.length ? `, nacelle-corrected ${fm(r.variantNacelle.enduranceColdWarmMin)} min` : ', but not with the nacelle correction'})`;
  };
  const g = (r) => `${r.id} −${f(r.savingW, 1)} W (−${f(r.savingPct, 1)} %${r.kind === 'conversion' && legacyNac(r.id) ? `; −${f(r.savingNacellePct, 1)} % with the tilted-nacelle drag the model omits` : ''}) ${r.kind === 'conversion'
    ? `by partial conversion (tilt servo ${f(r.tiltDeg, 0)}°, ${f(r.shortOfCruiseDeg, 0)}° short of airplane mode; rotors carry ${f(100 * r.rotorLiftShare, 0)} % of the weight)`
    : 'by re-trimming the airplane-mode configuration (pitch / flaps; no conversion)'} → mission energy ${f(r.missionWh, 0)} → ${f(r.variantWh, 0)} Wh${r.kind === 'conversion' && legacyNac(r.id) ? ` (${f(r.variantNacelleWh, 0)} Wh nacelle-corrected)` : ''}${hfChange(r)}`;
  const fo = c.variantFlownOrder;
  const ord = c.changed || c.changedNacelle || c.changedFlown
    ? ` Mission-energy order of the designs without a hard failure: baseline ${c.baselineOrder.join(' < ')}; variant ${c.variantOrder.join(' < ')}${c.variantNacelleOrder.join() !== c.variantOrder.join() ? `; nacelle-corrected ${c.variantNacelleOrder.join(' < ')}` : ''}${fo && fo.join() !== c.variantOrder.join() ? `; with the flown saving ${fo.join(' < ')}` : ''}.`
    : ' The mission-energy order of the designs without a hard failure does not change.';
  const flown = c.rows.filter((r) => r.flown).map((r) => { const x = r.flown; return x.ok
    ? `${r.id} flown with control.cruiseTiltDeg ${f(x.tiltDeg, 0)}° (tilt servo ${f(x.tiltServoDeg, 0)}°): mean cruise power ${f(x.fwFlownW, 0)} → ${f(x.convFlownW, 0)} W (trim ${f(x.fwTrimW, 0)} → ${f(x.convTrimW, 0)} W), flown reference-mission energy ${f(x.fwMissionWh, 1)} → ${f(x.convMissionWh, 1)} Wh (trim estimate ${f(r.missionWh, 1)} → ${f(r.variantWh, 1)} Wh)`
    : `${r.id} flown with control.cruiseTiltDeg ${f(x.tiltDeg, 0)}°: NOT completed cleanly (${x.aborts.join(', ') || 'crash / unfinished'})`; });
  return `Unscored conversion-cruise variant (cheapest trimmed configuration at the design speed instead of airplane mode; every preset cruises in airplane mode, the controller's partial-conversion cruise control.cruiseTiltDeg is opt-in): ${gain.map(g).join('; ') || 'no design gains'}${none.length ? `; no gain: ${none.join(', ')}` : ''}${na.length ? `; not applicable: ${na.join(', ')}` : ''}.${flown.length ? ` Flown check: ${flown.join('; ')}.` : ''}${ord}`;
}

/** Markdown of the unscored conversion-cruise variant and the physics audit behind it (study.conversion + per-design studies). */
export function conversionSection(study) {
  const c = study.conversion;
  if (!c) return [];
  const L = [];
  const byId = Object.fromEntries(study.designs.filter((d) => !d.error).map((d) => [d.id, d]));
  L.push('### Conversion-cruise variant (unscored)');
  L.push('');
  L.push(`For every tilting design \`performance.conversionCruiseStudy\` trims, at 14–22 m/s and the design speed, airplane mode against the cheapest hover/transition-configuration trim (all candidate tilt families, then a fixed-pitch scan of the winner; same full-model physics and feasibility rules). "conversion" = rotors tilted ≥ 5° away from airplane mode; "re-trim" = the cheapest trim is the airplane-mode configuration itself with other pitch / flap settings. Every preset cruises in airplane mode (the controller's partial-conversion cruise, control.cruiseTiltDeg, is opt-in), so this does NOT enter endurance, mission energy or any score: variant mission energy = reference-mission energy − ΔP × ${REFERENCE_MISSION.cruiseMin} min (trim estimate). ${Object.values(byId).some((d) => d.conversionCruise?.nacelleCorrection === true) ? '"nacelle drag rotated" re-trims both configurations with each motor nacelle\'s drag area turned with its rotor (hand-built models whose nacelle drag bodies are not attached to the tilt assembly).' : '"nacelle drag rotated" columns equal the plain ones: the plant moves and turns every tilting nacelle\'s drag body with its tilt assembly (audit F05), so the trims already carry the tilted-nacelle drag.'}`);
  L.push('');
  const cfg = (r) => !r.applicable ? `n/a (${r.reason ?? '—'})` : !(r.savingW > 0) ? 'airplane mode' : r.kind === 'conversion' ? `conversion, tilt servo ${f(r.tiltDeg, 0)}° (${f(r.shortOfCruiseDeg, 0)}° short), rotor lift ${f(100 * r.rotorLiftShare, 0)} %` : 're-trim (airplane configuration)';
  const hf = (ok, list) => (ok ? '' : ` (HF ${list.join(', ')})`);
  const byD = Object.fromEntries(study.designs.filter((d) => !d.error).map((d) => [d.id, d]));
  L.push(table(['Design', `config at V_c`, 'P airplane W', 'P cheapest W', 'saving', 'saving, nacelle drag rotated', 'Mission Wh', 'variant Wh', 'variant, nacelle-corr. Wh', `${COLD} °C pre-warmed min: baseline / variant / nacelle-corr.`],
    c.rows.map((r) => [r.id, cfg(r), f(r.fwW, 1), f(r.bestW, 1), r.savingW > 0 ? `−${f(r.savingW, 1)} W (−${f(r.savingPct, 1)} %)` : '—', r.savingW > 0 && r.kind === 'conversion' ? `−${f(r.savingNacelleW, 1)} W (−${f(r.savingNacellePct, 1)} %)` : '—',
      `${f(r.missionWh, 0)}${hf(r.feasible, (byD[r.id]?.hardFails || []).map((h) => h.id))}`, `${f(r.variantWh, 0)}${hf(r.variant.feasible, r.variant.hardFails)}`, `${f(r.variantNacelleWh, 0)}${hf(r.variantNacelle.feasible, r.variantNacelle.hardFails)}`,
      `${fm(byD[r.id]?.metrics?.enduranceColdWarmMin)} / ${fm(r.variant.enduranceColdWarmMin)} / ${fm(r.variantNacelle.enduranceColdWarmMin)}`])));
  L.push('');
  L.push(`HF = hard requirement failure of that column's metrics. The variant re-evaluates the hard failures with the cheaper cruise power (perturbMetrics 'cruiseSaving': field endurance, battery margin and the ${COLD} °C cold-soaked / pre-warmed endurance with the cold cruise shaft power scaled by the same ratio), because cruise power decides SKY3-001 and the SKY3-008 cold verdict.`);
  L.push('');
  const fr = c.rows.filter((r) => r.flown);
  if (fr.length) {
    const cts = [...new Set(fr.map((r) => r.flown.cruiseTimeS))];
    const ctxt = cts.map((x) => (Math.abs(x - REFERENCE_MISSION.cruiseMin * 60) < 1 ? `the full ${REFERENCE_MISSION.cruiseMin} min` : `a ${f(x, 0)} s`)).join(' / ');
    L.push(`**Flown check** (tradestudy.flyConversionCruise; designs whose design-speed optimum is a genuine partial conversion): the transition-test mission flown twice with the same seed and sensors (realistic, no pitot scale error) and ${ctxt} cruise at the design speed — airplane mode (the preset) and the controller's opt-in partial-conversion cruise with control.cruiseTiltDeg = the trimmed optimum's tilt back from airplane mode. Flown W = mean power over all cruise phases (incl. the acceleration after the hand-over and the tilt slew). Flown mission Wh = flown take-off, holds, transitions, landing and cruise${cts.every((x) => Math.abs(x - REFERENCE_MISSION.cruiseMin * 60) < 1) ? '' : ` (cruise extended to ${REFERENCE_MISSION.cruiseMin} min at the flown steady power)`}; compare it with "Mission Wh" (airplane mode) and "variant Wh" (trim estimate) above. "variant, flown saving" = the reference-mission energy with the flown instead of the trimmed cruise saving (hard fails re-evaluated).`);
    L.push('');
    L.push(table(['Design', 'cruiseTiltDeg', 'flown tilt servo °', 'airplane W trim / flown', 'conversion W trim / flown', 'saving W trim / flown', 'flown mission Wh airplane / conversion', 'variant Wh trim / flown saving', 'clean flight'],
      fr.map((r) => { const x = r.flown; return [r.id, f(x.tiltDeg, 1), f(x.tiltServoDeg, 1), `${f(x.fwTrimW, 1)} / ${f(x.fwFlownW, 1)}`, `${f(x.convTrimW, 1)} / ${f(x.convFlownW, 1)}`,
        `${f(r.savingW, 1)} / ${f(x.savingW, 1)}`, `${f(x.fwMissionWh, 1)} / ${f(x.convMissionWh, 1)}`,
        `${f(r.variantWh, 1)}${hf(r.variant.feasible, r.variant.hardFails)} / ${x.variantFlown ? `${f(x.variantFlownWh, 1)}${hf(x.variantFlown.feasible, x.variantFlown.hardFails)}` : '—'}`, x.ok ? 'yes' : `NO (${x.aborts.join(', ') || 'crash / unfinished'})`]; })));
    L.push('');
  }
  const Vs = [...new Set(c.rows.flatMap((r) => r.speeds.map((x) => x.V)))].sort((a, b) => a - b);
  const sw = c.rows.filter((r) => r.applicable && r.speeds.length);
  if (sw.length && Vs.length) {
    L.push('Saving of the cheapest trimmed configuration vs airplane mode by airspeed (% of the airplane-mode power; in brackets with the nacelle drag rotated; r = re-trim of the airplane configuration, — = airplane mode is cheapest):');
    L.push('');
    L.push(table(['Design', ...Vs.map((v) => `${f(v, 0)} m/s`)], sw.map((r) => [r.id, ...Vs.map((v) => {
      const x = r.speeds.find((y) => y.V === v);
      if (!x || !(x.savingW > 0.5)) return '—';
      return `${f(x.savingPct, 1)}${x.kind === 'conversion' && Number.isFinite(x.savingNacellePct) ? ` (${f(x.savingNacellePct, 1)})` : ''}${x.kind === 'conversion' ? '' : ' r'}`;
    })])));
    L.push('');
  }
  for (const r of c.rows.filter((x) => x.kind === 'conversion' && x.savingW > 0)) {
    const dr = byId[r.id]?.conversionCruise?.design;
    if (!dr?.fw || !dr?.conv || !dr.delta) continue;
    const a = dr.fw, b = dr.conv, d = dr.delta;
    L.push(`**${r.id} at ${f(r.cruiseV, 0)} m/s — where the ${f(r.savingW, 0)} W come from** (bus power = shaft power + motor/ESC losses + avionics; shaft power = airframe drag power + rotor losses; rotor loss = shaft power − rotor force · velocity = induced + profile incl. H-force work; induced = ideal uniform-inflow Glauert T·v_i):`);
    L.push('');
    const row = (lab, x, y, dd, dg = 1) => [lab, f(x, dg), f(y, dg), sgn(dd ?? (y - x), dg)];
    L.push(table(['Term (W)', 'airplane mode', 'conversion', 'Δ'], [
      row('bus power', a.PbusW, b.PbusW, d.PbusW),
      row('motor + ESC losses', a.elecLossW, b.elecLossW, d.elecLossW),
      row('wing induced drag power (strip model, local q)', a.wingInducedLocalW, b.wingInducedLocalW, d.wingInducedW),
      row('  same, Trefftz-plane check L²/(q∞πb²e)·V', a.wingInducedTrefftzW, b.wingInducedTrefftzW),
      row('other airframe drag power (profile, tails, body)', a.airframeDragW - a.wingInducedLocalW, b.airframeDragW - b.wingInducedLocalW, d.airframeOtherW),
      row('rotor induced (ideal)', a.rotorInducedW, b.rotorInducedW, d.rotorInducedW),
      row('rotor profile + other losses', a.rotorProfileOtherW, b.rotorProfileOtherW, d.rotorProfileOtherW),
      row('closure (trim residual × V)', 0, 0, d.residualW, 2),
    ], ['l', 'r', 'r', 'r']));
    L.push('');
    const ro = (x) => (x.rotors || []).filter((q) => q.T > 0.5);
    const rp = (lab, list) => list.length ? `${lab}: ${list.map((q) => `T ${f(q.T, 1)} N, ${f(q.rpm, 0)} rpm, disk incidence ${f(q.incidenceDeg, 0)}°, J ${p2(q.J)}, μ ${p2(q.mu)}, CT/σ ${f(q.CTsigma, 3)}, F·v/P_shaft ${p2(q.propEff)}, |M_hub| ${p2(q.MhubNm)} N·m`).filter((x, i, arr) => arr.indexOf(x) === i).join(' | ')}` : '';
    L.push(`Rotor operating points (identical rotors merged) — ${rp('airplane mode', ro(a))}; ${rp('conversion', ro(b))}. Lift shares in conversion: wing ${f(100 * b.wingLiftShare, 0)} %, rotors ${f(100 * b.rotorLiftShare, 0)} %.`);
    L.push('');
    const fr = ro(a)[0], cr = ro(b)[0];
    L.push(auditVerdict(r, a, b, d, fr, cr, byId[r.id]?.propMatch));
    L.push('');
  }
  L.push(c.changed || c.changedNacelle || c.changedFlown
    ? `Mission-energy order of the designs without a hard failure — baseline: ${c.baselineOrder.join(' < ')}; variant: ${c.variantOrder.join(' < ')}; nacelle-corrected variant: ${c.variantNacelleOrder.join(' < ')}${c.variantFlownOrder ? `; variant with the flown saving: ${c.variantFlownOrder.join(' < ')}` : ''}. Unscored: the scores use airplane-mode cruise, which is what the presets fly.`
    : `The mission-energy order of the designs without a hard failure (${c.baselineOrder.join(' < ')}) is the same in the variant.`);
  L.push('');
  L.push(...propMatchSection(study));
  return L;
}

/** The airplane-mode thrust props' pitch/diameter ratio of a design (from its propMatch groups and the preset), or null. */
function pitchRatio(d) {
  const g = d?.propMatch?.groups?.[0];
  const D = g ? PRESETS.find((p) => p.id === d.id)?.rotors?.[g.id]?.prop?.D : null;
  return g && D > 0 ? (g.pitchIn * 0.0254) / D : null;
}

/**
 * HISTORICAL record (previous physics, final review Dec 2026, before the audit fixes): dated spot checks of the
 * reference-mission energy against complete flown 45-min missions. Every full run now re-flies them (flySpotCheck,
 * --spot-checks); this record is printed only when no spot check was flown: transition-test mission with a 2700 s cruise, take-off → hover → front transition → cruise →
 * back transition → hover → landing; flown Wh = the flown segments with the holds scaled to the reference 4 s.
 * sensors 'trade' = the study's MISSION_SENSORS (realistic, no pitot scale error); 'ideal' = node scripts/run-mission.js
 * <id> transition-test --cruiseTime 2700 --maxTime 3300 --sensors ideal. studyWh = this study's value at the time.
 */
export const FLOWN_SPOT_CHECKS = Object.freeze([
  { id: 'tilt-2p2', sensors: 'trade', flownWh: 183.90, studyWh: 183.71 },
  { id: 'tilt-2p2', sensors: 'ideal', flownWh: 183.68, studyWh: 183.71 },
  { id: 'quadplane', sensors: 'trade', flownWh: 187.88, studyWh: 187.63 },
  { id: 'quadplane', sensors: 'ideal', flownWh: 187.52, studyWh: 187.63 },
  { id: 'osprey', sensors: 'trade', flownWh: 244.63, studyWh: 244.41 },
]);

/**
 * Dated cross-checks of a design's partial-conversion saving made OUTSIDE this script (scratch codes, not re-run here),
 * quoted verbatim in its audit verdict. Everything else in the verdict is computed in the run.
 */
export const AUDIT_RECORDS = Object.freeze({
  osprey: Object.freeze([
    'a separate blade-element calculation written from scratch for this audit (Dec 2026; same blade geometry and section coefficients, own solver, uniform Glauert inflow, azimuth-averaged) agreed with the table shaft powers within ≈ 1 % in axial flow and ≈ 5–6 % in the oblique case, the tables being higher',
    'a second blade-element/momentum code written independently in the final review (Dec 2026; annular Glauert momentum with Prandtl tip loss, and a uniform-disk variant; 60 radial × 48 azimuth stations; the rotors re-solved at the trimmed thrust, axial and in-plane inflow) reproduces the airplane-mode propulsive efficiency (0.46–0.47 vs 0.46) and, with the same section polar, the rotor-loss change of the conversion (−57.6 / −56.5 W vs the model\'s −56.4 W); with a cruder post-stall section model (lift capped, +0.3 drag) the change is −47 … −48 W: ≈ 20 % of the converted rotor\'s blade elements (retreating side, inboard) are stalled or in reverse flow, a regime without validated section data, so ≈ 10 W (≈ 12 %) of the saving is section-model uncertainty',
  ]),
});

/**
 * "Physics audit verdict" paragraph of a partial-conversion row (r: conversionCruiseVariant row; a / b: airplane-mode /
 * conversion trimEnergyBreakdown at the design speed; d: their delta; fr / cr: a thrusting rotor of each; pm: the
 * design's propMatchingCheck). Every number is computed in this run except the scratch blade-element comparison, which
 * is quoted with its date. The wording of the cross-checks follows their outcome (no fixed verdict).
 */
export function auditVerdict(r, a, b, d, fr, cr, pm) {
  const chk = [];
  chk.push(`the energy balance closes (${f(Math.abs(a.balanceW) + Math.abs(b.balanceW), 2)} W)`);
  const tr = b.wingInducedTrefftzW, lo = b.wingInducedLocalW;
  chk.push(Number.isFinite(tr) && lo >= 0.9 * tr
    ? `the strip model's wing induced drag matches the Trefftz-plane value of the same lift (${f(lo, 1)} vs ${f(tr, 1)} W in conversion: no slipstream credit)`
    : `CAUTION: the strip model's wing induced drag in conversion is ${f(lo, 1)} W vs ${f(tr, 1)} W Trefftz-plane — part of the saving may be slipstream credit`);
  chk.push(`the H-force (${p2(cr?.H)} N per rotor) and its work are included`);
  const grid = [fr, cr].every((q) => q?.inTableGrid === true);
  chk.push(grid ? `both rotor operating points lie inside the fully used rotor-table grid (λc ${p2(fr?.lamC)} / ${p2(cr?.lamC)}, μ ${p2(fr?.mu)} / ${p2(cr?.mu)}; no edge blending)` : 'CAUTION: a rotor operating point lies in the blended edge of the rotor table');
  const ca = a.rotorLossCheck, cb = b.rotorLossCheck;
  if (ca && cb) {
    const dm = cb.modelW - ca.modelW, dLo = cb.closedFormLoW - ca.closedFormLoW, dHi = cb.closedFormHiW - ca.closedFormHiW;
    const rng = (x, y) => (Math.abs(y - x) < 0.5 ? f(x, 0) : `${f(Math.min(x, y), 0)}–${f(Math.max(x, y), 0)}`);
    const inflate = dm < Math.min(dLo, dHi) - 0.1 * Math.abs(Math.min(dLo, dHi));
    chk.push(`a textbook momentum + mean-profile-drag estimate computed from the blade section data without the rotor tables (κT·v_i + σc̄_d/8·ρA(ΩR)³·F(λ)·(1 + 3 … 4.65 μ²), performance.js closedFormRotorLoss) gives rotor losses of ${rng(ca.closedFormLoW, ca.closedFormHiW)} W in airplane mode and ${rng(cb.closedFormLoW, cb.closedFormHiW)} W in conversion vs the model's ${f(ca.modelW, 0)} and ${f(cb.modelW, 0)} W: a rotor-loss change of ${Math.abs(dHi - dLo) < 0.5 ? sgn(dLo, 0) : `${sgn(Math.min(dLo, dHi), 0)} … ${sgn(Math.max(dLo, dHi), 0)}`} W vs the model's ${sgn(dm, 0)} W — ${inflate ? 'CAUTION: the model credits MORE rotor saving than the textbook estimate' : 'the rotor tables do not inflate the saving'}`);
  }
  for (const x of AUDIT_RECORDS[r.id] || []) chk.push(x);
  const rows = pm?.rows || [];
  const r0 = rows.find((x) => x.factor === 1), rN = rows[rows.length - 1];
  let pmText = '';
  if (r0 && rN && rN !== r0 && Number.isFinite(r0.cruiseW) && Number.isFinite(rN.cruiseW)) {
    const ch = rows.map((x) => x.cheapestW).filter(Number.isFinite);
    const firstFail = rows.find((x) => x.twOk === false);
    pmText = ` Prop-matching check (same aircraft, only the pitch of its thrust props changed; table below): from ${f(r0.pitchIn, 0)} to ${f(rN.pitchIn, 0)} in pitch the airplane-mode power falls from ${f(r0.cruiseW, 0)} to ${f(rN.cruiseW, 0)} W while the cheapest trimmed configuration stays at ${f(Math.min(...ch), 0)}–${f(Math.max(...ch), 0)} W — the conversion saving recovers the loss of a prop pitched for hover, which is what a cruise-biased fixed pitch or a variable-pitch prop would also recover; the price of more pitch is hover power (${f(r0.hoverW, 0)} → ${f(rN.hoverW, 0)} W) and static thrust (T/W ${p2(r0.tw)} → ${p2(rN.tw)}${firstFail ? `, below ${REQ.tw} from ${f(firstFail.pitchIn, 0)} in` : ''}).`;
  }
  return `**Physics audit verdict.** The saving is genuine within the model and has a physical cause — prop matching — not a numerical one. In airplane mode the ${r.id}'s fixed-pitch props need only ${f(fr?.T, 1)} N each, so they turn close to their zero-thrust advance ratio (J = ${p2(fr?.J)} vs J₀ ≈ ${p2(fr?.jZeroThrust)}, CT/σ = ${f(fr?.CTsigma, 3)}): propulsive efficiency ${p2(fr?.propEff)}, rotor profile loss ${f(a.rotorProfileOtherW, 0)} W of ${f(a.PmechW, 0)} W shaft power while the ideal momentum-theory loss is only ${f(a.rotorInducedW, 1)} W. Partially converted, the disks meet the flow at ${f(cr?.incidenceDeg, 0)}° incidence (axial inflow ${p2(cr?.lamC)} instead of ${p2(fr?.lamC)} of the tip speed), carry ${f(100 * b.rotorLiftShare, 0)} % of the weight plus the thrust at ${f(cr?.rpm, 0)} instead of ${f(fr?.rpm, 0)} rpm (CT/σ ${f(cr?.CTsigma, 3)}, μ ${p2(cr?.mu)}): rotor profile loss ${sgn(d.rotorProfileOtherW, 0)} W (∝ Ω³), induced ${sgn(d.rotorInducedW, 0)} W, wing induced drag ${sgn(d.wingInducedW, 0)} W (smaller wing C_L), motor/ESC ${sgn(d.elecLossW, 0)} W. Checks: ${chk.join('; ')}.${pmText} What the physics does not contain: the tilted-nacelle drag (corrected column above: the saving shrinks to ${f(r.savingNacellePct, 1)} %), the 1P blade and hub loads of a rigid fixed-pitch rotor at μ ≈ ${p2(cr?.mu)} and ${f(cr?.incidenceDeg, 0)}° incidence (|M_hub| above; fatigue, vibration and noise — not power), rotor–wing interference on the rotor inflow, and a controller that flies it.`;
}

/**
 * Markdown of the UNSCORED prop-pitch matching check (tradestudy.propMatchingCheck) for every design that has one:
 * mission energy (first-order estimate), airplane-mode cruise power, hover power and static T/W vs the pitch of the
 * airplane-mode thrust props, and the lowest estimated mission energy among the pitches that keep T/W ≥ REQ.tw.
 */
export function propMatchSection(study) {
  const ds = study.designs.filter((d) => !d.error && d.propMatch && (d.propMatch.rows || []).length);
  if (!ds.length) return [];
  const L = [];
  const facs = [...new Set(ds.flatMap((d) => d.propMatch.rows.map((x) => x.factor)))].sort((a, b) => a - b);
  L.push('### Prop-pitch matching (unscored)');
  L.push('');
  L.push(`Each design rebuilt with only the pitch of its airplane-mode thrust props × factor (diameter, motor, mass unchanged; tradestudy.propMatchingCheck) and re-trimmed. Cells: ≈ mission Wh (cruise segment scaled by the airplane-mode power ratio, the other segments by the hover power ratio) / airplane-mode cruise W / T/W; ✗ = T/W < ${REQ.tw} (SKY3-009). The presets' pitches are hand-picked, so this shows how much of each design's mission energy is prop selection rather than configuration; the scores use the presets as they are.`);
  L.push('');
  const cell = (x) => (x ? `${f(x.missionWhEst, 0)} / ${f(x.cruiseW, 0)} / ${p2(x.tw)}${x.twOk === false ? ' ✗' : ''}` : '—');
  const best = (d) => d.propMatch.rows.filter((x) => x.twOk && Number.isFinite(x.missionWhEst)).sort((a, b) => a.missionWhEst - b.missionWhEst)[0];
  L.push(table(['Design', 'thrust props (P/D)', ...facs.map((k) => `pitch ×${f(k, 2)}`), `lowest ≈ mission Wh with T/W ≥ ${REQ.tw}`],
    ds.map((d) => {
      const g = d.propMatch.groups.map((x) => `${x.prop ?? x.id}`).join(', ');
      const b = best(d), r0 = d.propMatch.rows.find((x) => x.factor === 1);
      return [d.id, `${g}${Number.isFinite(pitchRatio(d)) ? ` (${p2(pitchRatio(d))})` : ''}`, ...facs.map((k) => cell(d.propMatch.rows.find((x) => x.factor === k))),
        b ? `${f(b.missionWhEst, 0)} at ×${f(b.factor, 2)}${r0 && Number.isFinite(r0.missionWhEst) ? ` (${sgn(b.missionWhEst - r0.missionWhEst, 0)} Wh)` : ''}` : 'none'];
    })));
  L.push('');
  return L;
}

export function buildMarkdown(study) {
  const { meta, designs, scores, rankRobustness: rob, sensitivity: sens, summary } = study;
  const ok = designs.filter((d) => !d.error);
  const L = [];
  L.push('# Configuration trade study — results');
  L.push('');
  if (meta.provenance) { L.push(provenanceLine(meta.provenance)); L.push(''); }
  L.push(`Generated ${meta.generatedAt} by \`node scripts/trade-study.js${meta.quick ? ' --quick' : ''}\` (${meta.quick ? 'QUICK: trim-only, estimated transition/mission energies, no gust missions' : 'FULL: flown transition-test mission and hover-gust missions from 90° and 0°'}); field temperature ${meta.env.tempC ?? 15} °C, ${meta.presets.length} presets, ${f(meta.wallS, 0)} s wall time on ${meta.workers} worker(s). Method: header of \`src/analysis/tradestudy.js\`; requirement grading: \`src/analysis/requirements.js\`. All numbers: \`results.json\`.`);
  L.push('');
  const errs = designs.filter((d) => d.error);
  if (errs.length) { L.push(`**Evaluation errors:** ${errs.map((d) => `${d.id}: ${d.error.split('\n')[0]}`).join('; ')}`); L.push(''); }

  L.push('## Summary (factual)');
  L.push('');
  for (const s of summary) L.push(`- ${s}`);
  L.push('');

  // ---- power efficiency
  L.push('## Power efficiency');
  L.push('');
  L.push(`Reference mission (${REFERENCE_MISSION.label}): take-off and climb to ${REFERENCE_MISSION.climbAltM} m, ${REFERENCE_MISSION.holdAfterTakeoffS} s hold, front transition, ${REFERENCE_MISSION.cruiseMin} min cruise at the design cruise speed, back transition, ${REFERENCE_MISSION.holdBeforeLandingS} s hold, descent and landing. Battery margin = energy available above the ${100 * REFERENCE_MISSION.reserveFrac} % reserve (to the cutoff at the landing-hover current) / mission energy − 1.`);
  L.push('');
  L.push(table(
    ['Design', 'MTOW kg', 'Mission Wh', 'source', 'Margin %', 'VTOL Wh', 'Cruise Wh', 'V cr m/s', 'P cr W', 'Wh/km', 'Wh/km @V_br', 'P hover W', 'FM_el', 'DL N/m²', 'Transition Wh', 'Best-config cruise'],
    ok.map((d) => { const m = d.metrics; return [
      d.id, f(m.mtow, 2), f(m.missionEnergyWh, 0), m.missionEnergySource ?? '—', sgn(m.batteryMarginPct, 0), f(m.missionVtolWh, 1), f(m.missionCruiseWh, 0), f(m.cruiseV, 1), f(m.cruisePowerW, 0),
      f(m.cruiseWhPerKm, 2), f(m.bestRangeWhPerKm, 2), f(m.hoverPowerW, 0), p2(m.hoverFM), f(m.diskLoadingNm2, 0), `${f(m.transitionEnergyWh, 2)} (${m.transitionEnergySource ?? '—'})`,
      m.cruiseBestMode && m.cruiseBestMode !== 'fw' && m.cruiseBestSavingW > 0.5 ? `${m.cruiseBestMode} ${f(m.cruiseBestPowerW, 0)} W (−${f(m.cruiseBestSavingW, 0)} W, not in the preset)` : 'airplane mode',
    ]; }),
  ));
  L.push('');
  L.push('"Best-config cruise": cheapest trimmed configuration at the design speed. "conversion" = Osprey-style partial nacelle tilt on the wing-borne branch; the presets fly (and endurance / mission energy use) airplane mode (partial conversion: opt-in control.cruiseTiltDeg, flown check in the conversion-cruise section). Transition Wh = front + back transition, booked to steady cruise speed (the acceleration from the fixed-wing hand-over to the cruise speed included).');
  L.push('');
  const eff = study.efficiencyAttribution;
  if (eff) { L.push(eff.same ? `The efficiency profile's rank 1 (${eff.top}) is also the lowest-energy feasible design.` : `**Efficiency profile vs energy.** ${efficiencySentence(eff)}`); L.push(''); }
  const xp = study.exposure;
  if (xp) {
    L.push('### Hover / transition exposure (unscored sensitivity)');
    L.push('');
    L.push(`Hover power and transition energy are already inside the reference-mission energy (≈ 1 min of hover and one transition pair), so they are not scored again (the efficiency profile is ${Object.entries(WEIGHT_PROFILES.efficiency.weights).map(([c, w]) => `${c} ${w}`).join(', ')}). The tables show how the mission energy grows if operations add hover time (wind holds, aborted landings; at the trimmed field hover power) or transition pairs (go-arounds; at the flown front + back transition energy). Designs ordered by reference-mission energy; HF = hard requirement failure.`);
    L.push('');
    const nm = (d) => `${d.id}${d.feasible ? '' : ' (HF)'}`;
    L.push(table(['Design', 'P hover W', ...xp.hoverMin.map((h) => `+${h} min hover Wh`)], xp.designs.map((d) => [nm(d), f(d.hoverPowerW, 0), ...d.vsHoverWh.map((x) => f(x, 1))])));
    L.push('');
    L.push(table(['Design', 'E transition pair Wh', ...xp.transitionPairs.map((n) => `+${n} pairs Wh`)], xp.designs.map((d) => [nm(d), f(d.transitionEnergyWh, 2), ...d.vsTransitionsWh.map((x) => f(x, 1))])));
    L.push('');
    L.push(`Break-even between the ${xp.top.length} lowest-energy feasible designs (${xp.top.join(', ')}): ${xp.pairs.map((p) => `${p.high} vs ${p.low} (${sgn(p.energyGapWh, 1)} Wh): ${Number.isFinite(p.breakEvenHoverMin) ? `${f(p.breakEvenHoverMin, 1)} min extra hover` : 'never on hover'}, ${Number.isFinite(p.breakEvenTransitionPairs) ? `${f(p.breakEvenTransitionPairs, 1)} extra transition pairs` : 'never on transitions'}`).join('; ')}.`);
    L.push('');
  }
  const spots = study.designs.filter((d) => !d.error && d.spotCheck);
  if (spots.length) {
    L.push(`Flown 45-min spot check (re-flown by this run, \`--spot-checks\`; seed 0, the study's sensors, airplane mode): the transition-test mission with the full ${REFERENCE_MISSION.cruiseMin}-min cruise gives ${spots.map((d) => { const x = d.spotCheck; return x.error ? `${d.id}: error ${x.error}` : !x.ok ? `${d.id}: mission not completed (${x.status ?? '—'}${x.aborts?.length ? `; ${x.aborts.join(', ')}` : ''})` : `${d.id} ${f(x.flownWh, 1)} Wh flown vs ${f(x.studyWh, 1)} Wh in this study (${sgn(x.diffPct, 2)} %; flown steady cruise ${f(x.cruiseSteadyPowerW, 1)} W vs trim ${f(x.trimCruisePowerW, 1)} W)`; }).join(', ')}. The previous physics' dated record (FLOWN_SPOT_CHECKS, Dec 2026, commit f834703 era) is kept in scripts/trade-study.js for reference.`);
  } else {
    L.push(`Flown 45-min spot check (dated record of the previous physics' final review, not re-run by this run; FLOWN_SPOT_CHECKS in scripts/trade-study.js): complete transition-test missions with a 2700 s cruise gave ${FLOWN_SPOT_CHECKS.map((x) => `${x.id} ${f(x.flownWh, 1)} Wh (${x.sensors === 'trade' ? "the study's sensors" : 'ideal sensors'}) vs ${f(x.studyWh, 1)} Wh then (${sgn(100 * (x.flownWh / x.studyWh - 1), 2)} %)`).join(', ')}.`);
  }
  L.push('');
  L.push(...conversionSection(study));
  const segIds = ['takeoff', 'holdTakeoff', 'front', 'cruise', 'back', 'holdLanding', 'land'];
  L.push('Reference-mission energy by segment (Wh; source per segment in results.json):');
  L.push('');
  L.push(table(['Design', ...segIds, 'total'], ok.map((d) => {
    const seg = Object.fromEntries((d.missionEnergy?.segments || []).map((s) => [s.id, s]));
    return [d.id, ...segIds.map((k) => f(seg[k]?.wh, k === 'cruise' ? 0 : 2)), f(d.missionEnergy?.totalWh, 0)];
  })));
  L.push('');

  // ---- endurance & robustness metrics
  L.push('## Endurance, authority and gust metrics');
  L.push('');
  L.push(table(
    ['Design', 'Endur. 15 °C min', 'self-heat min', `${COLD} °C soaked`, 'pre-warmed', 'isothermal', `${REQ.hotC} °C`, 'pack max °C (40 °C)', 'T/W', 'T/W worst', 'bal. T/W worst', 'wind margin worst', 'head face', 'gust ctrl side m', 'gust ctrl head m', 'gust true side m', 'gust true head m', 'gust true worst run m', 'complexity', 'transport'],
    ok.map((d) => { const m = d.metrics; return [
      d.id, fm(m.enduranceMin), fm(m.enduranceNominalThermalMin), fm(m.enduranceColdMin), fm(m.enduranceColdWarmMin), fm(m.enduranceColdIsoMin), fm(m.enduranceHotMin), f(m.packTempHotMaxC, 0),
      p2(m.tw), p2(m.twWorst), p2(m.twBalancedWorst), p2(m.windMarginWorst), m.windHeadFace ?? '—', f(m.gustHoldCtrlSideM, 2), f(m.gustHoldCtrlHeadM, 2), f(m.gustHoldSideM, 2), f(m.gustHoldHeadM, 2), f(m.gustHoldMaxM, 2), f(m.complexityIndex, 2), yn(m.transportOk),
    ]; }),
  ));
  L.push('');
  if (!meta.quick) {
    const nS = meta.gustSeeds?.length ?? 1;
    L.push(`Gust side / head: hover-gust max horizontal hold error (40 s in 6.5 m/s mean wind + Dryden + 3.5 m/s gust from 90° / 0°)${nS > 1 ? `, MEAN over ${nS} turbulence seed offsets (${meta.gustSeeds.join(', ')}; = validate.js --seeds)` : ''}. "ctrl" = the controller's hold error on its own navigation estimate (design-dependent part; SCORED). "true" = real position error, which adds the GNSS/EKF position drift of the realistic sensor profile (≈ 0.4–0.5 m, the same statistics for every design); "true worst run" = worst single run over both directions and seeds (GRADED by SKY3-009b, > 4 m = hard fail).`);
    L.push('');
  }
  L.push(`Endurance = minutes of cruise at the design speed after 90 s hover (stand-in for take-off, climb and landing) and both transitions, with the ${100 * REFERENCE_MISSION.reserveFrac} % reserve (isothermal pack at the field temperature: the SKY3-001 figure). "self-heat": the same with the lumped pack thermal model. ${COLD} °C: cold-soaked pack (starts at ${COLD} °C) and pre-warmed pack (+${REQ.prewarmC} °C at take-off) with self-heating; "isothermal" = pack held at ${COLD} °C (lower bound). Thermal model: ${[...new Set(ok.map((d) => d.metrics.thermalModel).filter(Boolean))].join(', ') || '—'}.`);
  L.push('');
  const csd = ok.filter((d) => d.coldSensitivity);
  if (csd.length) {
    const facs = csd[0].coldSensitivity.cases.map((c) => c.hAFactor);
    L.push(`Cold corner (${COLD} °C) vs pack cooling — cruise minutes cold-soaked / pre-warmed for the pack's convective conductance hA × factor (×1 = model default, ${f(csd[0].coldSensitivity.hAWK, 2)} W/K for ${csd[0].id}; ×0.5 ≈ pack enclosed in the fuselage; ×0.25 ≈ insulated):`);
    L.push('');
    L.push(table(['Design', ...facs.map((k) => `hA ×${k}`)], csd.map((d) => [d.id, ...d.coldSensitivity.cases.map((c) => `${fm(c.soakedMin)} / ${fm(c.prewarmedMin)}`)])));
    L.push('');
    L.push(packCoolingNote(csd[0]));
    L.push('');
  }
  if (!meta.quick) {
    L.push(table(['Design', 'mission ok', 'front s', 'front alt loss m', 'back s', 'touchdown m/s', 'max n_z air', 'peak W'], ok.map((d) => { const m = d.metrics; return [
      d.id, yn(m.missionOk), f(m.frontDuration, 1), f(m.frontAltLoss, 2), f(d.mission?.back?.duration, 1), f(Math.abs(m.touchdownVz ?? NaN), 2), p2(m.maxNz), f(m.peakPowerW, 0),
    ]; })));
    L.push('');
  }

  // ---- compliance
  L.push('## Requirement compliance');
  L.push('');
  const reqIds = [];
  for (const d of ok) for (const r of d.requirements || []) if (!reqIds.includes(r.id)) reqIds.push(r.id);
  const title = (id) => ok.map((d) => (d.requirements || []).find((r) => r.id === id)).find(Boolean)?.title ?? '';
  L.push(table(['Requirement', '', ...ok.map((d) => d.id)], reqIds.map((id) => [id, title(id), ...ok.map((d) => STATUS[(d.requirements || []).find((r) => r.id === id)?.status] ?? '—')]), ['l', 'l', ...ok.map(() => 'l')]));
  L.push('');
  L.push('Non-passing items (value / target):');
  L.push('');
  for (const d of ok) {
    const np = (d.requirements || []).filter((r) => r.status === 'warn' || r.status === 'fail');
    if (!np.length) continue;
    L.push(`- **${d.id}**: ${np.map((r) => `${r.id} ${STATUS[r.status]} — ${r.value} (target ${r.target})`).join('; ')}`);
  }
  L.push('');
  L.push('Hard failures used for ranking (tradestudy.js hardFailures; designs with any rank behind all feasible ones):');
  L.push('');
  for (const d of ok) L.push(`- **${d.id}**: ${d.hardFails.length ? d.hardFails.map((h) => `${h.id} ${h.text}`).join('; ') : 'none'}`);
  L.push('');

  // ---- scores
  L.push('## Scores and ranks per weight profile');
  L.push('');
  const profs = Object.keys(scores);
  L.push(table(['Design', ...profs.map((k) => `${k} score (rank)`), ...profs.map((k) => `${k} rank, score only`)], ok.map((d) => [
    d.id,
    ...profs.map((k) => { const s = scores[k].rank.find((x) => x.id === d.id); return s ? `${f(s.score, 1)} (${s.rank}${s.feasible ? '' : ', HF'})` : '—'; }),
    ...profs.map((k) => { const s = scores[k].ignore.find((x) => x.id === d.id); return s ? String(s.rank) : '—'; }),
  ])));
  L.push('');
  L.push(`HF = hard requirement failure (ranked last in the first set of columns). Profiles: ${profs.map((k) => `**${k}** ${Object.entries(WEIGHT_PROFILES[k].weights).map(([c, w]) => `${c} ${w}`).join(', ')}`).join('; ')}.`);
  const subst = [...new Set(Object.values(scores).flatMap((s) => (s.rank[0]?.substituted || []).map((x) => `${x.from} → ${x.to}`)))];
  const excl = [...new Set(Object.values(scores).flatMap((s) => s.rank[0]?.excluded || []))];
  if (subst.length || excl.length) L.push(`${subst.length ? `Proxy substitution (no data for the criterion): ${subst.join(', ')}. ` : ''}${excl.length ? `Excluded (no data): ${excl.join(', ')}.` : ''}`);
  L.push('');
  L.push('Per-criterion normalised scores (0…1) used by the profiles:');
  L.push('');
  const crit = [...new Set(profs.flatMap((k) => Object.keys(WEIGHT_PROFILES[k].weights)))];
  const bd = (id, c) => { for (const k of profs) { const s = scores[k].rank.find((x) => x.id === id); if (s && s.breakdown[c] != null && Object.prototype.hasOwnProperty.call(WEIGHT_PROFILES[k].weights, c) && !s.substituted.some((x) => x.from === c)) return s.breakdown[c]; } return null; };
  L.push(table(['Design', ...crit], ok.map((d) => [d.id, ...crit.map((c) => p2(bd(d.id, c)))])));
  L.push('');
  L.push(`Criteria: ${crit.map((c) => `${c} = ${CRITERIA[c].label} (${CRITERIA[c].key}, ${CRITERIA[c].norm}${CRITERIA[c].norm === 'threshold' ? ` ${CRITERIA[c].threshold} → ${CRITERIA[c].goal}` : CRITERIA[c].norm.endsWith('olerance') ? ` ${CRITERIA[c].limit} → ${CRITERIA[c].goal} ${CRITERIA[c].unit}` : ''}${CRITERIA[c].source === 'validation' ? `; from the closed-loop validation sweep, ${meta.transitionRobustnessScored ? `${meta.validation?.file ?? ''} generated ${meta.validation?.generated ?? '—'}` : 'not available in this run'}` : ''})`).join('; ')}.`);
  L.push('');

  // ---- rank robustness
  if (rob) {
    L.push('## Rank robustness (Monte-Carlo over weights)');
    L.push('');
    L.push(`${rob.samples} weight vectors per scheme (seed ${rob.seed}): uniform on the simplex of ${rob.uniformCriteria.length} criteria (${rob.uniformCriteria.join(', ')}), and Dirichlet around each profile (κ = ${rob.concentration}). P1 = probability of rank 1, P3 = of a top-3 rank, R̄ = mean rank.`);
    L.push('');
    for (const mode of ['rank', 'ignore']) {
      L.push(mode === 'rank' ? 'Hard fails ranked last:' : 'Score only (hard fails ignored):');
      L.push('');
      L.push(table(['Design', ...rob.schemes.map((s) => `${s.id} P1 / P3 / R̄`)], rob.ids.map((id) => [
        `${id}${rob.feasible[id] ? '' : ' (HF)'}`,
        ...rob.schemes.map((s) => `${s.modes[mode].pFirst[id].toFixed(2)} / ${s.modes[mode].pTop3[id].toFixed(2)} / ${s.modes[mode].meanRank[id].toFixed(1)}`),
      ])));
      L.push('');
    }
  }

  // ---- sensitivity
  if (sens) {
    L.push('## Sensitivity of the efficiency ranking to physical assumptions');
    L.push('');
    L.push(`One-at-a-time perturbations applied to every design (first-order recomputation from each design's trimmed operating points; method: perturbMetrics in tradestudy.js). Ranked by the efficiency-profile score alone (hard fails ignored, so the effect on the efficiency ORDER is isolated); "best feasible" = highest-scoring design without a hard failure.`);
    L.push('');
    const lowE = (c) => { const e = Object.entries(c.missionEnergyWh || {}).filter(([, v]) => Number.isFinite(v)).sort((a, b) => a[1] - b[1]); return e.length > 1 ? `${e[0][0]} (next ${e[1][0]} ${sgn(100 * (e[1][1] / e[0][1] - 1), 1)} %)` : '—'; };
    L.push(table(['Case', 'type', 'order', 'best feasible', 'τ', 'changed', 'lowest mission energy'], [
      ['baseline', '', sens.baseline.order.join(' > '), sens.baseline.bestFeasible ?? '—', '1.00', '', lowE(sens.baseline)],
      ...sens.cases.map((c) => [c.label, c.type, c.order.join(' > '), c.bestFeasible ?? '—', c.tau.toFixed(2), c.changed ? 'yes' : '', lowE(c)]),
    ], ['l', 'l', 'l', 'l', 'r', 'l', 'l']));
    L.push('');
    L.push('Reference-mission energy (Wh) / battery margin (%) per case:');
    L.push('');
    const ids = sens.baseline.order.slice().sort((a, b) => PRESET_IDS.indexOf(a) - PRESET_IDS.indexOf(b));
    L.push(table(['Case', ...ids], [
      ['baseline', ...ids.map((id) => `${f(sens.baseline.missionEnergyWh[id], 0)} / ${sgn(sens.baseline.batteryMarginPct[id], 0)}`)],
      ...sens.cases.map((c) => [c.id, ...ids.map((id) => `${f(c.missionEnergyWh[id], 0)} / ${sgn(c.batteryMarginPct[id], 0)}`)]),
    ]));
    L.push('');
  }

  const val = meta.validation;
  if (val) {
    const scored = !!meta.transitionRobustnessScored;
    L.push(`## Closed-loop validation sweep${scored ? ' (wind-transition pass fraction scored as transitionRobustness)' : ' (not scored)'}`);
    L.push('');
    L.push(`Sweep code identity: ${val.stale === false ? `FRESH (code hash ${String(val.codeHash).slice(0, 16)} = current code)` : `**STALE** — ${val.staleReason || 'unknown'}${val.changedFiles?.length ? ` (changed: ${val.changedFiles.join(', ')})` : ''}`}${val.stale !== false && scored ? ' — scored anyway (--allow-stale-validation)' : ''}.`);
    L.push('');
    L.push(`From \`${val.file}\` (generated ${val.generated ?? '—'}, seeds ${(val.seeds || []).join(', ') || '—'}; written by \`node scripts/validate.js --seeds …\`, NOT by this study): passed runs / runs. The study's own missions are calm transitions and hover gusts. ${scored
      ? 'The pass fraction of the transition missions in 6.5 m/s steady wind with turbulence (wind from 0° / 90° / 180°, all seeds) is the criterion transitionRobustness (robustness profile weight 0.25, no weight in balanced / efficiency / simplicity). It reflects the controller and simulator as of the sweep\'s generation date: re-run the sweep after controller changes before relying on it.'
      : `The wind-transition pass fraction is not scored: ${meta.transitionRobustnessNote || 'the sweep does not cover every evaluated design'} (transitionRobustness dropped from every weight sum).`}`);
    L.push('');
    const pr = (x) => (x && x[1] ? `${x[0]}/${x[1]}` : '—');
    const prs = (x) => (x && x[1] && Number.isFinite(x[2]) ? `${x[2]}/${x[1]}` : '—');
    L.push('Counting rule (lead decision D-G1, src/sim/simulator.js scoreRun): a run passes on its pre-registered mission criteria with no operational-limit or load-factor violation and a valid solution; a DOMAIN-only run (mission criteria met, only a rotor-model-domain flag such as the time-averaged VRS gate, D-G1b) is scored on its mission criteria. "strict" counts the DOMAIN-only runs as fails; a verdict that depends on the transition pass fraction stands only if it holds both ways.');
    L.push('');
    L.push(table(['Design', 'wind 0°', 'wind 90°', 'wind 180°', 'all wind', 'all wind, strict', 'transitionRobustness', 'all cases', 'all cases, strict'], ok.filter((d) => val.rows[d.id]).map((d) => { const r = val.rows[d.id]; return [d.id, pr(r.wind0), pr(r.wind90), pr(r.wind180), pr(r.wind), prs(r.wind), scored ? p2(d.metrics.transitionRobustness) : '—', pr(r.all), prs(r.all)]; })));
    L.push('');
    const ck = meta.transitionRobustnessDG1Check;
    if (scored) {
      L.push(ck
        ? `D-G1 both-ways check (robustness profile re-scored with the strict transition pass fraction): rank 1 with hard fails last ${ck.rank1.scored} → ${ck.rank1.strict} (${ck.stands ? 'verdict stands' : 'NOT established (model domain)'}); score only ${ck.rank1ScoreOnly.scored} → ${ck.rank1ScoreOnly.strict} (${ck.standsScoreOnly ? 'stands' : 'NOT established (model domain)'}). Strict robustness scores: ${ck.ignore.map((x) => `${x.id} ${f(x.score, 1)}`).join(', ')}. The rank-robustness Monte-Carlo uses the D-G1 count.`
        : 'D-G1 both-ways check: no DOMAIN-only wind-transition run, so the strict and D-G1 counts are equal.');
      L.push('');
    }
  }
  L.push('## Notes');
  L.push('');
  L.push(`- Cold-weather policy (tradestudy.js header): pre-warmed pack below ${REQ.enduranceMin} min at ${COLD} °C → hard fail SKY3-008; cold-soaked only → warn (keep packs in an insulated, heated box until take-off).`);
  L.push(`- Gust criterion: worse of the side (90°) and head-on (0°) hover-gust CONTROLLER hold errors (on the navigation estimate, so the GNSS drift common to all designs does not mask the differences; SKY3-009b grades the true drift)${meta.quick ? ' (not flown in --quick: the steady 10 m/s wind hover margin stands in)' : (meta.gustSeeds?.length ?? 0) > 1 ? `, each the mean over ${meta.gustSeeds.length} turbulence seeds (SKY3-009b grades the worst run)` : ''}; log scale from ${REQ.gustHoldFailM} m (score 0) to ${REQ.gustHoldGoalM} m (score 1).`);
  L.push(`- Sensitivity cases: ${SENSITIVITY_CASES.map((c) => c.id).join(', ')}.`);
  L.push(`- Unscored sections (information for the decision, no weight in any profile): hover / transition exposure (already inside the mission energy — scoring it again would double-count it), the conversion-cruise variant (not flown by the presets: endurance, mission energy and scores use airplane-mode cruise; its flown check uses the opt-in control.cruiseTiltDeg) and the prop-pitch matching check (the presets' hand-picked props are what is scored).`);
  L.push(`- transitionRobustness comes from the closed-loop validation sweep file, not from this study's missions; it is ${meta.transitionRobustnessScored ? 'scored (robustness profile only)' : `not scored in this run (${meta.transitionRobustnessNote || '—'})`}.`);
  L.push('');
  return L.join('\n');
}

/**
 * Scores, rank robustness, sensitivity and the factual summary for evaluated designs (slimResult output);
 * returns the plain-data study object written to results.json (buildMarkdown renders it).
 * meta: { quick, env, presets, workers, wallS, samples = 4000 }.
 */
export function assembleStudy(results, meta = {}) {
  // transitionRobustness (closed-loop validation sweep): attached to EVERY valid design or to none (a design without
  // sweep runs would otherwise score 0 on it); without it the criterion drops out of every weight sum
  const tr = meta.validation?.robustness;
  const okIds = results.filter((r) => !r.error).map((r) => r.id);
  // a sweep generated by other code (loadValidationSummary: provenance code hash ≠ current, or none recorded → stale true / null)
  // is not scored unless allowed explicitly; a validation object without the field is taken as given
  const trStale = !!meta.validation && 'stale' in meta.validation && meta.validation.stale !== false;
  const trCovers = !!(tr && okIds.length && okIds.every((id) => tr.rows[id]));
  const trScored = trCovers && (!trStale || !!meta.allowStaleValidation);
  const trNote = !meta.validation ? 'no validation sweep file' : !trCovers ? `the sweep has no steady-wind transition runs for ${okIds.filter((id) => !tr?.rows[id]).join(', ') || 'the evaluated designs'}`
    : !trScored ? `the sweep file is stale (${meta.validation.staleReason || 'code identity unknown'}): re-run node scripts/validate.js --seeds … or pass --allow-stale-validation`
    : trStale ? `scored from a STALE sweep (--allow-stale-validation: ${meta.validation.staleReason || 'code identity unknown'})` : null;
  const designs = results.map((r) => {
    const d = { ...r, hardFails: r.error ? [] : hardFailures(r.metrics) };
    if (trScored && !r.error) d.metrics = { ...r.metrics, transitionRobustness: tr.rows[r.id].fraction, transitionRobustnessRuns: [tr.rows[r.id].passed, tr.rows[r.id].n] };
    return d;
  });
  const valid = designs.filter((r) => !r.error);
  const scores = {};
  for (const [k, p] of Object.entries(WEIGHT_PROFILES)) {
    scores[k] = { label: p.label, weights: { ...p.weights }, rank: scoreDesigns(valid, p.weights, { hardFailMode: 'rank' }), ignore: scoreDesigns(valid, p.weights, { hardFailMode: 'ignore' }) };
  }
  // D-G1 both-ways check: the robustness profile (the only one weighting transitionRobustness) re-scored with the
  // DOMAIN-only wind-transition runs counted as fails; the verdict stands only if rank 1 is the same both ways
  let dg1Check = null;
  if (trScored && valid.some((d) => Number.isFinite(tr.rows[d.id]?.fractionStrict) && tr.rows[d.id].fractionStrict !== tr.rows[d.id].fraction)) {
    const strictDesigns = valid.map((d) => ({ ...d, metrics: { ...d.metrics, transitionRobustness: tr.rows[d.id].fractionStrict ?? tr.rows[d.id].fraction } }));
    const w = WEIGHT_PROFILES.robustness.weights;
    const rk = scoreDesigns(strictDesigns, w, { hardFailMode: 'rank' }), ig = scoreDesigns(strictDesigns, w, { hardFailMode: 'ignore' });
    const top = (l) => l.find((x) => x.rank === 1)?.id ?? null;
    dg1Check = {
      profile: 'robustness', rank: rk, ignore: ig,
      rank1: { scored: top(scores.robustness.rank), strict: top(rk) }, rank1ScoreOnly: { scored: top(scores.robustness.ignore), strict: top(ig) },
    };
    dg1Check.stands = dg1Check.rank1.scored === dg1Check.rank1.strict;
    dg1Check.standsScoreOnly = dg1Check.rank1ScoreOnly.scored === dg1Check.rank1ScoreOnly.strict;
  }
  const rob = valid.length >= 2 ? rankRobustness(valid, { samples: meta.samples ?? 4000 }) : null;
  const sens = valid.length >= 2 ? sensitivityStudy(valid) : null;
  const eff = scores.efficiency ? efficiencyAttribution(valid, scores.efficiency.rank) : null;
  const exposure = valid.length >= 2 ? efficiencyExposure(valid) : null;
  const conversion = conversionCruiseVariant(designs);
  const summary = factualSummary(designs, scores, rob, sens, eff, exposure, conversion);
  const ids = meta.presets || designs.map((d) => d.id);
  return plain({
    meta: {
      generatedAt: new Date().toISOString(), quick: !!meta.quick, env: meta.env || {}, presets: ids, workers: meta.workers ?? 1, wallS: meta.wallS ?? null, node: process.version,
      gustSeeds: meta.gustSeeds ?? null, validation: meta.validation ?? null, transitionRobustnessScored: trScored, transitionRobustnessNote: trNote,
      transitionRobustnessDG1Check: dg1Check,
      provenance: meta.provenance ?? null,
      referenceMission: REFERENCE_MISSION, req: REQ, criteria: CRITERIA, weightProfiles: WEIGHT_PROFILES, sensitivityCases: SENSITIVITY_CASES,
      presetNames: Object.fromEntries(PRESETS.filter((p) => ids.includes(p.id)).map((p) => [p.id, p.name])),
    },
    summary, designs, scores, rankRobustness: rob, sensitivity: sens, efficiencyAttribution: eff, exposure, conversion,
  });
}

/**
 * Lead decision D-G1 (src/sim/simulator.js scoreRun): a flown run is scored on its pre-registered mission criteria; an
 * operational-limit or load-factor violation is never a pass, an invalid (numerical / solver) run or an error never
 * passes, and a run whose only problem is the model domain (DOMAIN only) is scored on its mission criteria. A sweep
 * record's own `pass` is the strict status (DOMAIN-only = fail); it is kept for the D-G1 both-ways check.
 */
export function dg1Pass(r) {
  if (!r || r.status === 'error') return false;
  const sc = scoreRun(r);
  return !!(sc && sc.passIgnoringDomain);
}

/**
 * transitionRobustness under D-G1: tradestudy.windTransitionRobustness on the D-G1 pass of every run, plus the strict
 * count (DOMAIN-only runs as fails) per design as passedStrict / fractionStrict for the both-ways check.
 */
export function windTransitionRobustnessDG1(runs, ids) {
  const list = runs || [];
  const out = windTransitionRobustness(list.map((r) => ({ ...r, pass: dg1Pass(r) })), ids);
  const strict = windTransitionRobustness(list, ids);
  for (const id of Object.keys(out.rows)) Object.assign(out.rows[id], { passedStrict: strict.rows[id].passed, fractionStrict: strict.rows[id].fraction });
  return out;
}

/**
 * Pass counts of the closed-loop validation sweep (docs/validation/robustness-seeds.json, written by
 * `node scripts/validate.js --seeds …`) per preset: steady-wind transition missions (wind0/90/180) and all cases,
 * and `robustness` = windTransitionRobustnessDG1 (D-G1 pass fraction of the wind-transition runs, every seed, with the
 * strict count alongside; counts are [D-G1 passes, runs, strict passes]):
 * assembleStudy scores it as the criterion transitionRobustness when it covers every evaluated design. The study's
 * own missions do not include transitions in wind; this file is the only source. null when the file is missing or
 * unreadable (the criterion is then omitted for all designs).
 */
export function loadValidationSummary(ids, file = path.join(ROOT, 'docs/validation/robustness-seeds.json')) {
  try {
    const v = JSON.parse(fs.readFileSync(file, 'utf8'));
    const rows = {};
    for (const id of ids) {
      const rs = (v.results || []).filter((r) => r.preset === id);
      if (!rs.length) continue;
      // [D-G1 passes, runs, strict passes (DOMAIN-only = fail)]
      const cnt = (pred) => { const l = rs.filter(pred); return [l.filter(dg1Pass).length, l.length, l.filter((r) => r.pass === true).length]; };
      rows[id] = { wind0: cnt((r) => r.case === 'wind0'), wind90: cnt((r) => r.case === 'wind90'), wind180: cnt((r) => r.case === 'wind180'), wind: cnt((r) => /^wind/.test(r.case)), all: cnt(() => true) };
    }
    const st = checkStale(file);
    return Object.keys(rows).length ? {
      file: path.relative(ROOT, file), generated: v.generated ?? null, seeds: v.seeds ?? null, rows, robustness: windTransitionRobustnessDG1(v.results || [], ids),
      codeHash: v.provenance?.codeHash ?? null, gitCommit: v.provenance?.gitCommit ?? null, stale: st.stale, staleReason: st.reason, changedFiles: st.changed,
    } : null;
  } catch { return null; }
}

function parseArgs(argv) {
  const a = { quick: false, out: path.join(ROOT, 'docs/trade-study'), presets: 'all', workers: null, samples: 4000, write: true, tempC: null, gustSeeds: GUST_SEEDS.slice(), conversionCruiseS: CONVERSION_FLOWN_CRUISE_S, spotChecks: SPOT_CHECK_DEFAULT.slice() };
  for (let i = 0; i < argv.length; i++) {
    const k = argv[i];
    const val = () => { const v = argv[++i]; if (v == null) throw new Error(`missing value for ${k}`); return v; };
    if (k === '--quick') a.quick = true;
    else if (k === '--out') a.out = path.resolve(process.cwd(), val());
    else if (k === '--presets') a.presets = val();
    else if (k === '--workers') a.workers = Math.max(1, parseInt(val(), 10) || 1);
    else if (k === '--samples') a.samples = Math.max(100, parseInt(val(), 10) || 4000);
    else if (k === '--temp') a.tempC = parseFloat(val());
    else if (k === '--gust-seeds') { a.gustSeeds = val().split(',').map((x) => parseInt(x, 10)).filter(Number.isFinite); if (!a.gustSeeds.length) throw new Error('--gust-seeds needs a comma-separated list of integers'); }
    else if (k === '--conversion-cruise-s') { a.conversionCruiseS = parseFloat(val()); if (!(a.conversionCruiseS >= 60)) throw new Error('--conversion-cruise-s needs a cruise of at least 60 s'); }
    else if (k === '--spot-checks') { const v = val(); a.spotChecks = v === 'none' ? [] : v.split(',').map((x) => x.trim()).filter(Boolean); }
    else if (k === '--no-write') a.write = false;
    else if (k === '--allow-stale-validation') a.allowStaleValidation = true;
    else if (k === '--help' || k === '-h') a.help = true;
    else throw new Error(`unknown argument ${k}`);
  }
  return a;
}

async function main() {
  let args;
  try { args = parseArgs(process.argv.slice(2)); } catch (e) { process.stderr.write(`${e.message}\n`); process.exit(2); }
  if (args.help) { process.stdout.write(fs.readFileSync(fileURLToPath(import.meta.url), 'utf8').split('\n').slice(0, 17).join('\n') + '\n'); return; }
  const ids = args.presets === 'all' ? PRESET_IDS.slice() : args.presets.split(',').map((s) => s.trim()).filter(Boolean);
  for (const id of ids) if (!PRESET_IDS.includes(id)) { process.stderr.write(`unknown preset '${id}' (known: ${PRESET_IDS.join(', ')})\n`); process.exit(2); }
  const env = args.tempC != null ? { tempC: args.tempC } : {};
  const nWorkers = Math.max(1, Math.min(args.workers ?? Math.max(1, os.cpus().length), ids.length));
  const t0 = Date.now();
  process.stderr.write(`trade study (${args.quick ? 'quick' : `full, gust seeds ${args.gustSeeds.join(',')}`}) for ${ids.length} preset(s) on ${nWorkers} worker(s)\n`);
  const results = await runAll(ids, args.quick, env, nWorkers, (r) => process.stderr.write(`  ${r.error ? 'ERROR' : 'done '} ${String(r.id).padEnd(16)} ${f(r.wallS, 1)} s${r.error ? ` ${r.error.split('\n')[0]}` : ''}\n`), args.gustSeeds, args.conversionCruiseS, args.quick ? [] : args.spotChecks);
  const prov = provenance({ ...SIM_DEFAULTS, quick: args.quick, presets: ids, gustSeeds: args.quick ? [] : args.gustSeeds, seeds: args.quick ? [] : args.gustSeeds, samples: args.samples, conversionCruiseS: args.conversionCruiseS, spotChecks: args.quick ? [] : args.spotChecks, tempC: args.tempC }, { entries: ['scripts/trade-study.js'] });
  const study = assembleStudy(results, { quick: args.quick, env, presets: ids, workers: nWorkers, wallS: (Date.now() - t0) / 1000, samples: args.samples, gustSeeds: args.quick ? [] : args.gustSeeds, validation: loadValidationSummary(ids), allowStaleValidation: !!args.allowStaleValidation, provenance: prov });
  const { summary } = study;
  const valid = study.designs.filter((r) => !r.error);
  const md = buildMarkdown(study);
  if (args.write) {
    fs.mkdirSync(args.out, { recursive: true });
    fs.writeFileSync(path.join(args.out, 'results.json'), JSON.stringify(study, null, 1) + '\n');
    fs.writeFileSync(path.join(args.out, 'results.md'), md + '\n');
    process.stderr.write(`wrote ${path.relative(process.cwd(), path.join(args.out, 'results.md'))} and results.json (${f(study.meta.wallS, 1)} s)\n`);
  }
  // console digest
  const rows = valid.map((r) => { const m = r.metrics; return `${r.id.padEnd(16)} mission ${f(m.missionEnergyWh, 0).padStart(4)} Wh (${m.missionEnergySource})  margin ${sgn(m.batteryMarginPct, 0).padStart(4)} %  endur ${f(m.enduranceMin, 1).padStart(5)} min  cold ${f(m.enduranceColdMin, 1)}/${f(m.enduranceColdWarmMin, 1)}  gust ${f(m.gustHoldErrM, 2)} m  HF ${r.hardFails.map((h) => h.id).join(',') || '-'}`; });
  process.stdout.write(rows.join('\n') + '\n\n' + summary.map((s) => `- ${s}`).join('\n') + '\n');
  if (results.some((r) => r.error)) process.exitCode = 1;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().then(() => process.exit(process.exitCode ?? 0), (e) => { process.stderr.write(`${(e && e.stack) || e}\n`); process.exit(1); });
}
