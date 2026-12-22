// Configuration trade study for every preset: same physics, missions and environment for all designs.
//
//   node scripts/trade-study.js [--quick] [--out docs/trade-study] [--presets all|id1,id2,...] [--workers N]
//                               [--samples N] [--temp C] [--gust-seeds 0,5,9,13] [--no-write]
//
//   full (default) flies, per preset, the transition-test mission (take-off 30 m → hover → front transition →
//                  30 s cruise → back transition → hover → land; flown segment energies feed the reference-mission
//                  energy) and the hover-gust mission from the side (90°) and head-on (0°) — the scenarios of
//                  scripts/validate.js 'gust' / 'gust0' — for each turbulence seed offset of --gust-seeds (default
//                  0,5,9,13 = validate.js --seeds: the gust criterion is the seed mean, SKY3-009b grades the worst
//                  run). ≈ 30–50 s per preset; presets run in worker threads.
//   --quick        trim-only metrics (power curve, endurance incl. the cold corner with pack self-heating,
//                  T/W, steady 10 m/s wind margin, estimated transition / mission energy). ≈ 1 s per preset.
//
// Writes <out>/results.json (all numbers) and <out>/results.md: metrics table, reference-mission energy by
// segment, SKY3 requirement compliance matrix (src/analysis/requirements.js), hard failures, scores and ranks
// under every weight profile (src/analysis/tradestudy.js WEIGHT_PROFILES), rank robustness (Monte-Carlo over
// weights), sensitivity of the efficiency ranking to physical assumptions, and a short factual summary.
// The method (normalisations, hard-fail policy, sampling) is documented in the header of tradestudy.js.

import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { PRESETS, PRESET_IDS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { checkRequirements } from '../src/analysis/requirements.js';
import { coldEnduranceStudy, packThermalModel } from '../src/analysis/performance.js';
import {
  evaluatePreset, scoreDesigns, rankRobustness, sensitivityStudy, hardFailures, efficiencyAttribution,
  WEIGHT_PROFILES, CRITERIA, REQ, REFERENCE_MISSION, SENSITIVITY_CASES, GUST_SEEDS,
} from '../src/analysis/tradestudy.js';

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
  });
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
  const m = r.metrics, ph = cs.soaked.hoverPowerW, pcr = cs.soaked.cruisePowerW;
  const eTr = Number.isFinite(m.transitionEnergyWh) && m.hoverPowerW > 0 && Number.isFinite(ph) ? (m.transitionEnergyWh * ph) / m.hoverPowerW : (m.transitionEnergyWh ?? 0);
  const v = (e) => (e && e.feasible ? e.cruiseMinutes : 0);
  return {
    source: th.source, heatCapJK: th.heatCapJK, hAWK: th.hAWK,
    cases: HA_FACTORS.map((k) => {
      const c = coldEnduranceStudy(model, env, { tempC: cs.tempC, prewarmC: cs.prewarmC, cruiseV: m.cruiseV, pHover: ph, pCruise: pcr, transitionEnergyWh: eTr, thermal: { heatCapJK: th.heatCapJK, hAWK: th.hAWK * k } });
      return { hAFactor: k, hAWK: th.hAWK * k, soakedMin: v(c.soaked), prewarmedMin: v(c.prewarmed), soakedLandC: c.soaked.packTempLandC, prewarmedLandC: c.prewarmed.packTempLandC };
    }),
  };
}

function evaluateOne(id, quick, env, gustSeeds = GUST_SEEDS) {
  const t0 = Date.now();
  try {
    const params = getPreset(id);
    const r = evaluatePreset(params, env, { quick, cache: false, gustSeeds });
    const model = buildVehicle(params);
    const reqs = checkRequirements(model, r.metrics, r.mission);
    const out = slimResult(r, reqs, { coldSensitivity: coldPackSensitivity(model, r, env) });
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
    parentPort.postMessage(evaluateOne(job.id, job.quick, job.env, job.gustSeeds));
  });
}

// ------------------------------------------------------------------------------------------------ main side
async function runAll(ids, quick, env, nWorkers, log, gustSeeds = GUST_SEEDS) {
  if (nWorkers <= 1) return ids.map((id) => { const r = evaluateOne(id, quick, env, gustSeeds); log(r); return r; });
  return new Promise((resolve, reject) => {
    const results = new Array(ids.length);
    let next = 0, done = 0;
    const workers = [];
    const feed = (w) => {
      if (next >= ids.length) { w.postMessage(null); return; }
      w.idx = next++;
      w.postMessage({ id: ids[w.idx], quick, env, gustSeeds });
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
export function factualSummary(designs, scores, rob, sens, eff = null) {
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
  if (g.length) out.push(`Hover gust hold, worse of side / head-on${nS > 1 ? `, mean over ${nS} turbulence seeds (worst single run in brackets)` : ''} (target ${REQ.gustHoldTargetM} m, fail ${REQ.gustHoldFailM} m): ${g.map((d) => `${d.id} ${f(d.metrics.gustHoldErrM, 2)} m${nS > 1 ? ` (${f(d.metrics.gustHoldMaxM, 2)})` : ''}`).join(', ')}.`);
  const wm = by('windMarginWorst', 'high');
  if (wm.length) out.push(`Steady ${REQ.windHoverMs} m/s wind hover thrust margin, worst orientation: ${wm.map((d) => `${d.id} ${p2(d.metrics.windMarginWorst)}`).join(', ')}.`);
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
  return `The efficiency profile's rank 1 (${e.top}, ${f(e.topScore, 1)}) is not the lowest-energy feasible design: ${e.lowestEnergy} needs ${f(e.missionEnergyLowWh, 1)} Wh for the reference mission vs ${f(e.missionEnergyTopWh, 1)} Wh (${sgn(-e.energyGapPct, 1)} %). Score points ${e.top} minus ${e.lowestEnergy}: ${cd}; hover power and transition energy are also inside the mission energy (counted twice). ${e.top} would need less energy only with ${be.join(' or ') || 'no realistic change'}.`;
}

export function buildMarkdown(study) {
  const { meta, designs, scores, rankRobustness: rob, sensitivity: sens, summary } = study;
  const ok = designs.filter((d) => !d.error);
  const L = [];
  L.push('# Configuration trade study — results');
  L.push('');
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
      m.cruiseBestMode && m.cruiseBestMode !== 'fw' && m.cruiseBestSavingW > 0.5 ? `${m.cruiseBestMode} ${f(m.cruiseBestPowerW, 0)} W (−${f(m.cruiseBestSavingW, 0)} W, not flown)` : 'airplane mode',
    ]; }),
  ));
  L.push('');
  L.push('"Best-config cruise": cheapest trimmed configuration at the design speed. "conversion" = Osprey-style partial nacelle tilt on the wing-borne branch; the controller flies (and endurance / mission energy use) airplane mode. Transition Wh = front + back transition, booked to steady cruise speed (the acceleration from the fixed-wing hand-over to the cruise speed included).');
  L.push('');
  const eff = study.efficiencyAttribution;
  if (eff) { L.push(eff.same ? `The efficiency profile's rank 1 (${eff.top}) is also the lowest-energy feasible design.` : `**Efficiency profile vs energy.** ${efficiencySentence(eff)}`); L.push(''); }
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
    ['Design', 'Endur. 15 °C min', 'self-heat min', `${COLD} °C soaked`, 'pre-warmed', 'isothermal', `${REQ.hotC} °C`, 'pack max °C (40 °C)', 'T/W', 'T/W worst', 'bal. T/W worst', 'wind margin worst', 'head face', 'gust side m', 'gust head m', 'gust worst run m', 'complexity', 'transport'],
    ok.map((d) => { const m = d.metrics; return [
      d.id, fm(m.enduranceMin), fm(m.enduranceNominalThermalMin), fm(m.enduranceColdMin), fm(m.enduranceColdWarmMin), fm(m.enduranceColdIsoMin), fm(m.enduranceHotMin), f(m.packTempHotMaxC, 0),
      p2(m.tw), p2(m.twWorst), p2(m.twBalancedWorst), p2(m.windMarginWorst), m.windHeadFace ?? '—', f(m.gustHoldSideM, 2), f(m.gustHoldHeadM, 2), f(m.gustHoldMaxM, 2), f(m.complexityIndex, 2), yn(m.transportOk),
    ]; }),
  ));
  L.push('');
  if (!meta.quick) {
    const nS = meta.gustSeeds?.length ?? 1;
    L.push(`Gust side / head: hover-gust max horizontal hold error (40 s in 6.5 m/s mean wind + Dryden + 3.5 m/s gust from 90° / 0°)${nS > 1 ? `, MEAN over ${nS} turbulence seed offsets (${meta.gustSeeds.join(', ')}; = validate.js --seeds); "worst run" = worst single run over both directions and seeds (graded by SKY3-009b)` : ''}.`);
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
  L.push(`Criteria: ${crit.map((c) => `${c} = ${CRITERIA[c].label} (${CRITERIA[c].key}, ${CRITERIA[c].norm}${CRITERIA[c].norm === 'threshold' ? ` ${CRITERIA[c].threshold} → ${CRITERIA[c].goal}` : CRITERIA[c].norm.endsWith('olerance') ? ` ${CRITERIA[c].limit} → ${CRITERIA[c].goal} ${CRITERIA[c].unit}` : ''})`).join('; ')}.`);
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
    L.push('## Cross-reference: closed-loop validation sweep (not scored)');
    L.push('');
    L.push(`From \`${val.file}\` (generated ${val.generated ?? '—'}, seeds ${(val.seeds || []).join(', ') || '—'}): passed runs / runs. The study's own missions are calm transitions and hover gusts; transition missions in 6.5 m/s steady wind with turbulence (wind from 0° / 90° / 180°) are not part of the scores.`);
    L.push('');
    const pr = (x) => (x && x[1] ? `${x[0]}/${x[1]}` : '—');
    L.push(table(['Design', 'wind 0°', 'wind 90°', 'wind 180°', 'all wind', 'all cases'], ok.filter((d) => val.rows[d.id]).map((d) => { const r = val.rows[d.id]; return [d.id, pr(r.wind0), pr(r.wind90), pr(r.wind180), pr(r.wind), pr(r.all)]; })));
    L.push('');
  }
  L.push('## Notes');
  L.push('');
  L.push(`- Cold-weather policy (tradestudy.js header): pre-warmed pack below ${REQ.enduranceMin} min at ${COLD} °C → hard fail SKY3-008; cold-soaked only → warn (keep packs in an insulated, heated box until take-off).`);
  L.push(`- Gust criterion: worse of the side (90°) and head-on (0°) hover-gust hold errors${meta.quick ? ' (not flown in --quick: the steady 10 m/s wind hover margin stands in)' : (meta.gustSeeds?.length ?? 0) > 1 ? `, each the mean over ${meta.gustSeeds.length} turbulence seeds (SKY3-009b grades the worst run)` : ''}; log scale from ${REQ.gustHoldFailM} m (score 0) to ${REQ.gustHoldGoalM} m (score 1).`);
  L.push(`- Sensitivity cases: ${SENSITIVITY_CASES.map((c) => c.id).join(', ')}.`);
  L.push('');
  return L.join('\n');
}

/**
 * Scores, rank robustness, sensitivity and the factual summary for evaluated designs (slimResult output);
 * returns the plain-data study object written to results.json (buildMarkdown renders it).
 * meta: { quick, env, presets, workers, wallS, samples = 4000 }.
 */
export function assembleStudy(results, meta = {}) {
  const designs = results.map((r) => ({ ...r, hardFails: r.error ? [] : hardFailures(r.metrics) }));
  const valid = designs.filter((r) => !r.error);
  const scores = {};
  for (const [k, p] of Object.entries(WEIGHT_PROFILES)) {
    scores[k] = { label: p.label, weights: { ...p.weights }, rank: scoreDesigns(valid, p.weights, { hardFailMode: 'rank' }), ignore: scoreDesigns(valid, p.weights, { hardFailMode: 'ignore' }) };
  }
  const rob = valid.length >= 2 ? rankRobustness(valid, { samples: meta.samples ?? 4000 }) : null;
  const sens = valid.length >= 2 ? sensitivityStudy(valid) : null;
  const eff = scores.efficiency ? efficiencyAttribution(valid, scores.efficiency.rank) : null;
  const summary = factualSummary(designs, scores, rob, sens, eff);
  const ids = meta.presets || designs.map((d) => d.id);
  return plain({
    meta: {
      generatedAt: new Date().toISOString(), quick: !!meta.quick, env: meta.env || {}, presets: ids, workers: meta.workers ?? 1, wallS: meta.wallS ?? null, node: process.version,
      gustSeeds: meta.gustSeeds ?? null, validation: meta.validation ?? null,
      referenceMission: REFERENCE_MISSION, req: REQ, criteria: CRITERIA, weightProfiles: WEIGHT_PROFILES, sensitivityCases: SENSITIVITY_CASES,
      presetNames: Object.fromEntries(PRESETS.filter((p) => ids.includes(p.id)).map((p) => [p.id, p.name])),
    },
    summary, designs, scores, rankRobustness: rob, sensitivity: sens, efficiencyAttribution: eff,
  });
}

/**
 * Pass counts of the closed-loop validation sweep (docs/validation/robustness-seeds.json, written by
 * `node scripts/validate.js --seeds …`) per preset: steady-wind transition missions (wind0/90/180) and all cases.
 * Not scored — a cross-reference for the reader (transition robustness in 6.5 m/s wind is not part of the study's
 * missions). null when the file is missing or unreadable.
 */
export function loadValidationSummary(ids, file = path.join(ROOT, 'docs/validation/robustness-seeds.json')) {
  try {
    const v = JSON.parse(fs.readFileSync(file, 'utf8'));
    const rows = {};
    for (const id of ids) {
      const rs = (v.results || []).filter((r) => r.preset === id);
      if (!rs.length) continue;
      const cnt = (pred) => { const l = rs.filter(pred); return [l.filter((r) => r.pass).length, l.length]; };
      rows[id] = { wind0: cnt((r) => r.case === 'wind0'), wind90: cnt((r) => r.case === 'wind90'), wind180: cnt((r) => r.case === 'wind180'), wind: cnt((r) => /^wind/.test(r.case)), all: cnt(() => true) };
    }
    return Object.keys(rows).length ? { file: path.relative(ROOT, file), generated: v.generated ?? null, seeds: v.seeds ?? null, rows } : null;
  } catch { return null; }
}

function parseArgs(argv) {
  const a = { quick: false, out: path.join(ROOT, 'docs/trade-study'), presets: 'all', workers: null, samples: 4000, write: true, tempC: null, gustSeeds: GUST_SEEDS.slice() };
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
    else if (k === '--no-write') a.write = false;
    else if (k === '--help' || k === '-h') a.help = true;
    else throw new Error(`unknown argument ${k}`);
  }
  return a;
}

async function main() {
  let args;
  try { args = parseArgs(process.argv.slice(2)); } catch (e) { process.stderr.write(`${e.message}\n`); process.exit(2); }
  if (args.help) { process.stdout.write(fs.readFileSync(fileURLToPath(import.meta.url), 'utf8').split('\n').slice(0, 14).join('\n') + '\n'); return; }
  const ids = args.presets === 'all' ? PRESET_IDS.slice() : args.presets.split(',').map((s) => s.trim()).filter(Boolean);
  for (const id of ids) if (!PRESET_IDS.includes(id)) { process.stderr.write(`unknown preset '${id}' (known: ${PRESET_IDS.join(', ')})\n`); process.exit(2); }
  const env = args.tempC != null ? { tempC: args.tempC } : {};
  const nWorkers = Math.max(1, Math.min(args.workers ?? Math.max(1, os.cpus().length), ids.length));
  const t0 = Date.now();
  process.stderr.write(`trade study (${args.quick ? 'quick' : `full, gust seeds ${args.gustSeeds.join(',')}`}) for ${ids.length} preset(s) on ${nWorkers} worker(s)\n`);
  const results = await runAll(ids, args.quick, env, nWorkers, (r) => process.stderr.write(`  ${r.error ? 'ERROR' : 'done '} ${String(r.id).padEnd(16)} ${f(r.wallS, 1)} s${r.error ? ` ${r.error.split('\n')[0]}` : ''}\n`), args.gustSeeds);
  const study = assembleStudy(results, { quick: args.quick, env, presets: ids, workers: nWorkers, wallS: (Date.now() - t0) / 1000, samples: args.samples, gustSeeds: args.quick ? [] : args.gustSeeds, validation: loadValidationSummary(ids) });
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
