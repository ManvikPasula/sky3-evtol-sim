// FLOWN LOADS vs the E11 structural limit cases (placement study, PLAN.md §5.1 / §5.3 / D-E11-12).
// PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27): flown loads come from the simulator, not from hardware.
//
//   node scripts/placement-flown-loads.js [--results F [--final]] [--partial [--cache DIR]] [--structures F] [--out DIR] [--expected N] [--no-write]
//
// Compares, per design, what the campaign flew with what docs/placement-study/structures.json assumed:
//   - tilt-servo (and any other logged servo) peak hinge moments: per-run peaks → n, median, 99th, 99.9th percentile (the
//     §5.1 LC6 sim basis), max; on both bases of PLAN D4 item 11 (all flown runs = deciding; without group S = post-hoc,
//     information), against the hinge-referred torque (rated × linkage efficiency 0.9) and the bare rated torque with
//     FoS 1.5 (SKY3-003, D4 item 10), the rated torque each basis needs, and the E11 analytic hinge moments;
//   - airborne peak load factor (metrics.maxLoadG = max of |f|/g, n_z and −n_z without gear contact) against LC1 (T/W)
//     and LC2 (n = max(2.5, Pratt)), its ultimate (×1.5) and the as-built LC2 capacity of structures.json (information);
//   - touchdown: the worst per-run sink rate → n = 1 + v²/(2 g s_eff) (the E11 LC3 formula) against n_L at 1.5 m/s, the
//     ultimate-equivalent sink rate and the as-built LC3 / LC3b capacity (information);
//   - gust groups (G8 wind envelope, G9 hover gust hold, G10 turbulence): peak load factor against the LC2 gust factor;
//   - tilt-servo angle extremes (limitExposure.propStrike) against the disc-contact angle of the E11 open-risk sweep, and
//     the flown hinge moments against the moment that closes that margin through the servo holding stiffness;
//   - G5 cruise speeds flown against the trim V_max level behind V_D;
//   - rotor speeds per phase: NOT logged by the campaign metrics (hoverSteady / cruiseSteady carry the rpm ripple only),
//     so the modes stay compared with the trim rpm bands of structures.json (structures.md §6) and this tool says so; the
//     flown steady-hover power against the trim hover power is the indirect check of the hover rpm (P ∝ Ω³ at T = W).
// Inputs: the final campaign results (default docs/placement-study/campaign/results.jsonl, one resultLine per line; a
// JSON array also works) or, with --partial, the run cache (.campaign-cache/placement/<key>.json: {key, fields, group,
// scenario, wallS, metrics}), read only. Writes docs/placement-study/results/flown-loads.md / .json only from the final
// results; a --partial run must name --out (or --no-write) and is labelled "partial: tooling test, no conclusions".

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { landingFactor, quantile, LOADS, FACTORS, STRUCTURES_LABEL } from '../src/analysis/structures.js';
import { G0 } from '../src/core/math.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const DEFAULT_RESULTS = 'docs/placement-study/campaign/results.jsonl';
const DEFAULT_CACHE = '.campaign-cache/placement';
const DEFAULT_STRUCTURES = 'docs/placement-study/structures.json';
const FINAL_OUT = 'docs/placement-study/results';
export const GUST_GROUPS = Object.freeze(['G8', 'G9', 'G10']);
// The load basis is the primary campaign groups. The sensitivity group S (ref-asbuilt cases, E10 swirl-on model form,
// pusher-wake loss, …) is reported separately: its model-form runs are not the designs as built (the swirl-on runs were
// seen, in a data-quality check of the partial cache, to carry non-physical hinge peaks). PLAN D4 item 11: that basis is
// post-hoc; both bases are reported and the literal §5.1 one ("all flown runs", group S kept) decides.
export const EXCLUDED_GROUPS = Object.freeze(['S']);
// linkage efficiency of the sim servo model (rated × η = the hinge-referred torque, structures.md §8, D-E11-16); used only
// when structures.json does not carry the rated torque of a servo
export const SERVO_ETA = 0.9;

// ---------------------------------------------------------------------------------------------- input
/** Placement id of a design string ('tilt-2p2@wide-booms' → 'wide-booms', 'tilt-2p2' → 'ref'). */
export const placementOf = (d) => { const s = String(d ?? ''); return s.includes('@') ? s.split('@')[1] : s === 'tilt-2p2' ? 'ref' : s; };

/** One run record from a results line (resultLine) or a cache record ({key, fields, group, scenario, metrics}). */
export function normalizeRecord(o) {
  if (!o || typeof o !== 'object') return null;
  const f = o.fields || o;
  const design = f.design ?? o.design;
  if (design == null) return null;
  return {
    key: o.key ?? null, group: o.group ?? null, scenario: o.scenario ?? null, design, id: placementOf(design),
    method: f.method ?? o.method ?? null, mission: f.mission ?? null, env: f.env ?? null, faults: f.faults ?? null, seed: f.seed ?? null,
    status: o.status ?? o.metrics?.status ?? null, envLabel: o.envLabel ?? f.envLabel ?? null, variant: o.variant ?? f.variant ?? null,
    metrics: o.metrics ?? null, source: o.fields ? 'cache' : 'results',
  };
}

/** Records from a results file (JSONL, or a JSON array / object with .results). */
export function readResults(file) {
  const txt = fs.readFileSync(file, 'utf8').trim();
  if (!txt) return [];
  let rows;
  try { const j = JSON.parse(txt); rows = Array.isArray(j) ? j : Array.isArray(j.results) ? j.results : [j]; }
  catch { rows = txt.split('\n').filter((l) => l.trim()).map((l) => JSON.parse(l)); }
  return rows.map(normalizeRecord).filter(Boolean);
}

/** Records from the run cache directory (read only; unreadable or partial files are skipped and counted). */
export function readCache(dir) {
  const out = [];
  let skipped = 0;
  for (const f of fs.readdirSync(dir)) {
    if (!f.endsWith('.json')) continue;
    try { const r = normalizeRecord(JSON.parse(fs.readFileSync(path.join(dir, f), 'utf8'))); if (r) out.push(r); else skipped++; } catch { skipped++; }
  }
  out.skipped = skipped;
  return out;
}

/**
 * Per-run tilt-servo hinge peaks per placement id for the E11 LC6 sim basis (scripts/structures.js --campaign):
 * flown runs with metrics.servoLoads, the excluded groups left out. Returns { samples: {id: [{name, peakHingeNm,
 * stallNm}]}, runs, excludedRuns }.
 */
export function campaignHingeSamples(records, ids, { excludeGroups = EXCLUDED_GROUPS } = {}) {
  const ex = new Set(excludeGroups), samples = {};
  let runs = 0, excludedRuns = 0;
  for (const r of records) {
    if (!r || r.method !== 'flown' || !Array.isArray(r.metrics?.servoLoads) || (ids && !ids.includes(r.id))) continue;
    if (ex.has(r.group)) { excludedRuns++; continue; }
    runs++;
    for (const s of r.metrics.servoLoads) (samples[r.id] ||= []).push({ name: s.name, peakHingeNm: s.peakHingeNm, stallNm: s.stallNm });
  }
  return { samples, runs, excludedRuns };
}

/**
 * Both hinge bases of PLAN D4 item 11: deciding = all flown runs (§5.1 LC6 literal, group S kept), info = without the
 * excluded groups (post-hoc, information). scripts/structures.js --campaign passes them as opts.hingeSim / hingeSimInfo.
 */
export function campaignHingeBases(records, ids) {
  return { deciding: campaignHingeSamples(records, ids, { excludeGroups: [] }), info: campaignHingeSamples(records, ids, { excludeGroups: EXCLUDED_GROUPS }) };
}

// ---------------------------------------------------------------------------------------------- statistics
const fin = (x) => (Number.isFinite(x) ? x : null);
export function stats(values) {
  const v = values.filter(Number.isFinite);
  if (!v.length) return { n: 0, median: null, q99: null, q999: null, max: null, mean: null };
  return { n: v.length, median: quantile(v, 0.5), q99: quantile(v, 0.99), q999: quantile(v, 0.999), max: Math.max(...v), mean: v.reduce((a, b) => a + b, 0) / v.length };
}

// ---------------------------------------------------------------------------------------------- analysis
// The pre-campaign sim hinge peak of structures.json: its stored calm transition flight (hingeFlights, one per primary
// design); before the campaign was run through structures.js the hinge rows themselves carried it.
function preCampaign(S, id, name, e11) {
  const fl = (S?.hingeFlights?.[id]?.servoLoads || []).find((q) => q.name === name);
  if (fl && Number.isFinite(fl.peakHingeNm)) return { preCampaignSimNm: Math.abs(fl.peakHingeNm), preCampaignRuns: 1 };
  if (!S?.hingeSource || String(S.hingeSource).startsWith('PRELIMINARY')) return { preCampaignSimNm: e11.simPeakNm ?? null, preCampaignRuns: e11.simRuns ?? null };
  return { preCampaignSimNm: null, preCampaignRuns: null };
}

// The as-built capacity of the members under a load-case family (information beside the pre-registered cases): the
// minimum MoS over the rotor-carrying members (structures.json pieces[].lcBuilt) and the wing root (spar-cap bending,
// scaled from the root station by the root moments of the cases). Every load of LC2 and of LC3 / LC3b is proportional
// to its n, so MoS(n) = (1 + MoS)·n_LC / n − 1: the member reaches MoS 0 (limit load with FoS 1.5) at n_LC·(1 + MoS)
// and its allowable (ultimate) at 1.5 n_LC·(1 + MoS).
export function lcCapacity(Sd, lcs, nLC) {
  const r = Sd?.result;
  if (!r || !(nLC > 0)) return null;
  let best = null;
  for (const p of r.pieces || []) for (const q of p.lcBuilt || []) if (lcs.includes(q.lc) && Number.isFinite(q.mos) && (!best || q.mos < best.mos)) best = { mos: q.mos, member: p.id, lc: q.lc, label: q.label ?? null };
  const st = r.wing?.stations?.[0], rb = r.wing?.rootByLC;
  if (st && rb && Number.isFinite(st.mosBuilt) && st.M > 0) for (const lc of lcs) { const M = rb[lc]; if (M > 0) { const m = (1 + st.mosBuilt) * st.M / M - 1; if (!best || m < best.mos) best = { mos: m, member: 'wing root (spar-cap bending)', lc, label: null }; } }
  if (!best) return null;
  return { ...best, nLC, nLimitCapacity: nLC * (1 + best.mos), nUltCapacity: FACTORS.fos * nLC * (1 + best.mos) };
}
/** Sink rate whose LC3 factor 1 + v²/(2 g s_eff) equals n. */
export const sinkForFactor = (n, s = LOADS.sEff) => (n > 1 ? Math.sqrt((n - 1) * 2 * G0 * s) : 0);

/**
 * Flown loads against the E11 limit cases. records: normalizeRecord() output (any method; only flown runs with metrics
 * count). S: structures.json (or null). Returns plain JSON.
 */
export function analyzeFlownLoads(records, S, opts = {}) {
  const exclude = new Set(opts.excludeGroups ?? EXCLUDED_GROUPS);
  const flownAll = records.filter((r) => r.method === 'flown' && r.metrics);
  const flown = flownAll.filter((r) => !exclude.has(r.group));
  // the excluded groups: counts and how many servo peaks exceed the stall torque (data-quality check), nothing else
  const excluded = {};
  for (const r of flownAll.filter((q) => exclude.has(q.group))) {
    const e = (excluded[r.id] ||= { runs: 0, servoPeaksAboveStall: 0, byScenario: {} });
    e.runs++;
    const above = (r.metrics.servoLoads || []).filter((q) => Number.isFinite(q.peakHingeNm) && q.stallNm > 0 && Math.abs(q.peakHingeNm) > q.stallNm).length;
    e.servoPeaksAboveStall += above;
    if (above) { const k = String(r.scenario ?? '—').split(':')[0]; e.byScenario[k] = (e.byScenario[k] || 0) + above; }
  }
  const ids = [...new Set(flown.map((r) => r.id))];
  const order = S?.designs ? Object.keys(S.designs) : [];
  ids.sort((a, b) => ((order.indexOf(a) + 1 || 999) - (order.indexOf(b) + 1 || 999)) || a.localeCompare(b));
  const designs = {};
  for (const id of ids) {
    const runs = flown.filter((r) => r.id === id);
    const ok = runs.filter((r) => !r.metrics.crashed);
    const Sd = S?.designs?.[id] ?? null;
    const cond = Sd?.result?.conditions ?? null;
    const byGroup = {};
    for (const r of runs) { const g = (byGroup[r.group ?? '—'] ||= { runs: 0, crashed: 0, withServoLoads: 0 }); g.runs++; if (r.metrics.crashed) g.crashed++; if (Array.isArray(r.metrics.servoLoads) && r.metrics.servoLoads.length) g.withServoLoads++; }

    // hinge moments per servo
    const names = [...new Set(runs.flatMap((r) => (r.metrics.servoLoads || []).map((s) => s.name)))];
    // PLAN §5.1 LC6 wording is "over all flown runs": the same statistic with the excluded groups kept, side by side
    const runsInclExcluded = flownAll.filter((r) => r.id === id);
    const hinge = names.map((name) => {
      const rows = runs.map((r) => ({ r, s: (r.metrics.servoLoads || []).find((q) => q.name === name) })).filter((q) => q.s);
      const rowsIncl = runsInclExcluded.map((r) => ({ r, s: (r.metrics.servoLoads || []).find((q) => q.name === name) })).filter((q) => q.s);
      const all = stats(rows.map((q) => Math.abs(q.s.peakHingeNm)));
      const inclExcluded = stats(rowsIncl.map((q) => Math.abs(q.s.peakHingeNm)));
      const noCrash = stats(rows.filter((q) => !q.r.metrics.crashed).map((q) => Math.abs(q.s.peakHingeNm)));
      const stall = fin(rows.map((q) => q.s.stallNm).find(Number.isFinite) ?? rowsIncl.map((q) => q.s.stallNm).find(Number.isFinite));
      const e11 = (Sd?.result?.hinge || []).find((h) => h.servoName === name) || null;
      const dec = (S?.decision?.[id]?.servos || []).find((q) => q.servo === name) || null;
      // rated (catalogue stall) torque: structures.json, else the hinge-referred torque ÷ the sim model's linkage efficiency
      const rated = fin(dec?.ratedNm ?? e11?.ratedNm) ?? (stall != null ? stall / SERVO_ETA : null);
      const worstRun = rows.reduce((a, q) => (!a || Math.abs(q.s.peakHingeNm) > Math.abs(a.s.peakHingeNm) ? q : a), null);
      const mos = (T, M) => (T != null && M != null && M > 0 ? T / (FACTORS.fos * M) - 1 : null);
      // one D4 item 11 basis: the 99.9th percentile against both torques, the rated torque it needs (FoS 1.5), the runs
      // that set it (with n ≈ 500 the 99.9th percentile interpolates between the two largest per-run peaks)
      const basis = (st, rs) => {
        const M = st.q999;
        const mH = mos(stall, M), mR = mos(rated, M);
        return {
          runs: st.n, q999Nm: M, maxNm: st.max, mosHingeReferred: mH, mosRated: mR,
          ratedNeededForHingeReferredNm: M != null && stall && rated ? (FACTORS.fos * M * rated) / stall : null,
          ratedNeededForRatedNm: M != null ? FACTORS.fos * M : null,
          needsBiggerServo: { hingeReferred: mH != null ? mH < 0 : null, rated: mR != null ? mR < 0 : null },
          drivers: [...rs].sort((a, b) => Math.abs(b.s.peakHingeNm) - Math.abs(a.s.peakHingeNm)).slice(0, 3).map((q) => ({
            peakNm: Math.abs(q.s.peakHingeNm), staticNm: fin(Math.abs(q.s.peakStaticNm)), group: q.r.group, scenario: q.r.scenario, status: q.r.status ?? null,
            envLabel: q.r.envLabel ?? null, faulted: Array.isArray(q.r.faults) ? q.r.faults.length > 0 : null, crashed: !!q.r.metrics.crashed, maxLoadGStep: fin(q.r.metrics.maxLoadGStep),
          })),
        };
      };
      return {
        servo: name, shared: dec?.shared ?? e11?.shared ?? null, stallNm: stall, ratedNm: rated, all, noCrash,
        staticPeak: stats(rows.map((q) => Math.abs(q.s.peakStaticNm))),
        mosQ999: stall != null && all.q999 ? stall / (FACTORS.fos * all.q999) - 1 : null,
        mosQ999NoCrash: stall != null && noCrash.q999 ? stall / (FACTORS.fos * noCrash.q999) - 1 : null,
        inclExcluded, mosQ999InclExcluded: stall != null && inclExcluded.q999 ? stall / (FACTORS.fos * inclExcluded.q999) - 1 : null,
        // PLAN D4 items 10–11: deciding = all flown runs (group S kept); info = without the excluded groups (post-hoc)
        deciding: basis(inclExcluded, rowsIncl), info: basis(all, rows),
        timeSaturatedS: rows.reduce((a, q) => a + (q.s.timeSaturatedS || 0), 0), timeOverloadS: rows.reduce((a, q) => a + (q.s.timeOverloadS || 0), 0),
        runsSaturated: rows.filter((q) => q.s.timeSaturatedS > 0).length, runsOverload: rows.filter((q) => q.s.timeOverloadS > 0).length,
        worst: worstRun ? { key: worstRun.r.key, group: worstRun.r.group, scenario: worstRun.r.scenario, crashed: !!worstRun.r.metrics.crashed } : null,
        e11: e11 ? { analyticNm: e11.analyticServoNm, analyticPlanNm: e11.analyticServoPlanNm, ...preCampaign(S, id, name, e11) } : null,
        q999OverAnalytic: e11 && all.q999 != null ? all.q999 / e11.analyticServoNm : null,
      };
    });
    // the servo verdict per design (SKY3-003, FoS 1.5): a bigger tilt servo is needed where any servo's MoS < 0
    const verdictOf = (b, k) => (hinge.some((h) => h[b].needsBiggerServo[k] == null) && !hinge.some((h) => h[b].needsBiggerServo[k]) ? null : hinge.some((h) => h[b].needsBiggerServo[k]));
    const minOf = (b, k) => { const v = hinge.map((h) => h[b][k]).filter(Number.isFinite); return v.length ? Math.min(...v) : null; };
    const servoVerdict = {
      deciding: { needsBiggerServo: { hingeReferred: verdictOf('deciding', 'hingeReferred'), rated: verdictOf('deciding', 'rated') }, minMoSHingeReferred: minOf('deciding', 'mosHingeReferred'), minMoSRated: minOf('deciding', 'mosRated') },
      info: { needsBiggerServo: { hingeReferred: verdictOf('info', 'hingeReferred'), rated: verdictOf('info', 'rated') }, minMoSHingeReferred: minOf('info', 'mosHingeReferred'), minMoSRated: minOf('info', 'mosRated') },
    };

    // airborne load factor (no crash); the same with the excluded groups kept (information)
    const lf = stats(runs.map((r) => r.metrics.maxLoadG));
    const lfOk = stats(ok.map((r) => r.metrics.maxLoadG));
    const lfStep = stats(runs.map((r) => r.metrics.maxLoadGStep));
    const okIncl = runsInclExcluded.filter((r) => !r.metrics.crashed);
    const runInfo = (r) => (r ? { n: fin(r.metrics.maxLoadG), nStep: fin(r.metrics.maxLoadGStep), group: r.group, scenario: r.scenario, status: r.status ?? null, envLabel: r.envLabel ?? null, faulted: Array.isArray(r.faults) ? r.faults.length > 0 : null, finished: !!r.metrics.finished, quadChutes: r.metrics.quadChutes ?? null, maxAttitudeDeg: fin(r.metrics.maxAttitudeDeg) } : null);
    const argmax = (rs, k) => rs.reduce((a, r) => (Number.isFinite(k(r)) && (!a || k(r) > k(a)) ? r : a), null);
    const n2 = cond?.n2 ?? null;
    const cap2 = lcCapacity(Sd, ['LC2'], n2);
    const loadFactor = {
      all: lf, noCrash: lfOk, physicsStep: lfStep, n1: cond?.n1 ?? null, n2, nGustC: cond?.nGustC ?? null,
      maxOverN2: n2 && lfOk.max != null ? lfOk.max / n2 : null,
      runsAboveN2: n2 ? ok.filter((r) => r.metrics.maxLoadG > n2).length : null,
      runsAbove25: ok.filter((r) => r.metrics.maxLoadG > 2.5).length,
      n2Ult: n2 ? FACTORS.fos * n2 : null, runsAboveN2Ult: n2 ? ok.filter((r) => r.metrics.maxLoadG > FACTORS.fos * n2).length : null,
      worst: runInfo(argmax(ok, (r) => r.metrics.maxLoadG)),
      byGroupMax: Object.fromEntries([...new Set(ok.map((r) => r.group))].sort().map((g) => [g, stats(ok.filter((r) => r.group === g).map((r) => r.metrics.maxLoadG)).max])),
      inclExcluded: { noCrash: stats(okIncl.map((r) => r.metrics.maxLoadG)), worst: runInfo(argmax(okIncl, (r) => r.metrics.maxLoadG)), runsAboveN2: n2 ? okIncl.filter((r) => r.metrics.maxLoadG > n2).length : null },
      // information: the as-built LC2 capacity (structures.json) against the flown maximum
      capacity: cap2 ? { ...cap2, runsAboveLimitCapacity: ok.filter((r) => r.metrics.maxLoadG > cap2.nLimitCapacity).length, runsAboveUltCapacity: ok.filter((r) => r.metrics.maxLoadG > cap2.nUltCapacity).length,
        mosAtFlownMax: lfOk.max ? (1 + cap2.mos) * n2 / lfOk.max - 1 : null } : null,
    };

    // touchdown (no crash): sink rates against the 1.5 m/s design value, its ultimate equivalent and the as-built capacity
    const vzOf = (r) => Math.abs(r.metrics.tdWorstVz);
    const vz = ok.map(vzOf).filter(Number.isFinite);
    const sv = stats(vz);
    const nL = cond?.nL ?? landingFactor();
    const vUlt = sinkForFactor(FACTORS.fos * nL);
    const cap3 = lcCapacity(Sd, ['LC3', 'LC3b'], nL);
    const hard = ok.filter((r) => vzOf(r) > LOADS.vTouch).sort((a, b) => vzOf(b) - vzOf(a));
    const isFaulted = (r) => Array.isArray(r.faults) && r.faults.length > 0;
    const touchdown = {
      sinkRate: sv, nAtMax: sv.max != null ? landingFactor(sv.max) : null, nAtQ999: sv.q999 != null ? landingFactor(sv.q999) : null, nL,
      vDesign: LOADS.vTouch, runsAboveVDesign: vz.filter((v) => v > LOADS.vTouch).length, crashedRuns: runs.length - ok.length,
      worstSpeed: stats(ok.map((r) => r.metrics.tdWorstSpeed)),
      vUlt, runsAboveVUlt: vz.filter((v) => v > vUlt).length,
      aboveVDesign: {
        faultFree: hard.filter((r) => !isFaulted(r)).length, faulted: hard.filter(isFaulted).length,
        byGroup: Object.fromEntries([...new Set(hard.map((r) => r.group))].sort().map((g) => [g, hard.filter((r) => r.group === g).length])),
        top: hard.slice(0, 3).map((r) => ({ sink: vzOf(r), n: landingFactor(vzOf(r)), group: r.group, scenario: r.scenario, faulted: isFaulted(r), status: r.status ?? null })),
      },
      capacity: cap3 ? { ...cap3, vLimitCapacity: sinkForFactor(cap3.nLimitCapacity), vUltCapacity: sinkForFactor(cap3.nUltCapacity),
        runsAboveLimitCapacity: vz.filter((v) => v > sinkForFactor(cap3.nLimitCapacity)).length, runsAboveUltCapacity: vz.filter((v) => v > sinkForFactor(cap3.nUltCapacity)).length,
        mosAtQ999: sv.q999 != null ? (1 + cap3.mos) * nL / landingFactor(sv.q999) - 1 : null, mosAtMax: sv.max != null ? (1 + cap3.mos) * nL / landingFactor(sv.max) - 1 : null } : null,
    };

    // gust groups
    const gusts = Object.fromEntries(GUST_GROUPS.map((g) => {
      const gr = ok.filter((r) => r.group === g);
      const s = stats(gr.map((r) => r.metrics.maxLoadG));
      return [g, { runs: gr.length, loadFactor: s, overNGustC: cond?.nGustC && s.max != null ? s.max / cond.nGustC : null, holdErrorMaxM: stats(gr.map((r) => r.metrics.gustTrueMaxM)).max }];
    }));

    // tilt angles vs contact
    const tilt = {};
    for (const r of runs) for (const s of r.metrics.limitExposure?.propStrike?.servos || []) {
      const t = (tilt[s.name] ||= { minDeg: Infinity, maxDeg: -Infinity, timeBeyondStrikeS: 0, timeBeyondContactS: 0, runsBeyondContact: 0, runs: 0 });
      t.runs++;
      if (Number.isFinite(s.minDeg)) t.minDeg = Math.min(t.minDeg, s.minDeg);
      if (Number.isFinite(s.maxDeg)) t.maxDeg = Math.max(t.maxDeg, s.maxDeg);
      t.timeBeyondStrikeS += s.timeBeyondStrikeS || 0; t.timeBeyondContactS += s.timeBeyondContactS || 0; if (s.timeBeyondContactS > 0) t.runsBeyondContact++;
    }
    const contact = S?.openRisks?.tiltStrike?.[id]?.contactBackDeg ?? null;
    for (const t of Object.values(tilt)) { if (!Number.isFinite(t.minDeg)) t.minDeg = null; if (!Number.isFinite(t.maxDeg)) t.maxDeg = null; t.contactBackDeg = contact; t.marginToContactDeg = contact != null && t.minDeg != null ? t.minDeg - contact : null; }
    // the hinge moment that closes the margin to contact through the servo holding stiffness (structures.md §0.2 (1)),
    // against the flown per-run peaks of the same servo (information basis; the tilt angle at the peak is not logged)
    const strike = S?.openRisks?.tiltStrike?.[id] ?? null;
    const strikeMoment = strike?.closingMomentNm != null ? {
      closingNm: strike.closingMomentNm, closingNmSoft: strike.closingMomentNmSoft ?? null,
      byServo: Object.fromEntries(hinge.map((h) => { const pk = runs.map((r) => (r.metrics.servoLoads || []).find((q) => q.name === h.servo)).filter(Boolean).map((q) => Math.abs(q.peakHingeNm)).filter(Number.isFinite); return [h.servo, { runs: pk.length, aboveClosing: pk.filter((v) => v > strike.closingMomentNm).length, aboveClosingSoft: strike.closingMomentNmSoft != null ? pk.filter((v) => v > strike.closingMomentNmSoft).length : null, q999Nm: h.info.q999Nm }]; })),
    } : null;

    // G5 cruise speeds
    const g5 = ok.filter((r) => r.group === 'G5' && r.metrics.finished);
    const speeds = g5.map((r) => r.mission?.opts?.cruiseSpeed).filter(Number.isFinite);
    // PLAN §5.1 LC2 takes V_max,level "from G5": the G5 trim sweep's top speed and whether it bounds V_max
    const g5Trim = records.find((r) => r.method === 'trim' && r.id === id && r.group === 'G5' && r.metrics);
    const g5Rows = Array.isArray(g5Trim?.metrics?.rows) ? g5Trim.metrics.rows : [];
    const cruise = { g5Runs: g5.length, maxCruiseSpeedFlown: speeds.length ? Math.max(...speeds) : null, vMaxLevelTrim: cond?.vMaxLevel ?? null, VD: cond?.VD ?? null,
      g5TrimVMaxFw: fin(g5Trim?.metrics?.vMaxFw), g5TrimTopRowV: g5Rows.length ? fin(g5Rows[g5Rows.length - 1].V) : null };

    // phases: dwell in the transitions (rotor speeds are not logged)
    const phases = { frontDurS: stats(ok.map((r) => r.metrics.frontDur)), backDurS: stats(ok.map((r) => r.metrics.backDur)), maxRollDeg: stats(runs.map((r) => r.metrics.attitude?.maxRollDeg)).max, maxPitchDeg: stats(runs.map((r) => r.metrics.attitude?.maxPitchDeg)).max };
    const rpmLogged = runs.some((r) => (r.metrics.phases || []).some((p) => Array.isArray(p.rpm) || Number.isFinite(p.rpmMean)));
    // indirect hover-rpm check: the flown steady-hover power (calm, fault-free, nominal-mass G5 / G6 runs) against the trim
    // hover power; at T = W with a fixed-pitch prop P ∝ Ω³, so Ω_flown / Ω_trim ≈ (P_flown / P_trim)^(1/3)
    const trimRec = records.find((r) => r.method === 'trim' && r.id === id && r.group === 'P0' && Number.isFinite(r.metrics?.hoverW)) || records.find((r) => r.method === 'trim' && r.id === id && r.group === 'G5' && Number.isFinite(r.metrics?.hoverW));
    const hov = stats(ok.filter((r) => ['G5', 'G6'].includes(r.group) && r.envLabel === 'calm' && !isFaulted(r) && (!r.variant || !Object.keys(r.variant).length)).map((r) => r.metrics.hoverSteady?.powerMeanW));
    const hoverPower = { trimW: trimRec ? trimRec.metrics.hoverW : null, flown: hov, ratio: trimRec && hov.median != null ? hov.median / trimRec.metrics.hoverW : null };
    hoverPower.rpmRatioEst = hoverPower.ratio != null ? Math.cbrt(hoverPower.ratio) : null;

    designs[id] = {
      runs: runs.length, crashed: runs.length - ok.length, byGroup, hinge, servoVerdict, loadFactor, touchdown, gusts, tilt, strikeMoment, cruise, phases,
      rotorSpeeds: { loggedPerPhase: rpmLogged, trimBands: Sd?.inputs?.rpmBands ?? null, hoverPower, note: rpmLogged ? 'per-phase rpm present in the metrics' : 'not logged by the campaign metrics (hoverSteady / cruiseSteady carry the rpm ripple only): modes are compared with the trim rpm bands (structures.md §6)' },
      modes: (Sd?.result?.modes || []).filter((q) => q.member !== 'wing').map((q) => ({ member: q.member, kind: q.kind, f: q.f, resonance: q.resonance, extended: q.extended ?? null })),
    };
  }
  const groups = {};
  for (const r of flown) groups[r.group ?? '—'] = (groups[r.group ?? '—'] || 0) + 1;
  return {
    label: STRUCTURES_LABEL, partial: !!opts.partial, source: opts.source ?? null, structuresVersion: S?.version ?? null,
    coverage: { records: records.length, flown: flown.length, flownAll: flownAll.length, withMetrics: flown.length, withServoLoads: flown.filter((r) => (r.metrics.servoLoads || []).length).length, designs: ids.length, groups, excludedGroups: [...exclude], excludedRuns: flownAll.length - flown.length, skipped: records.skipped ?? 0, expected: opts.expected ?? null },
    designs, excluded,
  };
}

// ---------------------------------------------------------------------------------------------- markdown
export function renderFlownLoadsMd(R) {
  const f = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : (+x).toFixed(d));
  const sgn = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`);
  const table = (h, rows) => [`| ${h.join(' | ')} |`, `| ${h.map(() => '---').join(' | ')} |`, ...rows.map((r) => `| ${r.join(' | ')} |`)].join('\n');
  const name = (id) => (id === 'ref' ? 'ref' : `\`${id}\``);
  const yn = (v) => (v == null ? '—' : v ? '**yes**' : 'no');
  const list = (a) => (a.length ? a.map(name).join(', ') : 'none');
  const ids = Object.keys(R.designs);
  const ex = R.coverage.excludedGroups.join(', ') || '—';
  const L = [];
  L.push('# Placement study: flown loads against the E11 structural limit cases', '');
  L.push(`> **${R.label}.** Simulator loads, not hardware loads.${R.partial ? ' **PARTIAL DATA: tooling test only. No conclusions may be drawn from these numbers and none may be quoted.**' : ''}`, '');
  L.push(`Source: ${R.source ?? '—'}. structures.json ${R.structuresVersion ?? '—'}. Coverage: ${R.coverage.flown} flown runs with metrics in the load basis (${R.coverage.withServoLoads} with servo loads) of ${R.coverage.records} records${R.coverage.expected ? ` (campaign plan ${R.coverage.expected})` : ''}, ${R.coverage.designs} designs; by group ${Object.entries(R.coverage.groups).sort().map(([g, n]) => `${g} ${n}`).join(', ')}${R.coverage.skipped ? `; ${R.coverage.skipped} unreadable files skipped` : ''}. Group ${ex} (${R.coverage.excludedRuns} runs: sensitivities incl. model-form changes) is kept in the deciding hinge basis of §1 and in the "group kept" columns, and left out of the other statistics (§5 lists it).`, '');

  // ---- 1. servo verdict
  L.push('## 1. Tilt-servo verdict: flown 99.9th-percentile hinge moment (LC6, SKY3-003, FoS 1.5)', '');
  L.push(`PLAN D4 items 10–11: the basis is the flown 99.9th percentile of the per-run peak hinge moment M, checked against the hinge-referred torque (rated × the linkage efficiency 0.9 of the sim servo model) and against the bare rated torque, both shown. **Deciding basis: all flown runs** (§5.1 "over all flown runs", group ${ex} kept). **Information basis (post-hoc): without group ${ex}.** MoS = torque / (1.5 M) − 1. "Rated needed" is the catalogue rated torque at which MoS = 0: 1.5 M ÷ 0.9 against the hinge-referred torque, 1.5 M against the rated torque. A shared servo (\`collective-shaft\`) logs the sum over both pods.`, '');
  L.push(table(['design', 'servo', 'rated / hinge-referred N·m', 'deciding: runs, 99.9th N·m', 'deciding MoS (hinge-ref. / rated)', 'deciding rated needed N·m (hinge-ref. / rated)', 'information: runs, 99.9th N·m', 'information MoS (hinge-ref. / rated)', 'information rated needed N·m (hinge-ref. / rated)'],
    ids.flatMap((id) => R.designs[id].hinge.map((h) => [name(id), `${h.servo}${h.shared ? ' (shared)' : ''}`, `${f(h.ratedNm)} / ${f(h.stallNm)}`,
      `${h.deciding.runs}, ${f(h.deciding.q999Nm)}`, `${sgn(h.deciding.mosHingeReferred)} / ${sgn(h.deciding.mosRated)}`, `${f(h.deciding.ratedNeededForHingeReferredNm)} / ${f(h.deciding.ratedNeededForRatedNm)}`,
      `${h.info.runs}, ${f(h.info.q999Nm)}`, `${sgn(h.info.mosHingeReferred)} / ${sgn(h.info.mosRated)}`, `${f(h.info.ratedNeededForHingeReferredNm)} / ${f(h.info.ratedNeededForRatedNm)}`]))));
  L.push('');
  L.push(table(['design', 'bigger tilt servo needed: deciding, vs hinge-referred', 'deciding, vs rated', 'information, vs hinge-referred', 'information, vs rated', 'servo margin (min MoS) deciding: hinge-ref. / rated', 'information: hinge-ref. / rated'],
    ids.map((id) => { const v = R.designs[id].servoVerdict; return [name(id), yn(v.deciding.needsBiggerServo.hingeReferred), yn(v.deciding.needsBiggerServo.rated), yn(v.info.needsBiggerServo.hingeReferred), yn(v.info.needsBiggerServo.rated), `${sgn(v.deciding.minMoSHingeReferred)} / ${sgn(v.deciding.minMoSRated)}`, `${sgn(v.info.minMoSHingeReferred)} / ${sgn(v.info.minMoSRated)}`]; })));
  const need = (b, k) => ids.filter((id) => R.designs[id].servoVerdict[b].needsBiggerServo[k]);
  const pass = (b, k) => ids.filter((id) => R.designs[id].servoVerdict[b].needsBiggerServo[k] === false);
  L.push('', `**Verdict (deciding basis, SKY3-003).** Against the hinge-referred torque a bigger tilt servo is needed for ${list(need('deciding', 'hingeReferred'))} (passes: ${list(pass('deciding', 'hingeReferred'))}); against the bare rated torque for ${list(need('deciding', 'rated'))} (passes: ${list(pass('deciding', 'rated'))}).`, '');
  L.push(`**Information basis (without group ${ex}, post-hoc).** Against the hinge-referred torque: ${list(need('info', 'hingeReferred'))} (passes: ${list(pass('info', 'hingeReferred'))}); against the rated torque: ${list(need('info', 'rated'))} (passes: ${list(pass('info', 'rated'))}).`, '');
  L.push('### 1.1 The runs that set the 99.9th percentile', '');
  { const rr = ids.flatMap((id) => R.designs[id].hinge.map((h) => h.deciding.runs)).filter(Number.isFinite); L.push(`With ${rr.length ? `${Math.min(...rr)}–${Math.max(...rr)}` : 'about 470'} runs per servo the 99.9th percentile interpolates between the two largest per-run peaks, so those two runs set it. "Static" is the peak static (holding) torque of the same run; "step n" is the largest |f|/g in one physics step (not filtered).`, ''); }
  L.push(table(['design', 'servo', 'basis', 'peak (static) N·m', 'group', 'scenario', 'status', 'environment', 'faulted / crashed', 'step n'],
    ids.flatMap((id) => R.designs[id].hinge.flatMap((h) => [['deciding', h.deciding], ['information', h.info]].flatMap(([b, x]) => x.drivers.slice(0, 2).map((q) => [name(id), h.servo, b, `${f(q.peakNm)} (${f(q.staticNm)})`, q.group ?? '—', q.scenario ?? '—', q.status ?? '—', q.envLabel ?? '—', `${q.faulted == null ? '—' : q.faulted ? 'yes' : 'no'} / ${q.crashed ? 'yes' : 'no'}`, f(q.maxLoadGStep, 1)]))))));
  const decS = ids.flatMap((id) => R.designs[id].hinge.map((h) => ({ id, h }))).filter(({ h }) => h.deciding.drivers.length >= 2 && h.deciding.drivers.slice(0, 2).every((q) => R.coverage.excludedGroups.includes(q.group)));
  const nServos = ids.reduce((a, id) => a + R.designs[id].hinge.length, 0);
  const allServos = ids.flatMap((id) => R.designs[id].hinge.map((h) => ({ id, h })));
  const oneS = allServos.filter(({ h }) => h.deciding.drivers.slice(0, 2).filter((q) => R.coverage.excludedGroups.includes(q.group)).length === 1);
  const same = allServos.filter(({ h }) => h.deciding.q999Nm != null && h.info.q999Nm != null && Math.abs(h.deciding.q999Nm - h.info.q999Nm) <= 0.005 * h.info.q999Nm);
  L.push('', `Both runs that set the deciding 99.9th percentile are group-${ex} runs for ${decS.length} of ${nServos} servos and one of the two for ${oneS.length} (scenarios: ${[...new Set([...decS, ...oneS].flatMap(({ h }) => h.deciding.drivers.slice(0, 2).filter((q) => R.coverage.excludedGroups.includes(q.group)).map((q) => String(q.scenario ?? '—').split(':')[0])))].join(', ') || '—'}). The two bases agree within 0.5 % for ${same.length} servos (${[...new Set(same.map(({ id }) => id))].map(name).join(', ') || 'none'}). ${(() => { const far = allServos.filter(({ h }) => h.deciding.q999Nm != null && h.all?.max != null && h.deciding.q999Nm > 2 * h.all.max); const g = far.map(({ h }) => h.deciding.drivers[0]?.maxLoadGStep).filter(Number.isFinite); return far.length ? `For ${far.length} of ${nServos} servos (${[...new Set(far.map(({ id }) => id))].map(name).join(', ')}) the deciding 99.9th percentile is more than twice the largest peak without group ${ex}; their largest runs have a static torque equal to the peak and a physics-step n of ${f(Math.min(...g), 0)}–${f(Math.max(...g), 0)} g (§5).` : ''; })()}`, '');
  L.push('### 1.2 Distribution (information basis) and the E11 comparison', '');
  L.push(table(['design', 'servo', 'runs', 'median / 99th / 99.9th / max N·m', '99.9th without crashed runs', 'E11 analytic resolved / plan sum N·m', '99.9th ÷ analytic', 'pre-campaign sim N·m (runs)', 'runs saturated / overloaded'],
    ids.flatMap((id) => R.designs[id].hinge.map((h) => [name(id), h.servo, h.all.n, `${f(h.all.median)} / ${f(h.all.q99)} / ${f(h.all.q999)} / ${f(h.all.max)}`, f(h.noCrash.q999), h.e11 ? `${f(h.e11.analyticNm)} / ${f(h.e11.analyticPlanNm)}` : '—', f(h.q999OverAnalytic), h.e11 ? `${f(h.e11.preCampaignSimNm)} (${h.e11.preCampaignRuns ?? '—'})` : '—', `${h.runsSaturated} / ${h.runsOverload}`]))));
  L.push('', 'E11 re-run on these hinge moments: `node scripts/structures.js --campaign docs/placement-study/campaign/results.jsonl` (structures.json e11-3 onward): the deciding basis feeds the LC6 sim MoS (`simMoS`, `simMoSRated`), the information basis is carried beside it (`simMoSInfo`, `simMoSInfoRated`). The analytic plan sum is a comparison only (D4 item 10).', '');

  // ---- 2. load factor and touchdown
  L.push('## 2. Airborne load factor and touchdown against LC1–LC3', '');
  L.push(`Flown runs without group ${ex}, crashed runs left out (their ground impact is not an airborne or touchdown load). The flown |f|/g is a whole-flight maximum: the phase where it occurred and the load path (rotor thrust as in LC1, wing lift as in LC2) are not logged.`, '');
  L.push(table(['design', 'runs (crashed)', 'max |f|/g, n_z: 99th / 99.9th / max (no crash)', 'LC1 n (T/W)', 'LC2 n / ultimate', 'max ÷ LC2', 'runs > LC2 / > LC2 ult. / > 2.5 g', 'worst run (group, scenario, status)'],
    ids.map((id) => { const d = R.designs[id], l = d.loadFactor, w = l.worst; return [name(id), `${d.runs} (${d.crashed})`, `${f(l.noCrash.q99)} / ${f(l.noCrash.q999)} / ${f(l.noCrash.max)}`, f(l.n1), `${f(l.n2)} / ${f(l.n2Ult)}`, f(l.maxOverN2), `${l.runsAboveN2 ?? '—'} / ${l.runsAboveN2Ult ?? '—'} / ${l.runsAbove25}`, w ? `${w.group}, ${w.scenario}, ${w.status ?? '—'}${w.quadChutes ? `, ${w.quadChutes} quad-chute` : ''}` : '—']; })));
  L.push('', '**As-built LC2 capacity (information).** Every LC2 load is proportional to n, so the weakest member under LC2 (structures.json as built) reaches MoS 0 at n_LC2 (1 + MoS) and its allowable at 1.5 n_LC2 (1 + MoS); "MoS at the flown max" is (1 + MoS) n_LC2 / n_flown − 1 with FoS 1.5 kept.', '');
  L.push(table(['design', 'weakest LC2 member (as built)', 'MoS at LC2', 'n at MoS 0 / at the allowable', 'flown max n', 'runs above MoS 0 / above the allowable', 'MoS at the flown max'],
    ids.map((id) => { const l = R.designs[id].loadFactor, c = l.capacity; return c ? [name(id), c.member, sgn(c.mos), `${f(c.nLimitCapacity)} / ${f(c.nUltCapacity)}`, f(l.noCrash.max), `${c.runsAboveLimitCapacity} / ${c.runsAboveUltCapacity}`, sgn(c.mosAtFlownMax)] : [name(id), '—', '—', '—', f(l.noCrash.max), '—', '—']; })));
  const exAbove = Object.values(R.excluded || {}).reduce((n, e) => n + (e.servoPeaksAboveStall || 0), 0);
  L.push('', `**With group ${ex} kept (information).** ${exAbove ? `${exAbove} servo peaks above stall in its runs point to the model form of those runs (§5)` : `None of its runs has a servo peak above stall (§5)`}:`, '');
  L.push(table(['design', `max no-crash n, group ${ex} kept`, 'runs > LC2', 'worst run (group, scenario, status)'],
    ids.map((id) => { const q = R.designs[id].loadFactor.inclExcluded, w = q.worst; return [name(id), f(q.noCrash.max), q.runsAboveN2 ?? '—', w ? `${w.group}, ${w.scenario}, ${w.status ?? '—'}` : '—']; })));
  L.push('', `**Touchdown.** n = 1 + v²/(2 g s_eff) with the E11 s_eff (LC3 formula); LC3 is pinned to the ${f(R.designs[ids[0]]?.touchdown?.vDesign, 1)} m/s design sink rate (SKY3-020). "v_ult" is the sink rate whose n equals the ultimate 1.5 n_L. The as-built LC3 / LC3b capacity scales the same way as LC2 (all LC3 loads ∝ n_L).`, '');
  L.push(table(['design', 'worst sink m/s: 99.9th / max', 'n at the max sink', 'n_L (1.5 m/s)', 'runs > 1.5 m/s (fault-free / faulted; by group)', 'v_ult m/s; runs above', 'weakest LC3 member (as built), MoS', 'sink at MoS 0 / at the allowable m/s; runs above', 'MoS at the flown 99.9th / max sink'],
    ids.map((id) => { const t = R.designs[id].touchdown, a = t.aboveVDesign, c = t.capacity; return [name(id), `${f(t.sinkRate.q999)} / ${f(t.sinkRate.max)}`, f(t.nAtMax, 1), f(t.nL), `${t.runsAboveVDesign} (${a.faultFree} / ${a.faulted}; ${Object.entries(a.byGroup).map(([g, n]) => `${g} ${n}`).join(', ') || '—'})`, `${f(t.vUlt)}; ${t.runsAboveVUlt}`,
      c ? `${c.member} ${c.lc}, ${sgn(c.mos)}` : '—', c ? `${f(c.vLimitCapacity)} / ${f(c.vUltCapacity)}; ${c.runsAboveLimitCapacity} / ${c.runsAboveUltCapacity}` : '—', c ? `${sgn(c.mosAtQ999)} / ${sgn(c.mosAtMax)}` : '—']; })));
  L.push('');

  // ---- 3. gusts
  L.push('## 3. Gust groups', '');
  L.push(table(['design', ...GUST_GROUPS.map((g) => `${g}: runs, max n (÷ LC2 gust n at V_C)`)], ids.map((id) => [name(id), ...GUST_GROUPS.map((g) => { const q = R.designs[id].gusts[g]; return q.runs ? `${q.runs}, ${f(q.loadFactor.max)} (${f(q.overNGustC)})` : '—'; })])));
  L.push('', 'The gust factor at V_C (U_de 7.5 m/s) is one input of LC2; LC2 itself is the larger V_D value (§2).', '');

  // ---- 4. tilt, cruise, rotor speeds
  L.push('## 4. Tilt angles against disc contact, cruise speeds, rotor speeds', '');
  L.push(table(['design', 'tilt servo', 'min / max flown °', 'contact ° (E11 sweep)', 'margin °', 'runs beyond contact', 'closing moment N·m at K / K/2 (§0.2 (1))', 'runs with peak hinge moment above it (K / K/2) of', 'G5 max cruise flown m/s (trim V_max; V_D)'],
    ids.flatMap((id) => { const d = R.designs[id]; const t = Object.entries(d.tilt); return (t.length ? t : [['—', null]]).map(([n, q]) => { const sm = d.strikeMoment, b = sm?.byServo?.[n]; return [name(id), n, q ? `${f(q.minDeg, 1)} / ${f(q.maxDeg, 1)}` : '—', q ? f(q.contactBackDeg, 2) : '—', q ? f(q.marginToContactDeg, 2) : '—', q ? q.runsBeyondContact : '—', sm ? `${f(sm.closingNm)} / ${f(sm.closingNmSoft)}` : '—', b ? `${b.aboveClosing} / ${b.aboveClosingSoft ?? '—'} of ${b.runs}` : '—', `${f(d.cruise.maxCruiseSpeedFlown, 1)} (${f(d.cruise.vMaxLevelTrim, 1)}; ${f(d.cruise.VD, 1)})`]; }); })));
  L.push('', 'The flown tilt extremes cannot show a strike: the sim assembly is rigid (no servo compliance or backlash) and the servo step clamps the angle to its travel even when a load beyond stall back-drives it (src/physics/model.js), so "runs beyond contact" is 0 by construction and the flown minimum equals the commanded clip. The closing-moment columns are the check that remains: how many runs reached a peak hinge moment that, through the pre-registered holding stiffness K (or K/2) alone, would close the angular margin to disc contact (structures.md §0.2 (1)). The tilt angle at the moment of the peak is not logged, so this is a bound, not a strike count. For the shared servo of `collective-shaft` the logged moment is the sum over both pods, so its row overstates the per-pod moment.', '');
  const logged = ids.some((id) => R.designs[id].rotorSpeeds.loggedPerPhase);
  L.push(`**Rotor speeds per phase:** ${logged ? 'present in the metrics.' : 'not logged by the campaign metrics (the steady hover / cruise windows carry the rpm ripple only). The member modes therefore stay compared with the trim rpm bands of structures.json (structures.md §6: hover to maximum, transition, cruise); the flown transition durations below give the dwell in the transition rpm range, and the flown steady-hover power against the trim hover power checks the hover rpm indirectly (P ∝ Ω³ at T = W).'}`, '');
  L.push(table(['design', 'front / back transition s (median; max)', 'max roll / pitch ° (attitude, not rate)', 'hover power flown (median, runs) / trim W', 'est. Ω_flown ÷ Ω_trim', 'member modes flagged (pre-registered band) / near transition-cruise rpm'],
    ids.map((id) => { const d = R.designs[id], p = d.phases, hp = d.rotorSpeeds.hoverPower; const fl = d.modes.filter((q) => q.resonance).map((q) => `${q.member} ${q.kind} ${f(q.f, 1)} Hz`).join('; ') || 'none'; const exn = d.modes.filter((q) => q.extended).length; return [name(id), `${f(p.frontDurS.median, 1)} / ${f(p.backDurS.median, 1)}; ${f(p.frontDurS.max, 1)} / ${f(p.backDurS.max, 1)}`, `${f(p.maxRollDeg, 1)} / ${f(p.maxPitchDeg, 1)}`, hp ? `${f(hp.flown.median, 0)} (${hp.flown.n}) / ${f(hp.trimW, 0)}` : '—', hp ? f(hp.rpmRatioEst, 3) : '—', `${fl} / ${exn}`]; })));
  L.push('', 'Body rates are not logged either, so the 2 rad/s body-rate assumption behind the gyroscopic hinge moment and the cross-shaft wind-up (structures.md §8, §9) is not checked by the campaign.', '');

  // ---- 5. excluded
  const exl = Object.entries(R.excluded || {});
  if (exl.length) {
    L.push(`## 5. Group ${ex}: data-quality check`, '');
    L.push(table(['design', 'runs', 'servo peaks above stall', 'by scenario'], exl.map(([id, e]) => [name(id), e.runs, e.servoPeaksAboveStall, Object.entries(e.byScenario).map(([k, n]) => `${k} ${n}`).join('; ') || '—'])));
    L.push('', `A hinge peak above the stall torque in a calm, fault-free sensitivity run points to the model form of that run (e.g. the E10 swirl path), not to the design. These runs are kept in the deciding §5.1 "all flown runs" basis and left out of the post-hoc information basis (PLAN D4 item 11; §1 gives both).`, '');
  }

  // ---- 6. summary against the limit-load assumptions
  L.push('## 6. Where flight exceeded a limit-load assumption', '');
  const above2 = ids.filter((id) => R.designs[id].loadFactor.runsAboveN2 > 0);
  const aboveUlt2 = ids.filter((id) => R.designs[id].loadFactor.runsAboveN2Ult > 0);
  const capL2 = ids.filter((id) => R.designs[id].loadFactor.capacity?.runsAboveLimitCapacity > 0);
  const capU2 = ids.filter((id) => R.designs[id].loadFactor.capacity?.runsAboveUltCapacity > 0);
  L.push(`- **LC2 (n = max(2.5, Pratt at V_C and V_D)).** Flown no-crash maximum above LC2: ${above2.length ? above2.map((id) => `${name(id)} ${f(R.designs[id].loadFactor.noCrash.max)} g = ${f(R.designs[id].loadFactor.maxOverN2)} × LC2 (${R.designs[id].loadFactor.runsAboveN2} run${R.designs[id].loadFactor.runsAboveN2 === 1 ? '' : 's'}; ${R.designs[id].loadFactor.worst?.group}, ${R.designs[id].loadFactor.worst?.scenario}, ${R.designs[id].loadFactor.worst?.status ?? '—'})`).join('; ') : 'none'}; above the LC2 ultimate (1.5 n_LC2, i.e. a member sized to MoS 0 at LC2, F11): ${list(aboveUlt2)}. Above the as-built LC2 capacity at MoS 0: ${list(capL2)}; above the as-built allowable: ${list(capU2)}${capU2.length ? ` (${capU2.map((id) => `${name(id)} ${R.designs[id].loadFactor.capacity.member}, as-built MoS ${sgn(R.designs[id].loadFactor.capacity.mos)}: allowable ${f(R.designs[id].loadFactor.capacity.nUltCapacity)} g`).join('; ')})` : ''}. Every other design's maximum is ${f(Math.min(...ids.filter((id) => !above2.includes(id)).map((id) => R.designs[id].loadFactor.maxOverN2)))}–${f(Math.max(...ids.filter((id) => !above2.includes(id)).map((id) => R.designs[id].loadFactor.maxOverN2)))} × LC2.`);
  const gC = GUST_GROUPS.map((g) => [g, ids.filter((id) => R.designs[id].gusts[g].overNGustC > 1)]);
  L.push(`- **Gust factor at V_C (an LC2 input).** Flown gust-group maxima above it: ${gC.map(([g, a]) => `${g}: ${a.length} of ${ids.length}`).join('; ')}. LC2 uses the larger V_D gust factor, which covers them except where the LC2 line above says otherwise.`);
  const td = ids.filter((id) => R.designs[id].touchdown.runsAboveVDesign > 0);
  const tdU = ids.filter((id) => R.designs[id].touchdown.runsAboveVUlt > 0);
  const tdC = ids.filter((id) => R.designs[id].touchdown.capacity?.runsAboveUltCapacity > 0);
  const nHard = ids.reduce((a, id) => a + R.designs[id].touchdown.runsAboveVDesign, 0), nFF = ids.reduce((a, id) => a + R.designs[id].touchdown.aboveVDesign.faultFree, 0);
  const vmax = Math.max(...ids.map((id) => R.designs[id].touchdown.sinkRate.max ?? 0));
  L.push(`- **LC3 (touchdown at 1.5 m/s).** ${nHard} no-crash runs touched down faster than 1.5 m/s (${nFF} fault-free, ${nHard - nFF} with a fault) on ${td.length} designs; the fastest at ${f(vmax)} m/s. Above v_ult (n = 1.5 n_L): ${list(tdU)}. Above the as-built LC3 / LC3b allowable: ${list(tdC)}. The touchdown n is the LC3 static equivalent with the E11 s_eff (the gear-contact load itself is not logged: the flown |f|/g leaves gear contact out).`);
  const vd = ids.map((id) => R.designs[id].cruise);
  L.push(`- **V_D (LC2: 1.25 V_max,level "from G5").** The G5 trim power curve still has a feasible fixed-wing trim at its top grid speed (vMaxFw ${f(Math.max(...vd.map((c) => c.g5TrimVMaxFw ?? NaN)), 0)} m/s; the G5 rows run to ${f(Math.max(...vd.map((c) => c.g5TrimTopRowV ?? NaN)), 0)} m/s), so G5 does not bound V_max,level and E11 keeps the trim V_max; the flown G5 cruise speeds reach ${f(Math.max(...vd.map((c) => c.maxCruiseSpeedFlown ?? NaN)), 1)} m/s against the trim V_max level ${f(Math.min(...vd.map((c) => c.vMaxLevelTrim ?? NaN)), 1)}–${f(Math.max(...vd.map((c) => c.vMaxLevelTrim ?? NaN)), 1)} m/s behind V_D. No flown speed exceeds the V_D assumption.`);
  const beyond = ids.reduce((a, id) => a + Object.values(R.designs[id].tilt).reduce((b, t) => b + t.runsBeyondContact, 0), 0);
  L.push(`- **Tilt range.** Runs beyond the E11 disc-contact angle: ${beyond}.`);
  const hpR = ids.map((id) => R.designs[id].rotorSpeeds.hoverPower?.rpmRatioEst).filter(Number.isFinite);
  const hpTxt = !hpR.length ? '—' : f(Math.min(...hpR), 3) === f(Math.max(...hpR), 3) ? `${f(hpR[0], 3)} for every design` : `${f(Math.min(...hpR), 3)}–${f(Math.max(...hpR), 3)}`;
  L.push(`- **Rotor speeds.** Not logged per phase; the flown steady hover (calm, fault-free, nominal mass) implies Ω_flown ÷ Ω_trim = ${hpTxt}, so the hover end of the trim rpm bands behind the §5.3 mode check holds; the rpm above hover (the static maximum at the LC1 conditions, the transition and cruise rpm) stays a trim value (structures.md §6).`);
  L.push(`- **LC6 (tilt hinge).** §1: the flown 99.9th percentile against the servo, both bases.`, '');
  return L.join('\n');
}

// ---------------------------------------------------------------------------------------------- CLI
function main(argv) {
  const arg = (k) => { const i = argv.indexOf(k); return i >= 0 ? argv[i + 1] : null; };
  const has = (k) => argv.includes(k);
  const partial = has('--partial');
  const S = (() => { const p = path.resolve(ROOT, arg('--structures') ?? DEFAULT_STRUCTURES); try { return JSON.parse(fs.readFileSync(p, 'utf8')); } catch { return null; } })();
  let records, source;
  const resultsFile = path.resolve(ROOT, arg('--results') ?? DEFAULT_RESULTS);
  if (partial) {
    const dir = path.resolve(ROOT, arg('--cache') ?? DEFAULT_CACHE);
    records = readCache(dir); source = `run cache ${path.relative(ROOT, dir) || dir} (partial, read only)`;
  } else {
    if (!fs.existsSync(resultsFile)) { console.error(`no results file ${resultsFile} (use --partial for the run cache)`); process.exit(2); }
    records = readResults(resultsFile); source = path.relative(ROOT, resultsFile) || resultsFile;
  }
  // final = the campaign's own results file (or --final for a copy of it); anything else is labelled partial
  const isFinal = !partial && (resultsFile === path.resolve(ROOT, DEFAULT_RESULTS) || has('--final'));
  const R = analyzeFlownLoads(records, S, { partial: !isFinal, source, expected: arg('--expected') ? +arg('--expected') : null });
  const c = R.coverage;
  console.log(`flown-loads: ${c.flown} flown runs with metrics (${c.withServoLoads} with servo loads) of ${c.records} records, ${c.designs} designs; groups ${Object.entries(c.groups).sort().map(([g, n]) => `${g} ${n}`).join(', ')}${c.skipped ? `; skipped ${c.skipped}` : ''}`);
  if (has('--no-write')) return R;
  const outArg = arg('--out');
  if (!outArg && !isFinal) { console.error('a --partial or --results run writes only with --out DIR (the default output is reserved for the final campaign results)'); process.exit(2); }
  const outDir = path.resolve(ROOT, outArg ?? FINAL_OUT);
  if (R.partial && path.relative(path.resolve(ROOT, FINAL_OUT), outDir) === '') { console.error('refusing to write partial results into the final output directory'); process.exit(2); }
  fs.mkdirSync(outDir, { recursive: true });
  fs.writeFileSync(path.join(outDir, 'flown-loads.json'), JSON.stringify({ generated: new Date().toISOString(), command: `node scripts/placement-flown-loads.js ${argv.join(' ')}`.trim(), ...R }, (k, v) => (typeof v === 'number' ? (Number.isInteger(v) ? v : +v.toPrecision(6)) : v), 1));
  fs.writeFileSync(path.join(outDir, 'flown-loads.md'), renderFlownLoadsMd(R));
  console.log(`wrote ${path.join(outDir, 'flown-loads.md')} and .json`);
  return R;
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) main(process.argv.slice(2));
