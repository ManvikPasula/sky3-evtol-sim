#!/usr/bin/env node
// scripts/placement-campaign.js — motor-placement study of the tilt-2p2 (docs/placement-study/PLAN.md §4, extension E12).
//
//   node scripts/placement-campaign.js [--designs ref,wingtip-tilt,...] [--groups P0,G1,...] [--seeds 0,5,9] [--workers N]
//                                      [--quick] [--out docs/placement-study/campaign] [--no-write] [--force] [--cache DIR]
//                                      [--list] [--calibrate] [--cuts auto|none|1,2,...] [--skip-calibration]
//                                      [--uncertainty FILE] [--structures FILE]
//   node scripts/placement-campaign.js --uncertainty-run [--draws 512] [--useed 26] [--workers N] [--quick] [--no-write]
//   node scripts/placement-campaign.js --registry
//
// Designs: the 11 'tilt-2p2@<placement>' (src/vehicle/placements.js; ref first), flown on common random numbers (CRN seeds
// 0/5/9; G8 0/5/9, G9 0/5, G7 / G12 0/5). Groups (PLAN §4.2 as revised): P0 (analytic), G1 subset, G2, G5, G6, G7, G8, G9,
// G10, G11, G12 (hover, transition and cruise motor-out), G14 (servo faults incl. the shared-tilt jam), S (sensitivities:
// ref-asbuilt, symmetric E10 swirl, pusher-wake loss, swap-pusher back-tilt 0° vs −10°, cant / decomposition / station
// trims). Each variant is decided PAIRWISE against ref with the §4.4 rules (src/analysis/campaign.js: tie floor 1 %,
// paired-seed deltas, Wilson intervals, decideEnvelope, 'inconclusive' when flown and analytic disagree). No aggregate winner.
//
//   --list        expansion per group × design, simulated hours, the single-core estimate (calibrated when
//                 <out>/calibration.json exists, else the static estimator), the wall estimate on N workers, the §4.7 cut
//                 order with the projected totals and the paired uncertainty run's estimate. Runs nothing.
//   --calibrate   §4.7 calibration step: fly ONLY the reference's G8 group (81 runs; cached runs count), measure core-s per
//                 simulated second, write <out>/calibration.json, print the projected total and the cuts the budget needs
//                 (33 core-h = 3 core-h per variant). The cuts are recorded in PLAN.md Deviations by hand, before any
//                 variant flies.
//   --cuts        auto = the cuts the calibration needs; none; or an explicit list (1 G11 sensor items, 2 G7 corners,
//                 3 G9 headings, 4 G2 analytic only, 5 G14 slow-servo cases). A full run refuses to start when the
//                 calibration needs cuts and --cuts is not given, or when no calibration exists (--skip-calibration).
//   --uncertainty the paired placement uncertainty study (default <out>/uncertainty.json; written by --uncertainty-run):
//                 its 90 % paired intervals and nominal Δ feed the energy-class verdicts; absent → 'pending'.
//   --structures  E11 results (default docs/placement-study/structures.json when present): governing MoS, rubric score.
//   --uncertainty-run  paired Latin hypercube over the 11 designs (scope 'placement': shared / component / tilt-2p2 design
//                 entries one value per draw for all designs, placement entries independent per variant, the E1 download
//                 coefficient shared) → <out>/uncertainty.json + uncertainty.md. --quick: 16 draws, power curve to 20 m/s.
//   --registry    write the placement section of docs/PARAMETER_REGISTRY.md (between its markers) and exit.
//
// Runs go through scripts/campaign.js's worker pool and resumable cache (key = hash of the code version tag
// 'placement-1-<code hash>' and the run fields); --workers 0 runs inline in this process. Outputs (unless --no-write):
// <out>/results.jsonl, summary.json, summary.md, tables.md, figures/*.svg (scripts/campaign-report.js placement figures).
// A --quick run writes to <out>/quick/ (never over the decision outputs) and is labelled QUICK.

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import * as C from '../src/analysis/campaign.js';
import crypto from 'node:crypto';
import { loadRoles, readCache, writeCache, runPool, mmss } from './campaign.js';
import { codeClosure } from './validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);
const UNC_KEEP = ['mtow', 'hoverPowerW', 'cruisePowerW', 'vStall', 'tw', 'twBalanced', 'twBalancedWorst', 'enduranceMin', 'enduranceColdMin', 'missionEnergyWh', 'transitionEnergyWh'];
/** Paired uncertainty cost per design-draw, +30 % margin; structures < 0.1 core-h. Plan §4.7 assumed 0.73 core-s (an idle
 *  machine); the placement plan measured 1.6 (quick, vMax 20) to 2.6 core-s (full, shared machine under load): 2.5 is used. */
export const UNC_S_PER_DESIGN_DRAW = 2.5;
export const STRUCTURES_CORE_H = 0.1;

// ------------------------------------------------------------------------------------------------ uncertainty worker
async function uncPlan(ids) {
  const { getPreset } = await import('../src/vehicle/presets.js');
  const U = await import('../src/analysis/uncertainty.js');
  return { U, plan: U.makePlan(ids.map((d) => getPreset(d)), {}, { scope: 'placement' }) };
}
function slim(r) {
  const m = {};
  for (const k of UNC_KEEP) m[k] = Number.isFinite(r.metrics?.[k]) ? +r.metrics[k].toPrecision(7) : null;
  return { feasible: r.feasible, reason: r.reason, metrics: m };
}
if (!isMainThread && workerData && workerData.placementUncWorker) {
  const { ids, evalExtra } = workerData;
  const { U, plan } = await uncPlan(ids);
  parentPort.on('message', (job) => {
    if (job === null) process.exit(0);
    const t0 = Date.now(), results = {};
    for (const id of ids) results[id] = slim(U.evaluateDraw(plan, id, job.u ? Float64Array.from(job.u) : null, evalExtra));
    parentPort.postMessage({ i: job.i, results, wallS: (Date.now() - t0) / 1000 });
  });
  parentPort.postMessage({ ready: true });
}

// ------------------------------------------------------------------------------------------------ arguments
export function parseArgs(argv) {
  const o = { groups: null, designs: null, seeds: null, workers: 2, quick: false, out: 'docs/placement-study/campaign', outGiven: false, write: true, force: false, cache: '.campaign-cache/placement', list: false, calibrate: false, cuts: null, skipCalibration: false, uncertainty: null, structures: null, uncertaintyRun: false, draws: null, useed: 26, registry: false, maxStages: 6 };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = () => { const v = argv[++i]; if (v == null) throw new Error(`${a} needs a value`); return v; };
    if (a === '--groups') o.groups = next().split(',').map((s) => s.trim().toUpperCase()).filter(Boolean);
    else if (a === '--designs') o.designs = next().split(',').map((s) => s.trim()).filter(Boolean);
    else if (a === '--seeds') o.seeds = next().split(',').map(Number).filter(Number.isFinite);
    else if (a === '--workers') o.workers = Math.max(0, parseInt(next(), 10) || 0);
    else if (a === '--quick') o.quick = true;
    else if (a === '--out') { o.out = next(); o.outGiven = true; }
    else if (a === '--no-write') o.write = false;
    else if (a === '--force') o.force = true;
    else if (a === '--cache') o.cache = next();
    else if (a === '--list') o.list = true;
    else if (a === '--calibrate') o.calibrate = true;
    else if (a === '--cuts') { const v = next().trim().toLowerCase(); o.cuts = v === 'auto' || v === 'none' ? v : v.split(',').map((x) => parseInt(x, 10)).filter(Number.isFinite); }
    else if (a === '--skip-calibration') o.skipCalibration = true;
    else if (a === '--uncertainty') o.uncertainty = next();
    else if (a === '--structures') o.structures = next();
    else if (a === '--uncertainty-run') o.uncertaintyRun = true;
    else if (a === '--draws') o.draws = Math.max(1, parseInt(next(), 10) || 1);
    else if (a === '--useed') o.useed = parseInt(next(), 10) >>> 0;
    else if (a === '--registry') o.registry = true;
    else if (a === '--max-stages') o.maxStages = parseInt(next(), 10) || 6;
    else if (a === '--help' || a === '-h') o.help = true;
    else throw new Error(`unknown argument ${a}`);
  }
  if (o.groups) for (const g of o.groups) if (!C.P_GROUPS[g]) throw new Error(`unknown placement group ${g} (have ${C.PLACEMENT_GROUP_IDS.join(', ')})`);
  if (o.designs) o.designs = o.designs.map(C.placementDesignId);   // throws on an unknown id
  if (Array.isArray(o.cuts)) for (const c of o.cuts) if (!C.PLACEMENT_CUTS.some((x) => x.id === c)) throw new Error(`unknown cut ${c} (have ${C.PLACEMENT_CUTS.map((x) => x.id).join(', ')})`);
  o.outBase = o.out;   // calibration.json and uncertainty.json of the decision run live here
  if (o.quick && o.write && !o.outGiven) o.out = path.join(o.out, 'quick');
  return o;
}

/**
 * Placement cache version tag: PLACEMENT_CAMPAIGN_VERSION + a hash of the run code's import closure (src/analysis/campaign.js
 * and scripts/validate.js, campaign.js itself excluded: its aggregation may change without re-flying) + the hash of the
 * executors inside campaign.js (C.placementExecutorHash). Unlike the three-design tag (every file under src/core, physics,
 * vehicle, control, sim, analysis), files the runs never import — the E11 structures module, the UI — leave it unchanged.
 */
export function placementVersionTag() {
  const h = crypto.createHash('sha256');
  for (const rel of codeClosure(['src/analysis/campaign.js', 'scripts/validate.js'], ROOT)) {
    if (rel === 'src/analysis/campaign.js') continue;
    h.update(rel).update('\0').update(fs.readFileSync(path.join(ROOT, rel))).update('\0');
  }
  return `${C.PLACEMENT_CAMPAIGN_VERSION}-${h.digest('hex').slice(0, 12)}-${C.placementExecutorHash()}`;
}
const readJson = (f) => { try { return JSON.parse(fs.readFileSync(path.resolve(ROOT, f), 'utf8')); } catch { return null; } };

// ------------------------------------------------------------------------------------------------ listing and projection
/** §4.7 budget: 3 core-h per design (33 for the 11). */
export const budgetFor = (nDesigns) => C.PLACEMENT_RULES.budgetCoreHPerVariant * nDesigns;
/** Core-h of the paired uncertainty run (draws × designs × s per design-draw × margin). */
export function uncertaintyCoreH(draws, nDesigns, sPerDesignDraw = UNC_S_PER_DESIGN_DRAW, margin = 1.3) {
  return (draws * nDesigns * sPerDesignDraw * margin) / 3600;
}
/**
 * --list text: per group runs / flown / sim-h / core-h and the per-design counts; sensitivity designs; the projection with the
 * §4.7 cut order (calibrated when calib is given); the wall estimate on N workers.
 */
export function placementListText(specs, ctx, workers, calib = null, o = {}) {
  const L = [];
  const short = (d) => C.DESIGN_SHORT[d] || d;
  // one cost model for the table and the projection: the calibration, else placementProjection's static fallback
  const cm = calib ?? { coreSPerSimS: C.COST_FLOWN_S_PER_SIM_S['tilt-2p2'] * C.COST_SHARED_FACTOR, setupS: 0.6 };
  const cost = (s) => (s.method === 'trim' ? C.COST_TRIM_S[s.trim?.kind] ?? 3 : cm.setupS + (s.expectSimS ?? s.maxTime ?? 120) * cm.coreSPerSimS);
  const primary = ctx.designs.filter((d) => C.PLACEMENT_DESIGNS.includes(d));
  L.push(`placement campaign ${ctx.versionTag}${ctx.quick ? ' (QUICK)' : ''}: ${primary.length} designs (${primary.map(short).join(', ')}), groups ${ctx.groups.join(',')}; cost model: ${calib ? `calibrated ${calib.coreSPerSimS.toFixed(4)} core-s per sim-s + ${calib.setupS} s setup (${calib.runs} reference G8 runs, ${calib.sPerRun.toFixed(1)} s/run${calib.loadavg ? `, load ${calib.loadavg}` : ''})` : `static estimator ${cm.coreSPerSimS.toFixed(4)} core-s per sim-s (${(1 / cm.coreSPerSimS).toFixed(1)}× real time, shared-machine factor; no calibration yet: run --calibrate first)`}`);
  L.push(`  ${'group'.padEnd(5)} ${'runs'.padStart(5)} ${'flown'.padStart(5)} ${'sim-h'.padStart(6)} ${'core-h'.padStart(7)} ${'to run'.padStart(6)}  per design`);
  const by = new Map();
  for (const s of specs) {
    const b = by.get(s.group) || { runs: 0, flown: 0, simS: 0, cost: 0, todo: 0, per: new Map() };
    b.runs++; if (s.method === 'flown') { b.flown++; b.simS += s.expectSimS ?? 0; }
    b.cost += cost(s); if (!ctx.results.has(s.key)) b.todo++;
    b.per.set(s.design, (b.per.get(s.design) || 0) + 1);
    by.set(s.group, b);
  }
  for (const [g, b] of by) {
    const counts = primary.map((d) => b.per.get(d) || 0), uniform = counts.every((c) => c === counts[0]);
    const per = g === 'S' ? [...b.per].map(([d, n]) => `${short(d)} ${n}`).join(', ') : uniform ? `${counts[0]} each` : primary.map((d, i) => `${short(d)} ${counts[i]}`).join(', ');
    L.push(`  ${g.padEnd(5)} ${String(b.runs).padStart(5)} ${String(b.flown).padStart(5)} ${(b.simS / 3600).toFixed(1).padStart(6)} ${(b.cost / 3600).toFixed(2).padStart(7)} ${String(b.todo).padStart(6)}  ${per}`);
  }
  const todo = specs.filter((s) => !ctx.results.has(s.key));
  const tot = specs.reduce((a, s) => a + cost(s), 0) / 3600, todoH = todo.reduce((a, s) => a + cost(s), 0) / 3600;
  const simH = specs.reduce((a, s) => a + (s.method === 'flown' ? s.expectSimS ?? 0 : 0), 0) / 3600;
  const perDesign = primary.map((d) => specs.filter((s) => s.design === d && s.group !== 'S')), flownPer = perDesign.map((xs) => xs.filter((s) => s.method === 'flown').length);
  L.push('  (a run that two groups share — e.g. a G1 nominal-payload flight that is also a G8 cell — is listed once, under the first group)');
  L.push(`  total ${specs.length} runs (${specs.filter((s) => s.method === 'flown').length} flown, ${simH.toFixed(1)} sim-h), ${todo.length} to run; flown runs per primary design ${Math.min(...flownPer)}–${Math.max(...flownPer)} (plan ≈ 494)`);
  const draws = o.draws ?? C.PLACEMENT_RULES.uncertaintyDraws;
  const uncH = uncertaintyCoreH(draws, primary.length, o.uncSPerDesignDraw ?? UNC_S_PER_DESIGN_DRAW);
  const extra = uncH + STRUCTURES_CORE_H;
  L.push(`  estimate: ${tot.toFixed(1)} core-h of runs (${todoH.toFixed(1)} to run) + paired uncertainty ${uncH.toFixed(1)} core-h (${draws} draws × ${primary.length} designs × ${(o.uncSPerDesignDraw ?? UNC_S_PER_DESIGN_DRAW).toFixed(2)} s, +30 %) + structures ${STRUCTURES_CORE_H} = ${(tot + extra).toFixed(1)} core-h; budget ${budgetFor(primary.length)} core-h (${C.PLACEMENT_RULES.budgetCoreHPerVariant} per design)`);
  const w = Math.max(1, workers), loads = new Array(w).fill(0);
  for (const c of todo.map(cost).sort((a, b) => b - a)) { let i = 0; for (let k = 1; k < w; k++) if (loads[k] < loads[i]) i = k; loads[i] += c; }
  L.push(`  wall ≈ ${mmss(Math.max(...loads))} on ${w} worker(s) for the runs to do (longest first; G6 stage-2 plan flights of the reference add ≤ 1.7 sim-h)`);
  const pr = C.placementProjection(specs, calib, { extraCoreH: extra, listAll: true, budgetCoreH: budgetFor(primary.length) });
  L.push(`  §4.7 cut order (applied in order until the projection fits ${pr.budgetCoreH} core-h; every design alike; never dropped: CRN seeds, ref, G5, G6, G8, G12, G14 jams, the uncertainty run):`);
  for (const st of pr.steps) L.push(`    ${st.cut == null ? '   ' : `${st.cut}. `}${(st.cut == null ? 'no cut' : C.PLACEMENT_CUTS.find((c) => c.id === st.cut).label).padEnd(96)} ${String(st.runs).padStart(5)} runs ${st.coreH.toFixed(1).padStart(6)} core-h${st.applied ? '  ← needed' : ''}`);
  L.push(`  → ${pr.fits ? (pr.cuts.length ? `fits with cut(s) ${pr.cuts.join(', ')}` : 'fits without cuts') : `does NOT fit even with all cuts (${pr.coreH.toFixed(1)} core-h)`}${calib ? '' : ' (static estimate: calibrate before deciding)'}`);
  return { text: L.join('\n'), projection: pr };
}

// ------------------------------------------------------------------------------------------------ uncertainty run
async function runUncertainty(opt) {
  const ids = (opt.designs ?? [...C.PLACEMENT_DESIGNS]);
  if (!ids.includes(C.PLACEMENT_REF_DESIGN)) ids.unshift(C.PLACEMENT_REF_DESIGN);
  const draws = opt.draws ?? (opt.quick ? 16 : C.PLACEMENT_RULES.uncertaintyDraws);
  const evalExtra = opt.quick ? { vMax: 20 } : {};
  const t0 = Date.now();
  const { U, plan } = await uncPlan(ids);
  const LHS = U.latinHypercube(draws, plan.dims.length, opt.useed);
  const jobs = [{ i: -1, u: null }, ...LHS.map((u, i) => ({ i, u }))];
  const nW = Math.max(0, Math.min(opt.workers, jobs.length));
  process.stderr.write(`placement uncertainty: ${ids.length} designs, ${draws} draws × ${plan.dims.length} dims (seed ${opt.useed}), ${nW || 'inline'} worker(s)${opt.quick ? ' (QUICK)' : ''}\n`);
  let done = 0;
  const log = () => { done++; if (done % Math.max(1, Math.floor(jobs.length / 10)) === 0 || done === jobs.length) { const el = (Date.now() - t0) / 1000; process.stderr.write(`  ${done}/${jobs.length}, ${el.toFixed(0)} s, ≈ ${((el / done) * (jobs.length - done)).toFixed(0)} s left\n`); } };
  let res;
  if (nW <= 1) {
    res = jobs.map((job) => { const t = Date.now(), results = {}; for (const id of ids) results[id] = slim(U.evaluateDraw(plan, id, job.u, evalExtra)); const r = { i: job.i, results, wallS: (Date.now() - t) / 1000 }; log(); return r; });
  } else {
    res = await new Promise((resolve, reject) => {
      const out = new Array(jobs.length); let next = 0, fin = 0;
      const feed = (w) => { if (next >= jobs.length) { w.postMessage(null); return; } w.k = next++; const j = jobs[w.k]; w.postMessage({ i: j.i, u: j.u ? Array.from(j.u) : null }); };
      for (let k = 0; k < nW; k++) {
        const w = new Worker(SELF, { workerData: { placementUncWorker: true, ids, evalExtra } });
        w.on('message', (r) => { if (r.ready) { feed(w); return; } out[w.k] = r; fin++; log(); if (fin === jobs.length) resolve(out); else feed(w); });
        w.on('error', reject);
      }
    });
  }
  const nominal = res.find((r) => r.i === -1).results;
  const dr = res.filter((r) => r.i >= 0).sort((a, b) => a.i - b.i).map((r) => ({ i: r.i, u: LHS[r.i], results: r.results }));
  const summary = U.summarizePlacement(plan, dr, nominal, { level: C.PLACEMENT_RULES.uncertaintyLevel });
  const cpu = res.reduce((a, r) => a + r.wallS, 0);
  const byScope = {};
  for (const d of plan.dims) { const e = plan.registry.find((x) => x.id === d.entry); byScope[e.scope] = (byScope[e.scope] || 0) + 1; }
  const study = {
    meta: { generated: new Date().toISOString(), designs: ids, draws, seed: opt.useed, quick: opt.quick, dims: plan.dims.length, dimsByScope: byScope, wallS: (Date.now() - t0) / 1000, cpuSecondsPerDesignDraw: cpu / (jobs.length * ids.length), loadavg: os.loadavg().map((x) => x.toFixed(2)).join(' '), scope: 'placement', level: C.PLACEMENT_RULES.uncertaintyLevel },
    registry: U.registryTable(plan).filter((r) => r.scope === 'placement' || r.id === 'drag.boomDownload'),
    nominal, summary: { placement: summary.placement, pairs: summary.pairs ?? null }, draws: dr.map((d) => ({ i: d.i, results: d.results })),
  };
  const S = (d) => C.DESIGN_SHORT[d] || d;
  const md = [`# Placement uncertainty (paired LHS, scope placement)${opt.quick ? ' — QUICK, not for decisions' : ''}`, '', `${draws} draws, seed ${opt.useed}, ${plan.dims.length} dimensions (${Object.entries(byScope).map(([k, v]) => `${v} ${k}`).join(', ')}); ${(study.meta.cpuSecondsPerDesignDraw).toFixed(2)} core-s per design-draw.`, '',
    '| variant | metric | nominal Δ % | 90 % interval % | 95 % interval % | ρ(Δ, E1 download) | n |', '|---|---|---:|---|---|---:|---:|',
    ...summary.placement.pairs.flatMap((p) => ['missionEnergyWh', 'cruisePowerW', 'hoverPowerW', 'enduranceMin', 'tw', 'twBalanced'].map((k) => { const x = p.metrics[k] || {}; const f = (v) => (Number.isFinite(v) ? v.toFixed(2) : '—'); return `| ${S(p.a)} | ${k} | ${f(x.nominalPct)} | ${x.intervalPct ? `[${f(x.intervalPct[0])}, ${f(x.intervalPct[1])}]` : '—'} | ${x.interval95Pct ? `[${f(x.interval95Pct[0])}, ${f(x.interval95Pct[1])}]` : '—'} | ${f(x.e1Rho)} | ${x.n ?? '—'} |`; }))].join('\n');
  if (opt.write) {
    const outDir = path.resolve(ROOT, opt.out);
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, 'uncertainty.json'), JSON.stringify(study, (k, v) => (typeof v === 'number' && !Number.isFinite(v) ? null : v), 1) + '\n');
    fs.writeFileSync(path.join(outDir, 'uncertainty.md'), md + '\n');
    process.stderr.write(`wrote ${path.relative(ROOT, outDir)}/uncertainty.json, uncertainty.md\n`);
  } else process.stdout.write(md + '\n');
  process.stderr.write(`done in ${mmss(study.meta.wallS)} (${study.meta.cpuSecondsPerDesignDraw.toFixed(2)} core-s per design-draw)\n`);
  return 0;
}

// ------------------------------------------------------------------------------------------------ main
export async function main(argv = process.argv.slice(2)) {
  const opt = parseArgs(argv);
  if (opt.help) { console.log(fs.readFileSync(SELF, 'utf8').split('\n').slice(1, 41).map((l) => l.replace(/^\/\/ ?/, '')).join('\n')); return 0; }
  if (opt.registry) {
    const U = await import('../src/analysis/uncertainty.js');
    const { getPreset } = await import('../src/vehicle/presets.js');
    const plan = U.makePlan(C.PLACEMENT_DESIGNS.map((d) => getPreset(d)), {}, { scope: 'placement' });
    const f = path.join(ROOT, 'docs/PARAMETER_REGISTRY.md');
    fs.writeFileSync(f, U.withPlacementRegistrySection(fs.readFileSync(f, 'utf8'), U.placementRegistryMarkdown(plan)));
    process.stderr.write(`wrote the placement section of ${path.relative(ROOT, f)} (${U.PLACEMENT_REGISTRY.length} entries, ${plan.dims.length} dimensions)\n`);
    return 0;
  }
  if (opt.uncertaintyRun) return runUncertainty(opt);

  const t0 = Date.now();
  const versionTag = placementVersionTag();
  const outDir = path.resolve(ROOT, opt.out);
  // a quick calibration is a smoke of the step: written next to the quick outputs, never read by a full run
  const calibFile = path.join(path.resolve(ROOT, opt.quick ? opt.out : opt.outBase), 'calibration.json');
  const calib = readJson(calibFile);
  const designsIn = opt.designs ?? [...C.PLACEMENT_DESIGNS];
  const allDesigns = [...new Set([C.PLACEMENT_REF_DESIGN, ...designsIn])];
  // roles for the sensitivity designs too (ref-asbuilt flies G12 hover cases)
  const { roles, servoRoles } = await loadRoles([...new Set([...allDesigns, ...C.PLACEMENT_SENSITIVITY_DESIGNS])]);
  const uncFile = opt.uncertainty ?? path.join(opt.outBase, 'uncertainty.json');
  const unc = C.reducePlacementUncertainty(readJson(uncFile));
  const strFile = opt.structures ?? 'docs/placement-study/structures.json';
  const structures = readJson(strFile);
  const mk = (cuts) => C.makePlacementContext({ designs: allDesigns, groups: opt.groups ?? undefined, seeds: opt.seeds, quick: opt.quick, versionTag, roles, servoRoles, cuts, uncertainty: unc, structures: structures ? { ...structures, source: strFile } : null });
  let ctx = mk([]);
  if (unc) ctx.uncertaintySource = uncFile;
  const cacheDir = path.resolve(ROOT, opt.cache);
  fs.mkdirSync(cacheDir, { recursive: true });
  // a record carried over from an earlier tag (scripts/placement-carry-over.js, PLAN D5 item 1) keeps its provenance
  const lookup = (specs) => { let n = 0; for (const s of specs) { if (ctx.results.has(s.key) || opt.force) continue; const c = readCache(cacheDir, s.key); if (c) { ctx.results.set(s.key, { metrics: c.metrics, wallS: c.wallS, cached: true, ...(c.provenance ? { provenance: c.provenance } : {}) }); n++; } } return n; };

  // cuts: explicit, auto (from the calibration), none
  const nPrim = (c) => c.designs.filter((d) => C.PLACEMENT_DESIGNS.includes(d)).length;
  const projectionOf = (c, extraOpts = {}) => C.placementProjection(C.expandPlacement(c), calib, { extraCoreH: uncertaintyCoreH(C.PLACEMENT_RULES.uncertaintyDraws, nPrim(c)) + STRUCTURES_CORE_H, budgetCoreH: budgetFor(nPrim(c)), ...extraOpts });
  let cuts = [];
  if (Array.isArray(opt.cuts)) cuts = opt.cuts;
  else if (opt.cuts === 'auto') { if (!calib) throw new Error('--cuts auto needs the calibration (run --calibrate first)'); cuts = projectionOf(ctx).cuts; }
  if (cuts.length) { const res = ctx.results; ctx = mk(cuts); ctx.results = res; if (unc) ctx.uncertaintySource = uncFile; }

  if (opt.list) {
    const specs = C.expandPlacement(ctx);
    lookup(specs);
    console.log(placementListText(specs, ctx, opt.workers, calib).text);
    if (cuts.length) console.log(`  cuts in force: ${cuts.join(', ')}`);
    return 0;
  }

  const cached0 = { n: 0 };
  const errors = new Map();
  let ran = 0;
  const fly = async (todo, label) => {
    const totalCost = todo.reduce((a, s) => a + s.cost, 0);
    let doneCost = 0, nDone = 0;
    const tStage = Date.now();
    process.stderr.write(`${label}: ${todo.length} runs, est. ${mmss(totalCost / Math.max(1, opt.workers))}\n`);
    await runPool(todo, opt.workers, (s, res) => {
      nDone++; doneCost += s.cost;
      if (res && res.error) { errors.set(s.key, res.error); process.stderr.write(`  [${nDone}/${todo.length}] ERROR ${s.group} ${C.DESIGN_SHORT[s.design]} ${s.scenario}: ${res.error.split('\n')[0]}\n`); return; }
      ran++;
      ctx.results.set(s.key, { metrics: res.metrics, wallS: res.wallS });
      writeCache(cacheDir, s, res);
      const el = (Date.now() - tStage) / 1000, eta = doneCost > 0 ? (el * (totalCost - doneCost)) / doneCost : NaN, m = res.metrics || {};
      const tag = s.method === 'trim' ? 'trim' : s.faults && s.faults.length ? m.outcome : m.missionPass ?? m.pass ? 'pass' : `FAIL(${(m.failures || []).slice(0, 2).join(',')})`;
      process.stderr.write(`  [${nDone}/${todo.length}] ${mmss(el)} ETA ${mmss(eta)}  ${s.group.padEnd(4)} ${(C.DESIGN_SHORT[s.design] || s.design).padEnd(16)} ${s.scenario.slice(0, 54).padEnd(54)} ${(res.wallS ?? 0).toFixed(1).padStart(6)} s  ${tag}\n`);
    });
  };

  // §4.7 calibration step: the reference's G8 group only
  if (opt.calibrate) {
    const cs = C.placementCalibrationSpecs(ctx);
    cached0.n += lookup(cs);
    const todo = cs.filter((s) => !ctx.results.has(s.key));
    if (todo.length) await fly(todo, 'calibration (reference G8)');
    const cal = C.placementCalibration(ctx, cs, { extra: { generated: new Date().toISOString(), versionTag, workers: opt.workers, loadavg: os.loadavg().map((x) => x.toFixed(2)).join(' '), cpus: os.cpus().length, quick: opt.quick } });
    if (!cal) { process.stderr.write('calibration: no finished run\n'); return 1; }
    if (cal.cached) process.stderr.write(`note: ${cal.cached} of the ${cal.runs} calibration runs came from the cache (their wall times are those of the run that produced them)\n`);
    const pr = C.placementProjection(C.expandPlacement(ctx), cal, { extraCoreH: uncertaintyCoreH(C.PLACEMENT_RULES.uncertaintyDraws, nPrim(ctx)) + STRUCTURES_CORE_H, budgetCoreH: budgetFor(nPrim(ctx)), listAll: true });
    console.log(`calibration: ${cal.runs} reference G8 runs, ${cal.sPerRun.toFixed(1)} s/run, ${cal.coreSPerSimS.toFixed(4)} core-s per sim-s (${cal.realTimeFactor.toFixed(1)}× real time; ${cal.estimatorRatio != null ? `${cal.estimatorRatio.toFixed(2)}× the static estimator` : '—'}), load ${cal.loadavg}`);
    const allSpecs = C.expandPlacement(ctx);
    lookup(allSpecs); // the 'to run' column counts the cache, as --list does
    console.log(placementListText(allSpecs, ctx, opt.workers, cal).text);
    console.log(pr.cuts.length ? `→ record cut(s) ${pr.cuts.join(', ')} in PLAN.md Deviations (dated, before any variant flies), then run with --cuts auto` : '→ no cut needed: run with --cuts none');
    if (opt.write) { fs.mkdirSync(path.dirname(calibFile), { recursive: true }); fs.writeFileSync(calibFile, JSON.stringify({ ...cal, projection: { coreH: pr.coreH, fits: pr.fits, cuts: pr.cuts, steps: pr.steps } }, null, 1) + '\n'); process.stderr.write(`wrote ${path.relative(ROOT, calibFile)}\n`); }
    return errors.size ? 1 : 0;
  }

  // full run guard (§4.7): calibrated, and the cuts decided, before any variant flies
  const variantsFly = ctx.designs.some((d) => d !== C.PLACEMENT_REF_DESIGN);
  if (!opt.quick && variantsFly && opt.cuts == null) {
    if (!calib && !opt.skipCalibration) throw new Error(`no calibration (${path.relative(ROOT, calibFile)}): run --calibrate first (PLAN §4.7), or pass --skip-calibration`);
    if (calib) { const pr = projectionOf(ctx); if (pr.cuts.length) throw new Error(`the calibration projects ${pr.steps[0].coreH.toFixed(1)} core-h > ${pr.budgetCoreH}: record cut(s) ${pr.cuts.join(', ')} in PLAN.md Deviations and pass --cuts auto (or --cuts none to override)`); }
  }

  process.stderr.write(`placement campaign ${versionTag}: ${ctx.designs.map((d) => C.DESIGN_SHORT[d]).join(',')}; groups ${ctx.groups.join(',')}; ${opt.quick ? 'QUICK; ' : ''}cuts ${cuts.join(',') || 'none'}; workers ${opt.workers}; cache ${path.relative(ROOT, cacheDir)}\n`);
  let prev = -1;
  for (let stage = 1; stage <= opt.maxStages; stage++) {
    const specs = C.expandPlacement(ctx);
    cached0.n += lookup(specs);
    const todo = specs.filter((s) => !ctx.results.has(s.key) && !errors.has(s.key));
    if (todo.length === 0 && specs.length === prev) break;
    prev = specs.length;
    if (!todo.length) continue;
    await fly(todo, `stage ${stage}`);
  }

  const specs = C.expandPlacement(ctx);
  const wall = (Date.now() - t0) / 1000;
  const { provenance } = await import('./validate.js');
  const { SIM_DEFAULTS } = await import('../src/sim/simulator.js');
  const prov = provenance({ ...SIM_DEFAULTS, versionTag, designs: ctx.designs, groups: ctx.groups, quick: !!opt.quick, cuts }, { entries: ['scripts/placement-campaign.js'] });
  const summary = C.aggregatePlacement(ctx, {
    generated: new Date().toISOString(), provenance: prov, runtimeS: wall, runsTotal: specs.length, runsCached: cached0.n, runsExecuted: ran, calibration: calib ? { coreSPerSimS: calib.coreSPerSimS, sPerRun: calib.sPerRun, runs: calib.runs, generated: calib.generated ?? null } : null,
    uncertaintyFile: unc ? uncFile : null, structuresFile: structures ? strFile : null,
    errors: [...errors].map(([key, e]) => { const s = specs.find((x) => x.key === key); return { key, group: s?.group, design: s?.design, scenario: s?.scenario, error: e.split('\n')[0] }; }),
  });
  const md = C.renderPlacementSummaryMd(summary);
  if (opt.write) {
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, 'results.jsonl'), specs.map((s) => JSON.stringify(C.resultLine(s, ctx.results.get(s.key) || (errors.has(s.key) ? { error: errors.get(s.key) } : null)))).join('\n') + '\n');
    fs.writeFileSync(path.join(outDir, 'summary.json'), JSON.stringify(summary, null, 1));
    fs.writeFileSync(path.join(outDir, 'summary.md'), md + '\n');
    fs.writeFileSync(path.join(outDir, 'tables.md'), C.renderPlacementTablesMd(summary) + '\n');
    const { buildPlacementFigures } = await import('./campaign-report.js');
    const figs = buildPlacementFigures(summary);
    fs.mkdirSync(path.join(outDir, 'figures'), { recursive: true });
    for (const [name, svg] of Object.entries(figs)) fs.writeFileSync(path.join(outDir, 'figures', `${name}.svg`), svg);
    process.stderr.write(`wrote ${path.relative(ROOT, outDir)}/results.jsonl, summary.json, summary.md, tables.md, figures/ (${Object.keys(figs).join(', ')})\n`);
  } else process.stdout.write(md + '\n');
  process.stderr.write(`done: ${specs.length} runs (${ran} executed, ${cached0.n} from cache, ${errors.size} errors) in ${mmss(wall)}\n`);
  return errors.size ? 1 : 0;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === SELF) {
  main().then((code) => { process.exitCode = code; }).catch((e) => { console.error(e && e.message ? `error: ${e.message}` : e); process.exit(2); });
}
