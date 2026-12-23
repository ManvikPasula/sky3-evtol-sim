#!/usr/bin/env node
// scripts/campaign.js — design-comparison campaign runner (tilt-2p2 vs quadplane vs tailsitter-quad).
//
//   node scripts/campaign.js [--groups G1,G8,...] [--designs tilt-2p2,quadplane,tailsitter-quad] [--seeds 0,5,9]
//                            [--workers N] [--quick] [--out docs/campaign] [--no-write] [--force] [--cache DIR] [--list]
//
// Scenario registry, variant builders, executors, statistics and rendering live in src/analysis/campaign.js; this file is
// the CLI, the worker-thread pool and the resumable cache:
//   * every run has a stable key = hash(code version tag, design, variant, method, env, mission, seed, sensors, faults,
//     plant, maxTime, steady); its result is stored in <cache>/<key>.json the moment it finishes, so an interrupted
//     campaign resumes where it stopped. The code version tag = CAMPAIGN_VERSION + a hash of the simulator / analysis
//     sources and scripts/validate.js (any physics, control or criteria change invalidates the cache). Errors are not cached.
//   * runs are expanded in stages: G6's verification flights depend on the trim basis and the flown basis missions, so the
//     registry is re-expanded after each stage until nothing new appears.
//   * --workers N worker threads (default 2: the machine is shared), longest runs first, progress with ETA on stderr.
//   * outputs (unless --no-write): <out>/results.jsonl (one line per run), summary.json (aggregates, winners, envelopes,
//     crossovers, composed-energy verification), summary.md (compact tables). --no-write prints summary.md to stdout.
//     summary.json / .md carry the provenance (git commit, code hash, node, command line, dt, controller rate, seeds) and the
//     result-status counts per design; every results.jsonl line its status / missionPass (validate.js evaluateRun).

import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import crypto from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import * as C from '../src/analysis/campaign.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);

// ------------------------------------------------------------------------------------------------ worker side
if (!isMainThread && workerData && workerData.campaignWorker) {
  const { evaluateRun } = await import('./validate.js');
  parentPort.on('message', (spec) => {
    if (spec === null) { process.exit(0); }
    let res;
    try { res = C.executeRun(spec, { evaluateRun }); } catch (e) { res = { key: spec.key, error: String((e && e.stack) || e) }; }
    parentPort.postMessage(res);
  });
}

// ------------------------------------------------------------------------------------------------ helpers
export function parseArgs(argv) {
  const o = { groups: null, designs: null, seeds: null, workers: 2, quick: false, out: 'docs/campaign', write: true, force: false, cache: '.campaign-cache', list: false, maxStages: 6 };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = () => argv[++i];
    if (a === '--groups') o.groups = next().split(',').map((s) => s.trim().toUpperCase()).filter(Boolean);
    else if (a === '--designs') o.designs = next().split(',').map((s) => s.trim()).filter(Boolean);
    else if (a === '--seeds') o.seeds = next().split(',').map(Number).filter(Number.isFinite);
    else if (a === '--workers') o.workers = Math.max(0, parseInt(next(), 10) || 0);
    else if (a === '--quick') o.quick = true;
    else if (a === '--out') o.out = next();
    else if (a === '--no-write') o.write = false;
    else if (a === '--force') o.force = true;
    else if (a === '--cache') o.cache = next();
    else if (a === '--list') o.list = true;
    else if (a === '--max-stages') o.maxStages = parseInt(next(), 10) || 6;
    else if (a === '--help' || a === '-h') o.help = true;
    else throw new Error(`unknown argument ${a}`);
  }
  if (o.groups) for (const g of o.groups) if (!C.GROUPS[g]) throw new Error(`unknown group ${g} (have ${Object.keys(C.GROUPS).join(', ')})`);
  if (o.designs) for (const d of o.designs) if (!C.DESIGNS.includes(d)) throw new Error(`unknown design ${d} (have ${C.DESIGNS.join(', ')})`);
  return o;
}

/** Code version tag: CAMPAIGN_VERSION + sha256 of the sources a result depends on (campaign aggregation code excluded). */
export function codeVersionTag() {
  const files = [];
  const walk = (dir) => {
    if (!fs.existsSync(dir)) return;
    for (const e of fs.readdirSync(dir, { withFileTypes: true }).sort((a, b) => a.name.localeCompare(b.name))) {
      const p = path.join(dir, e.name);
      if (e.isDirectory()) walk(p);
      else if (e.name.endsWith('.js') && p !== path.join(ROOT, 'src/analysis/campaign.js')) files.push(p);
    }
  };
  for (const d of ['core', 'physics', 'vehicle', 'control', 'sim', 'analysis']) walk(path.join(ROOT, 'src', d));
  files.push(path.join(ROOT, 'scripts/validate.js'));
  const h = crypto.createHash('sha256');
  for (const f of files) { h.update(path.relative(ROOT, f)); h.update('\0'); h.update(fs.readFileSync(f)); h.update('\0'); }
  return `${C.CAMPAIGN_VERSION}-${h.digest('hex').slice(0, 12)}`;
}

async function loadRoles(designs) {
  try {
    const { rotorRoles } = await import('../src/sim/faults.js');
    const { getPreset } = await import('../src/vehicle/presets.js');
    const { buildVehicle } = await import('../src/vehicle/builder.js');
    return Object.fromEntries(designs.map((d) => [d, rotorRoles(buildVehicle(getPreset(d)))]));
  } catch (e) {
    process.stderr.write(`warning: rotor roles unavailable (${e.message}); G12 will be empty\n`);
    return null;
  }
}

const mmss = (s) => { if (!Number.isFinite(s) || s < 0) return '--:--'; s = Math.round(s); const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), x = s % 60; return h ? `${h}:${String(m).padStart(2, '0')}:${String(x).padStart(2, '0')}` : `${m}:${String(x).padStart(2, '0')}`; };

function cachePath(dir, key) { return path.join(dir, `${key}.json`); }
function readCache(dir, key) {
  try { const j = JSON.parse(fs.readFileSync(cachePath(dir, key), 'utf8')); return j && j.metrics ? j : null; } catch { return null; }
}
function writeCache(dir, spec, res) {
  const tmp = cachePath(dir, `${spec.key}.${process.pid}.tmp`);
  fs.writeFileSync(tmp, JSON.stringify({ key: spec.key, fields: C.keyFields(spec), group: spec.group, scenario: spec.scenario, wallS: res.wallS, metrics: res.metrics }));
  fs.renameSync(tmp, cachePath(dir, spec.key));
}

/**
 * Run specs on a worker pool (nWorkers ≥ 1) or inline (0); onResult(spec, res) per finished run. Longest first.
 * Resolves when all are done. Workers are terminated on completion or failure.
 */
async function runPool(specs, nWorkers, onResult) {
  const jobs = [...specs].sort((a, b) => b.cost - a.cost);
  if (nWorkers <= 0) {
    const { evaluateRun } = await import('./validate.js');
    for (const s of jobs) {
      let res;
      try { res = C.executeRun(s, { evaluateRun }); } catch (e) { res = { key: s.key, error: String((e && e.stack) || e) }; }
      onResult(s, res);
    }
    return;
  }
  const n = Math.min(nWorkers, jobs.length);
  await new Promise((resolve, reject) => {
    let next = 0, done = 0;
    const workers = [];
    const stopAll = () => { for (const w of workers) w.terminate(); };
    process.once('SIGINT', () => { stopAll(); process.stderr.write('\ninterrupted — finished runs are cached; rerun to resume\n'); process.exit(130); });
    const feed = (w) => {
      if (next >= jobs.length) { w.postMessage(null); return; }
      w.job = jobs[next++];
      w.postMessage(w.job);
    };
    for (let k = 0; k < n; k++) {
      const w = new Worker(SELF, { workerData: { campaignWorker: true } });
      w.on('message', (res) => {
        const s = w.job;
        try { onResult(s, res); } catch (e) { stopAll(); reject(e); return; }
        done++;
        if (done === jobs.length) { for (const x of workers) x.postMessage(null); resolve(); } else feed(w);
      });
      w.on('error', (e) => {
        // a worker crash (e.g. out of memory) fails that run only; replace the worker and continue
        const s = w.job;
        onResult(s, { key: s?.key, error: `worker error: ${String((e && e.stack) || e)}` });
        done++;
        const i = workers.indexOf(w);
        if (done === jobs.length) { for (const x of workers) if (x !== w) x.postMessage(null); resolve(); return; }
        const nw = new Worker(SELF, { workerData: { campaignWorker: true } });
        nw.on('message', w.listeners('message')[0]);
        nw.on('error', w.listeners('error')[0]);
        workers[i] = nw;
        feed(nw);
      });
      workers.push(w);
      feed(w);
    }
  });
}

// ------------------------------------------------------------------------------------------------ main
/**
 * Stage loop end: nothing left to run AND the last expansion added no run. A later stage's runs (G6 plans expanded from
 * the basis results just read from the cache) can all be cached as well; they must still be looked up, or a cache-only
 * regeneration would write them as missing.
 */
export function stagesDone(todoCount, specCount, prevSpecCount) { return todoCount === 0 && specCount === prevSpecCount; }

export async function main(argv = process.argv.slice(2)) {
  const opt = parseArgs(argv);
  if (opt.help) { console.log(fs.readFileSync(SELF, 'utf8').split('\n').slice(1, 20).map((l) => l.replace(/^\/\/ ?/, '')).join('\n')); return 0; }
  const t0 = Date.now();
  const versionTag = codeVersionTag();
  const designs = opt.designs ?? [...C.DESIGNS];
  const roles = await loadRoles(designs);
  const ctx = C.makeContext({ designs, groups: opt.groups ?? Object.keys(C.GROUPS), seeds: opt.seeds, quick: opt.quick, versionTag, roles });
  const cacheDir = path.resolve(ROOT, opt.cache);
  fs.mkdirSync(cacheDir, { recursive: true });
  const errors = new Map();
  let cached = 0, ran = 0;
  process.stderr.write(`campaign ${versionTag}: groups ${ctx.groups.join(',')}; designs ${designs.join(',')}; ${opt.quick ? 'QUICK; ' : ''}workers ${opt.workers}; cache ${path.relative(ROOT, cacheDir) || cacheDir}\n`);

  let prevSpecCount = -1;
  for (let stage = 1; stage <= opt.maxStages; stage++) {
    const specs = C.expandAll(ctx);
    // cache lookup
    for (const s of specs) {
      if (ctx.results.has(s.key) || errors.has(s.key) || opt.force) continue;
      const c = readCache(cacheDir, s.key);
      if (c) { ctx.results.set(s.key, { metrics: c.metrics, wallS: c.wallS, cached: true }); cached++; }
    }
    const todo = specs.filter((s) => !ctx.results.has(s.key) && !errors.has(s.key));
    if (opt.list) {
      const by = {};
      for (const s of specs) { const b = (by[s.group] ||= { runs: 0, flown: 0, todo: 0, cost: 0, todoCost: 0, simS: 0 }); b.runs++; if (s.method === 'flown') { b.flown++; b.simS += s.expectSimS ?? 0; } b.cost += s.cost; if (!ctx.results.has(s.key)) { b.todo++; b.todoCost += s.cost; } }
      console.log(`stage ${stage} expansion (later stages add G6 plans that depend on these results):`);
      for (const [g, b] of Object.entries(by)) console.log(`  ${g.padEnd(4)} ${String(b.runs).padStart(5)} runs (${b.flown} flown, ${(b.simS / 3600).toFixed(1)} sim-h), ${String(b.todo).padStart(5)} to run, est. ${mmss(b.todoCost)} single-core`);
      const tc = todo.reduce((a, s) => a + s.cost, 0);
      console.log(`  total ${specs.length} runs, ${todo.length} to run, est. ${mmss(tc)} single-core, ~${mmss(tc / Math.max(1, opt.workers))} on ${Math.max(1, opt.workers)} worker(s)`);
      return 0;
    }
    if (stagesDone(todo.length, specs.length, prevSpecCount)) break;
    prevSpecCount = specs.length;
    if (!todo.length) continue;   // all cached: re-expand (later-stage runs may depend on what was just read)
    const totalCost = todo.reduce((a, s) => a + s.cost, 0);
    let doneCost = 0, doneWall = 0, nDone = 0;
    const tStage = Date.now();
    process.stderr.write(`stage ${stage}: ${todo.length} runs to fly/trim (${specs.length - todo.length} cached or done), est. ${mmss(totalCost / Math.max(1, opt.workers))}\n`);
    await runPool(todo, opt.workers, (s, res) => {
      nDone++;
      doneCost += s.cost;
      if (res && res.error) {
        errors.set(s.key, res.error);
        process.stderr.write(`  [${nDone}/${todo.length}] ERROR ${s.group} ${s.design} ${s.scenario}: ${res.error.split('\n')[0]}\n`);
        return;
      }
      ran++;
      doneWall += res.wallS || 0;
      ctx.results.set(s.key, { metrics: res.metrics, wallS: res.wallS });
      writeCache(cacheDir, s, res);
      const el = (Date.now() - tStage) / 1000;
      const eta = doneCost > 0 ? (el * (totalCost - doneCost)) / doneCost : NaN;
      const m = res.metrics || {};
      const fails = m.pass === false ? ` FAIL(${(m.failures || []).slice(0, 3).join(',')})` : '';
      const tag = s.method === 'trim' ? 'trim' : s.faults && s.faults.length ? `${m.outcome}${fails}` : m.pass ? 'pass' : fails.trim() || m.outcome;
      process.stderr.write(`  [${nDone}/${todo.length}] ${mmss(el)} ETA ${mmss(eta)}  ${s.group.padEnd(4)} ${C.DESIGN_SHORT[s.design].padEnd(10)} ${s.scenario.slice(0, 58).padEnd(58)} ${(res.wallS ?? 0).toFixed(1).padStart(6)} s  ${tag}\n`);
    });
  }

  const specs = C.expandAll(ctx);
  const wall = (Date.now() - t0) / 1000;
  // provenance of the written results (git, code hash of this script's import closure, node, command line, numerics, seeds);
  // the cache key keeps using versionTag
  const { provenance } = await import('./validate.js');
  const { SIM_DEFAULTS } = await import('../src/sim/simulator.js');
  const prov = provenance({ ...SIM_DEFAULTS, seeds: ctx.seeds, versionTag, designs, groups: ctx.groups, quick: !!opt.quick }, { entries: ['scripts/campaign.js'] });
  const summary = C.aggregateAll(ctx, {
    generated: new Date().toISOString(), provenance: prov, runtimeS: wall, runsTotal: specs.length, runsCached: cached, runsExecuted: ran,
    errors: [...errors].map(([key, e]) => { const s = specs.find((x) => x.key === key); return { key, group: s?.group, design: s?.design, scenario: s?.scenario, error: e.split('\n')[0] }; }),
  });
  const md = C.renderSummaryMd(summary);
  if (opt.write) {
    const outDir = path.resolve(ROOT, opt.out);
    fs.mkdirSync(outDir, { recursive: true });
    const lines = specs.map((s) => JSON.stringify(C.resultLine(s, ctx.results.get(s.key) || (errors.has(s.key) ? { error: errors.get(s.key) } : null))));
    fs.writeFileSync(path.join(outDir, 'results.jsonl'), lines.join('\n') + '\n');
    fs.writeFileSync(path.join(outDir, 'summary.json'), JSON.stringify(summary, null, 1));
    fs.writeFileSync(path.join(outDir, 'summary.md'), md);
    process.stderr.write(`wrote ${path.relative(ROOT, outDir)}/results.jsonl, summary.json, summary.md\n`);
  } else {
    process.stdout.write(md + '\n');
  }
  process.stderr.write(`done: ${specs.length} runs (${ran} executed, ${cached} from cache, ${errors.size} errors) in ${mmss(wall)}\n`);
  return errors.size ? 1 : 0;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === SELF) {
  main().then((code) => { process.exitCode = code; }).catch((e) => { console.error(e); process.exit(2); });
}
