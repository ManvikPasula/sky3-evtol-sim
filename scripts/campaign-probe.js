#!/usr/bin/env node
// scripts/campaign-probe.js — UNSCORED controller-sensitivity probe of the tailsitter's robustness deficit.
//
//   node scripts/campaign-probe.js [--workers N] [--stages verify,select,confirm,energy,highwind,diagnose] [--settings S1]
//                                  [--best Sx] [--out docs/campaign-updated] [--no-write] [--force] [--cache DIR] [--list]
//
// How much of the tailsitter-quad's G8 / G9 deficit is this simulator's controller strategy / tuning rather than the
// configuration? Re-flies the campaign's G8 tailsitter cells (calm, 3 / 5 / 6.5 / 8 m/s × 5 directions × seeds 0/5/9;
// specs built by src/analysis/campaign.js GROUPS.G8.expand, so environment, turbulence seeds, mission, sensors, simulator
// seed and maxTime are identical) with up to six candidate settings of EXISTING per-preset parameters (no code change),
// scores them with scripts/validate.js evaluateRun exactly like G8 (campaign flownMetrics), picks the best by the
// pre-registered rule, confirms it (and the unmodified tailsitter) on two fresh seeds, flies its G6 energy flights, and
// tabulates the existing G9 hover-hold records by wind direction (heading approximation; no new flights).
// The pre-registration (candidates, reasons, rules) is the hand-written part of <out>/probe.md, written before any
// candidate was flown; this script reads the campaign records from <out>/results.jsonl, fills the generated block of
// <out>/probe.md and writes <out>/probe.json (--out, default docs/campaign-updated: the re-run on the audited physics;
// --out docs/campaign reproduces the original probe against the original records).
// probe-2: success is the campaign's D-G1 rule (mission criteria AND no operational-limit violation; the hold rule of the
// G9 heading table likewise) — identical to the old `m.pass` on records without limit categories; the selection cells stay
// the pre-registered seeds 0/5/9 although the campaign's G8 now flies six seeds; --out.
//
// Stages (default all, in this order): verify (5 baseline cells re-flown with the probe executor must reproduce the
// cached campaign metrics), select (6 settings × 63 cells), confirm (best + baseline × 42 fresh-seed cells), energy
// (best: G6 basis A + reference-plan verification flight), highwind (exploratory, added after the selection results:
// S5 on the 10 / 12 m/s G8 cells), diagnose (telemetry: 3 back-transition cases nominal / best / S4, 3 take-off cases
// nominal / S5). Runs are cached in <cache>/<key>.json (key = code version tag + probe version + run fields +
// overrides). Nothing here writes to results.jsonl / summary.* or changes a scored result.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import * as C from '../src/analysis/campaign.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { setByPath } from '../src/vehicle/schema.js';
import { Simulator } from '../src/sim/simulator.js';
import { qRotate } from '../src/core/math.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);
const DEG = Math.PI / 180;

// ------------------------------------------------------------------------------------------------ pre-registered set-up
/** Bump when the probe's executor or diagnostics change (part of every probe cache key). */
export const PROBE_VERSION = 'probe-2';
export const DESIGN = 'tailsitter-quad';
/** Candidate settings (docs/campaign/probe.md §1.2, fixed before any of them was flown). Values in schema units. */
export const CANDIDATES = Object.freeze([
  { id: 'S1', name: 'rate60', overrides: { 'transition.tailsitterBackRate': 60 * DEG } },
  { id: 'S2', name: 'sink0.3', overrides: { 'control.tsAlphaProtSink': 0.3 } },
  { id: 'S3', name: 'sink0.3+rate60', overrides: { 'control.tsAlphaProtSink': 0.3, 'transition.tailsitterBackRate': 60 * DEG } },
  { id: 'S4', name: 'flare', overrides: { 'control.tsAlphaProtSink': 0, 'transition.tailsitterBackRate': 60 * DEG } },
  { id: 'S5', name: 'lean65', overrides: { 'control.tiltMaxWindDeg': 65 } },
  { id: 'S6', name: 'combo', overrides: { 'control.tsAlphaProtSink': 0.3, 'transition.tailsitterBackRate': 60 * DEG, 'control.tiltMaxWindDeg': 65 } },
]);
export const SELECT_WINDS = Object.freeze([0, 3, 5, 6.5, 8]);
/** Selection metric: total passes over these winds (calm + 3 + 5 + 6.5 m/s, n = 48). */
export const SCORE_WINDS = Object.freeze([0, 3, 5, 6.5]);
export const FRESH_SEEDS = Object.freeze([17, 23]);   // never used: campaign G8 0/5/9/101/211/307, validate.js robustness 0/5/9/13
/** Pre-registered selection seeds (the original campaign's G8 seeds; campaign-3 appended three more, not used here). */
export const PROBE_SEEDS = Object.freeze([0, 5, 9]);
/** Baseline cells re-flown with the probe executor (reproducibility check): [wind, dir, seed]. */
export const VERIFY_CELLS = Object.freeze([[0, 0, 0], [3, 0, 5], [5, 45, 5], [6.5, 135, 0], [8, 90, 9]]);
/** Diagnostic telemetry cases (nominal and best): [wind, dir, seed, kind]. */
export const DIAG_CASES = Object.freeze([[6.5, 135, 0, 'back'], [6.5, 45, 0, 'back'], [6.5, 90, 9, 'back'], [8, 180, 0, 'climb'], [10, 0, 5, 'climb'], [10, 90, 5, 'climb']]);
/** Pre-declared hover orientation per design for the G9 heading approximation (dir of the wind, 0 = head-on). */
export const G9_HEADING = Object.freeze({ 'tilt-2p2': 0, quadplane: 0, 'tailsitter-quad': 90 });
const DIR_NAME = { 0: 'head', 90: 'cross', 180: 'tail' };
const DIR_NAME_TS = { 0: 'belly-on', 90: 'edge-on', 180: 'back-on' };

const fmt = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : '—');
const pct = (x) => (x == null ? '—' : `${Math.round(100 * x)}`);
const ci = (k, n) => { const w = C.wilson(k, n); return w.n ? `${k}/${n} [${pct(w.lo)}–${pct(w.hi)} %]` : '—'; };
const overlap = (a, b) => a.lo <= b.hi && b.lo <= a.hi;

// ------------------------------------------------------------------------------------------------ run specs
/** G8 tailsitter cells (campaign specs) for the given winds and seeds (default the pre-registered 0/5/9). */
export function g8Cells(versionTag, { winds = SELECT_WINDS, seeds = PROBE_SEEDS } = {}) {
  const ctx = C.makeContext({ versionTag, designs: [DESIGN], seeds: [...seeds] });
  return C.GROUPS.G8.expand(ctx).filter((s) => winds.includes(s.tags.w));
}

/** Probe run spec: the campaign spec + parameter overrides; its own cache key (overrides are not in the campaign key). */
export function probeSpec(spec, setting, versionTag) {
  const overrides = setting?.overrides ?? {};
  const s = { ...spec, setting: setting?.id ?? 'base', overrides };
  s.probeKey = C.hashString(`${versionTag}|${PROBE_VERSION}|${C.stableStringify({ ...C.keyFields(spec), overrides })}`);
  return s;
}

/** Preset parameters of a probe run: the campaign variant, then the overrides (existing schema / preset fields). */
export function probeParams(spec) {
  const { params } = C.applyVariant(getPreset(spec.design), spec.variant);
  for (const [p, v] of Object.entries(spec.overrides || {})) setByPath(params, p, v);
  return params;
}

/**
 * Fly one probe run: identical to campaign executeFlown (same Simulator options, telemetry rate, early stop for fault
 * runs) except that the overrides are applied to the preset parameters before buildVehicle.
 */
export function executeProbe(spec, evaluateRun) {
  const model = buildVehicle(probeParams(spec));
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
  return C.flownMetrics(sim.summary(), sim, sim.log, spec, evaluateRun);
}

/**
 * Diagnostic flight with telemetry (10 Hz): back-transition anatomy (α-ceiling activity, sink release, rotor take-over)
 * and take-off / hover-in-wind anatomy (lean against the cap, kite lift of the wing, thrust, climb rate).
 */
export function diagnoseRun(spec) {
  const model = buildVehicle(probeParams(spec));
  const sim = new Simulator(model, { env: spec.env, missionType: spec.mission.type, missionOpts: spec.mission.opts || {}, sensors: spec.sensors ?? 'realistic', seed: 1 + (spec.seed || 0), maxTime: spec.maxTime, logHz: 10 });
  sim.start();
  const W = model.mass * 9.80665, vs = model.derived.vStall;
  const cap = (model.control.tiltMaxWindDeg ?? model.control.tiltMaxDeg ?? 30);
  const takeoffAlt = spec.mission.opts?.takeoffAlt ?? 30;
  const windFrom = spec.env?.wind?.meanSpeed > 0 ? spec.env.wind.meanDirDeg : null;
  const back = { samples: 0 }, climb = { n: 0, capN: 0, L: 0, T: 0, RL: 0, minRpm: Infinity, maxAlt: 0, vzHigh: [], belly: [] };
  let bt = null, prevCeil = null;
  while (!sim.finished && !sim.crashed && sim.state.t < spec.maxTime) {
    sim.step(0.1);
    const s = sim.state, ct = sim.ctrl, f = sim.log[sim.log.length - 1];
    if (!f) continue;
    const bx = qRotate(s.q, [1, 0, 0]);
    const elev = Math.asin(Math.max(-1, Math.min(1, -bx[2]))) / DEG;
    const thrust = f.rotors.reduce((a, r) => a + r.thrust, 0);
    if ((ct.mode === 'takeoff' || ct.mode === 'hover') && !bt && f.alt > 10) {
      climb.n++;
      if (90 - elev >= cap - 1) climb.capN++;
      climb.L += f.wingLift / W; climb.T += thrust / W; climb.RL += f.rotorLift / W;
      climb.minRpm = Math.min(climb.minRpm, ...f.rotors.map((r) => r.rpm));
      if (f.alt > takeoffAlt + 5) climb.vzHigh.push(f.vz);
      const bz = qRotate(s.q, [0, 0, 1]);
      climb.belly.push(Math.atan2(bz[1], bz[0]) / DEG);
    }
    climb.maxAlt = Math.max(climb.maxAlt, f.alt);
    if (ct.mode === 'back' && !bt) bt = { t0: s.t, alt0: f.alt, V0: f.airspeed, ceilOnT: 0, toggles: 0, minVceil: Infinity, rel: null, rotor50: null, maxDrop: 0, maxAlphaFast: -Infinity };
    if (bt && ct.mode === 'back') {
      const ceilOn = ct.tsAoaCeil != null;
      if (ceilOn) { bt.ceilOnT += 0.1; bt.minVceil = Math.min(bt.minVceil, f.airspeed / vs); }
      if (prevCeil === false && ceilOn && !ct.tsAoaRelease) bt.toggles++;
      prevCeil = ceilOn;
      const drop = bt.alt0 - f.alt;
      bt.maxDrop = Math.max(bt.maxDrop, drop);
      if (ct.tsAoaRelease && !bt.rel) bt.rel = { t: s.t - bt.t0, VVs: f.airspeed / vs, drop };
      if (bt.rel && bt.rotor50 == null && f.rotorLift >= 0.5 * W) bt.rotor50 = s.t - bt.t0 - bt.rel.t;
      if (f.airspeed >= 1.1 * vs) bt.maxAlphaFast = Math.max(bt.maxAlphaFast, f.alphaWing);
    }
  }
  const sm = sim.summary();
  const mean = (x, n) => (n ? x / n : null);
  const bellyMean = climb.belly.length ? Math.atan2(climb.belly.reduce((a, b) => a + Math.sin(b * DEG), 0), climb.belly.reduce((a, b) => a + Math.cos(b * DEG), 0)) / DEG : null;
  let orient = null;
  if (windFrom != null && bellyMean != null) {
    const rel = Math.abs(((windFrom - bellyMean + 540) % 360) - 180);   // 0 = wind onto the belly, 180 = onto the back
    orient = rel < 30 ? 'belly-on' : rel > 150 ? 'back-on' : rel > 60 && rel < 120 ? 'edge-on' : 'oblique';
  }
  return {
    vsMs: vs, leanCapDeg: cap,
    takeoff: { completedAtS: (sm.events || []).find((e) => e.type === 'takeoff-complete')?.t ?? null, maxAltM: climb.maxAlt, samples: climb.n,
      atCapFrac: climb.n ? climb.capN / climb.n : null, wingLiftW: mean(climb.L, climb.n), thrustW: mean(climb.T, climb.n), rotorLiftW: mean(climb.RL, climb.n),
      minRpm: Number.isFinite(climb.minRpm) ? climb.minRpm : null, climbRateAboveTargetMs: climb.vzHigh.length ? climb.vzHigh.reduce((a, b) => a + b, 0) / climb.vzHigh.length : null, orientation: orient },
    back: bt ? { V0Vs: bt.V0 / vs, ceilingActiveS: bt.ceilOnT, ceilingReengaged: bt.toggles, minVVsCeilingActive: Number.isFinite(bt.minVceil) ? bt.minVceil : null,
      sinkReleaseAtS: bt.rel?.t ?? null, VVsAtRelease: bt.rel?.VVs ?? null, dropAtReleaseM: bt.rel?.drop ?? null, rotorHalfWeightAfterReleaseS: bt.rotor50, maxDropM: bt.maxDrop,
      maxAlphaAt1p1VsDeg: Number.isFinite(bt.maxAlphaFast) ? bt.maxAlphaFast : null, altLossM: sm.back?.altLoss ?? null, altGainM: sm.back?.altGain ?? null, stallLoad: sm.back?.maxStallLoadAtVs ?? null, durationS: sm.back?.duration ?? null } : null,
    finished: !!sm.finished, crashed: !!sm.crashed,
  };
}

// ------------------------------------------------------------------------------------------------ worker side
if (!isMainThread && workerData && workerData.probeWorker) {
  const { evaluateRun } = await import('./validate.js');
  parentPort.on('message', (job) => {
    if (job === null) { process.exit(0); }
    const t0 = Date.now();
    let res;
    try {
      const out = job.kind === 'diag' ? diagnoseRun(job.spec) : executeProbe(job.spec, evaluateRun);
      res = { probeKey: job.spec.probeKey, kind: job.kind, out: JSON.parse(JSON.stringify(out, (k, v) => (typeof v === 'number' && !Number.isFinite(v) ? null : v))), wallS: (Date.now() - t0) / 1000 };
    } catch (e) { res = { probeKey: job.spec.probeKey, kind: job.kind, error: String((e && e.stack) || e) }; }
    parentPort.postMessage(res);
  });
}

// ------------------------------------------------------------------------------------------------ pool + cache
function cacheFile(dir, job) { return path.join(dir, `${job.kind}-${job.spec.probeKey}.json`); }
function readCache(dir, job) { try { const j = JSON.parse(fs.readFileSync(cacheFile(dir, job), 'utf8')); return j && j.out ? j : null; } catch { return null; } }
function writeCache(dir, job, res) {
  const f = cacheFile(dir, job), tmp = `${f}.${process.pid}.tmp`;
  fs.writeFileSync(tmp, JSON.stringify({ probeKey: job.spec.probeKey, kind: job.kind, setting: job.spec.setting, overrides: job.spec.overrides, scenario: job.spec.scenario, seed: job.spec.seed, wallS: res.wallS, out: res.out }));
  fs.renameSync(tmp, f);
}

/** Run jobs ({kind, spec}) on nWorkers threads (0 = inline), cached; returns Map(kind-probeKey → out). */
async function runJobs(jobs, opt, label) {
  const results = new Map();
  const todo = [];
  for (const j of jobs) {
    const id = `${j.kind}-${j.spec.probeKey}`;
    if (results.has(id)) continue;
    const c = opt.force ? null : readCache(opt.cacheDir, j);
    if (c) results.set(id, c.out); else if (!todo.some((x) => `${x.kind}-${x.spec.probeKey}` === id)) todo.push(j);
  }
  if (!todo.length) { process.stderr.write(`${label}: ${jobs.length} runs, all cached\n`); return results; }
  todo.sort((a, b) => (b.spec.expectSimS ?? 100) - (a.spec.expectSimS ?? 100));
  process.stderr.write(`${label}: ${todo.length} to fly (${results.size} cached), ${opt.workers} worker(s)\n`);
  const t0 = Date.now();
  let done = 0;
  const onRes = (j, r) => {
    done++;
    const id = `${j.kind}-${j.spec.probeKey}`;
    if (r.error) { process.stderr.write(`  [${done}/${todo.length}] ERROR ${j.spec.setting} ${j.spec.scenario} s${j.spec.seed}: ${r.error.split('\n')[0]}\n`); return; }
    results.set(id, r.out); writeCache(opt.cacheDir, j, r);
    const m = r.out;
    const tag = j.kind === 'diag' ? 'diag' : passOk(m) ? 'pass' : `FAIL(${(m.failures || []).slice(0, 3).join(',')})`;
    process.stderr.write(`  [${done}/${todo.length}] ${((Date.now() - t0) / 1000).toFixed(0)} s  ${String(j.spec.setting).padEnd(4)} ${j.spec.scenario.padEnd(24)} s${String(j.spec.seed).padEnd(3)} ${fmt(r.wallS, 1).padStart(6)} s  ${tag}\n`);
  };
  if (opt.workers <= 0) {
    const { evaluateRun } = await import('./validate.js');
    for (const j of todo) {
      const t = Date.now();
      try { onRes(j, { out: JSON.parse(JSON.stringify(j.kind === 'diag' ? diagnoseRun(j.spec) : executeProbe(j.spec, evaluateRun))), wallS: (Date.now() - t) / 1000 }); } catch (e) { onRes(j, { error: String(e.stack || e) }); }
    }
    return results;
  }
  await new Promise((resolve) => {
    let next = 0, fin = 0;
    const n = Math.min(opt.workers, todo.length), workers = [];
    const feed = (w) => { if (next >= todo.length) { w.postMessage(null); return; } w.job = todo[next++]; w.postMessage(w.job); };
    const spawn = () => {
      const w = new Worker(SELF, { workerData: { probeWorker: true } });
      w.on('message', (r) => { onRes(w.job, r); fin++; if (fin === todo.length) { for (const x of workers) x.postMessage(null); resolve(); } else feed(w); });
      w.on('error', (e) => { onRes(w.job, { error: `worker error: ${String(e.stack || e)}` }); fin++; const i = workers.indexOf(w); if (fin === todo.length) { resolve(); return; } workers[i] = spawn(); feed(workers[i]); });
      return w;
    };
    for (let k = 0; k < n; k++) { const w = spawn(); workers.push(w); feed(w); }
  });
  return results;
}

// ------------------------------------------------------------------------------------------------ aggregation
/** D-G1 success (campaign rule): mission criteria AND no operational-limit violation / invalid run. */
const dg1Pass = C.dg1Ok(C.missionOk);
export const passOk = (m) => !!m && dg1Pass(m);
/** Pass counts per wind for a list of { spec, m }. */
export function perWind(rows, winds = SELECT_WINDS) {
  const o = {};
  for (const w of winds) { const rs = rows.filter((r) => r.spec.tags.w === w && r.m); o[w] = { k: rs.filter((r) => passOk(r.m)).length, n: rs.length }; }
  const sc = rows.filter((r) => SCORE_WINDS.includes(r.spec.tags.w) && r.m);
  o.score = { k: sc.filter((r) => passOk(r.m)).length, n: sc.length };
  o.losses = rows.filter((r) => r.m && r.m.outcome === 'loss of aircraft').length;
  return o;
}
/** Pre-registered selection: most passes ≤ 6.5 m/s → more passes at 8 m/s → fewer losses → earlier in the list. */
export function pickBest(stats) {
  return [...stats].sort((a, b) => b.c.score.k - a.c.score.k || (b.c[8]?.k ?? 0) - (a.c[8]?.k ?? 0) || a.c.losses - b.c.losses || a.order - b.order)[0];
}
const BACK = ['back-alt-loss', 'back-balloon', 'back-stall'];
/** Failure class of a run (not scored): which checks failed. */
export function failureClass(m) {
  if (!m) return 'missing';
  if (passOk(m)) return 'pass';
  const f = m.failures || [];
  const lim = C.runFlags(m).limits;
  if (C.missionOk(m) && lim.length) return `limit only: ${lim.join('+')}`;
  const ph = m.phases || [];
  if (climbAway(m)) return 'climb-away (not finished)';
  if (m.crashed) return `loss: ${String(m.crashReason || 'crash').replace(/ at [\d.]+ m\/s/, '')}`;
  if (!m.finished) return 'not finished';
  const back = f.filter((x) => BACK.includes(x)), other = f.filter((x) => !BACK.includes(x));
  if (other.length) return `other: ${other.join('+')}${back.length ? ` (+${back.join('+')})` : ''}`;
  if (back.length === 1) return `${back[0]} only`;
  return back.join(' + ');
}
/** Climb-away (diagnostic): not finished, no crash, and a take-off / hover phase ending above 60 m (2 × the 30 m take-off). */
export const climbAway = (m) => !!m && !m.crashed && !m.finished && (m.phases || []).some((p) => (p.name === 'takeoff' || p.name === 'hover') && p.altEnd > 60);

function mdTable(head, rows) { return [`| ${head.join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.map((x) => String(x ?? '—').replace(/\|/g, '\\|')).join(' | ')} |`)].join('\n'); }

/** G9 heading table (existing records): per design × wind × direction hold successes; envelopes per orientation rule. */
export function g9Heading(versionTag, byKey) {
  const ctx = C.makeContext({ versionTag });
  const specs = C.GROUPS.G9.expand(ctx);
  const hold = C.dg1Ok((m) => !m.crashed && m.finished && Number.isFinite(m.gustCtrlMaxM) && m.gustCtrlMaxM < C.RULES.holdLimitM);
  const ok = (m) => !!m && hold(m);
  const winds = [0, 4, 6.5, 8, 10, 12], gusts = [0, 3.5, 6], dirs = [0, 90, 180];
  const cell = (d, w, A, dir) => {
    const ms = specs.filter((s) => s.design === d && s.tags.w === w && (A == null || s.tags.A === A) && s.tags.dir === dir).map((s) => byKey.get(s.key)?.metrics).filter(Boolean);
    return { k: ms.filter(ok).length, n: ms.length, worst: ms.length ? Math.max(...ms.map((m) => (m.crashed ? Infinity : Number.isFinite(m.gustCtrlMaxM) && m.finished ? m.gustCtrlMaxM : Infinity))) : null };
  };
  const pass = (c) => c.n > 0 && c.k / c.n >= C.RULES.envelopePass - 1e-12;
  const table = {}, env = {};
  for (const d of C.DESIGNS) {
    table[d] = {};
    for (const w of winds) { table[d][w] = {}; for (const dir of dirs) table[d][w][dir] = cell(d, w, null, dir); }
    env[d] = {};
    for (const A of gusts) {
      const envOf = (dirsAt) => { let e = null; for (const w of winds) { const cs = dirsAt(w).map((dir) => cell(d, w, A, dir)).filter((c) => c.n > 0); if (cs.length && dirsAt.mode(cs)) e = w; else break; } return e; };
      const all = (w) => dirs; all.mode = (cs) => cs.every(pass);
      // calm without a gust is flown from one direction only (direction-independent): use what exists there
      const des = (w) => (specs.some((s) => s.design === d && s.tags.w === w && s.tags.A === A && s.tags.dir === G9_HEADING[d]) ? [G9_HEADING[d]] : dirs); des.mode = (cs) => cs.every(pass);
      const best = (w) => dirs; best.mode = (cs) => cs.some(pass);
      env[d][A] = { all: envOf(all), designated: envOf(des), best: envOf(best) };
    }
  }
  return { winds, gusts, dirs, table, env };
}

// ------------------------------------------------------------------------------------------------ main
export function parseArgs(argv) {
  const o = { workers: 2, stages: ['verify', 'select', 'confirm', 'energy', 'highwind', 'diagnose'], settings: null, best: null, write: true, force: false, cache: '.campaign-cache/probe', list: false, out: 'docs/campaign-updated' };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = () => argv[++i];
    if (a === '--workers') o.workers = Math.max(0, parseInt(next(), 10) || 0);
    else if (a === '--stages') o.stages = next().split(',').map((s) => s.trim()).filter(Boolean);
    else if (a === '--settings') o.settings = next().split(',').map((s) => s.trim().toUpperCase());
    else if (a === '--best') o.best = next().trim().toUpperCase();
    else if (a === '--no-write') o.write = false;
    else if (a === '--force') o.force = true;
    else if (a === '--cache') o.cache = next();
    else if (a === '--out') o.out = next();
    else if (a === '--list') o.list = true;
    else if (a === '--help' || a === '-h') o.help = true;
    else throw new Error(`unknown argument ${a}`);
  }
  return o;
}

export async function main(argv = process.argv.slice(2)) {
  const opt = parseArgs(argv);
  if (opt.help) { console.log(fs.readFileSync(SELF, 'utf8').split('\n').slice(1, 28).map((l) => l.replace(/^\/\/ ?/, '')).join('\n')); return 0; }
  const t0 = Date.now();
  const { codeVersionTag } = await import('./campaign.js');
  const versionTag = codeVersionTag();
  opt.cacheDir = path.resolve(ROOT, opt.cache);
  fs.mkdirSync(opt.cacheDir, { recursive: true });
  if (opt.list) {
    const cells0 = g8Cells(versionTag), nSet = CANDIDATES.filter((c) => !opt.settings || opt.settings.includes(c.id)).length;
    console.log(`select: ${nSet} settings × ${cells0.length} cells = ${nSet * cells0.length} runs; confirm: 2 × ${g8Cells(versionTag, { seeds: FRESH_SEEDS }).length}; energy: 2; highwind: ${g8Cells(versionTag, { winds: [10, 12] }).length}; diagnose: ≤ ${3 * DIAG_CASES.length}`);
    return 0;
  }
  const outDir = path.resolve(ROOT, opt.out);
  const resultsFile = path.join(outDir, 'results.jsonl');
  if (!fs.existsSync(resultsFile)) throw new Error(`${path.relative(ROOT, resultsFile)} not found: run the campaign first (node scripts/campaign.js --out ${opt.out})`);
  const L = fs.readFileSync(resultsFile, 'utf8').trim().split('\n').map((l) => JSON.parse(l));
  const byKey = new Map(L.map((r) => [r.key, r]));
  process.stderr.write(`probe ${PROBE_VERSION} on campaign code ${versionTag}; ${L.length} campaign records from ${path.relative(ROOT, resultsFile)}\n`);

  // baseline = the scored campaign runs
  const cells = g8Cells(versionTag);
  const missing = cells.filter((s) => !byKey.has(s.key));
  if (missing.length) throw new Error(`${missing.length} G8 baseline cells missing from results.jsonl (code version changed since the campaign?)`);
  const baseRows = cells.map((s) => ({ spec: s, m: byKey.get(s.key).metrics }));
  const settings = CANDIDATES.filter((c) => !opt.settings || opt.settings.includes(c.id));
  const out = { probeVersion: PROBE_VERSION, campaignVersion: versionTag, generated: new Date().toISOString(), design: DESIGN, candidates: CANDIDATES, rules: { selectWinds: SELECT_WINDS, scoreWinds: SCORE_WINDS, freshSeeds: FRESH_SEEDS, g9Heading: G9_HEADING }, stages: {} };
  const md = [];
  const stat = (rows) => perWind(rows);
  const baseStat = stat(baseRows);
  out.baseline = { perWind: baseStat };

  // ---- verify
  if (opt.stages.includes('verify')) {
    const vs = VERIFY_CELLS.map(([w, dir, seed]) => cells.find((s) => s.tags.w === w && (w === 0 || s.tags.dir === dir) && s.seed === seed)).filter(Boolean).map((s) => probeSpec(s, null, versionTag));
    const res = await runJobs(vs.map((spec) => ({ kind: 'run', spec })), opt, 'verify');
    const fields = ['pass', 'totalWh', 'backAltLoss', 'backAltGain', 'backStallLoad', 'tdWorstSpeed', 'maxLoadG'];
    const rows = vs.map((s) => {
      const a = byKey.get(s.key).metrics, b = res.get(`run-${s.probeKey}`);
      const same = !!b && fields.every((f) => (a[f] === b[f]) || (Number.isFinite(a[f]) && Number.isFinite(b[f]) && Math.abs(a[f] - b[f]) < 1e-9)) && (a.failures || []).join() === (b.failures || []).join();
      return { cell: `${s.tags.w} m/s from ${s.tags.dir}° s${s.seed}`, campaign: `${passOk(a) ? 'pass' : 'FAIL ' + (a.failures || []).join('+')} ${fmt(a.totalWh, 4)} Wh`, probe: b ? `${passOk(b) ? 'pass' : 'FAIL ' + (b.failures || []).join('+')} ${fmt(b.totalWh, 4)} Wh` : 'missing', identical: same };
    });
    out.stages.verify = rows;
    md.push('### 2.1 Reproducibility check (baseline cells re-flown with the probe executor)', '', mdTable(['cell', 'campaign (results.jsonl)', 'probe re-flight', `identical (${fields.join(', ')}, failures)`], rows.map((r) => [r.cell, r.campaign, r.probe, r.identical ? 'yes' : '**NO**'])), '');
  }

  // ---- select
  let stats = [];
  if (opt.stages.includes('select')) {
    const jobs = [];
    for (const st of settings) for (const s of cells) jobs.push({ kind: 'run', spec: probeSpec(s, st, versionTag) });
    const res = await runJobs(jobs, opt, 'select');
    stats = settings.map((st) => {
      const rows = cells.map((s) => ({ spec: s, m: res.get(`run-${probeSpec(s, st, versionTag).probeKey}`) ?? null }));
      return { id: st.id, name: st.name, overrides: st.overrides, order: CANDIDATES.indexOf(st), rows, c: stat(rows) };
    });
    out.stages.select = stats.map((x) => ({ id: x.id, name: x.name, overrides: x.overrides, perWind: x.c, runs: x.rows.map((r) => ({ w: r.spec.tags.w, dir: r.spec.tags.dir, seed: r.spec.seed, pass: r.m ? passOk(r.m) : null, missionPass: r.m ? C.missionOk(r.m) : null, limitViolations: r.m ? C.runFlags(r.m).limits : null, failures: r.m?.failures ?? null, outcome: r.m?.outcome ?? null, totalWh: r.m?.totalWh ?? null, backAltLoss: r.m?.backAltLoss ?? null, backAltGain: r.m?.backAltGain ?? null, backStallLoad: r.m?.backStallLoad ?? null, hoverMaxTiltDeg: r.m?.hoverMaxTiltDeg ?? null, maxLoadG: r.m?.maxLoadG ?? null, tdWorstSpeed: r.m?.tdWorstSpeed ?? null, quadChutes: r.m?.quadChutes ?? null, aborts: r.m?.aborts ?? null })) }));
  }
  let best = null;
  if (opt.best) best = CANDIDATES.find((c) => c.id === opt.best) ?? null;
  else if (stats.length && stats.length === CANDIDATES.length) { const b = pickBest(stats); best = CANDIDATES.find((c) => c.id === b.id); }
  out.best = best ? { id: best.id, name: best.name, overrides: best.overrides, chosenBy: opt.best ? '--best' : 'pre-registered rule' } : null;

  if (stats.length) {
    const bw = C.wilson(baseStat.score.k, baseStat.score.n);
    const all = [{ id: 'base', name: 'campaign (scored)', c: baseStat, rows: baseRows }, ...stats];
    const doneMean = (rows, w) => { const xs = rows.filter((r) => r.spec.tags.w === w).map((r) => C.doneWh(r.m)).filter((x) => x != null); return xs.length ? `${fmt(xs.reduce((a, b) => a + b, 0) / xs.length)} (${xs.length})` : '—'; };
    md.push('### 2.2 Probe table — passes per wind (D-G1: validate.js mission criteria and no operational-limit violation; G8 cells, seeds 0/5/9), 95 % Wilson interval', '',
      mdTable(['setting', 'calm', '3 m/s', '5 m/s', '6.5 m/s', '8 m/s', '**≤ 6.5 m/s total**', 'vs baseline (≤ 6.5)', 'losses of aircraft / 63', 'energy Wh at 6.5 m/s (completed runs)'],
        all.map((x) => { const w = C.wilson(x.c.score.k, x.c.score.n); return [`${x.id} ${x.name}${best && x.id === best.id ? ' ★' : ''}`, ci(x.c[0].k, x.c[0].n), ci(x.c[3].k, x.c[3].n), ci(x.c[5].k, x.c[5].n), ci(x.c[6.5].k, x.c[6.5].n), ci(x.c[8].k, x.c[8].n), `**${ci(x.c.score.k, x.c.score.n)}**`, x.id === 'base' ? '—' : overlap(w, bw) ? 'overlaps (not distinguishable)' : (w.p > bw.p ? '**better, disjoint**' : '**worse, disjoint**'), x.c.losses, doneMean(x.rows, 6.5)]; })),
      '', `★ = best by the pre-registered rule (most passes ≤ 6.5 m/s, then 8 m/s, then fewer losses, then list order)${best ? `: **${best.id} ${best.name}**` : ''}.`, '');
    // failure anatomy
    const classes = new Map();
    const anat = all.map((x) => { const cnt = {}; for (const r of x.rows) { const c = failureClass(r.m); cnt[c] = (cnt[c] || 0) + 1; classes.set(c, (classes.get(c) || 0) + 1); } return { id: x.id, name: x.name, cnt }; });
    const cls = [...classes.keys()].filter((c) => c !== 'pass').sort((a, b) => classes.get(b) - classes.get(a));
    out.anatomy = anat;
    md.push('### 2.3 Failure anatomy, all 63 cells per setting (not scored)', '', mdTable(['setting', 'pass', ...cls], anat.map((a) => [`${a.id} ${a.name}`, a.cnt.pass || 0, ...cls.map((c) => a.cnt[c] || 0)])), '');
    // criterion sensitivity (NOT SCORED): passes if the back-stall check alone were set aside; safety of those runs
    const stallOnly = (m) => !!m && !passOk(m) && (m.failures || []).length > 0 && m.failures.every((f) => f === 'back-stall') && !C.runFlags(m).limits.length && !C.runFlags(m).invalid.length;
    const sens = all.map((x) => {
      const so = x.rows.filter((r) => stallOnly(r.m));
      const k = (ws) => x.rows.filter((r) => ws.includes(r.spec.tags.w) && r.m && (passOk(r.m) || stallOnly(r.m))).length;
      const n = (ws) => x.rows.filter((r) => ws.includes(r.spec.tags.w) && r.m).length;
      return { id: x.id, name: x.name, stallOnly: so.length, safe: so.filter((r) => r.m.outcome === 'safe landing').length, qc: so.reduce((a, r) => a + (r.m.quadChutes || 0) + ((r.m.aborts || []).length), 0),
        maxStall: so.length ? Math.max(...so.map((r) => r.m.backStallLoad ?? 0)) : null, maxLoad: so.length ? Math.max(...so.map((r) => r.m.maxLoadG ?? 0)) : null, score: { k: k(SCORE_WINDS), n: n(SCORE_WINDS) }, w8: { k: k([8]), n: n([8]) }, w65: { k: k([6.5]), n: n([6.5]) } };
    });
    out.criterionSensitivity = sens;
    md.push('**Criterion sensitivity (NOT SCORED — the scored rates above keep the check):** passes if the back-stall check alone were set aside, and what the back-stall-only runs look like otherwise.', '',
      mdTable(['setting', 'back-stall-only runs', 'of which safe landings', 'quad-chutes / aborts in them', 'max stall load', 'max load g', '6.5 m/s: scored → without back-stall', '≤ 6.5 m/s: scored → without back-stall', '8 m/s: scored → without back-stall'],
        sens.map((x, i) => [`${x.id} ${x.name}`, x.stallOnly, x.safe, x.qc, fmt(x.maxStall, 2), fmt(x.maxLoad, 2), `${all[i].c[6.5].k}/${all[i].c[6.5].n} → ${x.w65.k}/${x.w65.n}`, `${all[i].c.score.k}/${all[i].c.score.n} → ${x.score.k}/${x.score.n}`, `${all[i].c[8].k}/${all[i].c[8].n} → ${x.w8.k}/${x.w8.n}`])), '',
      'The back-stall check (max over V ≥ 1.1 V_s of stalled wing fraction × wing share of the weight ≤ 0.25) stands for the hazard of a wing that stalls while it still carries the aircraft at speed: roll-off / wing drop, which a strip model with symmetric stall does not reliably produce. A tailsitter pitch-up passes the wing through the stall by design; whether that is acceptable on the real aircraft is a flight-test question, not one this simulator can settle.', '');
    // per direction for the best
    const dirs = [0, 45, 90, 135, 180];
    const dirTab = (rows) => [3, 5, 6.5, 8].map((w) => [`${w}`, ...dirs.map((d) => { const rs = rows.filter((r) => r.spec.tags.w === w && r.spec.tags.dir === d && r.m); return `${rs.filter((r) => passOk(r.m)).length}/${rs.length}`; })]);
    if (best) {
      const bs = stats.find((x) => x.id === best.id);
      let up = 0, down = 0, upS = 0, downS = 0;
      for (let i = 0; i < baseRows.length; i++) { const p0 = passOk(baseRows[i].m), p1 = passOk(bs.rows[i].m); const sc = SCORE_WINDS.includes(baseRows[i].spec.tags.w); if (p1 && !p0) { up++; if (sc) upS++; } if (p0 && !p1) { down++; if (sc) downS++; } }
      out.selectPaired = { best: best.id, bestOnly: up, baselineOnly: down, bestOnlyLe65: upS, baselineOnlyLe65: downS };
      md.push(`### 2.4 Passes by wind direction: baseline → ${best.id} ${best.name}`, '', mdTable(['wind m/s', ...dirs.map((d) => `${d}°`)], dirTab(baseRows).map((r, i) => [r[0], ...r.slice(1).map((v, j) => `${v} → ${dirTab(bs.rows)[i][j + 1]}`)])), '',
        `Paired cells (same wind, direction, seed): ${up} pass only with ${best.id} and ${down} only unmodified (≤ 6.5 m/s: ${upS} and ${downS}).`, '');
    }
  }

  // ---- confirm (fresh seeds)
  if (opt.stages.includes('confirm') && best) {
    const fcells = g8Cells(versionTag, { seeds: FRESH_SEEDS });
    const jobs = [...fcells.map((s) => ({ kind: 'run', spec: probeSpec(s, null, versionTag) })), ...fcells.map((s) => ({ kind: 'run', spec: probeSpec(s, best, versionTag) }))];
    const res = await runJobs(jobs, opt, 'confirm');
    const rowsOf = (st) => fcells.map((s) => ({ spec: s, m: res.get(`run-${probeSpec(s, st, versionTag).probeKey}`) ?? null }));
    const b0 = rowsOf(null), b1 = rowsOf(best);
    const c0 = stat(b0), c1 = stat(b1);
    out.stages.confirm = { seeds: FRESH_SEEDS, baseline: c0, best: c1, runs: { baseline: b0.map((r) => ({ w: r.spec.tags.w, dir: r.spec.tags.dir, seed: r.spec.seed, pass: r.m ? passOk(r.m) : null, failures: r.m?.failures, outcome: r.m?.outcome })), best: b1.map((r) => ({ w: r.spec.tags.w, dir: r.spec.tags.dir, seed: r.spec.seed, pass: r.m ? passOk(r.m) : null, failures: r.m?.failures, outcome: r.m?.outcome })) } };
    const w0 = C.wilson(c0.score.k, c0.score.n), w1 = C.wilson(c1.score.k, c1.score.n);
    // paired view: cells where exactly one of the two passed
    let up = 0, down = 0;
    for (let i = 0; i < b0.length; i++) { const p0 = passOk(b0[i].m), p1 = passOk(b1[i].m); if (p1 && !p0) up++; if (p0 && !p1) down++; }
    out.stages.confirm.paired = { bestOnly: up, baselineOnly: down };
    md.push(`### 2.5 Confirmation on fresh seeds ${FRESH_SEEDS.join(' and ')} (not used in the selection)`, '', mdTable(['setting', 'calm', '3 m/s', '5 m/s', '6.5 m/s', '8 m/s', '≤ 6.5 m/s total', 'losses / 42'],
      [['unmodified tailsitter', c0], [`${best.id} ${best.name}`, c1]].map(([n, c]) => [n, ci(c[0].k, c[0].n), ci(c[3].k, c[3].n), ci(c[5].k, c[5].n), ci(c[6.5].k, c[6.5].n), ci(c[8].k, c[8].n), ci(c.score.k, c.score.n), c.losses])), '',
      `Paired cells (same wind, direction, seed): ${up} pass only with ${best.id}, ${down} pass only unmodified. ≤ 6.5 m/s intervals ${overlap(w0, w1) ? 'overlap (not distinguishable at this n)' : 'are disjoint'}.`, '');
  }

  // ---- energy
  if (opt.stages.includes('energy') && best) {
    const ctx = C.makeContext({ versionTag, designs: [DESIGN], results: new Map(L.map((r) => [r.key, { metrics: r.metrics }])) });
    const g6 = C.GROUPS.G6.expand(ctx);
    const A = g6.find((s) => s.tags.part === 'basisA'), ref = g6.find((s) => s.tags.part === 'verify' && s.tags.plan === 'reference');
    const espec = [A, ref].filter(Boolean);
    for (const s of espec) if (!byKey.has(s.key)) throw new Error(`G6 ${s.scenario} not found in results.jsonl`);
    const res = await runJobs(espec.map((s) => ({ kind: 'run', spec: probeSpec(s, best, versionTag) })), opt, 'energy');
    const rows = espec.map((s) => {
      const a = byKey.get(s.key).metrics, b = res.get(`run-${probeSpec(s, best, versionTag).probeKey}`);
      const seg = (m, n) => (m?.phases || []).filter((p) => p.name === n).reduce((x, p) => x + (p.energyWh || 0), 0);
      return { flight: s.scenario, nominalWh: a.totalWh, bestWh: b?.totalWh ?? null, deltaPct: b ? 100 * (b.totalWh / a.totalWh - 1) : null, nominalBackWh: seg(a, 'back'), bestBackWh: seg(b, 'back'), nominalPass: passOk(a), bestPass: b ? passOk(b) : null, bestFailures: b?.failures ?? null };
    });
    out.stages.energy = rows;
    md.push(`### 2.6 Energy of ${best.id} ${best.name} (calm, energy sensors, seed 0) vs the campaign's nominal tailsitter`, '', mdTable(['flight', 'nominal Wh (campaign)', `${best.id} Wh`, 'Δ', 'back-transition Wh nominal → probe', 'pass (D-G1) nominal / probe'],
      rows.map((r) => [r.flight, fmt(r.nominalWh, 2), fmt(r.bestWh, 2), r.deltaPct == null ? '—' : `${r.deltaPct >= 0 ? '+' : ''}${r.deltaPct.toFixed(2)} %`, `${fmt(r.nominalBackWh, 3)} → ${fmt(r.bestBackWh, 3)}`, `${r.nominalPass ? 'pass' : 'FAIL'} / ${r.bestPass == null ? '—' : r.bestPass ? 'pass' : 'FAIL ' + (r.bestFailures || []).join('+')}`])), '');
  }

  // ---- high-wind (EXPLORATORY, decided after the selection results): does the lean cap alone remove the climb-aways at
  // 10 / 12 m/s? S5 on the G8 10 / 12 m/s cells, compared with the campaign runs of the unmodified tailsitter.
  if (opt.stages.includes('highwind')) {
    const S5 = CANDIDATES.find((c) => c.id === 'S5');
    const hcells = g8Cells(versionTag, { winds: [10, 12] });
    const res = await runJobs(hcells.map((s) => ({ kind: 'run', spec: probeSpec(s, S5, versionTag) })), opt, 'highwind');
    const rowsB = hcells.map((s) => ({ spec: s, m: byKey.get(s.key)?.metrics ?? null }));
    const rowsS = hcells.map((s) => ({ spec: s, m: res.get(`run-${probeSpec(s, S5, versionTag).probeKey}`) ?? null }));
    const summ = (rows, w) => { const rs = rows.filter((r) => r.spec.tags.w === w && r.m); const cnt = {}; for (const r of rs) { const c = failureClass(r.m); cnt[c] = (cnt[c] || 0) + 1; } return { k: rs.filter((r) => passOk(r.m)).length, n: rs.length, climb: rs.filter((r) => climbAway(r.m)).length, loss: rs.filter((r) => r.m.outcome === 'loss of aircraft').length, safe: rs.filter((r) => r.m.outcome === 'safe landing').length, classes: cnt }; };
    out.stages.highwind = [10, 12].map((w) => ({ w, baseline: summ(rowsB, w), S5: summ(rowsS, w) }));
    md.push('### 2.7 Exploratory (decided after the selection results): S5 lean65 at 10 and 12 m/s', '',
      mdTable(['wind m/s', 'setting', 'passes', 'climb-aways', 'losses of aircraft', 'safe landings', 'failure classes'],
        out.stages.highwind.flatMap((x) => [[`${x.w}`, 'campaign (scored)', `${x.baseline.k}/${x.baseline.n}`, x.baseline.climb, x.baseline.loss, x.baseline.safe, Object.entries(x.baseline.classes).filter(([c]) => c !== 'pass').map(([c, v]) => `${c} ${v}`).join('; ')], [`${x.w}`, 'S5 lean65', `${x.S5.k}/${x.S5.n}`, x.S5.climb, x.S5.loss, x.S5.safe, Object.entries(x.S5.classes).filter(([c]) => c !== 'pass').map(([c, v]) => `${c} ${v}`).join('; ')]])), '');
  }

  // ---- diagnose
  if (opt.stages.includes('diagnose')) {
    const allCells = g8Cells(versionTag, { winds: [6.5, 8, 10] });
    const specs = DIAG_CASES.map(([w, dir, seed, kind]) => ({ s: allCells.find((x) => x.tags.w === w && x.tags.dir === dir && x.seed === seed), kind }));
    // back-transition cases: nominal, the best setting and S4 (flare); take-off cases: nominal and S5 (lean cap)
    const byId = (id) => CANDIDATES.find((c) => c.id === id);
    const setsFor = (kind) => { const l = kind === 'back' ? [null, best, byId('S4')] : [null, byId('S5')]; return l.filter((x, i) => (x === null && i === 0) || (x && l.findIndex((y) => y && y.id === x.id) === i)); };
    const jobs = [];
    for (const { s, kind } of specs) for (const st of setsFor(kind)) jobs.push({ kind: 'diag', spec: probeSpec(s, st, versionTag) });
    const res = await runJobs(jobs, opt, 'diagnose');
    const rows = [];
    for (const { s, kind } of specs) for (const st of setsFor(kind)) rows.push({ cell: `${s.tags.w} m/s from ${s.tags.dir}° s${s.seed}`, kind, setting: st ? st.id : 'nominal', d: res.get(`diag-${probeSpec(s, st, versionTag).probeKey}`) ?? null });
    out.stages.diagnose = rows;
    const backRows = rows.filter((r) => r.kind === 'back' && r.d?.back), climbRows = rows.filter((r) => r.kind === 'climb' && r.d);
    md.push('### 2.8 Diagnostic telemetry (10 Hz re-flights)', '', '**Back transition** (V_s = 13.78 m/s; "ceiling" = the α ≤ α_stall − 3° pitch ceiling active above 1.05 V_s):', '',
      mdTable(['cell', 'setting', 'V/V_s at start', 'ceiling active s (re-engaged ×)', 'min V/V_s under ceiling', 'sink release at s (V/V_s, drop m)', 'rotors ≥ 0.5 W after release s', 'max wing α at ≥ 1.1 V_s °', 'back alt loss / gain m', 'stall load', 'back s'],
        backRows.map((r) => { const b = r.d.back; return [r.cell, r.setting, fmt(b.V0Vs, 2), `${fmt(b.ceilingActiveS, 1)} (${b.ceilingReengaged})`, fmt(b.minVVsCeilingActive, 2), b.sinkReleaseAtS == null ? 'none' : `${fmt(b.sinkReleaseAtS, 1)} (${fmt(b.VVsAtRelease, 2)}, ${fmt(b.dropAtReleaseM, 2)})`, fmt(b.rotorHalfWeightAfterReleaseS, 1), fmt(b.maxAlphaAt1p1VsDeg, 1), `${fmt(b.altLossM, 2)} / ${fmt(b.altGainM, 2)}`, fmt(b.stallLoad, 2), fmt(b.durationS, 1)]; })), '',
      '**Take-off climb and hover before the front transition** (samples above 10 m; lean cap = control.tiltMaxWindDeg):', '',
      mdTable(['cell', 'setting', 'orientation to the wind', 'take-off complete at s', 'max alt m', 'time at the lean cap', 'wing lift / W', 'thrust / W', 'rotor vertical / W', 'min rotor rpm', 'climb rate above target m/s'],
        climbRows.map((r) => { const t = r.d.takeoff; return [r.cell, r.setting, t.orientation ?? '—', t.completedAtS == null ? 'never' : fmt(t.completedAtS, 1), fmt(t.maxAltM, 0), t.atCapFrac == null ? '—' : `${Math.round(100 * t.atCapFrac)} % (cap ${r.d.leanCapDeg}°)`, fmt(t.wingLiftW, 2), fmt(t.thrustW, 2), fmt(t.rotorLiftW, 2), fmt(t.minRpm, 0), fmt(t.climbRateAboveTargetMs, 2)]; })), '');
  }

  // ---- G9 heading approximation (existing records)
  const h = g9Heading(versionTag, byKey);
  out.g9Heading = h;
  const dn = (d, dir) => (d === 'tailsitter-quad' ? DIR_NAME_TS[dir] : DIR_NAME[dir]);
  md.push('## 3. Heading approximation from the existing G9 records (no new flights)', '',
    `G9 hover-gust flights hold a fixed heading (no weathervane during the take-off and the hold). Wind from 0° = onto the nose of tilt-2p2 / quadplane and onto the BELLY of the tailsitter (broadside); 90° = from the side (tailsitter: along the span, edge-on); 180° = from behind (tailsitter: onto its back, broadside). Success = finished, no crash, controller hold error < 2 m; k/n pooled over gusts 0 / 3.5 / 6 m/s and seeds ${C.G9_SEEDS.join(' / ')}.`, '',
    mdTable(['design', 'wind m/s', ...h.dirs.map((d) => `from ${d}°`)], C.DESIGNS.flatMap((d) => h.winds.map((w) => [C.DESIGN_SHORT[d], `${w}`, ...h.dirs.map((dir) => { const c = h.table[d][w][dir]; return c.n ? `${c.k}/${c.n} ${dn(d, dir)}` : '·'; })]))), '',
    `**Hold envelope** (largest wind with ≥ 2/3 of the seeds — with ${C.G9_SEEDS.length} seeds ${Math.ceil(C.G9_SEEDS.length * C.RULES.envelopePass - 1e-9)}/${C.G9_SEEDS.length} — holding < 2 m at every wind up to it), per gust amplitude:`, '',
    mdTable(['design', 'pre-declared orientation', ...h.gusts.flatMap((A) => [`gust ${A}: campaign (all 3 directions)`, `gust ${A}: pre-declared orientation`, `gust ${A}: best of 3`])],
      C.DESIGNS.map((d) => [C.DESIGN_SHORT[d], `${G9_HEADING[d]}° (${dn(d, G9_HEADING[d])})`, ...h.gusts.flatMap((A) => { const e = h.env[d][A]; const f = (x) => (x == null ? '< 0' : `${x}`); return [f(e.all), f(e.designated), f(e.best)]; })])), '',
    `APPROXIMATION: this assumes the aircraft can turn to and hold that orientation (a weathervane / heading-optimised hover that this controller does not have in the take-off and hover hold) and that its take-off climb in that orientation behaves like the G9 run flown from that direction. "Best of 3" picks the best direction per cell after the fact (optimistic, n = ${C.G9_SEEDS.length} per cell).`, '');

  // climb-away counts (campaign records)
  const caG = {};
  for (const g of ['G8', 'G9']) { const ctx = C.makeContext({ versionTag }); for (const s of C.GROUPS[g].expand(ctx)) { const m = byKey.get(s.key)?.metrics; if (m && climbAway(m)) { caG[`${g} ${s.design}`] = (caG[`${g} ${s.design}`] || 0) + 1; } } }
  out.climbAways = { definition: 'not finished, no crash, and a take-off / hover phase ending above 60 m', byGroupDesign: caG };
  md.push(`Climb-aways in the campaign records (${out.climbAways.definition}): ${Object.entries(caG).map(([k, v]) => `${k}: ${v}`).join(', ') || 'none'}.`, '');

  out.runtimeS = (Date.now() - t0) / 1000;
  const block = ['<!-- probe:generated:start -->', `## 2. Results (generated by \`node scripts/campaign-probe.js\`, probe ${PROBE_VERSION}, campaign code ${versionTag}, ${out.generated.slice(0, 10)})`, '', ...md, '<!-- probe:generated:end -->'].join('\n');
  if (opt.write) {
    const mdPath = path.join(outDir, 'probe.md');
    if (!fs.existsSync(mdPath)) throw new Error(`${path.relative(ROOT, mdPath)} (the hand-written pre-registration) not found`);
    const cur = fs.readFileSync(mdPath, 'utf8');
    const re = /<!-- probe:generated:start -->[\s\S]*<!-- probe:generated:end -->/;
    if (!re.test(cur)) throw new Error('probe.md has no generated-block markers');
    fs.writeFileSync(path.join(outDir, 'probe.json'), JSON.stringify(out, null, 1));
    fs.writeFileSync(mdPath, cur.replace(re, block));
    process.stderr.write(`wrote ${path.relative(ROOT, path.join(outDir, 'probe.json'))} and the generated block of ${path.relative(ROOT, mdPath)}\n`);
  } else process.stdout.write(block + '\n');
  process.stderr.write(`done in ${(out.runtimeS / 60).toFixed(1)} min\n`);
  return 0;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === SELF) {
  main().then((c) => { process.exitCode = c; }).catch((e) => { console.error(e); process.exit(2); });
}
