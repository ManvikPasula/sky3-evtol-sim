// Decision-level uncertainty study (physics audit F26): Latin-hypercube PAIRED draws of the parameter registry
// (src/analysis/uncertainty.js) through the quick trim/performance path, for the three main designs.
//
//   node scripts/uncertainty-study.js [--draws N] [--workers K] [--quick] [--seed S] [--presets a,b,c]
//                                     [--only id1,id2] [--exclude id1,id2] [--level 0.9] [--out docs/uncertainty]
//                                     [--no-write]
//
//   --draws N    number of LHS draws (default 256; --quick: 24). Each draw evaluates every design with the SAME
//                shared-systematic values (paired), independent design-specific values and per-component values.
//   --workers K  worker threads (default min(4, CPUs − 1)); results do not depend on K (the LHS matrix is built once
//                from --seed in the main thread and each draw is deterministic).
//   --quick      smoke-test mode: power curve to 20 m/s (enough for the transition estimate and the design speed),
//                default 24 draws; numbers differ slightly from the full path, never use them for decisions.
//   --seed S     LHS seed (default 26).
//   --only / --exclude   restrict the registry to / remove entries (ids from docs/PARAMETER_REGISTRY.md).
//   --level      central interval of the pairwise-difference verdicts (default 0.90; 95 % is always reported).
//   --registry-only   write docs/PARAMETER_REGISTRY.md (generated from the registry and the lifting-line
//                calibration of the current tree) and exit (≈ 3 s). A full run also rewrites it.
//
// Writes <out>/results.json (meta, registry, nominal metrics, per-design distributions, pairwise differences with
// attribution, P(rank 1), P(requirement met), compact per-draw metrics), <out>/results.md and
// docs/PARAMETER_REGISTRY.md (only when --out is the default docs/uncertainty). Cost: measured 3.8 CPU-s per draw for the
// three designs on a loaded 4-core machine (corrected physics, Dec 2026; the run prints its own figure): 512 draws ≈ 33
// CPU-min, ≈ 16 min wall with 2 workers. results.json meta.provenance / the results.md header carry git commit, code hash
// (import closure of this script) and the files that changed while the run was in flight.

import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { getPreset, PRESET_IDS } from '../src/vehicle/presets.js';
import {
  MAIN_DESIGNS, METRICS, makePlan, latinHypercube, evaluateDraw, summarize, registryTable,
} from '../src/analysis/uncertainty.js';
import { REQ } from '../src/analysis/tradestudy.js';
import { provenance, provenanceLine, codeHash } from './validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const KEEP = ['mtow', 'hoverPowerW', 'cruisePowerW', 'vStall', 'tw', 'twBalanced', 'twWorst', 'twBalancedWorst', 'transitionEnergyWh', 'enduranceMin', 'enduranceIsoColdMin', 'enduranceColdMin', 'missionEnergyWh', 'batteryMarginPct'];

function planFor(ids, sel) {
  return makePlan(ids.map((id) => getPreset(id)), {}, { only: sel.only || undefined, exclude: sel.exclude || undefined });
}
function slim(r) {
  const m = {};
  for (const k of KEEP) m[k] = Number.isFinite(r.metrics?.[k]) ? +r.metrics[k].toPrecision(7) : null;
  return { feasible: r.feasible, reason: r.reason, metrics: m };
}

// ------------------------------------------------------------------------------------------------ worker side
if (!isMainThread && workerData && workerData.uncertaintyWorker) {
  const { ids, sel, evalExtra } = workerData;
  const plan = planFor(ids, sel);
  parentPort.on('message', (job) => {
    if (job === null) process.exit(0);
    const t0 = Date.now();
    const results = {};
    for (const id of ids) results[id] = slim(evaluateDraw(plan, id, job.u ? Float64Array.from(job.u) : null, evalExtra));
    parentPort.postMessage({ i: job.i, results, wallS: (Date.now() - t0) / 1000 });
  });
  parentPort.postMessage({ ready: true });
}

// ------------------------------------------------------------------------------------------------ main side
async function runAll(jobs, ids, sel, evalExtra, nWorkers, log) {
  if (nWorkers <= 1) {
    const plan = planFor(ids, sel);
    return jobs.map((job) => {
      const t0 = Date.now();
      const results = {};
      for (const id of ids) results[id] = slim(evaluateDraw(plan, id, job.u, evalExtra));
      const r = { i: job.i, results, wallS: (Date.now() - t0) / 1000 };
      log(r);
      return r;
    });
  }
  return new Promise((resolve, reject) => {
    const out = new Array(jobs.length);
    let next = 0, done = 0;
    const feed = (w) => {
      if (next >= jobs.length) { w.postMessage(null); return; }
      w.k = next++;
      const j = jobs[w.k];
      w.postMessage({ i: j.i, u: j.u ? Array.from(j.u) : null });
    };
    for (let k = 0; k < nWorkers; k++) {
      const w = new Worker(fileURLToPath(import.meta.url), { workerData: { uncertaintyWorker: true, ids, sel, evalExtra } });
      w.on('message', (r) => {
        if (r.ready) { feed(w); return; }
        out[w.k] = r; done++; log(r);
        if (done === jobs.length) resolve(out); else feed(w);
      });
      w.on('error', reject);
    }
  });
}

/** Code hash of the import closure at the end of the run and the files that changed since `prov` (start of the run). */
function codeAtEnd(prov) {
  if (!prov) return {};
  const end = codeHash(['scripts/uncertainty-study.js']);
  const a = prov.codeFiles || {}, b = end.files;
  const changed = [...new Set([...Object.keys(a), ...Object.keys(b)])].filter((k) => a[k] !== b[k]).sort();
  return { codeHashAtEnd: end.hash, codeChangedFiles: changed };
}

// ------------------------------------------------------------------------------------------------ formatting
const f = (x, d = 0) => (x == null || Number.isNaN(x) ? '—' : x === Infinity ? '∞' : x === -Infinity ? '−∞' : x.toFixed(d));
const sg = (x, d = 0) => (x == null || Number.isNaN(x) ? '—' : !Number.isFinite(x) ? (x > 0 ? '+∞' : '−∞') : `${x < 0 ? '−' : '+'}${Math.abs(x).toFixed(d)}`);
const pc = (x) => (x == null ? '—' : `${(100 * x).toFixed(0)} %`);
const DEC = { missionEnergyWh: 1, enduranceMin: 1, enduranceColdMin: 1, enduranceIsoColdMin: 1, cruisePowerW: 1, hoverPowerW: 0, tw: 3, twBalanced: 3, twBalancedWorst: 3, vStall: 2, mtow: 3 };
const SHORT = { 'tilt-2p2': '2p2', quadplane: 'quad', 'tailsitter-quad': 'ts' };

function buildMarkdown(study) {
  const { meta, summary: S, registry } = study;
  const ids = S.designs;
  const L = [];
  const lv = Math.round(meta.level * 100);
  L.push('# Decision-level uncertainty study (audit F26)', '');
  if (meta.note) L.push(`> **${meta.note}**`, '');
  L.push(`Generated by \`node scripts/uncertainty-study.js${meta.argv ? ' ' + meta.argv : ''}\` — ${meta.draws} Latin-hypercube draws, seed ${meta.seed}, ${meta.dims} input dimensions (${meta.dimsByScope.shared} shared, ${meta.dimsByScope.design} design-specific, ${meta.dimsByScope.component} component), ${meta.workers} worker(s), ${f(meta.wallS, 0)} s wall${meta.quick ? ' — **QUICK MODE (smoke test, not for decisions)**' : ''}.`, '');
  if (meta.provenance) {
    L.push(provenanceLine(meta.provenance), '');
    if (meta.codeHashAtEnd && meta.codeHashAtEnd !== meta.provenance.codeHash) {
      const ch = meta.codeChangedFiles || [];
      const helperOnly = ch.length > 0 && ch.every((x) => x === 'scripts/validate.js');
      L.push(`> **Code in the import closure changed during the run** (code hash at the end ${meta.codeHashAtEnd.slice(0, 16)}${ch.length ? `; changed: ${ch.join(', ')}` : ''}); the worker threads ran the code loaded at the start (the provenance hash above).${helperOnly ? ' scripts/validate.js is imported only for the provenance helpers and is not on the evaluation path, so the results are those of the code at the start.' : ''}`, '');
    }
  }
  L.push('Every number here is **conditional on the simulator\'s model structure**: the draws move the inputs listed in `docs/PARAMETER_REGISTRY.md` within their justified ranges; they do not add physics the model lacks. Shared systematic inputs take the same value for every design within a draw (paired comparison), so a pairwise difference is much tighter than the two marginal distributions suggest. Infeasible draws are counted (energy = ∞, endurance = 0), never dropped.', '');
  L.push(`**Verdict rule:** a pairwise difference is called only when its central ${lv} % interval excludes zero; otherwise it is **inconclusive**.`, '');
  L.push('The registry is centred on the single best-estimate parameter set (`docs/PARAMETER_SET.md`, lead decision D-G2): where a cited source or data backed a different value the builder value moved to it, and judgement-only ranges are centred on the builder value with their width unchanged. The "nominal" column is that best estimate, unperturbed (identical to `evaluatePreset` quick); medians can still differ from it through skewed distribution shapes (log-uniform, triangular) and nonlinear responses.', '');

  // per-design distributions
  L.push('## 1. Per-design distributions', '');
  L.push(`| Metric | ${ids.map((id) => `${id} nominal | median [${lv} %]`).join(' | ')} |`);
  L.push(`|---|${ids.map(() => '---:|---:').join('|')}|`);
  const lo = (st) => st[`p${Math.round(((1 - meta.level) / 2) * 1000) / 10}`], hi = (st) => st[`p${Math.round((1 - (1 - meta.level) / 2) * 1000) / 10}`];
  for (const k of Object.keys(METRICS)) {
    const d = DEC[k] ?? 2;
    L.push(`| ${METRICS[k].label}${METRICS[k].unit ? ` (${METRICS[k].unit})` : ''} | ${ids.map((id) => { const st = S.perDesign[id].stats[k]; return `${f(st.nominal, d)} | ${f(st.p50, d)} [${f(lo(st), d)}, ${f(hi(st), d)}]`; }).join(' | ')} |`);
  }
  L.push('', `Infeasible draws: ${ids.map((id) => `${id} ${S.perDesign[id].infeasible}/${S.N}${S.perDesign[id].infeasible ? ` (${Object.entries(S.perDesign[id].infeasibleReasons).map(([r, n]) => `${r}: ${n}`).join('; ')})` : ''}`).join(', ')}.`, '');

  // pairwise
  L.push('## 2. Pairwise differences (paired draws)', '');
  L.push(`Difference = first − second design. P(> 0) is the fraction of draws in which the difference is positive (for energy and power: the first design uses MORE; for endurance and T/W: the first design has MORE).`, '');
  L.push(`| Metric | Pair | Nominal | Median | ${lv} % interval | 95 % interval | P(> 0) | Verdict |`);
  L.push('|---|---|---:|---:|---:|---:|---:|---|');
  for (const pr of S.pairs) for (const [k, m] of Object.entries(pr.metrics)) {
    const d = DEC[k] ?? 2;
    L.push(`| ${METRICS[k].label} | ${pr.label} | ${sg(m.nominal, d)} | ${sg(m.median, d)} | [${sg(m.interval[0], d)}, ${sg(m.interval[1], d)}] | [${sg(m.interval95[0], d)}, ${sg(m.interval95[1], d)}] | ${pc(m.pPositive)} | ${m.verdict} |`);
  }
  L.push('');

  // attribution
  L.push('## 3. What drives each pairwise difference', '');
  L.push('Rank-regression attribution (standardized rank-regression coefficients SRRC of the paired difference on the LHS inputs; SRRC² ≈ share of the rank variance, R² = fraction explained by the additive rank model) and Spearman ρ. Positive ρ: increasing the input increases the difference (first − second).', '');
  for (const pr of S.pairs) for (const k of ['missionEnergyWh', 'enduranceMin', 'enduranceColdMin']) {
    const m = pr.metrics[k];
    if (!m || !m.attribution?.length) continue;
    L.push(`**${METRICS[k].label}, ${pr.label}** (R² = ${m.r2 == null ? '—' : m.r2.toFixed(2)}):`, '');
    L.push('| Input | Component / design | SRRC² | ρ |', '|---|---|---:|---:|');
    for (const a of m.attribution) L.push(`| ${a.entry} | ${a.key} | ${a.share == null ? '—' : a.share.toFixed(3)} | ${a.rho.toFixed(2)} |`);
    L.push('');
  }

  // rank 1
  L.push('## 4. Probability of ranking first', '');
  L.push(`| Metric | ${ids.join(' | ')} |`, `|---|${ids.map(() => '---:').join('|')}|`);
  for (const [k, r] of Object.entries(S.rank1)) L.push(`| ${METRICS[k].label} (${METRICS[k].better} is better) | ${ids.map((id) => `${pc(r[id].p)} [${pc(r[id].ci90[0])}, ${pc(r[id].ci90[1])}]`).join(' | ')} |`);
  L.push('', 'Brackets: 90 % Wilson interval of the Monte-Carlo estimate (sampling error only).', '');

  // requirements
  L.push('## 5. Probability that a requirement is met (conditional on the model)', '');
  const reqs = Object.keys(S.perDesign[ids[0]].requirements);
  L.push(`| Requirement | ${ids.join(' | ')} |`, `|---|${ids.map(() => '---:').join('|')}|`);
  for (const q of reqs) L.push(`| ${q} | ${ids.map((id) => { const r = S.perDesign[id].requirements[q]; return `${pc(r.p)} [${pc(r.ci90[0])}, ${pc(r.ci90[1])}]`; }).join(' | ')} |`);
  L.push('');

  // reading
  L.push('## 6. Reading', '');
  for (const line of study.reading) L.push(`- ${line}`);
  L.push('');
  L.push('## 7. Registry used', '');
  L.push('| Id | Category | Scope | Distribution(s) |', '|---|---|---|---|');
  for (const e of registry) L.push(`| ${e.id} | ${e.category} | ${e.scope} | ${e.distributions.map((d) => `${d.key === 'shared' ? '' : `${d.key}: `}${d.dist}`).join('; ')} |`);
  L.push('', 'Justification and provenance of every entry: `docs/PARAMETER_REGISTRY.md` (generated from the same registry).');
  return L.join('\n');
}

// ------------------------------------------------------------------------------------------------ registry document
const AUDIT_MAP = [
  ['F09 prop maps / Reynolds', ['prop.bemtHover', 'prop.bemtCruise', 'prop.typeHover', 'prop.typeCruise']],
  ['F11 parked / folded rotors', ['rotor.stoppedModel', 'rotor.stoppedIndexing', 'rotor.foldedCdA']],
  ['F12 rotor–airframe interaction (hover)', ['hover.installation']],
  ['F14 wing lift / induced drag / polars', ['wing.e', 'wing.eInstall', 'wing.clmax', 'aero.finish', 'aero.airfoilCd0']],
  ['F17 installed parasite drag', ['drag.buildup', 'drag.podExcrescence', 'drag.fuselageShape', 'drag.booms', 'drag.nacelles', 'drag.interferenceQ', 'drag.gear', 'drag.misc']],
  ['F18 motor / ESC', ['motor.Rm', 'motor.I0', 'esc.eff']],
  ['F19 battery', ['battery.cellAh', 'battery.cellR0', 'battery.arrheniusB', 'battery.coldCapacity', 'battery.wiringR', 'battery.packHA']],
  ['F21 mass / CG', ['mass.structureShared', 'mass.structureDesign', 'mass.tiltHardware', 'mass.avionics', 'mass.wiringFrac', 'mass.miscFrac', 'mass.batteryOverhead', 'cg.x']],
  ['F20 / F23 mission and operations', ['transition.energy', 'ops.extraHover', 'avionics.power']],
];
const CAT_ORDER = ['shared systematic', 'design-specific installation', 'component', 'manufacturing', 'environment', 'model-form'];

function registryMarkdown(plan) {
  const rows = registryTable(plan);
  const L = [];
  L.push('# Parameter and provenance registry (audit F26; software side of F09, F11, F12, F14, F17–F19, F21)', '');
  L.push('Generated by `node scripts/uncertainty-study.js --registry-only` from `src/analysis/uncertainty.js` `REGISTRY` and the current source tree (distributions that depend on the geometry — the wing Oswald factor and C_Lmax — are computed from it). Do not edit by hand: change the registry and regenerate.', '');
  L.push('**Status of the evidence.** No Sky 3-1 hardware data exist yet (no measured mass, CG, prop maps, motor/ESC maps, pack tests, drag or flight data). Every range below comes from the repository research notes (`docs/research/`), the literature they cite, or is marked **assumed**. The ranges say what a reasonable *estimate* could be; they are not measurement uncertainties, and every result that uses them is conditional on the simulator\'s model structure. The audit\'s §6 test campaign is what replaces them. Each row names the test that would.', '');
  L.push('## How to read it', '');
  L.push('- **Category**: shared systematic (a common part or method), design-specific installation, component (a specific prop / motor / airfoil / planform), manufacturing (as-built scatter), environment (operations and weather), model-form (an approximation in the simulator).');
  L.push('- **Scope = correlation across designs.** `shared`: ONE Latin-hypercube dimension for all designs. Within a draw every design takes the same quantile, so the error largely cancels in a pairwise difference. Per-design distribution parameters are allowed: the wing Oswald factor uses one quantile u inside each wing\'s own bracket. `design`: one independent dimension per design. `component`: one dimension per distinct part, so designs that use the same part (the tilt-2p2 and quadplane main wing, fuselage pod, SD7062) share it and others do not.');
  L.push('- **Stage**: `params` edits a copy of the preset before `buildVehicle`; `model` edits the built model (drag-body CdA, stopped/folded-rotor drag, prop torque coefficient on a COPY of the cached BEMT table); `eval` passes a factor to the evaluator (transition energy, −10 °C capacity, extra hover). No existing source file is modified.');
  L.push(`- **Dimensions** for the three main designs: ${plan.dims.length} (${['shared', 'design', 'component'].map((sc) => `${plan.dims.filter((d) => plan.registry.find((e) => e.id === d.entry).scope === sc).length} ${sc}`).join(', ')}).`, '');
  L.push('## Coverage of the audit findings', '');
  L.push('| Finding | Registry entries |', '|---|---|');
  for (const [fnd, ids] of AUDIT_MAP) L.push(`| ${fnd} | ${ids.filter((id) => rows.some((r) => r.id === id)).map((id) => `\`${id}\``).join(', ')} |`);
  L.push('');
  const TEST = {
    drag: 'audit §6 item 4/6: component-removal tunnel or powered glide polar', rotor: 'audit §6 item 4: parked/folded prop drag vs azimuth at cruise q', prop: 'audit §6 items 2/3: static and axial-flow prop characterization (C_T, C_P vs J)',
    hover: 'audit §6 item 4: installed hover thrust/power with the airframe', motor: 'audit §6 item 2: motor/ESC bench map (torque, current, temperature)', esc: 'audit §6 item 2', avionics: 'bench current of the avionics stack',
    mass: 'audit §6 item 1: BOM weighing of the built article', cg: 'audit §6 item 1: CG measurement', battery: 'audit §6 item 5: pack discharge, pulse and thermal tests', aero: 'audit §6 item 6: airfoil / wing polars at Re 2–4·10⁵',
    wing: 'audit §6 item 6 and item 9 (glide / cruise polar)', transition: 'audit §6 item 9: flown transition energy', ops: 'flight-test logs of hover time per sortie',
  };
  for (const cat of CAT_ORDER) {
    const rs = rows.filter((r) => r.category === cat);
    if (!rs.length) continue;
    L.push(`## ${cat[0].toUpperCase()}${cat.slice(1)}`, '');
    L.push('| Id | Input | Scope / stage | Nominal (model) | Distribution(s) | Correlation across designs | Justification | Provenance | Moves | Replaced by |', '|---|---|---|---|---|---|---|---|---|---|');
    for (const r of rs) {
      const dist = r.distributions.map((d) => `${d.key === 'shared' ? '' : `${d.key}: `}${d.dist}`).join('<br>');
      const assumed = /assumed/i.test(r.provenance) ? ' **(assumed)**' : '';
      L.push(`| \`${r.id}\` | ${r.label} | ${r.scope} / ${r.stage} | ${r.nominal} | ${dist} | ${r.correlation} | ${r.justification} | ${r.provenance}${assumed} | ${(r.affects || []).join(', ')} | ${TEST[r.id.split('.')[0]] || '—'} |`);
    }
    L.push('');
  }
  L.push('## Lifting-line calibration behind `wing.e` and `wing.clmax`', '');
  L.push('| Design | Cruise C_L | Model e | e_cal Weissinger (K_v 0.6 / 0.38 / 0.2) | e_cal classical LL (K_v 0.6) | `wing.e` distribution | C_Lmax factor LL / model | `wing.clmax` distribution |', '|---|---:|---:|---|---:|---|---|---|');
  for (const d of plan.designs) {
    const w = d.wingCal;
    L.push(`| ${d.id} | ${w.CL.toFixed(3)} | ${w.eModel} | ${w.eCal.high.toFixed(3)} / ${w.eCal.nominal.toFixed(3)} / ${w.eCal.low.toFixed(3)} | ${w.eCalPrandtl?.high?.toFixed(3) ?? '—'} | ${w.dist.text} | ${w.clmaxLL?.toFixed(3) ?? '—'} / ${w.clmaxModel} | ${w.clmaxDist.text} |`);
  }
  L.push('', 'Source: docs/verification/lifting-line.md (`node scripts/drag-budget.js`).', '');
  L.push('## Not in the registry (and why)', '');
  L.push('- **Inertia tensor, servo dynamics, sensor and estimator errors, turbulence**: they do not enter the trim/performance path these metrics come from. They belong to the closed-loop campaign (docs/campaign/, audit F24/F25).');
  L.push('- **Air density / field temperature**: the requirement conditions (15 °C, −10 °C cold-soaked, sea level) are scenario definitions, identical for all designs, not uncertain inputs. The cold corner is reported as its own metric.');
  L.push('- **Rigging (wing incidence, tilt-stop angles)**: moves trim drag by a fraction of a watt at the cruise C_L (the cruise trim re-balances it). Candidate for a later manufacturing entry.');
  L.push('- **Battery ageing**: folded into the `battery.cellAh` and `battery.cellR0` ranges (new-to-lightly-cycled pack). A separate end-of-life corner is a requirement question, not a design-comparison one.');
  L.push('- **Model-form errors with no defensible range yet**: rotor–wing interference on the wing\'s span loading in cruise, dynamic stall in transition (F15), fuselage lift. They are named in docs/uncertainty/README.md as open model-form gaps.');
  return L.join('\n');
}

function reading(S) {
  const out = [];
  const name = (id) => id;
  for (const pr of S.pairs) {
    for (const k of ['missionEnergyWh', 'enduranceMin', 'enduranceColdMin', 'cruisePowerW', 'hoverPowerW']) {
      const m = pr.metrics[k];
      if (!m) continue;
      const d = DEC[k] ?? 1;
      const u = METRICS[k].unit;
      const top = m.attribution?.slice(0, 2).map((a) => `${a.entry}${a.key !== 'shared' ? ` (${a.key})` : ''}`).join(', ');
      out.push(`${METRICS[k].label}, ${name(pr.a)} − ${name(pr.b)}: nominal ${sg(m.nominal, d)} ${u}, median ${sg(m.median, d)} ${u}, ${Math.round(m.level * 100)} % interval [${sg(m.interval[0], d)}, ${sg(m.interval[1], d)}] ${u}, P(> 0) = ${pc(m.pPositive)} → **${m.verdict}**${top ? `; main drivers: ${top}` : ''}.`);
    }
  }
  return out;
}

function parseArgs(argv) {
  const a = { draws: null, workers: null, quick: false, seed: 26, presets: MAIN_DESIGNS.join(','), only: null, exclude: null, level: 0.9, out: path.join(ROOT, 'docs/uncertainty'), write: true };
  for (let i = 0; i < argv.length; i++) {
    const k = argv[i];
    const val = () => { const v = argv[++i]; if (v == null) throw new Error(`missing value for ${k}`); return v; };
    if (k === '--draws') a.draws = Math.max(4, parseInt(val(), 10) || 0);
    else if (k === '--workers') a.workers = Math.max(1, parseInt(val(), 10) || 1);
    else if (k === '--quick') a.quick = true;
    else if (k === '--seed') a.seed = parseInt(val(), 10) >>> 0;
    else if (k === '--presets') a.presets = val();
    else if (k === '--only') a.only = val().split(',').map((s) => s.trim()).filter(Boolean);
    else if (k === '--exclude') a.exclude = val().split(',').map((s) => s.trim()).filter(Boolean);
    else if (k === '--level') a.level = Math.min(0.99, Math.max(0.5, parseFloat(val())));
    else if (k === '--out') a.out = path.resolve(process.cwd(), val());
    else if (k === '--no-write') a.write = false;
    else if (k === '--registry-only') a.registryOnly = true;
    else if (k === '--note') a.note = val();
    else if (k === '--help' || k === '-h') a.help = true;
    else throw new Error(`unknown argument ${k}`);
  }
  if (a.draws == null) a.draws = a.quick ? 24 : 256;
  return a;
}

async function main() {
  let args;
  try { args = parseArgs(process.argv.slice(2)); } catch (e) { process.stderr.write(`${e.message}\n`); process.exit(2); }
  if (args.help) { process.stdout.write(fs.readFileSync(fileURLToPath(import.meta.url), 'utf8').split('\n').slice(0, 26).join('\n') + '\n'); return; }
  const ids = args.presets.split(',').map((s) => s.trim()).filter(Boolean);
  for (const id of ids) if (!PRESET_IDS.includes(id)) { process.stderr.write(`unknown preset '${id}'\n`); process.exit(2); }
  const sel = { only: args.only, exclude: args.exclude };
  const t0 = Date.now();
  const prov = args.registryOnly ? null : provenance({ draws: args.draws, seed: args.seed, designs: ids, quick: args.quick }, { entries: ['scripts/uncertainty-study.js'] });
  const plan = planFor(ids, sel);
  const regPath = path.join(ROOT, 'docs/PARAMETER_REGISTRY.md');
  if (args.registryOnly) {
    fs.writeFileSync(regPath, registryMarkdown(plan) + '\n');
    process.stderr.write(`wrote ${path.relative(process.cwd(), regPath)} (${plan.registry.length} entries, ${plan.dims.length} dimensions)\n`);
    return;
  }
  const U = latinHypercube(args.draws, plan.dims.length, args.seed);
  const evalExtra = args.quick ? { vMax: 20 } : {};
  const nWorkers = Math.max(1, Math.min(args.workers ?? Math.min(4, Math.max(1, os.cpus().length - 1)), args.draws + 1));
  process.stderr.write(`uncertainty study: ${ids.join(', ')} — ${args.draws} draws × ${plan.dims.length} dims, seed ${args.seed}, ${nWorkers} worker(s)${args.quick ? ' (quick)' : ''}\n`);
  const jobs = [{ i: -1, u: null }, ...U.map((u, i) => ({ i, u }))];
  let done = 0;
  const tRun = Date.now();
  const res = await runAll(jobs, ids, sel, evalExtra, nWorkers, () => {
    done++;
    if (done % Math.max(1, Math.floor(jobs.length / 10)) === 0 || done === jobs.length) {
      const el = (Date.now() - tRun) / 1000;
      process.stderr.write(`  ${done}/${jobs.length} draws, ${el.toFixed(0)} s elapsed, ≈ ${((el / done) * (jobs.length - done)).toFixed(0)} s left\n`);
    }
  });
  const nomRes = res.find((r) => r.i === -1).results;
  const draws = res.filter((r) => r.i >= 0).sort((a, b) => a.i - b.i).map((r) => ({ i: r.i, u: U[r.i], results: r.results }));
  const summary = summarize(plan, draws, nomRes, { level: args.level });
  const cpuPerDraw = res.reduce((s, r) => s + r.wallS, 0) / res.length;
  const byScope = { shared: 0, design: 0, component: 0 };
  for (const d of plan.dims) { const e = plan.registry.find((x) => x.id === d.entry); byScope[e.scope]++; }
  const study = {
    meta: {
      generated: new Date().toISOString(), note: args.note || null, argv: process.argv.slice(2).filter((x, i, a) => x !== '--note' && a[i - 1] !== '--note').join(' '), designs: ids, draws: args.draws, seed: args.seed, level: args.level,
      quick: args.quick, workers: nWorkers, dims: plan.dims.length, dimsByScope: byScope, wallS: (Date.now() - t0) / 1000,
      cpuSecondsPerDraw: cpuPerDraw, estimatedCpuSecondsFor1000Draws: cpuPerDraw * 1000, requirements: { enduranceMin: REQ.enduranceMin, tw: REQ.tw, twBalancedMin: REQ.twBalancedMin },
      provenance: prov,
      ...codeAtEnd(prov),
      wingCalibration: Object.fromEntries(plan.designs.map((d) => [d.id, { CLcruise: d.wingCal.CL, eModel: d.wingCal.eModel, eCal: d.wingCal.eCal, eInv: d.wingCal.eInv, eDist: d.wingCal.dist.text, clmaxLL: d.wingCal.clmaxLL, clmaxModel: d.wingCal.clmaxModel, clmaxDist: d.wingCal.clmaxDist.text }])),
    },
    registry: registryTable(plan),
    nominal: nomRes,
    summary,
    reading: reading(summary),
    draws: draws.map((d) => ({ i: d.i, results: d.results })),
  };
  const md = buildMarkdown(study);
  if (args.write) {
    fs.mkdirSync(args.out, { recursive: true });
    fs.writeFileSync(path.join(args.out, 'results.json'), JSON.stringify(study, (k, v) => (typeof v === 'number' && !Number.isFinite(v) ? (Number.isNaN(v) ? null : v > 0 ? 'Infinity' : '-Infinity') : v), 1) + '\n');
    fs.writeFileSync(path.join(args.out, 'results.md'), md + '\n');
    // docs/PARAMETER_REGISTRY.md belongs to the decision run: not rewritten by replicates written elsewhere (--out)
    if (!args.only && !args.exclude && ids.join(',') === MAIN_DESIGNS.join(',') && path.resolve(args.out) === path.join(ROOT, 'docs/uncertainty')) fs.writeFileSync(regPath, registryMarkdown(plan) + '\n');
    process.stderr.write(`wrote ${path.relative(process.cwd(), path.join(args.out, 'results.md'))} and results.json\n`);
  }
  process.stderr.write(`done in ${f(study.meta.wallS, 0)} s (${cpuPerDraw.toFixed(2)} s CPU per draw for ${ids.length} designs → ≈ ${(cpuPerDraw * 1000 / 60).toFixed(0)} CPU-min per 1000 draws)\n`);
  process.stdout.write(study.reading.slice(0, 15).map((s) => `- ${s}`).join('\n') + '\n');
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().then(() => process.exit(process.exitCode ?? 0), (e) => { process.stderr.write(`${(e && e.stack) || e}\n`); process.exit(1); });
}
