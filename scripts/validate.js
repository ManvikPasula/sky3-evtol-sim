// Mission robustness matrix for every preset (closed-loop 6-DOF runs with the realistic sensor model).
//
//   node scripts/validate.js [presetId|all] [--sensors realistic|ideal] [--workers N] [--cases calm,wind0,...]
//                            [--seed K] [--out docs/validation] [--no-write]
// --seed K offsets every turbulence and sensor-noise seed by K (robustness spot checks; K = 0 is the reference).
//
// Cases (transition-test = takeoff 30 m → hover → front transition → 30 s cruise → back transition → hover → land):
//   calm              transition-test, 15 °C, no wind        + limit-cycle checks in steady hover and cruise
//   wind0/90/180      transition-test, 6.5 m/s mean wind FROM 0° (head), 90° (cross), 180° (tail) + Dryden 'auto'
//   cold / hot        transition-test at −10 °C / +40 °C (calm)
//   gust              hover-gust: 40 s position hold in 6.5 m/s mean wind + Dryden + 3.5 m/s, 3 s discrete gust
//                     (10 m/s peak, SKY3-009) from 90° (side-on to the default heading), same scenario as
//                     src/analysis/tradestudy.js
//   gust0             the same from 0° (head-on): for the tailsitter and the tilt-wing, whose wings are
//                     broadside to the heading in hover, this is the MAXIMUM-drag direction (side-on is the minimum)
// Pass criteria (all runs): mission finished, no crash (any ground contact once airborne outside the landing is a
// crash), every landing contact (incl. bounces) with sink rate AND total speed ≤ 1.5 m/s (SKY3-020) and thrust-axis
// tilt ≤ 15° (PX4 MPC_TILTMAX_LND 12° + turbulence margin; tip-over / prop-strike proxy), airborne load factor
// within ±2.5 g limit load (SKY3-004); transition runs: front- AND back-transition altitude loss < 3 m; gust: max hold
// error < 4 m (SKY3-009b fail limit; 2 m is the target, reported); calm: in the last 2 s of steady hover and of steady
// cruise, σ(P_bus) < 5 % of mean, high-pass RPM ripple < 3 % (no RPM bang-bang), high-pass servo ripple < 1°.
// Writes <out>/mission-matrix.md and .json and exits non-zero on any failure. Runs are spread over worker threads.

import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission } from '../src/sim/simulator.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

const WIND = 6.5;
const tw = (dir, seed) => ({ meanSpeed: WIND, meanDirDeg: dir, turbulence: 'auto', gusts: [], seed });
export const CASES = {
  calm: { label: 'calm 15 °C', mission: 'transition-test', env: { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } }, steady: true },
  wind0: { label: '6.5 m/s head (from 0°)', mission: 'transition-test', env: { tempC: 15, wind: tw(0, 11) } },
  wind90: { label: '6.5 m/s cross (from 90°)', mission: 'transition-test', env: { tempC: 15, wind: tw(90, 12) } },
  wind180: { label: '6.5 m/s tail (from 180°)', mission: 'transition-test', env: { tempC: 15, wind: tw(180, 13) } },
  cold: { label: '−10 °C calm', mission: 'transition-test', env: { tempC: -10, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } } },
  hot: { label: '+40 °C calm', mission: 'transition-test', env: { tempC: 40, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } } },
  gust: {
    label: 'hover 6.5 m/s + 3.5 m/s gust from 90°', mission: 'hover-gust', missionOpts: { hoverTime: 40 }, maxTime: 150,
    env: { tempC: 15, wind: { meanSpeed: WIND, meanDirDeg: 90, turbulence: 'auto', gusts: [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: 90 }], seed: 3 } },
  },
  gust0: {
    label: 'hover 6.5 m/s + 3.5 m/s gust from 0°', mission: 'hover-gust', missionOpts: { hoverTime: 40 }, maxTime: 150,
    env: { tempC: 15, wind: { meanSpeed: WIND, meanDirDeg: 0, turbulence: 'auto', gusts: [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: 0 }], seed: 4 } },
  },
};

export const LIMITS = {
  touchdownVz: 1.5, touchdownTiltDeg: 15, frontAltLoss: 3, backAltLoss: 3, loadG: 2.5, gustFailM: 4, gustTargetM: 2,
  powerStdFrac: 0.05, rpmRipple: 0.03, servoRippleDeg: 1.0,
};

/** Run one (preset, case) and reduce the summary to the matrix record. */
export function runCase(presetId, caseName, sensors = 'realistic', seed = 0) {
  const cs0 = CASES[caseName];
  const cs = seed ? { ...cs0, env: { ...cs0.env, wind: { ...cs0.env.wind, seed: (cs0.env.wind.seed ?? 7) + seed } } } : cs0;
  const model = buildVehicle(getPreset(presetId));
  const t0 = Date.now();
  const missionOpts = cs.mission === 'transition-test' ? { cruiseSpeed: model.control?.cruiseSpeed, cruiseTime: 30 } : { ...(cs.missionOpts || {}) };
  const { summary: s } = runMission(model, { env: cs.env, missionType: cs.mission, sensors, missionOpts, maxTime: cs.maxTime ?? 300, seed: 1 + seed });
  const peakPowerW = s.phases.length ? Math.max(...s.phases.map((p) => p.peakPowerW)) : null;
  const rec = {
    preset: presetId, case: caseName, sensors: s.sensors, seed, wallS: (Date.now() - t0) / 1000, simTime: s.simTime,
    finished: s.finished, crashed: s.crashed, crashReason: s.crashReason || null,
    hoverW: s.hoverSteadyPowerW, cruiseW: s.cruiseSteadyPowerW,
    frontWh: s.front?.energyWh ?? null, backWh: s.back?.energyWh ?? null,
    frontAltLoss: s.front?.altLoss ?? null, frontAltGain: s.front?.altGain ?? null, frontDur: s.front?.duration ?? null,
    backAltLoss: s.back?.altLoss ?? null, backAltGain: s.back?.altGain ?? null,
    touchdownVz: s.touchdownVz ?? null,
    tdWorstVz: s.touchdownWorst?.vz ?? null, tdWorstSpeed: s.touchdownWorst?.speed ?? null, tdWorstVh: s.touchdownWorst?.vh ?? null,
    tdWorstTiltDeg: s.touchdownWorst?.tiltDeg ?? null, tdContacts: s.touchdownWorst?.n ?? 0, maxNz: s.maxNzAir, minNz: s.minNzAir, maxLoadG: s.maxLoadG, peakPowerW,
    totalWh: s.totalWh,
    gustMaxM: s.gustHold?.maxM ?? null, gustRmsM: s.gustHold?.rmsM ?? null, gustAltMaxM: s.gustHold?.altMaxM ?? null,
    hoverSteady: s.hoverSteady, cruiseSteady: s.cruiseSteady,
    aborts: s.events.filter((e) => /abort/.test(e.type)).map((e) => `${e.type}@${e.t.toFixed(1)}${e.reason ? ':' + e.reason : ''}`),
  };
  rec.checks = checks(rec, cs);
  rec.pass = rec.checks.every((c) => c.ok);
  return rec;
}

function checks(r, cs) {
  const L = LIMITS, out = [];
  const add = (name, ok, value) => out.push({ name, ok: !!ok, value });
  add('finished', r.finished && !r.crashed, r.crashed ? `crash: ${r.crashReason}` : r.finished ? 'yes' : 'not finished');
  add('touchdown', r.tdWorstVz != null && r.tdWorstVz <= L.touchdownVz && r.tdWorstSpeed <= L.touchdownVz, r.tdWorstVz != null ? `vz ${r.tdWorstVz.toFixed(2)} |v| ${r.tdWorstSpeed.toFixed(2)} m/s` : null);
  add('touchdown-tilt', r.tdWorstTiltDeg != null && r.tdWorstTiltDeg <= L.touchdownTiltDeg, r.tdWorstTiltDeg);
  add('load', r.maxLoadG <= L.loadG && r.minNz >= -L.loadG, `${r.minNz?.toFixed(2)}..${r.maxNz?.toFixed(2)} g (|f| ${r.maxLoadG?.toFixed(2)} g)`);
  if (cs.mission === 'transition-test') {
    add('front-alt-loss', r.frontAltLoss != null && r.frontAltLoss < L.frontAltLoss, r.frontAltLoss);
    add('back-alt-loss', r.backAltLoss != null && r.backAltLoss < L.backAltLoss, r.backAltLoss);
    add('transitions', r.frontWh != null && r.backWh != null && r.aborts.length === 0, r.aborts.join(' ') || 'ok');
  }
  if (cs.mission === 'hover-gust') add('gust-hold', r.gustMaxM != null && r.gustMaxM < L.gustFailM, r.gustMaxM);
  if (cs.steady) {
    for (const [ph, st] of [['hover', r.hoverSteady], ['cruise', r.cruiseSteady]]) {
      if (!st) { add(`${ph}-steady`, false, 'no steady window'); continue; }
      add(`${ph}-power-std`, st.powerStdFrac < L.powerStdFrac, st.powerStdFrac);
      add(`${ph}-rpm-ripple`, st.rpmRipple < L.rpmRipple, st.rpmRipple);
      add(`${ph}-servo-ripple`, st.servoRippleDeg < L.servoRippleDeg, `${st.servoRippleDeg.toFixed(2)}° ${st.servoRippleName || ''}`.trim());
    }
  }
  return out;
}

// ------------------------------------------------------------------------------------------------ worker side
if (!isMainThread && workerData && workerData.validateWorker) {
  parentPort.on('message', (job) => {
    if (job === null) { process.exit(0); }
    let res;
    try { res = runCase(job.preset, job.case, job.sensors, job.seed || 0); } catch (e) { res = { preset: job.preset, case: job.case, error: String(e && e.stack || e), pass: false, checks: [{ name: 'error', ok: false, value: String(e) }] }; }
    parentPort.postMessage(res);
  });
}

// ------------------------------------------------------------------------------------------------ main side
async function runAll(jobs, nWorkers) {
  if (nWorkers <= 1) return jobs.map((j) => { const r = runCase(j.preset, j.case, j.sensors, j.seed || 0); progress(r); return r; });
  return new Promise((resolve, reject) => {
    const results = new Array(jobs.length);
    let next = 0, done = 0;
    const workers = [];
    const feed = (w) => {
      if (next >= jobs.length) { w.postMessage(null); return; }
      const idx = next++;
      w.idx = idx;
      w.postMessage(jobs[idx]);
    };
    for (let k = 0; k < nWorkers; k++) {
      const w = new Worker(fileURLToPath(import.meta.url), { workerData: { validateWorker: true } });
      w.on('message', (r) => {
        results[w.idx] = r; done++; progress(r);
        if (done === jobs.length) { workers.forEach((x) => x.postMessage(null)); resolve(results); } else feed(w);
      });
      w.on('error', reject);
      workers.push(w);
      feed(w);
    }
  });
}

function progress(r) {
  const fails = (r.checks || []).filter((c) => !c.ok).map((c) => c.name);
  process.stderr.write(`  ${r.pass ? 'PASS' : 'FAIL'} ${r.preset.padEnd(16)} ${r.case.padEnd(8)} ${r.wallS != null ? r.wallS.toFixed(1) + ' s' : ''} ${fails.join(',')}\n`);
}

const f = (x, d = 0) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(d));
const pct = (x) => (x == null || !Number.isFinite(x) ? '—' : (100 * x).toFixed(1) + '%');

function buildTables(results, ids, caseNames) {
  const by = (p, c) => results.find((r) => r.preset === p && r.case === c);
  const worst = (p, key, sign = 1) => {
    const v = results.filter((r) => r.preset === p && r[key] != null && Number.isFinite(r[key])).map((r) => r[key]);
    return v.length ? (sign > 0 ? Math.max(...v) : Math.min(...v)) : null;
  };
  // compact per-preset table
  const head = ['preset', ...caseNames, 'hover W', 'cruise W', 'front Wh', 'back Wh', 'alt loss m (calm/worst)', 'td |v| m/s (worst)', 'td tilt° (worst)', 'gust err m (90°/0°)', 'max nz', 'peak kW'];
  const rows = ids.map((p) => {
    const calm = by(p, 'calm') || {};
    const gust = by(p, 'gust') || {};
    const gust0 = by(p, 'gust0') || {};
    return [
      p,
      ...caseNames.map((c) => { const r = by(p, c); return r ? (r.pass ? 'PASS' : 'FAIL') : '·'; }),
      f(calm.hoverW), f(calm.cruiseW), f(calm.frontWh, 2), f(calm.backWh, 2),
      `${f(calm.frontAltLoss, 2)} / ${f(worst(p, 'frontAltLoss'), 2)}`, f(worst(p, 'tdWorstSpeed'), 2), f(worst(p, 'tdWorstTiltDeg'), 1), `${f(gust.gustMaxM, 2)} / ${f(gust0.gustMaxM, 2)}`,
      f(worst(p, 'maxNz'), 2), f(worst(p, 'peakPowerW') / 1000, 2),
    ];
  });
  // per-run details
  const dHead = ['preset', 'case', 'result', 'hover W', 'cruise W', 'front Wh', 'back Wh', 'front Δh − / +', 'back Δh − / +', 'td vz / |v| m/s, tilt°', 'gust m', 'nz', 'peak W', 'hover σP / rpm / servo', 'cruise σP / rpm / servo', 'failed checks'];
  const st = (s) => (s ? `${pct(s.powerStdFrac)} / ${pct(s.rpmRipple)} / ${s.servoRippleDeg.toFixed(2)}°` : '—');
  const dRows = results.map((r) => [
    r.preset, r.case, r.pass ? 'PASS' : 'FAIL', f(r.hoverW), f(r.cruiseW), f(r.frontWh, 2), f(r.backWh, 2),
    `${f(r.frontAltLoss, 2)} / ${f(r.frontAltGain, 2)}`, `${f(r.backAltLoss, 2)} / ${f(r.backAltGain, 2)}`,
    `${f(r.tdWorstVz, 2)} / ${f(r.tdWorstSpeed, 2)}, ${f(r.tdWorstTiltDeg, 1)}°`, f(r.gustMaxM, 2), `${f(r.minNz, 2)}..${f(r.maxNz, 2)}`, f(r.peakPowerW),
    st(r.hoverSteady), st(r.cruiseSteady),
    (r.checks || []).filter((c) => !c.ok).map((c) => `${c.name} (${typeof c.value === 'number' ? c.value.toFixed(3) : c.value})`).join('; ') || '',
  ]);
  return { head, rows, dHead, dRows };
}

function textTable(head, rows) {
  const w = head.map((h, i) => Math.max(h.length, ...rows.map((r) => String(r[i]).length)));
  const line = (r) => r.map((x, i) => String(x).padEnd(w[i])).join('  ');
  return [line(head), w.map((n) => '-'.repeat(n)).join('  '), ...rows.map(line)].join('\n');
}
const mdTable = (head, rows) => [`| ${head.join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.join(' | ')} |`)].join('\n');

async function main() {
  const args = process.argv.slice(2);
  const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : def; };
  const flagVals = new Set(); args.forEach((a, i) => { if (a.startsWith('--') && args[i + 1] && !args[i + 1].startsWith('--')) flagVals.add(i + 1); });
  const positional = args.filter((a, i) => !a.startsWith('--') && !flagVals.has(i));
  const which = positional[0] || 'all';
  const ids = which === 'all' ? PRESETS.map((p) => p.id) : which.split(',');
  const sensors = flag('sensors', process.env.SKY3_SENSORS || 'realistic');
  const caseNames = String(flag('cases', Object.keys(CASES).join(','))).split(',').filter((c) => CASES[c]);
  const jobs = [];
  const seed = Number(flag('seed', 0)) || 0;
  for (const p of ids) for (const c of caseNames) jobs.push({ preset: p, case: c, sensors, seed });
  // ~5–10 s of wall time per run: the full matrix (49 runs) is ≈ 6 min serial, so default to worker threads
  const nCpu = typeof os.availableParallelism === 'function' ? os.availableParallelism() : os.cpus().length;
  const nWorkers = Math.max(1, Math.min(Number(flag('workers', Math.min(nCpu, 8))), jobs.length));
  const t0 = Date.now();
  process.stderr.write(`validate: ${ids.length} preset(s) × ${caseNames.length} case(s) = ${jobs.length} runs, sensors '${sensors}', seed offset ${seed}, ${nWorkers} worker(s)\n`);
  const results = await runAll(jobs, nWorkers);
  const wall = (Date.now() - t0) / 1000;
  const { head, rows, dHead, dRows } = buildTables(results, ids, caseNames);
  const nFail = results.filter((r) => !r.pass).length;
  console.log('\n' + textTable(head, rows));
  console.log(`\n${results.length - nFail}/${results.length} runs passed (${wall.toFixed(0)} s wall).${nFail ? ' Failed runs:' : ''}`);
  for (const r of results.filter((x) => !x.pass)) console.log(`  ${r.preset} ${r.case}: ${(r.checks || []).filter((c) => !c.ok).map((c) => `${c.name}=${typeof c.value === 'number' ? c.value.toFixed(3) : c.value}`).join(', ')}`);

  if (!flag('no-write', false)) {
    const outDir = path.resolve(ROOT, String(flag('out', 'docs/validation')));
    fs.mkdirSync(outDir, { recursive: true });
    const date = new Date().toISOString().slice(0, 10);
    const md = [
      '# Mission robustness matrix',
      '',
      `Generated by \`node scripts/validate.js\` on ${date} (${results.length} closed-loop 6-DOF runs, sensor profile \`${sensors}\`, ${wall.toFixed(0)} s wall).`,
      '',
      'Cases: ' + caseNames.map((c) => `**${c}** = ${CASES[c].label}`).join('; ') + '.',
      '',
      `Pass criteria: mission finished without crash (ground contact once airborne outside the landing = crash); every landing contact ` +
        `(incl. bounces) with sink rate and total speed ≤ ${LIMITS.touchdownVz} m/s and thrust-axis tilt ≤ ${LIMITS.touchdownTiltDeg}°; airborne load factor within ±${LIMITS.loadG} g; ` +
        `front- and back-transition altitude loss < ${LIMITS.frontAltLoss} m and no transition abort; gust hold max error < ${LIMITS.gustFailM} m ` +
        `(target ${LIMITS.gustTargetM} m); calm run: in the last 2 s of steady hover and steady cruise σ(P_bus) < ${100 * LIMITS.powerStdFrac}% of mean, ` +
        `high-pass rotor-speed ripple < ${100 * LIMITS.rpmRipple}% (no RPM bang-bang) and high-pass servo ripple < ${LIMITS.servoRippleDeg}°.`,
      '',
      'Hover/cruise power = steady values (mean of the last 50 % of the first hover / of the cruise) from the calm run. ' +
        'Alt loss = front transition (calm / worst over all runs). nz = airborne body-z load factor (worst). Peak = bus power (worst).',
      '',
      '## Summary',
      '',
      mdTable(head, rows),
      '',
      `**${results.length - nFail}/${results.length} runs passed.**`,
      '',
      '## All runs',
      '',
      mdTable(dHead, dRows),
      '',
    ].join('\n');
    fs.writeFileSync(path.join(outDir, 'mission-matrix.md'), md);
    fs.writeFileSync(path.join(outDir, 'mission-matrix.json'), JSON.stringify({ generated: new Date().toISOString(), sensors, limits: LIMITS, cases: CASES, results }, null, 1));
    console.log(`\nwrote ${path.relative(ROOT, path.join(outDir, 'mission-matrix.md'))} and .json`);
  }
  process.exitCode = nFail ? 1 : 0;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((e) => { console.error(e); process.exit(2); });
}
