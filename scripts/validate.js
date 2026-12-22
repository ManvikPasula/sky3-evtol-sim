// Mission robustness matrix for every preset (closed-loop 6-DOF runs with the realistic sensor model).
//
//   node scripts/validate.js [presetId|all] [--sensors realistic|ideal] [--workers N] [--cases all|env|mismatch|calm,wind0,...]
//                            [--seed K | --seeds 0,5,9,13] [--out docs/validation] [--no-write]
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
//   mismatch-*        model mismatch (calm transition-test + limit-cycle checks): the PLANT flies a perturbed vehicle,
//                     the CONTROLLER keeps the nominal model (src/sim/simulator.js perturbPlantModel):
//                     mass +15 % (heavier payload), thrust −8 % (worn props), CG ±3 cm (fwd/aft), inertia ±20 %
//                     (hi/lo), IMU + estimator bias (gyro 0.5 °/s and accelerometer 0.1 m/s² on every axis, navigation
//                     attitude estimate biased 1° about north and east and 2° in heading — on top of the realistic profile's
//                     Gauss–Markov estimator errors)
// Pass criteria (all runs): mission finished, no crash (any ground contact once airborne outside the landing is a
// crash), every landing contact (incl. bounces) with sink rate AND total speed ≤ 1.5 m/s (SKY3-020) and thrust-axis
// tilt ≤ 15° (PX4 MPC_TILTMAX_LND 12° + turbulence margin; tip-over / prop-strike proxy), airborne load factor
// within ±2.5 g limit load (SKY3-004); transition runs: front- AND back-transition altitude loss < 3 m and altitude
// gain (balloon) < 3 m, no wing stall at speed in the back transition (max over V ≥ 1.1 V_s(ρ) of the stalled fraction of
// the lift-carrying wing — local q and AoA incl. slipstream — × the wing's share of the weight ≤ 0.25), steady-cruise
// speed margin (min of the 0.5 s-filtered airspeed over the steady half of the cruise) ≥ 1.15 V_s; gust: max hold
// error < 4 m (SKY3-009b fail limit; 2 m is the target, reported); calm and mismatch: in the last 2 s of steady hover and
// of steady cruise, σ(P_bus) < 5 % of mean, high-pass RPM ripple < 3 % (no RPM bang-bang), high-pass servo ripple < 1°.
// Cruise length: 30 s; the calm and mismatch cases ('steady' — the hover/cruise power columns come from them) fly 60 s so
// that the steady window (last half) starts 30 s after the FW entry: the TECS altitude/speed transient after the
// transition (≈ 1–2 m, τ ≈ 7.5 s) has then decayed, and the energy-corrected steady power (simulator _phaseRecord) agrees
// with the trim power at the flown airspeed within ≈ 0.2 % (30 s cruise: −0.2…+1.0 %, bare window mean −1…−3.4 %).
// Writes <out>/mission-matrix.md and .json and exits non-zero on any failure. Runs are spread over worker threads.
//
//   --seeds 0,5,9,13   run every case once per seed offset and write <out>/robustness-seeds.md/.json (pass counts and
//                      worst values over the seeds) instead of mission-matrix.md (which stays the seed-0 reference).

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
const CALM_ENV = { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } };
const mm = (label, plant) => ({ label, mission: 'transition-test', env: CALM_ENV, steady: true, plant, group: 'mismatch' });
Object.assign(CASES, {
  'mismatch-mass': mm('plant mass +15 % (payload)', { massFrac: 0.15 }),
  'mismatch-thrust': mm('rotor thrust −8 %', { thrustFrac: -0.08 }),
  'mismatch-cg-fwd': mm('CG 3 cm forward', { cgShiftX: 0.03 }),
  'mismatch-cg-aft': mm('CG 3 cm aft', { cgShiftX: -0.03 }),
  'mismatch-inertia-hi': mm('inertia +20 %', { inertiaFrac: 0.2 }),
  'mismatch-inertia-lo': mm('inertia −20 %', { inertiaFrac: -0.2 }),
  'mismatch-bias': mm('gyro bias 0.5 °/s + accel bias 0.1 m/s² (all axes) + nav attitude bias 1° roll/pitch, 2° heading', { gyroBiasDeg: 0.5, accelBias: 0.1, navAttBiasDeg: [1, 1, 2] }),
});
export const ENV_CASES = Object.keys(CASES).filter((c) => CASES[c].group !== 'mismatch');
export const MISMATCH_CASES = Object.keys(CASES).filter((c) => CASES[c].group === 'mismatch');

export const LIMITS = {
  touchdownVz: 1.5, touchdownTiltDeg: 15, frontAltLoss: 3, backAltLoss: 3, frontAltGain: 3, backAltGain: 3, loadG: 2.5,
  gustFailM: 4, gustTargetM: 2, speedMargin: 1.15, stallLoad: 0.25, powerStdFrac: 0.05, rpmRipple: 0.03, servoRippleDeg: 1.0,
};

/** Run one (preset, case) and reduce the summary to the matrix record. */
export function runCase(presetId, caseName, sensors = 'realistic', seed = 0, extra = {}) {
  const cs0 = CASES[caseName];
  const cs = seed ? { ...cs0, env: { ...cs0.env, wind: { ...cs0.env.wind, seed: (cs0.env.wind.seed ?? 7) + seed } } } : cs0;
  const model = buildVehicle(getPreset(presetId));
  // parameter studies: control / transition overrides on top of the preset (not used by the matrix itself)
  if (extra.control) Object.assign(model.control, extra.control);
  if (extra.transition) Object.assign(model.transition, extra.transition);
  const t0 = Date.now();
  const missionOpts = { ...(cs.mission === 'transition-test' ? { cruiseSpeed: model.control?.cruiseSpeed, cruiseTime: cs.steady ? 60 : 30 } : (cs.missionOpts || {})), ...(extra.missionOpts || {}) };
  const { summary: s, sim } = runMission(model, { env: cs.env, missionType: cs.mission, sensors, missionOpts, maxTime: cs.maxTime ?? 300, seed: 1 + seed, plant: cs.plant });
  const wing = sim.plantModel.surfaces.find((x) => x.group === 'wing');
  const alphaStallDeg = wing && wing.airfoil && wing.airfoil.alphaStall ? wing.airfoil.alphaStall * 180 / Math.PI : null;
  const rec = { preset: presetId, case: caseName, sensors: s.sensors, seed, wallS: (Date.now() - t0) / 1000, ...summaryRecord(s, alphaStallDeg) };
  rec.checks = checks(rec, cs);
  rec.pass = rec.checks.every((c) => c.ok);
  return rec;
}

/** Matrix record fields of a run summary (src/sim/simulator.js Simulator.summary); alphaStallDeg is for the tables only. */
function summaryRecord(s, alphaStallDeg = null) {
  const peakPowerW = s.phases.length ? Math.max(...s.phases.map((p) => p.peakPowerW)) : null;
  return {
    simTime: s.simTime,
    finished: s.finished, crashed: s.crashed, crashReason: s.crashReason || null,
    hoverW: s.hoverSteadyPowerW, cruiseW: s.cruiseSteadyPowerW,
    frontWh: s.front?.energyWh ?? null, backWh: s.back?.energyWh ?? null,
    frontAltLoss: s.front?.altLoss ?? null, frontAltGain: s.front?.altGain ?? null, frontDur: s.front?.duration ?? null,
    backAltLoss: s.back?.altLoss ?? null, backAltGain: s.back?.altGain ?? null, backDur: s.back?.duration ?? null,
    frontAlphaAtVs: s.front?.maxAlphaAtVsDeg ?? null, backAlphaAtVs: s.back?.maxAlphaAtVsDeg ?? null, alphaStallDeg,
    frontStallAtVs: s.front?.maxStallAtVs ?? null, backStallAtVs: s.back?.maxStallAtVs ?? null,
    backStallLoad: s.back?.maxStallLoadAtVs ?? null,
    cruiseVmin: s.cruiseVminSteady ?? null, speedMargin: s.cruiseSpeedMargin ?? null, plant: s.plant || null,
    touchdownVz: s.touchdownVz ?? null,
    tdWorstVz: s.touchdownWorst?.vz ?? null, tdWorstSpeed: s.touchdownWorst?.speed ?? null, tdWorstVh: s.touchdownWorst?.vh ?? null,
    tdWorstTiltDeg: s.touchdownWorst?.tiltDeg ?? null, tdContacts: s.touchdownWorst?.n ?? 0, maxNz: s.maxNzAir, minNz: s.minNzAir, maxLoadG: s.maxLoadG, peakPowerW,
    totalWh: s.totalWh,
    gustMaxM: s.gustHold?.maxM ?? null, gustRmsM: s.gustHold?.rmsM ?? null, gustAltMaxM: s.gustHold?.altMaxM ?? null,
    hoverSteady: s.hoverSteady, cruiseSteady: s.cruiseSteady,
    aborts: s.events.filter((e) => /abort/.test(e.type)).map((e) => `${e.type}@${e.t.toFixed(1)}${e.reason ? ':' + e.reason : ''}`),
    qcPeaks: s.qcPeaks || null,
    backSigmaW: s.backTurb ? s.backTurb.sigmaW : null, backTurbMarginDeg: s.backTurb ? s.backTurb.marginDeg : null,
  };
}

/**
 * Pass/fail evaluation of a run summary with the matrix criteria (same LIMITS and checks as the matrix itself).
 *   caseInfo: a CASES key ('calm', 'gust', …) or { mission?, steady?, transitionChecks? }:
 *     mission           mission type; default summary.missionType. 'transition-test' adds the transition checks (front/back
 *                       altitude loss and balloon, back-transition stall, cruise speed margin, no abort); 'hover-gust' the
 *                       gust-hold check (exactly as in the matrix).
 *     steady            true adds the steady hover / cruise limit-cycle checks (σP, RPM and servo ripple), as for calm/mismatch.
 *     transitionChecks  true applies the transition checks to another mission type (delivery, inspection, go-around, …), with the
 *                       WORST front / back phase of the run (the matrix's transition-test has one of each).
 * Returns { pass, failures: [{ name, value }], checks: [{ name, ok, value }] }.
 */
export function evaluateRun(summary, caseInfo = {}) {
  const cs0 = typeof caseInfo === 'string' ? CASES[caseInfo] : caseInfo;
  if (!cs0) throw new Error(`evaluateRun: unknown case '${caseInfo}'`);
  const cs = { ...cs0, mission: cs0.mission ?? summary.missionType };
  const rec = summaryRecord(summary);
  if (cs.transitionChecks && cs.mission !== 'transition-test') {
    const worst = (name, key) => {
      const v = (summary.phases || []).filter((p) => p.name === name && p[key] != null && Number.isFinite(p[key])).map((p) => p[key]);
      return v.length ? Math.max(...v) : null;
    };
    Object.assign(rec, {
      frontAltLoss: worst('front', 'altLoss'), frontAltGain: worst('front', 'altGain'), backAltLoss: worst('back', 'altLoss'), backAltGain: worst('back', 'altGain'),
      backStallLoad: worst('back', 'maxStallLoadAtVs'), frontWh: worst('front', 'energyWh'), backWh: worst('back', 'energyWh'),
    });
  }
  const list = checks(rec, cs);
  return { pass: list.every((c) => c.ok), failures: list.filter((c) => !c.ok).map((c) => ({ name: c.name, value: c.value })), checks: list };
}

function checks(r, cs) {
  const L = LIMITS, out = [];
  const add = (name, ok, value) => out.push({ name, ok: !!ok, value });
  const transition = cs.mission === 'transition-test' || (cs.transitionChecks && cs.mission !== 'hover-gust');
  add('finished', r.finished && !r.crashed, r.crashed ? `crash: ${r.crashReason}` : r.finished ? 'yes' : 'not finished');
  add('touchdown', r.tdWorstVz != null && r.tdWorstVz <= L.touchdownVz && r.tdWorstSpeed <= L.touchdownVz, r.tdWorstVz != null ? `vz ${r.tdWorstVz.toFixed(2)} |v| ${r.tdWorstSpeed.toFixed(2)} m/s` : null);
  add('touchdown-tilt', r.tdWorstTiltDeg != null && r.tdWorstTiltDeg <= L.touchdownTiltDeg, r.tdWorstTiltDeg);
  add('load', r.maxLoadG <= L.loadG && r.minNz >= -L.loadG, `${r.minNz?.toFixed(2)}..${r.maxNz?.toFixed(2)} g (|f| ${r.maxLoadG?.toFixed(2)} g)`);
  if (transition) {
    add('front-alt-loss', r.frontAltLoss != null && r.frontAltLoss < L.frontAltLoss, r.frontAltLoss);
    add('back-alt-loss', r.backAltLoss != null && r.backAltLoss < L.backAltLoss, r.backAltLoss);
    add('front-balloon', r.frontAltGain != null && r.frontAltGain < L.frontAltGain, r.frontAltGain);
    add('back-balloon', r.backAltGain != null && r.backAltGain < L.backAltGain, r.backAltGain);
    // back transition: no wing stall while the wing still carries the aircraft. Metric = max over V ≥ 1.1 V_s(ρ) of
    // (stalled fraction of the lift-carrying wing, local q·A-weighted incl. slipstream, Simulator._wingStallFraction)
    // × (share of the weight NOT carried by the rotors' vertical thrust). ≤ 0.25: with a post-stall lift loss of
    // ~40 % that bounds the stall-induced lift deficit to ~10 % W, which the rotors absorb. A fully stalled wing
    // while the rotors carry the weight (tailsitter / tilt-wing pitch-up, deliberate post-stall deceleration) is
    // not a stall in the flight-mechanics sense; the raw stalled fraction at V ≥ V_s is still reported in the tables.
    // 1.1 V_s = stall-warning margin: 1-g flight there needs C_L ≤ 0.83 C_L,max (attached flow).
    add('back-stall', r.backStallLoad != null && r.backStallLoad <= L.stallLoad, r.backStallLoad);
    add('speed-margin', r.speedMargin != null && r.speedMargin >= L.speedMargin, r.speedMargin);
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
  const worst = (p, key, sign = 1, cases = caseNames) => {
    const v = results.filter((r) => r.preset === p && cases.includes(r.case) && r[key] != null && Number.isFinite(r[key])).map((r) => r[key]);
    return v.length ? (sign > 0 ? Math.max(...v) : Math.min(...v)) : null;
  };
  const envCases = caseNames.filter((c) => CASES[c].group !== 'mismatch');
  const mmCases = caseNames.filter((c) => CASES[c].group === 'mismatch');
  // compact per-preset table (environment cases)
  const head = ['preset', ...envCases, 'hover W', 'cruise W', 'front Wh', 'back Wh', 'alt loss m (calm/worst)', 'balloon m (worst)', 'td |v| m/s (worst)', 'td tilt° (worst)', 'gust err m (90°/0°)', 'V/Vs min', 'max nz', 'peak kW'];
  const rows = ids.map((p) => {
    const calm = by(p, 'calm') || {};
    const gust = by(p, 'gust') || {};
    const gust0 = by(p, 'gust0') || {};
    return [
      p,
      ...envCases.map((c) => { const r = by(p, c); return r ? (r.pass ? 'PASS' : 'FAIL') : '·'; }),
      f(calm.hoverW), f(calm.cruiseW), f(calm.frontWh, 2), f(calm.backWh, 2),
      `${f(calm.frontAltLoss, 2)} / ${f(worst(p, 'frontAltLoss', 1, envCases), 2)}`, f(worst(p, 'backAltGain', 1, envCases), 2), f(worst(p, 'tdWorstSpeed', 1, envCases), 2),
      f(worst(p, 'tdWorstTiltDeg', 1, envCases), 1), `${f(gust.gustMaxM, 2)} / ${f(gust0.gustMaxM, 2)}`, f(worst(p, 'speedMargin', -1, envCases), 2),
      f(worst(p, 'maxNz', 1, envCases), 2), f(worst(p, 'peakPowerW', 1, envCases) / 1000, 2),
    ];
  });
  // model-mismatch table
  const mHead = ['preset', ...mmCases.map((c) => c.replace('mismatch-', '')), 'hover W (mass+15 %)', 'alt loss m (worst)', 'balloon m (worst)', 'td |v| m/s (worst)', 'td tilt° (worst)', 'σP max', 'rpm ripple max', 'servo ripple° max'];
  const mRows = mmCases.length ? ids.map((p) => {
    const rs = results.filter((r) => r.preset === p && mmCases.includes(r.case));
    const mx = (fn) => { const v = rs.map(fn).filter((x) => x != null && Number.isFinite(x)); return v.length ? Math.max(...v) : null; };
    const stMax = (k) => mx((r) => Math.max(r.hoverSteady ? r.hoverSteady[k] : -1, r.cruiseSteady ? r.cruiseSteady[k] : -1));
    return [
      p, ...mmCases.map((c) => { const r = by(p, c); return r ? (r.pass ? 'PASS' : 'FAIL') : '·'; }),
      f(by(p, 'mismatch-mass')?.hoverW), f(mx((r) => Math.max(r.frontAltLoss ?? 0, r.backAltLoss ?? 0)), 2), f(mx((r) => Math.max(r.frontAltGain ?? 0, r.backAltGain ?? 0)), 2),
      f(mx((r) => r.tdWorstSpeed), 2), f(mx((r) => r.tdWorstTiltDeg), 1), pct(stMax('powerStdFrac')), pct(stMax('rpmRipple')), f(stMax('servoRippleDeg'), 2),
    ];
  }) : [];
  // per-run details
  const dHead = ['preset', 'case', 'result', 'hover W', 'cruise W', 'front Wh', 'back Wh', 'front Δh − / +', 'back Δh − / +', 'AoA@V≥Vs front/back°', 'stall frac@V≥Vs front/back (back stall load @V≥1.1Vs)', 'V/Vs', 'td vz / |v| m/s, tilt°', 'gust m', 'nz', 'peak W', 'hover σP / rpm / servo', 'cruise σP / rpm / servo', 'failed checks'];
  const st = (s) => (s ? `${pct(s.powerStdFrac)} / ${pct(s.rpmRipple)} / ${s.servoRippleDeg.toFixed(2)}°` : '—');
  const dRows = results.map((r) => [
    r.preset, r.case, r.pass ? 'PASS' : 'FAIL', f(r.hoverW), f(r.cruiseW), f(r.frontWh, 2), f(r.backWh, 2),
    `${f(r.frontAltLoss, 2)} / ${f(r.frontAltGain, 2)}`, `${f(r.backAltLoss, 2)} / ${f(r.backAltGain, 2)}`, `${f(r.frontAlphaAtVs, 1)} / ${f(r.backAlphaAtVs, 1)}`, `${f(r.frontStallAtVs, 2)} / ${f(r.backStallAtVs, 2)} (${f(r.backStallLoad, 2)})`, f(r.speedMargin, 2),
    `${f(r.tdWorstVz, 2)} / ${f(r.tdWorstSpeed, 2)}, ${f(r.tdWorstTiltDeg, 1)}°`, f(r.gustMaxM, 2), `${f(r.minNz, 2)}..${f(r.maxNz, 2)}`, f(r.peakPowerW),
    st(r.hoverSteady), st(r.cruiseSteady),
    failed(r),
  ]);
  return { head, rows, mHead, mRows, dHead, dRows };
}

const failed = (r) => (r.checks || []).filter((c) => !c.ok).map((c) => `${c.name} (${typeof c.value === 'number' ? c.value.toFixed(3) : c.value})`).join('; ') || '';

/** Seed aggregation: per (preset, case) pass count over the seeds and worst values. */
function buildSeedTables(results, ids, caseNames, seeds) {
  const head = ['preset', ...caseNames.map((c) => c.replace('mismatch-', 'mm-'))];
  const rows = ids.map((p) => [p, ...caseNames.map((c) => {
    const rs = results.filter((r) => r.preset === p && r.case === c);
    const n = rs.filter((r) => r.pass).length;
    return rs.length ? (n === rs.length ? `${n}/${rs.length}` : `**${n}/${rs.length}**`) : '·';
  })]);
  const wHead = ['preset', 'case', 'pass', 'failed seeds (checks)', 'worst alt loss m', 'worst balloon m', 'worst td |v| m/s', 'worst td tilt°', 'worst gust m', 'min V/Vs', 'max back stall load@V≥1.1Vs'];
  const wRows = [];
  for (const p of ids) for (const c of caseNames) {
    const rs = results.filter((r) => r.preset === p && r.case === c);
    if (!rs.length) continue;
    const mx = (fn) => { const v = rs.map(fn).filter((x) => x != null && Number.isFinite(x)); return v.length ? Math.max(...v) : null; };
    const mn = (fn) => { const v = rs.map(fn).filter((x) => x != null && Number.isFinite(x)); return v.length ? Math.min(...v) : null; };
    wRows.push([
      p, c, `${rs.filter((r) => r.pass).length}/${rs.length}`,
      rs.filter((r) => !r.pass).map((r) => `s${r.seed}: ${failed(r)}`).join('<br>') || '',
      f(mx((r) => Math.max(r.frontAltLoss ?? -1, r.backAltLoss ?? -1)), 2), f(mx((r) => Math.max(r.frontAltGain ?? -1, r.backAltGain ?? -1)), 2),
      f(mx((r) => r.tdWorstSpeed), 2), f(mx((r) => r.tdWorstTiltDeg), 1), f(mx((r) => r.gustMaxM), 2), f(mn((r) => r.speedMargin), 2),
      f(mx((r) => r.backStallLoad), 2),
    ]);
  }
  return { head, rows, wHead, wRows };
}

function textTable(head, rows) {
  const w = head.map((h, i) => Math.max(h.length, ...rows.map((r) => String(r[i]).length)));
  const line = (r) => r.map((x, i) => String(x).padEnd(w[i])).join('  ');
  return [line(head), w.map((n) => '-'.repeat(n)).join('  '), ...rows.map(line)].join('\n');
}
const mdTable = (head, rows) => [`| ${head.join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.join(' | ')} |`)].join('\n');

const criteriaText = () =>
  `Pass criteria: mission finished without crash (ground contact once airborne outside the landing = crash); every landing contact ` +
  `(incl. bounces) with sink rate and total speed ≤ ${LIMITS.touchdownVz} m/s and thrust-axis tilt ≤ ${LIMITS.touchdownTiltDeg}°; airborne load factor within ±${LIMITS.loadG} g; ` +
  `front- and back-transition altitude loss < ${LIMITS.frontAltLoss} m and altitude gain (balloon) < ${LIMITS.backAltGain} m, no transition abort, no wing stall at speed in the back transition ` +
  `(max over V ≥ 1.1 V_s(ρ) of stalled fraction of the lift-carrying wing — local q·A-weighted incl. slipstream — × wing share of the weight (1 − rotor vertical thrust/W) ≤ ${LIMITS.stallLoad}), steady-cruise speed margin (min 0.5 s-filtered airspeed over the steady half of the cruise) ≥ ${LIMITS.speedMargin} V_s; ` +
  `gust hold max error < ${LIMITS.gustFailM} m (target ${LIMITS.gustTargetM} m); calm and mismatch runs: in the last 2 s of steady hover and steady cruise σ(P_bus) < ${100 * LIMITS.powerStdFrac}% of mean, ` +
  `high-pass rotor-speed ripple < ${100 * LIMITS.rpmRipple}% (no RPM bang-bang) and high-pass servo ripple < ${LIMITS.servoRippleDeg}°.`;

async function main() {
  const args = process.argv.slice(2);
  const flag = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : def; };
  const flagVals = new Set(); args.forEach((a, i) => { if (a.startsWith('--') && args[i + 1] && !args[i + 1].startsWith('--')) flagVals.add(i + 1); });
  const positional = args.filter((a, i) => !a.startsWith('--') && !flagVals.has(i));
  const which = positional[0] || 'all';
  const ids = which === 'all' ? PRESETS.map((p) => p.id) : which.split(',');
  const sensors = flag('sensors', process.env.SKY3_SENSORS || 'realistic');
  const caseArg = String(flag('cases', 'all'));
  const caseNames = caseArg === 'all' ? Object.keys(CASES) : caseArg === 'env' ? ENV_CASES : caseArg === 'mismatch' ? MISMATCH_CASES : caseArg.split(',').filter((c) => CASES[c]);
  const seedsArg = flag('seeds', null);
  const seeds = seedsArg && seedsArg !== true ? String(seedsArg).split(',').map(Number).filter(Number.isFinite) : [Number(flag('seed', 0)) || 0];
  const multi = seedsArg != null && seedsArg !== true;
  const jobs = [];
  for (const seed of seeds) for (const p of ids) for (const c of caseNames) jobs.push({ preset: p, case: c, sensors, seed });
  // ~5–10 s of wall time per run: spread over worker threads
  const nCpu = typeof os.availableParallelism === 'function' ? os.availableParallelism() : os.cpus().length;
  const nWorkers = Math.max(1, Math.min(Number(flag('workers', Math.min(nCpu, 8))), jobs.length));
  const t0 = Date.now();
  process.stderr.write(`validate: ${ids.length} preset(s) × ${caseNames.length} case(s) × ${seeds.length} seed(s) = ${jobs.length} runs, sensors '${sensors}', seeds ${seeds.join(',')}, ${nWorkers} worker(s)\n`);
  const results = await runAll(jobs, nWorkers);
  const wall = (Date.now() - t0) / 1000;
  const nFail = results.filter((r) => !r.pass).length;
  const date = new Date().toISOString().slice(0, 10);
  const outDir = path.resolve(ROOT, String(flag('out', 'docs/validation')));
  const write = !flag('no-write', false);

  if (multi) {
    const { head, rows, wHead, wRows } = buildSeedTables(results, ids, caseNames, seeds);
    console.log('\n' + textTable(head, rows.map((r) => r.map((x) => String(x).replace(/\*/g, '')))));
    console.log(`\n${results.length - nFail}/${results.length} runs passed over seeds ${seeds.join(',')} (${wall.toFixed(0)} s wall).`);
    for (const r of results.filter((x) => !x.pass)) console.log(`  s${r.seed} ${r.preset} ${r.case}: ${failed(r)}`);
    if (write) {
      fs.mkdirSync(outDir, { recursive: true });
      const md = [
        '# Robustness over turbulence / sensor-noise seeds',
        '',
        `Generated by \`node scripts/validate.js --seeds ${seeds.join(',')}\` on ${date}: ${results.length} closed-loop 6-DOF runs (${ids.length} presets × ${caseNames.length} cases × ${seeds.length} seeds), sensor profile \`${sensors}\`, ${wall.toFixed(0)} s wall. ` +
          'Seed offset K shifts every Dryden turbulence seed and the sensor-noise seed; K = 0 is the reference matrix (mission-matrix.md).',
        '',
        'Cases: ' + caseNames.map((c) => `**${c}** = ${CASES[c].label}`).join('; ') + '.',
        '',
        criteriaText(),
        '',
        '## Pass count per preset and case (passed seeds / seeds)',
        '',
        mdTable(head, rows),
        '',
        `**${results.length - nFail}/${results.length} runs passed.**`,
        '',
        '## Worst values over the seeds',
        '',
        mdTable(wHead, wRows),
        '',
      ].join('\n');
      fs.writeFileSync(path.join(outDir, 'robustness-seeds.md'), md);
      fs.writeFileSync(path.join(outDir, 'robustness-seeds.json'), JSON.stringify({ generated: new Date().toISOString(), sensors, seeds, limits: LIMITS, cases: CASES, results }, null, 1));
      console.log(`\nwrote ${path.relative(ROOT, path.join(outDir, 'robustness-seeds.md'))} and .json`);
    }
    process.exitCode = nFail ? 1 : 0;
    return;
  }

  const { head, rows, mHead, mRows, dHead, dRows } = buildTables(results, ids, caseNames);
  console.log('\n' + textTable(head, rows));
  if (mRows.length) console.log('\n' + textTable(mHead, mRows));
  console.log(`\n${results.length - nFail}/${results.length} runs passed (${wall.toFixed(0)} s wall).${nFail ? ' Failed runs:' : ''}`);
  for (const r of results.filter((x) => !x.pass)) console.log(`  ${r.preset} ${r.case}: ${(r.checks || []).filter((c) => !c.ok).map((c) => `${c.name}=${typeof c.value === 'number' ? c.value.toFixed(3) : c.value}`).join(', ')}`);

  if (write) {
    fs.mkdirSync(outDir, { recursive: true });
    const envRes = results.filter((r) => CASES[r.case].group !== 'mismatch');
    const mmRes = results.filter((r) => CASES[r.case].group === 'mismatch');
    const md = [
      '# Mission robustness matrix',
      '',
      `Generated by \`node scripts/validate.js\` on ${date} (${results.length} closed-loop 6-DOF runs, sensor profile \`${sensors}\`, seed offset ${seeds[0]}, ${wall.toFixed(0)} s wall).`,
      '',
      'Cases: ' + caseNames.map((c) => `**${c}** = ${CASES[c].label}`).join('; ') + '.',
      '',
      'Model-mismatch cases: the plant flies a perturbed vehicle while the controller keeps the nominal model (mass, inertia, ' +
        'rotor thrust model, CG/arms); mass and CG changes are made by moving/adding payload in the vehicle builder, so the inertia and CG move consistently.',
      '',
      criteriaText(),
      '',
      'Hover/cruise power = steady values (mean of the last 50 % of the first hover / of the cruise) from the calm run. ' +
        'Alt loss = front transition (calm / worst over the environment runs); balloon = worst back-transition altitude gain. V/Vs = steady-cruise speed margin (worst). nz = airborne body-z load factor (worst). Peak = bus power (worst).',
      '',
      '## Summary (environment cases)',
      '',
      mdTable(head, rows),
      '',
      `**${envRes.length - envRes.filter((r) => !r.pass).length}/${envRes.length} environment runs passed.**`,
      '',
      ...(mRows.length ? ['## Model mismatch (calm transition-test, nominal controller vs perturbed plant)', '', mdTable(mHead, mRows), '',
        `**${mmRes.length - mmRes.filter((r) => !r.pass).length}/${mmRes.length} mismatch runs passed.**`, ''] : []),
      `**Total ${results.length - nFail}/${results.length} runs passed.**`,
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
