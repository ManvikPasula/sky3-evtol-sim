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
//
// Result status (audit F29 / F02 / F10 / F22): besides the mission criteria every run is gated on the simulator's own
// integrity, solver, rotor-model-domain and operational-limit checks (src/sim/simulator.js resultChecks; thresholds and
// rationale in LIMITS below). Each record carries status = numerical-failure | solver-nonconvergence | invalid-model-domain |
// mission-fail | operational-limit-violation | pass (first that applies), reasons (every failed check with its category)
// and missionPass (the mission criteria alone, = the verdict before these gates). pass = (status === 'pass'). Tables tag the
// runs NUMERIC / SOLVER / DOMAIN / FAIL / LIMIT / PASS.
// Provenance: every .json / .md written carries git commit (+ dirty files), the code hash (sha256 of the static import
// closure of this script), node version, command line, physics dt, controller rate and the seeds.
//   --check            no runs: compare the code hash recorded in <out>/mission-matrix.json and robustness-seeds.json with the
//                      current code; exit 0 = fresh, 3 = stale or without provenance (lists the changed files).

import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { runMission, RESULT_LIMITS, resultChecks, resultStatus, scoreRun as scoreRunD, VRS_WAKE_REVS } from '../src/sim/simulator.js';
// D-G1 scoring helpers (pass / missionPass / limit violation / domain-only, verdicts robust to the DOMAIN runs) for the campaign
// and the trade study, which import this module
export { scoreRun, domainRobustVerdict, statusCounts } from '../src/sim/simulator.js';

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
  // Result-status gates = src/sim/simulator.js RESULT_LIMITS (one source of truth; the simulator's own summary.resultStatus
  // uses the same values). Fixed on 2026-12-23 BEFORE any gated result was inspected; each is a separate failure reason.
  // [numerical → numerical-failure] any non-finite state component / force / moment / rotor load / bus value; |‖q‖ − 1| >
  //   quatNormTol 1e-6 (RK4 + per-step renormalisation keeps it at ~1e-15); Ω < 0; a servo outside its travel by >
  //   servoRangeTolRad 1e-9 rad; charge stored above full by > chargeAboveFullFrac 1e-6 C_nom; pack temperature outside
  //   [packTempPhysMinC −100, packTempPhysMaxC 300] °C. Such a state is no solution of the model: nothing after it is a
  //   prediction, so the run stops there (crashReason 'numerical failure: …').
  // [solver → solver-nonconvergence] bus power-balance residual > busResidualRel 1e-6 of the load (the trim solve uses the
  //   same tolerance; the flown solve reaches ~1e-12, so more means an unconverged or bracket-limited solve); any thrust-
  //   weighted time (rotorSolverWs 0) on a BEMT table cell with a node whose annulus solve missed its tolerance.
  // [model-domain → invalid-model-domain] rotor validity exposure E = ∫ Σ_flagged |T_i| / (m g) dt (weight-seconds, control
  //   rate, rotorAero validity flags) above 1.0 s for: rotorOffTableWs (λc / μ outside the BEMT grid or blended to the stopped-
  //   blade model; a STOPPED rotor — tip speed < 10 % of its air speed — on the pure stopped-blade model is its designated model,
  //   a drag force, and is reported as rotorValidity.offTableStoppedBladeWs but not counted), rotorVrsWs (−2 < V_c / v_h < −0.25 with μ < 1.5 λh, both AVERAGED (window sums of V_c, V_ip and v_h) over the last 20 rotor revolutions, the wake build-up time scale of Stack et al. 2005 — D-G1b, simulator VRS_WAKE_REVS; the instantaneous exposure is a diagnostic: empirical vortex-ring induced-velocity curve instead
  //   of momentum theory), rotorNegThrustWs (windmill / turbine branch), rotorTipMachWs (tip Mach > tipMachMax 0.70:
  //   incompressible polars). 1.0 s: a 20 % thrust error carried by the full weight for 1 s is ≈ 1 m of height error
  //   (½ · 0.2 g · 1 s²), a third of the 3 m transition / balloon gates — beyond that the verdict is model-limited.
  // [operational-limit → operational-limit-violation]
  //   battOverCurrentS 10 s   longest CONTIGUOUS time with the cell current above its continuous rating or held at the enforced
  //                           current limit; 10 s = the usual datasheet pulse duration (no preset gives a pulse rating, so
  //                           the enforced limit IS the continuous rating; the battery model enforces it, this reports it)
  //   battVoltageFloorS 0     any time with a loaded cell at / below the absolute floor (2.5 V; the limiter holding the bus
  //                           there = over-discharge, cell damage, a real BMS disconnects)
  //   battCutoffS 1.0 s       longest contiguous time below the operating cutoff (3.0 V/cell): ESC / BMS low-voltage
  //                           failsafes debounce ≈ 0.5–2 s
  //   packTempMinC −40 / packTempMaxC 60 °C   pack temperature outside the cell discharge window (the limiter derates above 60)
  //   battBrownouts 0         any BMS brownout (load shed)
  //   servoOverloadS 0.1 s    cumulative time a tilt servo is back-driven by a hinge moment above its stall torque (gear /
  //                           clutch slip: the conversion angle is no longer the commanded one)
  ...RESULT_LIMITS,
};
// status tags of the tables (error = the run threw: no result)
const STATUS_TAG = { pass: 'PASS', 'mission-fail': 'FAIL', 'operational-limit-violation': 'LIMIT', 'invalid-model-domain': 'DOMAIN', 'solver-nonconvergence': 'SOLVER', 'numerical-failure': 'NUMERIC', error: 'ERROR' };
const tag = (r) => STATUS_TAG[r.status] || (r.pass ? 'PASS' : 'FAIL');
// D-G1 marker after the status tag: the tag shows only the FIRST applicable status, so a DOMAIN or FAIL tag can hide an
// operational-limit violation (which is never a pass), and "mission criteria pass" alone does not say whether the run is
// DOMAIN-only (scored on its mission criteria) or also broke a limit
const dg1Note = (r) => {
  if (r.pass || r.status === 'error') return '';
  const s = scoreRunD(r);
  if (!s) return '';
  const lim = s.limitViolation && r.status !== 'operational-limit-violation' ? ' + LIMIT' : '';
  return `${lim}${s.domainOnly ? ' (DOMAIN only: mission criteria pass)' : r.missionPass ? ' (mission criteria pass)' : ''}`;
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
  const v = verdict(rec.checks);
  Object.assign(rec, { pass: v.pass, status: v.status, missionPass: v.missionPass, reasons: v.reasons });
  return rec;
}

/** Verdict of a check list: status (first applicable of RESULT_STATUSES), pass = status 'pass', missionPass = mission checks only. */
function verdict(list) {
  const { status, reasons } = resultStatus(list);
  return {
    pass: status === 'pass', status, missionPass: list.every((c) => c.ok || (c.category || 'mission') !== 'mission'), reasons,
    failures: list.filter((c) => !c.ok).map((c) => ({ name: c.name, value: c.value, category: c.category || 'mission' })), checks: list,
  };
}

/** Matrix record fields of a run summary (src/sim/simulator.js Simulator.summary); alphaStallDeg is for the tables only. */
function summaryRecord(s, alphaStallDeg = null) {
  const peakPowerW = s.phases.length ? Math.max(...s.phases.map((p) => p.peakPowerW)) : null;
  const ps = s.extrema?.physicsStep ?? null, rv = s.rotorValidity, pv = s.provenance;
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
    // physics-step load factor (summary.extrema; the load check gates on the worse of these and the control-rate maxNz / minNz /
    // maxLoadG above) and the result-status inputs, in the structures src/sim/simulator.js resultChecks reads
    maxNzStep: ps?.maxNzAir ?? null, minNzStep: ps?.minNzAir ?? null, maxLoadGStep: ps?.maxLoadGAir ?? null,
    integrity: s.integrity ? { ok: s.integrity.ok, checkedSteps: s.integrity.checkedSteps, firstFailure: s.integrity.firstFailure } : null,
    battery: s.battery ? { maxPowerBalanceResidualRel: s.battery.maxPowerBalanceResidualRel ?? null, limitsOk: s.battery.limitsOk ?? null } : null,
    limitExposure: s.limitExposure ?? null,
    rotorValidity: rv ? { weightSeconds: rv.weightSeconds, offTableStoppedBladeWs: rv.offTableStoppedBladeWs ?? null, timeAnyS: rv.timeAnyS, domainWsByPhase: rv.domainWsByPhase, worstRotor: rv.worstRotor, maxTipMach: rv.maxTipMach, minVrsRatio: rv.minVrsRatio, vrsAveraged: rv.vrsAveraged ?? null, maxStallFrac: rv.maxStallFrac, maxRevFrac: rv.maxRevFrac, verified: rv.verified, mismatches: rv.mismatches } : null,
    extrema: s.extrema ? { physicsStep: ps, peakPackCurrentA: s.extrema.peakPackCurrentA, peakChargeCurrentA: s.extrema.peakChargeCurrentA, peakCellCurrentA: s.extrema.peakCellCurrentA, peakMotorCurrentA: s.extrema.peakMotorCurrentA, rotorNames: s.extrema.rotorNames } : null,
    servoLoads: (s.servoLoads || []).map((x) => ({ name: x.name, stallNm: x.stallNm, peakHingeNm: x.peakHingeNm, peakStaticNm: x.peakStaticNm, staticTorqueFrac: x.staticTorqueFrac, peakTorqueFrac: x.peakTorqueFrac, timeSaturatedS: x.timeSaturatedS, timeOverloadS: x.timeOverloadS, energyJ: x.energyJ })),
    numerics: pv ? { integrator: pv.integrator, dt: pv.dt, ctrlHz: pv.ctrlHz, logHz: pv.logHz, seed: pv.seed, windSeed: pv.windSeed } : null,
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
 *   opts.gates        'all' (default): mission criteria + the result-status gates (integrity, solver, rotor model domain,
 *                     operational limits; LIMITS); 'mission': the mission criteria only (the verdict before audit F29 — for
 *                     A/B comparisons with older results).
 * Returns { pass, status, missionPass, reasons: [{ status, category, name, value, limit }], failures: [{ name, value, category }],
 * checks: [{ name, ok, value, category, limit? }] }; pass = (status === 'pass'), missionPass = every mission check ok.
 */
export function evaluateRun(summary, caseInfo = {}, opts = {}) {
  const cs0 = typeof caseInfo === 'string' ? CASES[caseInfo] : caseInfo;
  if (!cs0) throw new Error(`evaluateRun: unknown case '${caseInfo}'`);
  const cs = { ...cs0, mission: cs0.mission ?? summary.missionType, gates: opts.gates ?? cs0.gates ?? 'all' };
  if (cs.gates !== 'all' && cs.gates !== 'mission') throw new Error(`evaluateRun: gates must be 'all' or 'mission' (got '${cs.gates}')`);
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
  return verdict(checks(rec, cs));
}

function checks(r, cs) {
  const L = LIMITS, out = [];
  const add = (name, ok, value) => out.push({ name, ok: !!ok, value, category: 'mission' });
  const transition = cs.mission === 'transition-test' || (cs.transitionChecks && cs.mission !== 'hover-gust');
  add('finished', r.finished && !r.crashed, r.crashed ? `crash: ${r.crashReason}` : r.finished ? 'yes' : 'not finished');
  add('touchdown', r.tdWorstVz != null && r.tdWorstVz <= L.touchdownVz && r.tdWorstSpeed <= L.touchdownVz, r.tdWorstVz != null ? `vz ${r.tdWorstVz.toFixed(2)} |v| ${r.tdWorstSpeed.toFixed(2)} m/s` : null);
  add('touchdown-tilt', r.tdWorstTiltDeg != null && r.tdWorstTiltDeg <= L.touchdownTiltDeg, r.tdWorstTiltDeg);
  // load factor: the worse of the control-rate and the physics-step extrema (a peak between two control ticks counts)
  const worse = (a, b, fn) => (b == null ? a : a == null ? b : fn(a, b));
  const maxLoadG = worse(r.maxLoadG, r.maxLoadGStep, Math.max), minNz = worse(r.minNz, r.minNzStep, Math.min);
  add('load', maxLoadG <= L.loadG && minNz >= -L.loadG, `${r.minNz?.toFixed(2)}..${r.maxNz?.toFixed(2)} g (|f| ${r.maxLoadG?.toFixed(2)} g)` +
    (r.maxLoadGStep != null ? `; physics step ${r.minNzStep?.toFixed(2)}..${r.maxNzStep?.toFixed(2)} g (|f| ${r.maxLoadGStep?.toFixed(2)} g)` : ''));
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
  // result-status gates (numerical / solver / model-domain / operational-limit; 'finished' is above)
  if (cs.gates !== 'mission') out.push(...resultChecks(r, L, { mission: false }));
  return out;
}

// ------------------------------------------------------------------------------------------------ provenance
// Code identity of generated results (also used by scripts/trade-study.js and scripts/campaign.js): the static import
// closure of the generating script(s) — every relative `import … from` / `export … from` / `import('…')` with a literal path,
// followed recursively — hashed file by file (path + content). Any edit to a file the result depends on changes the hash;
// files it does not import (UI, tests, other scripts) do not.
const IMPORT_RE = /\b(?:import|export)\s[^'";]*?\bfrom\s*['"](\.{1,2}\/[^'"]+)['"]|\bimport\s*['"](\.{1,2}\/[^'"]+)['"]|\bimport\(\s*['"](\.{1,2}\/[^'"]+)['"]\s*\)/g;
/** Repo-relative files of the static import closure of `entries` (repo-relative paths), sorted. */
export function codeClosure(entries = ['scripts/validate.js'], root = ROOT) {
  const seen = new Set(), stack = entries.map((e) => path.resolve(root, e));
  while (stack.length) {
    const file = stack.pop();
    if (seen.has(file) || !fs.existsSync(file)) continue;
    seen.add(file);
    for (const m of fs.readFileSync(file, 'utf8').matchAll(IMPORT_RE)) stack.push(path.resolve(path.dirname(file), m[1] || m[2] || m[3]));
  }
  return [...seen].map((x) => path.relative(root, x).split(path.sep).join('/')).sort();
}
/** { hash (sha256 hex over path + content of every closure file), files: { path: sha256-16 } }. */
export function codeHash(entries = ['scripts/validate.js'], root = ROOT) {
  const h = crypto.createHash('sha256'), files = {};
  for (const rel of codeClosure(entries, root)) {
    const buf = fs.readFileSync(path.join(root, rel));
    files[rel] = crypto.createHash('sha256').update(buf).digest('hex').slice(0, 16);
    h.update(rel).update('\0').update(buf).update('\0');
  }
  return { hash: h.digest('hex'), files };
}
/** git HEAD and the closure files that differ from it (null when git is unavailable). */
export function gitIdentity(files = null, root = ROOT) {
  const git = (...a) => execFileSync('git', ['-C', root, ...a], { encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'], timeout: 15000 }).trimEnd();
  try {
    const commit = git('rev-parse', 'HEAD').trim();
    const st = git('status', '--porcelain', ...(files ? ['--', ...files] : ['--untracked-files=no']));
    const dirtyFiles = st ? st.split('\n').map((l) => l.slice(3)) : [];
    return { commit, dirty: dirtyFiles.length > 0, dirtyFiles };
  } catch { return { commit: null, dirty: null, dirtyFiles: null }; }
}
const shq = (a) => (/^[\w@%+=:,./-]+$/.test(a) ? a : `'${a.replace(/'/g, `'\\''`)}'`);
/**
 * Provenance block of a generated result: { schema, generated, gitCommit, gitDirty, gitDirtyFiles (closure files that differ
 * from HEAD), codeHash, codeEntries, codeFiles, node, platform, command, ...extra } — extra = the run settings (physics dt,
 * controller rate, seeds, …). opts.entries = generating script(s) whose import closure is hashed.
 */
export function provenance(extra = {}, opts = {}) {
  const entries = opts.entries || ['scripts/validate.js'];
  const { hash, files } = codeHash(entries);
  const g = gitIdentity(Object.keys(files));
  return {
    schema: 'sky3-provenance/1', generated: new Date().toISOString(), gitCommit: g.commit, gitDirty: g.dirty, gitDirtyFiles: g.dirtyFiles,
    codeHash: hash, codeEntries: entries, codeFiles: files, node: process.version, platform: `${process.platform}-${process.arch}`,
    command: ['node', ...(process.argv[1] ? [path.relative(ROOT, process.argv[1])] : []), ...process.argv.slice(2)].map(shq).join(' '),
    ...extra,
  };
}
/** One markdown line naming the provenance (for report headers). */
export function provenanceLine(p) {
  if (!p) return 'Provenance: none recorded.';
  const dirty = p.gitDirty ? ` + uncommitted changes in ${p.gitDirtyFiles.length} of its files` : '';
  const run = ['dt', 'ctrlHz', 'seeds'].filter((k) => p[k] != null).map((k) => `${k} ${Array.isArray(p[k]) ? p[k].join(',') : p[k]}`).join(', ');
  return `Provenance: git ${p.gitCommit ? p.gitCommit.slice(0, 12) : 'unknown'}${dirty}, code hash ${p.codeHash.slice(0, 16)} (import closure of ${p.codeEntries.join(', ')}, ${Object.keys(p.codeFiles || {}).length} files), node ${p.node}${run ? `, ${run}` : ''}; command \`${p.command}\`.`;
}
/**
 * Stale-result check of a generated JSON file: compares its provenance.codeHash (top level or meta.provenance) with the code
 * now on disk. { file, ok, stale (null = unknown), reason, recorded, current, changed: [files added / removed / modified] }.
 */
export function checkStale(file, root = ROOT) {
  let j;
  try { j = JSON.parse(fs.readFileSync(file, 'utf8')); } catch (e) { return { file, ok: false, stale: null, reason: `unreadable (${e.code || e.message})`, changed: [] }; }
  const p = j.provenance || (j.meta && j.meta.provenance);
  if (!p || !p.codeHash) return { file, ok: false, stale: null, reason: 'no provenance recorded (generated before provenance existed): treat as stale', changed: [] };
  const cur = codeHash(p.codeEntries || ['scripts/validate.js'], root);
  const old = p.codeFiles || {};
  const changed = [...new Set([...Object.keys(old), ...Object.keys(cur.files)])].filter((k) => old[k] !== cur.files[k]).sort();
  const stale = cur.hash !== p.codeHash;
  return { file, ok: !stale, stale, reason: stale ? `code changed since generation (${changed.length} file(s))` : 'fresh', recorded: p.codeHash, current: cur.hash, generated: p.generated, gitCommit: p.gitCommit, changed };
}

// ------------------------------------------------------------------------------------------------ worker side
if (!isMainThread && workerData && workerData.validateWorker) {
  parentPort.on('message', (job) => {
    if (job === null) { process.exit(0); }
    let res;
    try { res = runCase(job.preset, job.case, job.sensors, job.seed || 0); } catch (e) { res = { preset: job.preset, case: job.case, error: String(e && e.stack || e), pass: false, status: 'error', missionPass: false, checks: [{ name: 'error', ok: false, value: String(e) }] }; }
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
  process.stderr.write(`  ${tag(r).padEnd(7)} ${r.preset.padEnd(16)} ${r.case.padEnd(8)} ${r.wallS != null ? r.wallS.toFixed(1) + ' s' : ''} ${fails.join(',')}\n`);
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
      ...envCases.map((c) => { const r = by(p, c); return r ? tag(r) : '·'; }),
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
      p, ...mmCases.map((c) => { const r = by(p, c); return r ? tag(r) : '·'; }),
      f(by(p, 'mismatch-mass')?.hoverW), f(mx((r) => Math.max(r.frontAltLoss ?? 0, r.backAltLoss ?? 0)), 2), f(mx((r) => Math.max(r.frontAltGain ?? 0, r.backAltGain ?? 0)), 2),
      f(mx((r) => r.tdWorstSpeed), 2), f(mx((r) => r.tdWorstTiltDeg), 1), pct(stMax('powerStdFrac')), pct(stMax('rpmRipple')), f(stMax('servoRippleDeg'), 2),
    ];
  }) : [];
  // per-run details
  const dHead = ['preset', 'case', 'result', 'hover W', 'cruise W', 'front Wh', 'back Wh', 'front Δh − / +', 'back Δh − / +', 'AoA@V≥Vs front/back°', 'stall frac@V≥Vs front/back (back stall load @V≥1.1Vs)', 'V/Vs', 'td vz / |v| m/s, tilt°', 'gust m', 'nz', 'peak W', 'hover σP / rpm / servo', 'cruise σP / rpm / servo', 'failed checks'];
  const st = (s) => (s ? `${pct(s.powerStdFrac)} / ${pct(s.rpmRipple)} / ${s.servoRippleDeg.toFixed(2)}°` : '—');
  const dRows = results.map((r) => [
    r.preset, r.case, `${tag(r)}${dg1Note(r)}`, f(r.hoverW), f(r.cruiseW), f(r.frontWh, 2), f(r.backWh, 2),
    `${f(r.frontAltLoss, 2)} / ${f(r.frontAltGain, 2)}`, `${f(r.backAltLoss, 2)} / ${f(r.backAltGain, 2)}`, `${f(r.frontAlphaAtVs, 1)} / ${f(r.backAlphaAtVs, 1)}`, `${f(r.frontStallAtVs, 2)} / ${f(r.backStallAtVs, 2)} (${f(r.backStallLoad, 2)})`, f(r.speedMargin, 2),
    `${f(r.tdWorstVz, 2)} / ${f(r.tdWorstSpeed, 2)}, ${f(r.tdWorstTiltDeg, 1)}°`, f(r.gustMaxM, 2), `${f(r.minNz, 2)}..${f(r.maxNz, 2)}`, f(r.peakPowerW),
    st(r.hoverSteady), st(r.cruiseSteady),
    failed(r),
  ]);
  return { head, rows, mHead, mRows, dHead, dRows, ...statusTable(results) };
}

/** Result status and limit exposure per run (the inputs of the result-status gates; src/sim/simulator.js summary). */
function statusTable(results) {
  const sHead = ['preset', 'case', 'status', 'reasons', 'integrity (steps)', 'bus residual', 'rotor exposure W·s off-table / VRS instantaneous (time-averaged, gated) / neg-T / tip-M (worst phase)', 'max tip M',
    'cell A peak / cont., over-cont. s (contig.)', 'min loaded cell V, < cutoff s (contig.)', 'pack °C', 'brownouts', 'servo hinge Nm peak / stall, overload s', 'physics-step nz, |f| g', 'max body rate °/s'];
  const sRows = results.map((r) => {
    const w = r.rotorValidity?.weightSeconds, ph = r.rotorValidity?.domainWsByPhase, e = r.limitExposure?.battery, sv = r.servoLoads || [], ps = r.extrema?.physicsStep;
    const worstPh = ph ? Object.entries(ph).sort((a, b) => b[1] - a[1])[0] : null;
    const sw = sv.length ? sv.reduce((a, x) => (x.peakHingeNm / x.stallNm > a.peakHingeNm / a.stallNm ? x : a)) : null;
    return [
      r.preset, r.case, tag(r) + dg1Note(r),
      (r.reasons || []).map((x) => `${x.name} ${typeof x.value === 'number' ? x.value.toPrecision(3) : x.value ?? ''}`).join('; ') || '—',
      r.integrity ? `${r.integrity.ok ? 'ok' : 'FAIL'} (${r.integrity.checkedSteps})` : '—',
      r.battery?.maxPowerBalanceResidualRel != null ? r.battery.maxPowerBalanceResidualRel.toExponential(1) : '—',
      w ? `${f(w.offTable, 2)} / ${f(w.vrs, 2)}${r.rotorValidity?.vrsAveraged ? ` (${f(r.rotorValidity.vrsAveraged.weightSeconds, 2)})` : ''} / ${f(w.negThrust, 2)} / ${f(w.tipMach, 2)}${worstPh && worstPh[1] > 0 ? ` (${worstPh[0]} ${f(worstPh[1], 2)})` : ''}` : '—',
      f(r.rotorValidity?.maxTipMach, 2),
      r.extrema && e ? `${f(r.extrema.peakCellCurrentA, 1)} / ${f(e.continuousCellA, 0)}, ${f(e.timeAboveContinuousS, 2)} (${f(e.overCurrentEpisodeMaxS, 2)})` : '—',
      e ? `${f(e.minLoadedCellV, 3)}, ${f(e.timeBelowCutoffS, 2)} (${f(e.cutoffEpisodeMaxS, 2)})` : '—',
      e ? `${f(e.packTempMinC, 1)}..${f(e.packTempMaxC, 1)}` : '—', e ? f(e.brownouts) : '—',
      sw ? `${f(sw.peakHingeNm, 2)} / ${f(sw.stallNm, 2)}, ${f(Math.max(...sv.map((x) => x.timeOverloadS)), 2)}` : '—',
      ps ? `${f(ps.minNzAir, 2)}..${f(ps.maxNzAir, 2)}, ${f(ps.maxLoadGAir, 2)}` : '—', f(ps?.maxBodyRateDegS, 0),
    ];
  });
  return { sHead, sRows };
}

/** Counts of each status over a result list ('PASS 3, DOMAIN 2, …') and of the mission-criteria passes. */
function statusCounts(results) {
  const c = {};
  for (const r of results) c[tag(r)] = (c[tag(r)] || 0) + 1;
  const order = ['PASS', 'LIMIT', 'FAIL', 'DOMAIN', 'SOLVER', 'NUMERIC', 'ERROR'];
  const sc = results.map((r) => (r.status === 'error' ? null : scoreRunD(r)));
  const nDom = sc.filter((s) => s && s.domainOnly).length, nLim = sc.filter((s) => s && s.limitViolation).length;
  const nPass = results.filter((r) => r.pass).length;
  return `${order.filter((k) => c[k]).map((k) => `${k} ${c[k]}`).join(', ')}; mission criteria passed ${results.filter((r) => r.missionPass ?? r.pass).length}/${results.length}; ` +
    `D-G1: ${nPass}/${results.length} pass with DOMAIN-only runs counted as fails, ${nPass + nDom}/${results.length} with them counted as passes (${nDom} DOMAIN-only), ${nLim} with an operational-limit or load-factor violation`;
}
/** D-G1 pass count of a run list: strict (DOMAIN-only = fail) and with the DOMAIN-only runs (mission criteria pass, no limit) as passes. */
const passBothWays = (rs) => {
  const strict = rs.filter((r) => r.pass).length;
  return { strict, withDomain: strict + rs.filter((r) => r.status !== 'error' && scoreRunD(r)?.domainOnly).length };
};
const vrsAvgWs = (r) => r.rotorValidity?.vrsAveraged?.weightSeconds ?? null;

const failed = (r) => (r.checks || []).filter((c) => !c.ok).map((c) => `${c.name} (${typeof c.value === 'number' ? c.value.toFixed(3) : c.value})`).join('; ') || '';

/** Seed aggregation: per (preset, case) pass count over the seeds and worst values. */
function buildSeedTables(results, ids, caseNames, seeds) {
  const head = ['preset', ...caseNames.map((c) => c.replace('mismatch-', 'mm-'))];
  const rows = ids.map((p) => [p, ...caseNames.map((c) => {
    const rs = results.filter((r) => r.preset === p && r.case === c);
    const { strict: n, withDomain: nd } = passBothWays(rs);
    // D-G1: strict count (DOMAIN-only runs = fail); in brackets the count with the DOMAIN-only runs as passes, when it differs
    const cell = `${n}/${rs.length}${nd !== n ? ` (${nd})` : ''}`;
    return rs.length ? (n === rs.length ? cell : `**${cell}**`) : '·';
  })]);
  const wHead = ['preset', 'case', 'pass', 'pass incl. DOMAIN-only', 'mission criteria pass', 'status', 'failed seeds (checks)', 'worst alt loss m', 'worst balloon m', 'worst td |v| m/s', 'worst td tilt°', 'worst gust m', 'min V/Vs', 'max back stall load@V≥1.1Vs', 'max VRS W·s time-avg (gated) / instantaneous'];
  const wRows = [];
  for (const p of ids) for (const c of caseNames) {
    const rs = results.filter((r) => r.preset === p && r.case === c);
    if (!rs.length) continue;
    const mx = (fn) => { const v = rs.map(fn).filter((x) => x != null && Number.isFinite(x)); return v.length ? Math.max(...v) : null; };
    const mn = (fn) => { const v = rs.map(fn).filter((x) => x != null && Number.isFinite(x)); return v.length ? Math.min(...v) : null; };
    wRows.push([
      p, c, `${rs.filter((r) => r.pass).length}/${rs.length}`, `${passBothWays(rs).withDomain}/${rs.length}`, `${rs.filter((r) => r.missionPass ?? r.pass).length}/${rs.length}`, statusCounts(rs).split(';')[0],
      rs.filter((r) => !r.pass).map((r) => `s${r.seed}: ${failed(r)}`).join('<br>') || '',
      // altitude loss / balloon are not applicable to the hover-gust cases (— there)
      f(mx((r) => (r.frontAltLoss == null && r.backAltLoss == null ? null : Math.max(r.frontAltLoss ?? -1, r.backAltLoss ?? -1))), 2),
      f(mx((r) => (r.frontAltGain == null && r.backAltGain == null ? null : Math.max(r.frontAltGain ?? -1, r.backAltGain ?? -1))), 2),
      f(mx((r) => r.tdWorstSpeed), 2), f(mx((r) => r.tdWorstTiltDeg), 1), f(mx((r) => r.gustMaxM), 2), f(mn((r) => r.speedMargin), 2),
      f(mx((r) => r.backStallLoad), 2), `${f(mx(vrsAvgWs), 2)} / ${f(mx((r) => r.rotorValidity?.weightSeconds?.vrs ?? null), 2)}`,
    ]);
  }
  return { head, rows, wHead, wRows };
}

function textTable(head, rows) {
  const w = head.map((h, i) => Math.max(h.length, ...rows.map((r) => String(r[i]).length)));
  const line = (r) => r.map((x, i) => String(x).padEnd(w[i])).join('  ');
  return [line(head), w.map((n) => '-'.repeat(n)).join('  '), ...rows.map(line)].join('\n');
}
// cells are escaped: a literal '|' (e.g. the '|v|' of the touchdown-speed headers) would otherwise split a markdown cell
const mdCell = (x) => String(x).replace(/\|/g, '\\|');
const mdTable = (head, rows) => [`| ${head.map(mdCell).join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.map(mdCell).join(' | ')} |`)].join('\n');

const criteriaText = () =>
  `Pass criteria: mission finished without crash (ground contact once airborne outside the landing = crash); every landing contact ` +
  `(incl. bounces) with sink rate and total speed ≤ ${LIMITS.touchdownVz} m/s and thrust-axis tilt ≤ ${LIMITS.touchdownTiltDeg}°; airborne load factor within ±${LIMITS.loadG} g; ` +
  `front- and back-transition altitude loss < ${LIMITS.frontAltLoss} m and altitude gain (balloon) < ${LIMITS.backAltGain} m, no transition abort, no wing stall at speed in the back transition ` +
  `(max over V ≥ 1.1 V_s(ρ) of stalled fraction of the lift-carrying wing — local q·A-weighted incl. slipstream — × wing share of the weight (1 − rotor vertical thrust/W) ≤ ${LIMITS.stallLoad}), steady-cruise speed margin (min 0.5 s-filtered airspeed over the steady half of the cruise) ≥ ${LIMITS.speedMargin} V_s; ` +
  `gust hold max error < ${LIMITS.gustFailM} m (target ${LIMITS.gustTargetM} m); calm and mismatch runs: in the last 2 s of steady hover and steady cruise σ(P_bus) < ${100 * LIMITS.powerStdFrac}% of mean, ` +
  `high-pass rotor-speed ripple < ${100 * LIMITS.rpmRipple}% (no RPM bang-bang) and high-pass servo ripple < ${LIMITS.servoRippleDeg}°.`;

const statusText = () =>
  `Result status (first that applies): NUMERIC = numerical failure (non-finite or invariant-breaking state / force / bus value; the run stops at the last finite state), ` +
  `SOLVER = solver non-convergence (bus power-balance residual > ${LIMITS.busResidualRel} of the load, or BEMT nodes that missed their tolerance used under load), ` +
  `DOMAIN = invalid rotor-model domain (> ${LIMITS.rotorVrsWs} weight-second off the BEMT table (stopped rotors on the stopped-blade model excluded), in the vortex-ring band ` +
  `(−2 < V_c/v_h < −0.25 with μ < 1.5 λ_h, the ratios averaged over the last ${VRS_WAKE_REVS} rotor revolutions — the wake build-up time scale, D-G1b; the status table lists the instantaneous exposure, a diagnostic, with the gated time-averaged one in brackets), on the negative-thrust branch or above tip Mach ${LIMITS.tipMachMax}), ` +
  `FAIL = a mission criterion failed, LIMIT = operational-limit violation (cell current above its continuous rating for > ${LIMITS.battOverCurrentS} s contiguous, any time at the ${'absolute'} cell-voltage floor, ` +
  `> ${LIMITS.battCutoffS} s contiguous below the operating cutoff, pack outside ${LIMITS.packTempMinC}..${LIMITS.packTempMaxC} °C, a BMS brownout, a tilt servo back-driven > ${LIMITS.servoOverloadS} s, ` +
  `any time (> ${LIMITS.propStrikeS} s) with a tilt servo beyond its prop-strike angle — rotor disc within 10 mm of the airframe), PASS = none. ` +
  'The tag shows the first status that applies; "+ LIMIT" marks a run that also broke an operational limit. NUMERIC / SOLVER results are not valid predictions. ' +
  'Scoring (lead decision D-G1): a run with an operational-limit or load-factor violation is not a pass; a DOMAIN-only run ("DOMAIN only: mission criteria pass" = mission criteria pass, no limit broken) ' +
  'is scored on its mission criteria and every pass count is reported with the DOMAIN-only runs counted both as fails and as passes. Thresholds and rationale: scripts/validate.js LIMITS.';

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
  if (flag('check', false)) {
    // stale-result detection only (no runs): exit 0 = every file fresh, 3 = a file is stale, has no provenance or is missing
    const dir = path.resolve(ROOT, String(flag('out', 'docs/validation')));
    let bad = 0;
    for (const name of ['mission-matrix.json', 'robustness-seeds.json']) {
      const c = checkStale(path.join(dir, name));
      if (!c.ok) bad++;
      console.log(`${c.ok ? 'FRESH' : 'STALE'}  ${path.relative(ROOT, c.file)}: ${c.reason}${c.gitCommit ? ` (generated ${c.generated} at git ${String(c.gitCommit).slice(0, 12)})` : ''}`);
      if (c.changed && c.changed.length) console.log(`       changed: ${c.changed.join(', ')}`);
    }
    process.exitCode = bad ? 3 : 0;
    return;
  }
  const jobs = [];
  for (const seed of seeds) for (const p of ids) for (const c of caseNames) jobs.push({ preset: p, case: c, sensors, seed });
  // ~5–10 s of wall time per run: spread over worker threads
  const nCpu = typeof os.availableParallelism === 'function' ? os.availableParallelism() : os.cpus().length;
  const nWorkers = Math.max(1, Math.min(Number(flag('workers', Math.min(nCpu, 8))), jobs.length));
  const t0 = Date.now();
  process.stderr.write(`validate: ${ids.length} preset(s) × ${caseNames.length} case(s) × ${seeds.length} seed(s) = ${jobs.length} runs, sensors '${sensors}', seeds ${seeds.join(',')}, ${nWorkers} worker(s)\n`);
  // the workers load the code when they start, the provenance below hashes it when the runs are done: an edit in between
  // would record a hash of code that did not produce the results, so the start hash is kept and compared
  const hashAtStart = codeHash().hash;
  const results = await runAll(jobs, nWorkers);
  const wall = (Date.now() - t0) / 1000;
  const nFail = results.filter((r) => !r.pass).length;
  const date = new Date().toISOString().slice(0, 10);
  const outDir = path.resolve(ROOT, String(flag('out', 'docs/validation')));
  const write = !flag('no-write', false);
  const uniq = (fn) => [...new Set(results.map((r) => r.numerics && fn(r.numerics)).filter((x) => x != null))];
  const prov = provenance({
    dt: uniq((n) => n.dt).join(',') || null, ctrlHz: uniq((n) => n.ctrlHz).join(',') || null, integrator: uniq((n) => n.integrator).join(',') || null,
    seeds, sensors, presets: ids, cases: caseNames,
    caseSeeds: Object.fromEntries(caseNames.map((c) => [c, { windSeed: CASES[c].env.wind.seed ?? null, sensorSeed: 1, offsetBy: 'seed offset K' }])),
  });
  if (prov.codeHash !== hashAtStart) {
    Object.assign(prov, { codeHashAtStart: hashAtStart, codeChangedDuringRun: true });
    process.stderr.write(`validate: WARNING the code changed during the run (hash ${hashAtStart.slice(0, 16)} at start, ${prov.codeHash.slice(0, 16)} now): the results are not reproducible from the recorded hash\n`);
  }

  if (multi) {
    const { head, rows, wHead, wRows } = buildSeedTables(results, ids, caseNames, seeds);
    console.log('\n' + textTable(head, rows.map((r) => r.map((x) => String(x).replace(/\*/g, '')))));
    console.log(`\n${results.length - nFail}/${results.length} runs passed over seeds ${seeds.join(',')} (${statusCounts(results)}; ${wall.toFixed(0)} s wall).`);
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
        statusText(),
        '',
        '## Pass count per preset and case (passed seeds / seeds)',
        '',
        'Strict D-G1 count (status PASS); in brackets, when different, the count with the DOMAIN-only runs (mission criteria pass, no limit broken) counted as passes. Bold = not every seed passed.',
        '',
        mdTable(head, rows),
        '',
        `**${results.length - nFail}/${results.length} runs passed** (${statusCounts(results)}).`,
        '',
        provenanceLine(prov),
        '',
        '## Worst values over the seeds',
        '',
        mdTable(wHead, wRows),
        '',
      ].join('\n');
      fs.writeFileSync(path.join(outDir, 'robustness-seeds.md'), md);
      fs.writeFileSync(path.join(outDir, 'robustness-seeds.json'), JSON.stringify({ generated: new Date().toISOString(), provenance: prov, sensors, seeds, limits: LIMITS, cases: CASES, results }, null, 1));
      console.log(`\nwrote ${path.relative(ROOT, path.join(outDir, 'robustness-seeds.md'))} and .json`);
    }
    process.exitCode = nFail ? 1 : 0;
    return;
  }

  const { head, rows, mHead, mRows, dHead, dRows, sHead, sRows } = buildTables(results, ids, caseNames);
  console.log('\n' + textTable(head, rows));
  if (mRows.length) console.log('\n' + textTable(mHead, mRows));
  console.log(`\n${results.length - nFail}/${results.length} runs passed (${statusCounts(results)}; ${wall.toFixed(0)} s wall).${nFail ? ' Failed runs:' : ''}`);
  for (const r of results.filter((x) => !x.pass)) console.log(`  ${tag(r)} ${r.preset} ${r.case}: ${(r.checks || []).filter((c) => !c.ok).map((c) => `${c.name}=${typeof c.value === 'number' ? c.value.toFixed(3) : c.value}`).join(', ')}`);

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
      statusText(),
      '',
      provenanceLine(prov),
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
      `**Total ${results.length - nFail}/${results.length} runs passed** (${statusCounts(results)}).`,
      '',
      '## All runs',
      '',
      mdTable(dHead, dRows),
      '',
      '## Result status and limit exposure',
      '',
      'Inputs of the result-status gates (src/sim/simulator.js summary: integrity, solver, rotorValidity, limitExposure, servoLoads, extrema). ' +
        'Rotor exposure in weight-seconds ∫ Σ_flagged |T_i| / (m g) dt (control rate), worst flight phase of the domain flags in brackets; cell current peak at RK4-stage resolution; ' +
        'over-continuous and below-cutoff times are totals, the gated contiguous episode in brackets; physics-step load factor from the step-mean specific force of every 2 ms step (airborne).',
      '',
      mdTable(sHead, sRows),
      '',
    ].join('\n');
    fs.writeFileSync(path.join(outDir, 'mission-matrix.md'), md);
    fs.writeFileSync(path.join(outDir, 'mission-matrix.json'), JSON.stringify({ generated: new Date().toISOString(), provenance: prov, sensors, limits: LIMITS, cases: CASES, results }, null, 1));
    console.log(`\nwrote ${path.relative(ROOT, path.join(outDir, 'mission-matrix.md'))} and .json`);
  }
  process.exitCode = nFail ? 1 : 0;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((e) => { console.error(e); process.exit(2); });
}
