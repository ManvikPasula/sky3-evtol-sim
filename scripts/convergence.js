// Whole-system numerical verification (audit docs/PHYSICS_AUDIT.md F04, F10, F29 reproducibility). Measurement only: the
// resolution overrides below are temporary (inside this process); nothing in src/ is changed by running it.
//
//   node scripts/convergence.js [--sections step,res,seeds,contact,rotor,repro] [--designs tilt-2p2,quadplane,tailsitter-quad]
//        [--cases calm,turb,gust,land] [--dts 4,2,1,0.5] [--variants table2,bemt2,strips2,perturb] [--workers 2]
//        [--no-align] [--out docs/verification] [--no-write] [--json FILE]
//
// SECTIONS
//   step    Matched-input missions at physics steps dt = 4 / 2 (default) / 1 / 0.5 ms with the controller held at 250 Hz
//           (ctrlEvery 1 / 2 / 4 / 8), for every design × case. The turbulence is one function of time for every dt
//           (src/core/wind.js fixed-clock knots; gusts at the step midpoint); the sensor noise is re-seeded per CONTROLLER
//           TICK from (seed, tick index) so that a state-dependent number of draws in one tick (rotor-RPM noise is drawn
//           only for turning rotors) cannot shift the stream for the rest of the mission (--no-align: the simulator's own
//           continuous stream). Every metric is reported as the difference against the 0.5 ms run, with tolerances fixed
//           in METRICS before running. Extrema are sampled at EVERY PHYSICS STEP: at the step start with the command
//           applied over the step, and at the left limit before each controller tick (see flyRun), not at the 250 Hz
//           controller / log rate; the simulator's own RK4-stage electrical extrema (summary.battery) are reported too.
//   res     At the default dt: rotor tables with the λc/μ grid density ×2 ('table2'), blade-element quadrature ×2 (16 → 32
//           radial, 12 → 24 half-azimuth stations, 'bemt2'), wing / tail strips ×2 ('strips2'; 'strips3', 'strips4' on
//           request), and the conditioning probe 'perturb' (ambient temperature +1 µK).
//   seeds   Five turbulence realisations per turbulent case at 2 ms: the seed-to-seed scatter that the numerical error has to
//           be compared with, and the paired design differences.
//   contact The plant alone dropped onto the gear (motors off) at 4 … 0.125 ms: contact integration error in isolation.
//   rotor   F10: solver diagnostics of every rotor table of every preset (nodes missing BEMT_TOL, unbracketed annuli,
//           fallback convergence), table vs direct BEMT solves, root uniqueness from several initial guesses, and two
//           table resolutions.
//   repro   F04/F29: a fresh Simulator vs the same instance after reset(), and inline vs 1 vs 2 worker threads.
//
// Sections not run are kept from the previous convergence.json (each with its own provenance line). The provenance
// records the commit, a hash of src/ + this script at start and end (a change during the run is flagged), Node, seeds.
// Output: docs/verification/convergence.json (raw results + provenance) and the generated part of convergence.md
// (between the GENERATED markers; the hand-written text around them is kept).
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { execSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator } from '../src/sim/simulator.js';
import { createRng } from '../src/core/rng.js';
import * as ROTOR from '../src/physics/rotor.js';
import { createPhysics } from '../src/physics/model.js';
import { createBattery } from '../src/physics/battery.js';
import { qFromEuler, qFromAxisAngle, qMul } from '../src/core/math.js';
import crypto from 'node:crypto';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);

export const CTRL_DT = 0.004;             // controller period held fixed (250 Hz)
export const SECTIONS = ['step', 'res', 'seeds', 'contact', 'rotor', 'repro'];
export const SIM_SEED = 1;                // simulator seed (validate.js seed 0)
const MISSION_SENSORS = { airspeedScaleSigma: 0 };   // = src/analysis/tradestudy.js MISSION_SENSORS (energy flights)
const DESIGNS = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
const WIND = 6.5;
const tm = (m) => ({ cruiseSpeed: m.control?.cruiseSpeed, cruiseTime: 30 });

export const CASES = {
  calm: {
    label: 'calm transition-test (30 s cruise, mission sensors)', mission: 'transition-test', sensors: MISSION_SENSORS, opts: tm, maxTime: 300,
    env: { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } },
  },
  turb: {
    label: 'transition-test in 6.5 m/s from 180° + Dryden (W20 = 6.5 m/s, seed 13), mission sensors', mission: 'transition-test',
    sensors: MISSION_SENSORS, opts: tm, maxTime: 300,
    env: { tempC: 15, wind: { meanSpeed: WIND, meanDirDeg: 180, turbulence: 'auto', gusts: [], seed: 13 } },
  },
  gust: {
    label: 'hover-gust: 40 s hold in 6.5 m/s from 90° + Dryden + 3.5 m/s 1-cos gust (validate.js "gust"), realistic sensors',
    mission: 'hover-gust', sensors: 'realistic', opts: () => ({ hoverTime: 40 }), maxTime: 150,
    env: { tempC: 15, wind: { meanSpeed: WIND, meanDirDeg: 90, turbulence: 'auto', gusts: [{ tStart: 25, duration: 3, amplitude: 3.5, dirDeg: 90 }], seed: 3 } },
  },
  land: {
    label: 'contact-heavy: 4 m hop (take-off, 3 s hover, landing) in 6.5 m/s crosswind + Dryden, then 3 s on the gear, realistic sensors',
    mission: 'hover-endurance', sensors: 'realistic', opts: () => ({ takeoffAlt: 4, hoverTime: 3 }), maxTime: 120, settleS: 3,
    env: { tempC: 15, wind: { meanSpeed: WIND, meanDirDeg: 90, turbulence: 'auto', gusts: [], seed: 31 } },
  },
};

// Tolerances fixed BEFORE running (|x(dt) − x(0.5 ms)| ≤ max(abs, rel·|x(0.5 ms)|)). Mission energy: the audit's design-
// ranking target (≤ 0.25 % for close candidates). The others are set well below the margins they feed (pass criteria of
// scripts/validate.js: alt loss 3 m, touchdown 1.5 m/s / 15°, gust hold 4 m, nz 2.5) and below the design gaps discussed.
export const METRICS = [
  { key: 'energyWh', label: 'mission energy', unit: 'Wh', rel: 0.0025, d: 3 },
  { key: 'minVbus', label: 'min bus voltage (physics rate)', unit: 'V', abs: 0.05, d: 3 },
  { key: 'maxIbatt', label: 'peak battery current (physics rate)', unit: 'A', rel: 0.02, d: 2 },
  // the simulator's own electrical extrema (summary.battery, every RK4 stage; physics/model.js battStats)
  { key: 'battMinV', label: 'min loaded pack voltage (summary.battery, RK4 stages)', unit: 'V', abs: 0.05, d: 3 },
  { key: 'battPeakA', label: 'peak pack current (summary.battery, RK4 stages)', unit: 'A', rel: 0.02, d: 2 },
  { key: 'maxRpm', label: 'max rotor speed (physics rate)', unit: 'rpm', rel: 0.005, d: 0 },
  { key: 'maxRateDeg', label: 'peak body rate max|p,q,r| (physics rate)', unit: '°/s', abs: 5, rel: 0.05, d: 1 },
  { key: 'maxLoadG', label: 'peak airborne load |f|/g (physics rate)', unit: 'g', abs: 0.05, d: 3 },
  { key: 'frontAltLoss', label: 'front transition altitude loss', unit: 'm', abs: 0.1, d: 3 },
  { key: 'frontAltGain', label: 'front transition altitude gain', unit: 'm', abs: 0.1, d: 3 },
  { key: 'backAltLoss', label: 'back transition altitude loss', unit: 'm', abs: 0.1, d: 3 },
  { key: 'backAltGain', label: 'back transition altitude gain', unit: 'm', abs: 0.1, d: 3 },
  { key: 'tdSpeed', label: 'touchdown speed |v| (first contact, physics rate)', unit: 'm/s', abs: 0.05, d: 3 },
  { key: 'tdTiltDeg', label: 'touchdown tilt (first contact)', unit: '°', abs: 0.5, d: 2 },
  { key: 'peakGearN', label: 'peak gear normal force after touchdown', unit: 'N', rel: 0.05, d: 1 },
  { key: 'slideM', label: 'ground slide after touchdown', unit: 'm', abs: 0.05, d: 3 },
  { key: 'gustMaxM', label: 'gust-hold max error', unit: 'm', abs: 0.1, d: 3 },
  { key: 'hoverW', label: 'steady hover power', unit: 'W', rel: 0.005, d: 1 },
  { key: 'cruiseW', label: 'steady cruise power', unit: 'W', rel: 0.005, d: 1 },
  // controller-rate values (Simulator.summary(), 250 Hz sampling) for comparison with the physics-rate extrema
  { key: 'ctrlMaxLoadG', label: 'peak airborne load (summary, 250 Hz)', unit: 'g', abs: 0.05, d: 3, info: true },
  { key: 'ctrlTdSpeed', label: 'touchdown speed (summary, 250 Hz)', unit: 'm/s', abs: 0.05, d: 3, info: true },
];
const TOL = Object.fromEntries(METRICS.map((m) => [m.key, m]));
const tolOf = (m, ref) => Math.max(m.abs ?? 0, (m.rel ?? 0) * Math.abs(ref ?? 0));

// --------------------------------------------------------------------------------------------- variants (resolution)
const refine = (g) => { const a = Array.from(g), o = []; for (let i = 0; i < a.length; i++) { o.push(a[i]); if (i + 1 < a.length) o.push(+(0.5 * (a[i] + a[i + 1])).toFixed(9)); } return o; };
export const VARIANTS = {
  base: { label: 'default resolution' },
  table2: { label: 'rotor table grid ×2 (λc and μ midpoints)' },
  bemt2: { label: 'BEMT quadrature ×2 (32 radial × 24 half-azimuth stations)' },
  strips2: { label: 'wing / rear wing / tail strips ×2' },
  strips4: { label: 'wing / rear wing / tail strips ×4 (optional, --variants)' },
  seed: { label: 'default resolution, other turbulence seed (seeds section)' },
  perturb: { label: 'default dt and resolution, ambient temperature +1 µK (ρ −3.5·10⁻⁹ relative): conditioning probe' },
};
// Conditioning probe: a persistent parametric perturbation far below any modelling or numerical error. When an output
// changes under it by as much as under a dt change, that output is set by discrete events (mode switches, land detection,
// saturation) at a controller tick, not by the integration error, and its dt difference is not a truncation error.
export const PERTURB_TEMP_K = 1e-6;
export const SEEDS_N = 5;   // turbulence realisations per case in the 'seeds' section (case seed … case seed + 4)
function variantModel(design, variant) {
  const params = JSON.parse(JSON.stringify(getPreset(design)));
  const sm = /^strips(\d+)$/.exec(variant);
  if (sm) {
    const f = +sm[1];
    for (const k of ['wing', 'rearWing']) if (params[k]) params[k].strips = f * (params[k].strips ?? 10);
    params.tail = { ...(params.tail || {}), strips: f * ((params.tail && params.tail.strips) ?? 4) };
  }
  const model = buildVehicle(params);
  if (variant === 'table2' || variant === 'bemt2') {
    if (typeof ROTOR.defaultLamGrid !== 'function') throw new Error('rotor.js has no defaultLamGrid (old source tree)');
    const o = variant === 'table2' ? { lam: refine(ROTOR.defaultLamGrid()), mu: refine(ROTOR.defaultMuGrid()) } : { nr: 2 * ROTOR.NR_DEFAULT, npsi: 2 * ROTOR.NPSI_HALF_DEFAULT };
    for (const r of model.rotors) r.table = ROTOR.buildRotorTable(r, o);
  }
  return model;
}

// --------------------------------------------------------------------------------------------- one flight
const tickSeed = (seed, k) => {
  let h = (Math.imul(seed + 0x9e3779b9, 0x85ebca6b) ^ Math.imul(k + 1, 0xc2b2ae35)) >>> 0;
  h = Math.imul(h ^ (h >>> 16), 0x7feb352d) >>> 0;
  return (h ^ (h >>> 15)) >>> 0 || 1;
};
const DEG = 180 / Math.PI;

/** Fly one (design, case, dt, variant); every extremum sampled at every physics step. */
export function flyRun(job) {
  const cs = CASES[job.case];
  const model = variantModel(job.design, job.variant || 'base');
  const dt = job.dt, ctrlEvery = Math.round(CTRL_DT / dt);
  if (Math.abs(ctrlEvery * dt - CTRL_DT) > 1e-12) throw new Error(`dt ${dt} does not divide the 4 ms controller period`);
  const env = JSON.parse(JSON.stringify(cs.env));
  if (job.envSeed != null && env.wind) env.wind.seed = job.envSeed;   // 'seeds' section: another realisation, same statistics
  if (job.variant === 'perturb') env.tempC += PERTURB_TEMP_K;         // conditioning probe (see VARIANTS.perturb)
  const sim = new Simulator(model, {
    dt, ctrlEvery, env, missionType: cs.mission, missionOpts: cs.opts(model),
    sensors: cs.sensors, seed: SIM_SEED, logHz: 10,
  });
  sim.start();
  const align = job.align !== false;
  const plantCmd = () => (typeof sim._plantCmd === 'function' ? sim._plantCmd(sim.cmd) : sim.cmd);
  const tail = model.vtolType === 'tailsitter';
  const R = {
    minVbus: Infinity, maxIbatt: -Infinity, maxRpm: 0, maxP: 0, maxQ: 0, maxR: 0, maxLoadG: 1, maxNz: -Infinity, minNz: Infinity,
    peakGearN: null, maxSinkContact: null, contacts: 0, td: null, energyWh: null, tFinish: null, slideM: null, yawSlideDeg: null,
  };
  let wasTouching = true, airborne = false, tEnd = Infinity, stepWall = 0, sampleWall = 0, tdPos = null, tdYaw = 0;
  // PHYSICS-RATE SAMPLING. Every physics step is sampled at its START with the command applied over that step (wrapper
  // around physics.step below), and the end of a step that precedes a controller tick also with the OLD command (the
  // left limit). Algebraic outputs (bus voltage, currents, aero load) jump when the 250 Hz controller changes the
  // command; sampling only at step ends would read that post-tick value one step late, an O(dt) error of the reported
  // extremum that is in the measurement, not in the solution (seen as an apparent first-order "convergence" of the
  // peak current at 4 ms in the first run of this study). The extra evaluations are side-effect free.
  // job.endSampling: the first run's sampling (every step END with the command of the step just taken), for A/B only
  const P = sim.physics, step0 = P.step, endOnly = !!job.endSampling;
  P.step = (st, cmd, envNow, h) => {
    const q0 = performance.now();
    if (!endOnly) sample(P.evaluate(st, cmd, envNow), st);
    sampleWall += performance.now() - q0;   // excluded from the physics cost (stepWallS)
    return step0(st, cmd, envNow, h);
  };
  const w0 = Date.now();
  while (!sim.crashed && sim.state.t < Math.min(cs.maxTime, tEnd) - 1e-9) {
    if (align && sim.stepCount % ctrlEvery === 0) sim.sensors.rng = createRng(tickSeed(SIM_SEED, Math.round(sim.stepCount / ctrlEvery)));
    const p0 = performance.now();
    sim.stepOnce();
    stepWall += performance.now() - p0;
    const s = sim.state;
    if (sim.finished && R.energyWh == null) {
      R.energyWh = s.usedJ / 3600; R.tFinish = s.t;
      tEnd = s.t + (cs.settleS || 0);
      if (!cs.settleS) break;
    }
    if (endOnly || sim.stepCount % ctrlEvery === 0) sample(P.evaluate(s, plantCmd(), sim.envNow), s);
  }
  // the final state (end of the last step)
  sample(P.evaluate(sim.state, plantCmd(), sim.envNow), sim.state);
  P.step = step0;
  function sample(ev, s) {
    if (ev.Vbatt < R.minVbus) R.minVbus = ev.Vbatt;
    if (ev.Ibatt > R.maxIbatt) R.maxIbatt = ev.Ibatt;
    for (let i = 0; i < s.rotorW.length; i++) if (s.rotorW[i] > R.maxRpm) R.maxRpm = s.rotorW[i];
    R.maxP = Math.max(R.maxP, Math.abs(s.omega[0])); R.maxQ = Math.max(R.maxQ, Math.abs(s.omega[1])); R.maxR = Math.max(R.maxR, Math.abs(s.omega[2]));
    const touching = !!(ev.gear && ev.gear.touching);
    const mode = sim.ctrl.mode;
    if (-s.pos[2] > 1.0) airborne = true;
    if (!touching && mode !== 'ground' && mode !== 'landed') {
      const f = ev.specificForce, lg = Math.hypot(f[0], f[1], f[2]) / 9.80665;
      if (lg > R.maxLoadG) R.maxLoadG = lg;
      if (ev.nz > R.maxNz) R.maxNz = ev.nz;
      if (ev.nz < R.minNz) R.minNz = ev.nz;
    }
    if (touching && !wasTouching && airborne && (mode === 'land' || mode === 'landed')) {
      R.contacts++;
      if (!R.td) {
        const ax = qRot(s.q, tail ? [1, 0, 0] : [0, 0, -1]);
        R.td = { t: s.t, vz: s.vel[2], vh: Math.hypot(s.vel[0], s.vel[1]), speed: Math.hypot(...s.vel), tiltDeg: Math.acos(Math.max(-1, Math.min(1, -ax[2]))) * DEG };
        tdPos = [s.pos[0], s.pos[1]]; tdYaw = yawOf(s.q);
      }
    }
    if (R.td && touching) {
      R.peakGearN = Math.max(R.peakGearN ?? 0, ev.gear.normalTotal || 0);
      R.maxSinkContact = Math.max(R.maxSinkContact ?? 0, ev.gear.maxPenetrationRate || 0);
    }
    wasTouching = touching;
  }
  const s = sim.summary();
  const bs = s.battery || null;   // simulator's own electrical extrema (RK4-stage resolution, physics/model.js battStats)
  if (R.td) {
    R.slideM = Math.hypot(sim.state.pos[0] - tdPos[0], sim.state.pos[1] - tdPos[1]);
    let dy = yawOf(sim.state.q) - tdYaw; dy = Math.atan2(Math.sin(dy), Math.cos(dy));
    R.yawSlideDeg = Math.abs(dy) * DEG;
  }
  const fin = (x) => (Number.isFinite(x) ? x : null);
  return {
    design: job.design, case: job.case, dt, variant: job.variant || 'base', envSeed: job.envSeed ?? cs.env.wind.seed ?? null, align,
    finished: !!s.finished, crashed: !!s.crashed, crashReason: s.crashReason || null, quadChutes: s.quadChutes ?? 0,
    simS: sim.state.t, steps: sim.stepCount, stepWallS: (stepWall - sampleWall) / 1000, sampleWallS: sampleWall / 1000, wallS: (Date.now() - w0) / 1000,
    metrics: {
      energyWh: fin(R.energyWh ?? s.totalWh), totalWh: fin(s.totalWh), tFinish: fin(R.tFinish),
      minVbus: fin(R.minVbus), maxIbatt: fin(R.maxIbatt), maxRpm: fin(R.maxRpm * 60 / (2 * Math.PI)),
      maxRateDeg: fin(Math.max(R.maxP, R.maxQ, R.maxR) * DEG), maxPDeg: fin(R.maxP * DEG), maxQDeg: fin(R.maxQ * DEG), maxRDeg: fin(R.maxR * DEG),
      maxLoadG: fin(R.maxLoadG), maxNz: fin(R.maxNz), minNz: fin(R.minNz),
      frontAltLoss: fin(s.front?.altLoss), frontAltGain: fin(s.front?.altGain), backAltLoss: fin(s.back?.altLoss), backAltGain: fin(s.back?.altGain),
      frontWh: fin(s.front?.energyWh), backWh: fin(s.back?.energyWh),
      tdSpeed: fin(R.td?.speed), tdVz: fin(R.td?.vz), tdTiltDeg: fin(R.td?.tiltDeg), contacts: R.contacts,
      peakGearN: fin(R.peakGearN), maxSinkContact: fin(R.maxSinkContact), slideM: fin(R.slideM), yawSlideDeg: fin(R.yawSlideDeg),
      gustMaxM: fin(s.gustHold?.maxM), gustRmsM: fin(s.gustHold?.rmsM),
      hoverW: fin(s.hoverSteadyPowerW), cruiseW: fin(s.cruiseSteadyPowerW),
      ctrlMaxLoadG: fin(s.maxLoadG), ctrlTdSpeed: fin(s.touchdown?.speed), ctrlTdTiltDeg: fin(s.touchdown?.tiltDeg),
      battPeakA: fin(bs?.peakCurrentA), battMinV: fin(bs?.minLoadedV),
    },
    phaseWh: s.energyByPhaseWh || null,
  };
}
function qRot(q, v) {
  const [w, x, y, z] = q;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
}
function yawOf(q) { const [w, x, y, z] = q; return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)); }

// --------------------------------------------------------------------------------------------- contact (isolated)
/**
 * Gear contact in isolation (no controller, motors off, calm air): the plant alone is dropped onto the ground from 3 cm at
 * each physics step, so any difference to the 0.125 ms reference is the integration error of the penalty contact (the
 * Kelvin–Voigt force jumps to c·ṗen at the first contact, inside a step, which RK4 integrates to first order locally).
 * The closed-loop landing case of the 'step' section adds the controller's discrete reactions on top.
 */
export const CONTACT_DTS = [0.004, 0.002, 0.001, 0.0005, 0.000125];
export const CONTACT_SCENARIOS = {
  'sink 0.7': { vz: 0.7, vx: 0, tiltDeg: 0 },
  'sink 1.5': { vz: 1.5, vx: 0, tiltDeg: 0 },
  'sink 1.0, 10° tilt': { vz: 1.0, vx: 0, tiltDeg: 10 },
  'sink 0.7, slide 1.0': { vz: 0.7, vx: 1.0, tiltDeg: 0 },
};
export function contactRun(design, scen, dt, T = 1.0) {
  const model = buildVehicle(getPreset(design));
  const P = createPhysics(model);
  const sc = CONTACT_SCENARIOS[scen];
  const tail = model.vtolType === 'tailsitter';
  // level (or tail-down) attitude, tilted about the world north axis
  const q = qMul(qFromAxisAngle([1, 0, 0], sc.tiltDeg / DEG), qFromEuler(0, tail ? Math.PI / 2 : 0, 0));
  const z0 = P.restingZ(q);
  const env = { rho: 1.225, tempC: 15, windNED: [0, 0, 0], battery: model.battery ? createBattery(model.battery, 15) : null, g: 9.80665 };
  const cmd = { rotorOmegaCmd: new Float64Array(model.rotors.length), servoCmd: Float64Array.from(model.servos.map((x) => x.init ?? 0)), sat: [], satFrac: 0 };
  let s = P.initialState({ pos: [0, 0, z0 - 0.03], vel: [sc.vx, 0, sc.vz], q });
  let peakN = 0, tPeak = 0, rebound = 0, maxRate = 0, contacts = 0, was = false, x0 = null;
  const n = Math.round(T / dt);
  for (let k = 0; k <= n; k++) {
    const e = P.evaluate(s, cmd, env);
    const N = e.gear.normalTotal || 0;
    if (N > peakN) { peakN = N; tPeak = s.t; }
    if (e.gear.touching && !was) { contacts++; if (x0 == null) x0 = s.pos[0]; }
    was = e.gear.touching;
    if (x0 != null && -s.vel[2] > rebound) rebound = -s.vel[2];
    maxRate = Math.max(maxRate, Math.hypot(...s.omega));
    if (k < n) s = P.step(s, cmd, env, dt);
  }
  return {
    design, scen, dt, peakN, tPeak, reboundMS: rebound, maxRateDeg: maxRate * DEG, contacts,
    slideM: x0 == null ? null : s.pos[0] - x0, zEnd: s.pos[2] - z0, vzEnd: s.vel[2],
  };
}
export function contactStudy(design) {
  const out = [];
  for (const scen of Object.keys(CONTACT_SCENARIOS)) for (const dt of CONTACT_DTS) out.push(contactRun(design, scen, dt));
  return out;
}

// --------------------------------------------------------------------------------------------- reproducibility
/** Fly `job` on a fresh instance, then reset() the same instance and fly again; returns both summaries' key numbers. */
export function freshVsReset(job) {
  const cs = CASES[job.case];
  const model = buildVehicle(getPreset(job.design));
  const opts = { dt: job.dt ?? 0.002, env: JSON.parse(JSON.stringify(cs.env)), missionType: cs.mission, missionOpts: cs.opts(model), sensors: cs.sensors, seed: SIM_SEED, logHz: 10 };
  const sim = new Simulator(model, opts);
  const fly = () => {
    sim.start();
    const tMax = job.maxTime ?? cs.maxTime;
    while (!sim.finished && !sim.crashed && sim.state.t < tMax) sim.step(0.5);
    const s = sim.summary();
    return reproKey(sim, s);
  };
  const a = fly();
  sim.reset();
  const b = fly();
  return { fresh: a, reset: b };
}
export function reproKey(sim, s) {
  return { t: sim.state.t, usedJ: sim.state.usedJ, pos: [...sim.state.pos], q: [...sim.state.q], rotorW: Array.from(sim.state.rotorW), totalWh: s.totalWh, finished: s.finished, crashed: s.crashed };
}

// --------------------------------------------------------------------------------------------- F10 rotor tables
function lcg(seed) { let s = seed >>> 0; return () => ((s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 4294967296); }
/** Non-dimensional table lookup through rotorAero (Ω = 500 rad/s, ρ = 1.225): CT, CQ, LI at (λc, μ). */
function tableAt(rotor, table, lamC, mu) {
  const R = rotor.R ?? rotor.D / 2, Om = 500, OR = Om * R, rho = 1.225, A = Math.PI * R * R;
  const r = { ...rotor, table, fold: false };
  const a = ROTOR.rotorAero(r, Om, [mu * OR, 0, -lamC * OR], [0, 0, -1], rho);
  const q = rho * A * OR * OR;
  return { CT: a.T / q, CQ: a.Q / (q * R), wt: a.tableWeight };
}
export function rotorStudy(presetIds, { points = 40, multiStart = 10 } = {}) {
  const seen = new Map();
  const perPreset = [];
  for (const id of presetIds) {
    const model = buildVehicle(getPreset(id));
    const rows = [];
    for (const r of model.rotors) {
      const t0 = Date.now();
      const tb = ROTOR.buildRotorTable(r, { cache: false });
      const buildS = (Date.now() - t0) / 1000;
      const key = tb.key;
      const d = tb.diagnostics || null;
      const row = { preset: id, rotor: r.name, D: tb.geometry.D, pitch: tb.geometry.pitch, blades: tb.geometry.blades, buildS, diag: d, shared: seen.has(key) };
      if (!seen.has(key)) {
        // table vs direct, uniqueness, two resolutions — once per unique geometry
        const rnd = lcg(0x5eed + seen.size);
        const lam0 = tb.lamLoFull, lam1 = Math.min(tb.lamHiFull, 1.5), mu1 = tb.muHiFull;
        const tb2 = ROTOR.buildRotorTable(r, { cache: false, lam: refine(tb.lam), mu: refine(tb.mu) });
        let eT = 0, eQ = 0, eT2 = 0, eQ2 = 0, sT = 0, sQ = 0, sT2 = 0, sQ2 = 0, eTb = 0, eQb = 0, eU = 0, nU = 0;
        let oT = 0, oQ = 0, oT2 = 0, oQ2 = 0, wT = 0, wQ = 0;   // operating region (normalised by CT0/CQ0); whole grid relative to the local load
        const worst = [];
        for (let k = 0; k < points; k++) {
          // half the points in the operating region (|λc| ≤ 0.3, μ ≤ 0.3), half anywhere inside the full-weight region
          const op = k % 2 === 0;
          const lamC = op ? -0.25 + 0.55 * rnd() : lam0 + (lam1 - lam0) * rnd();
          const mu = op ? 0.3 * rnd() : mu1 * rnd();
          const direct = ROTOR.bemtPoint(r, lamC, mu);
          const tab = tableAt(r, tb, lamC, mu), tab2 = tableAt(r, tb2, lamC, mu);
          const dT = Math.abs(tab.CT - direct.CT) / tb.CT0, dQ = Math.abs(tab.CQ - direct.CQ) / tb.CQ0;
          const dT2 = Math.abs(tab2.CT - direct.CT) / tb.CT0, dQ2 = Math.abs(tab2.CQ - direct.CQ) / tb.CQ0;
          eT = Math.max(eT, dT); eQ = Math.max(eQ, dQ); eT2 = Math.max(eT2, dT2); eQ2 = Math.max(eQ2, dQ2);
          if (op) { oT = Math.max(oT, dT); oQ = Math.max(oQ, dQ); oT2 = Math.max(oT2, dT2); oQ2 = Math.max(oQ2, dQ2); }
          wT = Math.max(wT, Math.abs(tab.CT - direct.CT) / Math.max(Math.abs(direct.CT), tb.CT0));
          wQ = Math.max(wQ, Math.abs(tab.CQ - direct.CQ) / Math.max(Math.abs(direct.CQ), tb.CQ0));
          sT += dT * dT; sQ += dQ * dQ; sT2 += dT2 * dT2; sQ2 += dQ2 * dQ2;
          worst.push({ lamC, mu, dT, dQ });
          if (k < multiStart) {
            // root uniqueness: direct solves from three uniform initial guesses and no continuation
            for (const warm of [0.0, 0.2, -0.1]) {
              const alt = ROTOR.bemtPoint(r, lamC, mu, { warm, steps: 1 });
              eU = Math.max(eU, Math.abs(alt.CT - direct.CT) / tb.CT0, Math.abs(alt.CQ - direct.CQ) / tb.CQ0); nU++;
            }
            // BEMT quadrature ×2 (direct)
            const fine = ROTOR.bemtPoint(r, lamC, mu, { nr: 2 * ROTOR.NR_DEFAULT, npsi: 2 * ROTOR.NPSI_HALF_DEFAULT });
            eTb = Math.max(eTb, Math.abs(fine.CT - direct.CT) / tb.CT0); eQb = Math.max(eQb, Math.abs(fine.CQ - direct.CQ) / tb.CQ0);
          }
        }
        worst.sort((a, b) => Math.max(b.dT, b.dQ) - Math.max(a.dT, a.dQ));
        row.cmp = {
          points, maxErrCT: eT, maxErrCQ: eQ, rmsErrCT: Math.sqrt(sT / points), rmsErrCQ: Math.sqrt(sQ / points),
          maxErrCT2: eT2, maxErrCQ2: eQ2, rmsErrCT2: Math.sqrt(sT2 / points), rmsErrCQ2: Math.sqrt(sQ2 / points),
          bemt2MaxCT: eTb, bemt2MaxCQ: eQb, uniqueMax: eU, uniqueSolves: nU, worst: worst.slice(0, 3),
          opMaxCT: oT, opMaxCQ: oQ, opMaxCT2: oT2, opMaxCQ2: oQ2, localMaxCT: wT, localMaxCQ: wQ,
          diag2: tb2.diagnostics || null,
        };
        seen.set(key, row);
      }
      rows.push(row);
    }
    perPreset.push({ preset: id, rotors: rows });
  }
  return perPreset;
}

// --------------------------------------------------------------------------------------------- worker side
function runJob(job) {
  if (job.kind === 'fly') return flyRun(job);
  if (job.kind === 'reset') return freshVsReset(job);
  if (job.kind === 'rotor') return rotorStudy(job.presets, job.opts || {});
  if (job.kind === 'contact') return contactStudy(job.design);
  if (job.kind === 'reproWorker') {
    const r = flyRun({ ...job, kind: 'fly' });
    return r;
  }
  throw new Error(`unknown job ${job.kind}`);
}
if (!isMainThread && workerData && workerData.convWorker) {
  parentPort.on('message', (job) => {
    if (job === null) process.exit(0);
    let res;
    try { res = { ok: true, job, res: runJob(job) }; } catch (e) { res = { ok: false, job, error: String((e && e.stack) || e) }; }
    parentPort.postMessage(res);
  });
}

/** Source hashes at the start of every worker pool (workers load the modules when they start). */
export const POOL_HASHES = [];
async function pool(jobs, n, onDone) {
  POOL_HASHES.push(n <= 0 ? 'inline (modules of the main thread)' : srcHash());
  if (n <= 0) { for (const j of jobs) onDone(j, runJob(j)); return; }
  const queue = [...jobs].sort((a, b) => (b.cost || 0) - (a.cost || 0));
  await new Promise((resolve, reject) => {
    let done = 0, idx = 0;
    const ws = [];
    const feed = (w) => { if (idx < queue.length) w.postMessage(queue[idx++]); };
    for (let k = 0; k < Math.min(n, queue.length); k++) {
      const w = new Worker(SELF, { workerData: { convWorker: true } });
      w.on('message', (m) => {
        if (!m.ok) { for (const x of ws) x.terminate(); reject(new Error(m.error)); return; }
        onDone(m.job, m.res); done++;
        if (done === queue.length) { for (const x of ws) x.postMessage(null); resolve(); } else feed(w);
      });
      w.on('error', (e) => { for (const x of ws) x.terminate(); reject(e); });
      ws.push(w); feed(w);
    }
    if (!queue.length) resolve();
  });
}

// --------------------------------------------------------------------------------------------- report
const fmt = (x, d = 3) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(d));
const sgn = (x, d = 3) => (x == null || !Number.isFinite(x) ? '—' : `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`);

/** Seed-to-seed scatter (sample σ over the turbulence realisations) per design and case, and of paired design differences. */
export const SEED_KEYS = ['energyWh', 'minVbus', 'maxIbatt', 'maxRateDeg', 'maxLoadG', 'backAltLoss', 'tdSpeed', 'gustMaxM', 'hoverW', 'cruiseW'];
export function analyseSeeds(runs, designs) {
  const stat = (v) => {
    v = v.filter((x) => x != null && Number.isFinite(x));
    if (v.length < 2) return null;
    const m = v.reduce((a, b) => a + b, 0) / v.length;
    return { n: v.length, mean: m, sd: Math.sqrt(v.reduce((a, b) => a + (b - m) ** 2, 0) / (v.length - 1)), min: Math.min(...v), max: Math.max(...v) };
  };
  const out = [];
  for (const c of [...new Set(runs.map((r) => r.case))]) {
    const rc = runs.filter((r) => r.case === c);
    const per = {};
    for (const d of designs) {
      const rd = rc.filter((r) => r.design === d);
      per[d] = { finished: rd.filter((r) => r.finished && !r.crashed).length, n: rd.length, stats: Object.fromEntries(SEED_KEYS.map((k) => [k, stat(rd.map((r) => r.metrics[k]))])) };
    }
    const pairs = [];
    for (let i = 0; i < designs.length; i++) for (let j = i + 1; j < designs.length; j++) {
      const seeds = [...new Set(rc.map((r) => r.envSeed))];
      const dE = seeds.map((s) => { const a = rc.find((r) => r.design === designs[i] && r.envSeed === s), b = rc.find((r) => r.design === designs[j] && r.envSeed === s); return a && b ? a.metrics.energyWh - b.metrics.energyWh : null; });
      pairs.push({ a: designs[i], b: designs[j], energyWh: stat(dE) });
    }
    out.push({ case: c, seeds: [...new Set(rc.map((r) => r.envSeed))].sort((a, b) => a - b), per, pairs });
  }
  return out;
}

export function analyseStep(runs, dts) {
  const ref = Math.min(...dts);
  const out = [];
  const designs = [...new Set(runs.map((r) => r.design))], cases = [...new Set(runs.map((r) => r.case))];
  for (const c of cases) for (const d of designs) {
    const by = Object.fromEntries(runs.filter((r) => r.case === c && r.design === d && r.variant === 'base').map((r) => [r.dt, r]));
    const R = by[ref];
    if (!R) continue;
    const rows = [];
    for (const m of METRICS) {
      const xr = R.metrics[m.key];
      if (xr == null) continue;
      const diffs = {}, ok = {};
      for (const dt of dts) {
        if (dt === ref || !by[dt]) continue;
        const x = by[dt].metrics[m.key];
        diffs[dt] = x == null ? null : x - xr;
        ok[dt] = x == null ? false : Math.abs(x - xr) <= tolOf(m, xr) + 1e-12;
      }
      // observed order from the three coarsest steps (4, 2, 1 ms): (x4 − x2)/(x2 − x1) = 2^p
      let order = null;
      const [a, b, cc] = [by[0.004], by[0.002], by[0.001]].map((r) => r && r.metrics[m.key]);
      if ([a, b, cc].every((v) => v != null) && Math.abs(b - cc) > 1e-12 && Math.abs(a - b) > 1e-12) order = Math.log2(Math.abs((a - b) / (b - cc)));
      rows.push({ key: m.key, ref: xr, diffs, ok, order, tol: tolOf(m, xr), info: !!m.info });
    }
    const status = Object.fromEntries(dts.filter((dt) => by[dt]).map((dt) => [dt, { finished: by[dt].finished, crashed: by[dt].crashed, quadChutes: by[dt].quadChutes, wallPerSimS: by[dt].stepWallS / by[dt].simS }]));
    out.push({ case: c, design: d, ref, rows, status });
  }
  return out;
}

function mdStep(an, dts) {
  const ref = Math.min(...dts), others = dts.filter((x) => x !== ref).sort((a, b) => b - a);
  const L = [];
  const byCase = {};
  for (const a of an) (byCase[a.case] ||= []).push(a);
  for (const [c, list] of Object.entries(byCase)) {
    L.push(`#### ${c}: ${CASES[c].label}`, '');
    L.push(`| design | metric | value @ ${ref * 1e3} ms | tol | ${others.map((x) => `Δ @ ${x * 1e3} ms`).join(' | ')} | order p |`);
    L.push(`|---|---|---:|---:|${others.map(() => '---:').join('|')}|---:|`);
    for (const a of list) {
      for (const r of a.rows) {
        const m = TOL[r.key];
        const rel = m.rel && !m.abs;
        const cell = (dt) => {
          const v = r.diffs[dt];
          if (v === undefined) return '';
          const txt = rel ? `${sgn((100 * v) / Math.abs(r.ref || 1), 3)} %` : sgn(v, m.d);
          return r.info ? txt : r.ok[dt] ? txt : `**${txt}**`;
        };
        L.push(`| ${a.design} | ${m.label}${r.info ? ' (info)' : ''} | ${fmt(r.ref, m.d)} ${m.unit} | ${rel ? `${(100 * m.rel).toFixed(2)} %` : fmt(r.tol, m.d)} | ${others.map(cell).join(' | ')} | ${r.order == null ? '—' : r.order.toFixed(1)} |`);
      }
      const st = others.concat([ref]).map((dt) => a.status[dt] ? `${dt * 1e3} ms: ${a.status[dt].finished ? 'finished' : 'NOT finished'}${a.status[dt].crashed ? ' CRASH' : ''}${a.status[dt].quadChutes ? `, ${a.status[dt].quadChutes} QC` : ''}` : '').filter(Boolean).join('; ');
      L.push(`| ${a.design} | status | ${st} | | ${others.map(() => '').join(' | ')} | |`);
    }
    L.push('', 'Bold: outside the pre-registered tolerance. Relative metrics in % of the 0.5 ms value, others in their unit.', '');
  }
  return L;
}

// --------------------------------------------------------------------------------------------- main
async function main() {
  const args = process.argv.slice(2);
  const flag = (n) => { const i = args.indexOf(`--${n}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : null; };
  const list = (n, d) => (typeof flag(n) === 'string' ? flag(n).split(',') : d);
  const sections = list('sections', SECTIONS);
  const variants = list('variants', ['table2', 'bemt2', 'strips2', 'perturb']);
  const designs = list('designs', DESIGNS);
  const cases = list('cases', Object.keys(CASES));
  const dts = list('dts', ['4', '2', '1', '0.5']).map((x) => +x / 1000);
  const workers = flag('workers') != null ? parseInt(flag('workers'), 10) : 2;
  const align = !flag('no-align');
  const outDir = path.resolve(ROOT, typeof flag('out') === 'string' ? flag('out') : 'docs/verification');
  const t0 = Date.now();
  const result = { provenance: provenance(args), sections, designs, cases, dts, align, step: null, res: null, seeds: null, contact: null, rotor: null, repro: null };

  const jobs = [];
  const costOf = (c, dt) => (CASES[c].mission === 'hover-gust' ? 70 : CASES[c].mission === 'hover-endurance' ? 30 : 110) * (0.002 / dt);
  if (sections.includes('step')) for (const d of designs) for (const c of cases) for (const dt of dts) jobs.push({ kind: 'fly', design: d, case: c, dt, variant: 'base', align, cost: costOf(c, dt) });
  if (sections.includes('res')) {
    for (const d of designs) for (const c of cases) for (const v of variants) jobs.push({ kind: 'fly', design: d, case: c, dt: 0.002, variant: v, align, cost: costOf(c, 0.002) });
    if (!sections.includes('step')) for (const d of designs) for (const c of cases) jobs.push({ kind: 'fly', design: d, case: c, dt: 0.002, variant: 'base', align, cost: costOf(c, 0.002) });
  }
  if (sections.includes('seeds')) {
    for (const c of cases.filter((x) => CASES[x].env.wind.turbulence !== 'none')) {
      for (let k = 0; k < SEEDS_N; k++) for (const d of designs) jobs.push({ kind: 'fly', design: d, case: c, dt: 0.002, variant: 'seed', envSeed: CASES[c].env.wind.seed + k, align, cost: costOf(c, 0.002) });
    }
  }
  if (sections.includes('contact')) for (const d of designs) jobs.push({ kind: 'contact', design: d, cost: 5 });
  if (sections.includes('rotor')) for (const p of PRESETS) jobs.push({ kind: 'rotor', presets: [p.id], cost: 20 });
  if (sections.includes('repro')) {
    jobs.push({ kind: 'reset', design: 'tilt-2p2', case: 'gust', dt: 0.002, cost: 60 });
    jobs.push({ kind: 'reset', design: 'quadplane', case: 'calm', dt: 0.002, cost: 60 });
  }
  const flown = [], rot = [], resets = [], contact = [];
  let nDone = 0;
  await pool(jobs, workers, (job, res) => {
    nDone++;
    if (job.kind === 'fly') flown.push(res);
    else if (job.kind === 'rotor') rot.push(...res);
    else if (job.kind === 'reset') resets.push({ design: job.design, case: job.case, ...res });
    else if (job.kind === 'contact') contact.push(...res);
    const tag = job.kind === 'fly' ? `${job.design} ${job.case} ${job.dt * 1e3} ms ${job.variant}${job.envSeed != null ? ` seed ${job.envSeed}` : ''}` : `${job.kind} ${job.presets || job.design}`;
    process.stderr.write(`[${nDone}/${jobs.length}] ${tag} (${((Date.now() - t0) / 1000).toFixed(0)} s)\n`);
  });
  if (sections.includes('repro')) {
    // worker-count independence: the same two flights inline, on one worker (sequential: warm caches) and on two workers
    const rj = [{ kind: 'fly', design: 'tailsitter-quad', case: 'land', dt: 0.002, variant: 'base', align: false }, { kind: 'fly', design: 'quadplane', case: 'land', dt: 0.002, variant: 'base', align: false }];
    // (results keyed by design in a FIXED order: with two workers the second flight may finish first)
    const runSet = async (n) => { const o = {}; await pool(rj, n, (j, r) => { o[j.design] = r.metrics; }); return Object.fromEntries(rj.map((j) => [j.design, o[j.design]])); };
    const inline = await runSet(0), one = await runSet(1), two = await runSet(2);
    const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
    result.repro = {
      resets: resets.map((r) => ({ design: r.design, case: r.case, identical: same(r.fresh, r.reset), fresh: r.fresh, reset: r.reset, dUsedJ: r.reset.usedJ - r.fresh.usedJ })),
      workers: { inlineVsOne: same(inline, one), inlineVsTwo: same(inline, two), metrics: inline },
    };
  }
  if (sections.includes('step')) result.step = { runs: flown.filter((r) => r.variant === 'base'), analysis: analyseStep(flown.filter((r) => r.variant === 'base'), dts) };
  if (sections.includes('res')) {
    const base = flown.filter((r) => r.variant === 'base' && r.dt === 0.002);
    const rows = [];
    for (const r of flown.filter((x) => x.variant !== 'base' && x.variant !== 'seed')) {
      const b = base.find((x) => x.design === r.design && x.case === r.case);
      if (!b) continue;
      const diffs = {};
      for (const m of METRICS) { const x = r.metrics[m.key], y = b.metrics[m.key]; if (x != null && y != null) diffs[m.key] = { value: y, diff: x - y, ok: Math.abs(x - y) <= tolOf(m, y) + 1e-12 }; }
      rows.push({ design: r.design, case: r.case, variant: r.variant, diffs, finished: r.finished, crashed: r.crashed });
    }
    result.res = { runs: flown.filter((r) => r.variant !== 'base' && r.variant !== 'seed'), rows };
  }
  if (sections.includes('seeds')) {
    const runs = flown.filter((r) => r.variant === 'seed');
    result.seeds = { n: SEEDS_N, runs, analysis: analyseSeeds(runs, designs) };
  }
  if (sections.includes('contact')) result.contact = { dts: CONTACT_DTS, scenarios: CONTACT_SCENARIOS, runs: contact };
  if (sections.includes('rotor')) result.rotor = rot;
  result.wallS = (Date.now() - t0) / 1000;
  // provenance: the source tree must not change while the study runs (workers load the modules when they start; in a
  // shared working tree a concurrent edit would silently mix two model versions in one report)
  result.provenance.srcHashEnd = srcHash();
  result.provenance.poolHashes = [...POOL_HASHES];
  // the main thread and every worker load the modules when they start: a change before the last pool started mixes versions
  result.provenance.srcChangedDuringRun = POOL_HASHES.some((h) => !h.startsWith('inline') && h !== result.provenance.srcHash);
  result.provenance.srcChangedAfterLoad = !result.provenance.srcChangedDuringRun && result.provenance.srcHashEnd !== result.provenance.srcHash;
  if (result.provenance.srcChangedDuringRun) process.stderr.write('WARNING: src/ changed while worker pools were starting — results mix model versions; re-run on a quiet tree\n');

  let md = report(result);
  if (flag('json')) fs.writeFileSync(path.resolve(flag('json')), JSON.stringify(result, null, 1));
  if (flag('no-write')) { console.log(md.join('\n')); return; }
  fs.mkdirSync(outDir, { recursive: true });
  // sections not run this time are kept from the previous convergence.json (each section records its own provenance)
  result.sectionProvenance = Object.fromEntries(SECTIONS.filter((k) => result[k]).map((k) => [k, result.provenance]));
  const jsonPath = path.join(outDir, 'convergence.json');
  if (fs.existsSync(jsonPath)) {
    try {
      const prev = JSON.parse(fs.readFileSync(jsonPath, 'utf8'));
      for (const k of SECTIONS) {
        if (!result[k] && prev[k]) { result[k] = prev[k]; result.sectionProvenance[k] = prev.sectionProvenance?.[k] ?? prev.provenance; }
      }
      if (!result.step && prev.dts) result.dts = prev.dts;
    } catch { /* unreadable previous file: write this run only */ }
  }
  md = report(result);
  fs.writeFileSync(jsonPath, JSON.stringify(result, null, 1));
  const mdPath = path.join(outDir, 'convergence.md');
  const B = '<!-- BEGIN GENERATED (scripts/convergence.js) -->', E = '<!-- END GENERATED -->';
  let doc = fs.existsSync(mdPath) ? fs.readFileSync(mdPath, 'utf8') : `# Numerical verification: convergence, resolution and reproducibility\n\n${B}\n${E}\n`;
  if (!doc.includes(B)) doc += `\n${B}\n${E}\n`;
  doc = doc.slice(0, doc.indexOf(B) + B.length) + '\n' + md.join('\n') + '\n' + doc.slice(doc.indexOf(E));
  fs.writeFileSync(mdPath, doc);
  console.log(`wrote ${path.relative(ROOT, mdPath)} and convergence.json (${result.wallS.toFixed(0)} s)`);
}

function provenance(args) {
  const sh = (c) => { try { return execSync(c, { cwd: ROOT, stdio: ['ignore', 'pipe', 'ignore'] }).toString().trim(); } catch { return null; } };
  const dirty = sh('git status --porcelain -- src scripts');
  return {
    commit: sh('git rev-parse HEAD'), dirtySrc: dirty ? dirty.split('\n').length : 0, srcHash: srcHash(), node: process.version, date: new Date().toISOString(),
    cpus: os.cpus().length, command: `node scripts/convergence.js ${args.join(' ')}`.trim(),
    simSeed: SIM_SEED, ctrlDt: CTRL_DT, caseSeeds: Object.fromEntries(Object.entries(CASES).map(([k, c]) => [k, c.env.wind.seed ?? null])),
  };
}
/** SHA-256 (first 16 hex digits) over the paths and contents of every file under src/ and of this script. */
export function srcHash() {
  const h = crypto.createHash('sha256');
  const walk = (d) => { for (const e of fs.readdirSync(d, { withFileTypes: true }).sort((a, b) => (a.name < b.name ? -1 : 1))) { const p = path.join(d, e.name); if (e.isDirectory()) walk(p); else { h.update(path.relative(ROOT, p)); h.update(fs.readFileSync(p)); } } };
  walk(path.join(ROOT, 'src'));
  h.update(fs.readFileSync(SELF));
  return h.digest('hex').slice(0, 16);
}

/** A line naming the run a section comes from when it was kept from an earlier convergence.json. */
function provNote(r, k) {
  const q = r.sectionProvenance?.[k];
  if (!q || !r.provenance || q.date === r.provenance.date) return [];
  const state = q.srcChangedDuringRun ? ' **— src/ changed while its worker pools were starting: regenerate this section**'
    : q.srcChangedAfterLoad ? ` (src/ changed after the modules were loaded; the results are for ${q.srcHash})` : '';
  return [`_From an earlier run: ${q.date}, \`${cmdStr(q.command)}\`, commit ${q.commit ? q.commit.slice(0, 10) : '?'}${q.dirtySrc ? ` + ${q.dirtySrc} uncommitted src/scripts file(s)` : ''}, source hash ${q.srcHash ?? '?'}${state}._`, ''];
}
/** The command line with paths outside the repository (scratch output files) replaced by a placeholder. */
function cmdStr(c) {
  return String(c ?? '?').replace(/(^|\s)(\/[^\s]*)/g, (m, s, p) => (path.resolve(p).startsWith(ROOT + path.sep) ? m : `${s}<file>`));
}

function report(r) {
  const L = [];
  const p = r.provenance;
  L.push(`Generated ${p.date} by \`${cmdStr(p.command)}\` — commit ${p.commit ? p.commit.slice(0, 10) : '?'}${p.dirtySrc ? ` + ${p.dirtySrc} uncommitted src/scripts file(s)` : ''}, source hash ${p.srcHash ?? '?'}, Node ${p.node}, ${r.wallS.toFixed(0)} s wall. Controller 250 Hz in every run; simulator seed ${p.simSeed ?? SIM_SEED}; sensor stream ${r.align ? 're-seeded per controller tick (matched inputs)' : 'continuous (simulator default)'}.`, '');
  if (p.srcChangedDuringRun) L.push(`**WARNING: src/ changed while the worker pools were starting (hash at start ${p.srcHash}; pools ${(p.poolHashes || []).join(', ')}); the results mix model versions and must be regenerated.**`, '');
  else if (p.srcChangedAfterLoad) L.push(`_src/ changed after every module had been loaded (hash ${p.srcHash} → ${p.srcHashEnd} at the end): all results are for ${p.srcHash}._`, '');
  if (r.step) {
    L.push('### Physics time step (matched inputs, controller 250 Hz)', '');
    L.push(...provNote(r, 'step'));
    const dts = r.dts;
    // headline: mission energy error of each dt vs 0.5 ms
    L.push('Mission-energy difference against the 0.5 ms solution (tolerance 0.25 %):', '');
    L.push(`| case | design | E @ ${Math.min(...dts) * 1e3} ms (Wh) | ${dts.filter((x) => x !== Math.min(...dts)).sort((a, b) => b - a).map((x) => `${x * 1e3} ms`).join(' | ')} |`);
    L.push(`|---|---|---:|${dts.filter((x) => x !== Math.min(...dts)).map(() => '---:').join('|')}|`);
    for (const a of r.step.analysis) {
      const e = a.rows.find((x) => x.key === 'energyWh');
      if (!e) continue;
      L.push(`| ${a.case} | ${a.design} | ${fmt(e.ref, 3)} | ${dts.filter((x) => x !== a.ref).sort((x, y) => y - x).map((dt) => { const v = e.diffs[dt]; const t = v == null ? '—' : `${sgn((100 * v) / e.ref, 3)} %`; return e.ok[dt] ? t : `**${t}**`; }).join(' | ')} |`);
    }
    L.push('');
    // cost
    L.push('Physics cost (stepOnce wall time per simulated second, this machine, shared):', '');
    L.push(`| dt | ${r.designs.join(' | ')} |`, `|---|${r.designs.map(() => '---:').join('|')}|`);
    for (const dt of [...dts].sort((a, b) => b - a)) {
      L.push(`| ${dt * 1e3} ms | ${r.designs.map((d) => { const rs = r.step.runs.filter((x) => x.design === d && x.dt === dt); const s = rs.reduce((a, x) => a + x.stepWallS, 0), t = rs.reduce((a, x) => a + x.simS, 0); return t > 0 ? `${(s / t).toFixed(4)} s/s` : '—'; }).join(' | ')} |`);
    }
    L.push('');
    L.push(...mdStep(r.step.analysis, dts));
  }
  if (r.res) {
    L.push('### Resolution refinement and conditioning probe at dt = 2 ms (difference variant − default)', '');
    L.push(...provNote(r, 'res'));
    L.push(`Variants: ${Object.entries(VARIANTS).filter(([k]) => k !== 'base' && k !== 'seed').map(([k, v]) => `\`${k}\` = ${v.label}`).join('; ')}. The \`perturb\` rows are the noise floor of the closed-loop mission: a metric that moves as much there as under a dt change is set by discrete controller events, not by truncation error.`, '');
    const keys = ['energyWh', 'minVbus', 'maxIbatt', 'maxRpm', 'maxRateDeg', 'maxLoadG', 'frontAltLoss', 'backAltLoss', 'tdSpeed', 'peakGearN', 'gustMaxM', 'hoverW', 'cruiseW'];
    L.push(`| variant | case | design | ${keys.map((k) => `${TOL[k].label} (${TOL[k].unit})`).join(' | ')} |`);
    L.push(`|---|---|---|${keys.map(() => '---:').join('|')}|`);
    for (const row of r.res.rows) {
      L.push(`| ${row.variant} | ${row.case} | ${row.design} | ${keys.map((k) => { const v = row.diffs[k]; if (!v) return '—'; const m = TOL[k]; const t = m.rel && !m.abs ? `${sgn((100 * v.diff) / Math.abs(v.value || 1), 3)} %` : sgn(v.diff, m.d); return v.ok ? t : `**${t}**`; }).join(' | ')} |`);
    }
    L.push('', 'Bold: larger than the time-step tolerance of that metric.', '');
  }
  if (r.seeds) {
    L.push(`### Turbulence realisations at dt = 2 ms (${r.seeds.n} seeds per case; context for the numerical error)`, '');
    L.push(...provNote(r, 'seeds'));
    L.push('Mean ± sample σ over the seeds (σ in % of the mean for relative metrics). The 2 ms numerical error of the same metric (time-step section) is far below these.', '');
    const keys = ['energyWh', 'hoverW', 'cruiseW', 'maxIbatt', 'minVbus', 'backAltLoss', 'tdSpeed', 'gustMaxM'];
    L.push(`| case | design | finished | ${keys.map((k) => `${TOL[k].label} (${TOL[k].unit})`).join(' | ')} |`);
    L.push(`|---|---|---:|${keys.map(() => '---:').join('|')}|`);
    for (const a of r.seeds.analysis) {
      for (const d of Object.keys(a.per)) {
        const st = a.per[d].stats;
        L.push(`| ${a.case} (seeds ${a.seeds[0]}–${a.seeds[a.seeds.length - 1]}) | ${d} | ${a.per[d].finished}/${a.per[d].n} | ${keys.map((k) => { const s = st[k]; if (!s) return '—'; const m = TOL[k]; return `${fmt(s.mean, m.d)} ± ${fmt(s.sd, m.d)}${m.rel && !m.abs ? ` (${fmt((100 * s.sd) / Math.abs(s.mean || 1), 1)} %)` : ''}`; }).join(' | ')} |`);
      }
    }
    L.push('', 'Paired design differences in mission energy (same seed for both designs):', '');
    L.push('| case | A − B | mean (Wh) | σ over seeds (Wh) | min … max (Wh) |', '|---|---|---:|---:|---|');
    for (const a of r.seeds.analysis) for (const pr of a.pairs) {
      const s = pr.energyWh;
      L.push(`| ${a.case} | ${pr.a} − ${pr.b} | ${s ? sgn(s.mean, 3) : '—'} | ${s ? fmt(s.sd, 3) : '—'} | ${s ? `${sgn(s.min, 3)} … ${sgn(s.max, 3)}` : '—'} |`);
    }
    L.push('');
  }
  if (r.contact) {
    L.push('### Gear contact in isolation (plant only, motors off, calm air; reference dt = 0.125 ms)', '');
    L.push(...provNote(r, 'contact'));
    L.push('Dropped from 3 cm above the resting height; differences against the 0.125 ms solution. The Kelvin–Voigt normal force jumps to c·ṗen at first contact, inside a step, so the local error of that step is first order and its sign depends on where the contact falls in the step (no monotone convergence). "spurious rate" = peak |ω| with no physical cause (level vertical drops).', '');
    const ref = Math.min(...r.contact.dts), others = r.contact.dts.filter((x) => x !== ref).sort((a, b) => b - a);
    L.push(`| design | scenario | peak normal force @ ${ref * 1e3} ms (N) | ${others.map((x) => `Δ @ ${x * 1e3} ms`).join(' | ')} | rebound @ ref (m/s) | ${others.map((x) => `Δ @ ${x * 1e3} ms`).join(' | ')} | peak |ω| @ ref (°/s) | ${others.map((x) => `@ ${x * 1e3} ms`).join(' | ')} | slide @ ref (mm) | Δ @ 2 ms (mm) |`);
    L.push(`|---|---|---:|${others.map(() => '---:').join('|')}|---:|${others.map(() => '---:').join('|')}|---:|${others.map(() => '---:').join('|')}|---:|---:|`);
    const designs = [...new Set(r.contact.runs.map((x) => x.design))];
    for (const d of designs) for (const sc of Object.keys(r.contact.scenarios)) {
      const by = Object.fromEntries(r.contact.runs.filter((x) => x.design === d && x.scen === sc).map((x) => [x.dt, x]));
      const R0 = by[ref];
      if (!R0) continue;
      const pc = (a, b) => `${sgn((100 * (a - b)) / b, 2)} %`;
      L.push(`| ${d} | ${sc} | ${fmt(R0.peakN, 1)} | ${others.map((x) => (by[x] ? pc(by[x].peakN, R0.peakN) : '—')).join(' | ')} | ${fmt(R0.reboundMS, 4)} | ${others.map((x) => (by[x] ? pc(by[x].reboundMS, R0.reboundMS) : '—')).join(' | ')} | ${fmt(R0.maxRateDeg, 2)} | ${others.map((x) => (by[x] ? fmt(by[x].maxRateDeg, 2) : '—')).join(' | ')} | ${R0.slideM == null ? '—' : fmt(1e3 * R0.slideM, 2)} | ${by[0.002] && R0.slideM != null ? sgn(1e3 * (by[0.002].slideM - R0.slideM), 2) : '—'} |`);
    }
    L.push('');
  }
  if (r.rotor) {
    L.push('### Rotor tables (F10): solver diagnostics, table vs direct BEMT, uniqueness, resolution', '');
    L.push(...provNote(r, 'rotor'));
    L.push('| preset | rotor | D × P (m) | nodes | annuli | max residual | nodes missing tol | unbracketed annuli | fallback failed | mean / max evals per annulus | table − direct, operating region: max ΔCT/CT0, ΔCQ/CQ0 (grid ×2) | whole grid: max ΔCT/CT0, ΔCQ/CQ0 (grid ×2) | whole grid, relative to max(local, static): ΔCT, ΔCQ | BEMT ×2 stations: max ΔCT/CT0, ΔCQ/CQ0 | multi-start max diff |');
    L.push('|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---|---|---:|');
    const pct = (x) => (x == null ? '—' : `${(100 * x).toFixed(2)} %`);
    let nNodes = 0, nMiss = 0, nUnb = 0, nTables = 0;
    for (const pr of r.rotor) for (const row of pr.rotors) {
      const d = row.diag;
      if (d && !row.shared) { nNodes += d.nodes; nMiss += d.nodesMissTol; nUnb += d.annuliUnbracketed; nTables++; }
      const c = row.cmp;
      L.push(`| ${row.preset} | ${row.rotor} | ${fmt(row.D, 3)} × ${fmt(row.pitch, 3)}${row.shared ? ' (same table as above)' : ''} | ${d ? d.nodes : '—'} | ${d ? d.annuli : '—'} | ${d ? d.maxResidual.toExponential(1) : '—'} | ${d ? d.nodesMissTol : '—'} | ${d ? d.annuliUnbracketed : '—'} | ${d ? d.annuliFallbackFailed : '—'} | ${d ? `${d.meanEvalPerAnnulus.toFixed(1)} / ${d.maxEvalPerAnnulus}` : '—'} | ${c ? `${pct(c.opMaxCT)}, ${pct(c.opMaxCQ)} (${pct(c.opMaxCT2)}, ${pct(c.opMaxCQ2)})` : ''} | ${c ? `${pct(c.maxErrCT)}, ${pct(c.maxErrCQ)} (${pct(c.maxErrCT2)}, ${pct(c.maxErrCQ2)})` : ''} | ${c ? `${pct(c.localMaxCT)}, ${pct(c.localMaxCQ)}` : ''} | ${c ? `${pct(c.bemt2MaxCT)}, ${pct(c.bemt2MaxCQ)}` : ''} | ${c ? c.uniqueMax.toExponential(1) : ''} |`);
    }
    L.push('', `Unique tables: ${nTables}, ${nNodes} nodes; nodes missing the ${ROTOR.BEMT_TOL ?? 1e-11} annulus tolerance: ${nMiss}; unbracketed annuli: ${nUnb}. "table − direct" compares the bilinear lookup with a direct annular BEMT solve at random points inside the full-weight grid: half in the operating region (−0.25 ≤ λc ≤ 0.3, μ ≤ 0.3), half anywhere up to λc = 1.5 (windmill / turbine state of stopped or slowly turning rotors, where |CT|, |CQ| grow ∝ λc² and the grid is 0.1–0.25 wide); "grid ×2" the same with λc/μ midpoints added; "BEMT ×2 stations" a direct solve with 32 radial × 24 half-azimuth stations against the default 16 × 12; "multi-start" direct solves from uniform initial inflow 0, 0.2 and −0.1 without continuation.`, '');
  }
  if (r.repro) {
    L.push('### Reproducibility', '');
    L.push(...provNote(r, 'repro'));
    for (const x of r.repro.resets) L.push(`- ${x.design} ${x.case}: fresh instance vs the same instance after reset(): ${x.identical ? '**identical**' : `**DIFFERENT** (Δ energy ${(x.dUsedJ / 3600).toExponential(2)} Wh, final t ${x.fresh.t} vs ${x.reset.t})`}`);
    L.push(`- worker count: inline vs 1 worker (two runs in sequence) ${r.repro.workers.inlineVsOne ? '**identical**' : '**DIFFERENT**'}; inline vs 2 workers ${r.repro.workers.inlineVsTwo ? '**identical**' : '**DIFFERENT**'}`, '');
  }
  return L;
}

if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === SELF) main().catch((e) => { console.error(e); process.exit(1); });
