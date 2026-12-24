// Fixed-wing (wing-borne) control-effector check: how much of the roll / pitch / yaw moment comes from the control
// surfaces and how much from DIFFERENTIAL rotor thrust, flown closed-loop (6-DOF plant, realistic sensors).
//
//   node scripts/fw-control-check.js [ids|main|all] [--policy auto|off|on|yaw] [--scenarios cruise,turn,climb,xwind,motorout]
//                                    [--seed K] [--workers N] [--sensors realistic|ideal] [--json out.json] [--quiet]
//                                    [--compare POLICY] [--out docs/verification]
//
//   --compare P  also fly every preset with policy P (e.g. 'on', the single weighted allocation that uses differential thrust
//                on every axis) and report the policy comparison next to the default.
//   --out DIR    write DIR/cruise-control.json (raw results + provenance) and the generated part of DIR/cruise-control.md
//                (between the GENERATED markers; hand-written text around them is kept).
//
// Scenarios (every preset, heading 0, takeoff to 40 m, front transition, airplane mode at the preset cruise speed):
//   cruise    calm steady cruise: 15 s settle after the FW entry, then a 20 s window
//   turn      30° bank coordinated turn (manual FW roll stick = rollMaxDeg = 30°): 6 s roll-in, 15 s window
//   climb     altitude step +10 m (TECS pitch/thrust response), 15 s window from the step
//   xwind     6.5 m/s crosswind from 90° with Dryden turbulence ('auto', W20 = 6.5 m/s), 30 s window after a 15 s settle
//   motorout  calm cruise, one running cruise rotor (the right rotor of a mirror pair) fails ('fail', src/sim/faults.js)
//             15 s after the FW entry; 20 s window from the failure (or until the controller leaves FW). Only designs whose
//             cruise thrust comes from a mirror pair (a single centre-line pusher has no thrust asymmetry to control).
//
// MOMENT SPLIT (the PLANT's actuator wrench, not the allocator's belief), at every control tick of a window, from the
// plant evaluation of that tick (physics.evaluate):
//   surfaces     M_surf = M_surfaces(δ) − M_surfaces(δ_surfaces = 0) at the same state, rotor wakes and wind (physics
//                surfacesWrench: the moment the control-surface deflections add — trim and manoeuvre alike)
//   differential M_diff = Σ_pairs Σ_k∈pair [ (hub_k × a_k)(T_k − T̄) − s_k (Q_m,k − Q̄_m) a_k ]: the moment of each mirror
//                pair's deviation from its mean thrust T̄ and mean motor torque Q̄_m (thrust lever arm + reaction torque,
//                spin-up torque J·Ω̇ included via Q_m). The symmetric (collective) part is not a control moment.
//   share        surface share of an axis = Σ|M_surf| / (Σ|M_surf| + Σ|M_diff|) over the window; both are also given as
//                mean |M| / R with R = I_aa·α_floor (the authority screen's airplane-mode floor, AUTHORITY_REQUIREMENTS:
//                5° attitude error at the reference fwRateBW·fwAttBW, 10°/s yaw-rate error at fwRateBW_z).
// Also per window: surface servo deflections (mean / rms / max |δ|, deg), thrust asymmetry of every running mirror pair
// (mean and max |T_R − T_L|, N and % of the pair mean), mean bus power, mean airspeed / sideslip, controller FW-policy
// diagnostics (controller.status.fwPolicy when present), mode at the end of the window and the controller events in it.

import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';
import { PRESETS, getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { Simulator } from '../src/sim/simulator.js';
import { MISSION_SENSORS } from '../src/analysis/tradestudy.js';
import { AUTHORITY_REQUIREMENTS } from '../src/analysis/authority.js';
import { rotorMirrorGroups } from '../src/control/effectiveness.js';
import { makeTrimContext, fwTrim } from '../src/analysis/trim.js';
import { vCross, qToEuler } from '../src/core/math.js';
import { provenance, provenanceLine } from './validate.js';

const DEG = Math.PI / 180;
export const SCENARIOS = ['cruise', 'turn', 'climb', 'xwind', 'motorout'];
const CALM = { tempC: 15, wind: { meanSpeed: 0, turbulence: 'none', gusts: [] } };
const XWIND = { tempC: 15, wind: { meanSpeed: 6.5, meanDirDeg: 90, turbulence: 'auto', gusts: [], seed: 12 } };

/** Running (cruise) mirror pairs and the right-hand rotor of the first one (the motor-out candidate). */
export function cruisePairs(model) {
  return rotorMirrorGroups(model).filter((g) => g.idx.length === 2 && g.idx.every((i) => model.rotors[i].fwMode !== 'off'));
}

/** Window accumulator of the effector split (see header). */
export function newWindow(sim) {
  const model = sim.plantModel;
  return {
    n: 0, t0: sim.state.t, sAbs: [0, 0, 0], dAbs: [0, 0, 0], sSum: [0, 0, 0], dSum: [0, 0, 0], dMax: [0, 0, 0], sMax: [0, 0, 0],
    servo: model.servos.map(() => ({ sum: 0, sq: 0, max: 0 })), pairs: cruisePairs(model).map((g) => ({ idx: g.idx, sum: 0, abs: 0, max: 0, mean: 0 })),
    P: 0, V: 0, beta: 0, betaSq: 0, rollAbs: 0, alt0: -sim.state.pos[2], altMin: Infinity, altMax: -Infinity, modes: {}, pol: {},
  };
}

/** Add one control tick (plant evaluation `ev` at state `s`) to the window. */
export function sampleWindow(W, sim, s, ev) {
  const model = sim.plantModel, phys = sim.physics, nS = model.servos.length;
  // surface control moment: deflected minus neutral surfaces at the same state, wakes and wind
  const all = model.surfaces.map((_, k) => k);
  const env = { rho: sim.envNow.rho, windNED: sim.envNow.windNED };
  const sv0 = Float64Array.from(s.servo);
  for (let j = 0; j < nS; j++) if (model.servos[j].kind !== 'tilt') sv0[j] = 0;
  const Ma = phys.surfacesWrench(s, env, s.servo, ev.rotorStates, all).M;
  const M0 = phys.surfacesWrench(s, env, sv0, ev.rotorStates, all).M;
  const Ms = [Ma[0] - M0[0], Ma[1] - M0[1], Ma[2] - M0[2]];
  // differential rotor moment of every mirror pair (all pairs: retiring lift rotors count while they still turn)
  const Md = [0, 0, 0];
  for (const g of rotorMirrorGroups(model)) {
    if (g.idx.length !== 2) continue;
    const [i, j] = g.idx, ri = ev.rotors[i], rj = ev.rotors[j];
    const Tm = 0.5 * (ri.T + rj.T), Qm = 0.5 * ((ri.Qm ?? ri.Q) + (rj.Qm ?? rj.Q));
    for (const k of g.idx) {
      const r = ev.rotors[k], sp = model.rotors[k].spin || 1, a = r.axis;
      const c = vCross(r.hub, a), dT = r.T - Tm, dQ = (r.Qm ?? r.Q) - Qm;
      for (let x = 0; x < 3; x++) Md[x] += c[x] * dT - sp * dQ * a[x];
    }
  }
  W.n++;
  for (let x = 0; x < 3; x++) {
    W.sAbs[x] += Math.abs(Ms[x]); W.dAbs[x] += Math.abs(Md[x]); W.sSum[x] += Ms[x]; W.dSum[x] += Md[x];
    W.sMax[x] = Math.max(W.sMax[x], Math.abs(Ms[x])); W.dMax[x] = Math.max(W.dMax[x], Math.abs(Md[x]));
  }
  for (let j = 0; j < nS; j++) {
    if (model.servos[j].kind === 'tilt') continue;
    const d = s.servo[j] / DEG, o = W.servo[j];
    o.sum += d; o.sq += d * d; o.max = Math.max(o.max, Math.abs(d));
  }
  for (const p of W.pairs) {
    const dT = ev.rotors[p.idx[0]].T - ev.rotors[p.idx[1]].T;
    p.sum += dT; p.abs += Math.abs(dT); p.max = Math.max(p.max, Math.abs(dT)); p.mean += 0.5 * (ev.rotors[p.idx[0]].T + ev.rotors[p.idx[1]].T);
  }
  W.P += ev.Pbus; W.V += ev.airspeed; W.beta += ev.beta / DEG; W.betaSq += (ev.beta / DEG) ** 2;
  W.rollAbs += Math.abs(qToEuler(s.q)[0]) / DEG;
  const alt = -s.pos[2];
  W.altMin = Math.min(W.altMin, alt); W.altMax = Math.max(W.altMax, alt);
  const mode = sim.ctrl.mode;
  W.modes[mode] = (W.modes[mode] || 0) + 1;
  const fp = sim.ctrl.status && sim.ctrl.status.fwPolicy;
  if (fp && fp.engage) {
    for (let x = 0; x < 3; x++) {
      const k = ['roll', 'pitch', 'yaw'][x];
      const e = fp.engage[x] ?? 0, rt = fp.ratio ? fp.ratio[x] : NaN;
      W.pol[k] = W.pol[k] || { sum: 0, max: 0, rSum: 0, rN: 0 };
      W.pol[k].sum += e; W.pol[k].max = Math.max(W.pol[k].max, e);
      if (Number.isFinite(rt)) { W.pol[k].rSum += rt; W.pol[k].rN++; }
    }
  }
}

/** Reduce a window to its report record. */
export function finishWindow(W, sim, extra = {}) {
  const model = sim.plantModel, n = Math.max(1, W.n);
  const I = model.inertia, fl = AUTHORITY_REQUIREMENTS.floorFw;
  const R = [0, 1, 2].map((k) => I[k][k] * fl[k]);
  const axes = {};
  ['roll', 'pitch', 'yaw'].forEach((name, x) => {
    const s = W.sAbs[x], d = W.dAbs[x];
    axes[name] = {
      surfShare: s + d > 1e-12 ? s / (s + d) : null,
      surfMeanAbsNm: s / n, diffMeanAbsNm: d / n, surfMeanNm: W.sSum[x] / n, diffMeanNm: W.dSum[x] / n,
      surfMaxNm: W.sMax[x], diffMaxNm: W.dMax[x], reqNm: R[x], diffMeanAbsOverReq: d / n / R[x], surfMeanAbsOverReq: s / n / R[x],
      ...(W.pol[name] ? { stage2Mean: W.pol[name].sum / n, stage2Max: W.pol[name].max, authRatioMean: W.pol[name].rN ? W.pol[name].rSum / W.pol[name].rN : null } : {}),
    };
  });
  const servos = {};
  model.servos.forEach((sv, j) => {
    if (sv.kind === 'tilt') return;
    const o = W.servo[j];
    servos[sv.name] = { meanDeg: o.sum / n, rmsDeg: Math.sqrt(o.sq / n), maxAbsDeg: o.max, limitDeg: Math.min(-sv.min, sv.max) / DEG };
  });
  const pairs = W.pairs.map((p) => {
    const mean = p.mean / n;
    return { rotors: p.idx.map((i) => model.rotors[i].name), meanThrustN: mean, meanDiffN: p.sum / n, meanAbsDiffN: p.abs / n, maxAbsDiffN: p.max,
      meanAbsDiffPct: mean > 0.5 ? (100 * p.abs) / n / mean : null, maxAbsDiffPct: mean > 0.5 ? (100 * p.max) / mean : null };
  });
  return {
    samples: W.n, duration: sim.state.t - W.t0, axes, servos, pairs,
    powerW: W.P / n, airspeed: W.V / n, betaMeanDeg: W.beta / n, betaRmsDeg: Math.sqrt(W.betaSq / n), rollAbsMeanDeg: W.rollAbs / n,
    altLossM: W.alt0 - W.altMin, altGainM: W.altMax - W.alt0, modes: W.modes, endMode: sim.ctrl.mode, ...extra,
  };
}

function stepUntil(sim, cond, tMax, sampler) {
  const t1 = sim.state.t + tMax;
  while (!sim.crashed && sim.state.t < t1) {
    const s = sim.state, ev0 = sim.lastEval;
    sim.stepOnce();
    if (sampler && sim.lastEval !== ev0) sampler(s, sim.lastEval);
    if (cond && cond()) return true;
  }
  return false;
}

/** Take off, transition (heading 0) and settle in FW; returns false if FW was not reached. */
function toFw(sim, settle) {
  sim.command('takeoff', { alt: 40 });
  if (!stepUntil(sim, () => sim.ctrl.mode === 'hover', 60)) return false;
  stepUntil(sim, null, 3);
  sim.ctrl.command('front', { heading: 0 });
  if (!stepUntil(sim, () => sim.ctrl.mode === 'fw', 90)) return false;
  sim._tFw = sim.state.t;
  stepUntil(sim, null, settle);
  return sim.ctrl.mode === 'fw';
}

function makeSim(presetId, env, opts, faults) {
  const model = buildVehicle(getPreset(presetId));
  if (opts.policy) model.control.fwDiffThrust = opts.policy;
  if (opts.control) Object.assign(model.control, opts.control);
  const sim = new Simulator(model, { env, sensors: opts.sensors === 'ideal' ? 'ideal' : { ...MISSION_SENSORS }, seed: 1 + (opts.seed || 0), missionType: 'transition-test', faults });
  sim.setMission('manual');
  sim.start();
  return sim;
}

function evts(sim, t0) {
  return sim.events.filter((e) => e.t >= t0 && !/mission-item/.test(e.type)).map((e) => `${e.type}@${e.t.toFixed(1)}${e.reason ? ':' + e.reason : ''}`);
}

/**
 * Cruise trim vs flown steady cruise: analysis/trim.fwTrim (same policy) at the window's mean airspeed and the state of
 * charge at its end; returns per-surface trim and flown mean deflections (deg), powers and the trim's policy report.
 */
export function trimVsFlight(presetId, w, sim, opts = {}) {
  const model = buildVehicle(getPreset(presetId));
  if (opts.policy) model.control.fwDiffThrust = opts.policy;
  if (opts.control) Object.assign(model.control, opts.control);
  const soc = sim.lastEval && Number.isFinite(sim.lastEval.soc) ? sim.lastEval.soc : 0.9;
  const ctx = makeTrimContext(model, { soc, heightAGL: -sim.state.pos[2] });
  const tr = fwTrim(ctx, w.airspeed);
  const surf = {};
  for (const [name, deg] of Object.entries(tr.surfaceDeg || {})) surf[name] = { trimDeg: deg, flownDeg: w.servos[name]?.meanDeg ?? null };
  return { V: w.airspeed, soc, feasible: tr.feasible, status: tr.status, trimPowerW: tr.Pbus, flownPowerW: w.powerW, thetaDeg: tr.theta / DEG, surfaces: surf, fwPolicy: tr.fwPolicy };
}

/** Fly the selected scenarios of one preset; returns { preset, policy, windows, notes }. */
export function flyPreset(presetId, opts = {}) {
  const want = new Set(opts.scenarios || SCENARIOS);
  const out = { preset: presetId, policy: opts.policy ?? 'preset', windows: {}, notes: [] };
  const win = (sim, name, dur, cond, extra = {}) => {
    const W = newWindow(sim), t0 = sim.state.t;
    stepUntil(sim, cond || null, dur, (s, ev) => sampleWindow(W, sim, s, ev));
    out.windows[name] = finishWindow(W, sim, { events: evts(sim, t0), crashed: sim.crashed, ...extra });
  };
  if (want.has('cruise') || want.has('turn') || want.has('climb')) {
    const sim = makeSim(presetId, CALM, opts);
    if (!toFw(sim, 15)) out.notes.push(`calm: FW not reached (mode ${sim.ctrl.mode}${sim.crashed ? ', crashed: ' + sim.crashReason : ''})`);
    else {
      if (want.has('cruise')) {
        win(sim, 'cruise', 20);
        out.trim = trimVsFlight(presetId, out.windows.cruise, sim, opts);
      }
      if (want.has('turn')) {
        sim.setManual({ roll: 1, pitch: 0, yaw: 0, throttle: 0 });
        stepUntil(sim, null, 6);
        win(sim, 'turn', 15, () => sim.ctrl.mode !== 'fw');
        sim.setManual(null);
        const v = sim.lastSensors ? sim.lastSensors.vel : sim.state.vel, p = (sim.lastSensors || sim.state).pos, sp = Math.hypot(v[0], v[1]) || 1;
        sim.ctrl.command('fw', { line: { start: [p[0], p[1]], dir: [v[0] / sp, v[1] / sp] }, loiter: null });
        stepUntil(sim, null, 8);
      }
      if (want.has('climb') && sim.ctrl.mode === 'fw') {
        const h = sim.ctrl.fwSp?.hSp ?? -sim.state.pos[2];
        sim.ctrl.command('fw', { hSp: h + 10 });
        win(sim, 'climb', 15, () => sim.ctrl.mode !== 'fw');
      }
    }
  }
  if (want.has('xwind')) {
    const sim = makeSim(presetId, XWIND, opts);
    if (!toFw(sim, 15)) out.notes.push(`xwind: FW not reached (mode ${sim.ctrl.mode}${sim.crashed ? ', crashed: ' + sim.crashReason : ''})`);
    else win(sim, 'xwind', 30);
  }
  if (want.has('motorout')) {
    const m0 = buildVehicle(getPreset(presetId));
    const pairs = cruisePairs(m0);
    if (!pairs.length) out.notes.push('motorout: no running mirror pair in cruise (single centre-line cruise rotor): not applicable');
    else {
      const rotor = pairs[0].idx[0];
      const sim = makeSim(presetId, CALM, opts, [{ rotor, kind: 'fail', at: { phase: 'cruise', after: 15 } }]);
      if (!toFw(sim, 14.9)) out.notes.push(`motorout: FW not reached (mode ${sim.ctrl.mode})`);
      else {
        stepUntil(sim, () => sim.faults.some((f) => f.fired), 2);
        win(sim, 'motorout', 20, () => sim.ctrl.mode !== 'fw', { failedRotor: m0.rotors[rotor].name });
        // what happened after: 25 s more (back transition / quad-chute / crash)
        const t0 = sim.state.t;
        stepUntil(sim, null, 25);
        out.windows.motorout.after = { events: evts(sim, t0), endMode: sim.ctrl.mode, crashed: sim.crashed, crashReason: sim.crashReason };
      }
    }
  }
  return out;
}

// ------------------------------------------------------------------------------------------------ CLI
const fmtPct = (x) => (x == null ? '   —' : `${(100 * x).toFixed(0).padStart(3)}%`);
const f1 = (x, d = 1) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(d));

export function printTable(results) {
  const lines = [];
  lines.push('preset           window    surf share R/P/Y     |Mdiff|/R R/P/Y        pair |ΔT| mean/max (N, %)        P (W)   V    β rms  servos max|δ| (deg)');
  for (const r of results) {
    for (const [w, x] of Object.entries(r.windows)) {
      const a = x.axes;
      const sh = ['roll', 'pitch', 'yaw'].map((k) => fmtPct(a[k].surfShare)).join(' ');
      const dr = ['roll', 'pitch', 'yaw'].map((k) => f1(a[k].diffMeanAbsOverReq, 3).padStart(6)).join(' ');
      const pr = x.pairs.map((p) => `${f1(p.meanAbsDiffN, 2)}/${f1(p.maxAbsDiffN, 2)} (${f1(p.meanAbsDiffPct, 1)}/${f1(p.maxAbsDiffPct, 1)}%)`).join('; ') || '—';
      const sv = Object.entries(x.servos).map(([n, o]) => `${n.replace(/aileron|elevator|rudder|ruddervator|elevon|flaperon|flap/, (m) => m.slice(0, 3))}:${f1(o.maxAbsDeg)}`).join(' ');
      const pol = a.yaw.stage2Mean != null ? `  stage2 R/P/Y ${['roll', 'pitch', 'yaw'].map((k) => f1(a[k].stage2Mean, 2)).join('/')} auth ${['roll', 'pitch', 'yaw'].map((k) => f1(a[k].authRatioMean, 1)).join('/')}` : '';
      lines.push(`${r.preset.padEnd(16)} ${w.padEnd(9)} ${sh}   ${dr}   ${pr.padEnd(34)} ${f1(x.powerW).padStart(6)} ${f1(x.airspeed).padStart(5)} ${f1(x.betaRmsDeg, 2).padStart(5)}  ${sv}${x.endMode !== 'fw' ? `  END:${x.endMode}` : ''}${x.events.length ? '  ev:' + x.events.join(',') : ''}${pol}`);
    }
    if (r.trim) {
      const t = r.trim, sv = Object.entries(t.surfaces).map(([n, o]) => `${n.replace(/aileron|elevator|rudder|ruddervator|elevon|flaperon|flap/, (m) => m.slice(0, 3))}:${f1(o.trimDeg, 2)}/${f1(o.flownDeg, 2)}`).join(' ');
      lines.push(`${r.preset.padEnd(16)} trim@${f1(t.V, 1)} m/s ${t.feasible ? 'feasible' : t.status}: P trim/flown ${f1(t.trimPowerW)}/${f1(t.flownPowerW)} W (${f1(100 * (t.flownPowerW / t.trimPowerW - 1), 1)} %), δ trim/flown (deg) ${sv}, differential ${t.fwPolicy ? t.fwPolicy.diff : '—'}`);
    }
    for (const n of r.notes) lines.push(`${r.preset.padEnd(16)} note: ${n}`);
  }
  return lines.join('\n');
}

// ------------------------------------------------------------------------------------------------ markdown report
const AX = ['roll', 'pitch', 'yaw'];
const pctS = (x) => (x == null || !Number.isFinite(x) ? '—' : `${(100 * x).toFixed(0)}`);
const shortSv = (n) => n.replace(/aileron|elevator|rudder|ruddervator|elevon|flaperon|flap/, (m) => m.slice(0, 4));
function maxServo(x) {
  const e = Object.entries(x.servos || {});
  if (!e.length) return '—';
  const [n, o] = e.reduce((a, b) => (b[1].maxAbsDeg > a[1].maxAbsDeg ? b : a));
  return `${f1(o.maxAbsDeg, 1)} (${shortSv(n)}; limit ${f1(o.limitDeg, 0)})`;
}
function pairTxt(x) { return x.pairs?.length ? x.pairs.map((p) => `${f1(p.meanAbsDiffN, 2)} / ${f1(p.maxAbsDiffN, 2)}`).join('; ') : 'no pair'; }
function endTxt(x) { return `${x.endMode}${x.crashed ? ' (crashed)' : ''}${x.events?.length ? `; ${x.events.join(', ')}` : ''}${x.after ? `; after +25 s: ${x.after.endMode}${x.after.crashed ? ` crashed (${x.after.crashReason})` : ''}${x.after.events?.length ? ` [${x.after.events.join(', ')}]` : ''}` : ''}`; }

export function cruiseControlMarkdown(main, cmp, meta) {
  const L = [];
  L.push(`Generated ${meta.generated.slice(0, 10)} by \`${meta.command}\` (${f1(meta.wallS, 0)} s wall; sensors ${meta.opts.sensors}, seed ${meta.opts.seed}).`, '');
  if (meta.provenance) L.push(provenanceLine(meta.provenance), '');
  L.push(`Policy flown: **${main.policyLabel}**${cmp ? `; comparison: **${cmp.policyLabel}**` : ''}. Surface share = Σ|M_surf| / (Σ|M_surf| + Σ|M_diff|) over the window, from the PLANT's actuator wrench (see the script header). |M_diff|/R = mean differential-thrust moment over the airplane-mode requirement R = I·α_floor. Stage 2 = mean engagement of the differential-thrust stage reported by the controller (0 = surfaces only, 1 = fully engaged). Pair |ΔT| = mean / max thrust difference within each running mirror pair (N).`, '');
  L.push('### Effector split per scenario', '');
  L.push('| Preset | Window | Surface share R / P / Y (%) | \\|M_diff\\|/R R / P / Y | Stage 2 R / P / Y | Pair \\|ΔT\\| mean / max (N) | P (W) | V (m/s) | β rms (°) | Max \\|δ\\| (°) | End mode / events |');
  L.push('|---|---|---|---|---|---|---:|---:|---:|---|---|');
  for (const r of main.results) {
    for (const [w, x] of Object.entries(r.windows)) {
      const a = x.axes;
      L.push(`| ${r.preset} | ${w} | ${AX.map((k) => pctS(a[k].surfShare)).join(' / ')} | ${AX.map((k) => f1(a[k].diffMeanAbsOverReq, 3)).join(' / ')} | ${a.yaw.stage2Mean != null ? AX.map((k) => f1(a[k].stage2Mean, 2)).join(' / ') : '—'} | ${pairTxt(x)} | ${f1(x.powerW, 1)} | ${f1(x.airspeed, 1)} | ${f1(x.betaRmsDeg, 2)} | ${maxServo(x)} | ${endTxt(x)} |`);
    }
    for (const n of r.notes) L.push(`| ${r.preset} | note | ${n} | | | | | | | | |`);
  }
  L.push('');
  L.push('### Cruise trim vs flight (calm, 20 s window)', '');
  L.push('| Preset | V (m/s) | P trim / flown (W) | Δ | Surfaces trim / flown mean (°) | Trim differential thrust |', '|---|---:|---:|---:|---|---|');
  for (const r of main.results) {
    const t = r.trim;
    if (!t) { L.push(`| ${r.preset} | — | — | — | no calm cruise window | — |`); continue; }
    const sv = Object.entries(t.surfaces).map(([n, o]) => `${shortSv(n)} ${f1(o.trimDeg, 2)} / ${f1(o.flownDeg, 2)}`).join('; ');
    L.push(`| ${r.preset} | ${f1(t.V, 2)} | ${f1(t.trimPowerW, 1)} / ${f1(t.flownPowerW, 1)} | ${t.trimPowerW > 0 ? `${(100 * (t.flownPowerW / t.trimPowerW - 1)).toFixed(2)} %` : '—'} | ${sv || '—'} | ${t.fwPolicy ? (typeof t.fwPolicy.diff === 'string' ? t.fwPolicy.diff : JSON.stringify(t.fwPolicy.diff)) : '—'} |`);
  }
  L.push('', 'Flown power is the window mean (it includes small climb / acceleration terms); trim is fwTrim at the window\'s mean airspeed and end-of-window state of charge, same policy.', '');
  if (cmp) {
    L.push(`### Policy comparison: ${main.policyLabel} vs ${cmp.policyLabel}`, '');
    L.push(`| Preset | Window | Surface share yaw (%) | Pair \\|ΔT\\| mean (N) | P (W) | β rms (°) | End mode |`, '|---|---|---|---|---|---|---|');
    for (const r of main.results) {
      const c = cmp.results.find((x) => x.preset === r.preset);
      for (const [w, x] of Object.entries(r.windows)) {
        const y = c?.windows?.[w];
        if (!y) { L.push(`| ${r.preset} | ${w} | ${pctS(x.axes.yaw.surfShare)} / — | ${pairTxt(x)} / — | ${f1(x.powerW, 1)} / — | ${f1(x.betaRmsDeg, 2)} / — | ${x.endMode} / — |`); continue; }
        const dp = x.powerW > 0 && y.powerW > 0 ? ` (${(100 * (x.powerW / y.powerW - 1)).toFixed(2)} %)` : '';
        L.push(`| ${r.preset} | ${w} | ${pctS(x.axes.yaw.surfShare)} / ${pctS(y.axes.yaw.surfShare)} | ${x.pairs?.length ? x.pairs.map((p) => f1(p.meanAbsDiffN, 2)).join('; ') : '—'} / ${y.pairs?.length ? y.pairs.map((p) => f1(p.meanAbsDiffN, 2)).join('; ') : '—'} | ${f1(x.powerW, 1)} / ${f1(y.powerW, 1)}${dp} | ${f1(x.betaRmsDeg, 2)} / ${f1(y.betaRmsDeg, 2)} | ${x.endMode}${x.after ? `→${x.after.endMode}` : ''} / ${y.endMode}${y.after ? `→${y.after.endMode}` : ''} |`);
      }
    }
    L.push('', `Values: ${main.policyLabel} / ${cmp.policyLabel}; Δ P is ${main.policyLabel} relative to ${cmp.policyLabel}.`, '');
  }
  return L.join('\n') + '\n';
}

function writeGenerated(file, body) {
  const B = '<!-- BEGIN GENERATED (scripts/fw-control-check.js) -->', E = '<!-- END GENERATED -->';
  const gen = `${B}\n${body}${E}\n`;
  let text = gen;
  if (fs.existsSync(file)) {
    const old = fs.readFileSync(file, 'utf8');
    const i = old.indexOf(B), j = old.indexOf(E);
    if (i >= 0 && j > i) text = old.slice(0, i) + gen + old.slice(j + E.length).replace(/^\n/, '');
  }
  fs.writeFileSync(file, text);
}

async function flyAll(ids, opts, nW, t0, quiet) {
  const results = new Array(ids.length);
  let next = 0;
  await new Promise((resolve, reject) => {
    let live = 0;
    const launch = () => {
      if (next >= ids.length) { if (live === 0) resolve(); return; }
      const k = next++;
      live++;
      const w = new Worker(fileURLToPath(import.meta.url), { workerData: { id: ids[k], opts } });
      w.on('message', (m) => { results[k] = m; if (!quiet) console.error(`  ${ids[k]} [${opts.policy ?? 'preset'}] done (${((Date.now() - t0) / 1000).toFixed(0)} s)`); });
      w.on('error', reject);
      w.on('exit', () => { live--; launch(); });
    };
    for (let i = 0; i < nW; i++) launch();
  });
  return results;
}

async function main() {
  const args = process.argv.slice(2);
  const flag = (name) => { const i = args.indexOf(`--${name}`); return i >= 0 ? (args[i + 1] && !args[i + 1].startsWith('--') ? args[i + 1] : true) : null; };
  const valued = new Set(['--policy', '--scenarios', '--seed', '--workers', '--sensors', '--json', '--compare', '--out']);
  const sel = args.find((a, i) => !a.startsWith('--') && !(i > 0 && valued.has(args[i - 1]))) || 'all';
  const ids = sel === 'all' ? PRESETS.map((p) => p.id) : sel === 'main' ? ['tilt-2p2', 'quadplane', 'tailsitter-quad'] : sel.split(',');
  const opts = {
    policy: flag('policy') && flag('policy') !== true ? flag('policy') : undefined,
    scenarios: flag('scenarios') && flag('scenarios') !== true ? flag('scenarios').split(',') : SCENARIOS,
    seed: Number(flag('seed') || 0), sensors: flag('sensors') || 'realistic',
  };
  const nW = Math.max(1, Math.min(ids.length, Number(flag('workers') || Math.min(2, os.cpus().length))));
  const t0 = Date.now();
  const prov = provenance({ presets: ids, policy: opts.policy ?? 'preset', scenarios: opts.scenarios, seed: opts.seed, sensors: opts.sensors }, { entries: ['scripts/fw-control-check.js'] });
  const results = await flyAll(ids, opts, nW, t0, flag('quiet'));
  const cmpPolicy = flag('compare') && flag('compare') !== true ? flag('compare') : null;
  const cmpResults = cmpPolicy ? await flyAll(ids, { ...opts, policy: cmpPolicy }, nW, t0, flag('quiet')) : null;
  const wallS = (Date.now() - t0) / 1000;
  console.log(`FW effector check, policy ${opts.policy ?? 'preset default'}, sensors ${opts.sensors}, seed ${opts.seed} (${wallS.toFixed(0)} s)`);
  console.log(printTable(results));
  if (cmpResults) { console.log(`\ncomparison policy ${cmpPolicy}`); console.log(printTable(cmpResults)); }
  const doc = { generated: new Date().toISOString(), provenance: prov, wallS, opts, results, compare: cmpResults ? { policy: cmpPolicy, results: cmpResults } : null };
  const j = flag('json');
  if (j && j !== true) fs.writeFileSync(j, JSON.stringify(doc, null, 1));
  const outDir = flag('out') && flag('out') !== true ? path.resolve(process.cwd(), flag('out')) : null;
  if (outDir) {
    fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, 'cruise-control.json'), JSON.stringify(doc, null, 1) + '\n');
    const label = (pol) => (pol ? `'${pol}'` : "preset default (control.fwDiffThrust, 'auto' on every preset)");
    const md = cruiseControlMarkdown({ policyLabel: label(opts.policy), results }, cmpResults ? { policyLabel: label(cmpPolicy), results: cmpResults } : null,
      { generated: doc.generated, command: prov.command, wallS, opts, provenance: prov });
    writeGenerated(path.join(outDir, 'cruise-control.md'), md);
    console.error(`wrote ${path.relative(process.cwd(), path.join(outDir, 'cruise-control.md'))} and cruise-control.json`);
  }
}

if (!isMainThread && workerData && workerData.id) {
  parentPort.postMessage(flyPreset(workerData.id, workerData.opts));
} else if (isMainThread && process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((e) => { console.error(e); process.exit(2); });
}
