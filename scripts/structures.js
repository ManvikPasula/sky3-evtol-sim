// E11 PRELIMINARY STRUCTURES + MANUFACTURABILITY RUBRIC of the tilt-2p2 motor-placement study (PLAN.md §5).
// PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27).
//
//   node scripts/structures.js [--ids a,b] [--flights] [--flights-file F] [--campaign F] [--no-fixed-point] [--no-write]
//   node scripts/structures.js --figures-only        (redraws docs/placement-study/figures/structures-*.svg, manufacturing-*.svg)
//
// For every placement design (11 primary + the sensitivities) it computes the simulator inputs (static thrust at
// 15 °C / full SOC, hover / max rpm, cruise strip loads, V_max), runs src/analysis/structures.js (load cases LC1–LC6,
// margins, deflections, modes vs 1P / 2P and the controller bandwidth, the fixed whirl screen, tilt-hinge moments,
// re-sizing → structure.wingFactor, tube walls, harness routing → harness mass), the one-at-a-time perturbations
// (±20 % per material class, ±50 % servo stiffness, ±50 % D-box GJ), the BOM / part graph and the fixed rubric with
// its 22 weight perturbations, and a fixed-point check with the proposed hooks applied.
// Hinge moments (LC6, sim side): --campaign F reads every run with servoLoads from a campaign results JSON: the deciding
// basis is the 99.9th percentile over all flown runs (PLAN §5.1, D4 item 11: group S kept); the basis without group S
// is carried beside it for information (post-hoc), and both are checked against the hinge-referred and the bare rated
// torque (D4 item 10). It also compares the flown loads with the limit cases (scripts/placement-flown-loads.js). The
// pre-campaign calm transition flights of the previous structures.json are kept for comparison. Without --campaign:
// one calm transition-test flight per primary design (--flights re-flies them; by default the stored ones are reused).
// Writes docs/placement-study/structures.json and structures.md. Cost ≈ 1 s per design + ≈ 20 s per flight.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle, tiltClearanceSweep } from '../src/vehicle/builder.js';
import { PLACEMENTS, PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS, PLACEMENT_REF } from '../src/vehicle/placements.js';
import { runMission } from '../src/sim/simulator.js';
import {
  STRUCTURES_LABEL, STRUCTURES_VERSION, MATERIALS, MATERIAL_CLASSES, FACTORS, LOADS, ASSUMPTIONS, MUST_MEASURE, RUBRIC, PRICES, ASSEMBLY_TIMES,
  structuresInputs, analyzeStructures, harnessHook, buildBOM, rubricProxies, scoreRubric, rubricWeightSensitivity, landingFactor, tubeSection,
} from '../src/analysis/structures.js';
import { provenance, provenanceLine } from './validate.js';
import { readResults, campaignHingeSamples, campaignHingeBases, analyzeFlownLoads, EXCLUDED_GROUPS } from './placement-flown-loads.js';
import { svgDoc, niceTicks } from './campaign-report.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const OUT_DIR = path.join(ROOT, 'docs/placement-study');
const OUT_JSON = path.join(OUT_DIR, 'structures.json');
const OUT_MD = path.join(OUT_DIR, 'structures.md');
const OUT_MFG_JSON = path.join(OUT_DIR, 'manufacturability.json');
const OUT_MFG_MD = path.join(OUT_DIR, 'manufacturability.md');
const HARNESS_X0 = 0.10;    // placements.js HOOKS0.harnessX (the station is irrelevant when harnessKg = 0)

const argv = process.argv.slice(2);
const arg = (k) => { const i = argv.indexOf(k); return i >= 0 ? argv[i + 1] : null; };
const has = (k) => argv.includes(k);
const IDS = arg('--ids') ? arg('--ids').split(',') : [...PLACEMENT_IDS, ...PLACEMENT_SENSITIVITY_IDS];
if (!IDS.includes('ref')) IDS.unshift('ref');
const PRIMARY = PLACEMENT_IDS.filter((id) => IDS.includes(id));

const t0 = Date.now();
const log = (...a) => console.log(`[${((Date.now() - t0) / 1000).toFixed(0)} s]`, ...a);
const prev = fs.existsSync(OUT_JSON) ? (() => { try { return JSON.parse(fs.readFileSync(OUT_JSON, 'utf8')); } catch { return null; } })() : null;
if (has('--figures-only')) {   // redraw the SVG figures from structures.json / manufacturability.json (no analysis)
  const written = writeFigures(JSON.parse(fs.readFileSync(OUT_JSON, 'utf8')), JSON.parse(fs.readFileSync(OUT_MFG_JSON, 'utf8')));
  log(`wrote ${written.map((q) => path.relative(ROOT, q)).join(', ')}`);
  process.exit(0);
}

// ---------------------------------------------------------------------------------------------- models and inputs
const models = {}, inputs = {};
for (const id of IDS) {
  models[id] = buildVehicle(getPreset(`tilt-2p2@${id}`));
  inputs[id] = structuresInputs(models[id]);
}
log(`inputs for ${IDS.length} designs`);

// ---------------------------------------------------------------------------------------------- hinge moments (sim side)
let hingeSource, hingeFlights = {}, hingeBasis = null, campaignRecords = null;
const hingeSim = {}, hingeSimInfo = {};
function flyHinge(id) {
  const m = buildVehicle(getPreset(`tilt-2p2@${id}`));
  const ts = Date.now();
  const { summary } = runMission(m, { env: { tempC: 15, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } }, missionType: 'transition-test', maxTime: 300 });
  return { wallS: (Date.now() - ts) / 1000, simTime: summary.simTime, finished: summary.finished, crashed: summary.crashed, status: summary.resultStatus?.status ?? null, servoLoads: summary.servoLoads || [] };
}
const FLOWN = !!arg('--campaign');
if (FLOWN) {
  // the campaign results (results.jsonl lines: resultLine, metrics.servoLoads; or cache records). PLAN D4 item 11: the
  // deciding basis keeps every flown run (§5.1 "over all flown runs", group S included); the basis without group S
  // (scripts/placement-flown-loads.js EXCLUDED_GROUPS) is post-hoc and carried for information. Fallback for other
  // JSON layouts: every object carrying servoLoads and a design id (one basis).
  const recs = readResults(arg('--campaign'));
  campaignRecords = recs;
  const hb = campaignHingeBases(recs, IDS);
  for (const [id, v] of Object.entries(hb.deciding.samples)) hingeSim[id] = v;
  for (const [id, v] of Object.entries(hb.info.samples)) hingeSimInfo[id] = v;
  if (!hb.deciding.runs) {
    let j = null;
    try { j = JSON.parse(fs.readFileSync(arg('--campaign'), 'utf8')); } catch { j = recs; }
    const walk = (o, design) => {
      if (!o || typeof o !== 'object') return;
      const d0 = o.design ?? o.preset ?? o.fields?.design ?? design;
      if (Array.isArray(o.servoLoads)) {
        const d = String(d0 ?? o.id ?? '');
        const id = d.includes('@') ? d.split('@')[1] : d === 'tilt-2p2' ? 'ref' : d;
        if (IDS.includes(id)) for (const s of o.servoLoads) (hingeSim[id] ||= []).push({ name: s.name, peakHingeNm: s.peakHingeNm, stallNm: s.stallNm });
      }
      for (const v of Array.isArray(o) ? o : Object.values(o)) if (v && typeof v === 'object') walk(v, d0);
    };
    walk(j, null);
  }
  hingeBasis = { deciding: { runs: hb.deciding.runs, groups: 'all flown runs (group S kept)', rule: 'PLAN §5.1 LC6, D4 item 11 (deciding)' }, info: { runs: hb.info.runs, excludedGroups: [...EXCLUDED_GROUPS], excludedRuns: hb.info.excludedRuns, rule: 'D4 item 11 (post-hoc, information)' } };
  // [fixed data] PLAN D5 item 1: the campaign after the E10 swirl fix. The swirl-off records carried over to the fixed
  // code's cache tag carry provenance.carriedBy 'PLAN D5 item 1' or, after the second carry-over of D6 item 1,
  // 'PLAN D5 item 1, D6 item 1' (scripts/placement-carry-over.js); the swirl-on cells were flown again. The largest group S per-run peak of each servo (all S runs, and the E10 swirl-on runs) shows
  // whether a sensitivity / model-form run sets the deciding basis.
  const raw = fs.readFileSync(arg('--campaign'), 'utf8');
  const carried = (raw.match(/"carriedBy"\s*:\s*"PLAN D5 item 1[",]/g) || []).length;
  const lines = raw.trim() ? raw.trim().split('\n').length : 0;
  const groupS = {}, groupSLoadG = {};
  for (const r of recs) {
    if (r.group !== 'S' || r.method !== 'flown' || !IDS.includes(r.id)) continue;
    if (!r.metrics?.crashed && Number.isFinite(r.metrics?.maxLoadG)) groupSLoadG[r.id] = Math.max(groupSLoadG[r.id] ?? r.metrics.maxLoadG, r.metrics.maxLoadG);
    if (!Array.isArray(r.metrics?.servoLoads)) continue;
    const swirl = /^swirl on\b/.test(String(r.scenario ?? ''));
    for (const s of r.metrics.servoLoads) {
      const v = Math.abs(s.peakHingeNm), q = ((groupS[r.id] ||= {})[s.name] ||= { runs: 0, maxNm: null, swirlOnRuns: 0, swirlOnMaxNm: null });
      if (!Number.isFinite(v)) continue;
      q.runs++; q.maxNm = Math.max(q.maxNm ?? v, v);
      if (swirl) { q.swirlOnRuns++; q.swirlOnMaxNm = Math.max(q.swirlOnMaxNm ?? v, v); }
    }
  }
  if (carried) hingeBasis.fixedData = { rule: 'PLAN D5 items 1–2 (E10 swirl fix; the pre-registered deciding basis stands)', record: 'results/swirl-fix.md', resultLines: lines, carriedByD5Item1: carried, flownUnderFixedTag: lines - carried, groupSPeaks: groupS, groupSMaxLoadGNoCrash: groupSLoadG };
  hingeSource = `campaign file ${path.relative(ROOT, arg('--campaign'))}: 99.9th percentile of the per-run peak hinge moment over all flown runs${hb.deciding.runs ? ` (${hb.deciding.runs} runs, group ${EXCLUDED_GROUPS.join(', ')} kept: deciding, PLAN §5.1 / D4 item 11; information basis without group ${EXCLUDED_GROUPS.join(', ')}: ${hb.info.runs} runs, post-hoc)` : ''}`;
  // the pre-campaign calm transition flights stay in structures.json for comparison (not re-flown)
  if (prev?.hingeFlights) hingeFlights = prev.hingeFlights;
} else {
  const file = arg('--flights-file');
  if (file) hingeFlights = JSON.parse(fs.readFileSync(file, 'utf8'));
  else if (!has('--flights') && prev?.hingeFlights) hingeFlights = prev.hingeFlights;
  for (const id of PRIMARY) {
    if (!hingeFlights[id] || has('--flights')) { log(`flying ${id} (transition-test, calm)`); hingeFlights[id] = flyHinge(id); }
    hingeSim[id] = (hingeFlights[id].servoLoads || []).map((s) => ({ name: s.name, peakHingeNm: s.peakHingeNm, stallNm: s.stallNm }));
  }
  hingeSource = 'PRELIMINARY: one calm transition-test flight per primary design (takeoff, hover, front transition, cruise, back transition, landing); replaced by the 99.9th percentile over the study campaign (--campaign)';
}
// [flown] marks every report item the campaign data change (structures.md §0.4 lists them)
const FL = FLOWN ? ' **[flown]**' : '', FLB = FLOWN ? ' [flown]' : '';   // FLB inside bold text
// [fixed data] marks what changes on the campaign after the E10 swirl fix (PLAN D5 item 1: swirl-off records carried
// over, swirl-on cells re-flown) and with the lead decisions on it (D5 items 2 and 5); structures.md §0.4 lists them
const FIXED = !!hingeBasis?.fixedData;
const FX = FIXED ? ' **[fixed data]**' : '', FXB = FIXED ? ' [fixed data]' : '';
// [fixed data] the deciding values before the fix: reported once (structures.md §0.2 (5)) as a superseded artefact of
// the E10 defect (PLAN D5 item 2). They are read from results/swirl-fix.json (hingeBasis), which documents the fix.
function supersededPreFix() {
  const p = path.join(OUT_DIR, 'results/swirl-fix.json');
  if (!FIXED || !fs.existsSync(p)) return null;
  try {
    const hb = JSON.parse(fs.readFileSync(p, 'utf8')).hingeBasis, b = hb?.counts?.before?.d;
    if (!hb?.rows?.length || !b) return null;
    const ok = (r) => Number.isFinite(r.before?.deciding?.q999Nm) && Number.isFinite(r.after?.deciding?.q999Nm);
    const raised = hb.rows.filter((r) => ok(r) && r.before.deciding.q999Nm > 1.005 * r.after.deciding.q999Nm);
    const far = raised.filter((r) => r.before.deciding.q999Nm > 2 * r.after.deciding.q999Nm), near = raised.filter((r) => !far.includes(r));
    const des = (rs) => [...new Set(rs.map((r) => r.design))];
    const farPod = far.filter((r) => !r.shared).map((r) => r.before.deciding.q999Nm);
    return {
      designs: des(raised), farDesigns: des(far), nearDesigns: des(near.filter((r) => !des(far).includes(r.design))),
      farPodLo: farPod.length ? Math.min(...farPod) : null, farPodHi: farPod.length ? Math.max(...farPod) : null,
      farShared: far.filter((r) => r.shared).map((r) => r.before.deciding.q999Nm), nearNm: near.filter((r) => !des(far).includes(r.design)).map((r) => r.before.deciding.q999Nm),
      needHinge: b.hingeReferred, needRated: b.rated, passHinge: b.passHingeReferred || [], passRated: b.passRated || [], n: new Set(hb.rows.map((r) => r.design)).size,
    };
  } catch { return null; }
}
const preFlight = (id, name) => { const q = (hingeFlights[id]?.servoLoads || []).find((s) => s.name === name); return q && Number.isFinite(q.peakHingeNm) ? Math.abs(q.peakHingeNm) : null; };

// ---------------------------------------------------------------------------------------------- analysis
// a sensitivity design without its own flights uses its primary design's sim hinge moments
const hs = (id) => hingeSim[id] || hingeSim[PLACEMENTS[id]?.of] || [];
const hsInfo = (id) => hingeSimInfo[id] || hingeSimInfo[PLACEMENTS[id]?.of] || [];
const res = {};
res.ref = analyzeStructures(models.ref, inputs.ref, { hingeSim: hs('ref'), hingeSimInfo: hsInfo('ref') });
for (const id of IDS) if (id !== 'ref') res[id] = analyzeStructures(models[id], inputs[id], { ref: res.ref, hingeSim: hs(id), hingeSimInfo: hsInfo(id) });
log('nominal analysis done');

// ---------------------------------------------------------------------------------------------- perturbations
const PERTS = [
  ...MATERIAL_CLASSES.flatMap((c) => [0.8, 1.2].map((f) => ({ key: `${c} ×${f}`, group: c, perturb: { material: { [c]: f } } }))),
  ...[0.5, 1.5].map((f) => ({ key: `servo K ×${f}`, group: 'servoK', perturb: { servoK: f } })),
  ...[0.5, 1.5].map((f) => ({ key: `D-box GJ ×${f}`, group: 'dboxGJ', perturb: { dboxGJ: f } })),
];
const metricsOf = (r) => ({
  minMoS: r.summary.minMoSBuilt, tiltArmMoS: r.summary.tiltArmMoSBuilt, frontF1: r.summary.frontF1, Vwf: r.summary.VwfMin,
  VwfServo: r.whirl.length ? Math.min(...r.whirl.map((w) => w.VwfServo)) : null, twist: r.summary.tipTwistLC1Deg,
  resonance: r.summary.resonanceFlags, whirl: r.summary.whirlFlags, coupling: r.summary.couplingFlags, twistFlag: r.summary.twistFlag ? 1 : 0,
  deflection: r.summary.deflectionFlags, windup: r.summary.windupFail ? 1 : 0, extended: r.summary.extendedBandHits ?? 0,
  windupDeg: r.shaft ? r.shaft.built.windupDeg : null, maxMisalignDeg: r.summary.maxMisalignDeg,
});
const pert = {};
for (const pt of PERTS) {
  pert[pt.key] = {};
  const refP = analyzeStructures(models.ref, inputs.ref, { ref: res.ref, fixed: res.ref, perturb: pt.perturb, hingeSim: hs('ref'), refVwf: null });
  pert[pt.key].ref = metricsOf(refP);
  // the comparative whirl flag (V_wf < 0.75 V_wf,ref) compares with the reference under the same perturbation
  for (const id of IDS) if (id !== 'ref') pert[pt.key][id] = metricsOf(analyzeStructures(models[id], inputs[id], { ref: res.ref, fixed: res[id], perturb: pt.perturb, hingeSim: hs(id), refVwf: refP.summary.VwfMin }));
}
const ORDER_METRICS = [['minMoS', 'governing MoS (as built)'], ['tiltArmMoS', 'tilt-rotor arm MoS (as built)'], ['frontF1', 'tilt-rotor arm f1 (sized)'], ['Vwf', 'whirl V_wf (structure)']];
const ordering = {};
for (const id of IDS) {
  if (id === 'ref') continue;
  ordering[id] = {};
  const nom = metricsOf(res[id]), nref = metricsOf(res.ref);
  for (const [k] of ORDER_METRICS) {
    if (nom[k] == null || nref[k] == null) { ordering[id][k] = null; continue; }
    const d0 = nom[k] - nref[k];
    const rel = Math.abs(nref[k]) > 1e-9 ? d0 / Math.abs(nref[k]) : d0;
    // PLAN §4.4 as pre-registered: the sign of (design − ref) must hold under every perturbation; the rule has no
    // tolerance band. A value equal to the reference's (same member / mode, same section) has no ordering. |Δ| < 2 % is
    // marked "small" for information only: a practical floor would be a deviation, not part of the rule.
    const equal = Math.abs(d0) <= 1e-9 * Math.max(1, Math.abs(nref[k]));
    const small = !equal && Math.abs(rel) < 0.02;
    const robust = !equal && PERTS.every((pt) => { const a = pert[pt.key][id][k], b = pert[pt.key].ref[k]; return a != null && b != null && Math.sign(a - b) === Math.sign(d0); });
    ordering[id][k] = { delta: d0, rel, small, verdict: equal ? 'equal (no ordering)' : `${d0 > 0 ? 'higher' : 'lower'}${robust ? ' (robust)' : ' (not robust)'}${small ? ', |Δ| < 2 %' : ''}` };
  }
  // flags: robust only if they trigger at both ends of every perturbation; a flag absent nominally is reported if any
  // perturbation triggers it
  ordering[id].flags = {};
  for (const k of ['resonance', 'whirl', 'coupling', 'twistFlag', 'deflection', 'windup']) {
    const hits = PERTS.filter((pt) => pert[pt.key][id][k] > 0);
    ordering[id].flags[k] = nom[k] > 0
      ? (hits.length === PERTS.length ? 'robust' : `not robust (cleared by ${PERTS.filter((pt) => !(pert[pt.key][id][k] > 0)).map((pt) => pt.key).join(', ')})`)
      : hits.length ? `none nominally; triggered by ${hits.map((pt) => pt.key).join(', ')}` : null;
  }
}
log('perturbations done');

// ---------------------------------------------------------------------------------------------- rubric
const boms = {}, proxies = {};
for (const id of IDS) { boms[id] = buildBOM(models[id], res[id]); proxies[id] = rubricProxies(models[id], res[id], boms[id]); }
const scored = scoreRubric(proxies, 'ref');
const primaryScored = Object.fromEntries(PRIMARY.map((id) => [id, scored[id]]));
const wsens = rubricWeightSensitivity(primaryScored, 'ref');

// ---------------------------------------------------------------------------------------------- hooks to freeze
const r3 = (x) => (Number.isFinite(x) ? Math.round(x * 1000) / 1000 : x);
const r2 = (x) => (Number.isFinite(x) ? Math.round(x * 100) / 100 : x);
const hooks = {};
for (const id of IDS) {
  const r = res[id], m = models[id];
  const hh = harnessHook(r.harness, res.ref.harness, m.mass);
  const wf = r.summary.wingFactor;
  const cur = PLACEMENTS[id]?.hooks || {};
  hooks[id] = {
    wingFactorRaw: r3(wf), wingFactor: Math.abs(wf - 1) > 0.01 ? r3(wf) : 1.0,
    harnessKg: hh.harnessKg ? r3(hh.harnessKg) : 0, harnessX: hh.harnessKg ? r2(hh.harnessX) : HARNESS_X0,
    dPowerM: r2(hh.dPowerM), dServoM: r2(hh.dServoM),
    tubeKg: r3(r.tubes.dKg), tubeX: r.tubes.dX != null ? r2(r.tubes.dX) : null, tubeBookable: Math.abs(r.tubes.dKg) >= 0.001 * m.mass,
    shaft: r.shaft ? { diameter: r.shaft.sizedD, wall: r.shaft.sizedWall, material: 'roll-wrapped CFRP', dMassKg: r3(r.shaft.dMassKg), builtWindupDeg: r2(r.shaft.built.windupDeg), note: r.shaft.fairingNote } : null,
    current: { wingFactor: cur.wingFactor ?? 1, harnessKg: cur.harnessKg ?? 0, harnessX: cur.harnessX ?? 0, tubeKg: cur.tubeKg ?? 0, tubeX: cur.tubeX ?? 0 },
  };
}
// fixed point: apply the proposed wingFactor / harness hooks to the params and re-run (battery R-CG not re-solved here)
const fixedPoint = {};
if (!has('--no-fixed-point')) {
  for (const id of IDS) {
    const h = hooks[id];
    const tubeKg = h.tubeBookable ? h.tubeKg : 0;
    if (Math.abs(h.wingFactor - h.current.wingFactor) < 1e-6 && Math.abs(h.harnessKg - h.current.harnessKg) < 1e-6 && Math.abs(h.harnessX - h.current.harnessX) < 1e-6
      && Math.abs(tubeKg - h.current.tubeKg) < 1e-6) continue;
    const p = getPreset(`tilt-2p2@${id}`);
    p.structure.wingFactor = h.wingFactor;
    p.mass.harnessDelta = h.harnessKg; p.mass.harnessX = h.harnessX;
    p.mass.tubeDelta = tubeKg; p.mass.tubeX = PLACEMENT_REF.cgX;
    const m = buildVehicle(p);
    const r = analyzeStructures(m, structuresInputs(m), { ref: res.ref, hingeSim: hs(id) });
    const hh = harnessHook(r.harness, res.ref.harness, m.mass);
    fixedPoint[id] = { mass: r3(m.mass), wingFactorRaw: r3(r.summary.wingFactor), harnessKg: r3(hh.harnessKg), dWingFactor: r3(r.summary.wingFactor - h.wingFactorRaw), dHarnessKg: r3(hh.harnessKg - h.harnessKg), minMoS: r2(r.summary.minMoSBuilt), cgPercentMAC: r2(m.derived.cgPercentMACCruise ?? m.derived.cgPercentMAC) };
  }
  log(`fixed-point check on ${Object.keys(fixedPoint).length} designs`);
}

// ---------------------------------------------------------------------------------------------- decision rule (§4.4) per variant
// Structures: "better / worse" needs the ordering of the governing MoS (or frequency, or whirl speed) against the
// reference to hold under every one-at-a-time perturbation; flags are robust only if they trigger at both ends.
const DEG = Math.PI / 180;
const servoRated = (id, name) => { const sv = (models[id].servos || []).find((q) => q.name === name); return sv?.actuator?.stallTorque ?? 3.43; };
const flagsOf = (id) => {
  const nom = metricsOf(res[id]);
  const pm = (k) => PERTS.map((pt) => (id === 'ref' ? pert[pt.key].ref : pert[pt.key][id])[k]);
  const out = {};
  for (const k of ['resonance', 'whirl', 'coupling', 'twistFlag', 'deflection', 'windup']) {
    const v = pm(k), hits = v.filter((x) => x > 0).length;
    out[k] = nom[k] > 0 ? (hits === PERTS.length ? 'robust' : 'not robust') : hits ? 'none nominally (triggered by a perturbation)' : null;
  }
  return out;
};
const verdictWord = (o, hi, lo) => (!o ? '—' : o.verdict.startsWith('equal') ? 'equal' : `${o.delta > 0 ? hi : lo}${o.verdict.includes('(robust)') ? ' (robust)' : ' (not robust)'}${o.small ? ', |Δ| < 2 %' : ''}`);
const bandOf = (id, i) => [inputs[id].rpmHover[i] / 60, inputs[id].rpmMax[i] / 60];
// relative distance of a frequency outside the ±15 % band of 1P / 2P over [lo, hi] Hz (negative = inside)
const bandDist = (f, b) => {
  const B = ASSUMPTIONS.resonanceBand; let best = Infinity;
  for (const m of [1, 2]) { const lo = b[0] * m * (1 - B), hi = b[1] * m * (1 + B); const d = f < lo ? (lo - f) / lo : f > hi ? (f - hi) / hi : -Math.min(f - lo, hi - f) / f; best = Math.min(best, d); }
  return best;
};
const decision = {};
for (const id of PRIMARY) {
  const r = res[id], s = r.summary, o = ordering[id];
  const defl = r.deflection.reduce((a, d) => (!a || d.deflMm > a.deflMm ? d : a), null);
  // every rotor-carrying member mode against its own rotors' pre-registered bands: the closest one
  const memberModes = r.modes.filter((q) => q.member !== 'wing').map((q) => {
    const pc = r.pieces.find((p) => p.id === q.member);
    const idx = (pc?.rotors || []).map((n) => models[id].rotors.findIndex((x) => x.name === n)).filter((i) => i >= 0);
    const d = Math.min(...idx.map((i) => bandDist(q.f, bandOf(id, i))));
    return { member: q.member, kind: q.kind, f: q.f, dist: d, resonance: q.resonance, extended: q.extended, spinDownCrossing: q.spinDownCrossing, coupling: q.coupling, fOverCtrl: q.f / r.conditions.fCtrl };
  });
  const closest = memberModes.reduce((a, q) => (!a || q.dist < a.dist ? q : a), null);
  const seen = new Set();
  const servos = r.hinge.filter((h) => { if (seen.has(h.servoName)) return false; seen.add(h.servoName); return true; }).map((h) => {
    const rated = servoRated(id, h.servoName), eff = h.stallNm / rated;
    const need = (M) => (M != null ? (FACTORS.fos * M) / eff : null);
    const needR = (M) => (M != null ? FACTORS.fos * M : null);
    return { servo: h.servoName, shared: h.shared, ratedNm: rated, stallNm: h.stallNm, simPeakNm: h.simPeakNm, simRuns: h.simRuns, analyticNm: h.analyticServoNm, planNm: h.analyticServoPlanNm,
      simMoS: h.simMoS, analyticMoS: h.analyticMoS, planMoS: h.analyticPlanMoS, ratedNeededSim: need(h.simPeakNm), ratedNeededAnalytic: need(h.analyticServoNm), ratedNeededPlan: need(h.analyticServoPlanNm),
      // e11-3 (D4 items 10–11): the sim MoS against the bare rated torque, the information basis (without group S) on both
      // torques, the rated torque each needs (to pass against the hinge-referred / against the rated torque), the verdict
      simMoSRated: h.simMoSRated ?? null, simPeakInfoNm: h.simPeakInfoNm ?? null, simRunsInfo: h.simRunsInfo ?? 0, simMoSInfo: h.simMoSInfo ?? null, simMoSInfoRated: h.simMoSInfoRated ?? null,
      ratedNeededSimRated: needR(h.simPeakNm), ratedNeededSimInfo: need(h.simPeakInfoNm), ratedNeededSimInfoRated: needR(h.simPeakInfoNm),
      preCampaignSimNm: FLOWN ? preFlight(id, h.servoName) : h.simPeakNm,
      biggerServo: { deciding: { hingeReferred: h.simMoS != null ? h.simMoS < 0 : null, rated: h.simMoSRated != null ? h.simMoSRated < 0 : null }, info: { hingeReferred: h.simMoSInfo != null ? h.simMoSInfo < 0 : null, rated: h.simMoSInfoRated != null ? h.simMoSInfoRated < 0 : null } } };
  });
  const whirl = r.whirl.filter((w) => !w.rotor.endsWith('-L')).map((w) => ({ rotor: w.rotor, Vwf: w.Vwf, VD: w.VD, ratio15: w.Vwf / (1.5 * w.VD), flagAbs: w.flagAbs, flagRel: w.flagRel, VwfServo: w.VwfServo }));
  decision[id] = {
    governing: s.governing, governingLC: s.governingLC, governingLabel: s.governingLabel, minMoSBuilt: s.minMoSBuilt, minMoSSized: s.minMoSSized, governingSized: s.governingSized, fails: s.fails, failsMarginal: s.failsMarginal,
    ordering: o ? { minMoS: verdictWord(o.minMoS, 'better', 'worse'), tiltArmMoS: verdictWord(o.tiltArmMoS, 'better', 'worse'), frontF1: verdictWord(o.frontF1, 'stiffer', 'softer'), Vwf: verdictWord(o.Vwf, 'better', 'worse') } : null,
    maxTipDeflMm: defl ? defl.deflMm : null, maxTipDeflMember: defl ? defl.member : null, maxDeflRatio: s.maxDeflRatio, maxMisalignDeg: s.maxMisalignDeg, tipTwistLC1Deg: s.tipTwistLC1Deg, wingTipDeflLC1Mm: r.wing.tipDeflLC1Mm,
    tiltArmF1: s.frontF1, wingModes: { bend: r.wing.fBend, tors: r.wing.fTors }, fCtrl: r.conditions.fCtrl,
    closestMode: closest, memberModes, rpmBands: inputs[id].rpmBands,
    whirl, VD: r.conditions.VD, servos,
    addedMass: { wingVsRefKg: s.dWingKg, tubesVsRefKg: s.dTubeKg, shaftKg: r.shaft ? r.shaft.dMassKg : 0, tubesResizedKg: r.pieces.reduce((a, q) => a + q.massKgSized - q.massKgBuilt, 0) },
    flags: flagsOf(id),
    counts: { resonance: s.resonanceFlags, coupling: s.couplingFlags, whirl: s.whirlFlags, deflection: s.deflectionFlags, extended: s.extendedBandHits },
  };
}

// ---------------------------------------------------------------------------------------------- open risks (stated with numbers)
const openRisks = {};
{
  // (a) tilt-pod angular margin to disc contact at the flown servo minimum (every primary design), and the hinge moment
  //     that closes it through the pre-registered servo holding stiffness (no mechanical stop assumed)
  const strike = {};
  for (const id of PRIMARY) {
    const sw = tiltClearanceSweep(models[id], { stepDeg: 0.25, marginM: 0.010, extendDeg: 8 });
    const sv = sw.servos[0];
    if (!sv) continue;
    const rr = sw.rotors.find((q) => q.servo === sv.servo);
    const gap = sv.contactBackDeg != null ? sv.rangeDeg[0] - sv.contactBackDeg : null;
    strike[id] = { servo: sv.name, flownMinDeg: sv.rangeDeg[0], strikeBackDeg: sv.strikeBackDeg, contactBackDeg: sv.contactBackDeg, marginToContactDeg: gap, minClearanceMm: rr ? 1000 * rr.minClearance : null, minOwner: rr?.minOwner ?? null, minAtDeg: rr?.minAtDeg ?? null,
      closingMomentNm: gap != null ? ASSUMPTIONS.servoK * gap * DEG : null, closingMomentNmSoft: gap != null ? 0.5 * ASSUMPTIONS.servoK * gap * DEG : null };
  }
  openRisks.tiltStrike = strike;
  if (IDS.includes('swap-pusher')) {
    const prof = [0, 2, 4, 6, 8, 10, 12].map((mm) => { const sw = tiltClearanceSweep(models['swap-pusher'], { stepDeg: 0.25, marginM: mm / 1000, extendDeg: 8 }); const rr = sw.rotors[0]; return { marginMm: mm, angleDeg: rr?.strikeBackDeg ?? null, owner: rr?.ownerBack ?? null }; });
    const dm = models['swap-pusher'].derived, dr = models.ref.derived;
    openRisks.swapPusher = { clearanceProfile: prof, gearXRear: models['swap-pusher'].params.gear?.xRear, cgPercentMAC: dm.cgPercentMACCruise ?? dm.cgPercentMAC, refCgPercentMAC: dr.cgPercentMACCruise ?? dr.cgPercentMAC, staticMargin: dm.staticMargin, refStaticMargin: dr.staticMargin,
      cgShiftMm: 1000 * ((dm.cgPercentMACCruise ?? 0) - (dr.cgPercentMACCruise ?? 0)) / 100 * (dr.mac ?? 0),
      batteryKg: models['swap-pusher'].components.filter((c) => c.group === 'battery').reduce((a, c) => a + c.mass, 0), massKg: models['swap-pusher'].mass };
    openRisks.swapPusher.batteryShiftEquivMm = openRisks.swapPusher.batteryKg > 0 ? openRisks.swapPusher.cgShiftMm * openRisks.swapPusher.massKg / openRisks.swapPusher.batteryKg : null;
  }
  // (b) cross-shaft wind-up: catalogue options, nominal and with the roll-wrapped G −20 %; whirl stiffness needed
  const cs = res['collective-shaft']?.shaft;
  if (cs) {
    const Gs = MATERIALS.rollWrapped.G, half = cs.span / 2, fair = models['collective-shaft'].params.rotors?.tilt?.crossShaft?.fairingThickness ?? 0;
    const opt = (D, t) => { const sec = tubeSection(D, t); const w = (cs.MdiffNm * half) / (Gs * sec.J) / DEG; return { D, wall: t, windupDeg: w, windupDegG08: w / 0.8, massKg: MATERIALS.rollWrapped.rho * sec.A * (cs.span + 0.04), fitsFairing: D <= fair - 0.003 + 1e-9, kShaft: (Gs * sec.J) / half }; };
    const wcs = res['collective-shaft'].whirl.find((w) => !w.rotor.endsWith('-L'));
    const Kreq = wcs.K * (1.5 * wcs.VD / wcs.Vwf) ** 2;
    const inv = 1 / Kreq - 1 / wcs.kArm - 1 / wcs.kPost;
    openRisks.crossShaft = {
      MdiffNm: cs.MdiffNm, span: cs.span, fairingThicknessMm: 1000 * fair, built: { D: cs.D, wall: cs.wall, windupDeg: cs.built.windupDeg },
      windupByPerturbation: Object.fromEntries(PERTS.filter((pt) => pt.group === 'rollWrapped').map((pt) => [pt.key, pert[pt.key]['collective-shaft'].windupDeg])),
      options: [[0.016, 0.003], [0.016, 0.004], [0.016, 0.008], [0.020, 0.001], [0.020, 0.0015], [0.020, 0.002], [0.025, 0.001]].map(([D, t]) => opt(D, t)),
      whirl: { Vwf: wcs.Vwf, VD: wcs.VD, K: wcs.K, kArm: wcs.kArm, kPost: wcs.kPost, kShaft: wcs.kShaft, Kneeded15VD: Kreq, kShaftNeeded: inv > 0 ? 1 / inv : null, GJneeded: inv > 0 ? half / inv : null },
    };
  }
  // (c) wingtip-tilt whirl: the wing-torsion stiffness needed for V_wf = 1.5 V_D
  if (res['wingtip-tilt']) {
    const w = res['wingtip-tilt'].whirl.find((q) => !q.rotor.endsWith('-L'));
    const Kreq = w.K * (1.5 * w.VD / w.Vwf) ** 2, inv = 1 / Kreq - 1 / w.kArm - 1 / w.kPost;
    openRisks.wingtipWhirl = { Vwf: w.Vwf, VD: w.VD, K: w.K, kArm: w.kArm, kPost: w.kPost, kWing: w.kWing, Kneeded15VD: Kreq, kWingNeeded: inv > 0 ? 1 / inv : null, gjFactorNeeded: inv > 0 ? (1 / inv) / w.kWing : null,
      VwfGJ: Object.fromEntries(PERTS.filter((pt) => pt.group === 'dboxGJ').map((pt) => [pt.key, pert[pt.key]['wingtip-tilt'].Vwf])) };
  }
  // (d) tailboom-bars rear lift stub on the lift hover 1P: section options (frequency by the equivalent-mass scaling of
  //     the module's own Rayleigh value; LC5b clamp margin from the module's own clamp resultants)
  if (res['tailboom-bars']) {
    const tb = res['tailboom-bars'], pr = tb.pieces.find((q) => q.id === 'boom-R (rear)');
    const li = models['tailboom-bars'].rotors.findIndex((q) => pr.rotors.includes(q.name));
    const b = bandOf('tailboom-bars', li), M = MATERIALS.tube, L = pr.L;
    const s0 = tubeSection(pr.D, pr.wallSized), w0 = 2 * Math.PI * pr.fBend;
    const Meq = (3 * M.E * s0.I) / (L ** 3 * w0 * w0), mTip = Meq - (33 / 140) * M.rho * s0.A * L;
    const o5 = pr.lcBuilt.filter((q) => q.lc === 'LC5b').reduce((a, q) => (q.mos < a.mos ? q : a));
    const k = FACTORS.fos * FACTORS.fitting;
    const opt = (D, t) => { const sec = tubeSection(D, t); const f1 = Math.sqrt((3 * M.E * sec.I) / (L ** 3 * (mTip + (33 / 140) * M.rho * sec.A * L))) / (2 * Math.PI); const sig = k * o5.M / sec.Z, tau = k * (Math.abs(o5.T) * sec.ro / sec.J + 2 * Math.hypot(LOADS.handV, LOADS.handLat) / sec.A); return { D, wall: t, f1, dist: bandDist(f1, b), mosLC5b: 1 / Math.hypot(sig / M.sigma, tau / M.tau) - 1, massKg: M.rho * sec.A * L }; };
    openRisks.tailboomStub = { member: pr.id, L, wallSized: pr.wallSized, f1: pr.fBend, fT: pr.fTors, band1P: b, hover1PHz: b[0], mTipEqKg: mTip,
      options: [[0.025, 0.001], [0.025, 0.0015], [0.025, 0.002], [0.020, 0.001], [0.020, 0.0015], [0.016, 0.0015], [0.030, 0.001]].map(([D, t]) => opt(D, t)) };
  }
  // (e) tilt-servo sizing for the hinge moments (FoS 1.5): rated stall torque needed under each hinge-moment basis
  openRisks.servoSizing = Object.fromEntries(PRIMARY.map((id) => [id, decision[id].servos]));
  // (f) [flown] cross-shaft wind-up and torsion with the flown hinge moment of the shared servo (information): the
  //     campaign logs only the servo's sum over both pods, not the differential moment the E5 check uses, so the bound
  //     puts the whole flown 99.9th percentile on one shaft half
  if (FLOWN && openRisks.crossShaft && decision['collective-shaft']) {
    const c = openRisks.crossShaft, sv = decision['collective-shaft'].servos[0], sec = tubeSection(c.built.D, c.built.wall), Gs = MATERIALS.rollWrapped.G, half = c.span / 2;
    const at = (M) => (M != null ? { MNm: M, windupDeg: (M * half) / (Gs * sec.J) / DEG, torsionMoS: MATERIALS.rollWrapped.tau / (FACTORS.fos * FACTORS.fitting * M * sec.ro / sec.J) - 1 } : null);
    c.flownBound = { basis: 'whole flown 99.9th-percentile servo moment (sum over both pods) on one shaft half: an upper bound of the differential moment, information', info: at(sv.simPeakInfoNm), deciding: at(sv.simPeakNm), analytic: at(c.MdiffNm), limitDeg: ASSUMPTIONS.windupMaxDeg };
  }
}
log('decision rule and open risks done');

// ---------------------------------------------------------------------------------------------- [flown] loads vs limit cases
// PLAN §5.1 defines LC1–LC5 analytically (LC3 at the 1.5 m/s SKY3-020 sink rate; V_D from V_max,level) and LC6 from the
// flown hinge moments; the flown load factors, touchdowns, gusts and rotor speeds are compared with them for information
// (scripts/placement-flown-loads.js, same functions as results/flown-loads.md)
let flownLoads = null;
if (FLOWN && campaignRecords) {
  const Smin = { version: STRUCTURES_VERSION, hingeSource, hingeFlights, decision, openRisks, designs: Object.fromEntries(IDS.map((id) => [id, { inputs: inputs[id], result: res[id] }])) };
  const FLR = analyzeFlownLoads(campaignRecords, Smin, { source: path.relative(ROOT, arg('--campaign')) });
  flownLoads = { source: FLR.source, coverage: FLR.coverage, designs: Object.fromEntries(Object.entries(FLR.designs).filter(([id]) => PRIMARY.includes(id)).map(([id, d]) => [id, {
    runs: d.runs, crashed: d.crashed, servoVerdict: d.servoVerdict,
    hinge: d.hinge.map((h) => ({ servo: h.servo, deciding: { q999Nm: h.deciding.q999Nm, runs: h.deciding.runs, drivers: h.deciding.drivers.slice(0, 2) }, info: { q999Nm: h.info.q999Nm, runs: h.info.runs, medianNm: h.all.median, maxNm: h.all.max, q99Nm: h.all.q99, drivers: h.info.drivers.slice(0, 2) } })),
    loadFactor: { n1: d.loadFactor.n1, n2: d.loadFactor.n2, n2Ult: d.loadFactor.n2Ult, nGustC: d.loadFactor.nGustC, max: d.loadFactor.noCrash.max, q999: d.loadFactor.noCrash.q999, maxOverN2: d.loadFactor.maxOverN2, runsAboveN2: d.loadFactor.runsAboveN2, runsAboveN2Ult: d.loadFactor.runsAboveN2Ult, worst: d.loadFactor.worst, capacity: d.loadFactor.capacity },
    touchdown: { sinkQ999: d.touchdown.sinkRate.q999, sinkMax: d.touchdown.sinkRate.max, nAtMax: d.touchdown.nAtMax, nL: d.touchdown.nL, vUlt: d.touchdown.vUlt, runsAboveVDesign: d.touchdown.runsAboveVDesign, runsAboveVUlt: d.touchdown.runsAboveVUlt, aboveVDesign: d.touchdown.aboveVDesign, capacity: d.touchdown.capacity },
    gusts: Object.fromEntries(Object.entries(d.gusts).map(([g, q]) => [g, { runs: q.runs, max: q.loadFactor.max, overNGustC: q.overNGustC }])),
    strikeMoment: d.strikeMoment, tilt: d.tilt, cruise: d.cruise, hoverPower: d.rotorSpeeds.hoverPower, rpmLoggedPerPhase: d.rotorSpeeds.loggedPerPhase,
  }])) };
  log('flown loads compared with the limit cases');
}
// [fixed data] PLAN D5 item 2: do the two D4 item 11 bases agree? Per servo of the primary designs: the deciding (all
// flown runs) and the information (without group S) 99.9th percentile, the bigger-servo answer on both torques, and
// whether a group S run is among the two largest runs that set the deciding percentile (reporting only, no rule)
if (FLOWN && hingeBasis) {
  const rows = PRIMARY.flatMap((id) => decision[id].servos.map((q) => {
    const h = flownLoads?.designs?.[id]?.hinge?.find((x) => x.servo === q.servo);
    return { id, servo: q.servo, decidingNm: q.simPeakNm, infoNm: q.simPeakInfoNm, sameAnswer: ['hingeReferred', 'rated'].every((k) => q.biggerServo?.deciding?.[k] === q.biggerServo?.info?.[k]), groupSInTopTwo: (h?.deciding?.drivers || []).some((d) => d.group === 'S') };
  }));
  const fin = rows.filter((r) => Number.isFinite(r.decidingNm) && Number.isFinite(r.infoNm));
  const dAbs = fin.map((r) => Math.abs(r.decidingNm - r.infoNm)), dRel = fin.map((r) => Math.abs(r.decidingNm - r.infoNm) / r.infoNm);
  hingeBasis.agreement = {
    rule: 'reporting only: the deciding basis decides (PLAN §5.1, D4 item 11, D5 item 2)', servos: rows.length,
    maxAbsDiffNm: dAbs.length ? Math.max(...dAbs) : null, maxRelDiff: dRel.length ? Math.max(...dRel) : null,
    sameAnswerEveryServo: rows.every((r) => r.sameAnswer), differentAnswer: rows.filter((r) => !r.sameAnswer).map((r) => `${r.id} ${r.servo}`),
    groupSInTopTwo: rows.filter((r) => r.groupSInTopTwo).map((r) => `${r.id} ${r.servo}`),
  };
}

// ---------------------------------------------------------------------------------------------- JSON
const prov = provenance({ structuresVersion: STRUCTURES_VERSION, designs: IDS, hingeSource }, { entries: ['scripts/structures.js'] });
const slim = (r) => ({ ...r, wing: { ...r.wing, stations: r.wing.stations.filter((_, i) => i % 5 === 0 || i === r.wing.stations.length - 1) } });
const out = {
  label: STRUCTURES_LABEL, version: STRUCTURES_VERSION, generated: new Date().toISOString(), provenance: prov,
  method: { materials: MATERIALS, factors: FACTORS, loads: { ...LOADS, nL: landingFactor() }, assumptions: ASSUMPTIONS, rubric: RUBRIC, prices: PRICES, assemblyTimes: ASSEMBLY_TIMES, mustMeasure: MUST_MEASURE },
  hingeSource, hingeBasis, hingeFlights, flownLoads, hooks, fixedPoint, decision, openRisks,
  designs: Object.fromEntries(IDS.map((id) => [id, { inputs: inputs[id], result: slim(res[id]), bom: boms[id].items, proxies: proxies[id], rubric: scored[id] }])),
  perturbations: { list: PERTS.map(({ key, group, perturb }) => ({ key, group, perturb })), metrics: pert, ordering },
  rubricWeightSensitivity: wsens,
};
if (!has('--no-write')) {
  fs.mkdirSync(OUT_DIR, { recursive: true });
  fs.writeFileSync(OUT_JSON, JSON.stringify(out, (k, v) => (typeof v === 'number' ? (Number.isInteger(v) ? v : +v.toPrecision(6)) : v), 1));
  fs.writeFileSync(OUT_MD, renderMarkdown());
  const mfg = manufacturability();
  fs.writeFileSync(OUT_MFG_JSON, JSON.stringify(mfg, (k, v) => (typeof v === 'number' ? (Number.isInteger(v) ? v : +v.toPrecision(6)) : v), 1));
  fs.writeFileSync(OUT_MFG_MD, renderManufacturability(mfg));
  log(`wrote ${path.relative(ROOT, OUT_JSON)}, ${path.relative(ROOT, OUT_MD)}, ${path.relative(ROOT, OUT_MFG_JSON)} and ${path.relative(ROOT, OUT_MFG_MD)}`);
  if (PRIMARY.length === PLACEMENT_IDS.length) { const figs = writeFigures(JSON.parse(fs.readFileSync(OUT_JSON, 'utf8')), JSON.parse(fs.readFileSync(OUT_MFG_JSON, 'utf8'))); log(`wrote ${figs.length} figures in ${path.relative(ROOT, path.dirname(figs[0]))}`); }
}

// ---------------------------------------------------------------------------------------------- markdown
// [fixed data] The classification of the deciding basis by origin ('same' / 'near' / 'far': set by non-physical swirl-on
// runs) is replaced by the agreement of the two D4 item 11 bases (hingeBasis.agreement, PLAN D5 items 1–2).
function renderMarkdown() {
  const f = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : (+x).toFixed(d));
  const sgn = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : Math.abs(x) < 0.5 * 10 ** -d ? (0).toFixed(d) : `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`);
  const fails = (s) => `${s.fails}${s.failsMarginal ? ` (${s.failsMarginal} marginal)` : ''}`;
  const pct = (x, d = 1) => (x == null || !Number.isFinite(x) ? '—' : `${x >= 0 ? '+' : '−'}${Math.abs(100 * x).toFixed(d)} %`);
  // numeric-looking columns right-aligned, text columns left-aligned
  const numCell = (c) => /^[+−-]?\d|^—/.test(String(c).replace(/\*\*/g, '').trim());
  const table = (head, rows) => [`| ${head.join(' | ')} |`, `| ${head.map((h, i) => (i > 0 && rows.length && rows.every((r) => numCell(r[i] ?? '')) ? '---:' : '---')).join(' | ')} |`, ...rows.map((r) => `| ${r.join(' | ')} |`)].join('\n');
  const name = (id) => (id === 'ref' ? 'ref' : `\`${id}\``);
  const L = [];
  const R = res.ref;
  const FD = () => flownLoads?.designs || {};
  L.push('# Placement study: E11 preliminary structures and manufacturability rubric', '');
  L.push(`> **${STRUCTURES_LABEL}.** Beam / thin-wall screening of the builder geometry with fixed materials and assumptions (PLAN.md §5). No number below clears the aircraft; §1 lists what must be measured and tested first.`, '');
  L.push(`Generated by \`node scripts/structures.js${argv.length ? ` ${argv.join(' ')}` : ''}\` (${new Date().toISOString().slice(0, 10)}, ${((Date.now() - t0) / 1000).toFixed(0)} s). ${provenanceLine(prov)}`, '');
  if (FLOWN) L.push(`> **Final flown data${FLB}.** This run reads the final campaign results (${hingeSource.split(':')[0].replace('campaign file ', '')}). The flown data change only the LC6 sim hinge side (the SKY3-003 servo check, PLAN D4 items 10–11) and add the comparison of the flown loads with the limit cases; every item they change is marked **[flown]** and listed in §0.4. Load cases LC1–LC5, the sizing, the §4.4 orderings, the flags and the rubric do not use flown data and are unchanged.`, '');
  if (FIXED) { const fd = hingeBasis.fixedData; L.push(`> **E10 swirl fix${FXB}.** The campaign file is the one after the fix of the E10 swirl defect (PLAN D5 item 1, [results/swirl-fix.md](results/swirl-fix.md)): ${fd.carriedByD5Item1} swirl-off records carried over to the fixed code's tag (the fix cannot reach a swirl-off run, and a stratified sample re-flown with it was bit-identical: results/swirl-fix.md §3–§5) and ${fd.flownUnderFixedTag} swirl-on cells (flown runs and trims) run again. On it the two D4 item 11 hinge bases agree, so the pre-registered basis decides as registered (D5 item 2), and D5 item 5 settles the structures proposals on the flown loads. Everything this changes is marked **[fixed data]** and listed in §0.4; the rest is as in the [flown] run.`, ''); }
  L.push(`Designs: the 11 primary designs of PLAN §2.2 and the trim / E11 sensitivities (${PLACEMENT_SENSITIVITY_IDS.filter((x) => IDS.includes(x)).map((x) => `\`${x}\``).join(', ')}). Every design is the registry design (\`getPreset('tilt-2p2@<id>')\`, current best-estimate parameter set, frozen R-CG / R-TAIL, F7 clip). Machine-readable results: \`docs/placement-study/structures.json\`.`, '');

  // ---------------------------------------------------------------- 0 summary
  L.push('## 0. Summary', '');
  const flagged = (k) => PRIMARY.filter((id) => res[id].summary[k] > 0).map(name).join(', ') || 'none';
  L.push(`- **Values to freeze into the registry** (§2): ${PRIMARY.filter((id) => id !== 'ref').map((id) => `${name(id)} wingFactor ${f(hooks[id].wingFactor, 3)}, harness ${hooks[id].harnessKg ? `${sgn(hooks[id].harnessKg, 3)} kg @ x ${f(hooks[id].harnessX)}` : '0'}`).join('; ')}.`);
  L.push(`- **As-built governing case (reference):** ${R.summary.governing}, ${R.summary.governingLabel} (${R.summary.governingLC}), MoS ${sgn(R.summary.minMoSBuilt)} on the Ø25 × 23 mm pultruded boom with the 1.15 fitting factor at the clamp. The same 100 N + 50 N hand load sets the front-boom wall of every boom-mounted tractor design (re-sized to ${f(1000 * R.pieces.find((q) => q.id.startsWith('boom-R (front)'))?.wallSized, 1)} mm); the wing spar of every twin-boom design is set by LC2 (n = ${f(R.conditions.n2)} from the Pratt gust at V_D = ${f(R.conditions.VD, 1)} m/s).`);
  const marginalOf = (id) => {
    const r = res[id], inM = (m) => m != null && m < 0 && m >= -0.02, out = [], g2 = (m) => `−${Math.abs(m).toPrecision(2)}`;
    const mp = r.pieces.filter((q) => inM(q.mosBuilt));
    if (mp.length) out.push(`${mp.map((q) => q.id).join(' and ')} ${g2(mp[0].mosBuilt)}`);
    if (inM(r.wing.govBuilt?.mos)) out.push(`wing ${r.wing.govBuilt.member} y ${f(r.wing.govBuilt.y)} ${r.wing.govBuilt.lc} ${g2(r.wing.govBuilt.mos)}`);
    for (const j of r.wing.jointsBuilt || []) if (inM(j.mos)) out.push(`panel joint y ${f(j.y)} ${g2(j.mos)}`);
    return out.join('; ');
  };
  const marg = PRIMARY.filter((id) => res[id].summary.failsMarginal > 0).map((id) => `${name(id)}: ${marginalOf(id)}`).join('; ');
  L.push(`- **Fails as built** (members with MoS < 0 before re-sizing, left and right counted separately; "marginal" = within 2 % of zero: ${marg || 'none'}. A marginal wing is the reference-sized spar, which has zero margin by construction, under slightly higher loads. All are removed by the F11 re-sizing): ${PRIMARY.map((id) => `${name(id)} ${fails(res[id].summary)}`).join(', ')}.`);
  L.push(`- **Whirl-flutter flags** (structure only, V_wf < 1.5 V_D or < 0.75 V_wf,ref): ${flagged('whirlFlags')}. **Resonance flags** (±15 % of 1P / 2P, hover to maximum rpm): ${flagged('resonanceFlags')}. **Control-coupling flags:** ${flagged('couplingFlags')}. **Deflection / twist flags:** ${flagged('deflectionFlags')}. Information only (not a §5.3 flag): modes within ±15 % of the transition or cruise trim 1P / 2P: ${flagged('extendedBandHits')} (§6).`);
  if (res['collective-shaft']?.shaft) { const s = res['collective-shaft'].shaft; const wr = ordering['collective-shaft']?.flags?.windup; L.push(`- **Cross-shaft wind-up (#10, E5 check): ${s.windupOk ? (wr ? 'nominal pass, not robust' : 'pass') : 'FAIL'}.** The E5 shaft (Ø${f(1000 * s.D, 0)} × ${f(1000 * s.wall, 1)} mm) twists ${f(s.built.windupDeg)}° differentially under the opposite gyroscopic hinge moments of the two counter-rotating pods (limit ${ASSUMPTIONS.windupMaxDeg}°). The smallest roll-wrapped shaft that passes at nominal properties is Ø${f(1000 * s.sizedD, 0)} × ${f(1000 * s.sizedWall, 1)} mm (mass change ${sgn(s.dMassKg, 3)} kg against the frozen shaft); ${s.fairingNote || 'the fairing encloses it'}.${wr ? ` The pass is not robust (${wr.replace(/^none nominally; /, '')}; §0.2 (2)).` : ''} Lead decision (§2).`); }
  {
    const sv = PRIMARY.flatMap((id) => decision[id].servos), mm = (g) => { const v = sv.map(g).filter(Number.isFinite); return [Math.min(...v), Math.max(...v)]; };
    const [simLo] = mm((q) => q.simMoS), [plLo, plHi] = mm((q) => q.planMoS), [reLo, reHi] = mm((q) => q.analyticMoS), [prLo, prHi] = mm((q) => q.ratedNm / (FACTORS.fos * q.planNm) - 1);
    const single = sv.find((q) => !q.shared), shared = sv.find((q) => q.shared);
    const listNeed = (b, k) => PRIMARY.filter((id) => decision[id].servos.some((q) => q.biggerServo?.[b]?.[k])).map(name).join(', ') || 'none';
    const listPass = (b, k) => PRIMARY.filter((id) => decision[id].servos.every((q) => q.biggerServo?.[b]?.[k] === false)).map(name).join(', ') || 'none';
    const ratedFail = PRIMARY.filter((id) => decision[id].servos.some((q) => q.ratedNm / (FACTORS.fos * q.planNm) - 1 < 0)).map(name);
    const allNeg = sv.every((q) => q.planMoS < 0);
    if (FLOWN) {
      // [fixed data] the deciding basis (all flown runs, D4 item 11) decides; the basis without group S is information,
      // and on the E10-fixed campaign it agrees with the deciding one (PLAN D5 item 2)
      const A = hingeBasis?.agreement || {};
      const [dLo, dHi] = mm((q) => q.simMoS), [qLo, qHi] = mm((q) => q.simPeakNm);
      const need = (pick, k) => { const v = sv.filter(pick).map((q) => q[k]).filter(Number.isFinite); return v.length ? Math.max(...v) : null; };
      const podNeed = need((q) => !q.shared, 'ratedNeededSim'), podNeedR = need((q) => !q.shared, 'ratedNeededSimRated');
      const shNeed = need((q) => q.shared, 'ratedNeededSim'), shNeedR = need((q) => q.shared, 'ratedNeededSimRated');
      const podNeedId = PRIMARY.find((id) => decision[id].servos.some((q) => !q.shared && q.ratedNeededSim === podNeed));
      const agreeTxt = A.sameAnswerEveryServo
        ? `${FIXED ? 'On the E10-fixed campaign (PLAN D5 item 1) the' : 'The'} basis without group S (post-hoc, information) gives the same answer for every servo, with the 99.9th percentile within ${f(A.maxAbsDiffNm, 3)} N·m (${f(100 * A.maxRelDiff, 2)} %)${FIXED ? ', so the pre-registered basis decides as registered (D5 item 2)' : ''}; §0.2 (5).`
        : `Without group S (post-hoc, information) the answer differs for ${(A.differentAnswer || []).join(', ') || '—'} (§0.2 (5)).`;
      L.push(`- **Tilt-servo hinge moments (SKY3-003, FoS 1.5)${FLB}${FXB}:** PLAN §5.1 LC6 with D4 items 10–11: the flown 99.9th percentile of the per-run peak hinge moment over all flown runs (deciding, group S kept; ${f(qLo)}–${f(qHi)} N·m), against the hinge-referred torque (rated × the linkage efficiency 0.9 of the sim servo model: ${f(single?.ratedNm)} → ${f(single?.stallNm)} N·m${shared ? `; ${f(shared.ratedNm)} → ${f(shared.stallNm)} N·m for the shared servo of \`collective-shaft\`` : ''}) and against the bare rated torque. **A bigger tilt servo is needed for ${listNeed('deciding', 'hingeReferred')} against the hinge-referred torque (passes: ${listPass('deciding', 'hingeReferred')}; MoS ${sgn(dLo)} … ${sgn(dHi)}), and for ${listNeed('deciding', 'rated')} against the bare rated torque (passes: ${listPass('deciding', 'rated')}). A servo rated ${f(podNeed)} N·m per pod (${podNeedId ? name(podNeedId) : '—'}; ${f(podNeedR)} N·m on the bare rated torque)${shared ? ` and ${f(shNeed)} N·m (${f(shNeedR)}) for the shared servo of \`collective-shaft\`` : ''} covers every design, against the fitted ${f(single?.ratedNm)}${shared ? ` / ${f(shared.ratedNm)}` : ''} N·m.** ${agreeTxt} The analytic LC6 sum stays the plan's comparison, not the SKY3-003 basis (D-E11-6, D4 item 10): with the 90°/s tilt-rate gyroscopic term it gives MoS ${sgn(plLo)} … ${sgn(plHi)} against the hinge-referred torque; the physically resolved hinge component gives ${sgn(reLo)} … ${sgn(reHi)} (§8).`);
    } else
    L.push(`- **Tilt-servo hinge moments (SKY3-003, FoS 1.5):** PLAN §5.1 LC6 checks the flown hinge moment (the campaign 99.9th percentile of the sim servo loads)${hingeSource.startsWith('PRELIMINARY') ? '; until the campaign is in, the sim side is one calm transition per design' : ''}: minimum MoS ${sgn(simLo)} over the primary designs. The analytic LC6 sum is the plan's comparison, not the SKY3-003 basis (D-E11-6). With the 90°/s tilt-rate gyroscopic term it gives MoS ${sgn(plLo)} … ${sgn(plHi)} against the available hinge torque (rated torque × the linkage efficiency of the sim servo model: ${f(single?.ratedNm)} → ${f(single?.stallNm)} N·m${shared ? `; ${f(shared.ratedNm)} → ${f(shared.stallNm)} N·m for the shared servo of \`collective-shaft\`` : ''})${allNeg ? ', i.e. below FoS 1.5 for every primary design' : ''}; against the bare rated torque it gives ${sgn(prLo)} … ${sgn(prHi)} (below FoS 1.5: ${ratedFail.join(', ') || 'none'}). The physically resolved hinge component gives ${sgn(reLo)} … ${sgn(reHi)} (§8).`);
  }
  const rb = PRIMARY.filter((id) => id !== 'ref').map((id) => `${name(id)} ${f(scored[id].total, 1)} (${wsens.byDesign[id].verdict})`).join(', ');
  L.push(`- **Manufacturability rubric** (reference = 50; a difference needs ≥ 5 points and an ordering that survives all 22 weight perturbations): ${rb}.`, '');

  // ---------------------------------------------------------------- 0.1 per-variant read-out (decision rule)
  L.push('## 0.1 Per-variant structural read-out (PLAN §4.4 structures rule, §5.5 summary)', '');
  L.push(`Decision rule (pre-registered, §4.4): a "better / worse" claim needs the ordering of the governing MoS (or frequency, or whirl speed) against the reference to hold under every one of the ${PERTS.length} one-at-a-time perturbations (±20 % per material class, ±50 % servo / hinge stiffness, ±50 % D-box GJ). The rule has no tolerance band: "equal" means the same value as the reference (the same member or mode governs with the same section), so there is no ordering; "|Δ| < 2 %" marks a robust or non-robust ordering that is small, for information only (a practical floor would be a deviation from §4.4). Flags are reported when the nominal value triggers them and marked "robust" only if they trigger at both ends of every perturbation. "As built" is before the F11 re-sizing; every member is then re-sized to MoS ≥ 0, so a negative as-built margin is a mass cost (last column), not a flight restriction. Tip deflection is the largest LC1 rotor-station deflection of a rotor-carrying member.`, '');
  L.push(table(['design', 'governing member, LC (as built)', 'MoS as built → sized', 'governing MoS vs ref', 'tilt-arm MoS vs ref', 'max LC1 tip defl. mm (member) / ratio', 'disc misalign ° / wing twist °', 'tilt-arm f1 Hz vs ref', 'closest member mode to a pre-registered band', 'V_wf m/s (V_D; 1.5 V_D) vs ref', FLOWN ? `servo need (FoS 1.5): rated N·m, sim all flown runs (deciding) / sim without S / resolved / plan sum (fitted)${FL}${FX}` : 'servo need (FoS 1.5): rated N·m, sim / resolved / plan sum (fitted)', 'added mass kg: wing Δref / tubes Δref (+ shaft)', 'flags (robustness)'],
    PRIMARY.map((id) => {
      const d = decision[id], o = d.ordering, c = d.closestMode, w = d.whirl.reduce((a, q) => (!a || q.Vwf < a.Vwf ? q : a), null), sv = d.servos[0];
      const fl = Object.entries(d.flags).filter(([, v]) => v).map(([k, v]) => `${k} ${v}`).join('; ') || 'none';
      const cm = c ? `${c.member} ${c.kind} ${f(c.f, 1)} Hz: ${c.dist < 0 ? `**inside** (${(c.resonance || []).join(', ')})` : `${f(100 * c.dist, 1)} % outside`}` : '—';
      return [name(id), `${d.governing}, ${d.governingLC}`, `${sgn(d.minMoSBuilt)} → ${sgn(d.minMoSSized)}`, o ? o.minMoS : '(reference)', o ? o.tiltArmMoS : '(reference)', `${f(d.maxTipDeflMm, 1)} (${d.maxTipDeflMember}) / ${f(d.maxDeflRatio)}`, `${f(d.maxMisalignDeg)} / ${f(d.tipTwistLC1Deg)}`, `${f(d.tiltArmF1, 1)}${o ? ` (${o.frontF1})` : ''}`, cm, `${f(w?.Vwf, 1)} (${f(d.VD, 1)}; ${f(1.5 * d.VD, 1)})${w?.flagAbs || w?.flagRel ? ' **flag**' : ''}${o ? ` ${o.Vwf}` : ''}`, sv ? (FLOWN ? `${f(sv.ratedNm)} fitted: ${f(Math.max(...d.servos.map((q) => q.ratedNeededSim)), d.servos.some((q) => q.ratedNeededSim >= 100) ? 0 : 2)} / ${f(Math.max(...d.servos.map((q) => q.ratedNeededSimInfo)))} / ${f(sv.ratedNeededAnalytic)} / ${f(sv.ratedNeededPlan)}` : `${f(sv.ratedNm)} fitted: ${f(sv.ratedNeededSim)} / ${f(sv.ratedNeededAnalytic)} / ${f(sv.ratedNeededPlan)}`) : '—', `${sgn(d.addedMass.wingVsRefKg, 3)} / ${sgn(d.addedMass.tubesVsRefKg, 3)}${d.addedMass.shaftKg ? ` (+ ${f(d.addedMass.shaftKg, 3)})` : ''}`, fl];
    })));
  L.push('');
  L.push(FLOWN
    ? `Servo need${FL} = FoS ${FACTORS.fos} × hinge moment / (efficiency × linkage) as a catalogue rated (stall) torque, i.e. the rating at which the hinge-referred MoS is 0, for the flown 99.9th percentile over all flown runs (deciding, D4 item 11; the larger of the two pods), the same without group S (information), the resolved analytic hinge moment and the plan's analytic sum (which adds the 90°/s tilt-rate gyroscopic term about the pod roll axis, §8). Against the bare rated torque the need is 0.9 × these values. A shared servo (#10) carries both pods. ${hingeBasis?.agreement?.sameAnswerEveryServo ? `${FX ? `${FX.trim()} ` : ''}The deciding and the without-S needs agree within ${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => Math.abs(q.ratedNeededSim - q.ratedNeededSimInfo))).filter(Number.isFinite)), 2)} N·m on every design (§8). ` : ''}The per-design verdict is in §0.2 (5).`
    : `Servo need = FoS ${FACTORS.fos} × hinge moment / (efficiency × linkage) as a catalogue stall torque, for the sim peak (${hingeSource.startsWith('PRELIMINARY') ? 'one calm transition flight per design; the campaign 99.9th percentile replaces it' : 'campaign 99.9th percentile'}), the resolved analytic hinge moment and the plan's analytic sum (which adds the 90°/s tilt-rate gyroscopic term about the pod roll axis, §8). A shared servo (#10) carries both pods.`, '');

  L.push('![Structural margins per placement: governing MoS as built, tilt-arm f1 and whirl speed with the range over the 12 perturbations](figures/structures-margins.svg)', '');

  // ---------------------------------------------------------------- 0.2 open risks
  L.push('## 0.2 Open structural risks: resolved or stated', '');
  const st = openRisks.tiltStrike || {};
  if (openRisks.swapPusher) {
    const sp = openRisks.swapPusher, s8 = st['swap-pusher'];
    L.push(`**(1) \`swap-pusher\` rear-leg clearance (D2 item 2) and the CG fallback (D2 item 4).** The 0.2 mm is the margin over the pre-registered 10 mm strike rule at the −10° servo limit, not a margin to contact. The E4 sweep (0.25° steps, gear legs at x ${f(sp.gearXRear, 3)} m) gives the disc-to-structure clearance against the back-tilt angle: ${sp.clearanceProfile.map((q) => `${q.marginMm} mm at ${f(q.angleDeg, 2)}° (${q.owner})`).join(', ')}. In range the closest structure is ${s8?.minOwner} (${f(s8?.minClearanceMm, 1)} mm at ${f(s8?.minAtDeg, 1)}°); beyond about −10.5° the boom closes at ≈ 4 mm per degree and contact is at ${f(s8?.contactBackDeg, 2)}°, ${f(s8?.marginToContactDeg, 2)}° past the flown limit. The leg station therefore moves the in-range minimum by ≈ 1 mm per mm (a build-tolerance item, as D2 says) but not the contact angle. The angular margin to contact is the comparable quantity across designs:`, '');
    L.push(table(['design', 'flown servo min °', '10 mm strike °', 'contact °', 'margin to contact °', `hinge moment that closes it N·m at ${ASSUMPTIONS.servoK} N·m/rad (at ${0.5 * ASSUMPTIONS.servoK}, servo K ×0.5)`],
      PRIMARY.filter((id) => st[id]).map((id) => { const q = st[id]; return [name(id), f(q.flownMinDeg, 0), f(q.strikeBackDeg, 2), f(q.contactBackDeg, 2), `**${f(q.marginToContactDeg, 2)}**`, `${f(q.closingMomentNm)} (${f(q.closingMomentNmSoft)})`]; })));
    L.push('');
    const gaps = PRIMARY.filter((id) => st[id]?.marginToContactDeg != null).map((id) => st[id].marginToContactDeg), cms = PRIMARY.filter((id) => st[id]?.closingMomentNm != null).map((id) => st[id].closingMomentNm);
    L.push(`Every design's margin to contact is ${f(Math.min(...gaps), 2)}–${f(Math.max(...gaps), 2)}°, and with the pre-registered servo holding stiffness (${ASSUMPTIONS.servoK} N·m/rad, no mechanical stop) a hinge moment of ${f(Math.min(...cms))}–${f(Math.max(...cms))} N·m closes it, the same order as the resolved analytic hinge moment (§8). This is a **common** risk, not a \`swap-pusher\` one: its ${f(s8?.marginToContactDeg, 2)}° lies between \`short-pods\` (${f(st['short-pods']?.marginToContactDeg, 2)}°) and the reference (${f(st.ref?.marginToContactDeg, 2)}°). Mitigation for every design: a mechanical tilt stop at the flown servo minimum and a bench measurement of the servo holding stiffness. CG fallback: the F2 closest-feasible CG is ${f(sp.cgShiftMm, 2)} mm aft of the reference station (${f(sp.cgPercentMAC, 2)} % vs ${f(sp.refCgPercentMAC, 2)} % MAC), static margin ${f(100 * sp.staticMargin, 1)} % (reference ${f(100 * sp.refStaticMargin, 1)} %). That equals moving the ${f(sp.batteryKg, 2)} kg battery ${f(sp.batteryShiftEquivMm, 1)} mm, inside any build CG tolerance, and has no structural consequence. Resolved: no action beyond weighing the built aircraft.`, '');
    if (FLOWN) {
      const rows = PRIMARY.flatMap((id) => Object.entries(FD()[id]?.strikeMoment?.byServo || {}).map(([nm, q]) => ({ id, nm, q, shared: decision[id].servos.find((v) => v.servo === nm)?.shared, med: FD()[id].hinge.find((h) => h.servo === nm)?.info.medianNm }))).filter((r) => r.q.runs);
      const pod = rows.filter((r) => !r.shared), pc = (r, k) => r.q[k] / r.q.runs;
      const cs = rows.find((r) => r.shared);
      L.push(`**Flown hinge moments against the closing moment${FLB}.** The flown per-run peak hinge moments without group S have a median of ${f(Math.min(...pod.map((r) => r.med)))}–${f(Math.max(...pod.map((r) => r.med)))} N·m and a 99.9th percentile of ${f(Math.min(...pod.map((r) => r.q.q999Nm)))}–${f(Math.max(...pod.map((r) => r.q.q999Nm)))} N·m per pod, against closing moments of ${f(Math.min(...cms))}–${f(Math.max(...cms))} N·m: ${f(100 * Math.min(...pod.map((r) => pc(r, 'aboveClosing'))), 0)}–${f(100 * Math.max(...pod.map((r) => pc(r, 'aboveClosing'))), 0)} % of the runs per servo reach a peak above the closing moment at the pre-registered stiffness, ${f(100 * Math.min(...pod.map((r) => pc(r, 'aboveClosingSoft'))), 0)}–${f(100 * Math.max(...pod.map((r) => pc(r, 'aboveClosingSoft'))), 0)} % at half of it (the highest share: ${name(pod.reduce((a, r) => (pc(r, 'aboveClosing') > pc(a, 'aboveClosing') ? r : a)).id)}, the smallest angular margin)${cs ? `; the shared servo of \`collective-shaft\` logs the sum over both pods (${f(100 * pc(cs, 'aboveClosing'), 0)} %, an overstatement per pod)` : ''}. The flown tilt minimum equals the clip in every run and no run went beyond contact, but that is no evidence here: the sim assembly is rigid and the servo step clamps the angle to its travel even when a load beyond stall back-drives it. The tilt angle at the moment of the peak is not logged, so this is a bound, not a strike count (results/flown-loads.md §4). **The flown moments strengthen the mitigation above:** with the pre-registered holding stiffness alone, the moments the servo holds in flight would close the margin to contact on every design, so the mechanical tilt stop at the flown servo minimum is required, and the bench holding stiffness decides how close the disc comes before the stop takes the load.`, '');
    }
  }
  if (openRisks.crossShaft) {
    const c = openRisks.crossShaft, wp = c.windupByPerturbation;
    L.push(`**(2) \`collective-shaft\` cross-shaft wind-up (D2 item 3).** Ø${f(1000 * c.built.D, 0)} × ${f(1000 * c.built.wall, 1)} mm roll-wrapped: ${f(c.built.windupDeg, 3)}° under M_diff ${f(c.MdiffNm, 3)} N·m against the 0.5° limit; with the roll-wrapped properties ±20 %: ${Object.entries(wp).map(([k, v]) => `${k} → ${f(v, 3)}°`).join(', ')}. **The pass is not robust**: a 20 % lower shear modulus (or a laminate nearer 0/90 than ±45) fails it, and crank / coupling backlash adds directly to the differential tilt (the 0.01° left over is below any real backlash). M_diff assumes Ω_max and 2 rad/s body rate (a bound; flown body rates are not logged in the campaign metrics). Catalogue options (wind-up nominal / with G −20 %, mass, fits the ${f(c.fairingThicknessMm, 0)} mm fairing):`, '');
    L.push(table(['shaft', 'wind-up °', 'wind-up ° (G −20 %)', 'mass kg', 'fits fairing', 'K shaft half N·m/rad'], c.options.map((q) => [`Ø${f(1000 * q.D, 0)} × ${f(1000 * q.wall, 1)}`, f(q.windupDeg, 3), `${f(q.windupDegG08, 3)}${q.windupDegG08 > ASSUMPTIONS.windupMaxDeg ? ' (fail)' : ''}`, f(q.massKg, 3), q.fitsFairing ? 'yes' : 'no', f(q.kShaft, 0)])));
    L.push('');
    L.push(`No Ø16 shaft passes with G −20 % (even solid); Ø20 × 1.5 mm passes robustly and is lighter than the frozen Ø16 × 3, but needs a fairing about 23 mm thick (CdA grows). The study flies the frozen Ø16 × 3 (D2); for hardware the team should measure the shaft GJ and the crank / coupling backlash, or go to Ø20. **Whirl:** the shaft half is the softest spring (K shaft ${f(c.whirl.kShaft, 0)} vs arm ${f(c.whirl.kArm, 0)} and post ${f(c.whirl.kPost, 0)} N·m/rad), V_wf ${f(c.whirl.Vwf, 1)} m/s is below V_D ${f(c.whirl.VD, 1)} m/s itself (1.5 V_D ${f(1.5 * c.whirl.VD, 1)}). Clearing 1.5 V_D needs K ≥ ${f(c.whirl.Kneeded15VD, 0)} N·m/rad, i.e. a shaft half of ${c.whirl.kShaftNeeded ? `${f(c.whirl.kShaftNeeded, 0)} N·m/rad (GJ ≈ ${f(c.whirl.GJneeded, 0)} N·m², about ${f(c.whirl.GJneeded / (c.whirl.kShaft * c.span / 2), 1)} × the frozen shaft)` : 'more than the arm and post allow (not reachable by the shaft alone)'}. The flag is robust (§10). The antisymmetric pod mode twists the shaft without loading the shared servo, so the servo-in-series caveat does not soften that mode, but the symmetric mode goes through the servo as for every design.`, '');
    if (FLOWN && c.flownBound) {
      const b = c.flownBound;
      // [fixed data] PLAN D5 item 5 (proposal P2 not adopted): the one-pod bound is information, not a check
      const sameB = b.deciding && b.info && Math.abs(b.deciding.MNm - b.info.MNm) <= 0.005 * b.info.MNm;
      L.push(`**Wind-up on the flown data${FLB}${FXB}.** The campaign logs the shared servo's moment only as the sum over both pods (the differential moment that twists the shaft is not logged, nor are body rates), so the pre-registered E5 check keeps the analytic M_diff ${f(c.MdiffNm, 3)} N·m (${f(c.built.windupDeg, 3)}°, unchanged). Information bound (post-hoc, not the check): the whole flown 99.9th percentile on one shaft half, ${f(b.deciding?.MNm)} N·m on the deciding basis${sameB ? ` (${f(b.info?.MNm)} N·m without group S)` : `; ${f(b.info?.MNm)} N·m without group S`}, would twist it ${f(b.deciding?.windupDeg)}°${sameB ? '' : ` (${f(b.info?.windupDeg)}°)`} (limit ${b.limitDeg}°; torsion MoS ${sgn(b.deciding?.torsionMoS)} with FoS 1.5 and the fitting factor). ${b.deciding?.windupDeg > b.limitDeg ? 'The bound exceeds the limit only because it treats a common-mode moment as differential.' : 'Even this bound passes the limit.'}${FIXED ? ` **PLAN D5 item 5${FXB}:** the one-pod bound is not a valid wind-up check (proposal P2 not adopted); the analytic E5 check stays, and the action is to measure the shaft GJ and the crank / coupling backlash, or to log the differential pod moment in flight.` : ' It says only that the flown data cannot clear the wind-up check, which stays as measured-GJ-and-backlash work.'}`, '');
    }
  }
  if (openRisks.wingtipWhirl) {
    const w = openRisks.wingtipWhirl;
    L.push(`**(3) \`wingtip-tilt\` whirl flag.** V_wf ${f(w.Vwf, 1)} m/s ≈ V_D ${f(w.VD, 1)} m/s (1.5 V_D ${f(1.5 * w.VD, 1)}); the wing D-box torsion is the soft spring (K wing ${f(w.kWing, 0)} vs arm ${f(w.kArm, 0)} and post ${f(w.kPost, 0)} N·m/rad). With D-box GJ ×0.5 / ×1.5: ${Object.entries(w.VwfGJ).map(([k, v]) => `${k} → ${f(v, 1)} m/s`).join(', ')}. Clearing 1.5 V_D needs K ≥ ${f(w.Kneeded15VD, 0)} N·m/rad, i.e. ${w.kWingNeeded ? `wing torsion ≈ ${f(w.kWingNeeded, 0)} N·m/rad (${f(w.gjFactorNeeded, 1)} × the D-box GJ)` : 'more than the arm and post allow (not reachable by the wing alone)'}. The flag is robust; a real whirl analysis with a measured wing GJ and pod pitch / yaw stiffness is required before flying above about ${f(w.Vwf / 1.5, 0)} m/s (V_wf / 1.5).`, '');
  }
  if (openRisks.tailboomStub) {
    const t = openRisks.tailboomStub;
    L.push(`**(4) \`tailboom-bars\` rear lift stub resonance.** ${t.member} (L ${f(t.L, 3)} m, Ø25 × ${f(1000 * t.wallSized, 1)} mm sized): f1 ${f(t.f1, 1)} Hz against the lift hover 1P ${f(t.hover1PHz, 1)} Hz (band ±15 %: ${f(t.band1P[0] * 0.85, 1)}–${f(t.band1P[1] * 1.15, 1)} Hz). The flag is robust (inside under every perturbation, §10). Above the band only a ${f(2 * t.band1P[0] * 0.85 - t.band1P[1] * 1.15, 1)} Hz gap (${f(t.band1P[1] * 1.15, 1)}–${f(2 * t.band1P[0] * 0.85, 1)} Hz) is left before the 2P band, so stiffening cannot clear it; only a softer stub (below ${f(t.band1P[0] * 0.85, 1)} Hz) or a heavier tip does. Section options (same tip mass, equivalent-mass scaling of the module's Rayleigh value ${f(t.mTipEqKg, 3)} kg; LC5b clamp margin from the module's clamp resultants):`, '');
    L.push(table(['section', 'f1 Hz', 'vs band (+ outside / − inside)', 'LC5b MoS', 'tube mass kg'], t.options.map((q) => [`Ø${f(1000 * q.D, 0)} × ${f(1000 * q.wall, 1)}`, f(q.f1, 1), `${q.dist >= 0 ? '+' : '−'}${f(100 * Math.abs(q.dist), 1)} %`, sgn(q.mosLC5b), f(q.massKg, 3)])));
    L.push('');
    const o20 = t.options.find((q) => Math.abs(q.D - 0.020) < 1e-9 && Math.abs(q.wall - 0.0015) < 1e-9);
    if (o20) L.push(`A Ø20 × 1.5 mm stub clears the band by only ${f(100 * o20.dist, 1)} % (a +20 % tube modulus moves it ≈ 9.5 % up, back inside) with LC5b MoS ${sgn(o20.mosLC5b)}; Ø20 × 1.0 clears it by ${f(100 * (t.options.find((q) => Math.abs(q.D - 0.020) < 1e-9 && Math.abs(q.wall - 0.001) < 1e-9)?.dist ?? NaN), 1)} % but fails LC5b.`, '');
    L.push('Softening the stub to clear the band costs LC5b margin (the hand load governs the stub); the practical route is to build it as drawn, tap-test the stub with motor and prop fitted, and detune (tip mass, or a Ø20 stub with a doubler at the clamp) only if the measured mode sits within ±15 % of the hover 1P. The lift rotors also spin down through every lower frequency in each transition (all designs); that crossing is brief and is not a flag.', '');
  }
  if (FLOWN) {
    const w = (id, k) => Math.min(...decision[id].servos.map((q) => q[k]).filter(Number.isFinite));
    const wq = (id, k) => Math.max(...decision[id].servos.map((q) => q[k]).filter(Number.isFinite));
    const yn = (v) => (v ? '**yes**' : 'no');
    const big = (id, b, k) => decision[id].servos.some((q) => q.biggerServo?.[b]?.[k]);
    L.push(`**(5) Hinge-moment margins (SKY3-003)${FLB}${FXB}.** The SKY3-003 basis is now the flown 99.9th-percentile hinge moment (PLAN §5.1 LC6, D4 item 10) over all flown runs (deciding, D4 item 11; group S kept), checked with FoS 1.5 against the hinge-referred torque (rated × η 0.9) and the bare rated torque; the same without group S is post-hoc and for information. Worst servo of each design ("rated needed" = the catalogue rating at which the hinge-referred MoS is 0; × 0.9 for the bare rated torque):`, '');
    L.push(table(['design', 'deciding 99.9th N·m (runs)', 'MoS hinge-ref. / rated', 'bigger servo: hinge-ref. / rated', 'set by (largest run)', 'without S 99.9th N·m (runs)', 'MoS hinge-ref. / rated', 'bigger servo: hinge-ref. / rated', 'rated needed N·m: deciding / without S', 'pre-campaign calm flight N·m'],
      PRIMARY.map((id) => { const top = (FD()[id]?.hinge || []).map((h) => h.deciding.drivers[0]).filter(Boolean).reduce((a, q) => (!a || q.peakNm > a.peakNm ? q : a), null); const rn = wq(id, 'ratedNeededSim'); return [name(id), `${f(wq(id, 'simPeakNm'))} (${decision[id].servos[0].simRuns})`, `${sgn(w(id, 'simMoS'))} / ${sgn(w(id, 'simMoSRated'))}`, `${yn(big(id, 'deciding', 'hingeReferred'))} / ${yn(big(id, 'deciding', 'rated'))}`, top ? `${top.group}, ${top.scenario}${top.status ? ` (${top.status})` : ''}` : '—', `${f(wq(id, 'simPeakInfoNm'))} (${decision[id].servos[0].simRunsInfo})`, `${sgn(w(id, 'simMoSInfo'))} / ${sgn(w(id, 'simMoSInfoRated'))}`, `${yn(big(id, 'info', 'hingeReferred'))} / ${yn(big(id, 'info', 'rated'))}`, `${f(rn, rn >= 100 ? 0 : 2)} / ${f(wq(id, 'ratedNeededSimInfo'))}`, f(wq(id, 'preCampaignSimNm'))]; })));
    L.push('');
    const need = (b, k) => PRIMARY.filter((id) => big(id, b, k)), pass = (b, k) => PRIMARY.filter((id) => !big(id, b, k));
    // [fixed data] PLAN D5 items 1–2: the bases agree on the fixed campaign; the pre-fix values are reported here once
    const A = hingeBasis?.agreement || {}, SF = supersededPreFix(), fd = hingeBasis?.fixedData;
    const sPk = (shared, k) => PRIMARY.flatMap((id) => decision[id].servos.filter((q) => !!q.shared === shared).map((q) => fd?.groupSPeaks?.[id]?.[q.servo]?.[k])).filter(Number.isFinite);
    const rng = (v, d = 2) => (v.length ? (f(Math.min(...v), d) === f(Math.max(...v), d) ? f(v[0], d) : `${f(Math.min(...v), d)}–${f(Math.max(...v), d)}`) : '—');
    const servoNeed = (id) => `${name(id)} ${f(wq(id, 'ratedNeededSim'))} (${f(wq(id, 'ratedNeededSimRated'))})`;
    L.push(`**Verdict (deciding basis)${FXB}.** A bigger tilt servo is needed for ${need('deciding', 'hingeReferred').map(name).join(', ') || 'none'} against the hinge-referred torque (passes: ${pass('deciding', 'hingeReferred').map(name).join(', ') || 'none'}), and for ${need('deciding', 'rated').map(name).join(', ') || 'none'} against the bare rated torque (passes: ${pass('deciding', 'rated').map(name).join(', ') || 'none'}). The rated torque that covers the worst servo of each design (hinge-referred MoS 0 at FoS 1.5; in brackets the bare-rated check): ${PRIMARY.map(servoNeed).join(', ')} N·m, against the fitted ${f(servoRated('ref', decision.ref.servos[0].servo))} N·m per pod${PRIMARY.some((id) => decision[id].servos.some((q) => q.shared)) ? ` and ${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.filter((q) => q.shared).map((q) => q.ratedNm))))} N·m for the shared servo of \`collective-shaft\`` : ''}.`, '');
    if (FIXED) {
      const agree = A.sameAnswerEveryServo, noS = !(A.groupSInTopTwo || []).length;
      L.push(`**The two D4 item 11 bases on the fixed data${FXB} (PLAN D5 items 1–2).** ${agree ? `The deciding 99.9th percentile equals the one without group S within ${f(A.maxAbsDiffNm, 3)} N·m (${f(100 * A.maxRelDiff, 2)} %) on every servo, and the bigger-servo answer is the same on both bases and both torques for every servo.` : `The bigger-servo answer differs between the bases for ${(A.differentAnswer || []).join(', ')} (largest difference of the 99.9th percentile ${f(A.maxAbsDiffNm, 3)} N·m).`} ${noS ? 'No group S run is among the two largest runs of any servo' : `A group S run is among the two largest runs of ${(A.groupSInTopTwo || []).join(', ')}`}: the group S runs peak at up to ${f(Math.max(...sPk(false, 'maxNm')))} N·m per pod (largest E10 swirl-on run per servo: ${rng(sPk(false, 'swirlOnMaxNm'))} N·m)${sPk(true, 'maxNm').length ? ` and ${f(Math.max(...sPk(true, 'maxNm')))} N·m on the shared servo (swirl-on ${rng(sPk(true, 'swirlOnMaxNm'))} N·m)` : ''}, so the extra runs only shift the interpolated percentile. ${agree && noS ? 'Leaving group S out is no longer needed: the pre-registered basis (all flown runs, §5.1 LC6) decides as registered, and the post-hoc proposal to leave out the swirl-on runs (P1) is withdrawn (D5 item 2).' : 'The pre-registered basis (all flown runs) decides (D4 item 11).'}${SF ? ` *Superseded artefact of the E10 defect, reported once:* before the fix the defective swirl-on runs had raised the deciding 99.9th percentile of ${SF.designs.length} designs, ${SF.farDesigns.length} of them to ${f(SF.farPodLo, 1)}–${f(SF.farPodHi, 0)} N·m per pod${SF.farShared.length ? ` (${SF.farShared.map((v) => f(v, 1)).join(', ')} N·m on the shared servo)` : ''}${SF.nearDesigns.length ? ` and ${SF.nearDesigns.map(name).join(', ')} to ${SF.nearNm.map((v) => f(v)).join(' / ')} N·m` : ''}, so the deciding basis then read "bigger servo" for ${SF.needHinge} of ${SF.n} designs against the hinge-referred torque (passes: ${SF.passHinge.map(name).join(', ') || 'none'}) and ${SF.needRated} of ${SF.n} against the rated torque (passes: ${SF.passRated.map(name).join(', ') || 'none'}). Those values measured the defect in the swirl normalisation, not a load on the design; they are superseded and documented in [results/swirl-fix.md](results/swirl-fix.md) §9.` : ''}`, '');
    }
    L.push(`**Information basis (without group S, post-hoc).** A bigger servo is needed for ${need('info', 'hingeReferred').map(name).join(', ') || 'none'} against the hinge-referred torque (passes: ${pass('info', 'hingeReferred').map(name).join(', ') || 'none'}) and for ${need('info', 'rated').map(name).join(', ') || 'none'} against the rated torque (passes: ${pass('info', 'rated').map(name).join(', ') || 'none'}); a rating of ${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.filter((q) => !q.shared).map((q) => q.ratedNeededSimInfo))))} N·m per pod (${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.filter((q) => q.shared).map((q) => q.ratedNeededSimInfo))))} N·m for the #10 shared servo) covers every design on it. The largest peaks there come from motor-failure (G12) and tilt-jam (G14) runs, most of them crashed; without the crashed runs the 99.9th percentile is lower (results/flown-loads.md §1.2). The analytic plan sum is a comparison only (D4 item 10): MoS ${sgn(Math.min(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.planMoS))))} … ${sgn(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.planMoS))))} against the hinge-referred torque; the resolved hinge component ${sgn(Math.min(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.analyticMoS))))} … ${sgn(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.analyticMoS))))}; the flown 99.9th percentile without S is ${f(Math.min(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.simPeakInfoNm / q.analyticNm))))}–${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.simPeakInfoNm / q.analyticNm))))} × the resolved analytic moment. Still open: the servo holding stiffness (bench)${FIXED && A.sameAnswerEveryServo ? `, and the choice of a catalogue servo of at least the rating above${FXB}` : ', and the choice of servo, which the deciding basis cannot size for most designs'}.`, '');
  } else
  L.push(`**(5) Hinge-moment margins (SKY3-003).** The plan's analytic sum, a comparison bound and not the §5.1 basis (D-E11-6), falls below FoS 1.5 for every design against the available hinge torque (rated × linkage efficiency 0.9; §8, MoS ${sgn(Math.min(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.planMoS))))} … ${sgn(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.planMoS))))}); the resolved hinge component passes (MoS ${sgn(Math.min(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.analyticMoS))))} … ${sgn(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.map((q) => q.analyticMoS))))}); the sim side ${hingeSource.startsWith('PRELIMINARY') ? 'is one calm flight per design and is not yet the §5.1 basis' : 'is the campaign 99.9th percentile'}. A servo rated ≥ ${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.filter((q) => !q.shared).map((q) => q.ratedNeededPlan))))} N·m (single pod) and ≥ ${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.filter((q) => q.shared).map((q) => q.ratedNeededPlan))))} N·m (the #10 shared servo) covers even the plan sum; the fitted servos (${f(servoRated('ref', decision.ref.servos[0].servo))} N·m per pod, ${f(Math.max(...PRIMARY.flatMap((id) => decision[id].servos.filter((q) => q.shared).map((q) => q.ratedNm))))} N·m for the #10 shared servo) cover the resolved moment. Open until the campaign hinge moments are run through \`node scripts/structures.js --campaign docs/placement-study/campaign/results.jsonl\` (or \`scripts/placement-flown-loads.js\`) and the servo holding stiffness is measured.`, '');
  L.push('**(6) Landing-gear legs.** The skid-gear CdA of 0.0025 m² used by every design is a faired-leg budget (the drawn legs are ≈ 0.0121 m² unfaired; four bare 10 mm legs ≈ 0.005 m²). It cancels in the paired deltas, but the built aircraft needs leg fairings to meet it (a part to make and repair, counted under the gear in the BOM); the gear stubs themselves are not checked here (D-E11-11), only their reactions in LC3.', '');
  if (FLOWN && flownLoads) {
    const D = FD(), ids = PRIMARY.filter((id) => D[id]);
    const lf = (id) => D[id].loadFactor, td = (id) => D[id].touchdown;
    const over2 = ids.filter((id) => lf(id).runsAboveN2 > 0), rest = ids.filter((id) => !over2.includes(id));
    const hard = ids.reduce((a, id) => a + td(id).runsAboveVDesign, 0), hardFF = ids.reduce((a, id) => a + td(id).aboveVDesign.faultFree, 0);
    const byG = {}; for (const id of ids) for (const [g, n] of Object.entries(td(id).aboveVDesign.byGroup)) byG[g] = (byG[g] || 0) + n;
    const capU3 = ids.filter((id) => td(id).capacity?.runsAboveUltCapacity > 0);
    const vmaxId = ids.reduce((a, id) => (!a || td(id).sinkMax > td(a).sinkMax ? id : a), null);
    const gC = (g) => ids.filter((id) => D[id].gusts[g]?.overNGustC > 1).length;
    const hp = ids.map((id) => D[id].hoverPower?.rpmRatioEst).filter(Number.isFinite);
    L.push(`**(7) Flown loads against the limit cases${FLB}.** PLAN §5.1 defines LC1–LC5 analytically (LC3 is pinned to the 1.5 m/s SKY3-020 sink rate; V_D = 1.25 V_max,level), and §5 has no rule that re-sizes a member from a flown load: the only flown-data case is LC6 (item 5). No member is re-sized, the F11 sizing, the §4.4 orderings and the flags stand, and the comparison below is information (as the flown requirement checks are, D4 item 6). Flown runs without group S, crashed runs left out; the as-built capacity scales the weakest member's MoS with n (all LC2 and LC3 loads are proportional to n; results/flown-loads.md §2).`, '');
    L.push(table(['design', 'max flown n (no crash) ÷ LC2', 'weakest LC2 member as built: MoS at LC2 → at the flown max', 'touchdowns > 1.5 m/s: fault-free / faulted (max m/s)', 'weakest LC3 member as built: MoS at the max sink', 'G10 max n ÷ gust n at V_C', 'Ω_flown ÷ Ω_trim (hover power)'],
      ids.map((id) => { const l = lf(id), t = td(id), c = l.capacity, c3 = t.capacity; return [name(id), `${f(l.max)} g ÷ ${f(l.n2)} = ${f(l.maxOverN2)}${l.runsAboveN2 ? ' **> LC2**' : ''}`, c ? `${c.member} ${sgn(c.mos)} → ${sgn(c.mosAtFlownMax)}` : '—', `${t.aboveVDesign.faultFree} / ${t.aboveVDesign.faulted} (${f(t.sinkMax)})`, c3 ? `${c3.member} ${c3.lc} ${sgn(c3.mosAtMax)}` : '—', f(D[id].gusts.G10?.overNGustC), f(D[id].hoverPower?.rpmRatioEst, 3)]; })));
    L.push('');
    L.push(`- **LC2 exceeded${FLB}:** ${over2.length ? over2.map((id) => { const l = lf(id), c = l.capacity; return `${name(id)}, ${f(l.max)} g = ${f(l.maxOverN2)} × LC2 in ${l.runsAboveN2} run (${l.worst?.group}, ${l.worst?.scenario}; status ${l.worst?.status}${l.worst?.quadChutes ? `, ${l.worst.quadChutes} quad-chute` : ''}, max attitude ${f(l.worst?.maxAttitudeDeg, 0)}°). It stays below the LC2 ultimate ${f(l.n2Ult)} g, i.e. a member sized to MoS 0 at LC2 (the F11 re-sizing) keeps ${pct(l.n2Ult / l.max - 1, 0)} reserve on its allowable; as built, the ${c?.member ?? '—'} (MoS ${sgn(c?.mos)} at LC2) reaches its allowable at ${f(c?.nUltCapacity)} g, so that run takes it to its allowable`; }).join('; ') : 'none'}. Every other design's maximum is ${f(Math.min(...rest.map((id) => lf(id).maxOverN2)))}–${f(Math.max(...rest.map((id) => lf(id).maxOverN2)))} × LC2. The phase and load path of the peak are not logged.`);
    L.push(`- **Gust factor at V_C (an LC2 input):** exceeded in G10 (severe / moderate turbulence) by ${gC('G10')} of ${ids.length} designs, in G8 by ${gC('G8')}, in G9 by ${gC('G9')}; LC2 takes the larger V_D gust factor (n ${f(Math.min(...ids.map((id) => lf(id).n2)))}–${f(Math.max(...ids.map((id) => lf(id).n2)))}), which covers them except as stated above.`);
    L.push(`- **LC3 (1.5 m/s touchdown) exceeded${FLB}:** ${hard} no-crash runs touched down faster (${hardFF} fault-free, ${hard - hardFF} with a fault; by group ${Object.entries(byG).sort().map(([g, n]) => `${g} ${n}`).join(', ')}), the fastest ${f(td(vmaxId).sinkMax)} m/s (${name(vmaxId)}). With the E11 static equivalent (s_eff ${LOADS.sEff} m) a sink above ${f(td(ids[0]).vUlt)} m/s exceeds the LC3 ultimate, and the weakest as-built LC3 / LC3b member reaches its allowable in at least one run of ${capU3.length} of ${ids.length} designs (${capU3.map(name).join(', ') || 'none'}). Every such run is a wind / gust / turbulence case beyond the hover envelope or a motor failure, outside the SKY3-020 design touchdown; the consequence is a hard-landing inspection rule for the built aircraft, not a re-size (the gear-contact load itself is not logged).`);
    L.push(`- **V_D:** the G5 trim power curve still trims at its top grid speed (vMaxFw ${f(Math.max(...ids.map((id) => D[id].cruise.g5TrimVMaxFw ?? NaN)), 0)} m/s), so G5 does not bound V_max,level and E11 keeps the trim V_max (${f(Math.min(...ids.map((id) => D[id].cruise.vMaxLevelTrim)), 1)}–${f(Math.max(...ids.map((id) => D[id].cruise.vMaxLevelTrim)), 1)} m/s, V_D ${f(Math.min(...ids.map((id) => D[id].cruise.VD)), 1)}–${f(Math.max(...ids.map((id) => D[id].cruise.VD)), 1)} m/s); the campaign flew cruise up to ${f(Math.max(...ids.map((id) => D[id].cruise.maxCruiseSpeedFlown ?? NaN)), 1)} m/s. LC2 is unchanged.`);
    L.push(`- **Rotor speeds and modes:** rpm per phase and body rates are not logged; the flown steady hover (calm, fault-free, nominal mass) draws the trim hover power (Ω_flown ÷ Ω_trim ${hp.length ? (f(Math.min(...hp), 3) === f(Math.max(...hp), 3) ? `${f(hp[0], 3)} for every design` : `${f(Math.min(...hp), 3)}–${f(Math.max(...hp), 3)}`) : '—'}), so the hover end of the trim rpm bands holds and the mode placement against 1P / 2P (§6) and its flags are unchanged. The tilt range flown stays inside the contact angle by construction (item 1).`);
    // [fixed data] PLAN D5 item 5 (proposal P3 not adopted): no re-size from flown peaks; a hard-landing inspection rule
    if (FIXED) L.push(`- **PLAN D5 item 5${FXB}:** re-sizing members from the flown peaks (proposal P3) is not adopted; §5 has no such rule. Instead every touchdown faster than the 1.5 m/s design sink rate gets a hard-landing inspection on the built aircraft (manufacturability.md §1.1)${over2.length ? `, and the flown load factor above LC2 (${over2.map((id) => `${name(id)} ${f(lf(id).max)} g, a ${lf(id).worst?.group} run with ${lf(id).worst?.status} status`).join('; ')}) is reported against the as-built wing-root allowable (LC2 bullet above)` : ''}. ${(() => { const gS = hingeBasis?.fixedData?.groupSMaxLoadGNoCrash || {}, hi = ids.filter((id) => gS[id] > lf(id).max); return Object.keys(gS).length ? `Group S is not in these comparisons; its no-crash runs reach ${f(Math.min(...ids.map((id) => gS[id]).filter(Number.isFinite)))}–${f(Math.max(...ids.map((id) => gS[id]).filter(Number.isFinite)))} g, ${hi.length ? `above the maximum without S for ${hi.map(name).join(', ')}` : 'below every design\'s maximum without S'}.` : ''; })()}`);
    L.push('');
  }

  // ---------------------------------------------------------------- 0.3 design-specific measurements
  L.push('## 0.3 What must be measured on the real aircraft, by design', '');
  L.push('In addition to the common list in §1:', '');
  const mm = {
    ref: 'front-boom clamp proof test to the LC5b hand load with the re-sized wall; tilt hard stop at the flown minimum and the servo holding stiffness / backlash on the bench.',
    'wingtip-tilt': 'wing GJ (measured tip twist under a known torque) and a static wing test with the tip pod masses; pod-beam clamp at the wing; a ground vibration test of the pod pitch / yaw modes and a whirl analysis before flying above V_wf / 1.5.',
    'wide-booms': 'panel-joint proof test with the boom loads crossing the joint (bending and torsion); shear-web layup at the boom station.',
    'long-front-arm': 'front-boom tap test (lowest arm f1 of the set) and clamp proof test; tip deflection under hover thrust.',
    'short-pods': 'spar-cap layup and a wing static test to LC2 (spar cap governs as built); pod clearance to the wing leading edge.',
    'underslung-lift': 'lift-mount fitting below the boom (hub-offset torsion at the clamp) and the hover-pose ground clearance on the built gear.',
    'canted-lift': 'cant-wedge angle on the built motor mounts (±0.5°) and the wedge fitting under the lateral thrust component.',
    'low-boom': 'tilt-post bending and the arm torsion mode (lowest torsion of the set) by tap test; post-to-boom fitting proof test.',
    'swap-pusher': 'rear gear-leg station (≤ 0.2 mm aft of −0.395 m) and the disc clearance at −10° on the built aircraft; front lift-stub tap test (≈ 2 % below the 1P band edge); rear-arm torsion mode against the pusher cruise rpm (§6).',
    'tailboom-bars': 'rear lift-stub tap test with motor and prop fitted against the lift hover 1P (robust resonance flag); detune if within ±15 %.',
    'collective-shaft': 'shaft GJ torsion test, crank / coupling backlash and the differential wind-up under a known moment; bearing alignment and shaft runout; pod pitch stiffness including the shaft for the whirl analysis (robust flag).',
  };
  L.push(table(['design', 'design-specific measurement'], PRIMARY.map((id) => [name(id), mm[id] || '—'])));
  L.push('');
  if (FLOWN) {
    L.push('## 0.4 Changes on the final flown data', '');
    L.push(`This run reads the final campaign results (${hingeBasis?.deciding?.runs ?? '—'} flown runs with servo loads in the deciding basis, ${hingeBasis?.info?.runs ?? '—'} without group S). What the flown data change, each marked **[flown]** where it appears; everything else is as in the pre-flight E11 run (same inputs, same sections, same flags):`, '');
    const chg = [
      ['§0, §0.1, §0.2 (5), §3 LC6, §4, §8, §10', `LC6 sim hinge moment: from one calm transition flight per design to the flown 99.9th percentile over all flown runs (deciding, D4 item 11), with the basis without group S beside it (post-hoc, information); MoS against the hinge-referred and the bare rated torque (D4 item 10). SKY3-003 servo verdict: a bigger servo is needed for ${PRIMARY.filter((id) => decision[id].servos.some((q) => q.biggerServo?.deciding?.hingeReferred)).length} of ${PRIMARY.length} designs against the hinge-referred torque and ${PRIMARY.filter((id) => decision[id].servos.some((q) => q.biggerServo?.deciding?.rated)).length} against the rated torque (pre-flight: none on the one-flight sim value).`],
      ['§0.2 (1)', 'tilt-strike risk: the flown hinge moments exceed the moment that closes the margin to contact through the pre-registered holding stiffness; the mechanical tilt stop becomes required (risk strengthened, not a §4.4 flag).'],
      ['§0.2 (2)', 'cross-shaft wind-up: the check keeps the analytic M_diff (the flown data log only the shared servo\'s sum); an information bound on the flown moment is added.'],
      ['§0.2 (7)', 'new: flown load factors, touchdowns, gusts, V_D and rotor speeds against the limit cases; no re-size (PLAN §5 has no such rule), information.'],
      ['§8 figure', 'new figure figures/structures-hinge.svg (flown hinge moments against the servo).'],
      ['D-E11-12, D-E11-19, §14', 'the LC6 sim-side record and the limitation text.'],
      ['not changed', 'LC1–LC5, the sizing and wingFactor / tube hooks, member MoS, modes, whirl, deflections, the §4.4 orderings and flags, the rubric (no criterion uses flown data); summary.json fields read by the campaign aggregation (minMoSBuilt, governing, flags, rubric total).'],
    ];
    L.push(table(['where', 'change'], chg));
    L.push('');
    if (FIXED) {
      // [fixed data] PLAN D5 items 1, 2 and 5 on the E10-fixed campaign (the [flown] rows above stay as the record)
      const fd = hingeBasis.fixedData, A = hingeBasis.agreement || {}, SF = supersededPreFix();
      const nNeed = (b, k) => PRIMARY.filter((id) => decision[id].servos.some((q) => q.biggerServo?.[b]?.[k])).length;
      const cb = openRisks.crossShaft?.flownBound?.deciding, csTop = flownLoads?.designs?.['collective-shaft']?.hinge?.[0]?.deciding?.drivers?.[0];
      L.push(`**Changes on the E10-fixed data${FXB}** (PLAN D5 items 1, 2 and 5; the campaign file now holds ${fd.carriedByD5Item1} carried swirl-off records and ${fd.flownUnderFixedTag} swirl-on cells run again, [results/swirl-fix.md](results/swirl-fix.md)). Each is marked **[fixed data]** where it appears:`, '');
      L.push(table(['where', 'change'], [
        ['header, §0, §0.1, §0.2 (5), §4, §8, §10 (deciding columns)', `The D4 item 11 deciding basis (all flown runs, group S kept) is a physical load again: per design ${PRIMARY.map((id) => `${name(id)} ${f(Math.max(...decision[id].servos.map((q) => q.simPeakNm)))}`).join(', ')} N·m (worst servo). SKY3-003: a bigger servo for ${nNeed('deciding', 'hingeReferred')} of ${PRIMARY.length} designs against the hinge-referred torque and ${nNeed('deciding', 'rated')} of ${PRIMARY.length} against the rated torque, ${A.sameAnswerEveryServo ? `the same as without group S for every servo (percentiles within ${f(A.maxAbsDiffNm, 3)} N·m)` : 'different from the basis without group S for some servos'}. The pre-fix values are stated once, as a superseded artefact of the defect, in §0.2 (5).`],
        ['§0, §0.2 (5), §8, §8 figure, §14', 'The classification of the deciding basis by origin ("same", "set by group S", "set by non-physical swirl-on runs") is replaced by the agreement of the two bases (D5 items 1–2), and the note "the deciding basis cannot size a servo for most designs" by the rating that covers each design; the post-hoc proposal to leave out the swirl-on runs (P1) is withdrawn (D5 item 2).'],
        ['§0.2 (2)', `Wind-up information bound: the deciding basis is ${f(cb?.MNm)} N·m${csTop ? ` (set by the ${csTop.group} run "${csTop.scenario}")` : ''}, ${f(cb?.windupDeg)}° on one shaft half, no longer a swirl-on value; D5 item 5: the bound is not a valid check (P2 not adopted), the analytic E5 check stays, and the action is a measured GJ and backlash or a logged differential moment.`],
        ['§0.2 (7), manufacturability.md §1.1', 'D5 item 5: no re-size from flown peaks (P3 not adopted); every touchdown faster than 1.5 m/s gets a hard-landing inspection; the one flown load factor above LC2 is reported against the wing-root allowable; the group S load factors are stated. The load comparisons themselves (without group S) are unchanged.'],
        ['D-E11-20', 'Tooling record of this run (no new rule; the module and its version e11-3 are unchanged).'],
        ['structures.json', `Changed: the deciding-basis fields of the servos whose deciding value the defective runs had raised (${SF ? `${SF.designs.map(name).join(', ')}, and the sensitivity designs that use their flights` : 'see the deep diff'}; decision and openRisks.servoSizing: simPeakNm, simMoS, simMoSRated, ratedNeededSim, ratedNeededSimRated, biggerServo.deciding), designs.*.result.hinge (simPeakNm, simMoS, simMoSRated) and summary (hingeMinMoS, hingeMinMoSRated, servoFails.deciding), flownLoads.designs.*.servoVerdict.deciding and hinge[*].deciding (q999Nm, drivers), openRisks.crossShaft.flownBound.deciding, provenance; added hingeBasis.fixedData and hingeBasis.agreement. The information basis, LC1–LC5, sizing, modes, whirl, orderings, flags, rubric and the flown-load comparisons are unchanged.`],
        ['manufacturability.json', 'flown.ratedNeededDecidingNm and flown.biggerTiltServo.deciding follow the deciding basis; flown.decidingClass (the origin classification) is replaced by flown.basesAgree and flown.basisRule; flown.fittedRatedNm is added. Rubric scores, totals and verdicts are unchanged.'],
      ]));
      L.push('');
    }
  }

  // ---------------------------------------------------------------- 1 scope
  L.push('## 1. Scope, label and what must be measured (audit F27)', '');
  L.push('This is the preliminary sizing and screening method of PLAN §5 (E11), applied identically to every design. It is **not** structural substantiation: the geometry is the simulator builder geometry, the materials are handbook values, the load cases are the pre-registered set and the models are Euler–Bernoulli beams and single-cell Bredt–Batho torsion. Before any of these numbers is used to clear hardware:', '');
  for (const s of MUST_MEASURE) L.push(`- ${s}`);
  L.push('');

  // ---------------------------------------------------------------- 2 hooks
  L.push('## 2. Values to freeze into the registry (F9 / F11, before any study flight)', '');
  L.push('`structure.wingFactor` = 1 + Δm(spar caps + shear web + D-box skin + panel joints, both halves, vs the reference sized by the same rule) / the design\'s wing areal mass; frozen when it differs from 1.00 by more than 0.01 (§5.4). Harness: Δ of the fixed-route harness against the reference, power runs at 0.06 kg/m (F9), servo / signal runs at 0.012 kg/m; the station preserves the first moment of the difference. Tube Δ: F11 wall steps against the reference sized by the same rule (Δ = E_design − E_ref, E = Σ ρ L (A_sized − A_built)); booked in the registry as `hooks.tubeKg` → `mass.tubeDelta` when ≥ 0.1 % of MTOW, at the R-CG station (mass-only; PLAN.md D2, which resolves D-E11-10). "current hook" columns show the registry values this run was made with; a design whose proposed and current values agree is at the fixed point.', '');
  L.push(table(['design', 'wingFactor (raw → freeze)', 'current hook', 'Δ wing kg', 'harness Δ kg @ x (power / servo Δm)', 'current harness hook', 'tube Δ kg @ x', 'current tube hook', 'other'],
    IDS.filter((id) => id !== 'ref').map((id) => { const h = hooks[id], r = res[id]; return [name(id), `${f(h.wingFactorRaw, 3)} → **${f(h.wingFactor, 3)}**`, f(h.current.wingFactor, 2), sgn(r.summary.dWingKg, 3), `**${sgn(h.harnessKg, 3)} @ ${f(h.harnessX)}** (${sgn(h.dPowerM)} / ${sgn(h.dServoM)})`, `${f(h.current.harnessKg, 3)} @ ${f(h.current.harnessX)}`, `${sgn(h.tubeKg, 3)}${h.tubeX != null ? ` @ ${f(h.tubeX)}` : ''}${h.tubeBookable ? ' (≥ 0.1 % MTOW)' : ''}`, h.current.tubeKg ? `${sgn(h.current.tubeKg, 3)} @ ${f(h.current.tubeX)}` : '0', h.shaft ? `shaft → Ø${f(1000 * h.shaft.diameter, 0)} × ${f(1000 * h.shaft.wall, 1)} roll-wrapped (${sgn(h.shaft.dMassKg, 3)} kg)` : '']; })));
  L.push('');
  if (Object.keys(fixedPoint).length) {
    L.push('**Fixed-point check** (the proposed wingFactor and harness hooks applied to the params and the analysis re-run; the battery R-CG re-solve is the registry\'s step and is not done here):', '');
    L.push(table(['design', 'MTOW kg', 'wingFactor (re-run)', 'Δ vs proposed', 'harness kg (re-run)', 'Δ vs proposed', 'min MoS as built', 'CG % MAC (cruise, before R-CG)'], Object.entries(fixedPoint).map(([id, q]) => [name(id), f(q.mass, 3), f(q.wingFactorRaw, 3), sgn(q.dWingFactor, 3), f(q.harnessKg, 3), sgn(q.dHarnessKg, 3), f(q.minMoS), f(q.cgPercentMAC, 1)])));
    L.push('');
  }

  // ---------------------------------------------------------------- 3 conditions
  L.push('## 3. Load cases and per-design conditions', '');
  L.push(`Limit loads; ultimate = ${FACTORS.fos} × limit; fitting factor ${FACTORS.fitting} on every joint (incl. the tube at its clamp); bearing factor ${FACTORS.bearing} on pins.`, '');
  L.push(table(['LC', 'case', 'implementation'], [
    ['LC1', 'hover, maximum thrust', `every rotor at its maximum static thrust (15 °C, full SOC, \`staticThrustToWeight\`) with its reaction torque, inertia relief at n = ΣT/W; LC1b the moment-balanced maximum (twBalanced × hover shares)`],
    ['LC2', 'symmetric manoeuvre / gust', `n = max(2.5, Pratt at V_C ${LOADS.VC} m/s / U_de ${LOADS.UdeC} m/s, at V_D = ${LOADS.VDFactor} V_max,level / U_de ${LOADS.UdeD} m/s), own W/S and lift slope; wing lift = the 17 m/s trim strip loads × n (incl. the airfoil moment), inertia relief from every wing-carried mass; tail trim load × n on the tail carrier`],
    ['LC3', 'touchdown 1.5 m/s', `n_L = 1 + v²/(2 g s_eff) = ${f(landingFactor())} on every mass, rotors idle, gear reactions at the leg attachments (rigid-plane share by the CG station); LC3b one side first: 1.25 × LC3 with a 5° roll component`],
    ['LC4', 'motor-out', 'hover: each rotor at zero in turn, the others at maximum static thrust (bound of the allocator\'s trimmed values, D-E11-7); cruise: one tilt rotor out, the other at maximum thrust, full rudder (fin force by thin-airfoil flap effectiveness at V_C)'],
    ['LC5', 'transport / handling', `LC5a 3 g on each transport piece held at its joint (boom pieces; outer wing panels with what stays on them); LC5b ${LOADS.handV} N vertical + ${LOADS.handLat} N lateral at each motor mount, one at a time, member cantilevered from its clamp, the wing cantilevered from the centreline (D-E11-8)`],
    ['LC6', `tilt hinge${FL}`, `sim: per-run peak tilt-servo hinge moment (${hingeSource.startsWith('PRELIMINARY') ? 'one calm transition per design' : '99.9th percentile over all flown runs, group S kept: deciding, D4 item 11; without group S for information'}); analytic (comparison, D4 item 10): pod weight × n2 × pivot offset + H-force (${LOADS.hForceFrac} T_max) × offset + gyroscopic I_p Ω_max q + prop normal force (C_Nα ${LOADS.propCNalpha}/rad, α ${LOADS.cruiseAlphaDeg}°, V_C) × offset; checked against the servo rated torque with FoS 1.5 (SKY3-003), referred to the hinge through the modelled linkage (efficiency 0.9, ratio 1: 3.43 → 3.09 N·m)${FLOWN ? ' and against the bare rated torque (D4 item 10)' : ''}`],
  ]));
  L.push('');
  L.push(table(['design', 'MTOW kg', 'W/S Pa', 'a /rad', 'V_max m/s', 'V_D m/s', 'n gust V_C', 'n gust V_D', '**n (LC2)**', 'n (LC1) = T/W full SOC', 'n_L'],
    IDS.map((id) => { const c = res[id].conditions; return [name(id), f(models[id].mass, 3), f(c.WS, 1), f(c.aWing), f(c.vMaxLevel, 1), f(c.VD, 1), f(c.nGustC), f(c.nGustD), `**${f(c.n2)}**`, f(c.n1), f(c.nL)]; })));
  L.push('');

  // ---------------------------------------------------------------- 4 per-design table
  L.push('## 4. Per-design structural table', '');
  L.push('"As built" = builder sections (Ø25 × 23 mm tubes; the wing with the reference-sized spar and joints). "Sized" = after the F11 re-sizing (spar caps, web, D-box skin and joints to MoS ≥ 0; tube walls in 0.5 mm steps). Frequencies are of the sized structure (as built in brackets). Deflection ratio = max of (tip deflection / 1 % of length) and (tip deflection / 25 % of the prop-to-structure clearance) under LC1; ≤ 1 passes.', '');
  L.push(table(['design', 'governing (as built)', 'MoS as built', 'fails', 'MoS sized', 'defl. ratio', 'disc misalign °', 'wing tip twist LC1 °', 'tilt arm f1 Hz', 'tilt 1P / 2P band Hz', 'wing f bend / tors Hz', 'V_wf m/s (1.5 V_D)', FLOWN ? `hinge N·m sim deciding / sim without S / resolved analytic (available)${FL}${FX}` : 'hinge N·m sim / resolved analytic (available)', 'added mass kg (wing / tubes)'],
    IDS.map((id) => {
      const r = res[id], s = r.summary;
      const ti = models[id].rotors.findIndex((q) => q.tiltServo >= 0);
      const b = ti >= 0 ? [inputs[id].rpmHover[ti] / 60, inputs[id].rpmMax[ti] / 60] : null;
      const h = r.hinge[0];
      return [name(id), `${s.governing}, ${s.governingLC}`, sgn(s.minMoSBuilt), fails(s), sgn(s.minMoSSized), f(s.maxDeflRatio), f(s.maxMisalignDeg), `${f(s.tipTwistLC1Deg)}${s.twistFlag ? ' **flag**' : ''}`, `${f(s.frontF1, 1)} (${f(s.frontF1Built, 1)})`, b ? `${f(b[0], 0)}–${f(b[1], 0)} / ${f(2 * b[0], 0)}–${f(2 * b[1], 0)}` : '—', `${f(r.wing.fBend, 1)} / ${f(r.wing.fTors, 1)}`, `${f(s.VwfMin, 0)} (${f(1.5 * r.conditions.VD, 0)})${s.whirlFlags ? ' **flag**' : ''}`, h ? (FLOWN ? `${f(h.simPeakNm, h.simPeakNm >= 100 ? 0 : 2)} / ${f(h.simPeakInfoNm)} / ${f(h.analyticServoNm)} (${f(h.stallNm)})` : `${f(h.simPeakNm)} / ${f(h.analyticServoNm)} (${f(h.stallNm)})`) : '—', `${sgn(s.dWingKg, 3)} / ${sgn(s.dTubeKg, 3)}${r.shaft ? ` (+ shaft ${sgn(r.shaft.dMassKg, 3)})` : ''}`];
    })));
  L.push('');
  L.push('### 4.1 Members (right side; left mirrors it), primary designs', '');
  L.push(table(['design', 'member', 'L m', 'wall mm built → sized', 'governing LC (as built)', 'MoS as built', 'MoS by LC (as built): LC1 / LC2 / LC3b / LC4 / LC5b', 'f bend / tors Hz', 'LC1 tip defl. mm / slope °'],
    PRIMARY.flatMap((id) => res[id].pieces.filter((q) => q.side > 0).map((q) => {
      const lc = (k) => { const v = q.lcBuilt.filter((o) => o.lc === k); return v.length ? f(Math.min(...v.map((o) => o.mos))) : '—'; };
      return [name(id), q.id, f(q.L, 3), `${f(1000 * q.wallBuilt, 1)} → ${f(1000 * q.wallSized, 1)}`, q.govBuiltLabel, sgn(q.mosBuilt), `${lc('LC1')} / ${lc('LC2')} / ${lc('LC3b')} / ${lc('LC4')} / ${lc('LC5b')}`, `${f(q.fBend, 1)} / ${f(q.fTors, 1)}`, q.deflection.map((d) => `${f(d.deflMm, 1)} / ${f(d.slopeDeg)}`).join(', ') || '—'];
    }))));
  L.push('');

  // ---------------------------------------------------------------- 5 wing
  L.push('## 5. Wing spar, D-box and panel joints', '');
  L.push(`Cantilever from the centreline. Spar web on the c/4 line; caps UD carbon ${1000 * ASSUMPTIONS.capWidth} mm wide (min ${1000 * ASSUMPTIONS.capMin} mm), cap separation ${ASSUMPTIONS.depthEff} × airfoil depth; D-box LE-to-web with the reference 0.5 mm ±45° glass skin (Bredt–Batho, enclosed area and arc from the t/c ${f(models.ref.params.wing.airfoil?.tc)} thickness distribution). Panel joint: a pultruded CFRP joiner tube (Ø ${ASSUMPTIONS.joinerDFrac} × spar depth, ${1000 * ASSUMPTIONS.joinerLength} mm long, wall from 0.5 mm in 0.5 mm steps) and two Ø${1000 * ASSUMPTIONS.pinD} mm Al pins for torsion. A member attached within ${1000 * ASSUMPTIONS.joinClear} mm outboard of a cut loads the inboard panel (the reference boom at y 0.41 m sits at the 0.40 m joint).`, '');
  L.push(table(['design', 'root M N·m (LC)', 'root T N·m (LC)', 'joint y m', 'joint M / T N·m', 'joint MoS as built', 'joiner wall mm', 'wing governing (as built)', 'spar+joint mass kg', 'Δ vs ref kg', 'wingFactor', 'tip twist LC1 °', 'tip defl. LC1 mm'],
    IDS.map((id) => { const w = res[id].wing, j = w.joints[0], jb = w.jointsBuilt[0]; return [name(id), `${f(w.rootM.M, 1)} (${res[id].wing.stations[0].lcM})`, `${f(Math.abs(w.rootM.T), 1)} (${res[id].wing.stations[0].lcT})`, j ? f(j.y) : '—', j ? `${f(j.M, 1)} / ${f(Math.abs(j.T), 1)}` : '—', jb ? sgn(jb.mos) : '—', j ? f(1000 * j.wall, 1) : '—', `${w.govBuilt.member} y ${f(w.govBuilt.y)} ${w.govBuilt.lc}: ${sgn(w.govBuilt.mos)}`, f(w.mSpar, 3), sgn(w.dWingKg, 3), f(w.wingFactor, 3), f(w.tipTwistLC1Deg), f(w.tipDeflLC1Mm, 1)]; })));
  L.push('');
  if (res['wide-booms'] && res['wide-booms-cs110']) {
    L.push('**`wide-booms`: the two wing-cut options side by side (§5.5).**', '');
    const rows = ['ref', 'wide-booms', 'wide-booms-cs110'].map((id) => { const w = res[id].wing, j = w.joints[0]; const tp = models[id].derived.transport; return [name(id), f(models[id].params.wing.centerSpan, 2), j ? f(j.y, 2) : '—', j ? `${f(j.M, 1)} / ${f(Math.abs(j.T), 1)}` : '—', sgn(w.jointsBuilt[0]?.mos), `${w.govBuilt.member} ${sgn(w.govBuilt.mos)}`, f(w.mSpar, 3), f(w.wingFactor, 3), `${tp.pieces} pieces, ${tp.layers} layers, ${Math.round(1000 * tp.stackHeight)} mm`]; });
    L.push(table(['design', 'centre span m', 'cut y m', 'joint M / T N·m', 'joint MoS as built', 'wing governing as built', 'spar+joint kg', 'wingFactor', 'transport'], rows));
    L.push('');
  }

  // ---------------------------------------------------------------- 6 modes
  L.push('## 6. Modes against 1P / 2P and the controller bandwidth', '');
  L.push('![Mode placement against rotor 1P / 2P bands, the trim rpm ranges and the controller bandwidth](figures/structures-frequencies.svg)', '');
  L.push(`Rayleigh first bending (static deflection under the members' own weights as the shape; member walls and wing spar as re-sized by F11, so the as-built front booms are lower, e.g. ref ${f(res.ref.summary.frontF1Built, 1)} Hz built vs ${f(res.ref.summary.frontF1, 1)} Hz sized) and first torsion (twist under the polar inertias) of every rotor-carrying member, clamped at its clamp, and of the wing (symmetric, cantilever from the centreline, caps-only EI, D-box GJ). Resonance flag: a mode within ±${100 * ASSUMPTIONS.resonanceBand} % of 1P or 2P anywhere between the hover and the maximum rpm at 15 °C (2-blade props). Control coupling: f < ${ASSUMPTIONS.couplingWarn} f_ctrl warning, < ${ASSUMPTIONS.couplingCrit} f_ctrl critical, f_ctrl = max rate-loop bandwidth ${f(R.conditions.ctrlBW, 0)} rad/s / 2π = ${f(R.conditions.fCtrl)} Hz (shared gains, every design).`, '');
  L.push(table(['design', 'modes (Hz): member bending / torsion', 'wing bending / torsion', 'flags'],
    IDS.map((id) => { const ms = res[id].modes; const mem = [...new Set(ms.filter((q) => q.member !== 'wing').map((q) => q.member))].map((mm) => `${mm}: ${f(ms.find((q) => q.member === mm && q.kind === 'bending')?.f, 1)} / ${f(ms.find((q) => q.member === mm && q.kind === 'torsion')?.f, 1)}`).join('; '); const fl = ms.filter((q) => q.resonance || q.coupling).map((q) => `${q.member} ${q.kind} ${f(q.f, 1)} Hz: ${[...(q.resonance || []), q.coupling ? `coupling ${q.coupling}` : null].filter(Boolean).join(', ')}`).join('; '); return [name(id), mem, `${f(res[id].wing.fBend, 1)} / ${f(res[id].wing.fTors, 1)}`, fl || '—']; })));
  L.push('');
  L.push(`**Transition and cruise rpm (information beside the pre-registered check).** The rpm of every rotor from the trim tools (no flown data): \`bestTrimAt\` at ${(inputs.ref.rpmBands?.speedsTransition || []).join(', ')} m/s for the transition (VTOL / conversion trims), and the cruise configuration from the lowest feasible fixed-wing speed to V_max level (${(inputs.ref.rpmBands?.speedsCruise || []).map((v) => f(v, 1)).join(', ')} m/s for the reference). The tilt rotors run well below their hover rpm at low cruise speed and above the static maximum near V_max (the prop unloads); the lift rotors stop in cruise and spin down through every lower frequency in each transition (all designs, brief, not a flag). Modes within ±15 % of these 1P / 2P ranges are listed; the §5.3 flag stays the pre-registered hover-to-maximum band.`, '');
  L.push(table(['design', 'tilt rotor 1P Hz: hover–max / transition / cruise', 'lift rotor 1P Hz: hover–max / transition', 'member modes near transition / cruise 1P or 2P (information)'],
    IDS.map((id) => {
      const rb = inputs[id].rpmBands, ms = models[id].rotors;
      const ti = ms.findIndex((q) => q.tiltServo >= 0), li = ms.findIndex((q) => q.tiltServo < 0);
      const hz = (rg) => (rg ? `${f(rg[0] / 60, 0)}–${f(rg[1] / 60, 0)}` : '—');
      const t = ti >= 0 && rb ? `${hz([inputs[id].rpmHover[ti], inputs[id].rpmMax[ti]])} / ${hz(rb.rotors[ti].transition)} / ${hz(rb.rotors[ti].cruise)}` : '—';
      const l = li >= 0 && rb ? `${hz([inputs[id].rpmHover[li], inputs[id].rpmMax[li]])} / ${hz(rb.rotors[li].transition)}${rb.rotors[li].stoppedInCruise ? ' (stopped in cruise)' : ''}` : '—';
      const ext = res[id].modes.filter((q) => q.extended && q.member !== 'wing').map((q) => `${q.member} ${q.kind} ${f(q.f, 1)} Hz: ${q.extended.filter((h) => !h.endsWith('-L transition') && !h.endsWith('-L cruise')).join(', ')}`).join('; ');
      return [name(id), t, l, ext || '—'];
    })));
  L.push('');

  // ---------------------------------------------------------------- 7 whirl
  L.push('## 7. Whirl-flutter screen (fixed formula, PLAN §5.3)', '');
  L.push(`q_wf = g_s K / (C A R), V_wf = √(2 q_wf / ρ), g_s ${ASSUMPTIONS.whirl.gs}, C ${ASSUMPTIONS.whirl.C}, ρ ${ASSUMPTIONS.whirl.rho} kg/m³. K = structural members in series from the hub to the airframe: the arm cantilever EI/L (sized wall), the tilt post (Al 25 × 25 × 2 mm, EI/h), the wing D-box torsion over the span for wing-mounted pods, the cross-shaft torsion for #10. **Flags:** V_wf < 1.5 V_D, or V_wf < 0.75 V_wf,ref (ref ${f(R.summary.VwfMin, 1)} m/s). An order-of-magnitude comparative screen, not a whirl-flutter analysis.`, '');
  const wRows = IDS.flatMap((id) => res[id].whirl.filter((w) => !w.rotor.endsWith('-L')).map((w) => [name(id), w.rotor, f(w.kArm, 0), f(w.kPost, 0), f(w.kWing, 0), f(w.kShaft, 0), f(w.K, 0), `**${f(w.Vwf, 1)}**`, f(1.5 * w.VD, 1), f(w.Vwf / R.summary.VwfMin, 2), w.flag ? `**flag**${w.flagAbs && w.flagRel ? ' (both)' : w.flagRel ? ' (comparative)' : ''}` : '—', f(w.VwfWingAll, 1), f(w.VwfServo, 1)]));
  L.push(table(['design', 'rotor', 'K arm', 'K post', 'K wing', 'K shaft', 'K N·m/rad', 'V_wf m/s', '1.5 V_D', '÷ ref', 'flag', 'V_wf, wing torsion for every pod (sens.)', 'V_wf with servo in series'], wRows));
  L.push('');
  const sv = (k) => Math.min(...PRIMARY.map((id) => pert[`servo K ×${k}`][id].VwfServo ?? Infinity));
  const svHi = (k) => Math.max(...PRIMARY.map((id) => pert[`servo K ×${k}`][id].VwfServo ?? -Infinity));
  L.push(`**Common caveat, every design (not used to rank):** with the tilt-servo + hinge holding stiffness in series (pre-registered ${ASSUMPTIONS.servoK} N·m/rad) every design falls to ${f(Math.min(...PRIMARY.map((id) => Math.min(...res[id].whirl.map((w) => w.VwfServo)))), 1)}–${f(Math.max(...PRIMARY.map((id) => Math.max(...res[id].whirl.map((w) => w.VwfServo)))), 1)} m/s (servo K ×0.5: ${f(sv(0.5), 1)}–${f(svHi(0.5), 1)} m/s; ×1.5: ${f(sv(1.5), 1)}–${f(svHi(1.5), 1)} m/s), far below 1.5 V_D: the servo dominates K. **The tilt-servo holding stiffness must be measured on the bench** before high-speed flight. The "wing torsion for every pod" column is an additional sensitivity (not in the fixed formula): it puts the wing D-box torsion in series for boom-mounted pods too, to show whether a #1 flag depends on leaving it out for the boom designs.`, '');

  // ---------------------------------------------------------------- 8 hinges
  L.push(`## 8. Tilt hinges (LC6) and SKY3-003${FL}${FX}`, '');
  L.push(`Sim side: ${hingeSource}. Analytic: weight = m_pod n2 g e; H = ${LOADS.hForceFrac} T_max e; gyro (plan) = I_p Ω_max (90°/s + 2 rad/s); gyro (hinge) = I_p Ω_max × 2 rad/s, the only part about the hinge axis (the tilt-rate precession acts about the pod's roll axis and loads the post and boom in torsion); aero = q_C A C_Nα α e. For the shared servo (#10) the common-mode terms of the two pods add and the body-rate gyro terms of the counter-rotating pods cancel at the servo (they wind up the shaft instead, §9). "Available" is the rated (catalogue stall) torque referred to the hinge through the linkage of the sim servo model (efficiency 0.9, ratio 1): 3.43 → 3.09 N·m, and 6.86 → 6.17 N·m for the #10 shared servo; the servo MoS here are taken against it. PLAN §5.1 says "servo rated torque"; against the bare rated torque the plan sum's MoS are about 0.10 higher (§0). The SKY3-003 basis is the sim column (§5.1); the analytic columns are the plan's comparison (D-E11-6).`, '');
  if (FLOWN) {
    L.push(`**Flown hinge moments${FLB}${FXB}** (both pods; a sensitivity design without flights of its own uses its primary design's${(() => { const own = IDS.filter((id) => !PRIMARY.includes(id) && hingeSim[id]?.length && !hingeSimInfo[id]?.length); return own.length ? `; ${own.map((id) => `${name(id)} has ${Math.round(hingeSim[id].length / new Set(hingeSim[id].map((q) => q.name)).size)} runs of its own, all in group S, so its deciding column is its own and its column without S is its primary design's`).join('; ')}` : ''; })()}; available = rated × η → hinge-referred). The deciding column is PLAN §5.1's "all flown runs" (D4 item 11); the column without group S is post-hoc, for information; the pre-campaign column is the calm transition flight the pre-flight E11 run used.`, '');
    L.push(table(['design', 'servo', 'rated / available N·m', 'deciding 99.9th N·m (runs)', 'MoS hinge-ref. / rated', 'without S 99.9th N·m (runs)', 'MoS hinge-ref. / rated', 'analytic resolved (plan sum) N·m', 'MoS analytic (plan)', 'pre-campaign calm flight N·m', 'post / pin MoS'],
      IDS.flatMap((id) => { const seen = new Set(); return res[id].hinge.filter((h) => { if (seen.has(h.servoName)) return false; seen.add(h.servoName); return true; }).map((h) => [name(id), `${h.servoName}${h.shared ? ' (shared)' : ''}`, `${f(h.ratedNm)} / ${f(h.stallNm)}`, `${f(h.simPeakNm, h.simPeakNm >= 100 ? 0 : 2)} (${h.simRuns})`, `${sgn(h.simMoS)} / ${sgn(h.simMoSRated)}`, `${f(h.simPeakInfoNm)} (${h.simRunsInfo})`, `${sgn(h.simMoSInfo)} / ${sgn(h.simMoSInfoRated)}`, `${f(h.analyticServoNm)} (${f(h.analyticServoPlanNm)})`, `${sgn(h.analyticMoS)} (${sgn(h.analyticPlanMoS)})`, f(preFlight(PLACEMENTS[id]?.of && !hingeFlights[id] ? PLACEMENTS[id].of : id, h.servoName), 3), `${f(h.postMoS, 1)} / ${f(h.pinMoS, 1)}`]); })));
    L.push('');
    L.push('![Flown tilt-servo hinge moments per placement against the servo torque with FoS 1.5](figures/structures-hinge.svg)', '');
    const D = FD();
    // [fixed data] what sets the deciding basis: the two largest runs of each servo (the 99.9th percentile of ≈ 470 runs
    // interpolates between them), and whether a group S run is one of them (PLAN D5 items 1–2; reporting only)
    const A = hingeBasis?.agreement || {}, fd = hingeBasis?.fixedData, uniq = (a) => [...new Set(a)];
    const rng = (a, d1, d2) => { if (!a.length) return '—'; const lo = f(Math.min(...a), d1), hi = f(Math.max(...a), d2); return lo === hi ? lo : `${lo}–${hi}`; };
    const drv = PRIMARY.flatMap((id) => (D[id]?.hinge || []).flatMap((h) => h.deciding.drivers.slice(0, 2).map((q) => ({ id, servo: h.servo, ...q }))));
    const sDrv = drv.filter((q) => q.group === 'S'), oDrv = drv.filter((q) => q.group !== 'S');
    const sPk = (shared, k) => PRIMARY.flatMap((id) => decision[id].servos.filter((q) => !!q.shared === shared).map((q) => fd?.groupSPeaks?.[id]?.[q.servo]?.[k])).filter(Number.isFinite);
    const byG = {}; for (const q of oDrv) byG[q.group] = (byG[q.group] || 0) + 1;
    L.push(`**What sets the deciding basis${FLB}${FXB}.** With about 470 runs per servo the 99.9th percentile interpolates between the two largest per-run peaks. ${sDrv.length ? `A group S run is one of the two largest for ${uniq(sDrv.map((q) => `${name(q.id)} ${q.servo}`)).join(', ')} (${uniq(sDrv.map((q) => `${q.scenario}, ${f(q.peakNm)} N·m`)).join('; ')}).` : `On ${FIXED ? 'the E10-fixed campaign' : 'this campaign'} the two largest runs of every primary servo are outside group S, so both bases give the same value${Number.isFinite(A.maxAbsDiffNm) ? ` within ${f(A.maxAbsDiffNm, 3)} N·m` : ''}: the extra group S runs only shift the interpolation.`}${fd ? ` The group S runs peak at up to ${f(Math.max(...sPk(false, 'maxNm')))} N·m per pod${sPk(true, 'maxNm').length ? ` and ${f(Math.max(...sPk(true, 'maxNm')))} N·m on the shared servo` : ''}; the largest re-flown E10 swirl-on run per servo at ${rng(sPk(false, 'swirlOnMaxNm'), 2, 2)} N·m per pod${sPk(true, 'swirlOnMaxNm').length ? ` and ${rng(sPk(true, 'swirlOnMaxNm'), 2, 2)} N·m on the shared servo` : ''} (results/swirl-fix.md §7).` : ''} The two largest runs of the ${PRIMARY.length} primary designs' servos come from ${Object.entries(byG).sort((a, b) => b[1] - a[1]).map(([g, n]) => `${g} ${n}`).join(', ')} of the ${oDrv.length + sDrv.length} runs (G12 motor failures, G14 tilt jams, G9 hover gusts, G8 strong wind, G10 turbulence; ${oDrv.filter((q) => q.crashed).length} of them crashed; results/flown-loads.md §1.1).`, '');
  } else {
    L.push(table(['design', 'servo', 'e m', 'weight', 'H', 'gyro plan / hinge', 'aero', 'analytic servo N·m (plan sum)', 'sim peak N·m (runs)', 'available N·m (rated × η)', 'MoS sim', 'MoS analytic (plan)', 'post / pin MoS'],
      IDS.flatMap((id) => { const seen = new Set(); return res[id].hinge.filter((h) => { if (seen.has(h.servoName)) return false; seen.add(h.servoName); return !h.servoName?.endsWith('-L'); }).map((h) => [name(id), h.servoName, f(h.e, 3), f(h.weight), f(h.hForce), `${f(h.gyroPlan)} / ${f(h.gyroHinge)}`, f(h.aero, 3), `${f(h.analyticServoNm)} (${f(h.analyticServoPlanNm)})`, `${f(h.simPeakNm, 3)} (${h.simRuns})`, f(h.stallNm), sgn(h.simMoS), `${sgn(h.analyticMoS)} (${sgn(h.analyticPlanMoS)})`, `${f(h.postMoS, 1)} / ${f(h.pinMoS, 1)}`]); })));
    L.push('');
  }
  if (FLOWN) {
    L.push('**Analytic hinge terms (unchanged by the flown data; the plan\'s comparison):**', '');
    L.push(table(['design', 'servo', 'e m', 'weight', 'H', 'gyro plan / hinge', 'aero', 'analytic servo N·m (plan sum)'],
      IDS.flatMap((id) => { const seen = new Set(); return res[id].hinge.filter((h) => { if (seen.has(h.servoName)) return false; seen.add(h.servoName); return !h.servoName?.endsWith('-L'); }).map((h) => [name(id), h.servoName, f(h.e, 3), f(h.weight), f(h.hForce), `${f(h.gyroPlan)} / ${f(h.gyroHinge)}`, f(h.aero, 3), `${f(h.analyticServoNm)} (${f(h.analyticServoPlanNm)})`]); })));
    L.push('');
  }

  // ---------------------------------------------------------------- 9 shaft
  if (IDS.some((id) => res[id].shaft)) {
    L.push('## 9. Cross-shaft (#10, E5 checks)', '');
    L.push('Simply supported between the pivots (bending: centre servo + coupling, distributed tube + fairing, LC1 hover download on the fairing at q = T/A over one rotor radius each side); torsion: each half carries its own pod\'s hinge moment. Wind-up: differential pod tilt = M_diff (L/2) / GJ with M_diff = the opposite body-rate gyroscopic hinge moments of the two counter-rotating pods (2 I_p Ω_max × 2 rad/s); limit 0.5°. Roll-wrapped CFRP (the torsion-critical option of §5.2).', '');
    L.push(table(['design', 'shaft built', 'MoS built (LC)', 'GJ N·m²', 'M_diff N·m', 'wind-up °', 'shaft sized', 'MoS sized', 'wind-up sized °', 'Δ mass kg', 'note'],
      IDS.filter((id) => res[id].shaft).map((id) => { const s = res[id].shaft; return [name(id), `Ø${f(1000 * s.D, 0)} × ${f(1000 * s.wall, 1)}`, `${sgn(s.built.mos)} (${s.built.gov})`, f(s.built.GJ, 1), f(s.MdiffNm), `**${f(s.built.windupDeg)}**${s.windupOk ? '' : ' FAIL'}`, `Ø${f(1000 * s.sizedD, 0)} × ${f(1000 * s.sizedWall, 1)}`, sgn(s.sized.mos), f(s.sized.windupDeg), sgn(s.dMassKg, 3), s.fairingNote || '—']; })));
    L.push('');
  }

  // ---------------------------------------------------------------- 10 robustness
  L.push('## 10. Structural robustness summary (§5.5) and perturbation orderings (§4.4)', '');
  L.push(table(['design', 'min MoS as built (member, LC)', 'fails', 'resonance', 'coupling', 'whirl', 'max defl. ratio', 'boom / spar mass Δ kg', FLOWN ? `hinge ÷ available (sim deciding, sim without S, analytic)${FL}${FX}` : 'hinge vs rating (sim, analytic)', 'Σ m·L kg·m (LC3)'],
    IDS.map((id) => { const s = res[id].summary, h = res[id].hinge.reduce((a, q) => (!a || (q.simPeakNm ?? 0) > (a.simPeakNm ?? 0) ? q : a), null); return [name(id), `${sgn(s.minMoSBuilt)} (${s.governing}, ${s.governingLC})`, fails(s), s.resonanceFlags, s.couplingFlags, s.whirlFlags, f(s.maxDeflRatio), `${sgn(s.dTubeKg + (res[id].shaft?.dMassKg ?? 0), 3)} / ${sgn(s.dWingKg, 3)}`, h ? (FLOWN ? `${f(h.simPeakNm / h.stallNm, h.simPeakNm / h.stallNm >= 10 ? 0 : 2)}, ${f(h.simPeakInfoNm / h.stallNm)}, ${f(h.analyticServoNm / h.stallNm)}` : `${f(h.simPeakNm / h.stallNm)}, ${f(h.analyticServoNm / h.stallNm)}`) : '—', f(s.sumML, 3)]; })));
  L.push('');
  L.push(`Orderings against the reference under every one-at-a-time perturbation (${PERTS.map((p) => p.key).join(', ')}): "robust" when the sign of (design − ref) holds in all ${PERTS.length} ("equal": same value as the reference, no ordering; "|Δ| < 2 %": small, information only, PLAN §4.4 has no tolerance band). Flags are "robust" only if they trigger at both ends of every perturbation.`, '');
  L.push(table(['design', ...ORDER_METRICS.map(([, l]) => l), 'resonance flag', 'whirl flag', 'tip-twist flag', 'deflection / misalignment flag', 'shaft wind-up'],
    IDS.filter((id) => id !== 'ref').map((id) => { const o = ordering[id]; return [name(id), ...ORDER_METRICS.map(([k]) => (o[k] ? `${o[k].verdict} (${pct(o[k].rel)})` : '—')), o.flags.resonance || '—', o.flags.whirl || '—', o.flags.twistFlag || '—', o.flags.deflection || '—', o.flags.windup || '—']; })));
  L.push('');

  // ---------------------------------------------------------------- 11 rubric
  L.push('## 11. Manufacturability rubric (§5.6, weights fixed)', '');
  L.push('Proxies from the builder geometry and the E11 part graph / BOM generated by fixed rules (identical for every design): every tube piece (by diameter × length), clamp, fitting, hinge yoke, bearing, servo, linkage, wedge, saddle, gear leg, tail part, connector pair and wire run. Scores 0–10 with the reference = 5 by the linear anchors (clamped); total = Σ w·s / 10 (reference 50).', '');
  const P = (id) => proxies[id];
  L.push('**Proxies**', '');
  L.push(table(['design', '1 unique parts', '2 shared share', '3 joints', '4 tilt act. / brg / link', '5 wiring m', '6 precision', '7 assembly s', '8 transport pcs / layers / mm', '9 discs beyond / ground mm / back-tilt ° / Σm·L / exposed', '10 removed (mean) / spare types', '11 cost €'],
    IDS.map((id) => { const p = P(id); return [name(id), f(p.uniqueParts, 1), f(p.sharedShare, 3), p.joints, `${p.tiltMech.actuators} / ${p.tiltMech.bearings} / ${p.tiltMech.linkages}`, f(p.wiringM), p.precision, p.assemblyS, `${p.transport.ok ? '' : 'FAIL '}${p.transport.pieces} / ${p.transport.layers} / ${p.transport.stackMm}`, `${p.crash.discsBeyond} / ${p.crash.groundMm} / ${f(p.crash.backTiltDeg, 0)} / ${f(p.crash.sumML, 3)} / ${p.crash.exposedMech}`, `${f(p.repair.meanRemoved)} / ${p.repair.spareTypes}`, f(p.costEur, 0)]; })));
  L.push('');
  L.push('**Scores (0–10) and totals**', '');
  L.push(table(['design', ...RUBRIC.map((q) => `${q.k} (${q.weight})`), '**total**', 'Δ vs ref', 'Δ range over 22 weight perturbations', 'verdict'],
    IDS.map((id) => { const s = scored[id]; const w = wsens.byDesign[id]; return [name(id), ...RUBRIC.map((q) => f(s.scores[q.key], 1)), `**${f(s.total, 1)}**`, sgn(s.total - scored.ref.total, 1), w ? `${sgn(w.minDelta, 1)} … ${sgn(w.maxDelta, 1)}` : '(sensitivity design)', w ? w.verdict : '—']; })));
  L.push('');
  L.push(`Assembly times use the fixed standard times (plug ${ASSEMBLY_TIMES.plug} s, pin ${ASSEMBLY_TIMES.pin} s, connector pair ${ASSEMBLY_TIMES.connector} s, bolted clamp ${ASSEMBLY_TIMES.boltedClamp} s, functional check ${ASSEMBLY_TIMES.functionalCheck} s). **With them the reference itself needs ${P('ref').assemblyS} s (${f(P('ref').assemblyS / 60, 1)} min) against SKY3-015's 7.5 min**, and so does every design (${Math.min(...PRIMARY.map((id) => P(id).assemblyS))}–${Math.max(...PRIMARY.map((id) => P(id).assemblyS))} s). The criterion is scored by its linear anchor from the reference (D-E11-3); the SKY3-015 shortfall is a finding common to all designs (the step list, chiefly ${boms.ref.tiltActuators + boms.ref.surfaceActuators} functional checks and ${boms.ref.clamps + boms.ref.tailJoints} bolted tube clamps, would have to shrink: quick-release boom joints and a single combined servo check would save ≈ ${f(((boms.ref.clamps + boms.ref.tailJoints) * (ASSEMBLY_TIMES.boltedClamp - ASSEMBLY_TIMES.pin) + (boms.ref.tiltActuators + boms.ref.surfaceActuators - 1) * ASSEMBLY_TIMES.functionalCheck) / 60, 1)} min).`, '');
  L.push('Weight sensitivity: each weight × 1.5 and × 0.5 in turn (22 perturbations), renormalised to 100. Verdict "better" / "worse" needs |Δ| ≥ 5 points nominally *and* the same sign of Δ in all 22; otherwise "tie".', '');
  L.push('<details><summary>BOM per design (fixed rules)</summary>', '');
  for (const id of PRIMARY) L.push(`- ${name(id)}: ${boms[id].items.map((q) => `${q.name} × ${q.qty}${q.mirrored ? ' (mirrored)' : ''}${q.cost ? ` €${f(q.cost * q.qty, 0)}` : ''}`).join('; ')}`);
  L.push('', '</details>', '');

  // ---------------------------------------------------------------- 12 hypotheses
  L.push('## 12. Structural and manufacturability hypotheses (pre-flight read-out)', '');
  const fr = (id) => res[id].summary.frontF1, frb = (id) => res[id].summary.frontF1Built;
  const tam = (id) => res[id].summary.tiltArmMoSBuilt;
  const d = (id) => scored[id].total - scored.ref.total;
  const hyp = [];
  const has_ = (id) => IDS.includes(id);
  if (has_('wingtip-tilt')) {
    const w = res['wingtip-tilt'];
    hyp.push(['WT-7', 'wing-root hover moment ≈ ×2, tip twist ≈ 1.8° (LC1), whirl flagged', `root M LC1 ${f(w.wing.stations[0] ? Math.abs(rootLC(w, 'LC1')) : null, 1)} vs ref ${f(Math.abs(rootLC(R, 'LC1')), 1)} N·m; governing root M ${f(w.wing.rootM.M, 1)} N·m (${w.wing.stations[0].lcM}); tip twist ${f(w.summary.tipTwistLC1Deg)}°; V_wf ${f(w.summary.VwfMin, 1)} m/s (1.5 V_D ${f(1.5 * w.conditions.VD, 1)})`, `${w.summary.whirlFlags ? 'whirl flag confirmed' : 'no whirl flag'}; twist ${w.summary.tipTwistLC1Deg > 2 ? '> 2° (flag)' : '≤ 2°'}`]);
    hyp.push(['WT-8', 'rubric worse by ≥ 5', `Δ ${sgn(d('wingtip-tilt'), 1)}`, wsens.byDesign['wingtip-tilt']?.verdict]);
  }
  if (has_('wide-booms')) {
    const jw = res['wide-booms'].wing.joints[0], jr = R.wing.joints[0], jwb = res['wide-booms'].wing.jointsBuilt[0], jrb = R.wing.jointsBuilt[0];
    hyp.push(['WB-5', 'root-joint moment rises; 3 layers / 440 mm', `joint bending M ${f(jw?.M, 1)} vs ${f(jr?.M, 1)} N·m (${pct(jw.M / jr.M - 1, 0)}), torsion ${f(Math.abs(jw?.T), 1)} vs ${f(Math.abs(jr?.T), 1)} N·m (LC5b hand load at the boom now crosses the joint); joint MoS as built ${sgn(jwb?.mos)} vs ${sgn(jrb?.mos)}; ${models['wide-booms'].derived.transport.layers} layers / ${Math.round(1000 * models['wide-booms'].derived.transport.stackHeight)} mm`, `bending moment ${jw.M > jr.M ? 'rises' : 'falls'}, torsion ${Math.abs(jw.T) > Math.abs(jr.T) ? 'rises' : 'falls'}; joint margin ${jwb.mos < jrb.mos ? 'lower' : 'higher'}; the governing wing item moves to the shear web outboard of the joint (${sgn(res['wide-booms'].wing.govBuilt.mos)})`]);
  }
  if (has_('long-front-arm')) hyp.push(['LA-5', 'front clamp bending +16 %, f1 −20 %', `f1 ${f(fr('long-front-arm'), 1)} vs ${f(fr('ref'), 1)} Hz (${pct(fr('long-front-arm') / fr('ref') - 1)}); as built ${f(frb('long-front-arm'), 1)} vs ${f(frb('ref'), 1)} (${pct(frb('long-front-arm') / frb('ref') - 1)}); tilt-arm MoS ${sgn(tam('long-front-arm'))} vs ${sgn(tam('ref'))}`, ordering['long-front-arm']?.frontF1?.verdict]);
  if (has_('short-pods')) {
    hyp.push(['SP-6', 'front f1 +33 %, reserve factor 2.7 → 3.5 ("better", robust)', `f1 ${f(fr('short-pods'), 1)} vs ${f(fr('ref'), 1)} Hz (${pct(fr('short-pods') / fr('ref') - 1)}); as built ${pct(frb('short-pods') / frb('ref') - 1)}; tilt-arm MoS ${sgn(tam('short-pods'))} vs ${sgn(tam('ref'))} (RF ${f(1 + tam('short-pods'))} vs ${f(1 + tam('ref'))})`, `f1 ${ordering['short-pods']?.frontF1?.verdict}; MoS ${ordering['short-pods']?.tiltArmMoS?.verdict}`]);
    hyp.push(['SP-7', 'rubric tie or better', `Δ ${sgn(d('short-pods'), 1)}`, wsens.byDesign['short-pods']?.verdict]);
  }
  if (has_('underslung-lift')) hyp.push(['UL-3', 'ground clearance 310 → 150 mm; crash item worse', `${P('underslung-lift').crash.groundMm} mm; criterion 9 score ${f(scored['underslung-lift'].scores.crash, 2)}`, scored['underslung-lift'].scores.crash < 5 ? 'confirmed' : 'refuted']);
  if (has_('canted-lift')) { const wq = (boms['canted-lift'].items || []).filter((q) => /^wedge-/.test(q.key)); hyp.push(['CL-4', 'two mirrored wedge parts; ground clearance 266 mm', `${wq.map((q) => `${q.qty} × ${q.name}${q.mirrored ? ' (mirrored pair)' : ''}`).join(', ') || 'no wedge'}; ground ${P('canted-lift').crash.groundMm} mm`, wq.length === 1 && wq[0].qty === 2 && wq[0].mirrored && Math.abs(P('canted-lift').crash.groundMm - 266) <= 5 ? 'confirmed' : 'check']); }
  if (has_('low-boom')) {
    const lb = res['low-boom'];
    hyp.push(['LB-4', 'taller posts → whirl / 1P flags; 3 layers / 330 mm; ground 260 mm', `post height ${f(lb.hinge[0]?.postHeight, 3)} vs ${f(R.hinge[0]?.postHeight, 3)} m, K post ${f(lb.hinge[0]?.kPost, 0)} vs arm ${f(lb.whirl[0]?.kArm, 0)} N·m/rad; V_wf ${f(lb.summary.VwfMin, 1)} m/s; resonance ${lb.summary.resonanceFlags}; ${models['low-boom'].derived.transport.layers} layers / ${Math.round(1000 * models['low-boom'].derived.transport.stackHeight)} mm; ground ${P('low-boom').crash.groundMm} mm`, lb.summary.whirlFlags || lb.summary.resonanceFlags ? 'flagged' : 'no flag (the Al post is far stiffer than the boom)']);
    hyp.push(['LB-6', 'criterion 9 better (+0.8), rubric total tie', `criterion 9 ${f(scored['low-boom'].scores.crash, 2)} (${sgn(scored['low-boom'].scores.crash - 5, 2)}); total Δ ${sgn(d('low-boom'), 1)}`, `${scored['low-boom'].scores.crash > 5 ? 'criterion 9 better' : 'criterion 9 not better'}; total ${wsens.byDesign['low-boom']?.verdict}`]);
  }
  if (has_('swap-pusher')) {
    const sw = res['swap-pusher'];
    const stub = sw.modes.find((q) => q.member.includes('(front)') && q.kind === 'bending');
    hyp.push(['SW-6', 'front lift stub ≈ 57 Hz within 15 % of hover 1P (flag); 11 pieces / 344 mm; ground 170 mm', `front stub ${f(stub?.f, 1)} Hz, lift hover 1P ${f(inputs['swap-pusher'].rpmHover[models['swap-pusher'].rotors.findIndex((r) => r.group === 'lift')] / 60, 1)} Hz → ${stub?.resonance ? 'flag' : 'no flag'}; ${models['swap-pusher'].derived.transport.pieces} pieces / ${Math.round(1000 * models['swap-pusher'].derived.transport.stackHeight)} mm; ground ${P('swap-pusher').crash.groundMm} mm`, stub?.resonance ? 'confirmed' : `not flagged nominally (${f(100 * (1 - stub.f / (0.85 * inputs['swap-pusher'].rpmHover[models['swap-pusher'].rotors.findIndex((r) => r.group === 'lift')] / 60)), 1)} % below the band edge)${ordering['swap-pusher']?.flags.resonance ? `; ${ordering['swap-pusher'].flags.resonance.replace('none nominally; ', '')}: marginal` : ''}`]);
    hyp.push(['SW-7', 'rubric better by ≥ 5', `Δ ${sgn(d('swap-pusher'), 1)} (back-tilt clip ${P('swap-pusher').crash.backTiltDeg}°)`, wsens.byDesign['swap-pusher']?.verdict]);
  }
  if (has_('tailboom-bars')) hyp.push(['TB-3', 'rubric better by ≥ 5', `Δ ${sgn(d('tailboom-bars'), 1)}`, wsens.byDesign['tailboom-bars']?.verdict]);
  if (has_('tailboom-bars')) { const tb = res['tailboom-bars']; const st = tb.modes.find((q) => q.member.includes('(rear)') && q.kind === 'bending'); hyp.push(['TB-4', 'rear rotor stub ≈ 68 Hz in the 1P band (flag)', `rear stub ${f(st?.f, 1)} Hz ${st?.resonance ? `(${st.resonance.join(', ')})` : ''}`, st?.resonance ? 'confirmed' : 'refuted']); }
  if (has_('collective-shaft')) hyp.push(['CS-6', 'rubric better by ≥ 5', `Δ ${sgn(d('collective-shaft'), 1)}`, wsens.byDesign['collective-shaft']?.verdict]);
  L.push(table(['id', 'pre-registered expectation (short)', 'E11 value', 'read-out'], hyp));
  L.push('', 'These are the structural / manufacturability items only, read before any flight; the study report marks every hypothesis against the flown results.', '');

  // ---------------------------------------------------------------- 13 method
  L.push('## 13. Method, materials and assumptions (fixed for every design)', '');
  L.push(table(['material', 'properties'], [
    ['Pultruded CFRP tube (booms, pod beams, tail boom, joiners)', `E ${MATERIALS.tube.E / 1e9} GPa, G ${MATERIALS.tube.G / 1e9} GPa, σ ${MATERIALS.tube.sigma / 1e6} MPa (ultimate, compression), τ ${MATERIALS.tube.tau / 1e6} MPa, ρ ${MATERIALS.tube.rho}`],
    ['Roll-wrapped CFRP tube (cross-shaft)', `E ${MATERIALS.rollWrapped.E / 1e9} GPa, G ${MATERIALS.rollWrapped.G / 1e9} GPa, σ ${MATERIALS.rollWrapped.sigma / 1e6} MPa, τ ${MATERIALS.rollWrapped.tau / 1e6} MPa`],
    ['UD carbon caps / ±45° glass web and D-box skin', `E_cap ${MATERIALS.wing.Ecap / 1e9} GPa, σ_c ${MATERIALS.wing.sigmaCap / 1e6} MPa, ρ ${MATERIALS.wing.rhoCap}; glass τ ${MATERIALS.wing.tauGlass / 1e6} MPa, G ${MATERIALS.wing.Gglass / 1e9} GPa (assumed), ρ ${MATERIALS.wing.rhoGlass} (assumed)`],
    ['Al 6061-T6 (posts, pins, fittings)', `E ${MATERIALS.al.E / 1e9} GPa, σ_y ${MATERIALS.al.sigmaY / 1e6}, σ_u ${MATERIALS.al.sigmaU / 1e6} MPa, τ_u 0.6 σ_u, bearing 1.5 σ_y (assumed)`],
  ]));
  L.push('');
  L.push(`Tube stresses: σ = FoS × FF × √(M_v² + M_l²)/Z (FF = ${FACTORS.fitting} at the clamp station, 1 elsewhere), τ = FoS × FF × (T r/J + 2V/A), interaction √((σ/σ_a)² + (τ/τ_a)²) ≤ 1, MoS = 1/R − 1, evaluated at the clamp and at every load station. Members: twin booms split at the wing (front piece clamped at the LE, rear at the TE: the transport cuts), pod beams clamped at the wing LE / TE, the tail boom at the fuselage aft end; the boom section under the wing is part of the panel. Component masses (motor + prop, tilt unit, ESC, mount, gear legs, tail, servos, cross-shaft items) are placed where the builder puts them; the tube's own mass is distributed. Validated in \`tests/structures.test.js\` against closed-form cantilever tip / distributed-load deflection and moment, torsion twist, the exact Euler–Bernoulli cantilever-with-tip-mass frequency against Rayleigh (upper bound) and Dunkerley (lower bound), the Bredt–Batho cell and the Pratt formula.`, '');
  L.push('**Implementation choices and interpretations for the lead to record in PLAN.md "Deviations" (dated, pre-flight):**', '');
  const dev = [
    ['D-E11-1', 'Wing re-sizing includes the shear web and the D-box skin as well as the spar caps and joints (§5.2 names caps and joints). Reason: the governing torsion of the wingtip pods (LC5b hand load at the motor mount, ≈ 0.7 m ahead of the spar, carried out to the tip) has no other fix; the skin is part of the spar\'s torsion box. Booked in wingFactor.'],
    ['D-E11-2', 'wingFactor = 1 + Δm / (the design\'s own wing areal mass): this books exactly Δm; identical to §5.2\'s m_wing,ref for every design with the reference wing area and areal rule.'],
    ['D-E11-3', `Criterion 7: with the fixed standard times the reference needs ${P('ref').assemblyS} s > 7.5 min, so "over 7.5 min scores 0" would score every design 0 and break "reference = 5"; the linear anchor from the reference is used and the common SKY3-015 shortfall is reported.`],
    ['D-E11-4', 'Criterion 9(b) ground clearance is the hover (ground) pose clearance (`derived.propClearance.minGround`), as the plan\'s own anchors and hypotheses use (310 / 260 / 150 / 170 mm); the cruise pose would put every front tilt disc ≈ 57 mm above the ground and discriminate nothing.'],
    ['D-E11-5', 'Harness mass (F9): power runs (DC pair + ESC signal) at 0.06 kg/m as specified; servo / signal-only runs at 0.012 kg/m (3 × 22 AWG) instead of 0.06, which would overstate the servo-run differences of the central-tail designs five-fold.'],
    ['D-E11-6', 'LC6 analytic: the plan\'s gyroscopic term I_p Ω (90°/s + 2 rad/s) is reported, together with its physically resolved hinge component (body rate only); the SKY3-003 check uses the sim hinge moment as §5.1 specifies. The H-force fraction (0.10 T_max) and the prop normal-force derivative (0.15 /rad at 5°) are stated assumptions (not specified in §5.1).'],
    ['D-E11-7', 'LC4 hover motor-out: the remaining rotors at their maximum static thrust (an upper bound of "the allocator\'s worst-case trimmed values").'],
    ['D-E11-8', 'LC5b hand loads on the wing are reacted at the centreline (aircraft held at the fuselage), consistent with the cantilever-from-centreline spar model of §5.2. This load case sizes the outer wing of `wingtip-tilt` / `outer-wing-tilt`.'],
    ['D-E11-9', '#10 cross-shaft: the E5 shaft fails the E5 wind-up check; E11 sizes the smallest roll-wrapped shaft from a fixed OD catalogue (12 / 16 / 20 / 25 mm, wall in 0.5 mm steps) that passes. Freezing it changes the builder shaft (diameter / wall) and the fairing thickness: lead decision.'],
    ['D-E11-10', 'F11 tube-wall mass deltas need a registry hook (e.g. `hooks.tubeKg` / `tubeX`, a signed point mass at the member centroid); values in §2. The reference\'s own front booms need 1.5 mm walls under LC5b, so shorter-arm designs get a credit.'],
    ['D-E11-11', 'Modes are checked for the rotor-carrying members and the wing (§5.3 wording); gear stubs and the tail boom are not.'],
    ['D-E11-12', FLOWN ? `LC6 sim side${FL}: the campaign 99.9th percentile over all flown runs (PLAN §5.1, deciding per D4 item 11); the pre-campaign calm transition flight per primary design is kept in structures.json (hingeFlights) for comparison only.` : `LC6 sim side, pre-campaign: ${hingeSource.startsWith('PRELIMINARY') ? 'one calm transition flight per primary design until the campaign\'s 99.9th percentile exists' : 'campaign file'}.`],
    ['D-E11-13', 'e11-2 (audit fix): the comparative whirl criterion V_wf < 0.75 V_wf,ref is now part of the module\'s flag and of summary.whirlFlags (e11-1 applied it only in the §7 table), and the perturbation check compares with the reference under the same perturbation. No nominal flag changes (every comparatively low design is also below 1.5 V_D).'],
    ['D-E11-14', 'e11-2 (pre-flight tooling, reporting only): modes are also compared with the transition and cruise trim rpm of every rotor (trim tools, no flown data, §6). Reported as information; the §5.3 resonance flag stays the pre-registered hover-to-maximum band.'],
    ['D-E11-15', 'e11-2 (audit fix): the robustness check also tracks the deflection / misalignment flag and the cross-shaft wind-up limit (§10); the cross-shaft LC1 download moment uses the simply supported arm R/2 (e11-1 used L/2 − 0.1 m, conservative ×3, never governing).'],
    ['D-E11-16', 'LC6 torque basis: §5.1 says "servo rated torque"; every hinge MoS and servo need here uses the rated (catalogue stall) torque referred to the hinge through the linkage of the sim servo model (efficiency 0.9, ratio 1: 3.43 → 3.09 N·m, 6.86 → 6.17 N·m for the #10 shared servo). Against the bare rated torque the MoS are about 0.10 higher; the plan-sum read-out changes from "below FoS 1.5 for every design" to "below FoS 1.5 for `short-pods` only" (§0).'],
    ['D-E11-17', 'Wing shear-web check: the web shear flow combines the largest |V| and the largest |T| at each station over all load cases, which need not be concurrent (conservative). It sets the as-built margin of `wide-booms` (web at y 0.55: −0.37; the concurrent LC5b pair gives about −0.31) and, through the re-sizing, a slightly heavier web; no verdict depends on it.'],
    ['D-E11-18', 'Review fix (§4.4 orderings): the report no longer treats |Δ| < 2 % as a tie, which §4.4 does not provide; an ordering is "robust" or "not robust" by the sign test alone, a value equal to the reference\'s has no ordering, and |Δ| < 2 % is marked for information only. If the lead wants a practical floor (as the performance tiers have), it needs a dated deviation.'],
    ...(FLOWN ? [['D-E11-19', `e11-3${FL} (D4 items 10–11 implemented, no new rule): \`--campaign\` passes the deciding basis (all flown runs) as the LC6 sim moment and the basis without group S beside it (\`simPeakInfoNm\`, \`simMoSInfo\`); every servo MoS is given against the hinge-referred and the bare rated torque (\`simMoS\` / \`simMoSRated\`, \`simMoSInfo\` / \`simMoSInfoRated\`); summary adds \`hingeMinMoSRated\`, \`hingeMinMoSInfo\`, \`hingeMinMoSInfoRated\` and \`servoFails\`. The flown loads are compared with the limit cases for information (§0.2 (7)). The summary fields the campaign aggregation reads are unchanged.`]] : []),
    ...(FIXED ? [['D-E11-20', `e11-3${FX} (PLAN D5 items 1, 2 and 5 reported, no new rule; the module and its version are unchanged): on a campaign file whose records carry the D5 item 1 carry-over provenance the report states the agreement of the two D4 item 11 bases per servo (\`hingeBasis.agreement\`) and the group S peaks per servo (\`hingeBasis.fixedData\`) in place of the classification of the deciding basis by origin; the pre-fix deciding values are read from results/swirl-fix.json and stated once (§0.2 (5)); the wind-up bound and the flown-load comparison carry the D5 item 5 decisions. manufacturability.json \`flown.decidingClass\` is replaced by \`flown.basesAgree\` / \`flown.basisRule\`, and \`flown.fittedRatedNm\` is added.`]] : []),
  ];
  L.push(table(['id', 'choice / interpretation'], dev));
  L.push('');
  L.push('## 14. Limitations', '');
  for (const s of [
    'Beam models with handbook properties: no buckling check in the module (D-box skin in shear, tube local buckling at clamps), no fatigue, no joint slip or clamp crushing, no stress concentrations other than the 1.15 fitting factor. An independent hand check (orthotropic thin shell, hoop modulus 6 GPa assumed, NASA SP-8007 bending knockdown) puts tube local buckling at σ_cr ≈ 0.9–1.4 GPa, a reserve factor of 5–9 on the LC5b ultimate stress, so the 250 MPa allowable governs; foam-core D-box skin wrinkling (≈ 0.5 (E_f E_c G_c)^(1/3), of the order of 60–70 MPa for a 0.5 mm glass skin on 30 kg/m³ foam) is of the same order as the glass shear allowable and must be covered by the wing static test.',
    'Independent hand checks (separate script, same inputs, closed-form formulas): the LC5b and LC1 clamp margins of every rotor-carrying member reproduce the module to the printed digits, f1 by the exact Euler–Bernoulli tip-mass solution agrees within 0.1 %, f_torsion within 1–3 % (linear-shape vs Rayleigh), the hinge sums and the whirl K / V_wf exactly.',
    'The wing EI uses the caps only (conservative for modes and deflection); GJ is the D-box only (the aft skin and foam core are ignored), so twist is conservative and the ±50 % GJ perturbation is reported.',
    'The whirl screen is the fixed comparative formula; the servo-in-series value (≈ 12 m/s) is a common risk that only a bench measurement and a real whirl analysis can retire.',
    FLOWN
      ? `Static load factors only (no dynamic response of the landing or gust); LC4 / LC6 analytic terms are bounds. The sim hinge moments${FL} are the campaign's per-run peaks of a rigid sim assembly (no servo compliance or backlash); ${hingeBasis?.agreement?.sameAnswerEveryServo ? `on the E10-fixed campaign the deciding and the without-S 99.9th percentiles agree (§8)${FXB}` : 'the deciding 99.9th percentile is set by group S runs for some servos (§8)'}, the 99.9th percentile includes crashed motor-failure and tilt-jam runs (results/flown-loads.md §1.2), the shared servo of #10 logs only the sum over both pods, and rpm per phase, body rates and gear-contact loads are not logged, so the wind-up, the 2 rad/s body-rate term and the touchdown loads stay analytic.`
      : 'Static load factors only (no dynamic response of the landing or gust); LC4 / LC6 analytic terms are bounds; the sim hinge moments are from a single calm transition until the campaign runs.',
    'The rubric proxies are fixed-rule counts; they rank designs relative to the reference, they do not estimate absolute build effort.',
  ]) L.push(`- ${s}`);
  L.push('');
  return L.join('\n');
}
function rootLC(r, lc) { return r.wing.rootByLC?.[lc] ?? NaN; }

// ---------------------------------------------------------------------------------------------- manufacturability report
// PLAN §5.6 rubric (fixed weights, reference = 50) plus the engineering facts behind it, all from the builder geometry,
// the E11 part graph / BOM and the structures results of this run.
function mfgReferences() { return [
  ['Houbolt 1962', 'Houbolt, J. C., and Reed, W. H., III, "Propeller-Nacelle Whirl Flutter," Journal of the Aerospace Sciences, Vol. 29, No. 3, 1962, pp. 333–346.'],
  ['Reed 1967', 'Reed, W. H., III, "Review of Propeller-Rotor Whirl Flutter," NASA TR R-264, NASA, Washington, DC, 1967.'],
  ['Čečrdle 2015', 'Čečrdle, J., Whirl Flutter of Turboprop Aircraft Structures, Woodhead Publishing (Elsevier), Cambridge, 2015.'],
  ['SP-8007', 'Seide, P., Weingarten, V. I., and Peterson, J. P., "Buckling of Thin-Walled Circular Cylinders," NASA SP-8007, NASA, 1965 (revised 1968).'],
  ['Hart-Smith 1973', 'Hart-Smith, L. J., "Adhesive-Bonded Double-Lap Joints," NASA CR-112235, NASA Langley Research Center, 1973.'],
  ['Adams 1997', 'Adams, R. D., Comyn, J., and Wake, W. C., Structural Adhesive Joints in Engineering, 2nd ed., Chapman & Hall, London, 1997.'],
  ['ECSS-E-HB-32-22A', 'European Cooperation for Space Standardization, "Space engineering: Insert design handbook," ECSS-E-HB-32-22A, ESA Requirements and Standards Division, Noordwijk, 2011.'],
  ['CMH-17-3G', 'Composite Materials Handbook-17, Volume 3: Polymer Matrix Composites, Materials Usage, Design, and Analysis, Rev. G, SAE International, Warrendale, PA, 2012.'],
  ['Zenkert 1995', 'Zenkert, D., An Introduction to Sandwich Construction, Engineering Materials Advisory Services (EMAS), Cradley Heath, 1995.'],
  ['Hoff 1945', 'Hoff, N. J., and Mautner, S. E., "The Buckling of Sandwich-Type Panels," Journal of the Aeronautical Sciences, Vol. 12, No. 3, 1945, pp. 285–297.'],
  ['14 CFR 25.625', 'Title 14 Code of Federal Regulations, §25.623 "Bearing factors" and §25.625 "Fitting factors" (fitting factor of at least 1.15), U.S. Federal Aviation Administration.'],
  ['Pratt 1954', 'Pratt, K. G., and Walker, W. G., "A Revised Gust-Load Formula and a Re-evaluation of V-G Data Taken on Civil Transport Airplanes from 1933 to 1950," NACA Report 1206, 1954.'],
  ['Blevins 1979', 'Blevins, R. D., Formulas for Natural Frequency and Mode Shape, Van Nostrand Reinhold, New York, 1979.'],
  ['Megson 2013', 'Megson, T. H. G., Aircraft Structures for Engineering Students, 5th ed., Butterworth-Heinemann, Oxford, 2013.'],
  ['Ahn 2002', 'Ahn, S.-H., Montero, M., Odell, D., Roundy, S., and Wright, P. K., "Anisotropic Material Properties of Fused Deposition Modeling ABS," Rapid Prototyping Journal, Vol. 8, No. 4, 2002, pp. 248–257.'],
]; }
function manufacturability() {
  const ids = PRIMARY;
  const bomKey = (b) => Object.fromEntries(b.items.map((q) => [q.name, q.qty]));
  const refBom = bomKey(boms.ref);
  const designs = {};
  for (const id of ids) {
    const m = models[id], r = res[id], px = proxies[id], sc = scored[id], b = boms[id], ws = wsens.byDesign[id];
    const B = bomKey(b);
    const bomDiff = [...new Set([...Object.keys(refBom), ...Object.keys(B)])].filter((k) => (refBom[k] || 0) !== (B[k] || 0)).map((k) => ({ item: k, ref: refBom[k] || 0, design: B[k] || 0 }));
    const tilt = m.rotors.filter((q) => q.tiltServo >= 0);
    const cg = m.cgDatum;
    const hubs = tilt.map((q) => q.hub.map((v, k) => v + cg[k]));
    const axisBaseline = hubs.length === 2 ? Math.abs(hubs[0][1] - hubs[1][1]) : null;
    const machined = b.items.filter((q) => /machined/.test(q.name)).reduce((a, q) => a + q.qty, 0);
    const tubes = b.items.filter((q) => /^tube Ø/.test(q.name)).reduce((a, q) => a + q.qty, 0);
    const bondedInserts = (b.podBeams || 0) + 2 * (b.saddles || 0);
    designs[id] = {
      total: sc.total, delta: sc.total - scored.ref.total, scores: sc.scores, proxies: px,
      sensitivity: ws ? { minDelta: ws.minDelta, maxDelta: ws.maxDelta, robustOrdering: ws.robustOrdering, verdict: ws.verdict } : null,
      bomDiff,
      engineering: {
        tiltAxes: tilt.length, tiltAxisBaselineM: axisBaseline, tiltAxesCoupled: !!r.shaft, tiltAxisStation: hubs[0] ? { x: hubs[0][0], y: Math.abs(hubs[0][1]), z: hubs[0][2] } : null,
        crossShaft: r.shaft ? { span: r.shaft.span, bearings: b.shaftBearings, D: r.shaft.sizedD, wall: r.shaft.sizedWall, windupDeg: r.shaft.built.windupDeg } : null,
        riggingBudgetDeg: ASSUMPTIONS.misalignLimitDeg - r.summary.maxMisalignDeg, elasticMisalignDeg: r.summary.maxMisalignDeg,
        machinedFittings: machined, tubePieces: tubes, bondedInserts, wedges: b.wedges, connectors: b.connectors, wingCutCrossings: (b.wingCutCross || []).length,
        harnessM: r.harness.totalM, powerM: r.harness.powerM, servoM: r.harness.servoM,
        memberRemoved: px.repair.memberRemoved, transport: px.transport, assemblyS: px.assemblyS,
        crash: px.crash, groundMm: px.crash.groundMm, sumML: r.summary.sumML,
        structural: { governing: r.summary.governing, minMoSBuilt: r.summary.minMoSBuilt, addedWingKg: r.summary.dWingKg, addedTubeKg: r.summary.dTubeKg, flags: decision[id]?.flags ?? null },
      },
    };
  }
  return {
    label: STRUCTURES_LABEL, version: STRUCTURES_VERSION, generated: new Date().toISOString(), provenance: prov, source: 'scripts/structures.js (same run as structures.json)',
    rubric: RUBRIC, prices: PRICES, assemblyTimes: ASSEMBLY_TIMES, rule: 'verdict better / worse needs |Δ| ≥ 5 points and the same sign of Δ under all 22 one-at-a-time weight perturbations (×1.5, ×0.5, renormalised to 100); otherwise tie',
    perturbations: wsens.perturbations, designs, references: mfgReferences().map(([k, t]) => ({ key: k, citation: t })),
    // [flown] what the final flown data change for manufacturing (the rubric uses no flown data and is unchanged)
    flown: FLOWN && flownLoads ? {
      source: flownLoads.source, rubricUnchanged: true,
      biggerTiltServo: Object.fromEntries(['deciding', 'info'].map((bb) => [bb, Object.fromEntries(['hingeReferred', 'rated'].map((k) => [k, PRIMARY.filter((id) => decision[id].servos.some((q) => q.biggerServo?.[bb]?.[k]))]))])),
      ratedNeededInfoNm: Object.fromEntries(PRIMARY.map((id) => [id, Math.max(...decision[id].servos.map((q) => q.ratedNeededSimInfo).filter(Number.isFinite))])),
      ratedNeededDecidingNm: Object.fromEntries(PRIMARY.map((id) => [id, Math.max(...decision[id].servos.map((q) => q.ratedNeededSim).filter(Number.isFinite))])),
      // [fixed data] PLAN D5 item 2: the two D4 item 11 bases give the same answer for every servo (structures.json hingeBasis.agreement)
      fittedRatedNm: { pod: decision.ref?.servos?.[0]?.ratedNm ?? null, shared: decision['collective-shaft']?.servos?.find((q) => q.shared)?.ratedNm ?? null },
      basesAgree: hingeBasis?.agreement ? !!hingeBasis.agreement.sameAnswerEveryServo : null,
      basisRule: FIXED ? 'deciding = all flown runs (PLAN §5.1 LC6, D4 item 11), as registered (D5 item 2); E10-fixed campaign (D5 item 1)' : 'deciding = all flown runs (PLAN §5.1 LC6, D4 item 11)',
      tiltStopRequired: PRIMARY.filter((id) => Object.values(flownLoads.designs[id]?.strikeMoment?.byServo || {}).some((q) => q.aboveClosing > 0)),
      hardTouchdowns: Object.fromEntries(PRIMARY.map((id) => [id, flownLoads.designs[id]?.touchdown?.aboveVDesign ?? null])),
      runsBeyondContact: PRIMARY.reduce((a, id) => a + Object.values(flownLoads.designs[id]?.tilt || {}).reduce((b2, t) => b2 + (t.runsBeyondContact || 0), 0), 0),
    } : null,
  };
}
function renderManufacturability(M) {
  const f = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : (+x).toFixed(d));
  const sgn = (x, d = 2) => (x == null || !Number.isFinite(x) ? '—' : Math.abs(x) < 0.5 * 10 ** -d ? (0).toFixed(d) : `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(d)}`);
  const numCell = (c) => /^[+−-]?\d|^—/.test(String(c).replace(/\*\*/g, '').trim());
  const table = (head, rows) => [`| ${head.join(' | ')} |`, `| ${head.map((h, i) => (i > 0 && rows.length && rows.every((r) => numCell(r[i] ?? '')) ? '---:' : '---')).join(' | ')} |`, ...rows.map((r) => `| ${r.join(' | ')} |`)].join('\n');
  const name = (id) => (id === 'ref' ? 'ref' : `\`${id}\``);
  const D = M.designs, R = D.ref, E = (id) => D[id].engineering, P = (id) => D[id].proxies;
  const ids = Object.keys(D), vars = ids.filter((id) => id !== 'ref');
  const L = [];
  L.push('# Placement study: manufacturability', '');
  L.push(`> **${M.label}.** The rubric ranks the designs relative to the reference by fixed-rule proxies (PLAN §5.6, weights fixed before any flight). It does not estimate absolute build effort or cost. Structural items are the E11 screening values of \`structures.md\`.`, '');
  L.push(`Generated by \`node scripts/structures.js${argv.length ? ` ${argv.join(' ')}` : ''}\` in the same run as \`structures.json\` (${new Date().toISOString().slice(0, 10)}). ${provenanceLine(prov)} Machine-readable: \`docs/placement-study/manufacturability.json\`.`, '');

  L.push('## 1. Result', '');
  L.push(`Rule (pre-registered, §5.6 and §4.4): each criterion is scored 0–10 with the reference = 5 by fixed linear anchors; total = Σ weight × score / 10 (reference 50). A design is **better** or **worse** only if |Δ| ≥ 5 points *and* the sign of Δ survives all ${M.perturbations.length} one-at-a-time weight perturbations (each weight × 1.5 and × 0.5, renormalised to 100); otherwise it is a **tie**.`, '');
  L.push(table(['design', 'total', 'Δ vs ref', 'Δ range over 22 weight perturbations', 'ordering robust', '**verdict**', 'criteria moving most (score − 5)'],
    vars.map((id) => { const d = D[id], s = d.sensitivity; const mv = RUBRIC.map((q) => [q, d.scores[q.key] - 5]).filter(([, v]) => Math.abs(v) >= 0.25).sort((a, b) => Math.abs(b[1]) * b[0].weight - Math.abs(a[1]) * a[0].weight).slice(0, 4).map(([q, v]) => `${q.k} ${q.label.split(' (')[0].toLowerCase()} ${sgn(v, 1)}`).join('; '); return [name(id), f(d.total, 1), sgn(d.delta, 1), `${sgn(s.minDelta, 1)} … ${sgn(s.maxDelta, 1)}`, s.robustOrdering ? 'yes' : 'no', `**${s.verdict}**`, mv || '—']; })));
  L.push('');
  const worse = vars.filter((id) => D[id].sensitivity.verdict === 'worse'), better = vars.filter((id) => D[id].sensitivity.verdict === 'better');
  L.push(`**Worse (robust, ≥ 5 points):** ${worse.map(name).join(', ') || 'none'}. **Better:** ${better.map(name).join(', ') || 'none'}. Every other variant is a tie with the reference: the differences there are one or two criteria of a point or two, below the 5-point threshold, and for ${vars.filter((id) => D[id].sensitivity.verdict === 'tie' && !D[id].sensitivity.robustOrdering).map(name).join(', ') || 'none'} not even the sign survives the weight perturbations.`, '');

  L.push('![Manufacturability rubric: Δ to the reference with the range over the 22 weight perturbations](figures/manufacturing-rubric.svg)', '');
  if (M.flown) {
    const F = M.flown, lst = (a) => a.map(name).join(', ') || 'none';
    const hard = Object.values(F.hardTouchdowns).filter(Boolean), nH = hard.reduce((a, q) => a + q.faultFree + q.faulted, 0), nFF = hard.reduce((a, q) => a + q.faultFree, 0);
    const singleNeed = Math.max(...PRIMARY.filter((id) => id !== 'collective-shaft').map((id) => F.ratedNeededInfoNm[id]).filter(Number.isFinite));
    L.push(`## 1.1 What the final flown data change${FL}`, '');
    L.push('The rubric uses no flown data (every §5.6 proxy is a geometry or part-graph count), so every score, total and verdict above is unchanged. The flown loads (structures.md §0.2, results/flown-loads.md) change three manufacturing items, all common to the designs and none scored by the fixed rubric:', '');
    const podNeed = Math.max(...PRIMARY.filter((id) => id !== 'collective-shaft').map((id) => F.ratedNeededDecidingNm[id]).filter(Number.isFinite));
    L.push(`- **Tilt servo${FLB}${FXB}.** On the deciding SKY3-003 basis (all flown runs, D4 item 11)${F.basesAgree ? `, which on the E10-fixed campaign gives the same answer as the basis without group S for every servo (PLAN D5 items 1–2, structures.md §0.2 (5))` : ''}, a bigger tilt servo is needed for ${lst(F.biggerTiltServo.deciding.hingeReferred)} against the hinge-referred torque and for ${lst(F.biggerTiltServo.deciding.rated)} against the rated torque. The rated torque that covers each design (hinge-referred check, FoS 1.5): ${PRIMARY.map((id) => `${name(id)} ${f(F.ratedNeededDecidingNm[id], 2)}`).join(', ')} N·m; about ${f(podNeed, 1)} N·m per pod (${f(F.ratedNeededDecidingNm['collective-shaft'], 1)} N·m for the #10 shared servo) covers every design${F.fittedRatedNm ? `, against the fitted ${f(F.fittedRatedNm.pod, 2)} N·m${F.fittedRatedNm.shared != null ? ` (${f(F.fittedRatedNm.shared, 2)} N·m shared)` : ''}` : ''}.${F.basesAgree ? '' : ` Without group S (information) a bigger servo is needed for ${lst(F.biggerTiltServo.info.hingeReferred)} (hinge-referred) and ${lst(F.biggerTiltServo.info.rated)} (rated); about ${f(singleNeed, 1)} N·m rated per pod (${f(F.ratedNeededInfoNm['collective-shaft'], 1)} N·m for the #10 shared servo) would cover every design there.`} The fixed price list counts a tilt servo at €${PRICES.tiltServo} whatever its torque, so a larger servo is a cost per servo that the pre-registered criterion 11 does not see (two servos per design, one for \`collective-shaft\`); a larger servo body may also change the yoke and linkage parts.`);
    L.push(`- **Mechanical tilt stop${FLB}.** The flown hinge moments would close the margin to disc contact through the pre-registered servo holding stiffness on ${F.tiltStopRequired.length} of ${PRIMARY.length} designs (structures.md §0.2 (1)), so a machined tilt stop at the flown servo minimum is a required part on every tilt unit (one more machined fitting per tilt axis, the same for every design but \`collective-shaft\`, which needs one on its shared crank), and the servo holding stiffness a bench measurement. Criterion 9(c) (the strike-free back-tilt range) is unchanged: the flown tilt minimum equals the clip in every run (${F.runsBeyondContact} runs beyond contact; the sim clamps the servo travel).`);
    L.push(`- **Hard landings${FLB}${FXB}.** ${nH} no-crash flown touchdowns were faster than the 1.5 m/s design sink rate (${nFF} fault-free, in strong wind, hover gusts or severe turbulence; ${nH - nFF} after a motor failure). They do not re-size any member (PLAN §5${FIXED ? '; re-sizing from the flown peaks, proposal P3, is not adopted, D5 item 5' : ''}), but the built aircraft needs a hard-landing inspection rule${FIXED ? ' (D5 item 5)' : ''}: boom clamps, gear-leg attachments, the wing root and the tilt-unit fittings after any touchdown above 1.5 m/s, and the gear-leg fairings (the faired-leg CdA budget) are the first parts to replace.`, '');
  }

  L.push('## 2. Proxies and scores', '');
  L.push('Proxies come from the builder geometry and the E11 part graph / BOM, generated by the same fixed rules for every design (every tube piece by diameter × length, clamp, fitting, hinge yoke, bearing, servo, linkage, wedge, saddle, gear leg, tail part, connector pair and wire run). Criterion anchors and the interpretations D-E11-3 (assembly), D-E11-4 (ground clearance in the hover pose) and D-E11-5 (servo-run harness mass) are listed in `structures.md` §11 and §13.', '');
  L.push(table(['design', '1 unique parts', '2 shared share', '3 joints', '4 tilt act. / brg / link', '5 wiring m', '6 precision', '7 assembly s', '8 pieces / layers / mm', '9 discs beyond / ground mm / back-tilt ° / Σm·L / exposed', '10 removed (mean) / spare types', '11 cost €'],
    ids.map((id) => { const p = P(id); return [name(id), f(p.uniqueParts, 1), f(p.sharedShare, 3), p.joints, `${p.tiltMech.actuators} / ${p.tiltMech.bearings} / ${p.tiltMech.linkages}`, f(p.wiringM), p.precision, p.assemblyS, `${p.transport.pieces} / ${p.transport.layers} / ${p.transport.stackMm}`, `${p.crash.discsBeyond} / ${p.crash.groundMm} / ${f(p.crash.backTiltDeg, 0)} / ${f(p.crash.sumML, 3)} / ${p.crash.exposedMech}`, `${f(p.repair.meanRemoved)} / ${p.repair.spareTypes}`, f(p.costEur, 0)]; })));
  L.push('');
  L.push(table(['design', ...RUBRIC.map((q) => `${q.k} (w ${q.weight})`), 'total'], ids.map((id) => [name(id), ...RUBRIC.map((q) => f(D[id].scores[q.key], 2)), `**${f(D[id].total, 1)}**`])));
  L.push('');
  L.push('![Manufacturability criterion scores per placement (reference = 5)](figures/manufacturing-criteria.svg)', '');
  { const bb = boms.ref, tj = bb.clamps + bb.tailJoints, na = bb.tiltActuators + bb.surfaceActuators;
    L.push(`Common shortfall, every design: with the fixed standard times the reference itself needs ${P('ref').assemblyS} s (${f(P('ref').assemblyS / 60, 1)} min) to assemble against SKY3-015's 7.5 min (D-E11-3): ${tj} bolted tube / tail joints (${tj * ASSEMBLY_TIMES.boltedClamp} s), ${na} actuator functional checks (${na * ASSEMBLY_TIMES.functionalCheck} s), ${bb.connectors} connector pairs (${bb.connectors * ASSEMBLY_TIMES.connector} s), the wing-panel pins and the battery plug. Quick-release tube joints (pin time instead of a bolted clamp) would recover about ${tj * (ASSEMBLY_TIMES.boltedClamp - ASSEMBLY_TIMES.pin)} s for every design alike and bring the reference to ${f((P('ref').assemblyS - tj * (ASSEMBLY_TIMES.boltedClamp - ASSEMBLY_TIMES.pin)) / 60, 1)} min.`, ''); }

  L.push('## 3. Part-graph differences against the reference', '');
  L.push(table(['design', 'BOM changes (ref → design)'], vars.map((id) => [name(id), D[id].bomDiff.map((q) => `${q.item}: ${q.ref} → ${q.design}`).join('; ') || 'none (same part list; the change is geometric)'])));
  L.push('');

  L.push('## 4. Engineering facts per design (geometry and part graph)', '');
  L.push(`Rigging budget = the 1.5° disc-misalignment limit (PLAN §5.3) minus the elastic LC1 misalignment of the E11 model; what is left is the allowance for build tolerance (hinge bores, posts, wedges, boom incidence). Machined fittings and bonded inserts are counted from the BOM; "crossings" are electrical runs crossing a wing transport cut (each one a connector pair).`, '');
  L.push(table(['design', 'tilt axes: baseline m (coupled)', 'rigging budget ° (elastic misalign.)', 'machined fittings', 'bonded inserts', 'cant wedges', 'tube pieces', 'harness m (power / servo)', 'connector pairs (crossings)', 'parts removed per member', 'first structure hit in a nose-over / wing-down'],
    ids.map((id) => { const e = E(id), p = P(id); const nose = id === 'swap-pusher' ? 'front lift props (fixed mounts)' : id === 'collective-shaft' ? 'tilt props, then the exposed cross-shaft' : 'tilt props / tilt units'; const wing = id === 'wingtip-tilt' ? 'tilt pod at the tip' : 'wingtip'; return [name(id), `${f(e.tiltAxisBaselineM, 2)}${e.tiltAxesCoupled ? ' (shaft)' : ''}`, `${f(e.riggingBudgetDeg)} (${f(e.elasticMisalignDeg)})`, e.machinedFittings, e.bondedInserts, e.wedges, e.tubePieces, `${f(e.harnessM, 1)} (${f(e.powerM, 1)} / ${f(e.servoM, 1)})`, `${e.connectors} (${e.wingCutCrossings})`, e.memberRemoved.join(' / '), `${nose} / ${wing}`]; })));
  L.push('');

  L.push('## 5. Per-variant engineering narrative', '');
  const st = (id) => res[id].summary;
  const txt = {
    ref: `Four Ø25 pultruded boom pieces split at the wing (front ${f(res.ref.pieces.find((q) => q.id === 'boom-R (front)').L, 3)} m clamped at the leading edge, rear ${f(res.ref.pieces.find((q) => q.id === 'boom-R (rear)').L, 3)} m at the trailing edge), ${E('ref').machinedFittings} machined fittings, two independent tilt units (yoke + post, 2 bearings, servo and linkage each) on the boom fronts ${f(E('ref').tiltAxisBaselineM, 2)} m apart. The two tilt axes are not mechanically coupled, so each is aligned to the boom it sits on: a boom-alignment jig on the wing (parallel booms, common incidence) and a hinge-bore fixture that reams yoke and post in one setup set the axis to the 0.5° class of PLAN's precision interfaces. Rigging budget ${f(E('ref').riggingBudgetDeg)}°. The harness runs PDB → spar → boom (${f(E('ref').harnessM, 1)} m, ${E('ref').connectors} connector pairs at the boom and wing cuts). In a nose-over the tilt props and tilt units ahead of the nose (x ${f(E('ref').tiltAxisStation.x, 2)} m vs nose ${f(models.ref.params.fuselage?.xNose, 2)} m) take the first hit; a broken front boom means removing ${E('ref').memberRemoved[0]} parts (boom piece, prop, motor, tilt unit, ESC, gear leg). The front booms need 1.5 mm walls for the LC5b hand load (structures.md §0.1).`,
    'wingtip-tilt': `The tilt pods move to the wingtips on ${f(res['wingtip-tilt'].pieces.find((q) => q.role === 'podBeam')?.L, 3)} m pod beams bonded into the outer panels through machined spar sockets (${E('wingtip-tilt').bondedInserts} bonded inserts in a foam-core panel: the insert bond is a process-critical joint: the adhesive shear peaks at the ends of the bonded overlap (Hart-Smith 1973), and each unit needs a proof test, cf. the insert design and verification practice of ECSS-E-HB-32-22A). The tilt axes are ${f(E('wingtip-tilt').tiltAxisBaselineM, 2)} m apart on two separate panels, so their alignment stacks through two panel joints that now carry rotor loads (precision ${P('wingtip-tilt').precision} vs ${P('ref').precision}); a jig must locate the hinge bores relative to the centre-panel datum with the wing assembled. The elastic misalignment alone (${f(E('wingtip-tilt').elasticMisalignDeg)}°, mostly wing twist) already exceeds the 1.5° budget, leaving none for rigging (structures flag, robust). Harness +${f(E('wingtip-tilt').harnessM - E('ref').harnessM, 1)} m to the tips through the panel joints (criterion 5 scores 0). Transport ${P('wingtip-tilt').transport.layers} layers / ${P('wingtip-tilt').transport.stackMm} mm (an outer panel with its pod does not stack flat). Crash: the tilt discs are beyond the wingtip, so a wing-down landing or ground loop strikes the prop first and loads the outer panel in torsion; repairing a pod-beam strike means replacing the whole outer panel (the beam is bonded in). Whirl flag robust (wing torsion is the soft spring, structures.md §0.2). Classic whirl-flutter literature (Houbolt 1962, Reed 1967, Čečrdle 2015) is clear that nacelle pitch / yaw stiffness on a flexible wing is the driver; this design needs a real whirl analysis before high-speed flight.`,
    'wide-booms': `Booms 140 mm further out (y ${f(E('wide-booms').tiltAxisStation.y, 2)} m) cross the outer-panel root joint at y 0.40 m (the reference booms at y 0.41 m attach at the joint and load the inboard panel): the boom loads (and the LC5b hand load) pass through the panel joint, which becomes a loaded precision interface (precision ${P('wide-booms').precision}), and ${E('wide-booms').wingCutCrossings} runs cross the cut (${E('wide-booms').connectors} connector pairs vs ${E('ref').connectors}, +${P('wide-booms').assemblyS - P('ref').assemblyS} s assembly). Same part list otherwise. ${(() => { const tp = models['wide-booms'].derived.transport.parts || [], tr = models.ref.derived.transport.parts || []; const t = tp.find((q) => q.name === 'tail assembly'), t0 = tr.find((q) => q.name === 'tail assembly'); return t && t0 ? `The wider H-tail makes the tail assembly ${f(Math.max(...t.dims), 2)} m long (reference ${f(Math.max(...t0.dims), 2)} m)${tp.filter((q) => q.layer === t.layer).length === 1 ? ' and it fills a transport layer alone' : ''}, so transport goes to` : 'Transport goes to'; })()} ${P('wide-booms').transport.layers} layers / ${P('wide-booms').transport.stackMm} mm (reference ${P('ref').transport.layers} / ${P('ref').transport.stackMm} mm). The cut-at-the-boom option (\`wide-booms-cs110\`, structures.md §5) removes the joint loading but changes the panel set. Governing as built: the wing shear web at the boom station under LC5b.`,
    'long-front-arm': `Same part graph as the reference with front booms 100 mm longer (${f(res['long-front-arm'].pieces.find((q) => q.id === 'boom-R (front)').L, 3)} m). Manufacturing is identical; the costs are the lowest front-arm f1 of the set (${f(st('long-front-arm').frontF1, 1)} Hz, softer, robust) and Σ m·L +${f(100 * (E('long-front-arm').sumML / E('ref').sumML - 1), 0)} % (criterion 9). Harness +${f(E('long-front-arm').harnessM - E('ref').harnessM, 2)} m. Tilt props further ahead of the nose take a nose-over earlier.`,
    'short-pods': `Front booms 110 mm shorter (${f(res['short-pods'].pieces.find((q) => q.id === 'boom-R (front)').L, 3)} m) with the larger 18×11 tilt props. Same part count; stiffer arms (f1 ${f(st('short-pods').frontF1, 1)} Hz), shorter harness (${sgn(E('short-pods').harnessM - E('ref').harnessM, 2)} m), lower Σ m·L, but the strike-free back-tilt shrinks to ${f(P('short-pods').crash.backTiltDeg, 0)}° and the margin to disc contact is the smallest of the set (structures.md §0.2). The spar cap governs as built (LC2), so the wing static test is the critical proof item.`,
    'underslung-lift': `Identical part list; the lift motors hang inverted below the rear booms (hub ${f(1000 * (models['underslung-lift'].rotors.find((q) => q.tiltServo < 0).hub[2] + models['underslung-lift'].cgDatum[2] - (models['underslung-lift'].params.booms?.z ?? 0.02)), 0)} mm below the boom axis). Ground clearance drops to ${P('underslung-lift').crash.groundMm} mm (criterion 9), and the props are the first thing to meet grass, stones or a hard landing; the inverted mount puts the hub offset below the tube (torsion at the clamp under the hand load). Field handling: the props must be removed or guarded for ground transport and the aircraft cannot sit on rough ground with props fitted.`,
    'canted-lift': `Two mirrored cant wedges under the lift motors (unique parts +1.5, precision +${P('canted-lift').precision - P('ref').precision}: the wedge angle is a ±0.5° interface because a cant error is a yaw-moment error). A wedge carries the full motor thrust and torque, so it should be machined (or a clamped, through-bolted composite part in compression), not 3-D printed: FDM parts are strongly anisotropic and weak across layers (Ahn 2002), and PLAN §5.2 excludes printed parts from primary load paths. Ground clearance ${P('canted-lift').crash.groundMm} mm.`,
    'low-boom': `Booms 50 mm lower on two machined saddles (joints +${P('low-boom').joints - P('ref').joints}, unique parts +1.5, cost +€${f(P('low-boom').costEur - P('ref').costEur, 0)}); taller tilt posts. The saddle-to-wing and saddle-to-boom bonds are two more process joints per side. In exchange the strike-free back-tilt is ${f(P('low-boom').crash.backTiltDeg, 0)}° (geometric, not a software clip) and the margin to disc contact the largest of the set. Transport ${P('low-boom').transport.layers} layers / ${P('low-boom').transport.stackMm} mm. The arm torsion mode is the lowest of the set (taller post, ${f(res['low-boom'].pieces.find((q) => q.id === 'boom-R (front)').fTors, 1)} Hz), well clear of 1P.`,
    'swap-pusher': `The tilt pods move behind the wing as pushers (x ${f(E('swap-pusher').tiltAxisStation.x, 2)} m) on ${f(res['swap-pusher'].pieces.find((q) => q.id === 'boom-R (rear)').L, 3)} m rear arms; the fixed lift motors sit on ${f(res['swap-pusher'].pieces.find((q) => q.id === 'boom-R (front)').L, 3)} m front stubs; a ${f(res['swap-pusher'].pieces.find((q) => q.role === 'tailBoom')?.L, 3)} m central tail boom carries a conventional tail (one clamp more, one tail fitting fewer, one fin instead of two). ${P('swap-pusher').transport.pieces} transport pieces. Shortest harness of the set (${sgn(E('swap-pusher').harnessM - E('ref').harnessM, 1)} m) because the ESC / servo runs are shorter. Crash: the tilt mechanisms sit behind the wing, protected in a nose-over (the front lift props hit first, on simple fixed mounts); but the pusher discs are close to the rear gear legs (ground ${P('swap-pusher').crash.groundMm} mm, back-tilt ${f(P('swap-pusher').crash.backTiltDeg, 0)}°), and at the ${f(openRisks.tiltStrike?.['swap-pusher']?.flownMinDeg, 0)}° servo limit the disc clears the rear gear leg by ${f(openRisks.tiltStrike?.['swap-pusher']?.minClearanceMm, 1)} mm against the 10 mm strike rule, so the leg station is a build-tolerance item (≈ 1 mm of clearance per mm of leg position); the margin to disc contact is ${f(openRisks.tiltStrike?.['swap-pusher']?.marginToContactDeg, 2)}°, between \`short-pods\` and the reference (structures.md §0.2). Repair: ${E('swap-pusher').memberRemoved.join(' / ')} parts per member (no tail on the booms).`,
    'tailboom-bars': `Rear lift motors on short ${f(res['tailboom-bars'].pieces.find((q) => q.id === 'boom-R (rear)').L, 3)} m bars and a central tail boom with a conventional tail; the tilt end is the reference's. ${P('tailboom-bars').transport.pieces} transport pieces, shorter harness (${sgn(E('tailboom-bars').harnessM - E('ref').harnessM, 1)} m). The rear bar's first bending mode sits on the lift hover 1P (robust resonance flag): the bar must be tap-tested with motor and prop fitted and detuned if needed (structures.md §0.2), which is a build-and-measure step the reference does not need.`,
    'collective-shaft': `One tilt servo drives both pods through a faired roll-wrapped cross-shaft (Ø${f(1000 * E('collective-shaft').crossShaft.D, 0)} × ${f(1000 * E('collective-shaft').crossShaft.wall, 1)} mm, ${f(E('collective-shaft').crossShaft.span, 2)} m between the pivots) on ${E('collective-shaft').crossShaft.bearings} bearings, with two cranks, a field coupling and two fairing halves, plus ${E('collective-shaft').wedges} cant wedges (front 6°, rear 15°) to recover hover yaw. The ${E('collective-shaft').crossShaft.bearings} bearing seats must be coaxial over ${f(E('collective-shaft').crossShaft.span, 2)} m: a line-bore or a common alignment bar through all seats at assembly, and a shaft runout check, are needed (precision ${P('collective-shaft').precision}, score 0; unique parts ${f(P('collective-shaft').uniqueParts, 1)}, score ${f(D['collective-shaft'].scores.uniqueParts, 2)}). Every field assembly adds the coupling engagement and a tilt-symmetry rigging check. The shaft runs ahead of the fuselage nose (x ${f(E('collective-shaft').tiltAxisStation.x, 2)} m): a crash-exposed mechanism, and a bent shaft grounds both pods. Structurally the shaft wind-up passes nominally but not robustly, and the whirl flag is robust (structures.md §0.2). One actuator fewer is the only manufacturing gain, and it is outweighed.`,
  };
  for (const id of ids) { L.push(`**${name(id)}** (rubric ${f(D[id].total, 1)}${id === 'ref' ? '' : `, ${D[id].sensitivity.verdict}`}). ${txt[id]}`, ''); }

  L.push('## 6. Processes, jigs and tolerances (all designs)', '');
  for (const s0 of [
    '**CF tube.** Pultruded Ø25 tubes for booms, stubs, pod beams and the tail boom, cut to length and clamped in machined Al clamps; the clamp edge is the critical section (the E11 margins include the 1.15 fitting factor of 14 CFR 25.625). Clamp crushing and fretting at the clamp edge are not in the beam model; a clamp-edge 4-point-bend coupon of the purchased batch is on the must-measure list (the building-block approach of CMH-17-3G starts from such coupons). Tube local buckling is not governing (hand check, NASA SP-8007 knockdown: reserve factor 5–9, structures.md §14).',
    '**Foam-core wing.** Hardpoints in the foam-core panels (boom bond under the centre panel, pod-beam sockets, saddles, panel-joint joiners) are bonded inserts. Their strength depends on surface preparation and bond-line control, not only on geometry (Adams 1997; ECSS-E-HB-32-22A); each insert type needs a pull-out / torque proof test, and the D-box skin wrinkling on foam (Hoff 1945; Zenkert 1995) is of the order of the glass shear allowable, so the wing static test must cover the pod and boom stations.',
    '**Machined hinge parts.** Tilt yokes, posts, bearing seats and clamps are machined Al 6061-T6. The hinge bore pair of each yoke should be reamed in one setup (coaxiality), and the yoke located on the boom with a fixture referenced to the boom axis, so that the tilt axis lies within the 0.5° class; for the cross-shaft the four seats need a common line-bore or an alignment bar.',
    '**3-D printing.** Fairings, wire guides, connector holders and the gear-leg fairings (the 0.0025 m² skid-gear CdA every design uses is a faired-leg budget: the drawn legs are ≈ 0.0121 m² unfaired and four bare 10 mm legs ≈ 0.005 m²; the budget is common to every design and cancels in the paired deltas, but the fairings must be built to meet it) can be printed; nothing on a primary load path (motor mounts, wedges, hinge parts) should be (PLAN §5.2; FDM anisotropy, Ahn 2002).',
    '**Jigs.** One wing-assembly jig fixes the boom positions, parallelism and incidence for every twin-boom design; the tilt-axis fixture references the hinge bores to it. `wingtip-tilt` needs the jig with the outer panels attached (axes on separate panels); `collective-shaft` needs the shaft alignment bar; `low-boom` adds saddle bonding fixtures.',
    `**Tolerance sensitivity.** A 1 mm error of the thrust line against the pivot changes the hinge moment by T_max × 1 mm ≈ ${f(Math.max(...structuresThrust()) * 0.001, 3)} N·m (a few % of the resolved hinge moment); a 1° error of a tilt axis or cant wedge is a 1° thrust-direction error, which the controller trims but which uses control margin. The rigging budget column of §4 shows how much of the 1.5° misalignment limit is left after the elastic deflection.`,
    '**Harness and repair.** Every electrical run crossing a transport cut is a connector pair (15 s each at assembly, and a failure point); runs through wing-panel joints are the costly ones. Repairability after a hard landing or prop strike is counted as parts removed per broken member and spare types (criterion 10); bonded members (pod beams) turn a member repair into a panel replacement.',
    '**Whirl and dynamics.** The whirl screen is the fixed comparative Reed / Houbolt form (Houbolt 1962; Reed 1967; Čečrdle 2015 for modern practice), not an analysis; modes are Rayleigh estimates (Blevins 1979). The beam, Bredt–Batho D-box and joint checks follow Megson 2013, and the gust load factor is the Pratt–Walker formula (Pratt 1954). Every design needs a bench measurement of the tilt-servo holding stiffness, which dominates the pod pitch stiffness of all of them (structures.md §7).',
  ]) L.push(`- ${s0}`);
  L.push('');
  L.push('## 7. References', '');
  for (const r of M.references) L.push(`- [${r.key}] ${r.citation}`);
  L.push('');
  return L.join('\n');
  function structuresThrust() { return inputs.ref.thrustMaxN.filter((_, i) => models.ref.rotors[i].tiltServo >= 0); }
}

// ---------------------------------------------------------------------------------------------- figures (SVG)
// Static SVG figures (four, five with the flown data) in the style of docs/campaign-updated/figures (scripts/campaign-report.js: svgDoc, niceTicks,
// the same inks and palette slots), drawn only from structures.json and manufacturability.json as written:
//   structures-margins.svg      governing MoS as built, tilt-arm f1 and whirl speed, nominal + range over the 12 perturbations
//   structures-frequencies.svg  member and wing modes against the 1P / 2P bands (±15 %), the trim rpm ranges and f_ctrl
//   structures-hinge.svg        [flown] flown 99.9th-percentile hinge moments (both D4 item 11 bases) against the servo
//                               torque ÷ FoS 1.5 (hinge-referred and rated); written only from a --campaign run
//   manufacturing-rubric.svg    rubric Δ to the reference with the range over the 22 weight perturbations and the ±5 rule
//   manufacturing-criteria.svg  criterion scores (reference = 5) per design
// `node scripts/structures.js --figures-only` redraws them from the JSON files without re-running the analysis.
function writeFigures(S, M, dir = path.join(OUT_DIR, 'figures')) {
  fs.mkdirSync(dir, { recursive: true });
  const files = {
    'structures-margins.svg': figMargins(S),
    'structures-frequencies.svg': figFrequencies(S),
    ...(S.flownLoads ? { 'structures-hinge.svg': figHinge(S) } : {}),
    'manufacturing-rubric.svg': figRubric(M),
    'manufacturing-criteria.svg': figCriteria(M),
  };
  for (const [k, v] of Object.entries(files)) fs.writeFileSync(path.join(dir, k), v);
  return Object.keys(files).map((k) => path.join(dir, k));
}
function figKit() {
  const INK = '#191919', INK2 = '#5c5c5c', GRID = '#e7e7e7', AXIS = '#b5b5b5', SURFACE = '#ffffff', NEUTRAL = '#efefef';
  const BLUE = '#257de0', ORANGE = '#f47230', GREY = '#8c8c8c', CRIT = '#dc3c3d';
  const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
  const r2 = (v) => Math.round(v * 100) / 100;
  const text = (x, y, s, o = {}) => {
    const { size = 12, anchor = 'start', fill = INK2, weight = 400, halo = false, rotate = null } = o;
    return `<text x="${r2(x)}" y="${r2(y)}" font-size="${size}" text-anchor="${anchor}" fill="${fill}" font-weight="${weight}"${rotate != null ? ` transform="rotate(${rotate} ${r2(x)} ${r2(y)})"` : ''}${halo ? ` stroke="${SURFACE}" stroke-width="3" paint-order="stroke"` : ''}>${esc(s)}</text>`;
  };
  const line = (x1, y1, x2, y2, o = {}) => `<line x1="${r2(x1)}" y1="${r2(y1)}" x2="${r2(x2)}" y2="${r2(y2)}" stroke="${o.stroke || GRID}" stroke-width="${o.width || 1}"${o.dash ? ` stroke-dasharray="${o.dash}"` : ''}${o.cap ? ` stroke-linecap="${o.cap}"` : ''}/>`;
  const rect = (x, y, w, h, fill, o = {}) => `<rect x="${r2(x)}" y="${r2(y)}" width="${r2(Math.max(0, w))}" height="${r2(Math.max(0, h))}" fill="${fill}"${o.rx ? ` rx="${o.rx}"` : ''}${o.stroke ? ` stroke="${o.stroke}" stroke-width="${o.width || 1}"` : ''}${o.opacity != null ? ` fill-opacity="${o.opacity}"` : ''}/>`;
  const dot = (x, y, color, o = {}) => {
    const r = o.r || 4.5;
    const paint = o.hollow ? `fill="${SURFACE}" stroke="${color}" stroke-width="2"` : `fill="${color}" stroke="${SURFACE}" stroke-width="1.5"`;
    if (o.shape === 'diamond') return `<path d="M${r2(x)} ${r2(y - r * 1.3)}L${r2(x + r * 1.3)} ${r2(y)}L${r2(x)} ${r2(y + r * 1.3)}L${r2(x - r * 1.3)} ${r2(y)}Z" ${paint}/>`;
    return `<circle cx="${r2(x)}" cy="${r2(y)}" r="${r}" ${paint}/>`;
  };
  const fmt = (v, d = 2) => (v == null || !Number.isFinite(v) ? '—' : (v < 0 ? '−' : '') + Math.abs(v).toFixed(d));
  const sgn = (v, d = 1) => (v == null || !Number.isFinite(v) ? '—' : (v > 0 ? '+' : v < 0 ? '−' : '±') + Math.abs(v).toFixed(d));
  return { INK, INK2, GRID, AXIS, SURFACE, NEUTRAL, BLUE, ORANGE, GREY, CRIT, esc, r2, text, line, rect, dot, fmt, sgn };
}
function FIG_IDS(obj) { return PLACEMENT_IDS.filter((id) => obj[id]); }
function verdictShort(v) {
  if (!v) return '';
  const w = v.split(' (')[0].split(',')[0];
  return w === 'equal' ? 'equal' : `${w}${/not robust/.test(v) ? ', n.r.' : ''}${/< 2 %/.test(v) ? ', < 2 %' : ''}`;
}

function figMargins(S) {
  const K = figKit(), ids = FIG_IDS(S.decision);
  const W = 1020, nameW = 124, x0 = 140, pw = 165, lw = 110, gap = 14, top = 112, rh = 34;
  const H = top + ids.length * rh + 110;
  const pert = S.perturbations.metrics, keys = Object.keys(pert);
  const sum = (id) => S.designs[id].result.summary;
  const panels = [
    { key: 'minMoS', title: 'Governing MoS as built', xl: 'margin of safety (before re-sizing)', nom: (id) => sum(id).minMoSBuilt, d: 2, ord: 'minMoS', zero: true },
    { key: 'frontF1', title: 'Tilt-arm first bending f1', xl: 'Hz', nom: (id) => sum(id).frontF1, d: 1, ord: 'frontF1' },
    { key: 'Vwf', title: 'Whirl-flutter speed V_wf (structure)', xl: 'm/s', nom: (id) => sum(id).VwfMin, d: 1, ord: 'Vwf', vd: true },
  ];
  let b = '';
  // legend
  let lx = 16; const ly = 66;
  b += K.line(lx, ly - 4, lx + 26, ly - 4, { stroke: K.BLUE, width: 2 }) + K.dot(lx + 13, ly - 4, K.BLUE) + K.text(lx + 32, ly, 'nominal and 12-perturbation range (§4.4): MoS as built; f1, V_wf sized walls', { fill: K.INK }); lx += 32 + 450;
  b += K.line(lx, ly - 10, lx, ly + 2, { stroke: K.INK2, width: 1.5, dash: '4 3' }) + K.text(lx + 6, ly, 'reference (nominal)', { fill: K.INK }); lx += 130;
  b += K.line(lx, ly - 10, lx, ly + 2, { stroke: K.CRIT, width: 2 }) + K.text(lx + 6, ly, '1.5 V_D of the design', { fill: K.INK }); lx += 150;
  b += K.line(lx, ly - 10, lx, ly + 2, { stroke: K.CRIT, width: 1.5, dash: '2 2' }) + K.text(lx + 6, ly, '0.75 V_wf,ref', { fill: K.INK });
  b += K.text(16, 86, 'Label: value and §4.4 ordering vs ref (must hold under all 12 perturbations; n.r. = not robust; equal = no ordering; < 2 % = small, information only).', { size: 11 });
  panels.forEach((p, k) => {
    const px = x0 + k * (pw + lw + gap);
    const vals = ids.flatMap((id) => [p.nom(id), ...keys.map((q) => pert[q][id]?.[p.key])]).filter(Number.isFinite);
    if (p.vd) vals.push(...ids.map((id) => 1.5 * S.designs[id].result.conditions.VD), 0.75 * p.nom('ref'));
    if (p.zero) vals.push(0);
    let lo = Math.min(...vals), hi = Math.max(...vals); const pad = (hi - lo) * 0.06; lo -= pad; hi += pad;
    const ticks = niceTicks(lo, hi, 4); lo = Math.min(lo, ticks[0]); hi = Math.max(hi, ticks[ticks.length - 1]);
    const sx = (v) => px + ((v - lo) / (hi - lo)) * pw;
    b += K.text(px, top - 14, p.title, { size: 13, fill: K.INK, weight: 600 });
    for (const t of ticks) b += K.line(sx(t), top, sx(t), top + ids.length * rh, {}) + K.text(sx(t), top + ids.length * rh + 16, K.fmt(t, [0, 1, 2, 3].find((dd) => Math.abs((ticks[1] - ticks[0]) * 10 ** dd - Math.round((ticks[1] - ticks[0]) * 10 ** dd)) < 1e-6) ?? 2), { anchor: 'middle', size: 11 });
    b += K.line(px, top + ids.length * rh, px + pw, top + ids.length * rh, { stroke: K.AXIS });
    b += K.text(px + pw / 2, top + ids.length * rh + 34, p.xl, { anchor: 'middle', size: 11 });
    if (p.zero) b += K.line(sx(0), top - 4, sx(0), top + ids.length * rh, { stroke: K.INK, width: 1 }) + K.text(sx(0) + 3, top + ids.length * rh - 4, 'MoS 0', { size: 10, fill: K.INK });
    const refV = p.nom('ref');
    if (p.vd) b += K.line(sx(0.75 * refV), top - 4, sx(0.75 * refV), top + ids.length * rh, { stroke: K.CRIT, width: 1.5, dash: '2 2' });
    b += K.line(sx(refV), top - 4, sx(refV), top + ids.length * rh, { stroke: K.INK2, width: 1.5, dash: '4 3' });
    ids.forEach((id, i) => {
      const y = top + i * rh + rh / 2;
      const pv = keys.map((q) => pert[q][id]?.[p.key]).filter(Number.isFinite);
      const v = p.nom(id);
      if (p.vd) { const t = 1.5 * S.designs[id].result.conditions.VD; b += K.line(sx(t), y - 9, sx(t), y + 9, { stroke: K.CRIT, width: 2 }); }
      if (pv.length) b += K.line(sx(Math.min(...pv, v)), y, sx(Math.max(...pv, v)), y, { stroke: K.BLUE, width: 2, cap: 'round' });
      b += K.dot(sx(v), y, K.BLUE);
      const ord = id === 'ref' ? 'reference' : verdictShort(S.decision[id].ordering?.[p.ord]);
      b += K.text(px + pw + 8, y + 4, `${K.fmt(v, p.d)}  ${ord}`, { size: 11, fill: K.INK });
    });
  });
  ids.forEach((id, i) => {
    const y = top + i * rh + rh / 2;
    if (i % 2 === 0) b = K.rect(12, y - rh / 2, W - 24, rh, '#f7f7f7') + b;
    const d = S.decision[id];
    const gov = `${String(d.governing).replace('wing shear web', 'web').replace('wing spar cap', 'spar cap')}, ${d.governingLC}`;
    b += K.text(16, y - 2, id, { size: 12, fill: K.INK, weight: id === 'ref' ? 600 : 400 }) + K.text(16, y + 11, gov, { size: 10 });
  });
  const fy = top + ids.length * rh + 58;
  b += K.text(16, fy, 'As built = before the F11 re-sizing, which brings every member to MoS ≥ 0 (cost in mass: structures.md §3). Name line 2: governing member and load case as built.', { size: 11 });
  b += K.text(16, fy + 16, `V_wf: fixed comparative screen (servo-in-series value is lower for every design, structures.md §7); flag if V_wf < 1.5 V_D or < 0.75 V_wf,ref. Source: structures.json (${S.version}).`, { size: 11 });
  return svgDoc(W, H, 'Structural margins per placement (E11, preliminary)', 'Governing margin, tilt-arm stiffness and whirl screen per design; whiskers span the ±20 % material, servo-stiffness and D-box GJ perturbations.', b);
}

function figFrequencies(S) {
  const K = figKit(), ids = FIG_IDS(S.decision);
  const W = 1000, x0 = 150, pw = 620, top = 132, rh = 50, B = S.method?.assumptions?.resonanceBand ?? 0.15;
  const fLo = 1.5, fHi = 320, H = top + ids.length * rh + 96;
  const sx = (f) => x0 + (Math.log(f / fLo) / Math.log(fHi / fLo)) * pw;
  const fCtrl = S.designs.ref.result.conditions.fCtrl, warn = S.method?.assumptions?.couplingWarn ?? 2, crit = S.method?.assumptions?.couplingCrit ?? 1.2;
  let b = '';
  // legend
  let lx = 16, ly = 64;
  b += K.rect(lx, ly - 10, 22, 10, K.BLUE, { opacity: 0.35 }) + K.text(lx + 28, ly, 'tilt-rotor 1P band', { fill: K.INK }); lx += 150;
  b += K.rect(lx, ly - 10, 22, 10, K.BLUE, { opacity: 0.15 }) + K.text(lx + 28, ly, 'tilt 2P band', { fill: K.INK }); lx += 120;
  b += K.rect(lx, ly - 10, 22, 10, K.ORANGE, { opacity: 0.35 }) + K.text(lx + 28, ly, 'lift-rotor 1P band', { fill: K.INK }); lx += 150;
  b += K.rect(lx, ly - 10, 22, 10, K.ORANGE, { opacity: 0.15 }) + K.text(lx + 28, ly, 'lift 2P band', { fill: K.INK }); lx += 118;
  b += K.line(lx, ly - 5, lx + 22, ly - 5, { stroke: K.INK2, width: 2 }) + K.text(lx + 28, ly, 'trim 1P range, transition + cruise (information)', { fill: K.INK });
  ly = 86; lx = 16;
  b += K.dot(lx + 6, ly - 4, K.BLUE) + K.dot(lx + 20, ly - 4, K.ORANGE) + K.dot(lx + 34, ly - 4, K.GREY) + K.text(lx + 46, ly, 'bending mode: tilt member (upper) / lift member (lower) / wing', { fill: K.INK }); lx += 420;
  b += K.dot(lx + 6, ly - 4, K.INK2, { shape: 'diamond' }) + K.text(lx + 18, ly, 'torsion', { fill: K.INK }); lx += 74;
  b += `<circle cx="${lx + 7}" cy="${ly - 4}" r="8" fill="none" stroke="${K.CRIT}" stroke-width="2"/>` + K.text(lx + 20, ly, 'resonance flag (§5.3)', { fill: K.INK }); lx += 152;
  b += K.line(lx, ly - 12, lx, ly + 2, { stroke: K.INK2, width: 1.5, dash: '4 3' }) + K.text(lx + 6, ly, `${warn} f_ctrl (coupling warning)`, { fill: K.INK });
  b += K.text(16, 106, `Bands: hover-to-maximum rpm ±${(100 * B).toFixed(0)} % (the pre-registered flag basis); a member mode is checked against the rotor it carries, wing modes against all rotors.`, { size: 11 });
  // axis
  const ticks = [2, 5, 10, 20, 50, 100, 200, 300].filter((t) => t >= fLo && t <= fHi);
  const yb = top + ids.length * rh;
  for (const t of ticks) b += K.line(sx(t), top, sx(t), yb, {}) + K.text(sx(t), yb + 16, t, { anchor: 'middle', size: 11 });
  b += K.line(x0, yb, x0 + pw, yb, { stroke: K.AXIS }) + K.text(x0 + pw / 2, yb + 34, 'frequency, Hz (log scale)', { anchor: 'middle', size: 11 });
  b += K.line(sx(fCtrl), top - 6, sx(fCtrl), yb, { stroke: K.INK2, width: 1 }) + K.text(sx(fCtrl) + 3, top - 9, `f_ctrl ${fCtrl.toFixed(2)} Hz`, { size: 10, fill: K.INK });
  b += K.line(sx(warn * fCtrl), top - 6, sx(warn * fCtrl), yb, { stroke: K.INK2, width: 1.5, dash: '4 3' });
  b += K.text(x0 + pw + 12, top - 9, 'closest member mode to a band', { size: 11, fill: K.INK, weight: 600 });
  ids.forEach((id, i) => {
    const y = top + i * rh, d = S.designs[id], inp = d.inputs, r = d.result;
    if (i % 2 === 0) b += K.rect(12, y, W - 24, rh, '#f7f7f7');
    b += K.text(16, y + rh / 2 + 4, id, { size: 12, fill: K.INK, weight: id === 'ref' ? 600 : 400 });
    const rotorsOf = (type) => (inp.rpmBands?.rotors || []).map((q, k) => ({ ...q, k })).filter((q) => q.name.startsWith(type));
    const strip = (type, color, ys) => {
      const rs = rotorsOf(type); if (!rs.length) return '';
      const h0 = Math.min(...rs.map((q) => inp.rpmHover[q.k])) / 60, m0 = Math.max(...rs.map((q) => inp.rpmMax[q.k])) / 60;
      let o = '';
      for (const [mult, op] of [[2, 0.15], [1, 0.35]]) { const lo = Math.max(fLo, h0 * mult * (1 - B)), hi = Math.min(fHi, m0 * mult * (1 + B)); o += K.rect(sx(lo), ys, sx(hi) - sx(lo), 9, color, { opacity: op }); }
      const tr = rs.flatMap((q) => [...(q.transition || []), ...(q.cruise || [])]).filter((v) => v > 0);
      if (tr.length) { const a = Math.max(fLo, Math.min(...tr) / 60), c = Math.min(fHi, Math.max(...tr) / 60); const yl = ys + 4.5; o += K.line(sx(a), yl, sx(c), yl, { stroke: K.INK2, width: 2 }); }
      return o;
    };
    b += strip('tilt', K.BLUE, y + 5) + strip('lift', K.ORANGE, y + rh - 15);
    const carried = (member) => { const pc = r.pieces.find((q) => q.id === member); const nm = pc?.rotors?.[0]; return nm ? (nm.startsWith('tilt') ? K.BLUE : K.ORANGE) : K.GREY; };
    const ym = y + rh / 2;
    for (const q of r.modes) {
      const c = q.member === 'wing' ? K.GREY : carried(q.member);
      const x = sx(Math.max(fLo, Math.min(fHi, q.f))), yq = ym + (c === K.BLUE ? -5 : c === K.ORANGE ? 5 : 0);   // tilt members above, lift below
      b += K.dot(x, yq, c, { shape: q.kind === 'torsion' ? 'diamond' : 'circle' });
      if (q.resonance) b += `<circle cx="${K.r2(x)}" cy="${K.r2(yq)}" r="8.5" fill="none" stroke="${K.CRIT}" stroke-width="2"/>` + K.text(x + 12, yq + 4, `${q.f.toFixed(1)} Hz flag`, { size: 10, fill: K.INK, halo: true });
    }
    const cm = S.decision[id]?.closestMode;
    if (cm) {
      const where = cm.dist < 0 ? 'inside the band' : `${(100 * cm.dist).toFixed(1)} % outside`;
      b += K.text(x0 + pw + 12, ym - 3, `${cm.member} ${cm.kind}`, { size: 10, fill: K.INK }) + K.text(x0 + pw + 12, ym + 10, `${cm.f.toFixed(1)} Hz, ${where}`, { size: 10 });
    }
  });
  const fy = yb + 56;
  b += K.text(16, fy, `Rayleigh estimates (Blevins 1979), sections as re-sized (F11). Lift rotors stop in cruise and spin down through every lower frequency. Source: structures.json (${S.version}), §6.`, { size: 11 });
  return svgDoc(W, H, 'Mode placement against rotor 1P / 2P per placement (E11)', 'Rotor-carrying member modes and wing modes against the hover-to-maximum rpm bands, the transition / cruise trim rpm and the controller bandwidth.', b);
}

function figHinge(S) {
  const K = figKit(), ids = FIG_IDS(S.decision), FLD = S.flownLoads.designs;
  const W = 1040, x0 = 150, pw = 560, top = 132, rh = 40, xMax = 8;
  const H = top + ids.length * rh + 112;
  const sx = (v) => x0 + (Math.max(0, Math.min(xMax, v)) / xMax) * pw;
  const fos = S.method?.factors?.fos ?? 1.5;
  let b = '';
  // legend
  let lx = 16, ly = 62;
  b += K.dot(lx + 6, ly - 4, K.BLUE) + K.text(lx + 16, ly, '99.9th pct without group S (information, per pod)', { fill: K.INK }); lx += 330;
  b += K.line(lx, ly - 4, lx + 22, ly - 4, { stroke: K.BLUE, width: 2 }) + K.text(lx + 28, ly, 'median → max (without S)', { fill: K.INK }); lx += 190;
  b += K.dot(lx + 6, ly - 4, K.ORANGE, { shape: 'diamond' }) + K.text(lx + 16, ly, '99.9th pct, all flown runs (deciding)', { fill: K.INK }); lx += 250;
  b += K.dot(lx + 6, ly - 4, K.GREY, { hollow: true, r: 3.5 }) + K.text(lx + 16, ly, 'pre-campaign calm flight', { fill: K.INK });
  ly = 84; lx = 16;
  b += K.line(lx, ly - 10, lx, ly + 2, { stroke: K.CRIT, width: 2 }) + K.text(lx + 6, ly, `hinge-referred torque ÷ ${fos} (rated × η 0.9 ÷ FoS)`, { fill: K.INK }); lx += 300;
  b += K.line(lx, ly - 10, lx, ly + 2, { stroke: K.CRIT, width: 1.5, dash: '4 3' }) + K.text(lx + 6, ly, `rated torque ÷ ${fos}`, { fill: K.INK }); lx += 150;
  b += K.line(lx, ly - 10, lx, ly + 2, { stroke: K.INK2, width: 2 }) + K.text(lx + 6, ly, 'analytic resolved hinge moment (comparison)', { fill: K.INK });
  // [fixed data] values beyond the axis only where a deciding value is off scale; where the two bases agree (PLAN D5 items
  // 1–2) the blue dot (without S) sits inside the orange diamond (deciding)
  const anyOff = ids.some((id) => S.decision[id].servos.some((q) => q.simPeakNm > xMax));
  b += K.text(16, 106, `A marker right of a red line needs a bigger servo on that torque (SKY3-003, FoS 1.5). ${anyOff ? 'Deciding values beyond the axis are printed at the right edge with the run that sets them.' : 'A blue dot inside an orange diamond: both bases give the same value.'}`, { size: 11 });
  const ticks = niceTicks(0, xMax, 8), yb = top + ids.length * rh;
  for (const t of ticks) b += K.line(sx(t), top, sx(t), yb, {}) + K.text(sx(t), yb + 16, K.fmt(t, 0), { anchor: 'middle', size: 11 });
  b += K.line(x0, yb, x0 + pw, yb, { stroke: K.AXIS }) + K.text(x0 + pw / 2, yb + 34, 'per-run peak hinge moment at the servo, N·m (the shared servo of collective-shaft: sum over both pods)', { anchor: 'middle', size: 11 });
  b += K.text(x0 + pw + 14, top - 10, 'rated torque needed (deciding) / bigger servo', { size: 11, fill: K.INK, weight: 600 });
  ids.forEach((id, i) => {
    const y = top + i * rh, ym = y + rh / 2, d = S.designs[id].result, dec = S.decision[id], fl = FLD[id];
    if (i % 2 === 0) b += K.rect(12, y, W - 24, rh, '#f7f7f7');
    b += K.text(16, ym + 4, id, { size: 12, fill: K.INK, weight: id === 'ref' ? 600 : 400 });
    const sv = dec.servos, s0 = sv[0];
    // torque lines of this row's servo (a shared servo has its own)
    const tH = s0.stallNm / fos, tR = s0.ratedNm / fos;
    b += K.line(sx(tH), y + 3, sx(tH), y + rh - 3, { stroke: K.CRIT, width: 2 }) + K.line(sx(tR), y + 3, sx(tR), y + rh - 3, { stroke: K.CRIT, width: 1.5, dash: '4 3' });
    b += K.line(sx(s0.analyticNm), y + 8, sx(s0.analyticNm), y + rh - 8, { stroke: K.INK2, width: 2 });
    const off = [];
    sv.forEach((q, k) => {
      const yy = ym + (sv.length > 1 ? (k === 0 ? -7 : 7) : 0);
      const h = fl?.hinge?.find((x) => x.servo === q.servo);
      if (h?.info?.medianNm != null && h?.info?.maxNm != null) b += K.line(sx(h.info.medianNm), yy, sx(h.info.maxNm), yy, { stroke: K.BLUE, width: 2, cap: 'round' });
      if (q.preCampaignSimNm != null) b += K.dot(sx(q.preCampaignSimNm), yy, K.GREY, { hollow: true, r: 3.5 });
      // the deciding diamond is drawn first and larger, so an equal value without S shows as a dot inside it
      if (q.simPeakNm != null) {
        if (q.simPeakNm <= xMax) b += K.dot(sx(q.simPeakNm), yy, K.ORANGE, { shape: 'diamond', r: 5 });
        else { b += `<path d="M${K.r2(x0 + pw - 2)} ${K.r2(yy - 5)}L${K.r2(x0 + pw + 6)} ${K.r2(yy)}L${K.r2(x0 + pw - 2)} ${K.r2(yy + 5)}Z" fill="${K.ORANGE}"/>`; off.push(q.simPeakNm); }
      }
      if (q.simPeakInfoNm != null) b += K.dot(sx(q.simPeakInfoNm), yy, K.BLUE, { r: 3 });
      if (sv.length > 1) b += K.text(x0 - 6, yy + 3, q.servo.endsWith('-L') ? 'L' : 'R', { size: 9, anchor: 'end' });
    });
    const top1 = (fl?.hinge || []).map((h) => h.deciding.drivers[0]).filter(Boolean).reduce((a, q) => (!a || q.peakNm > a.peakNm ? q : a), null);
    const bs = (bb, k) => (sv.some((q) => q.biggerServo?.[bb]?.[k]) ? 'yes' : 'no');
    const sameB = sv.every((q) => q.simPeakNm != null && q.simPeakInfoNm != null && Math.abs(q.simPeakNm - q.simPeakInfoNm) <= 0.005 * q.simPeakInfoNm);
    const sTxt = top1 && top1.group === 'S' ? ` (set by S: ${top1.scenario})` : '';
    const need = Math.max(...sv.map((q) => q.ratedNeededSim).filter(Number.isFinite));
    const sameAns = sv.every((q) => ['hingeReferred', 'rated'].every((k) => q.biggerServo?.deciding?.[k] === q.biggerServo?.info?.[k]));
    const offTxt = off.length ? `${off.map((v) => K.fmt(v, v >= 100 ? 0 : 1)).join(' / ')} N·m beyond the axis${sTxt}` : `${K.fmt(need, 2)} N·m rated (fitted ${K.fmt(s0.ratedNm, 2)})${sameB ? '' : sTxt}`;
    b += K.text(x0 + pw + 14, ym - 3, offTxt, { size: 10, fill: K.INK });
    b += K.text(x0 + pw + 14, ym + 10, `bigger servo: hinge-ref. ${bs('deciding', 'hingeReferred')}, rated ${bs('deciding', 'rated')}${sameAns ? (sameB ? '; = without S' : '') : `; without S ${bs('info', 'hingeReferred')}, ${bs('info', 'rated')}`}`, { size: 10 });
  });
  const fy = yb + 58;
  b += K.text(16, fy, `PLAN §5.1 LC6, D4 items 10–11: deciding = all flown runs (group S kept); without S = post-hoc information. Rated ${S.decision.ref.servos[0].ratedNm} N·m per pod (hinge-referred ${K.fmt(S.decision.ref.servos[0].stallNm, 2)}); the shared servo ${K.fmt(S.decision['collective-shaft']?.servos[0]?.ratedNm, 2)} (${K.fmt(S.decision['collective-shaft']?.servos[0]?.stallNm, 2)}).`, { size: 11 });
  b += K.text(16, fy + 16, `Sim loads of a rigid assembly, not hardware loads.${S.hingeBasis?.fixedData ? ' Campaign after the E10 swirl fix (PLAN D5 item 1).' : ''} Source: structures.json (${S.version}) and results/flown-loads.md §1.`, { size: 11 });
  return svgDoc(W, H, 'Flown tilt-servo hinge moments per placement (LC6, SKY3-003)', 'The flown 99.9th-percentile hinge moment on both D4 item 11 bases against the servo torque with FoS 1.5, hinge-referred and rated.', b);
}

function figRubric(M) {
  const K = figKit(), ids = FIG_IDS(M.designs).filter((id) => id !== 'ref');
  const W = 820, x0 = 150, pw = 450, top = 104, rh = 32, H = top + ids.length * rh + 104;
  const thr = 5;
  const vals = ids.flatMap((id) => [M.designs[id].delta, M.designs[id].sensitivity.minDelta, M.designs[id].sensitivity.maxDelta]).concat([-thr - 1, thr + 1]);
  let lo = Math.min(...vals), hi = Math.max(...vals); const ticks = niceTicks(lo - 1, hi + 1, 6); lo = ticks[0]; hi = ticks[ticks.length - 1];
  const sx = (v) => x0 + ((v - lo) / (hi - lo)) * pw, yb = top + ids.length * rh;
  let b = '';
  let lx = 16; const ly = 64;
  b += K.line(lx, ly - 4, lx + 26, ly - 4, { stroke: K.BLUE, width: 2 }) + K.dot(lx + 13, ly - 4, K.BLUE) + K.text(lx + 32, ly, `Δ total to the reference (nominal weights) and range over the ${M.perturbations.length} weight perturbations`, { fill: K.INK }); lx += 32 + 520;
  b += K.rect(lx, ly - 10, 22, 10, K.NEUTRAL, { stroke: K.AXIS }) + K.text(lx + 28, ly, `|Δ| < ${thr}: tie`, { fill: K.INK });
  b += K.text(16, 84, `Rule (§5.6, §4.4): better / worse needs |Δ| ≥ ${thr} points and the same sign of Δ under every perturbation (each weight × 1.5 and × 0.5, renormalised).`, { size: 11 });
  b += K.rect(sx(-thr), top, sx(thr) - sx(-thr), ids.length * rh, K.NEUTRAL);
  for (const t of ticks) b += K.line(sx(t), top, sx(t), yb, {}) + K.text(sx(t), yb + 16, K.sgn(t, 0).replace('±', ''), { anchor: 'middle', size: 11 });
  b += K.line(sx(0), top - 4, sx(0), yb, { stroke: K.INK, width: 1 }) + K.text(sx(0), top - 8, 'reference = 50', { anchor: 'middle', size: 10, fill: K.INK });
  b += K.line(x0, yb, x0 + pw, yb, { stroke: K.AXIS }) + K.text(x0 + pw / 2, yb + 34, 'Δ rubric points against the reference', { anchor: 'middle', size: 11 });
  b += K.text(x0 + pw + 14, top - 8, 'total', { size: 11, fill: K.INK, weight: 600 }) + K.text(x0 + pw + 56, top - 8, 'Δ range', { size: 11, fill: K.INK, weight: 600 }) + K.text(x0 + pw + 150, top - 8, 'verdict', { size: 11, fill: K.INK, weight: 600 });
  ids.forEach((id, i) => {
    const y = top + i * rh + rh / 2, d = M.designs[id], s = d.sensitivity;
    b += K.text(16, y + 4, id, { size: 12, fill: K.INK });
    b += K.line(sx(s.minDelta), y, sx(s.maxDelta), y, { stroke: K.BLUE, width: 2, cap: 'round' }) + K.line(sx(s.minDelta), y - 5, sx(s.minDelta), y + 5, { stroke: K.BLUE, width: 2 }) + K.line(sx(s.maxDelta), y - 5, sx(s.maxDelta), y + 5, { stroke: K.BLUE, width: 2 });
    b += K.dot(sx(d.delta), y, K.BLUE);
    b += K.text(x0 + pw + 14, y + 4, d.total.toFixed(1), { size: 11, fill: K.INK }) + K.text(x0 + pw + 56, y + 4, `${K.sgn(s.minDelta)} … ${K.sgn(s.maxDelta)}`, { size: 11, fill: K.INK }) + K.text(x0 + pw + 150, y + 4, s.verdict, { size: 11, fill: K.INK, weight: s.verdict === 'tie' ? 400 : 600 });
  });
  const fy = yb + 56;
  b += K.text(16, fy, 'Scores from fixed linear anchors on proxies generated by the same rules for every design (builder geometry, E11 part graph / BOM).', { size: 11 }) + K.text(16, fy + 16, 'Source: manufacturability.json; per-criterion scores in manufacturing-criteria.svg.', { size: 11 });
  return svgDoc(W, H, 'Manufacturability rubric per placement', 'Fixed 11-criterion rubric (PLAN §5.6), reference = 50: nominal Δ and its range under the one-at-a-time weight perturbations.', b);
}

function figCriteria(M) {
  const K = figKit(), ids = FIG_IDS(M.designs), crits = M.rubric;
  const W = 1000, x0 = 136, top = 128, rh = 26, cw = (W - x0 - 90) / crits.length, H = top + ids.length * rh + 74;
  // diverging: blue = better than the reference, red = worse, neutral grey at the reference score 5
  const POS = ['#cce3fd', '#84b9f3', '#257de0', '#1757ac'], NEG = ['#fbd5d5', '#f3a0a0', '#ec4647', '#b52a2b'];
  const fill = (dv) => { const a = Math.abs(dv); if (a < 0.25) return [K.NEUTRAL, K.INK]; const k = a < 1.5 ? 0 : a < 3 ? 1 : a < 4.5 ? 2 : 3; return [(dv > 0 ? POS : NEG)[k], k >= 2 ? '#ffffff' : K.INK]; };
  let b = '';
  let lx = 16; const ly = 64;
  const steps = [[-5, '≤ −4.5'], [-3.5, '−4.5 … −3'], [-2, '−3 … −1.5'], [-1, '−1.5 … −0.25'], [0, 'reference ±0.25'], [1, '+0.25 … +1.5'], [2, '+1.5 … +3'], [3.5, '+3 … +4.5'], [5, '≥ +4.5']];
  b += K.text(lx, ly, 'score − 5:', { fill: K.INK }); lx += 70;
  for (const [v, lab] of steps) { const [c] = fill(v); b += K.rect(lx, ly - 10, 14, 12, c, { stroke: c === K.NEUTRAL ? K.AXIS : null }) + K.text(lx + 18, ly, lab, { size: 10 }); lx += 18 + lab.length * 5.6 + 10; }
  b += K.text(16, 86, 'Each criterion 0–10 with the reference = 5 (fixed linear anchors); cell text = score. Total = Σ weight × score / 10. Blue: better than the reference; red: worse.', { size: 11 });
  crits.forEach((q, j) => {
    const cx = x0 + j * cw + cw / 2;
    const lab = { uniqueParts: 'Unique', sharedShare: 'Mirrored', joints: 'Joints', tiltMech: 'Tilt mech.', wiringM: 'Wiring', precision: 'Precision', assemblyS: 'Assembly', transport: 'Transport', crash: 'Crash', repair: 'Repair', costEur: 'Cost' }[q.key] || q.label;
    b += K.text(cx, top - 22, `${q.k} ${lab}`, { size: 10, anchor: 'middle', fill: K.INK });
    b += K.text(cx, top - 9, `w ${q.weight}`, { size: 10, anchor: 'middle' });
  });
  b += K.text(x0 + crits.length * cw + 45, top - 9, 'total', { size: 11, anchor: 'middle', fill: K.INK, weight: 600 });
  ids.forEach((id, i) => {
    const y = top + i * rh, d = M.designs[id];
    b += K.text(16, y + rh / 2 + 4, id, { size: 12, fill: K.INK, weight: id === 'ref' ? 600 : 400 });
    crits.forEach((q, j) => {
      const v = d.scores[q.key], [c, tc] = fill(v - 5);
      b += K.rect(x0 + j * cw + 1, y + 1, cw - 2, rh - 2, c, { rx: 3 }) + K.text(x0 + j * cw + cw / 2, y + rh / 2 + 4, v.toFixed(v % 1 ? 2 : 0), { size: 10, anchor: 'middle', fill: tc });
    });
    const verdict = id === 'ref' ? '' : d.sensitivity?.verdict === 'tie' ? '' : ` ${d.sensitivity.verdict}`;
    b += K.text(x0 + crits.length * cw + 45, y + rh / 2 + 4, `${d.total.toFixed(1)}${verdict}`, { size: 11, anchor: 'middle', fill: K.INK, weight: verdict ? 600 : 400 });
  });
  b += K.text(16, top + ids.length * rh + 30, 'Proxies and anchors: manufacturability.md §2 and structures.md §11. Source: manufacturability.json.', { size: 11 });
  return svgDoc(W, H, 'Manufacturability criterion scores per placement', 'Where each design gains or loses against the reference on the 11 fixed criteria (PLAN §5.6).', b);
}
