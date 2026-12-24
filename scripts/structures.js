// E11 PRELIMINARY STRUCTURES + MANUFACTURABILITY RUBRIC of the tilt-2p2 motor-placement study (PLAN.md §5).
// PRELIMINARY SIZING, NOT STRUCTURAL SUBSTANTIATION (audit F27).
//
//   node scripts/structures.js [--ids a,b] [--flights] [--flights-file F] [--campaign F] [--no-fixed-point] [--no-write]
//
// For every placement design (11 primary + the sensitivities) it computes the simulator inputs (static thrust at
// 15 °C / full SOC, hover / max rpm, cruise strip loads, V_max), runs src/analysis/structures.js (load cases LC1–LC6,
// margins, deflections, modes vs 1P / 2P and the controller bandwidth, the fixed whirl screen, tilt-hinge moments,
// re-sizing → structure.wingFactor, tube walls, harness routing → harness mass), the one-at-a-time perturbations
// (±20 % per material class, ±50 % servo stiffness, ±50 % D-box GJ), the BOM / part graph and the fixed rubric with
// its 22 weight perturbations, and a fixed-point check with the proposed hooks applied.
// Hinge moments (LC6, sim side): --campaign F reads every run with servoLoads from a campaign results JSON (the
// 99.9th percentile over all flown runs, PLAN §5.1); otherwise one calm transition-test flight per primary design
// (--flights re-flies them; by default the flights stored in the previous structures.json are reused).
// Writes docs/placement-study/structures.json and structures.md. Cost ≈ 1 s per design + ≈ 20 s per flight.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { PLACEMENTS, PLACEMENT_IDS, PLACEMENT_SENSITIVITY_IDS, PLACEMENT_REF } from '../src/vehicle/placements.js';
import { runMission } from '../src/sim/simulator.js';
import {
  STRUCTURES_LABEL, STRUCTURES_VERSION, MATERIALS, MATERIAL_CLASSES, FACTORS, LOADS, ASSUMPTIONS, MUST_MEASURE, RUBRIC, PRICES, ASSEMBLY_TIMES,
  structuresInputs, analyzeStructures, harnessHook, buildBOM, rubricProxies, scoreRubric, rubricWeightSensitivity, landingFactor,
} from '../src/analysis/structures.js';
import { provenance, provenanceLine } from './validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const OUT_DIR = path.join(ROOT, 'docs/placement-study');
const OUT_JSON = path.join(OUT_DIR, 'structures.json');
const OUT_MD = path.join(OUT_DIR, 'structures.md');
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

// ---------------------------------------------------------------------------------------------- models and inputs
const models = {}, inputs = {};
for (const id of IDS) {
  models[id] = buildVehicle(getPreset(`tilt-2p2@${id}`));
  inputs[id] = structuresInputs(models[id]);
}
log(`inputs for ${IDS.length} designs`);

// ---------------------------------------------------------------------------------------------- hinge moments (sim side)
let hingeSource, hingeFlights = {};
const hingeSim = {};
function flyHinge(id) {
  const m = buildVehicle(getPreset(`tilt-2p2@${id}`));
  const ts = Date.now();
  const { summary } = runMission(m, { env: { tempC: 15, wind: { meanSpeed: 0, meanDirDeg: 0, turbulence: 'none', gusts: [] } }, missionType: 'transition-test', maxTime: 300 });
  return { wallS: (Date.now() - ts) / 1000, simTime: summary.simTime, finished: summary.finished, crashed: summary.crashed, status: summary.resultStatus?.status ?? null, servoLoads: summary.servoLoads || [] };
}
if (arg('--campaign')) {
  // every object carrying servoLoads and a design id ('tilt-2p2@<id>' or a placement id)
  const j = JSON.parse(fs.readFileSync(arg('--campaign'), 'utf8'));
  const walk = (o) => {
    if (!o || typeof o !== 'object') return;
    if (Array.isArray(o.servoLoads)) {
      const d = String(o.design ?? o.preset ?? o.id ?? '');
      const id = d.includes('@') ? d.split('@')[1] : d === 'tilt-2p2' ? 'ref' : d;
      if (IDS.includes(id)) for (const s of o.servoLoads) (hingeSim[id] ||= []).push({ name: s.name, peakHingeNm: s.peakHingeNm, stallNm: s.stallNm });
    }
    for (const v of Array.isArray(o) ? o : Object.values(o)) if (v && typeof v === 'object') walk(v);
  };
  walk(j);
  hingeSource = `campaign file ${path.relative(ROOT, arg('--campaign'))}: 99.9th percentile of the per-run peak hinge moment over all flown runs`;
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

// ---------------------------------------------------------------------------------------------- analysis
// a sensitivity design without its own flights uses its primary design's sim hinge moments
const hs = (id) => hingeSim[id] || hingeSim[PLACEMENTS[id]?.of] || [];
const res = {};
res.ref = analyzeStructures(models.ref, inputs.ref, { hingeSim: hs('ref') });
for (const id of IDS) if (id !== 'ref') res[id] = analyzeStructures(models[id], inputs[id], { ref: res.ref, hingeSim: hs(id) });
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
});
const pert = {};
for (const pt of PERTS) {
  pert[pt.key] = {};
  const refP = analyzeStructures(models.ref, inputs.ref, { ref: res.ref, fixed: res.ref, perturb: pt.perturb, hingeSim: hs('ref') });
  pert[pt.key].ref = metricsOf(refP);
  for (const id of IDS) if (id !== 'ref') pert[pt.key][id] = metricsOf(analyzeStructures(models[id], inputs[id], { ref: res.ref, fixed: res[id], perturb: pt.perturb, hingeSim: hs(id) }));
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
    const tie = Math.abs(rel) < 0.02;
    const robust = !tie && PERTS.every((pt) => { const a = pert[pt.key][id][k], b = pert[pt.key].ref[k]; return a != null && b != null && Math.sign(a - b) === Math.sign(d0); });
    ordering[id][k] = { delta: d0, rel, verdict: tie ? 'tie (< 2 %)' : `${d0 > 0 ? 'higher' : 'lower'}${robust ? ' (robust)' : ' (not robust)'}` };
  }
  // flags: robust only if they trigger at both ends of every perturbation; a flag absent nominally is reported if any
  // perturbation triggers it
  ordering[id].flags = {};
  for (const k of ['resonance', 'whirl', 'coupling', 'twistFlag']) {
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

// ---------------------------------------------------------------------------------------------- JSON
const prov = provenance({ structuresVersion: STRUCTURES_VERSION, designs: IDS, hingeSource }, { entries: ['scripts/structures.js'] });
const slim = (r) => ({ ...r, wing: { ...r.wing, stations: r.wing.stations.filter((_, i) => i % 5 === 0 || i === r.wing.stations.length - 1) } });
const out = {
  label: STRUCTURES_LABEL, version: STRUCTURES_VERSION, generated: new Date().toISOString(), provenance: prov,
  method: { materials: MATERIALS, factors: FACTORS, loads: { ...LOADS, nL: landingFactor() }, assumptions: ASSUMPTIONS, rubric: RUBRIC, prices: PRICES, assemblyTimes: ASSEMBLY_TIMES, mustMeasure: MUST_MEASURE },
  hingeSource, hingeFlights, hooks, fixedPoint,
  designs: Object.fromEntries(IDS.map((id) => [id, { inputs: inputs[id], result: slim(res[id]), bom: boms[id].items, proxies: proxies[id], rubric: scored[id] }])),
  perturbations: { list: PERTS.map(({ key, group, perturb }) => ({ key, group, perturb })), metrics: pert, ordering },
  rubricWeightSensitivity: wsens,
};
if (!has('--no-write')) {
  fs.mkdirSync(OUT_DIR, { recursive: true });
  fs.writeFileSync(OUT_JSON, JSON.stringify(out, (k, v) => (typeof v === 'number' ? (Number.isInteger(v) ? v : +v.toPrecision(6)) : v), 1));
  fs.writeFileSync(OUT_MD, renderMarkdown());
  log(`wrote ${path.relative(ROOT, OUT_JSON)} and ${path.relative(ROOT, OUT_MD)}`);
}

// ---------------------------------------------------------------------------------------------- markdown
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
  L.push('# Placement study: E11 preliminary structures and manufacturability rubric', '');
  L.push(`> **${STRUCTURES_LABEL}.** Beam / thin-wall screening of the builder geometry with fixed materials and assumptions (PLAN.md §5). No number below clears the aircraft; §1 lists what must be measured and tested first.`, '');
  L.push(`Generated by \`node scripts/structures.js\` (${new Date().toISOString().slice(0, 10)}, ${((Date.now() - t0) / 1000).toFixed(0)} s). ${provenanceLine(prov)}`, '');
  L.push(`Designs: the 11 primary designs of PLAN §2.2 and the trim / E11 sensitivities (${PLACEMENT_SENSITIVITY_IDS.filter((x) => IDS.includes(x)).map((x) => `\`${x}\``).join(', ')}). Every design is the registry design (\`getPreset('tilt-2p2@<id>')\`, current best-estimate parameter set, frozen R-CG / R-TAIL, F7 clip). Machine-readable results: \`docs/placement-study/structures.json\`.`, '');

  // ---------------------------------------------------------------- 0 summary
  L.push('## 0. Summary', '');
  const flagged = (k) => PRIMARY.filter((id) => res[id].summary[k] > 0).map(name).join(', ') || 'none';
  L.push(`- **Values to freeze into the registry** (§2): ${PRIMARY.filter((id) => id !== 'ref').map((id) => `${name(id)} wingFactor ${f(hooks[id].wingFactor, 3)}, harness ${hooks[id].harnessKg ? `${sgn(hooks[id].harnessKg, 3)} kg @ x ${f(hooks[id].harnessX)}` : '0'}`).join('; ')}.`);
  L.push(`- **As-built governing case (reference):** ${R.summary.governing}, ${R.summary.governingLabel} (${R.summary.governingLC}), MoS ${sgn(R.summary.minMoSBuilt)} on the Ø25 × 23 mm pultruded boom with the 1.15 fitting factor at the clamp. The same 100 N + 50 N hand load sets the front-boom wall of every boom-mounted tractor design (re-sized to ${f(1000 * R.pieces.find((q) => q.id.startsWith('boom-R (front)'))?.wallSized, 1)} mm); the wing spar of every twin-boom design is set by LC2 (n = ${f(R.conditions.n2)} from the Pratt gust at V_D = ${f(R.conditions.VD, 1)} m/s).`);
  L.push(`- **Fails as built** (members with MoS < 0 before re-sizing, left and right counted separately; "marginal" = within 2 % of zero, i.e. the as-built wing, which is the reference-sized spar with zero margin by construction, under a slightly heavier design; all are removed by the F11 re-sizing): ${PRIMARY.map((id) => `${name(id)} ${fails(res[id].summary)}`).join(', ')}.`);
  L.push(`- **Whirl-flutter flags** (structure only, V_wf < 1.5 V_D or < 0.75 V_wf,ref): ${flagged('whirlFlags')}. **Resonance flags** (±15 % of 1P / 2P): ${flagged('resonanceFlags')}. **Control-coupling flags:** ${flagged('couplingFlags')}. **Deflection / twist flags:** ${flagged('deflectionFlags')}.`);
  if (res['collective-shaft']?.shaft) { const s = res['collective-shaft'].shaft; L.push(`- **Cross-shaft wind-up (#10, E5 check): ${s.windupOk ? 'pass' : 'FAIL'}.** The E5 shaft (Ø${f(1000 * s.D, 0)} × ${f(1000 * s.wall, 1)} mm) twists ${f(s.built.windupDeg)}° differentially under the opposite gyroscopic hinge moments of the two counter-rotating pods (limit ${ASSUMPTIONS.windupMaxDeg}°). The smallest roll-wrapped shaft that passes is Ø${f(1000 * s.sizedD, 0)} × ${f(1000 * s.sizedWall, 1)} mm (${sgn(s.dMassKg, 3)} kg); ${s.fairingNote || 'the fairing encloses it'}. Lead decision (§2).`); }
  L.push(`- **Tilt-servo hinge moments (SKY3-003, FoS 1.5):** sim side ${hingeSource.startsWith('PRELIMINARY') ? '(one calm transition per design)' : ''} minimum MoS ${f(Math.min(...PRIMARY.flatMap((id) => res[id].hinge.map((h) => h.simMoS ?? Infinity))))}; the plan's analytic sum (with the 90°/s tilt-rate gyroscopic term) gives MoS ${f(Math.min(...PRIMARY.flatMap((id) => res[id].hinge.map((h) => h.analyticPlanMoS))))}, the physically resolved hinge component ${f(Math.min(...PRIMARY.flatMap((id) => res[id].hinge.map((h) => h.analyticMoS))))} (§8).`);
  const rb = PRIMARY.filter((id) => id !== 'ref').map((id) => `${name(id)} ${f(scored[id].total, 1)} (${wsens.byDesign[id].verdict})`).join(', ');
  L.push(`- **Manufacturability rubric** (reference = 50; a difference needs ≥ 5 points and an ordering that survives all 22 weight perturbations): ${rb}.`, '');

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
    ['LC6', 'tilt hinge', `sim: per-run peak tilt-servo hinge moment (${hingeSource.startsWith('PRELIMINARY') ? 'one calm transition per design' : '99.9th percentile over the campaign'}); analytic: pod weight × n2 × pivot offset + H-force (${LOADS.hForceFrac} T_max) × offset + gyroscopic I_p Ω_max q + prop normal force (C_Nα ${LOADS.propCNalpha}/rad, α ${LOADS.cruiseAlphaDeg}°, V_C) × offset; checked against the servo rated torque with FoS 1.5 (SKY3-003)`],
  ]));
  L.push('');
  L.push(table(['design', 'MTOW kg', 'W/S Pa', 'a /rad', 'V_max m/s', 'V_D m/s', 'n gust V_C', 'n gust V_D', '**n (LC2)**', 'n (LC1) = T/W full SOC', 'n_L'],
    IDS.map((id) => { const c = res[id].conditions; return [name(id), f(models[id].mass, 3), f(c.WS, 1), f(c.aWing), f(c.vMaxLevel, 1), f(c.VD, 1), f(c.nGustC), f(c.nGustD), `**${f(c.n2)}**`, f(c.n1), f(c.nL)]; })));
  L.push('');

  // ---------------------------------------------------------------- 4 per-design table
  L.push('## 4. Per-design structural table', '');
  L.push('"As built" = builder sections (Ø25 × 23 mm tubes; the wing with the reference-sized spar and joints). "Sized" = after the F11 re-sizing (spar caps, web, D-box skin and joints to MoS ≥ 0; tube walls in 0.5 mm steps). Frequencies are of the sized structure (as built in brackets). Deflection ratio = max of (tip deflection / 1 % of length) and (tip deflection / 25 % of the prop-to-structure clearance) under LC1; ≤ 1 passes.', '');
  L.push(table(['design', 'governing (as built)', 'MoS as built', 'fails', 'MoS sized', 'defl. ratio', 'disc misalign °', 'wing tip twist LC1 °', 'tilt arm f1 Hz', 'tilt 1P / 2P band Hz', 'wing f bend / tors Hz', 'V_wf m/s (1.5 V_D)', 'hinge Nm sim / analytic (stall)', 'added mass kg (wing / tubes)'],
    IDS.map((id) => {
      const r = res[id], s = r.summary;
      const ti = models[id].rotors.findIndex((q) => q.tiltServo >= 0);
      const b = ti >= 0 ? [inputs[id].rpmHover[ti] / 60, inputs[id].rpmMax[ti] / 60] : null;
      const h = r.hinge[0];
      return [name(id), `${s.governing}, ${s.governingLC}`, sgn(s.minMoSBuilt), fails(s), sgn(s.minMoSSized), f(s.maxDeflRatio), f(s.maxMisalignDeg), `${f(s.tipTwistLC1Deg)}${s.twistFlag ? ' **flag**' : ''}`, `${f(s.frontF1, 1)} (${f(s.frontF1Built, 1)})`, b ? `${f(b[0], 0)}–${f(b[1], 0)} / ${f(2 * b[0], 0)}–${f(2 * b[1], 0)}` : '—', `${f(r.wing.fBend, 1)} / ${f(r.wing.fTors, 1)}`, `${f(s.VwfMin, 0)} (${f(1.5 * r.conditions.VD, 0)})${s.whirlFlags ? ' **flag**' : ''}`, h ? `${f(h.simPeakNm)} / ${f(h.analyticServoNm)} (${f(h.stallNm)})` : '—', `${sgn(s.dWingKg, 3)} / ${sgn(s.dTubeKg, 3)}${r.shaft ? ` (+ shaft ${sgn(r.shaft.dMassKg, 3)})` : ''}`];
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
  L.push(`Rayleigh first bending (static deflection under the members' own weights as the shape) and first torsion (twist under the polar inertias) of every rotor-carrying member, clamped at its clamp, and of the wing (symmetric, cantilever from the centreline, caps-only EI, D-box GJ). Resonance flag: a mode within ±${100 * ASSUMPTIONS.resonanceBand} % of 1P or 2P anywhere between the hover and the maximum rpm at 15 °C (2-blade props). Control coupling: f < ${ASSUMPTIONS.couplingWarn} f_ctrl warning, < ${ASSUMPTIONS.couplingCrit} f_ctrl critical, f_ctrl = max rate-loop bandwidth ${f(R.conditions.ctrlBW, 0)} rad/s / 2π = ${f(R.conditions.fCtrl)} Hz (shared gains, every design).`, '');
  L.push(table(['design', 'modes (Hz): member bending / torsion', 'wing bending / torsion', 'flags'],
    IDS.map((id) => { const ms = res[id].modes; const mem = [...new Set(ms.filter((q) => q.member !== 'wing').map((q) => q.member))].map((mm) => `${mm}: ${f(ms.find((q) => q.member === mm && q.kind === 'bending')?.f, 1)} / ${f(ms.find((q) => q.member === mm && q.kind === 'torsion')?.f, 1)}`).join('; '); const fl = ms.filter((q) => q.resonance || q.coupling).map((q) => `${q.member} ${q.kind} ${f(q.f, 1)} Hz: ${[...(q.resonance || []), q.coupling ? `coupling ${q.coupling}` : null].filter(Boolean).join(', ')}`).join('; '); return [name(id), mem, `${f(res[id].wing.fBend, 1)} / ${f(res[id].wing.fTors, 1)}`, fl || '—']; })));
  L.push('');

  // ---------------------------------------------------------------- 7 whirl
  L.push('## 7. Whirl-flutter screen (fixed formula, PLAN §5.3)', '');
  L.push(`q_wf = g_s K / (C A R), V_wf = √(2 q_wf / ρ), g_s ${ASSUMPTIONS.whirl.gs}, C ${ASSUMPTIONS.whirl.C}, ρ ${ASSUMPTIONS.whirl.rho} kg/m³. K = structural members in series from the hub to the airframe: the arm cantilever EI/L (sized wall), the tilt post (Al 25 × 25 × 2 mm, EI/h), the wing D-box torsion over the span for wing-mounted pods, the cross-shaft torsion for #10. **Flags:** V_wf < 1.5 V_D, or V_wf < 0.75 V_wf,ref (ref ${f(R.summary.VwfMin, 1)} m/s). An order-of-magnitude comparative screen, not a whirl-flutter analysis.`, '');
  const wRows = IDS.flatMap((id) => res[id].whirl.filter((w) => !w.rotor.endsWith('-L')).map((w) => [name(id), w.rotor, f(w.kArm, 0), f(w.kPost, 0), f(w.kWing, 0), f(w.kShaft, 0), f(w.K, 0), `**${f(w.Vwf, 1)}**`, f(1.5 * w.VD, 1), f(w.Vwf / R.summary.VwfMin, 2), w.Vwf < 1.5 * w.VD || w.Vwf < 0.75 * R.summary.VwfMin ? '**flag**' : '—', f(w.VwfWingAll, 1), f(w.VwfServo, 1)]));
  L.push(table(['design', 'rotor', 'K arm', 'K post', 'K wing', 'K shaft', 'K N·m/rad', 'V_wf m/s', '1.5 V_D', '÷ ref', 'flag', 'V_wf, wing torsion for every pod (sens.)', 'V_wf with servo in series'], wRows));
  L.push('');
  const sv = (k) => Math.min(...PRIMARY.map((id) => pert[`servo K ×${k}`][id].VwfServo ?? Infinity));
  L.push(`**Common caveat, every design (not used to rank):** with the tilt-servo + hinge holding stiffness in series (pre-registered ${ASSUMPTIONS.servoK} N·m/rad) every design falls to ${f(Math.min(...PRIMARY.map((id) => Math.min(...res[id].whirl.map((w) => w.VwfServo)))), 1)}–${f(Math.max(...PRIMARY.map((id) => Math.max(...res[id].whirl.map((w) => w.VwfServo)))), 1)} m/s (${f(sv(0.5), 1)} m/s at −50 %, ${f(sv(1.5), 1)} m/s at +50 %), far below 1.5 V_D: the servo dominates K. **The tilt-servo holding stiffness must be measured on the bench** before high-speed flight. The "wing torsion for every pod" column is an additional sensitivity (not in the fixed formula): it puts the wing D-box torsion in series for boom-mounted pods too, to show whether a #1 flag depends on leaving it out for the boom designs.`, '');

  // ---------------------------------------------------------------- 8 hinges
  L.push('## 8. Tilt hinges (LC6) and SKY3-003', '');
  L.push(`Sim side: ${hingeSource}. Analytic: weight = m_pod n2 g e; H = ${LOADS.hForceFrac} T_max e; gyro (plan) = I_p Ω_max (90°/s + 2 rad/s); gyro (hinge) = I_p Ω_max × 2 rad/s, the only part about the hinge axis (the tilt-rate precession acts about the pod's roll axis and loads the post and boom in torsion); aero = q_C A C_Nα α e. For the shared servo (#10) the common-mode terms of the two pods add and the body-rate gyro terms of the counter-rotating pods cancel at the servo (they wind up the shaft instead, §9).`, '');
  L.push(table(['design', 'servo', 'e m', 'weight', 'H', 'gyro plan / hinge', 'aero', 'analytic servo N·m (plan sum)', 'sim peak N·m (runs)', 'stall N·m', 'MoS sim', 'MoS analytic (plan)', 'post / pin MoS'],
    IDS.flatMap((id) => { const seen = new Set(); return res[id].hinge.filter((h) => { if (seen.has(h.servoName)) return false; seen.add(h.servoName); return !h.servoName?.endsWith('-L'); }).map((h) => [name(id), h.servoName, f(h.e, 3), f(h.weight), f(h.hForce), `${f(h.gyroPlan)} / ${f(h.gyroHinge)}`, f(h.aero, 3), `${f(h.analyticServoNm)} (${f(h.analyticServoPlanNm)})`, `${f(h.simPeakNm, 3)} (${h.simRuns})`, f(h.stallNm), sgn(h.simMoS), `${sgn(h.analyticMoS)} (${sgn(h.analyticPlanMoS)})`, `${f(h.postMoS, 1)} / ${f(h.pinMoS, 1)}`]); })));
  L.push('');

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
  L.push(table(['design', 'min MoS as built (member, LC)', 'fails', 'resonance', 'coupling', 'whirl', 'max defl. ratio', 'boom / spar mass Δ kg', 'hinge vs rating (sim, analytic)', 'Σ m·L kg·m (LC3)'],
    IDS.map((id) => { const s = res[id].summary, h = res[id].hinge[0]; return [name(id), `${sgn(s.minMoSBuilt)} (${s.governing}, ${s.governingLC})`, fails(s), s.resonanceFlags, s.couplingFlags, s.whirlFlags, f(s.maxDeflRatio), `${sgn(s.dTubeKg + (res[id].shaft?.dMassKg ?? 0), 3)} / ${sgn(s.dWingKg, 3)}`, h ? `${f(h.simPeakNm / h.stallNm)}, ${f(h.analyticServoNm / h.stallNm)}` : '—', f(s.sumML, 3)]; })));
  L.push('');
  L.push(`Orderings against the reference under every one-at-a-time perturbation (${PERTS.map((p) => p.key).join(', ')}): "robust" when the sign of (design − ref) holds in all ${PERTS.length}; a < 2 % difference is a tie. Flags are "robust" only if they trigger at both ends of every perturbation.`, '');
  L.push(table(['design', ...ORDER_METRICS.map(([, l]) => l), 'resonance flag', 'whirl flag', 'tip-twist flag'],
    IDS.filter((id) => id !== 'ref').map((id) => { const o = ordering[id]; return [name(id), ...ORDER_METRICS.map(([k]) => (o[k] ? `${o[k].verdict} (${pct(o[k].rel)})` : '—')), o.flags.resonance || '—', o.flags.whirl || '—', o.flags.twistFlag || '—']; })));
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
    ['D-E11-12', `LC6 sim side, pre-campaign: ${hingeSource.startsWith('PRELIMINARY') ? 'one calm transition flight per primary design until the campaign\'s 99.9th percentile exists' : 'campaign file'}.`],
  ];
  L.push(table(['id', 'choice / interpretation'], dev));
  L.push('');
  L.push('## 14. Limitations', '');
  for (const s of [
    'Beam models with handbook properties: no buckling (D-box skin in shear, tube local buckling at clamps), no fatigue, no joint slip or clamp crushing, no stress concentrations other than the 1.15 fitting factor.',
    'The wing EI uses the caps only (conservative for modes and deflection); GJ is the D-box only (the aft skin and foam core are ignored), so twist is conservative and the ±50 % GJ perturbation is reported.',
    'The whirl screen is the fixed comparative formula; the servo-in-series value (≈ 12 m/s) is a common risk that only a bench measurement and a real whirl analysis can retire.',
    'Static load factors only (no dynamic response of the landing or gust); LC4 / LC6 analytic terms are bounds; the sim hinge moments are from a single calm transition until the campaign runs.',
    'The rubric proxies are fixed-rule counts; they rank designs relative to the reference, they do not estimate absolute build effort.',
  ]) L.push(`- ${s}`);
  L.push('');
  return L.join('\n');
}
function rootLC(r, lc) { return r.wing.rootByLC?.[lc] ?? NaN; }
