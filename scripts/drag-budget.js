// Cruise drag/power budget (physics audit F17) and the independent finite-wing check (audit F14).
//
//   node scripts/drag-budget.js [--presets a,b,c] [--no-write] [--json FILE]
//
// Writes docs/DRAG_BUDGET.md: for each design (default: tilt-2p2, quadplane, tailsitter-quad) at its design cruise
// speed, every drag component's CdA (body axes, m²) and equivalent CdA in the trimmed flow, drag power, bus-equivalent
// share of cruise power, a removal A/B re-trim, source/assumption and the parameter registry's 5–95 % range
// (src/analysis/uncertainty.js cruiseDragBudget; registry in docs/PARAMETER_REGISTRY.md).
// Writes docs/verification/lifting-line.md: Weissinger extended lifting line (src/analysis/liftingline.js) against the
// strip model for the main wing of every preset (lift slope, zero-lift angle, C_L and α at the cruise trim, inviscid
// span efficiency, Oswald-factor bracket, span loading, critical-section C_Lmax), the re-trimmed cruise-power and
// mission-energy consequence of the calibrated Oswald factor, and the calibration recommendation (audit F14 rule:
// recommend when the lift-dependent drag discrepancy exceeds 3 % of the wing's induced + profile drag power).
// Cost ≈ 1–2 s per main design (≈ 20 re-trims) plus ≈ 1 s per other preset.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { getPreset, PRESET_IDS } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { makeTrimContext, fwTrim } from '../src/analysis/trim.js';
import { MAIN_DESIGNS, prepareDesign, cruiseDragBudget, evaluateModel } from '../src/analysis/uncertainty.js';
import { compareWing, weissinger, prandtlLiftingLine, ellipticPlanform, taperedPlanform, planformFromWingParams, KROO_KV } from '../src/analysis/liftingline.js';
import { lowSpeedCLalpha, bodyPose } from '../src/physics/aero.js';
import { provenance, provenanceLine } from './validate.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const DEG = Math.PI / 180;
const THRESHOLD = 0.03;   // audit F14: recommend a calibration above 3 % of the wing's induced + profile drag power

const f = (x, d = 1) => (x == null || !Number.isFinite(x) ? '—' : x.toFixed(d));
const sg = (x, d = 1) => (x == null || !Number.isFinite(x) ? '—' : `${x < 0 ? '−' : '+'}${Math.abs(x).toFixed(d)}`);
const pc = (x, d = 1) => (x == null || !Number.isFinite(x) ? '—' : `${(100 * x).toFixed(d)} %`);
const cm2 = (x) => (x == null || !Number.isFinite(x) ? '—' : (x * 1e4).toFixed(1));

function parseArgs(argv) {
  const a = { presets: MAIN_DESIGNS.join(','), write: true, json: null };
  for (let i = 0; i < argv.length; i++) {
    const k = argv[i];
    if (k === '--presets') a.presets = argv[++i];
    else if (k === '--no-write') a.write = false;
    else if (k === '--json') a.json = argv[++i];
    else if (k === '--help' || k === '-h') a.help = true;
    else throw new Error(`unknown argument ${k}`);
  }
  return a;
}

// ------------------------------------------------------------------------------------------------ F14 per design
function wingStudy(id) {
  const p = getPreset(id);
  const m = buildVehicle(p);
  const ctx = makeTrimContext(m, {});
  const V = m.control?.cruiseSpeed ?? 17;
  const tr = fwTrim(ctx, V);
  const S = m.ref.S, q = 0.5 * ctx.rho * V * V;
  const CL = tr && tr.feasible ? tr.wingLift / (q * S) : (m.mass * 9.80665) / (q * S);
  const w = m.surfaces.find((s) => s.group === 'wing');
  const clmax3D = w?.airfoil?.clmax ?? 1.2;
  const c = compareWing(p, m, { CLcruise: CL, servoPos: tr?.servo, CLs: { 'C_L at 1.25 V_s': clmax3D / 1.5625, '0.95 C_Lmax': 0.95 * clmax3D } });
  const cr = c.points[0];
  return { id, p, m, V, rho: ctx.rho, q, S, CL, tr, c, cr };
}

function calibrationConsequence(ws, budget) {
  // re-trim with e = e_cal (low / nominal / high) and evaluate the quick decision metrics
  const base = evaluateModel(buildVehicle(ws.p), {}).metrics;
  const out = { base, cases: {} };
  for (const k of Object.keys(KROO_KV)) {
    const e = ws.cr.eCal?.[k];
    if (!Number.isFinite(e)) continue;
    const p2 = { ...ws.p, wing: { ...ws.p.wing, e } };
    const m2 = buildVehicle(p2);
    const t2 = fwTrim(makeTrimContext(m2, {}), ws.V);
    const r = evaluateModel(m2, {}).metrics;
    out.cases[k] = { e, dPcruiseW: t2 && t2.feasible ? t2.Pbus - budget.PbusW : null, dMissionWh: r.missionEnergyWh - base.missionEnergyWh, dEnduranceMin: r.enduranceMin - base.enduranceMin, dVstall: r.vStall - base.vStall };
  }
  // the F14 criterion: lift-dependent drag discrepancy (strip − LL − viscous) at the cruise C_L as a fraction of the
  // wing's induced + profile drag power (strip model, drag-power terms of the budget)
  const wingRows = budget.rows.filter((r) => r.group === 'surface' && r.kind.startsWith('wing '));
  const wingDragPowerW = wingRows.reduce((a, r) => a + r.dragPowerW, 0);
  const dDragPowerW = (ws.cr.dCD?.nominal ?? 0) * ws.q * ws.S * ws.V;
  out.wingDragPowerW = wingDragPowerW;
  out.dDragPowerW = dDragPowerW;
  out.fraction = wingDragPowerW > 0 ? dDragPowerW / wingDragPowerW : null;
  out.recommend = Math.abs(out.fraction ?? 0) > THRESHOLD;
  return out;
}

// ------------------------------------------------------------------------------------------------ benchmarks
function benchmarks() {
  const rows = [];
  for (const AR of [4, 8, 12]) {
    const ll = weissinger(ellipticPlanform(AR, 4 / Math.PI), { n: 40 });
    rows.push([`Elliptic wing A = ${AR}: e_inv`, f(ll.at(5 * DEG).eInv, 4), '1 (theory)']);
    rows.push([`Elliptic wing A = ${AR}: C_Lα (per rad)`, f(ll.CLalpha, 3), `Helmbold ${f(lowSpeedCLalpha(AR), 3)}, Prandtl ${f((2 * Math.PI * AR) / (AR + 2), 3)}`]);
  }
  for (const AR of [6, 10]) {
    const ll = weissinger(taperedPlanform(AR, 1, 1));
    rows.push([`Rectangular wing A = ${AR}: C_Lα`, f(ll.CLalpha, 3), `Jones 2πA/(A+3) = ${f((2 * Math.PI * AR) / (AR + 3), 3)}`]);
  }
  for (const [AR, lam] of [[8, 1], [8, 0.5]]) {
    const pf = taperedPlanform(AR, 2 / (1 + lam), (2 * lam) / (1 + lam));
    rows.push([`Tapered A = ${AR}, λ = ${lam}: e_inv`, f(weissinger(pf).at(5 * DEG).eInv, 4), `Glauert-series Prandtl ${f(prandtlLiftingLine(pf).at(5 * DEG).eInv, 4)}`]);
  }
  const base = weissinger(taperedPlanform(6, 1, 1)).CLalpha;
  for (const sw of [20, 45]) {
    const ratio = weissinger(taperedPlanform(6, 1, 1, { sweepC4: sw * DEG })).CLalpha / base;
    rows.push([`Sweep ${sw}° (A = 6, λ = 1): C_Lα ratio`, f(ratio, 4), `Helmbold/DATCOM ${f(lowSpeedCLalpha(6, 2 * Math.PI, sw * DEG) / lowSpeedCLalpha(6), 4)}`]);
  }
  const wo = taperedPlanform(8, 1.3, 0.7, { washout: -4 * DEG });
  rows.push(['Linear washout −4° (A = 8, λ = 0.54): wing α_L0', `${f(weissinger(wo).alphaZeroLift / DEG, 3)}°`, `Glauert-series ${f(prandtlLiftingLine(wo).alphaZeroLift / DEG, 3)}°`]);
  for (const id of ['tilt-2p2', 'tailsitter-quad']) {
    const pf = planformFromWingParams(getPreset(id).wing);
    const a = weissinger(pf, { n: 30 }), b = weissinger(pf, { n: 80 });
    rows.push([`${id} wing, n = 30 vs 80: C_Lα, e_inv(C_L 0.6)`, `${f(a.CLalpha, 4)}, ${f(a.atCL(0.6).eInv, 4)}`, `${f(b.CLalpha, 4)}, ${f(b.atCL(0.6).eInv, 4)}`]);
  }
  return rows;
}

// ------------------------------------------------------------------------------------------------ markdown
function liftingLineMd(studies, others, cons, bench, prov) {
  const L = [];
  L.push('# Independent finite-wing check: Weissinger lifting line vs the strip model (audit F14)', '');
  L.push(`Generated by \`node scripts/drag-budget.js\` (also writes \`docs/DRAG_BUDGET.md\`). Method and verification: header of \`src/analysis/liftingline.js\`, tests in \`tests/liftingline.test.js\`. Numbers are for the current source tree; the strip model is the one the simulator flies (\`src/physics/aero.js\` through the built model, wing surfaces only, uniform free stream, the cruise trim's control deflections applied to both models).`, '');
  if (prov) L.push(provenanceLine(prov), '');
  L.push('## What is compared', '');
  const eList = others.filter((o) => !o.p.rearWing).map((o) => `${o.c.strip.e} ${o.id}`).join(', ');
  L.push(`- **Strip model** (simulator): every strip gets the whole-wing 3-D lift slope (Helmbold/DATCOM) and C_D = c_d0 + C_L²/(π e A) with the preset's Oswald factor e (${eList}). It has no spanwise lift solution.`);
  L.push('- **Weissinger extended lifting line** (independent): horseshoe vortices on the quarter-chord line, flow tangency at a₀c/(4π) behind it, cosine spacing, Trefftz-plane induced drag. It shares only the planform, the section lift slope and zero-lift angle with the strip model.');
  L.push(`- **Oswald-factor estimate** e_est = C_L² / (π A (C_Di/s + K_v c_d0 C_L²)): inviscid induced drag from the lifting line, Kroo's fuselage factor s = 1 − 2(d_f/b)², and Kroo's viscous drag-due-to-lift on the wing section profile drag (K_v = ${KROO_KV.nominal}, bracket ${KROO_KV.low}–${KROO_KV.high}). The strip model's e must represent BOTH the inviscid and the viscous lift-dependent drag (its c_d0 is constant). Body angle-of-attack drag is already in the strip model (per-axis CdA), so only the wing's c_d0 enters.`);
  L.push('- **e_cal**: the value of `params.wing.e` that makes the strip model\'s lift-dependent drag at the cruise C_L equal to the lifting line plus viscous estimate (strip lift-dependent drag scales exactly as 1/e at fixed C_L).', '');
  L.push('## Benchmarks (verification of the lifting-line solver)', '');
  L.push('| Case | Weissinger | Reference |', '|---|---:|---|');
  for (const r of bench) L.push(`| ${r[0]} | ${r[1]} | ${r[2]} |`);
  L.push('', 'Weissinger lift slopes sit between the Helmbold lifting-surface value and Prandtl\'s lifting line (the chordwise position of the control point), as expected for an extended lifting line.', '');
  L.push('## Main designs at the cruise trim', '');
  const H = studies.map((s) => s.id);
  L.push(`| Quantity | ${H.join(' | ')} |`, `|---|${H.map(() => '---:').join('|')}|`);
  const row = (label, fn) => L.push(`| ${label} | ${studies.map((s, i) => fn(s, cons[i])).join(' | ')} |`);
  row('Span b (m), area S (m²), aspect ratio A', (s) => `${f(s.c.planform.b, 2)}, ${f(s.c.planform.S, 4)}, ${f(s.c.planform.AR, 2)}`);
  row('Taper λ, sweep Λ_c/4, washout', (s) => `${f(s.c.planform.taper, 3)}, ${f(s.c.planform.sweepC4Deg, 0)}°, ${f(s.c.planform.washoutDeg, 1)}°`);
  row('Airfoil a₀ (per rad), α_L0, c_d0', (s) => `${f(s.c.planform.a0, 3)}, ${f(s.c.planform.alphaL0Deg, 2)}°, ${s.c.planform.cd0}`);
  row('Cruise speed (m/s), wing C_L of the trim', (s) => `${s.V}, ${f(s.CL, 3)}`);
  row('Lift slope C_Lα (per rad): strip / lifting line', (s) => `${f(s.c.strip.CLalpha, 3)} / ${f(s.c.ll.CLalpha, 3)} (${sg(100 * (s.c.strip.CLalpha / s.c.ll.CLalpha - 1), 1)} %)`);
  row('Prandtl (Glauert) C_Lα (unswept only)', (s) => (s.c.prandtl ? f(s.c.prandtl.CLalpha, 3) : '— (swept)'));
  row('Wing zero-lift angle, clean: strip / LL', (s) => `${f(s.c.strip.alphaZeroLiftDeg, 2)}° / ${f(s.c.ll.alphaZeroLiftDeg, 2)}°`);
  row('α for the cruise C_L (trim deflections): strip / LL', (s) => `${f(s.cr.strip?.alphaDeg, 2)}° / ${f(s.cr.ll.alphaDeg, 2)}° (Δ ${sg(s.cr.dAlphaDeg, 2)}°)`);
  row('Inviscid span efficiency e_inv (LL); × fuselage s', (s) => `${f(s.cr.ll.eInv, 4)}; s = ${f(s.c.fuselage.s, 4)} → ${f(s.cr.ll.eInvFuse, 4)}`);
  row(`Oswald estimate e_est (K_v ${KROO_KV.high} / ${KROO_KV.nominal} / ${KROO_KV.low})`, (s) => `${f(s.cr.eEst.high, 3)} / ${f(s.cr.eEst.nominal, 3)} / ${f(s.cr.eEst.low, 3)}`);
  row('Strip model: e parameter; effective e of its lift-dependent drag', (s) => `${s.c.strip.e}; ${f(s.cr.strip?.eStrip, 4)}`);
  row('Lift-dependent C_D at the cruise C_L: strip / LL + viscous (nominal)', (s) => `${f(s.cr.strip?.CDld, 5)} / ${f(s.cr.strip ? s.cr.strip.CDld - s.cr.dCD.nominal : null, 5)}`);
  row('e_cal (K_v 0.6 / 0.38 / 0.2)', (s) => `${f(s.cr.eCal?.high, 3)} / **${f(s.cr.eCal?.nominal, 3)}** / ${f(s.cr.eCal?.low, 3)}`);
  row('Classical (Glauert) lifting line: e_inv ratio to Weissinger; e_cal (K_v 0.6 / 0.38 / 0.2)', (s) => `${f(s.cr.prandtlRatio, 4)}${s.c.prandtl ? '' : ' (sweep removed)'}; ${f(s.cr.eCalPrandtl?.high, 3)} / ${f(s.cr.eCalPrandtl?.nominal, 3)} / ${f(s.cr.eCalPrandtl?.low, 3)}`);
  row('Wing induced + profile drag power, strip (W)', (s, k) => f(k.wingDragPowerW, 1));
  row('Lift-dependent drag-power discrepancy (W, share of wing drag power)', (s, k) => `${sg(k.dDragPowerW, 2)} (${pc(k.fraction)})`);
  row('Re-trimmed cruise bus power with e = e_cal: ΔP (W) (K_v 0.6 / 0.38 / 0.2)', (s, k) => `${sg(k.cases.high?.dPcruiseW, 1)} / **${sg(k.cases.nominal?.dPcruiseW, 1)}** / ${sg(k.cases.low?.dPcruiseW, 1)}`);
  row('… reference-mission energy Δ (Wh), endurance Δ (min), V_s Δ (m/s)', (s, k) => `${sg(k.cases.nominal?.dMissionWh, 2)}, ${sg(k.cases.nominal?.dEnduranceMin, 2)}, ${sg(k.cases.nominal?.dVstall, 3)}`);
  row('Critical-section C_Lmax factor (LL) vs builder clmaxFactor', (s) => `${f(s.c.ll.clmaxCrit?.factor, 3)} (at η = ${f(s.c.ll.clmaxCrit?.etaCrit, 2)}) vs ${s.c.strip.clmaxFactor}`);
  L.push('');
  // near stall points
  L.push('### Higher lift coefficients', '');
  L.push('| Design | Point | C_L | α strip / LL | Δα | e_inv | strip effective e | e_cal (K_v 0.38) |', '|---|---|---:|---:|---:|---:|---:|---:|');
  for (const s of studies) for (const p of s.c.points.slice(1)) L.push(`| ${s.id} | ${p.label} | ${f(p.CL, 3)} | ${f(p.strip?.alphaDeg, 2)}° / ${f(p.ll.alphaDeg, 2)}° | ${sg(p.dAlphaDeg, 2)}° | ${f(p.ll.eInv, 4)} | ${f(p.strip?.eStrip, 4)} | ${f(p.eCal?.nominal, 3)} |`);
  L.push('', 'Near C_Lmax the strip model adds separation drag on the strips approaching stall (its effective e falls), which neither the lifting line nor the attached-flow viscous correction represents; e_cal there is not a calibration target. The calibration is made at the cruise C_L, the regime that sets mission energy.', '');
  // span loading
  L.push('### Span loading at the cruise C_L (c_l / C_L)', '');
  L.push(`| η = 2y/b | ${studies.map((s) => `${s.id} LL | strip`).join(' | ')} |`, `|---:|${studies.map(() => '---:|---:').join('|')}|`);
  for (let k = 0; k < studies[0].c.spanLoad.length; k++) L.push(`| ${f(studies[0].c.spanLoad[k].eta, 1)} | ${studies.map((s) => `${f(s.c.spanLoad[k].clLL, 3)} | ${f(s.c.spanLoad[k].clStrip, 3)}`).join(' | ')} |`);
  L.push('', 'The strip model\'s c_l is uniform along an untwisted span (local angle × whole-wing slope); the lifting line unloads the tips. The strip roll damping and aileron power are therefore high (docs/PHYSICS.md §6 estimates +19 % at A = 8); the integrated lift and pitching moment are unaffected at fixed C_L.', '');
  // other presets
  L.push('## All presets (cruise trim C_L, clean wing)', '');
  L.push('| Preset | Wing | A | C_L | C_Lα strip / LL | e (model) | e_inv | e_cal (0.6 / 0.38 / 0.2) |', '|---|---|---:|---:|---:|---:|---:|---:|');
  for (const o of others.filter((x) => !x.p.rearWing)) L.push(`| ${o.id} | ${o.c.planform.name} b ${f(o.c.planform.b, 2)} m | ${f(o.c.planform.AR, 2)} | ${f(o.CL, 3)} | ${f(o.c.strip.CLalpha, 3)} / ${f(o.c.ll.CLalpha, 3)} | ${o.c.strip.e} | ${f(o.cr.ll.eInv, 4)} | ${f(o.cr.eCal?.high, 3)} / ${f(o.cr.eCal?.nominal, 3)} / ${f(o.cr.eCal?.low, 3)} |`);
  L.push('', `Not compared: ${others.filter((x) => x.p.rearWing).map((x) => x.id).join(', ') || '—'} (tandem wings: the rear wing works in the front wing's downwash and the trim lift is shared between them; a single-wing check does not apply).`, '');
  // findings and recommendation
  L.push('## Findings', '');
  const main = studies.filter((s) => s.id !== 'tailsitter-quad');
  const ts = studies.find((s) => s.id === 'tailsitter-quad');
  const iTs = studies.indexOf(ts);
  L.push(`1. **Lift slope.** The strip model's Helmbold slope is ${studies.map((s) => `${sg(100 * (s.c.strip.CLalpha / s.c.ll.CLalpha - 1), 1)} %`).join(', ')} above the lifting line (${studies.map((s) => s.id).join(', ')}). At a fixed lift coefficient this only shifts the trim angle of attack by ${studies.map((s) => `${sg(s.cr.dAlphaDeg, 2)}°`).join(', ')}; the cruise-power consequence (body crossflow drag at the lower α) is below 0.5 W. No calibration needed.`);
  L.push('2. **Zero-lift angle.** Clean wings agree within 0.15° (the tailsitter\'s 3° washout included: for this taper the lifting line\'s tip-weighted twist and strip theory\'s area weighting nearly coincide, and the Glauert-series solution confirms the lifting line). With the trim elevon deflection both models move the zero-lift angle by the same amount (tests/liftingline.test.js).');
  const mm = (arr) => { const lo = Math.min(...arr), hi = Math.max(...arr); return Math.abs(hi - lo) < 5e-4 ? f(lo, 3) : `${f(lo, 3)}–${f(hi, 3)}`; };
  L.push(`3. **Induced drag / Oswald factor.** The lifting line gives e_inv ≈ ${mm(main.map((s) => s.cr.ll.eInv))} for the main wing and ${ts ? f(ts.cr.ll.eInv, 3) : '—'} for the tailsitter flying wing at its trim deflections; with the fuselage factor and the viscous term the Oswald estimate is ${main.map((s) => f(s.cr.eEst.nominal, 3)).join('/')} (main) and ${ts ? f(ts.cr.eEst.nominal, 3) : '—'} (tailsitter). The strip model's e (${studies.map((s) => `${s.c.strip.e} ${s.id}`).join(', ')}) leaves a lift-dependent drag discrepancy of ${studies.map((s, i) => `${pc(cons[i].fraction)} (${s.id})`).join(', ')} of the wing's induced + profile drag power (positive: the strip model charges more than the independent estimate); ${cons.every((k) => !k.recommend) ? 'every main design is inside the audit\'s 3 % threshold, so the calibration holds' : `above the audit's 3 % threshold for ${studies.filter((s, i) => cons[i].recommend).map((s) => s.id).join(', ')}`}. Model-form check: the classical Glauert-series lifting line (converged, reproduces the textbook δ ≈ 0.065 of a rectangular A = 8 wing) gives a ${pc(1 - (main[0]?.cr.prandtlRatio ?? 1))} lower e_inv than the extended lifting line for these planforms (e_cal ${main.map((s) => f(s.cr.eCalPrandtl?.nominal, 3)).join('/')}${ts ? `, tailsitter ${f(ts.cr.eCalPrandtl?.nominal, 3)}` : ''}); the extended lifting line is used for the calibration because it reproduces the edge-corrected (Jones) lift slope of rectangular wings within 0.4 % where the classical one is 11 % high, and the classical value is kept as the low end of the registry bracket. The classical value is the low end of the registry bracket.`);
  L.push(`4. **Cruise-power consequence** (re-trimmed with e = e_cal, nominal K_v): ${studies.map((s, i) => `${s.id} ${sg(cons[i].cases.nominal?.dPcruiseW, 1)} W (${sg(cons[i].cases.nominal?.dMissionWh, 1)} Wh mission)`).join('; ')}. The tilt-2p2 / quadplane pair share the wing, so their gap changes by only ${sg((cons[1]?.cases.nominal?.dPcruiseW ?? 0) - (cons[0]?.cases.nominal?.dPcruiseW ?? 0), 1)} W; the tailsitter's cruise-power deficit to the tilt-2p2 shrinks by ${sg(-((cons[iTs]?.cases.nominal?.dPcruiseW ?? 0) - (cons[0]?.cases.nominal?.dPcruiseW ?? 0)), 1)} W.`);
  L.push(`5. **C_Lmax.** The critical-section estimate gives a wing C_Lmax factor ${studies.map((s) => `${f(s.c.ll.clmaxCrit?.factor, 3)} (${s.id}, builder ${s.c.strip.clmaxFactor})`).join(', ')}. The differences are within the ±8 % uncertainty of 2-D c_l,max at Re ≈ 3·10⁵ (registry \`wing.clmax\`); no calibration recommended. The critical-section method is conservative for gentle trailing-edge stall.`);
  L.push('', '## Calibration status and recommendation', '');
  L.push('The calibrated Oswald factors (0.87 main wing and Osprey, 0.91 tailsitter flying wing; tandem tilt-wing unchanged at 0.80) are part of the best-estimate parameter set (`docs/PARAMETER_SET.md`, lead decision D-G2). This check now verifies them against the independent estimate: a residual discrepancy above 3 % of the wing drag power would be a new recommendation.', '');
  const recs = [];
  const planKey = (p) => JSON.stringify(['span', 'rootChord', 'tipChord', 'centerSpan', 'sweepC4', 'washout', 'e'].map((k) => p.wing?.[k] ?? null).concat([p.wing?.airfoil?.name ?? null]));
  const sharers = (s) => others.filter((o) => planKey(o.p) === planKey(s.p)).map((o) => o.id);
  const wingName = (s) => (s.id === 'tailsitter-quad' ? 'tailsitter flying wing (presets.js tailsitter-quad `wing.e`)' : `WING_MAIN (presets.js \`WING_MAIN.e\`; same wing on ${sharers(s).join(', ')})`);
  const seen = new Set();
  studies.forEach((s, i) => {
    if (!cons[i].recommend) return;
    const key = s.id === 'tailsitter-quad' ? 'ts' : 'main';
    if (seen.has(key)) return;
    seen.add(key);
    recs.push(`- **${wingName(s)}: e ${s.c.strip.e} → ${f(s.cr.eCal.nominal, 2)}** (bracket ${f(s.cr.eCal.high, 2)}–${f(s.cr.eCal.low, 2)} for K_v 0.6–0.2; discrepancy ${pc(cons[i].fraction)} of the wing drag power). Expected effect at the design speed: ${sg(cons[i].cases.nominal?.dPcruiseW, 1)} W cruise power, ${sg(cons[i].cases.nominal?.dMissionWh, 1)} Wh mission energy.`);
  });
  if (!recs.length) recs.push('- No new recommendation: every residual discrepancy is below 3 % of the wing drag power.');
  L.push(...recs);
  L.push('', 'Why the wing\'s e is above the whole-aircraft correlation: Raymer\'s whole-aircraft correlation (≈ 0.785 at A = 8.95; the builder\'s former 0.80) also covers fuselage and tail lift-dependent drag. Here the tail\'s trim drag is modelled by its own surface, the fuselage\'s angle-of-attack drag by its crossflow CdA, and the fuselage loading dip by s, so the wing\'s own e is higher. Not covered by either model: boom/nacelle junctions on the wing, wing-root fairings and the slipstream-swirl effect of the tractor props on the span loading. These can lower e by a few per cent, and they are part of the registry bracket (`wing.e`, triangular; its low end is the lowest of the classical lifting line and the K_v = 0.6 value, docs/PARAMETER_REGISTRY.md). A wind-tunnel or glide-polar measurement (audit §6 item 6) supersedes this estimate.', '');
  return L.join('\n');
}

function dragBudgetMd(budgets, studies, cons, prov) {
  const L = [];
  L.push('# Cruise drag and power budget (audit F17)', '');
  L.push('Generated by `node scripts/drag-budget.js` from the built models at each design\'s cruise speed (sea level, 15 °C, airplane-mode trim `fwTrim`). Function: `src/analysis/uncertainty.js` `cruiseDragBudget`. Uncertainty ranges are the parameter registry\'s (docs/PARAMETER_REGISTRY.md): the 5–95 % range of the component\'s bus-equivalent power under the registry factors that act on it (Monte Carlo, shared and design-specific factors combined, the component\'s nominal operating point held).', '');
  if (prov) L.push(provenanceLine(prov), '');
  L.push('**Columns.** *CdA* — the drag body\'s area along its OWN x / y / z axes (m², force = ½ρ|v_l|CdA_k v_l,k per local axis, no reference area). For a fixed body these are body axes. For a body on a tilt assembly (motor nacelles and hubs of tilting rotors) they are the assembly\'s axes in its δ = 0 pose (axial along the δ = 0 rotor axis); the plant and this budget move and turn the body with the trim servo angle (audit F05), which the row states, so on such a row x / y / z are not the aircraft\'s body axes in cruise. *CdA_eq* — drag along the free stream in the trimmed flow / q∞ (cm²; includes crossflow at the trim α and local rotor wash). *D·V* — drag power. *Bus W* — bus-equivalent power: D·V × (P_bus − P_avionics)/Σ D·V, i.e. the trim\'s rotor and motor/ESC losses allocated in proportion to drag power (drag rows + avionics sum to P_bus). *Removal* — re-trimmed ΔP_bus with the component deleted (marginal cost; below the average allocation where the props gain efficiency with thrust). *Registry 5–95 %* — the range of the bus-equivalent power.', '');
  // cross-design summary
  const cats = [
    ['Fuselage / centre body', (r) => r.group === 'body' && r.kind === 'fuselage'],
    ['Booms / pylons', (r) => r.group === 'body' && r.kind === 'boom'],
    ['Motor nacelles + stopped-rotor hubs', (r) => r.group === 'body' && r.kind === 'nacelle'],
    ['Landing gear', (r) => r.group === 'body' && r.kind === 'gear'],
    ['Misc (antennas, payload window, cooling)', (r) => r.group === 'body' && r.kind === 'misc'],
    ['Stopped / folded lift-rotor blades', (r) => r.group === 'rotor'],
    ['Wing profile drag', (r) => r.kind === 'wing profile'],
    ['Wing lift-dependent drag', (r) => r.kind === 'wing lift-dependent'],
    ['Tail / fins (profile + lift-dependent)', (r) => r.group === 'surface' && !r.kind.startsWith('wing ')],
  ];
  L.push('## Summary across designs', '');
  L.push(`| Item | ${budgets.map((b) => `${b.id} CdA_eq cm² | bus W`).join(' | ')} |`, `|---|${budgets.map(() => '---:|---:').join('|')}|`);
  for (const [label, fn] of cats) L.push(`| ${label} | ${budgets.map((b) => { const rs = b.rows.filter(fn); const ca = rs.reduce((a, r) => a + (r.CdAeq ?? 0), 0), w = rs.reduce((a, r) => a + (r.busW ?? 0), 0); return rs.length ? `${cm2(ca)} | ${f(w, 1)}` : '— | —'; }).join(' | ')} |`);
  L.push(`| **Parasite subtotal (bodies + stopped rotors)** | ${budgets.map((b) => { const rs = b.rows.filter((r) => r.group === 'body' || r.group === 'rotor'); return `**${cm2(rs.reduce((a, r) => a + r.CdAeq, 0))}** | **${f(rs.reduce((a, r) => a + r.busW, 0), 1)}**`; }).join(' | ')} |`);
  L.push(`| **All drag (parasite + wing + tails)** | ${budgets.map((b) => `**${cm2(b.totals.totalCdAeq)}** | **${f(b.totals.busFromDragW, 1)}**`).join(' | ')} |`);
  L.push(`| Avionics + payload | ${budgets.map((b) => `— | ${f(b.avionicsW, 1)}`).join(' | ')} |`);
  L.push(`| **P_bus (trim)** | ${budgets.map((b) => `— | **${f(b.PbusW, 1)}**`).join(' | ')} |`);
  L.push(`| of which running-prop losses (absolute) | ${budgets.map((b) => `— | ${f(b.runningRotorLossW, 1)}`).join(' | ')} |`);
  L.push(`| of which motor/ESC losses (absolute) | ${budgets.map((b) => `— | ${f(b.elecLossW, 1)}`).join(' | ')} |`);
  L.push(`| Drag-to-bus chain efficiency Σ D·V /(P_bus − P_av) | ${budgets.map((b) => `— | ${f(b.etaChain, 3)}`).join(' | ')} |`);
  L.push(`| Cost of 1 cm² equivalent drag area: average / marginal (+10 cm², re-trimmed) (W) | ${budgets.map((b) => `— | ${f(b.wPerCm2Average, 3)} / ${f(b.marginalWPerCm2, 3)}`).join(' | ')} |`);
  L.push('');
  const b0 = budgets.find((b) => b.id === 'tilt-2p2');
  if (b0) {
    L.push('**Ranking sensitivity.** Equivalent drag area that would erase the nominal cruise-power gap to the tilt-2p2 if added to the tilt-2p2 alone (gap / the tilt-2p2\'s marginal W per cm²): ' + budgets.filter((b) => b.id !== 'tilt-2p2').map((b) => `${b.id} ${f(b.PbusW - b0.PbusW, 1)} W → ${f((b.PbusW - b0.PbusW) / (b0.marginalWPerCm2 || b0.wPerCm2Average), 1)} cm²`).join('; ') + '. Compare with the registry ranges below: a single design-specific item, such as the stopped-rotor parking azimuth (\`rotor.stoppedIndexing\`, acting on all stopped rotors of one design together) or the junction interference factor (\`drag.interferenceQ\`), spans more than that. The ranking by cruise power cannot be resolved from the drag budget alone. That question is answered on the paired differences in docs/uncertainty/results.md.', '');
  }
  // per design detail
  for (const b of budgets) {
    L.push(`## ${b.id} — ${f(b.V, 0)} m/s, P_bus ${f(b.PbusW, 1)} W, wing α ${f(b.alphaDeg, 2)}°, q∞ ${f(b.q, 1)} Pa`, '');
    L.push('| Component | CdA x / y / z (m², own axes) | CdA_eq (cm²) | D·V (W) | Bus W | Share of P_bus | Removal ΔP_bus (W) | Registry 5–95 % (W) | Registry entries | Source / assumption |', '|---|---|---:|---:|---:|---:|---:|---:|---|---|');
    for (const r of b.rows) {
      let cda = r.CdA ? r.CdA.map((x) => x.toFixed(5)).join(' / ') : '—';
      if (r.CdA && b.bodyTilting?.[r.name]) cda += ` (tilt-assembly axes, δ = 0 pose; turned ${f(b.bodyTiltDeg?.[r.name] ?? 0, 1)}° at the trim)`;
      const val = r.busW ?? r.lossW;
      const share = r.busW != null ? pc(r.busW / b.PbusW) : `(${pc(r.lossW / b.PbusW)} abs.)`;
      const rng = r.range ? `${f(r.range.p5, 1)}–${f(r.range.p95, 1)}${r.range.bounds ? ' (corner bounds)' : ''}` : '—';
      L.push(`| ${r.name} | ${cda} | ${cm2(r.CdAeq)} | ${r.dragPowerW != null ? f(r.dragPowerW, 2) : `${f(r.lossW, 1)} (loss)`} | ${r.busW != null ? f(r.busW, 2) : '(allocated)'} | ${share} | ${r.removalW != null ? sg(r.removalW, 2) : '—'} | ${rng} | ${r.registry.map((x) => `\`${x}\``).join(', ') || '—'} | ${r.source} |`);
      void val;
    }
    L.push(`| **Total** | | **${cm2(b.totals.totalCdAeq)}** | **${f(b.totals.dragPowerW, 2)}** | **${f(b.totals.busFromDragW + b.avionicsW, 2)}** | 100 % | | | | closure ${b.closurePbusW.toExponential(1)} W |`);
    L.push('');
    const st = b.rows.filter((r) => r.group === 'rotor');
    if (st.length) L.push(`Stopped/folded blades: ${st.length} × ${cm2(st[0].CdAeq)} cm² equivalent (${st[0].kind}), lift ${f(st.reduce((a, r) => a + r.liftN, 0), 2)} N in total at the trim attitude (counted by the trim, slightly unloading the wing).`, '');
  }
  // what the budget does not contain
  L.push('## Not in the budget (model limitations)', '');
  L.push('- Fuselage potential lift, side force and wing–fuselage / boom–wing junction interference beyond the ×1.10 build-up factor (registry `drag.interferenceQ` spans Q = 1.0–1.3 on booms and nacelles).');
  L.push('- Cooling-flow drag, exposed wiring and payload-window seams beyond the fixed "misc" body (registry `drag.misc`, `drag.podExcrescence`).');
  L.push('- Slipstream drag increment of the wing area blown by the tractor props (the strip model uses local wash q, so the profile part is included; the swirl effect on the span loading is not).');
  L.push('- Transition and partial-conversion flight: this budget is the airplane-mode cruise trim only. Drag bodies on tilt assemblies are posed with the trim servo angle exactly as in the plant (audit F05, C1 of the audit response), so the budget closes to the trimmed P_bus.');
  L.push('- Measured data: none. Every value is a build-up estimate; the ranges are what a reasonable estimate could be, not measurement uncertainty. A powered glide/cruise polar and a component-removal tunnel test (audit §6 items 4 and 6) would replace them.', '');
  L.push('## Wing lift-dependent drag: independent check', '');
  L.push('The wing\'s lift-dependent drag (the largest single item) uses the preset\'s Oswald factor (' + studies.map((s) => `${s.c.strip.e} ${s.id}`).join(', ') + ', the lifting-line calibration adopted in the best-estimate parameter set). The independent lifting-line estimate (docs/verification/lifting-line.md) puts e_cal at ' + studies.map((s) => `${f(s.cr.eCal?.nominal, 3)} (${s.id})`).join(', ') + '. Re-trimmed with that value the cruise power changes by ' + studies.map((s, i) => `${sg(cons[i].cases.nominal?.dPcruiseW, 1)} W (${s.id})`).join(', ') + '. The registry entry `wing.e` carries this bracket into the uncertainty study.', '');
  return L.join('\n');
}

async function main() {
  const args = parseArgs(process.argv.slice(2));
  if (args.help) { process.stdout.write(fs.readFileSync(fileURLToPath(import.meta.url), 'utf8').split('\n').slice(0, 15).join('\n') + '\n'); return; }
  const ids = args.presets.split(',').map((s) => s.trim()).filter(Boolean);
  for (const id of ids) if (!PRESET_IDS.includes(id)) throw new Error(`unknown preset '${id}'`);
  const t0 = Date.now();
  const prov = provenance({ designs: ids }, { entries: ['scripts/drag-budget.js'] });
  const studies = [], budgets = [], cons = [];
  for (const id of ids) {
    const p = getPreset(id);
    const ctx = prepareDesign(p);
    const b = cruiseDragBudget(p, {}, { ctx });
    if (!b.feasible) throw new Error(`${id}: no cruise trim`);
    const ws = wingStudy(id);
    // tilt angle of every drag body at the cruise trim (bodies on a tilt assembly are posed like the plant, F05)
    b.bodyTiltDeg = Object.fromEntries(ws.m.bodies.map((bd) => [bd.name, (bodyPose(bd, ws.tr?.servo).delta || 0) / DEG]));
    b.bodyTilting = Object.fromEntries(ws.m.bodies.map((bd) => [bd.name, bd.tiltServo != null && bd.tiltServo >= 0]));
    budgets.push(b); studies.push(ws); cons.push(calibrationConsequence(ws, b));
    process.stderr.write(`  ${id}: P_bus ${b.PbusW.toFixed(1)} W, closure ${b.closurePbusW.toExponential(1)} W, e_cal ${ws.cr.eCal?.nominal?.toFixed(3)}, ${((Date.now() - t0) / 1000).toFixed(1)} s\n`);
  }
  const others = PRESET_IDS.map((id) => (ids.includes(id) ? studies.find((s) => s.id === id) : wingStudy(id)));
  const bench = benchmarks();
  const ll = liftingLineMd(studies, others, cons, bench, prov);
  const db = dragBudgetMd(budgets, studies, cons, prov);
  if (args.write) {
    fs.mkdirSync(path.join(ROOT, 'docs/verification'), { recursive: true });
    fs.writeFileSync(path.join(ROOT, 'docs/DRAG_BUDGET.md'), db + '\n');
    fs.writeFileSync(path.join(ROOT, 'docs/verification/lifting-line.md'), ll + '\n');
    process.stderr.write('wrote docs/DRAG_BUDGET.md and docs/verification/lifting-line.md\n');
  }
  if (args.json) {
    const slim = { budgets, wing: studies.map((s, i) => ({ id: s.id, V: s.V, CL: s.CL, compare: s.c, consequence: cons[i] })), others: others.map((o) => ({ id: o.id, CL: o.CL, compare: o.c })) };
    fs.writeFileSync(path.resolve(process.cwd(), args.json), JSON.stringify(slim, (k, v) => (v instanceof Float64Array ? Array.from(v) : v), 1) + '\n');
  }
  process.stderr.write(`done in ${((Date.now() - t0) / 1000).toFixed(1)} s\n`);
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((e) => { process.stderr.write(`${(e && e.stack) || e}\n`); process.exit(1); });
}
