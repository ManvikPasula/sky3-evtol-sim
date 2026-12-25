#!/usr/bin/env node
// scripts/placement-gear-sensitivity.js — steady-state sensitivity of the placement verdicts to the skid-gear drag area.
//
// The builder's default gear CdA (0.0025 m² axial, [0.0025, 0.002, 0.001] body x / y / z) is a FAIRED-leg budget: the drawn
// legs are about 0.0121 m² unfaired, four bare 10 mm legs about 0.005 m². Every placement design carries the same legs
// (low-boom adds a +0.0006 m² saddle stand-in on top; swap-pusher moves the rear legs; collective-shaft's fairing is a
// separate cross-shaft body), so the gear drag mostly cancels in the paired Δ — but a larger common drag dilutes every
// percentage Δ. This script re-trims the reference and every variant (NO flights) with the campaign's own P0 trim path
// (src/analysis/campaign.js trimDesignMetrics, trim kind 'design', calm 15 °C, gear.CdA set as a modelForm) at:
//   A  the model value (preset gear.CdA; 0.0025 m² axial)                 — identical to the campaign's P0 trim
//   B  0.005 m² axial, all three axes ×2 (four bare 10 mm legs)           — the low-boom saddle increment kept on top
//   C  0.0121 m² axial, all axes ×4.84 (the drawn legs, unfaired)         — bracket
// and reports hover power, cruise power (= Wh/km at 17 m/s), reference-mission energy and endurance with their Δ % to the
// reference at each level, the shift of each Δ from level A, and whether any §4.4 verdict class would change: the class is
// re-decided (scripts/placement-verdicts.js decideEnergyClass) with Δ, the paired 90 % interval and the nominal Δ of the
// uncertainty study all shifted by the level's Δ shift (the study already spans the gear drag ×0.4…×1.6, paired, at level A).
// Δ at level A: the flown Δ from a verdicts.json (--verdicts, final data), else the trim Δ (labelled provisional for the
// flown metrics: mission energy and Wh/km).
//
//   nice -n 10 node scripts/placement-gear-sensitivity.js [--verdicts docs/placement-study/results/verdicts.json]
//        [--uncertainty docs/placement-study/campaign/uncertainty.json] [--out docs/placement-study/results] [--no-write]
//        [--designs a,b,...] [--no-tail-check] [--tail-n 60]
// Where a class changes, the draws at the decision-relevant interval end are re-evaluated at that level (tailCheck: about
// 2 × n × 2.4 core-s per variant and level).

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { decideEnergyClass, pairInterval } from './placement-verdicts.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);
const isFin = (x) => typeof x === 'number' && Number.isFinite(x);

export const DEFAULT_GEAR = Object.freeze([0.0025, 0.002, 0.001]);
export const LEVELS = Object.freeze([
  { id: 'A', label: 'model value (faired legs, 0.0025 m²)', scale: 1 },
  { id: 'B', label: 'four bare 10 mm legs (0.005 m², all axes ×2)', scale: 2 },
  { id: 'C', label: 'drawn legs unfaired (0.0121 m², all axes ×4.84)', scale: 0.0121 / 0.0025 },
]);
/** The §4.3 energy-class metrics this sensitivity re-decides: trim key, uncertainty key, primary id, better. */
export const METRICS = Object.freeze([
  { id: 'hover', trim: 'hoverW', unc: 'hoverPowerW', better: 'low', label: 'hover power W', flown: false },
  { id: 'whkm', trim: 'cruiseW', unc: 'cruisePowerW', better: 'low', label: 'cruise power W (Wh/km at 17 m/s)', flown: true },
  { id: 'mission', trim: 'missionEnergyWh', unc: 'missionEnergyWh', better: 'low', label: 'reference-mission energy Wh', flown: true },
  { id: 'endurance', trim: 'enduranceMin', unc: 'enduranceMin', better: 'high', label: 'endurance min', flown: false },
]);

/**
 * Gear CdA of a design at a level: the legs part (the default [0.0025, 0.002, 0.001]) scaled, any design-specific increment
 * over the default (low-boom's saddles) kept as it is.
 */
export function gearCdA(presetGear, scale) {
  const g = Array.isArray(presetGear) && presetGear.length === 3 ? presetGear : isFin(presetGear) ? [presetGear, 0.8 * presetGear, 0.4 * presetGear] : DEFAULT_GEAR;
  return g.map((v, i) => DEFAULT_GEAR[i] * scale + (v - DEFAULT_GEAR[i]));
}
const pct = (a, b) => (isFin(a) && isFin(b) && b !== 0 ? 100 * (a / b - 1) : null);

/**
 * Class at a level: Δ, interval and nominal shifted by the level's Δ shift (pt). base: { deltaPct, intervalPct, nominalPct }.
 */
export function classAt(base, shiftPt, better) {
  const sh = isFin(shiftPt) ? shiftPt : 0;
  const d = isFin(base.deltaPct) ? base.deltaPct + sh : null;
  const iv = Array.isArray(base.intervalPct) ? base.intervalPct.map((x) => x + sh) : null;
  const nom = isFin(base.nominalPct) ? base.nominalPct + sh : null;
  const r = decideEnergyClass({ deltaPct: d, intervalPct: iv, nominalPct: nom, better });
  return { deltaPct: d, intervalPct: iv, nominalPct: nom, verdict: r.verdict, literal: r.literal ?? r.verdict };
}

/** Trim every design at every level (CPU: ≈ 3 s per trim). */
export async function runTrims(designs, levels = LEVELS, log = () => {}) {
  const C = await import('../src/analysis/campaign.js');
  const { getPreset } = await import('../src/vehicle/presets.js');
  const out = {};
  for (const d of designs) {
    const g0 = getPreset(d).gear?.CdA;
    out[d] = { presetGearCdA: g0 ?? null, levels: {} };
    for (const L of levels) {
      const cda = gearCdA(g0, L.scale);
      const t0 = Date.now();
      const m = C.trimDesignMetrics(d, {}, C.calmEnv(), {}, L.scale === 1 && g0 == null ? null : { modelForm: { 'gear.CdA': cda } });
      out[d].levels[L.id] = { gearCdA: cda, hoverW: m.hoverW, cruiseW: m.cruiseW, missionEnergyWh: m.missionEnergyWh, enduranceMin: m.enduranceMin, mtow: m.mtow, reqFail: m.reqFail, wallS: (Date.now() - t0) / 1000 };
      log(`${d} ${L.id}: ${((Date.now() - t0) / 1000).toFixed(1)} s`);
    }
  }
  return out;
}

/** Δ table, shifts and class changes. trims: runTrims output; verdicts: verdicts.json (optional); study: uncertainty.json. */
export function analyse(trims, { ref, variants, verdicts = null, study = null, levels = LEVELS } = {}) {
  const rows = [];
  for (const v of variants) {
    for (const M of METRICS) {
      const lv = {};
      for (const L of levels) {
        const a = trims[v]?.levels[L.id]?.[M.trim], b = trims[ref]?.levels[L.id]?.[M.trim];
        lv[L.id] = { ref: b ?? null, var: a ?? null, deltaW: isFin(a) && isFin(b) ? a - b : null, deltaPct: pct(a, b) };
      }
      const base = lv.A.deltaPct;
      for (const L of levels) lv[L.id].shiftPt = isFin(lv[L.id].deltaPct) && isFin(base) ? lv[L.id].deltaPct - base : null;
      // Δ basis at level A: the flown Δ of the final verdicts where the metric is flown, else the trim Δ
      const vp = verdicts?.variants?.[v]?.primary?.find((x) => x.id === M.id) ?? null;
      const flownOk = M.flown && vp && /^flown/.test(String(vp.source || '')) && isFin(vp.deltaPct);
      const u = study ? pairInterval(study, v, ref, M.unc) : null;
      const basis = { deltaPct: flownOk ? vp.deltaPct : base, intervalPct: u?.intervalPct ?? vp?.intervalPct ?? null, nominalPct: u?.nominalPct ?? vp?.nominalPct ?? null };
      const cls = Object.fromEntries(levels.map((L) => [L.id, classAt(basis, lv[L.id].shiftPt, M.better)]));
      const changed = levels.filter((L) => L.id !== 'A' && cls[L.id].verdict !== cls.A.verdict).map((L) => L.id);
      const changedLit = levels.filter((L) => L.id !== 'A' && cls[L.id].literal !== cls.A.literal).map((L) => L.id);
      rows.push({ variant: v, metric: M.id, label: M.label, better: M.better, basis: flownOk ? 'flown Δ (final verdicts)' : M.flown ? 'trim Δ (PROVISIONAL: the verdict uses the flown Δ)' : 'trim Δ (the verdict basis)', levels: lv, classes: cls, classChangedAt: changed, classChangedAtLiteral: changedLit, intervalPct: basis.intervalPct, nominalPct: basis.nominalPct });
    }
  }
  return rows;
}

/**
 * Tail check of the shifted-interval approximation: re-evaluate, at level L, the uncertainty draws that set the 90 % interval
 * end nearer zero (the n draws of lowest Δ for a positive nominal, highest for a negative one) for the reference and the
 * variant, with the same LHS rows (the 11-design plan rebuilt with every design's gear CdA at level L: same 65 dimensions),
 * and re-derive that end. Draws outside the re-evaluated tail keep their level-A Δ plus the most adverse shift seen in the tail.
 */
export async function tailCheck(study, variant, metrics, level, n = 60, log = () => {}) {
  const U = await import('../src/analysis/uncertainty.js');
  const { getPreset } = await import('../src/vehicle/presets.js');
  const C = await import('../src/analysis/campaign.js');
  const ids = study.meta.designs, ref = ids.find((x) => /@ref$/.test(x));
  const base = U.makePlan(ids.map((d) => getPreset(d)), {}, { scope: 'placement' });
  const planL = U.makePlan(ids.map((d) => C.applyModelForm(getPreset(d), { 'gear.CdA': gearCdA(getPreset(d).gear?.CdA, level.scale) })), {}, { scope: 'placement' });
  // the shared gear component key is named from the reference's gear CdA ('default skids' → 'gear CdA [...]'): same dimension,
  // same position, same designs — every other dimension must match exactly
  const sameDims = base.dims.length === planL.dims.length && base.dims.length === study.meta.dims && base.dims.every((d, i) => (d.entry === 'drag.gear' ? planL.dims[i].entry === 'drag.gear' && d.designs.length === planL.dims[i].designs.length : d.id === planL.dims[i].id));
  if (!sameDims) throw new Error('tail check: the plan with the modified gear has different dimensions');
  const LHS = U.latinHypercube(study.meta.draws, study.meta.dims, study.meta.seed);
  const dA = (k) => study.draws.map((d) => { const a = d.results?.[variant]?.metrics?.[k], b = d.results?.[ref]?.metrics?.[k]; return isFin(a) && isFin(b) ? 100 * (a / b - 1) : null; });
  const sets = {};
  const pick = new Set();
  for (const k of metrics) {
    const xs = dA(k), nom = 100 * (study.nominal[variant].metrics[k] / study.nominal[ref].metrics[k] - 1);
    const order = xs.map((x, i) => [x, i]).filter(([x]) => isFin(x)).sort((p, q) => (nom >= 0 ? p[0] - q[0] : q[0] - p[0]));
    sets[k] = { xs, nom, tail: order.slice(0, n).map(([, i]) => i) };
    for (const i of sets[k].tail) pick.add(i);
  }
  const evals = new Map();
  let j = 0;
  for (const i of pick) {
    const r = {}; for (const d of [ref, variant]) r[d] = U.evaluateDraw(planL, d, LHS[i], study.meta.quick ? { vMax: 20 } : {});
    evals.set(i, r);
    if (++j % 10 === 0) log(`tail check ${variant}: ${j}/${pick.size} draws`);
  }
  const { quantile7 } = await import('./placement-verdicts.js');
  const out = { variant, level: level.id, gearScale: level.scale, n, drawsEvaluated: pick.size, metrics: {} };
  for (const k of metrics) {
    const S = sets[k];
    const shifts = S.tail.map((i) => { const r = evals.get(i); const a = r[variant].metrics?.[k], b = r[ref].metrics?.[k]; return isFin(a) && isFin(b) ? 100 * (a / b - 1) - S.xs[i] : null; }).filter(isFin);
    const adverse = S.nom >= 0 ? Math.min(...shifts) : Math.max(...shifts);
    const tailSet = new Set(S.tail);
    const xsL = S.xs.map((x, i) => (!isFin(x) ? null : tailSet.has(i) ? (() => { const r = evals.get(i); const a = r[variant].metrics?.[k], b = r[ref].metrics?.[k]; return 100 * (a / b - 1); })() : x + adverse)).filter(isFin).sort((p, q) => p - q);
    const xsA = S.xs.filter(isFin).sort((p, q) => p - q);
    const end = (arr) => (S.nom >= 0 ? quantile7(arr, 0.05) : quantile7(arr, 0.95));
    out.metrics[k] = { nominalPct: S.nom, endA: end(xsA), endL: end(xsL), shiftMean: shifts.reduce((a, x) => a + x, 0) / shifts.length, shiftMin: Math.min(...shifts), shiftMax: Math.max(...shifts), which: S.nom >= 0 ? 'lower (5 %)' : 'upper (95 %)' };
  }
  return out;
}

const f = (x, d = 2) => (isFin(x) ? x.toFixed(d) : '—');
const fp = (x, d = 2) => (isFin(x) ? `${x >= 0 ? '+' : ''}${x.toFixed(d)} %` : '—');
const short = (d) => String(d).replace(/^tilt-2p2@/, '');
function table(head, rows) { return [`| ${head.join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.map((c) => String(c ?? '—').replace(/\|/g, '\\|')).join(' | ')} |`)].join('\n'); }

export function renderMd(rep) {
  const L = [];
  const lv = rep.levels;
  L.push('# Gear-CdA sensitivity of the placement verdicts (steady state, no flights)', '');
  L.push(`Generated ${rep.meta.generated} by \`nice -n 10 node scripts/placement-gear-sensitivity.js\`${rep.meta.verdictsFile ? ` with flown Δ from \`${rep.meta.verdictsFile}\`` : ' (no verdicts file: trim Δ used for the flown metrics, provisional)'}; uncertainty \`${rep.meta.uncertaintyFile ?? '—'}\`.`, '');
  L.push('**What the 0.0025 m² is.** The builder\'s default skid-gear drag area (0.0025 m² axial; [0.0025, 0.002, 0.001] m² body x / y / z) is a **faired-leg budget**. The legs as drawn are about 0.0121 m² unfaired; four bare 10 mm legs are about 0.005 m². Every placement design carries the same legs (low-boom adds a +0.0006 m² saddle stand-in, swap-pusher moves the rear legs aft, wingtip-tilt carries its front legs on the extended rear booms, collective-shaft\'s fairing is a separate cross-shaft body), so the gear drag largely cancels in the paired Δ; a larger common drag only dilutes each percentage. The uncertainty study already varies the gear drag ×0.4…×1.6 as one component draw shared by all designs (`drag.gear`, key "default skids").', '');
  L.push(`Method: \`trimDesignMetrics\` (the campaign\'s own P0 trim: quick \`evaluatePreset\`, calm 15 °C, trim kind design) with \`gear.CdA\` set as a model form, for the reference and every variant at ${lv.map((x) => `${x.id} = ${x.label}`).join('; ')}. The legs part scales; the low-boom saddle increment is kept. A verdict class is re-decided with the §4.4 energy rule (\`decideEnergyClass\` of scripts/placement-verdicts.js) after shifting Δ, the paired 90 % interval and the nominal Δ by the level\'s Δ shift.`, '');
  L.push('Hover power does not depend on the gear drag in this model (the gear body has no hover-download term; every hover shift is exactly 0), so only cruise power, Wh/km, mission energy and endurance move. The paired study\'s `drag.gear` draw (×0.4…×1.6, shared by all designs) already spans part of this range around level A.', '');
  L.push('## Trimmed values per level', '');
  L.push(table(['design', 'gear CdA x (A / B / C) m²', ...lv.flatMap((x) => [`hover W ${x.id}`, `cruise W ${x.id}`, `mission Wh ${x.id}`, `endurance min ${x.id}`])], rep.designs.map((d) => [short(d), lv.map((x) => f(rep.trims[d].levels[x.id].gearCdA[0], 4)).join(' / '), ...lv.flatMap((x) => { const t = rep.trims[d].levels[x.id]; return [f(t.hoverW, 1), f(t.cruiseW, 1), f(t.missionEnergyWh, 1), f(t.enduranceMin, 2)]; })])), '');
  L.push('## Δ to the reference per level and the shift from level A', '');
  L.push(table(['variant', 'metric', ...lv.map((x) => `Δ ${x.id}`), ...lv.filter((x) => x.id !== 'A').map((x) => `shift ${x.id} pt`)], rep.rows.map((r) => [short(r.variant), r.metric, ...lv.map((x) => fp(r.levels[x.id].deltaPct)), ...lv.filter((x) => x.id !== 'A').map((x) => f(r.levels[x.id].shiftPt, 3))])), '');
  L.push('## §4.4 class at each level (Δ basis, interval and nominal shifted by the level\'s shift)', '');
  L.push(table(['variant', 'metric', 'Δ basis', 'Δ at A', '90 % interval at A', 'nominal at A', ...lv.map((x) => `class ${x.id}`), 'changes at', 'literal §4.4 reading (without D4 items 2 / 3): changes at'], rep.rows.map((r) => [short(r.variant), r.metric, r.basis, fp(r.classes.A.deltaPct), Array.isArray(r.intervalPct) ? `[${fp(r.intervalPct[0])}, ${fp(r.intervalPct[1])}]` : '—', fp(r.nominalPct), ...lv.map((x) => `${r.classes[x.id].verdict}${r.classes[x.id].tailCheck ? ` (re-evaluated tail: ${r.classes[x.id].tailCheck.verdict})` : ''}`), r.classChangedAt.map((id) => `${id}${r.classes[id].tailCheck ? (r.classes[id].tailCheck.verdict === r.classes.A.verdict ? ' (not after the tail check)' : ' (confirmed by the tail check)') : ''}`).join(', ') || 'none', r.classChangedAtLiteral.join(', ') || 'none'])), '');
  if (rep.tailChecks?.length) {
    L.push('## Tail check of the shifted interval (uncertainty draws re-evaluated at the level)', '');
    L.push('The class table shifts the whole paired interval by the nominal Δ shift. Where a class changes, the draws that set the interval end nearer zero were re-evaluated for the reference and the variant at that level with the same LHS rows (the 11-design plan rebuilt with every design\'s gear at the level: the same 65 dimensions), and that end re-derived.', '');
    L.push(table(['variant', 'level', 'metric', 'interval end', 'end at A', 'end at level (re-evaluated tail)', 'end at level (shifted)', 'shift in the tail: mean [min, max] pt', 'draws re-evaluated'], rep.tailChecks.flatMap((t) => Object.entries(t.metrics).map(([k, m]) => [short(t.variant), t.level, k, m.which, fp(m.endA, 3), fp(m.endL, 3), fp(m.endA + (rep.rows.find((r) => r.variant === t.variant && r.metric === (k === 'cruisePowerW' ? 'whkm' : k === 'missionEnergyWh' ? 'mission' : k))?.levels[t.level]?.shiftPt ?? NaN), 3), `${f(m.shiftMean, 3)} [${f(m.shiftMin, 3)}, ${f(m.shiftMax, 3)}]`, t.drawsEvaluated]))), '');
  }
  L.push('## Summary', '', ...rep.summary.map((s) => `- ${s}`), '');
  return L.join('\n');
}

/** Re-decide a changed class with the re-evaluated interval end of a tail check. */
export function applyTailChecks(rows, tailChecks) {
  const MK = { cruisePowerW: 'whkm', missionEnergyWh: 'mission', hoverPowerW: 'hover', enduranceMin: 'endurance' };
  for (const t of tailChecks || []) for (const [k, m] of Object.entries(t.metrics)) {
    const r = rows.find((x) => x.variant === t.variant && x.metric === MK[k]);
    if (!r || !Array.isArray(r.intervalPct)) continue;
    const c = r.classes[t.level], sh = r.levels[t.level].shiftPt;
    const iv = r.intervalPct.map((x) => x + sh);
    if (m.which.startsWith('lower')) iv[0] = m.endL; else iv[1] = m.endL;
    const d = decideEnergyClass({ deltaPct: c.deltaPct, intervalPct: iv, nominalPct: c.nominalPct, better: r.better });
    c.tailCheck = { intervalPct: iv, verdict: d.verdict };
  }
}
export function summarise(rows, verdictsFile, tailChecks = []) {
  const s = [];
  const big = rows.reduce((a, r) => Math.max(a, Math.abs(r.levels.B?.shiftPt ?? 0)), 0);
  const bigC = rows.reduce((a, r) => Math.max(a, Math.abs(r.levels.C?.shiftPt ?? 0)), 0);
  s.push(`Largest shift of any Δ: ${big.toFixed(3)} pt at level B (0.005 m²), ${bigC.toFixed(3)} pt at level C (0.0121 m²).`);
  const chB = rows.filter((r) => r.classChangedAt.includes('B')), chC = rows.filter((r) => r.classChangedAt.includes('C'));
  const fin = (r, id) => r.classes[id].tailCheck?.verdict ?? r.classes[id].verdict;
  for (const [id, lab, ch] of [['B', '0.005 m²', chB], ['C', '0.0121 m²', chC]]) {
    const real = ch.filter((r) => fin(r, id) !== r.classes.A.verdict);
    s.push(ch.length ? `Level ${id} (${lab}), shifted-interval approximation: ${ch.map((r) => `${short(r.variant)} ${r.metric} ${r.classes.A.verdict} → ${r.classes[id].verdict}`).join('; ')}. After re-evaluating the decision-relevant tail: ${real.length ? real.map((r) => `${short(r.variant)} ${r.metric} ${r.classes.A.verdict} → ${fin(r, id)} (${r.basis})`).join('; ') : 'no class change'}.` : `No §4.4 class changes at level ${id} (${lab}).`);
  }
  for (const r of rows) for (const lid of r.classChangedAt) { const tc = r.classes[lid].tailCheck; if (tc) s.push(`Tail check ${short(r.variant)} ${r.metric} at level ${lid}: re-evaluated interval [${fp(tc.intervalPct[0], 3)}, ${fp(tc.intervalPct[1], 3)}] → ${tc.verdict} (shifted-interval approximation: ${r.classes[lid].verdict}).`); }
  if (!verdictsFile) s.push('Mission-energy and Wh/km classes here use the trim Δ in place of the flown Δ: provisional until re-run with --verdicts on the final campaign verdicts (a re-run only re-reads the trims; no flights).');
  return s;
}

export function parseArgs(argv) {
  const o = { verdicts: null, uncertainty: 'docs/placement-study/campaign/uncertainty.json', out: 'docs/placement-study/results', write: true, designs: null, noTail: false, tailN: 60 };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = () => { const v = argv[++i]; if (v == null) throw new Error(`${a} needs a value`); return v; };
    if (a === '--verdicts') o.verdicts = next();
    else if (a === '--uncertainty') o.uncertainty = next();
    else if (a === '--out') o.out = next();
    else if (a === '--no-write') o.write = false;
    else if (a === '--no-tail-check') o.noTail = true;
    else if (a === '--tail-n') o.tailN = Math.max(30, parseInt(next(), 10) || 60);
    else if (a === '--designs') o.designs = next().split(',').map((x) => (x.includes('@') ? x : `tilt-2p2@${x}`));
    else throw new Error(`unknown argument ${a}`);
  }
  return o;
}
const readJson = (f) => { try { return JSON.parse(fs.readFileSync(path.resolve(ROOT, f), 'utf8')); } catch { return null; } };

export async function main(argv = process.argv.slice(2)) {
  const o = parseArgs(argv);
  const C = await import('../src/analysis/campaign.js');
  const ref = C.PLACEMENT_REF_DESIGN;
  const designs = o.designs ? [ref, ...o.designs.filter((d) => d !== ref)] : [...new Set([ref, ...C.PLACEMENT_DESIGNS])];
  const variants = designs.filter((d) => d !== ref);
  const study = readJson(o.uncertainty), verdicts = o.verdicts ? readJson(o.verdicts) : null;
  if (o.verdicts && !verdicts) throw new Error(`cannot read ${o.verdicts}`);
  if (verdicts?.meta?.partial) process.stderr.write('warning: the verdicts file is from PARTIAL data — use it for tooling checks only\n');
  const t0 = Date.now();
  const trims = await runTrims(designs, LEVELS, (m) => process.stderr.write(`  ${m}\n`));
  const rows = analyse(trims, { ref, variants, verdicts, study });
  const tailChecks = [];
  if (study && !o.noTail) {
    const MK = { whkm: 'cruisePowerW', mission: 'missionEnergyWh', hover: 'hoverPowerW', endurance: 'enduranceMin' };
    const byVL = new Map();
    for (const r of rows) for (const lid of r.classChangedAt) { const key = `${r.variant}|${lid}`; if (!byVL.has(key)) byVL.set(key, new Set()); byVL.get(key).add(MK[r.metric]); }
    for (const [key, ks] of byVL) { const [v, lid] = key.split('|'); tailChecks.push(await tailCheck(study, v, [...ks], LEVELS.find((x) => x.id === lid), o.tailN, (m) => process.stderr.write(`  ${m}\n`))); }
  }
  applyTailChecks(rows, tailChecks);
  const rep = { tailChecks, meta: { generated: new Date().toISOString(), verdictsFile: verdicts ? o.verdicts : null, verdictsPartial: !!verdicts?.meta?.partial, uncertaintyFile: study ? o.uncertainty : null, wallS: (Date.now() - t0) / 1000, trimPath: 'src/analysis/campaign.js trimDesignMetrics (P0 trim kind design, calm 15 °C), gear.CdA as modelForm' }, levels: LEVELS, designs, trims, rows, summary: summarise(rows, verdicts ? o.verdicts : null, tailChecks) };
  const md = renderMd(rep);
  if (o.write) {
    const dir = path.resolve(ROOT, o.out);
    fs.mkdirSync(dir, { recursive: true });
    fs.writeFileSync(path.join(dir, 'gear-sensitivity.json'), JSON.stringify(rep, null, 1) + '\n');
    fs.writeFileSync(path.join(dir, 'gear-sensitivity.md'), md + '\n');
    process.stderr.write(`wrote ${o.out}/gear-sensitivity.json, .md (${rep.meta.wallS.toFixed(0)} s)\n`);
  } else process.stdout.write(md + '\n');
  return 0;
}

if (process.argv[1] && path.resolve(process.argv[1]) === SELF) {
  main().then((c) => { process.exitCode = c; }).catch((e) => { console.error(e && e.stack ? e.stack : e); process.exit(2); });
}
