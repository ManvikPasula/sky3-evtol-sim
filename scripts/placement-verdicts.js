#!/usr/bin/env node
// ── USAGE ON THE FINAL DATA ─────────────────────────────────────────────────────────────────────────────────────────────
// Run AFTER the campaign has written docs/placement-study/campaign/results.jsonl and summary.json (and after the lead's
// G8 fix in src/analysis/campaign.js aggregatePlacement + the re-aggregation from the cache, so the diff compares against
// the corrected summary), from the repository root:
//
//   nice -n 10 node scripts/placement-verdicts.js \
//     --results docs/placement-study/campaign/results.jsonl \
//     --uncertainty docs/placement-study/campaign/uncertainty.json \
//     --summary docs/placement-study/campaign/summary.json \
//     --out docs/placement-study/results --label "final campaign"
//
// Outputs:
//   docs/placement-study/results/verdicts.json — top level: the 'placement-verdicts/1' scorecard document that
//     scripts/placement-figures.js reads (schema, ref, partial, title, subtitle, columns, rows[].cells, notes); detail:
//     meta (keys expected / matched / missing, version tag), plan, ruleMap (PLAN clause → tool reading), variants[v]
//     (primary rows with Δ + paired 90 % interval + nominal Δ + verdict (PLAN §4.4 with D4) + literal §4.4 reading, secondary pass-rate /
//     envelope / continuous rows, requirement flags, strike exposure, scorecard counts), refStrike, hypotheses (§3.4),
//     sensitivities (reported, never scored), uncertaintyCrossCheck, diff (machine-readable vs summary.json's verdicts).
//   docs/placement-study/results/verdicts.md — the same as tables.
// Takes a few seconds (run enumeration + D-G1 scoring of every line). meta.partial must be false on the final data (no
// missing run key); if stderr warns that result lines match no expanded run key, pass the campaign's tag with
// --version-tag (summary.json "version"). Afterwards, with the final verdicts:
//   nice -n 10 node scripts/placement-gear-sensitivity.js --verdicts docs/placement-study/results/verdicts.json  (~9 min)
//   node scripts/placement-figures.js --verdicts docs/placement-study/results/verdicts.json                     (scorecard)
// The uncertainty audit (docs/placement-study/results/uncertainty-audit.*) is final; re-run it only if uncertainty.json
// changes: nice -n 10 node scripts/placement-verdicts.js --uncertainty-audit --recheck 6  (~3 min).
// ────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
//
// scripts/placement-verdicts.js — INDEPENDENT implementation of the placement study's decision rules
// (docs/placement-study/PLAN.md §4.4, with the metrics of §4.3, the uncertainty of §4.5 and the hypotheses of §3.4), written
// from the PLAN text. It does NOT import the summary generator's decision functions (src/analysis/campaign.js
// decidePlacement*, decideRate, decideEnergy, decideContinuous, decideEnvelope, windEnvelope, wilson, placementPrimary, …).
// It reads the campaign's run results and the paired uncertainty study and re-derives every verdict, then diffs them
// against the generator's own summary.json.
//
//   node scripts/placement-verdicts.js [--results docs/placement-study/campaign/results.jsonl]
//                                      [--uncertainty docs/placement-study/campaign/uncertainty.json]
//                                      [--summary docs/placement-study/campaign/summary.json] [--no-summary]
//                                      [--out docs/placement-study/results] [--no-write] [--version-tag TAG] [--label TEXT]
//   node scripts/placement-verdicts.js --uncertainty-audit [--uncertainty FILE] [--recheck N] [--out DIR] [--no-write]
//
// What is shared with the campaign code (data only, no decision logic):
//   - the run ENUMERATION (src/analysis/campaign.js expandPlacement / P_GROUPS[g].expand, scripts/campaign.js loadRoles):
//     results.jsonl holds ONE line per unique run key under the first group that expanded it, while identical runs serve
//     several groups (docs/campaign/README.md "Shared runs": e.g. G1's nominal-payload 6.5 m/s 90° flights are G8 cells,
//     G2's +0 % calm flights are G8's calm cells). The expansion gives every run's membership in every group (key → group,
//     tags), joined to results.jsonl by key. Without it (--no-expand) only each line's own group/tags are used and the
//     shared cells are missing (reported).
//   - the D-G1 run scoring (src/sim/simulator.js scoreRun: invalid / operational-limit / model-domain flags of one run).
// Everything else — pass criteria, Wilson intervals, envelopes, paired deltas, the energy tiers, the 'inconclusive' test,
// the G14 rate-weighted cross-check, requirement flags, hypothesis bookkeeping and the uncertainty intervals (re-derived
// from the raw draws in uncertainty.json) — is implemented here.
//
// Outputs (unless --no-write): <out>/verdicts.json and verdicts.md (or, with --uncertainty-audit,
// <out>/uncertainty-audit.json and .md). Partial data (a results file built from the cache while the campaign runs) must
// go to a scratch --out: its verdicts are tooling checks, not results.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const SELF = fileURLToPath(import.meta.url);

// ================================================================================================ PLAN constants (§4.4)
/** The pre-registered numbers of PLAN.md §4.4 / §4.5 (quoted in RULE_MAP below). */
export const PLAN = Object.freeze({
  tieFloorPct: 1,            // "Tie" when |Δ| < 1 %
  smallMaxPct: 3,            // "Small" when 1 % ≤ |Δ| ≤ 3 %; better / worse when |Δ| > 3 %
  inconclusivePts: 1,        // flown Δ vs the uncertainty study's nominal Δ: disagree in sign, or differ by > 1 pt
  level: 0.9,                // the 90 % interval of the paired difference (§4.5)
  wilsonZ: 1.96,             // 95 % Wilson intervals (pass rates, envelopes)
  contFrac: 0.25,            // continuous: > 25 % ((worse − better)/worse, RULES.continuousTieFrac / docs/campaign/README.md)
  envelopePass: 2 / 3,       // envelope: ≥ 2/3 of seeds in every direction at every wind up to the limit
  holdLimitM: 2,             // G9 against the 2 m limit (SKY3-009b)
  g9Gust: 3.5,               // SKY3-009b: 6.5 m/s mean + 3.5 m/s discrete gust (src/analysis/requirements.js)
  designSpeed: 17,           // tilt-2p2 control.cruiseSpeed (every placement design)
});

/** Rule-by-rule mapping to the PLAN text (quoted), with this tool's reading where the text leaves a choice. */
export const RULE_MAP = Object.freeze([
  { rule: 'energy Δ', plan: '§4.4: "Δ is the flown common-random-number mean difference (variant − ref over the paired seeds), in % of the reference. For a metric with no flown value (hover power, T/W), Δ is the trim value."', tool: 'Δ% = 100·mean(var − ref)/mean(ref) over the paired runs (G5: seeds 0/5/9 at 17 m/s; G6 reference plan: seed 0). Hover power, endurance, T/W: the P0 trim. A flown value that does not exist for a design (run missing or not completed: crash, quad-chute, abort) falls back to the trim value, labelled.' },
  { rule: 'energy interval', plan: '§4.4: "The interval is the 90 % interval of the paired difference from the placement uncertainty study (§4.5)." §4.5: "Infeasible draws are counted, never dropped."', tool: 'Re-derived from the raw draws of uncertainty.json: per draw 100·(var/ref − 1), type-7 quantiles at 5 % / 95 %. An infeasible draw of one design counts as ±∞ on the worse side (never dropped); a draw infeasible for both carries no difference and is counted. Cross-checked against the stored summary.' },
  { rule: 'tie', plan: '§4.4: "Tie" when |Δ| < 1 % (a practical floor …) or the interval includes zero.', tool: 'tie if |Δ| < 1 % or lo ≤ 0 ≤ hi.' },
  { rule: 'small', plan: '§4.4: "Small" (direction stated) when 1 % ≤ |Δ| ≤ 3 % and the interval excludes zero.', tool: 'small better / small worse by the sign of Δ (better = lower energy, power, Wh/km; higher endurance, T/W).' },
  { rule: 'interval on the other side of Δ (D4 item 3)', plan: 'D4 item 3: "An interval that excludes zero on the opposite side of the flown Δ is \'inconclusive\' (the generator\'s rule; §4.4 is silent)."', tool: 'inconclusive, flagged intervalOppositeSide; the literal reading (Δ-direction tier) is kept in `literal`.' },
  { rule: 'better / worse', plan: '§4.4: "Better" / "worse" when |Δ| > 3 % (RULES.energyTieFrac) and the interval excludes zero.', tool: 'as written.' },
  { rule: 'inconclusive', plan: '§4.4: "Inconclusive" when the flown Δ and the uncertainty study\'s nominal Δ disagree in sign, or differ by more than 1 percentage point. The two numbers are then reported side by side." D4 item 2: "\'inconclusive\' takes precedence, except when both |Δ| and |nominal Δ| are below the 1 % floor. That case is a tie … The rows where this exemption applies are listed in results/verdicts.md, so the literal reading can be checked too."', tool: 'Checked first (it overrides the tiers), with sign(0) = no sign, except when |Δ| < 1 % AND |nominal Δ| < 1 % (a tie, flagged floorExemptionApplies; the literal reading, inconclusive, is kept in `literal` and listed in verdicts.md).' },
  { rule: 'pass rates', plan: '§4.4: "Pass rates (G8 cells, G10, G11, G12, G14): a difference is called only when the 95 % Wilson intervals (RULES.wilsonZ 1.96) of the pooled group counts are disjoint."', tool: 'Wilson score interval z = 1.96 on the pooled k/n of each design; disjoint → better / worse by the higher rate, else tie. Applied to every flown pass-rate row (also G1 / G2 / G5 / G7 flown rows).' },
  { rule: 'continuous', plan: '§4.4: "Continuous quantities (hold error, altitude loss, touchdown speed): a difference needs > 25 % and disjoint seed spreads (RULES.continuousTieFrac)."', tool: 'means over the runs; rel = (worse − better)/worse > 0.25 (the RULES.continuousTieFrac definition, docs/campaign/README.md §Statistics) AND [min, max] spreads disjoint → better / worse, else tie. Numerical / solver-failed runs left out; crashed runs left out of the hold-error rows.' },
  { rule: 'envelopes', plan: '§4.4: "success means ≥ 2/3 of seeds in every direction at every wind up to the limit (RULES.envelopePass). A difference is called by the campaign\'s own decideEnvelope: ≥ 2 grid steps, or 1 step with disjoint 95 % Wilson intervals of the pooled pass counts at the first wind the lower design fails. A single grid step without that is a tie."', tool: 'envelope = largest grid wind with every direction ≥ 2/3 at it and at every lower wind (null = fails at the first grid wind). ≥ 2 steps → called; 1 step → called only if the Wilson intervals of the pooled (all directions × seeds) counts at the lower design\'s first failing wind are disjoint with the higher-envelope design ahead; else tie. Re-implemented from this text (decideEnvelope not imported). An envelope with a missing run, or with a grid wind that has no run for the design, is "incomplete" (n/a), not a failure.' },
  { rule: 'G8 / G9 envelopes', plan: '§4.3: "5. G8 wind-envelope limit. 6. G9 hover-hold limiting wind (2 m, SKY3-009b)." §4.4: "(G8; G9 against the 2 m limit)"', tool: 'G8: D-G1 mission success. G9: controller hold error < 2 m, not crashed, finished (D-G1), gust 3.5 m/s (the SKY3-009b case); the 0 / 6 m/s gust envelopes are secondary rows.' },
  { rule: 'G12', plan: '§4.3: "7. G12 safe rate, separately for hover and for cruise." §4.2 G12: "Single motor failure (fail and half-blade degrade) in hover, transition and cruise".', tool: 'primary = the motor FAILURE cases at hover +5 s / cruise +10 s (every rotor × calm + 90° × seeds; faults that never fired excluded); safe landing AND D-G1. The half-blade degrade cases are separate secondary rows (the text does not say whether "safe rate for hover" pools them; failure-only matches "motor failure" / "motor-out" in §4.3 and §3.4).' },
  { rule: 'G14', plan: '§4.3: "8. G14 safe rate." "A \'better\' on G14 for #10 needs both rows to agree." (rate-weighted tilt-loss exposure N_tilt_servos × (1 − survival), Wilson intervals of the survival). D4 item 4: "applies to a \'better\' only, as written … The exposure row is always shown next to the rate row."', tool: 'pooled safe-landing rate (all 45 cases, fired only, D-G1) by the Wilson rule; exposure = N_tilt × (1 − tilt-jam survival) with the Wilson interval mapped through it, disjoint → called. A "better" of a design whose N_tilt differs from the reference\'s stands only if the exposure row also says better (else tie); a "worse" is never downgraded.' },
  { rule: 'D-G1 (campaign convention)', plan: 'not in §4.4; campaign-3 scoring (lead decision D-G1, summary "scoring" text) reused by §4.2 ("reusing src/analysis/campaign.js").', tool: 'run success = criterion AND no operational-limit violation AND not invalid (scoreRun); DOMAIN-only runs scored on the criterion; each rate / envelope / continuous decision re-taken with them as failures (continuous: left out) — a changed decision reads "not established (model domain)".' },
  { rule: 'requirements', plan: '§4.4: "any SKY3 status that moves to fail is flagged \'disqualifying unless fixed\' and carried into the scorecard." D4 item 6: "the static/trim SKY3 statuses of each design (P0 reqFail vs the reference\'s). Requirement checks made during flown runs are reported for information only."', tool: 'P0 trim requirement statuses: a SKY3 id failing for the variant and not for the reference is flagged.' },
  { rule: 'energy means (D4 item 7)', plan: 'D4 item 7: "Energy means include every completed flown run (including invalid, limit-violation and model-domain runs) … The counts of each kind are reported next to every energy row."', tool: 'completed flights (finished, no crash, no quad-chute, no abort) all enter the mean; flownRunFlags { runs, invalid, limitViolation, modelDomain } is reported on the mission and Wh/km rows.' },
  { rule: 'envelope completeness (D4 item 5)', plan: 'D4 item 5: "Envelopes with a missing grid wind or direction are \'n/a (incomplete)\' in both tools, not read off a truncated grid."', tool: 'n/a with reason "incomplete": a grid wind without a run of the design, a run without a result, or a non-calm wind missing a direction the design\'s other non-calm winds have.' },
  { rule: 'hypotheses', plan: '§4.4: "each H-item in §3.4 is marked confirmed, refuted or inconclusive against its stated metric, direction and size. A \'size\' is met when the measured value falls on the stated side and the stated decision rule calls it."', tool: 'each H-item lists the rows that decide it. A rule-decided item: confirmed when the rule calls the stated class (an "X or tie" item: X or tie), refuted when it calls another decided class, inconclusive when the deciding row is inconclusive / not established / n/a. Quantities §4.4 gives no rule for (authority fractions, static margin, clearances, actuator counts) are "value-only" (direction reported, not scored). Structures / rubric items are decided by the §5 reports.' },
  { rule: 'sensitivities', plan: '§4.2 "Sensitivities" row and §3.2 F7 / F10 / F1: reported, not scored.', tool: 'reported tables, never verdicts.' },
]);

// ================================================================================================ statistics (own code)
const isFin = (x) => typeof x === 'number' && Number.isFinite(x);
const sgn = (x) => (x > 0 ? 1 : x < 0 ? -1 : 0);
const mean = (xs) => { const v = xs.filter(isFin); return v.length ? v.reduce((a, b) => a + b, 0) / v.length : null; };
const r4 = (x) => (isFin(x) ? Math.round(x * 1e4) / 1e4 : x ?? null);
/** Wilson score interval for k successes in n trials (z = 1.96 → 95 %). */
export function wilson(k, n, z = PLAN.wilsonZ) {
  if (!(n > 0)) return { k, n, p: null, lo: null, hi: null };
  const p = k / n, z2 = z * z, den = 1 + z2 / n;
  const centre = (p + z2 / (2 * n)) / den;
  const half = (z / den) * Math.sqrt((p * (1 - p)) / n + z2 / (4 * n * n));
  return { k, n, p, lo: Math.max(0, centre - half), hi: Math.min(1, centre + half) };
}
/** Two closed intervals {lo, hi} do not touch. */
export const disjoint = (a, b) => a.hi < b.lo || b.hi < a.lo;
/** Type-7 quantile of a sorted array (±Infinity allowed: interpolating towards an infinite neighbour gives that infinity, the limit of the formula). */
export function quantile7(s, q) {
  if (!s.length) return null;
  const h = (s.length - 1) * q, lo = Math.floor(h), hi = Math.ceil(h);
  if (lo === hi || s[lo] === s[hi]) return s[lo];
  if (s[lo] === -Infinity) return -Infinity;
  if (s[hi] === Infinity) return Infinity;
  return s[lo] + (h - lo) * (s[hi] - s[lo]);
}
function ranks(a) {
  const idx = a.map((_, i) => i).sort((i, j) => a[i] - a[j]);
  const r = new Array(a.length);
  for (let k = 0; k < idx.length;) { let l = k; while (l + 1 < idx.length && a[idx[l + 1]] === a[idx[k]]) l++; for (let t = k; t <= l; t++) r[idx[t]] = (k + l) / 2 + 1; k = l + 1; }
  return r;
}
function pearson(x, y) {
  const n = x.length; if (n < 3) return null;
  const mx = x.reduce((a, b) => a + b, 0) / n, my = y.reduce((a, b) => a + b, 0) / n;
  let sxy = 0, sxx = 0, syy = 0;
  for (let i = 0; i < n; i++) { const dx = x[i] - mx, dy = y[i] - my; sxy += dx * dy; sxx += dx * dx; syy += dy * dy; }
  return sxx > 0 && syy > 0 ? sxy / Math.sqrt(sxx * syy) : null;
}
export const spearman = (x, y) => pearson(ranks(x), ranks(y));

// ================================================================================================ decision rules (§4.4)
const DECIDED = new Set(['better', 'small better', 'tie', 'small worse', 'worse']);
/**
 * Energy / power / endurance / range / T/W class (§4.4 first bullet, with PLAN D4 items 2 and 3). o: { deltaPct,
 * intervalPct: [lo, hi] | null, nominalPct | null, better: 'low' | 'high' }. Returns { verdict, literal, reasons[], flags }.
 * Order (D4): inconclusive (flown and nominal Δ disagree in sign or differ by > 1 pt) takes precedence, EXCEPT when both |Δ|
 * and |nominal Δ| are below the 1 % floor (D4 item 2: a tie, flagged floorExemptionApplies) → tie (|Δ| < 1 %) → 'no interval'
 * → tie (interval includes 0) → inconclusive (interval excludes 0 on the OTHER side of Δ, D4 item 3) → small → better / worse.
 * `literal` is the §4.4 text read without the two D4 clarifications (no floor exemption; an opposite-side interval keeps the
 * Δ-direction tier); it differs from `verdict` only on the flagged rows, which verdicts.md lists.
 * Verdicts: 'tie', 'small better', 'small worse', 'better', 'worse', 'inconclusive', 'no interval' (|Δ| ≥ 1 % and the study
 * has no interval for this quantity: the rule cannot be completed), 'n/a' (no Δ).
 */
export function decideEnergyClass({ deltaPct, intervalPct = null, nominalPct = null, better = 'low' } = {}) {
  const flags = {};
  if (!isFin(deltaPct)) return { verdict: 'n/a', literal: 'n/a', reasons: ['no Δ'], flags };
  const goodSign = better === 'high' ? sgn(deltaPct) : -sgn(deltaPct);
  const dir = goodSign > 0 ? 'better' : 'worse';
  const iv = Array.isArray(intervalPct) && intervalPct.length === 2 && intervalPct.every((x) => typeof x === 'number' && !Number.isNaN(x)) ? intervalPct : null;
  if (iv) {
    const [lo, hi] = iv;
    flags.intervalIncludesZero = lo <= 0 && hi >= 0;
    flags.intervalOppositeSide = !flags.intervalIncludesZero && ((lo > 0 && deltaPct < 0) || (hi < 0 && deltaPct > 0));
  }
  const literal = decideEnergyTiers(deltaPct, iv, nominalPct, dir, flags, false);
  const d4 = decideEnergyTiers(deltaPct, iv, nominalPct, dir, flags, true);
  return { ...d4, flags, literal: literal.verdict, ...(literal.verdict !== d4.verdict ? { literalReasons: literal.reasons } : {}) };
}
/** The §4.4 tiers; d4 = true applies the D4 clarifications (item 2 floor exemption, item 3 opposite-side interval). */
function decideEnergyTiers(deltaPct, iv, nominalPct, dir, flags, d4) {
  if (isFin(nominalPct)) {
    const signDisagree = sgn(deltaPct) * sgn(nominalPct) < 0;
    const gap = Math.abs(deltaPct - nominalPct);
    const disagree = signDisagree || gap > PLAN.inconclusivePts;
    const bothTiny = Math.abs(deltaPct) < PLAN.tieFloorPct && Math.abs(nominalPct) < PLAN.tieFloorPct;
    flags.floorExemptionApplies = bothTiny && disagree;
    if (disagree && !(d4 && bothTiny)) {
      return { verdict: 'inconclusive', reasons: [signDisagree ? `flown Δ ${fp(deltaPct)} and nominal Δ ${fp(nominalPct)} disagree in sign` : `flown Δ ${fp(deltaPct)} and nominal Δ ${fp(nominalPct)} differ by ${gap.toFixed(2)} pt (> ${PLAN.inconclusivePts})`] };
    }
  }
  if (Math.abs(deltaPct) < PLAN.tieFloorPct) return { verdict: 'tie', reasons: [`|Δ| ${Math.abs(deltaPct).toFixed(2)} % < ${PLAN.tieFloorPct} % (floor)${d4 && flags.floorExemptionApplies ? `; floor exemption (D4 item 2): |Δ| and |nominal Δ| ${fp(nominalPct)} both < ${PLAN.tieFloorPct} %, literal reading inconclusive` : ''}`] };
  if (!iv) return { verdict: 'no interval', reasons: [`|Δ| ≥ ${PLAN.tieFloorPct} % but no paired interval for this quantity`], tierIfExcludesZero: Math.abs(deltaPct) <= PLAN.smallMaxPct ? `small ${dir}` : dir };
  if (flags.intervalIncludesZero) return { verdict: 'tie', reasons: [`interval [${fp(iv[0])}, ${fp(iv[1])}] includes 0`] };
  if (d4 && flags.intervalOppositeSide) return { verdict: 'inconclusive', reasons: [`interval [${fp(iv[0])}, ${fp(iv[1])}] excludes 0 on the other side of Δ ${fp(deltaPct)} (D4 item 3)`] };
  if (Math.abs(deltaPct) <= PLAN.smallMaxPct) return { verdict: `small ${dir}`, reasons: [`${PLAN.tieFloorPct} % ≤ |Δ| ≤ ${PLAN.smallMaxPct} % and the interval excludes 0`] };
  return { verdict: dir, reasons: [`|Δ| > ${PLAN.smallMaxPct} % and the interval excludes 0`] };
}
function fp(x, d = 2) { return isFin(x) ? `${x >= 0 ? '+' : ''}${x.toFixed(d)} %` : '—'; }

/** Pass-rate rule: refC / varC = { k, n }. Disjoint 95 % Wilson intervals → 'better' / 'worse' (variant vs ref), else 'tie'. */
export function decidePassRate(refC, varC) {
  if (!(refC?.n > 0) || !(varC?.n > 0)) return { verdict: 'n/a', reasons: ['no runs'], ref: refC ? wilson(refC.k, refC.n) : null, var: varC ? wilson(varC.k, varC.n) : null };
  const a = wilson(refC.k, refC.n), b = wilson(varC.k, varC.n);
  const dj = disjoint(a, b);
  const verdict = dj ? (b.p > a.p ? 'better' : 'worse') : 'tie';
  return { verdict, ref: a, var: b, reasons: [`${varC.k}/${varC.n} vs ${refC.k}/${refC.n}: Wilson [${pc(b.lo)}, ${pc(b.hi)}] vs [${pc(a.lo)}, ${pc(a.hi)}] ${dj ? 'disjoint' : 'overlap'}`] };
}
const pc = (x) => (isFin(x) ? `${(100 * x).toFixed(0)} %` : '—');

/** Continuous rule: samples per run; better 'low' (hold error, altitude loss, touchdown speed) or 'high'. */
export function decideContinuousPair(refS, varS, better = 'low') {
  const a = (refS || []).filter(isFin), b = (varS || []).filter(isFin);
  if (!a.length || !b.length) return { verdict: 'n/a', reasons: ['no samples'] };
  const st = (xs) => ({ mean: mean(xs), min: Math.min(...xs), max: Math.max(...xs), n: xs.length });
  const A = st(a), B = st(b);
  const varBetter = better === 'low' ? B.mean < A.mean : B.mean > A.mean;
  const [bt, wr] = varBetter ? [B, A] : [A, B];
  // relative to the WORSE design in both senses ((worse − better)/worse, docs/campaign/README.md §Statistics; the generator's
  // decideContinuous divides by |runner-up| for 'high' too). Review fix: 'high' divided by the better design's mean.
  const rel = better === 'low' ? (wr.mean > 0 ? (wr.mean - bt.mean) / wr.mean : 0) : (wr.mean !== 0 ? (bt.mean - wr.mean) / Math.abs(wr.mean) : 0);
  const dj = better === 'low' ? bt.max < wr.min : bt.min > wr.max;
  const called = A.mean !== B.mean && rel > PLAN.contFrac && dj;
  return { verdict: called ? (varBetter ? 'better' : 'worse') : 'tie', ref: A, var: B, rel, disjoint: dj, reasons: [`${B.mean.toFixed(3)} vs ${A.mean.toFixed(3)} (${(100 * rel).toFixed(0)} % ${varBetter ? 'better' : 'worse'}; spreads [${B.min.toFixed(3)}, ${B.max.toFixed(3)}] vs [${A.min.toFixed(3)}, ${A.max.toFixed(3)}] ${dj ? 'disjoint' : 'overlap'})`] };
}

/**
 * Envelope of one design: cells = [{ w, dir, ok: boolean | null (missing) }], winds = the grid (ascending).
 * Returns { env (largest passing wind, null = fails at the first), idx (−1 for null), pooled: { w: { k, n } }, complete }.
 */
export function envelopeOf(cells, winds, passFrac = PLAN.envelopePass) {
  const pooled = {};
  let env = null, broken = false, complete = true;
  // directions flown at the non-calm winds (calm cells may carry a single direction)
  const windDirs = new Set(cells.filter((c) => c.w > 0).map((c) => c.dir));
  for (const w of winds) {
    const cw = cells.filter((c) => c.w === w);
    // a missing run, a grid wind with no cell at all for this design, or a non-calm wind without a direction the other winds
    // have (absent runs are missing data, not failures: e.g. G8's calm and 6.5 m/s 90° cells when only each line's own
    // group is read) leaves the envelope incomplete (review fix)
    if (!cw.length || cw.some((c) => c.ok == null) || (w > 0 && [...windDirs].some((d) => !cw.some((c) => c.dir === d)))) complete = false;
    const have = cw.filter((c) => c.ok != null);
    pooled[w] = { k: have.filter((c) => c.ok).length, n: have.length };
    const dirs = [...new Set(cw.map((c) => c.dir))];
    let allOk = dirs.length > 0;
    for (const d of dirs) {
      const cd = have.filter((c) => c.dir === d);
      if (!(cd.length > 0 && cd.filter((c) => c.ok).length / cd.length >= passFrac - 1e-12)) allOk = false;
    }
    if (!broken && allOk) env = w; else broken = true;
  }
  return { env, idx: env == null ? -1 : winds.indexOf(env), pooled, complete };
}
/** Envelope rule on a pair (ref, variant): ≥ 2 grid steps, or 1 step with disjoint pooled Wilson intervals at the lower design's first failing wind. */
export function decideEnvelopePair(eRef, eVar, winds) {
  if (!eRef || !eVar) return { verdict: 'n/a', reasons: ['no envelope'] };
  if (eRef.complete === false || eVar.complete === false) return { verdict: 'n/a', reasons: ['incomplete (runs missing)'] };
  const lab = (e) => (e.env == null ? `< ${winds[0]}` : `${e.env}`);
  const steps = eVar.idx - eRef.idx;
  const txt = `${lab(eVar)} vs ${lab(eRef)} m/s (${Math.abs(steps)} step${Math.abs(steps) === 1 ? '' : 's'})`;
  if (steps === 0) return { verdict: 'tie', steps, reasons: [txt] };
  if (Math.abs(steps) >= 2) return { verdict: steps > 0 ? 'better' : 'worse', steps, reasons: [txt] };
  const [hi, lo] = steps > 0 ? [eVar, eRef] : [eRef, eVar];
  const wFail = winds[lo.idx + 1];
  const A = hi.pooled?.[wFail], B = lo.pooled?.[wFail];
  if (!A?.n || !B?.n) return { verdict: 'tie', steps, reasons: [`${txt}; no pooled counts at ${wFail} m/s`] };
  const wa = wilson(A.k, A.n), wb = wilson(B.k, B.n);
  const called = disjoint(wa, wb) && wa.p > wb.p;
  return { verdict: called ? (steps > 0 ? 'better' : 'worse') : 'tie', steps, wFail, reasons: [`${txt}; pooled at ${wFail} m/s ${A.k}/${A.n} vs ${B.k}/${B.n} (Wilson ${called ? 'disjoint' : 'overlap'})`] };
}
/** D-G1 robustness: the primary verdict stands only if the strict re-take agrees. */
export function robustVerdict(primary, strict) {
  if (!strict || primary.verdict === strict.verdict) return { ...primary, established: true };
  return { ...primary, verdict: 'not established (model domain)', established: false, primaryVerdict: primary.verdict, strictVerdict: strict.verdict, reasons: [...(primary.reasons || []), `DOMAIN-only runs as failures → ${strict.verdict}`] };
}
/** Rate-weighted tilt-loss exposure N × (1 − survival), with the Wilson interval of the survival mapped through. */
export function tiltExposure(nTilt, k, n) {
  if (!(n > 0) || !(nTilt > 0)) return { nTilt, k, n, exposure: null, lo: null, hi: null };
  const w = wilson(k, n);
  return { nTilt, k, n, exposure: nTilt * (1 - w.p), lo: nTilt * (1 - w.hi), hi: nTilt * (1 - w.lo) };
}
/** Exposure row: lower exposure is better; disjoint intervals → called. */
export function decideExposure(eRef, eVar) {
  if (!isFin(eRef?.exposure) || !isFin(eVar?.exposure)) return { verdict: 'n/a' };
  if (eVar.hi < eRef.lo) return { verdict: 'better' };
  if (eVar.lo > eRef.hi) return { verdict: 'worse' };
  return { verdict: 'tie' };
}
/** §4.3 "A 'better' on G14 for #10 needs both rows to agree" (applied to any design whose tilt-servo count differs from the reference's). */
export function combineG14(rate, exposureVerdict, nTiltRef, nTiltVar) {
  // review fix: an unknown servo count (no servo roles, no P0 placement facts) is not "different" — it used to downgrade
  // every variant's "better" in --no-expand mode, where only ref / collective-shaft had a count
  if (!isFin(nTiltRef) || !isFin(nTiltVar)) return { ...rate, reasons: [...(rate.reasons || []), `exposure ${exposureVerdict}; N_tilt unknown (${nTiltVar} vs ${nTiltRef}): the two-row condition could not be checked`], nTiltUnknown: true };
  if (rate.verdict === 'better' && nTiltRef !== nTiltVar && exposureVerdict !== 'better') return { ...rate, verdict: 'tie', reasons: [...(rate.reasons || []), `rate-weighted exposure says ${exposureVerdict} (N_tilt ${nTiltVar} vs ${nTiltRef}): a "better" needs both rows → tie`], downgraded: true };
  return { ...rate, reasons: [...(rate.reasons || []), `exposure ${exposureVerdict}`] };
}
/** §4.4 requirements: ids failing for the variant and not for the reference. */
export function requirementFlags(refFail, varFail) {
  if (!Array.isArray(refFail) || !Array.isArray(varFail)) return { status: 'n/a', newFails: [], disqualifying: false };
  const r = new Set(refFail);
  const newFails = varFail.filter((x) => !r.has(x));
  return { status: newFails.length ? 'disqualifying unless fixed' : 'no requirement moves to fail', newFails, disqualifying: newFails.length > 0, refFail, varFail };
}

// ================================================================================================ paired uncertainty (§4.5)
const UNC_BETTER = { missionEnergyWh: 'low', enduranceMin: 'high', enduranceColdMin: 'high', cruisePowerW: 'low', hoverPowerW: 'low', tw: 'high', twBalanced: 'high', twBalancedWorst: 'high', vStall: 'low', mtow: 'low', transitionEnergyWh: 'low' };
/** Value of a metric in one design's draw result, or ±Infinity (infeasible, on the worse side), or null (missing). */
function drawValue(res, k) {
  if (!res) return null;
  const v = res.metrics?.[k];
  const worse = (UNC_BETTER[k] ?? 'low') === 'low' ? Infinity : -Infinity;
  if (res.feasible === false) return { v: worse, infeasible: true };
  return isFin(v) ? { v, infeasible: false } : { v: worse, infeasible: true };
}
/**
 * Paired percentage differences 100·(a/b − 1) over the draws (a = variant, b = ref). Infeasible: counted on the worse side
 * (variant infeasible → +∞ for low-better / −∞ for high-better; ref infeasible → the opposite); both infeasible → no
 * difference (counted in bothInfeasible). Returns { xs (finite or ±∞, per draw index or null), n, infeasibleA, infeasibleB, bothInfeasible }.
 */
export function pairedPctDiffs(draws, a, b, k) {
  const xs = [];
  let infA = 0, infB = 0, both = 0, missing = 0;
  const lowBetter = (UNC_BETTER[k] ?? 'low') === 'low';
  for (const d of draws) {
    const A = drawValue(d.results?.[a], k), B = drawValue(d.results?.[b], k);
    // a draw without a result for one of the two designs carries no difference; counted (review fix: was dropped silently)
    if (!A || !B) { missing++; xs.push(null); continue; }
    if (A.infeasible && B.infeasible) { both++; xs.push(null); continue; }
    if (A.infeasible) { infA++; xs.push(lowBetter ? Infinity : -Infinity); continue; }
    if (B.infeasible) { infB++; xs.push(lowBetter ? -Infinity : Infinity); continue; }
    if (B.v === 0) { missing++; xs.push(null); continue; }
    xs.push(100 * (A.v / B.v - 1));
  }
  return { xs, n: xs.filter((x) => x != null).length, infeasibleA: infA, infeasibleB: infB, bothInfeasible: both, missing };
}
/** Central interval at `level` (and 95 %) of the paired differences; nominal Δ from the u = null evaluation. */
export function pairInterval(study, a, b, k, level = PLAN.level, nDraws = null) {
  const draws = nDraws ? study.draws.slice(0, nDraws) : study.draws;
  const p = pairedPctDiffs(draws, a, b, k);
  const s = p.xs.filter((x) => x != null).sort((x, y) => x - y);
  const q = (1 - level) / 2;
  const na = study.nominal?.[a]?.metrics?.[k], nb = study.nominal?.[b]?.metrics?.[k];
  return { metric: k, n: p.n, draws: draws.length, infeasibleVariant: p.infeasibleA, infeasibleRef: p.infeasibleB, bothInfeasible: p.bothInfeasible, missingDraws: p.missing, nominalPct: isFin(na) && isFin(nb) && nb !== 0 ? 100 * (na / nb - 1) : null, medianPct: quantile7(s, 0.5), intervalPct: s.length ? [quantile7(s, q), quantile7(s, 1 - q)] : null, interval95Pct: s.length ? [quantile7(s, 0.025), quantile7(s, 0.975)] : null };
}
/** The stored summary numbers of a pair (uncertainty.json summary.placement.pairs), or null. */
function storedPair(study, a, k) {
  const p = (study?.summary?.placement?.pairs || []).find((x) => x.a === a);
  return p?.metrics?.[k] ?? null;
}

// ================================================================================================ data (results + membership)
export function readLines(file) {
  return fs.readFileSync(file, 'utf8').split('\n').filter((l) => l.trim()).map((l) => JSON.parse(l));
}
/**
 * Every run's membership in every group (key → [{ group, tags, scenario, design, method, trim, seed, env, mission,
 * modelForm, modelMod }]) from the campaign's run enumeration, joined to the lines by key. Iterates the expansion with
 * the line metrics loaded (G6 stage-2 plan flights expand from the stage-1 results). Returns { views, versionTag,
 * expandedKeys, matched, unmatchedLines, missingKeys, servoRoles }.
 */
export async function buildViews(lines, opts = {}) {
  const C = await import('../src/analysis/campaign.js');
  const { loadRoles } = await import('./campaign.js');
  let versionTag = opts.versionTag ?? null;
  if (!versionTag) { const { placementVersionTag } = await import('./placement-campaign.js'); versionTag = placementVersionTag(); }
  const byKey = new Map(lines.map((l) => [l.key, l]));
  const designs = [...C.PLACEMENT_DESIGNS];
  const { roles, servoRoles } = await loadRoles([...new Set([...designs, ...C.PLACEMENT_SENSITIVITY_DESIGNS])]);
  const ctx = C.makePlacementContext({ designs, seeds: opts.seeds ?? null, quick: !!opts.quick, versionTag, roles, servoRoles, cuts: opts.cuts ?? [] });
  for (const l of lines) if (l.metrics) ctx.results.set(l.key, { metrics: l.metrics, wallS: l.wallS });
  let specs = [], prev = -1;
  for (let i = 0; i < 8; i++) { specs = C.expandPlacement(ctx); if (specs.length === prev) break; prev = specs.length; }
  const views = [];
  for (const g of ctx.groups) {
    for (const s of C.P_GROUPS[g].expand(ctx)) {
      const l = byKey.get(s.key);
      views.push({ key: s.key, group: s.group, scenario: s.scenario, design: s.design, method: s.method, trim: s.trim ?? null, seed: s.seed ?? null, tags: s.tags || {}, env: s.env ?? null, mission: s.mission ?? null, modelForm: s.modelForm ?? null, modelMod: s.modelMod ?? null, faults: s.faults ?? null, metrics: l?.metrics ?? null, status: l?.status ?? null, lineGroup: l?.group ?? null });
    }
  }
  const expanded = new Set(specs.map((s) => s.key));
  const unmatchedLines = lines.filter((l) => !expanded.has(l.key)).length;
  const missingKeys = specs.filter((s) => !byKey.has(s.key) || !byKey.get(s.key).metrics).length;
  const nTilt = Object.fromEntries(Object.entries(servoRoles || {}).map(([d, sr]) => [d, (sr || []).filter((x) => x.role === 'tilt').length]));
  const grids = await campaignGrids(ctx);
  return { views, grids, versionTag, expandedKeys: expanded.size, matched: expanded.size - specs.filter((s) => !byKey.has(s.key)).length, unmatchedLines, missingKeys, nTilt, ref: C.PLACEMENT_REF_DESIGN, designs, sensitivityDesigns: [...C.PLACEMENT_SENSITIVITY_DESIGNS] };
}
/** Fallback membership: each line's own group and tags only (shared cells are then missing; reported). */
export function viewsFromLines(lines) {
  return lines.map((l) => ({ key: l.key, group: l.group, scenario: l.scenario, design: l.design, method: l.method, trim: l.trim ?? null, seed: l.seed ?? null, tags: l.tags || {}, env: l.env ?? null, mission: l.mission ?? null, modelForm: l.modelForm ?? null, modelMod: null, faults: l.faults ?? null, metrics: l.metrics ?? null, status: l.status ?? null, lineGroup: l.group }));
}

// ---- run success (D-G1, scoreRun) and criteria
let scoreRunFn = null;
async function loadScoreRun() { if (!scoreRunFn) ({ scoreRun: scoreRunFn } = await import('../src/sim/simulator.js')); return scoreRunFn; }
export function setScoreRun(f) { scoreRunFn = f; }
export const CRIT = Object.freeze({
  mission: (m) => (m.missionPass ?? m.pass) === true,
  hold: (m) => !m.crashed && m.finished === true && isFin(m.gustCtrlMaxM) && m.gustCtrlMaxM < PLAN.holdLimitM,
  safe: (m) => m.outcome === 'safe landing',
});
/** { primary, strict } success of one run's metrics for a criterion (null when the run is missing). */
export function success(m, crit) {
  if (!m) return { primary: null, strict: null };
  const sc = scoreRunFn ? scoreRunFn(m) : null;
  if (!sc) return { primary: false, strict: false };
  const p = !sc.invalid && !sc.limitViolation && !!crit(m);
  return { primary: p, strict: p && !sc.modelDomain, invalid: !!sc.invalid, modelDomain: !!sc.modelDomain };
}
/** Completed flight energy (finished, no crash, no quad-chute, no transition abort). */
export const completedWh = (m) => (m && m.finished && !m.crashed && !(m.quadChutes > 0) && !(m.aborts && m.aborts.length) && isFin(m.totalWh) ? m.totalWh : null);
const fired = (v) => !v.metrics || !Array.isArray(v.metrics.faults) || v.metrics.faults.every((f) => f.fired);
/**
 * D-G1 flags of the flights behind a flown energy Δ (reported, not used: neither §4.4 nor the generator's doneWh drops an
 * invalid / operational-limit / DOMAIN run from an energy mean; a non-zero invalid count must be read before the Δ is used).
 */
export function runFlagCounts(vs) {
  const o = { runs: 0, invalid: 0, limitViolation: 0, modelDomain: 0 };
  for (const v of uniq((vs || []).filter(Boolean))) { if (!v?.metrics) continue; o.runs++; const s = scoreRunFn ? scoreRunFn(v.metrics) : null; if (s?.invalid) o.invalid++; if (s?.limitViolation) o.limitViolation++; if (s?.modelDomain) o.modelDomain++; }
  return o;
}
/** PLAN D4 item 7: the counts reported next to a flown energy row. */
export const runFlagsTxt = (f) => `${f.runs} flight${f.runs === 1 ? '' : 's'}: ${f.invalid} invalid, ${f.limitViolation} limit-violation, ${f.modelDomain} model-domain (all in the mean, D4 item 7)`;

// ================================================================================================ verdict computation
const uniq = (vs) => { const m = new Map(); for (const v of vs) if (!m.has(v.key)) m.set(v.key, v); return [...m.values()]; };
function counts(vs, crit) {
  const c = { k: 0, n: 0, kS: 0, missing: 0 };
  for (const v of vs) { const s = success(v.metrics, crit); if (s.primary == null) { c.missing++; continue; } c.n++; if (s.primary) c.k++; if (s.strict) c.kS++; }
  return c;
}
function rateRow(id, label, refVs, varVs, crit, extra = {}) {
  const a = counts(uniq(refVs), crit), b = counts(uniq(varVs), crit);
  const prim = decidePassRate(a, b), strict = decidePassRate({ k: a.kS, n: a.n }, { k: b.kS, n: b.n });
  const r = robustVerdict(prim, strict);
  return { ...id, label, rule: 'rate', counts: { ref: a, var: b }, wilson: { ref: prim.ref, var: prim.var }, verdict: r.verdict, established: r.established, reasons: r.reasons, ...extra };
}
function cells(vs, crit, strict = false) {
  return uniq(vs).map((v) => { const s = success(v.metrics, crit); return { w: v.tags.w, dir: v.tags.dir, ok: strict ? s.strict : s.primary }; });
}
function envelopeRow(id, label, refVs, varVs, crit, winds) {
  const eR = envelopeOf(cells(refVs, crit), winds), eV = envelopeOf(cells(varVs, crit), winds);
  const sR = envelopeOf(cells(refVs, crit, true), winds), sV = envelopeOf(cells(varVs, crit, true), winds);
  const prim = decideEnvelopePair(eR, eV, winds), strict = decideEnvelopePair(sR, sV, winds);
  const r = robustVerdict(prim, strict);
  return { ...id, label, rule: 'envelope', winds, ref: eR.env, var: eV.env, refStrict: sR.env, varStrict: sV.env, complete: eR.complete && eV.complete, pooled: { ref: eR.pooled, var: eV.pooled }, verdict: r.verdict, established: r.established, reasons: r.reasons };
}
function contRow(id, label, refVs, varVs, pick, better = 'low') {
  const samp = (vs, strict) => uniq(vs).filter((v) => v.metrics).filter((v) => { const s = scoreRunFn ? scoreRunFn(v.metrics) : null; return !(s && s.invalid) && !(strict && s && s.modelDomain); }).map((v) => pick(v.metrics)).filter(isFin);
  const prim = decideContinuousPair(samp(refVs, false), samp(varVs, false), better), strict = decideContinuousPair(samp(refVs, true), samp(varVs, true), better);
  const r = robustVerdict(prim, strict);
  return { ...id, label, rule: 'continuous', better, ref: prim.ref ?? null, var: prim.var ?? null, rel: prim.rel ?? null, verdict: r.verdict, established: r.established, reasons: r.reasons, missing: uniq([...refVs, ...varVs]).filter((v) => !v.metrics).length };
}

/** Per-design accessor over the views. */
function indexViews(views, grids = null) {
  const by = (pred) => views.filter(pred);
  const trimOf = (d, part, group = 'P0') => views.find((v) => v.design === d && v.group === group && v.tags.part === part && v.method === 'trim')?.metrics ?? null;
  // the wind grid of an envelope group: the campaign's own grid definition (P_GROUPS[g].grid, passed by buildViews / main),
  // else the winds present in the views (review fix: a grid taken from the data alone silently dropped a wind whose runs were
  // all absent, e.g. G8's calm cells read with --no-expand, and the envelope then started at 3 m/s)
  const windsOf = (g) => (Array.isArray(grids?.[g]?.winds) ? [...grids[g].winds].sort((a, b) => a - b) : [...new Set(views.filter((x) => x.group === g).map((x) => x.tags.w))].filter((w) => w !== undefined).sort((a, b) => a - b));
  return { by, trimOf, windsOf };
}
/** The campaign's G8 / G9 grids (enumeration data, no decision logic). */
export async function campaignGrids(ctx = null) {
  const C = await import('../src/analysis/campaign.js');
  const c = ctx ?? C.makePlacementContext({ designs: [...C.PLACEMENT_DESIGNS], seeds: null, quick: false, versionTag: 'grid', cuts: [] });
  return { G8: C.P_GROUPS.G8.grid(c), G9: C.P_GROUPS.G9.grid(c) };
}

/** Primary metrics (§4.3) of one variant against the reference. */
function primaryRows(V, ref, v, study, nTilt, unc) {
  const out = [];
  const tR = V.trimOf(ref, 'trim-nominal'), tV = V.trimOf(v, 'trim-nominal');
  const energy = (id, label, unit, better, ucMetric, refVal, varVal, source, extra = {}) => {
    const deltaPct = extra.deltaPct ?? (isFin(refVal) && isFin(varVal) && refVal !== 0 ? 100 * (varVal / refVal - 1) : null);
    const u = unc(v, ucMetric);
    const dec = decideEnergyClass({ deltaPct, intervalPct: u?.intervalPct ?? null, nominalPct: u?.nominalPct ?? null, better });
    out.push({ id, label, unit, better, rule: 'energy', ref: refVal ?? null, var: varVal ?? null, deltaPct, intervalPct: u?.intervalPct ?? null, interval95Pct: u?.interval95Pct ?? null, nominalPct: u?.nominalPct ?? null, ucMetric, verdict: dec.verdict, literal: dec.literal ?? dec.verdict, ...(dec.literalReasons ? { literalReasons: dec.literalReasons } : {}), reasons: dec.reasons, flags: dec.flags, source, ...extra });
  };
  // 1. reference-mission energy, G6 at 15 °C: flown reference plan (seed 0)
  {
    // the generator's plan id is 'reference' (review fix: 'reference' first; 'reference-short' only if no 'reference' run exists)
    const pick = (d) => { const xs = V.by((x) => x.design === d && x.group === 'G6' && x.tags.part === 'verify'); return xs.find((x) => x.tags.plan === 'reference') ?? xs.find((x) => x.tags.plan === 'reference-short'); };
    const a = completedWh(pick(ref)?.metrics), b = completedWh(pick(v)?.metrics);
    if (isFin(a) && isFin(b)) energy('mission', 'Reference-mission energy (G6 flown reference plan, 15 °C)', 'Wh', 'low', 'missionEnergyWh', a, b, 'flown (G6 reference plan, seed 0)', { flownPairs: 1, flownRunFlags: runFlagCounts([pick(ref), pick(v)]) });
    else energy('mission', 'Reference-mission energy (G6 flown reference plan, 15 °C)', 'Wh', 'low', 'missionEnergyWh', tR?.missionEnergyWh, tV?.missionEnergyWh, `trim (flown reference plan ${!pick(ref)?.metrics || !pick(v)?.metrics ? 'missing' : 'not completed'} for ${[!isFin(a) ? 'ref' : null, !isFin(b) ? 'variant' : null].filter(Boolean).join(' and ')})`, { flownPairs: 0 });
  }
  // 2. endurance 15 °C (trim)
  energy('endurance', 'Endurance 15 °C (SKY3-001, trim)', 'min', 'high', 'enduranceMin', tR?.enduranceMin, tV?.enduranceMin, 'trim (P0)');
  // 3. cruise Wh/km at the design speed, G5 flown, paired seeds
  {
    const Vd = PLAN.designSpeed;
    const g5 = (d) => V.by((x) => x.design === d && x.group === 'G5' && x.tags.part === 'flown' && x.tags.V === Vd);
    const val = (m) => (completedWh(m) != null && isFin(m.cruiseW) ? m.cruiseW / (3.6 * Vd) : null);
    const R = new Map(uniq(g5(ref)).map((x) => [x.seed, val(x.metrics)]));
    const pairs = uniq(g5(v)).map((x) => [R.get(x.seed), val(x.metrics)]).filter(([a, b]) => isFin(a) && isFin(b));
    if (pairs.length) {
      const mr = mean(pairs.map((p) => p[0])), mv = mean(pairs.map((p) => p[1])), md = mean(pairs.map((p) => p[1] - p[0]));
      energy('whkm', `Cruise Wh/km at ${Vd} m/s (G5 flown)`, 'Wh/km', 'low', 'cruisePowerW', mr, mv, `flown (G5 ${Vd} m/s, ${pairs.length} paired seed${pairs.length === 1 ? '' : 's'})`, { deltaPct: 100 * md / mr, flownPairs: pairs.length, pairedDiffs: pairs.map((p) => p[1] - p[0]), flownRunFlags: runFlagCounts([...uniq(g5(ref)), ...uniq(g5(v))]) });
    } else {
      // no paired G5 flight at V_d (not exercised by the full campaign, D4 item 12): the generator's fallback order — the G5
      // trim sweep at V_d, then the P0 design-point cruise power
      const sweep = (d) => V.by((x) => x.design === d && x.group === 'G5' && x.method === 'trim' && x.tags.part === 'trim')[0]?.metrics?.rows?.find((r) => r.V === Vd)?.whPerKm;
      const t = (m) => (isFin(m?.cruiseW) ? m.cruiseW / (3.6 * Vd) : null);
      if (isFin(sweep(ref)) && isFin(sweep(v))) energy('whkm', `Cruise Wh/km at ${Vd} m/s (G5 flown)`, 'Wh/km', 'low', 'cruisePowerW', sweep(ref), sweep(v), `trim (G5 sweep at ${Vd} m/s; no paired G5 flights)`, { flownPairs: 0 });
      else energy('whkm', `Cruise Wh/km at ${Vd} m/s (G5 flown)`, 'Wh/km', 'low', 'cruisePowerW', t(tR), t(tV), 'trim (P0 design-point cruise power; no paired G5 flights or sweep)', { flownPairs: 0 });
    }
  }
  // 4. hover power, steady (trim)
  energy('hover', 'Hover power, steady (trim)', 'W', 'low', 'hoverPowerW', tR?.hoverW, tV?.hoverW, 'trim (P0)');
  // 5. G8 envelope
  {
    const g = (d) => V.by((x) => x.design === d && x.group === 'G8');
    const winds = V.windsOf('G8');
    out.push(envelopeRow({ id: 'g8' }, 'G8 wind envelope (transition mission; D-G1 mission success)', g(ref), g(v), CRIT.mission, winds));
  }
  // 6. G9 hold envelope at the SKY3-009b gust
  {
    const g = (d) => V.by((x) => x.design === d && x.group === 'G9' && x.tags.A === PLAN.g9Gust);
    const winds = V.windsOf('G9');
    out.push(envelopeRow({ id: 'g9' }, `G9 hover-hold limiting wind (< ${PLAN.holdLimitM} m controller hold, ${PLAN.g9Gust} m/s gust; SKY3-009b)`, g(ref), g(v), CRIT.hold, winds));
  }
  // 7. G12 hover / cruise motor failure
  const g12 = (d, cond) => V.by((x) => x.design === d && x.group === 'G12' && x.tags.cond === cond).filter(fired);
  out.push(rateRow({ id: 'g12h' }, 'G12 safe rate, motor failure in hover', g12(ref, 'fail hover'), g12(v, 'fail hover'), CRIT.safe));
  out.push(rateRow({ id: 'g12c' }, 'G12 safe rate, motor failure in cruise', g12(ref, 'fail cruise'), g12(v, 'fail cruise'), CRIT.safe));
  // 8. G14 pooled safe rate + rate-weighted tilt exposure
  {
    const g14 = (d, pred = () => true) => V.by((x) => x.design === d && x.group === 'G14' && pred(x.tags)).filter(fired);
    const row = rateRow({ id: 'g14' }, 'G14 safe rate (all servo-fault cases pooled)', g14(ref), g14(v), CRIT.safe);
    const jam = (d) => counts(uniq(g14(d, (t) => t.part === 'tilt-jam')), CRIT.safe);
    const cR = jam(ref), cV = jam(v);
    const eR = tiltExposure(nTilt[ref], cR.k, cR.n), eV = tiltExposure(nTilt[v], cV.k, cV.n);
    const ev = decideExposure(eR, eV).verdict;
    const comb = row.verdict === 'not established (model domain)' ? row : combineG14(row, ev, nTilt[ref], nTilt[v]);
    out.push({ ...comb, exposure: { ref: eR, var: eV, verdict: ev } });
  }
  return out;
}

/** Secondary pass-rate / envelope / continuous rows of one variant (scenario names follow the campaign rows for the diff). */
function secondaryRows(V, ref, v) {
  const rows = [];
  const G = (g, d, pred = () => true) => V.by((x) => x.group === g && x.design === d && pred(x.tags, x));
  const vals = (g, k, pred = () => true) => [...new Set(V.by((x) => x.group === g && pred(x.tags, x)).map((x) => x.tags[k]))].filter((x) => x !== undefined);
  const rate = (g, scenario, label, pred, crit = CRIT.mission, filt = (x) => x) => rows.push(rateRow({ group: g, scenario }, label, filt(G(g, ref, pred)), filt(G(g, v, pred)), crit));
  // G1 / G2 / G5 / G7 flown rows
  for (const kg of vals('G1', 'kg', (t) => t.part === 'flown')) rate('G1', `payload ${kg} kg flown`, `payload ${kg} kg, transition test`, (t) => t.part === 'flown' && t.kg === kg);
  for (const gr of vals('G2', 'gr', (t) => t.part === 'flown')) rate('G2', `growth +${Math.round(gr * 100)} % flown`, `empty mass +${Math.round(gr * 100)} %`, (t) => t.part === 'flown' && t.gr === gr);
  for (const Vs of vals('G5', 'V', (t) => t.part === 'flown')) rate('G5', `${Vs} m/s flown`, `${Vs} m/s, transition test (60 s cruise) calm`, (t) => t.part === 'flown' && t.V === Vs);
  const corners = [...new Map(V.by((x) => x.group === 'G7' && x.tags.part === 'flown').map((x) => [`${x.tags.T}|${x.tags.h}`, [x.tags.T, x.tags.h]])).values()];
  for (const [T, h] of corners) rate('G7', `${T} °C ${h} m flown`, `${T} °C ${h} m, transition test`, (t) => t.part === 'flown' && t.T === T && t.h === h);
  // G8 per wind, envelope, continuous
  const w8 = V.windsOf('G8');
  for (const w of w8) rate('G8', `${w} m/s`, `${w} m/s, all directions × seeds`, (t) => t.w === w);
  rows.push(envelopeRow({ group: 'G8', scenario: 'envelope' }, 'wind envelope (≥ 2/3 from every direction)', G('G8', ref), G('G8', v), CRIT.mission, w8));
  for (const w of w8.filter((x) => x === 6.5 || x === 10)) rows.push(contRow({ group: 'G8', scenario: `${w} m/s alt loss` }, `${w} m/s: worst transition altitude loss`, G('G8', ref, (t) => t.w === w), G('G8', v, (t) => t.w === w), (m) => m.altLossMax));
  for (const w of w8.filter((x) => x === 6.5)) rows.push(contRow({ group: 'G8', scenario: `${w} m/s touchdown` }, `${w} m/s: worst touchdown speed (SKY3-020)`, G('G8', ref, (t) => t.w === w), G('G8', v, (t) => t.w === w), (m) => m.tdWorstSpeed));
  // §4.3 secondary "back-transition altitude loss" (+ back-transition time, LB-5 / SP-5 / SW-5): G8 calm and 6.5 m/s
  for (const w of w8.filter((x) => x === 0 || x === 6.5)) {
    rows.push(contRow({ group: 'G8', scenario: `${w} m/s back alt loss`, extra: true }, `${w === 0 ? 'calm' : `${w} m/s`}: back-transition altitude loss`, G('G8', ref, (t) => t.w === w), G('G8', v, (t) => t.w === w), (m) => m.backAltLoss));
    rows.push(contRow({ group: 'G8', scenario: `${w} m/s back time`, extra: true }, `${w === 0 ? 'calm' : `${w} m/s`}: back-transition time`, G('G8', ref, (t) => t.w === w), G('G8', v, (t) => t.w === w), (m) => m.backDur));
  }
  // G9 envelopes per gust, continuous hold errors, hold-all rate
  const w9 = V.windsOf('G9');
  for (const A of vals('G9', 'A').sort((a, b) => a - b)) rows.push(envelopeRow({ group: 'G9', scenario: `gust ${A} envelope` }, `max wind for < 2 m controller hold, gust ${A} m/s`, G('G9', ref, (t) => t.A === A), G('G9', v, (t) => t.A === A), CRIT.hold, w9));
  for (const [w, A] of [[6.5, 3.5], [10, 3.5], [6.5, 6]]) {
    if (!G('G9', ref, (t) => t.w === w && t.A === A).length) continue;
    rows.push(contRow({ group: 'G9', scenario: `${w}+${A} hold` }, `${w} m/s + ${A} m/s gust: controller hold error (crashed runs excluded)`, G('G9', ref, (t) => t.w === w && t.A === A), G('G9', v, (t) => t.w === w && t.A === A), (m) => (m.crashed ? null : m.gustCtrlMaxM)));
  }
  rate('G9', 'hold all', 'hold < 2 m (controller), all conditions', () => true, CRIT.hold);
  // G10
  for (const L of vals('G10', 'L')) {
    rate('G10', `${L}`, `turbulence ${L}`, (t) => t.L === L);
    rows.push(contRow({ group: 'G10', scenario: `${L} alt loss` }, `turbulence ${L}: worst transition altitude loss`, G('G10', ref, (t) => t.L === L), G('G10', v, (t) => t.L === L), (m) => m.altLossMax));
  }
  // G11 (joint draws dropped, D2 10.3)
  const plants = vals('G11', 'case', (t) => t.part === 'plant');
  for (const p of plants) rate('G11', p, `plant ${p}`, (t) => t.case === p);
  if (plants.length > 1) rate('G11', 'all mismatch', 'all plant perturbations pooled', (t) => t.part === 'plant');
  for (const sn of vals('G11', 'case', (t) => t.part === 'sensors')) rate('G11', sn, sn, (t) => t.case === sn);
  // G12 per condition (fired only) + all motor failures
  for (const c of vals('G12', 'cond')) rate('G12', c, `${c}: every rotor × env × seeds`, (t) => t.cond === c, CRIT.safe, (xs) => xs.filter(fired));
  rate('G12', 'all motor failures', 'motor failure, all phases pooled', (t) => String(t.cond).startsWith('fail'), CRIT.safe, (xs) => xs.filter(fired));
  // G14 pooled + per part (fired only)
  rate('G14', 'servo faults pooled', 'all placement G14 cases pooled', () => true, CRIT.safe, (xs) => xs.filter(fired));
  for (const part of ['surface', 'tilt-jam', 'tilt-slow']) if (G('G14', ref, (t) => t.part === part).length) rate('G14', `servo ${part}`, `${part} cases`, (t) => t.part === part, CRIT.safe, (xs) => xs.filter(fired));
  return rows;
}

/** Strike-exposure / contact counts of a design's flown primary runs (must be 0 by the F7 clip). */
function strikeOf(V, d, groups = null) {
  const vs = uniq(V.by((x) => x.design === d && x.method === 'flown' && (groups ? groups.includes(x.group) : x.group !== 'S')));
  const o = { runs: 0, exposureRuns: 0, contactRuns: 0, timeBeyondStrikeS: 0, timeBeyondContactS: 0, minTiltDeg: null };
  for (const x of vs) {
    const ps = x.metrics?.limitExposure?.propStrike;
    if (!x.metrics) continue;
    o.runs++;
    if (!ps) continue;
    for (const s of ps.servos || []) if (isFin(s.minDeg)) o.minTiltDeg = o.minTiltDeg == null ? s.minDeg : Math.min(o.minTiltDeg, s.minDeg);
    if ((ps.timeBeyondStrikeS || 0) > 0) { o.exposureRuns++; o.timeBeyondStrikeS += ps.timeBeyondStrikeS; }
    if ((ps.timeBeyondContactS || 0) > 0) { o.contactRuns++; o.timeBeyondContactS += ps.timeBeyondContactS; }
  }
  return o;
}

// ================================================================================================ hypotheses (§3.4)
const isOneOf = (v, xs) => xs.includes(v);
/**
 * Hypothesis outcome from rule-decided rows. want: accepted verdicts per row (e.g. ['worse'], ['tie'], ['better', 'tie']).
 * confirmed: every row in its accepted set; refuted: any row decided outside its set; inconclusive: otherwise (a row is
 * inconclusive / not established / n/a / no interval).
 */
export function ruleOutcome(items) {
  if (!items.length) return 'pending';
  // a stated size (e.g. WB-3 "a tie (|Δ| < 1 %)"): §4.4 "A 'size' is met when the measured value falls on the stated side
  // and the stated decision rule calls it" — a called class with the measured |Δ| on the wrong side of the size does not
  // confirm (review fix: a tie from an interval that includes 0 with |Δ| ≥ 1 % confirmed WB-3)
  const sizeOk = (x) => !isFin(x.maxAbsDeltaPct) || (isFin(x.deltaPct) && Math.abs(x.deltaPct) < x.maxAbsDeltaPct);
  if (items.some((x) => DECIDED.has(x.verdict) && (!x.want.includes(x.verdict) || !sizeOk(x)))) return 'refuted';
  if (items.every((x) => x.want.includes(x.verdict))) return 'confirmed';
  if (items.some((x) => x.verdict === 'n/a')) return 'pending (data missing)';
  return 'inconclusive';
}
/** Value-only item (no §4.4 rule): direction of the measured change vs the stated one. */
export function valueOutcome(measured, expectSign) {
  if (!isFin(measured)) return 'pending (data missing)';
  if (expectSign === 0) return 'reported';
  return sgn(measured) === expectSign ? 'value-only: direction consistent' : 'value-only: direction NOT consistent';
}
function hypotheses(R, V, ref) {
  const P = (v, id) => R.variants[v]?.primary.find((x) => x.id === id) ?? { verdict: 'n/a' };
  const S = (v, g, sc) => R.variants[v]?.secondary.find((x) => x.group === g && x.scenario === sc) ?? { verdict: 'n/a' };
  const X = (v, id) => R.variants[v]?.extra?.[id] ?? { verdict: 'n/a' };
  const mg = (d) => V.trimOf(d, 'margins');
  const tn = (d) => V.trimOf(d, 'trim-nominal');
  const pf = (d) => V.trimOf(d, 'placement');
  const relPct = (a, b) => (isFin(a) && isFin(b) && b !== 0 ? 100 * (a / b - 1) : null);
  const H = [];
  const rule = (id, v, text, items, extra = {}) => H.push({ id, variant: v, text, kind: 'rule', rows: items.map((x) => ({ row: x.row, verdict: x.verdict, want: x.want, deltaPct: x.deltaPct ?? null, ...(isFin(x.maxAbsDeltaPct) ? { maxAbsDeltaPct: x.maxAbsDeltaPct, sizeMet: isFin(x.deltaPct) && Math.abs(x.deltaPct) < x.maxAbsDeltaPct } : {}) })), outcome: ruleOutcome(items), ...extra });
  const value = (id, v, text, measured, expectSign, shown, extra = {}) => H.push({ id, variant: v, text, kind: 'value-only', measured: shown, outcome: valueOutcome(measured, expectSign), ...extra });
  const outside = (id, v, text, by) => H.push({ id, variant: v, text, kind: 'outside', decidedBy: by, outcome: 'decided by the §5 structures / rubric report' });
  const pr = (v, id, want) => { const p = P(v, id); return { row: `primary ${id}`, verdict: p.verdict, want, deltaPct: p.deltaPct ?? null }; };
  const sr = (v, g, sc, want) => ({ row: `${g} ${sc}`, verdict: S(v, g, sc).verdict, want });
  const xr = (v, id, want, label) => { const x = X(v, id); return { row: label ?? id, verdict: x.verdict, want, deltaPct: x.deltaPct ?? null }; };
  const auth = (d, ax) => mg(d)?.hoverNominal?.[ax];
  const W = 'tilt-2p2@';
  const v1 = `${W}wingtip-tilt`, v2 = `${W}wide-booms`, v3 = `${W}long-front-arm`, v4 = `${W}short-pods`, v5 = `${W}underslung-lift`, v6 = `${W}canted-lift`, v7 = `${W}low-boom`, v8 = `${W}swap-pusher`, v9 = `${W}tailboom-bars`, v10 = `${W}collective-shaft`;
  // #1
  rule('WT-1', v1, 'cruise power at 17 m/s and reference-mission energy: small worse or worse (base model); the swirl claim is a sensitivity, never a primary verdict', [pr(v1, 'whkm', ['small worse', 'worse']), pr(v1, 'mission', ['small worse', 'worse'])], { note: 'aero claim (Δ shrinks by ≥ 1.5 pt with E10 on in both): see sensitivities.swirl (reported, conditional on the swirl model)' });
  rule('WT-2', v1, 'hover power worse by > 3 %', [pr(v1, 'hover', ['worse'])]);
  rule('WT-3', v1, 'G9 hover-hold limiting wind ≥ the reference (better or tie); hover yaw authority ×2.5 (value-only)', [pr(v1, 'g9', ['better', 'tie'])], { valueOnly: { yawAuthorityRatio: isFin(auth(v1, 'yaw')) && isFin(auth(ref, 'yaw')) ? r4(auth(v1, 'yaw') / auth(ref, 'yaw')) : null, expected: 2.5 } });
  rule('WT-4', v1, 'G8 wind envelope tie or worse', [pr(v1, 'g8', ['tie', 'worse'])]);
  rule('WT-5', v1, 'G12 cruise FRONT-motor-out survival ≤ the reference (worse or tie); rudder / motor-out ratio 0.79 (value-only)', [xr(v1, 'g12cFront', ['worse', 'tie'], 'G12 fail cruise, tilt rotors only')], { valueOnly: { motorOut: mg(v1)?.motorOut ?? null }, note: 'wingtip-tilt-fin (the WT-5 fix sensitivity) was not run (no registry entry; PLAN D2 10.4)' });
  value('WT-6', v1, 'hover collective authority below the 0.8 g floor → flagged "limited"', isFin(mg(v1)?.hoverNominal?.collectiveG) ? 0.8 - mg(v1).hoverNominal.collectiveG : null, 1, { collectiveG: mg(v1)?.hoverNominal?.collectiveG ?? null, floor: 0.8 });
  outside('WT-7', v1, 'wing-root bending ×2, tip twist, whirl-flutter flag', 'structures (§5.3, §4.4 Structures)');
  outside('WT-8', v1, 'manufacturability worse by ≥ 5 points', 'rubric (§5.6, §4.4 Manufacturability)');
  // #2
  value('WB-1', v2, 'hover yaw authority +34 %, roll +11 %', relPct(auth(v2, 'yaw'), auth(ref, 'yaw')), 1, { yawPct: r4(relPct(auth(v2, 'yaw'), auth(ref, 'yaw'))), rollPct: r4(relPct(auth(v2, 'roll'), auth(ref, 'roll'))) });
  value('WB-2', v2, 'static margin +3.4 pt (F3 tail confound)', isFin(tn(v2)?.staticMarginPct) && isFin(tn(ref)?.staticMarginPct) ? tn(v2).staticMarginPct - tn(ref).staticMarginPct : null, 1, { smPt: isFin(tn(v2)?.staticMarginPct) && isFin(tn(ref)?.staticMarginPct) ? r4(tn(v2).staticMarginPct - tn(ref).staticMarginPct) : null });
  rule('WB-3', v2, 'energy, hover and cruise a tie (|Δ| < 1 %)', [pr(v2, 'mission', ['tie']), pr(v2, 'hover', ['tie']), pr(v2, 'whkm', ['tie'])].map((x) => ({ ...x, maxAbsDeltaPct: PLAN.tieFloorPct })), { note: 'stated size |Δ| < 1 %: a tie from an interval that includes 0 with |Δ| ≥ 1 % does not meet it (§4.4 "size")' });
  rule('WB-4', v2, 'G9 hold ≥ the reference; G12 cruise motor-out a tie', [pr(v2, 'g9', ['better', 'tie']), pr(v2, 'g12c', ['tie'])]);
  outside('WB-5', v2, 'wing root-joint moment rises; transport 3 layers / 440 mm passes', `structures (§5.5) + transport (P0: ${pf(v2)?.transportSummary ?? 'n/a'})`);
  // #3
  rule('LA-1', v3, 'moment-balanced T/W +7.8 % (better), worst corner +0.11 (better)', [xr(v3, 'twBalanced', ['better'], 'balanced T/W (trim, energy rule)'), xr(v3, 'twBalancedWorst', ['better'], 'balanced worst corner T/W (trim, energy rule)')]);
  rule('LA-2', v3, 'energy a tie', [pr(v3, 'mission', ['tie'])]);
  value('LA-3', v3, 'hover pitch authority −7 %', relPct(auth(v3, 'pitch'), auth(ref, 'pitch')), -1, { pitchPct: r4(relPct(auth(v3, 'pitch'), auth(ref, 'pitch'))) });
  {
    // review fix: the G7 part was not booked (LA-4 read "confirmed" on the two-sided G12 row alone)
    const hh = (d) => V.by((x) => x.design === d && x.group === 'G7' && x.method === 'trim' && x.tags.T === 40 && x.tags.h === 3000)[0]?.metrics ?? null;
    const g7 = relPct(hh(v3)?.twBalanced, hh(ref)?.twBalanced);
    rule('LA-4', v3, 'G7 hot/high balanced T/W margin improves (trim, value-only); G12 hover motor-out two-sided (reported)', [pr(v3, 'g12h', ['better', 'tie', 'worse'])], { note: 'two-sided: any decided G12 class is consistent; the G7 hot/high (40 °C, 3000 m) balanced T/W is a trim value without a paired interval (value-only, valueOnlyOutcome)', valueOnly: { g7HotHighTwBalancedPct: r4(g7), ref: hh(ref)?.twBalanced ?? null, var: hh(v3)?.twBalanced ?? null }, valueOnlyOutcome: valueOutcome(g7, 1) });
  }
  outside('LA-5', v3, 'front cantilever bending +16 %, f1 −20 %', 'structures');
  // #4
  {
    // review fix: SP-1's placement credit ("only the x-shift part: tie or small worse") was not shown with the item
    const sTrim = (d) => V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'trim' && x.tags.part === 'trim-nominal')[0]?.metrics ?? null;
    const p18 = sTrim(`${W}prop-18x11-x070`), spT = tn(v4), rT = tn(ref);
    const xShift = relPct(spT?.hoverW, p18?.hoverW), propPart = relPct(p18?.hoverW, rT?.hoverW);
    rule('SP-1', v4, 'hover power better by > 3 % (attributed to the 18x11 prop; the placement is credited only with the x-shift part: tie or small worse)', [pr(v4, 'hover', ['better'])], { valueOnly: { propPartHoverPct: r4(propPart), xShiftPartHoverPct: r4(xShift), expectedXShift: 'tie or small worse (trim only, no paired interval: value-only)' }, valueOnlyOutcome: !isFin(xShift) ? 'pending (data missing)' : xShift > -PLAN.tieFloorPct && xShift <= PLAN.smallMaxPct ? 'value-only: x-shift part consistent (tie or small worse by size)' : 'value-only: x-shift part NOT consistent' });
  }
  rule('SP-2', v4, 'cruise power small worse; reference-mission energy a tie', [pr(v4, 'whkm', ['small worse']), pr(v4, 'mission', ['tie'])]);
  rule('SP-3', v4, 'T/W +7 % (better), balanced worst corner +0.17 (better); SKY3-009a warn', [xr(v4, 'tw', ['better'], 'T/W (trim, energy rule)'), xr(v4, 'twBalancedWorst', ['better'], 'balanced worst corner (trim, energy rule)')], { valueOnly: { reqWarn: tn(v4)?.reqWarn ?? null } });
  rule('SP-4', v4, 'G9 side-wind hold flagged (two-sided; side-wind hover trim infeasible in screening)', [pr(v4, 'g9', ['better', 'tie', 'worse'])], { valueOnly: { windOk: tn(v4)?.windOk ?? null, windSideMargin: tn(v4)?.windSideMargin ?? null } });
  rule('SP-5', v4, 'back-transition time and altitude loss a tie (−14° clip)', [sr(v4, 'G8', '0 m/s back time', ['tie']), sr(v4, 'G8', '0 m/s back alt loss', ['tie']), sr(v4, 'G8', '6.5 m/s back time', ['tie']), sr(v4, 'G8', '6.5 m/s back alt loss', ['tie'])]);
  outside('SP-6', v4, 'front boom f1 +33 %, bending reserve 2.7 → 3.5 (better)', 'structures');
  outside('SP-7', v4, 'rubric tie or better (M claim with SP-6)', 'rubric');
  // #5
  rule('UL-1', v5, 'hover power tie or small better (P claim confirmed only on "small better")', [pr(v5, 'hover', ['tie', 'small better'])], { pClaim: P(v5, 'hover').verdict === 'small better' ? 'confirmed' : DECIDED.has(P(v5, 'hover').verdict) ? 'not confirmed' : 'undecided' });
  rule('UL-2', v5, 'mission energy a tie', [pr(v5, 'mission', ['tie'])]);
  value('UL-3', v5, 'ground clearance 310 → 150 mm (still > 50 mm)', isFin(tn(v5)?.clearanceGroundMm) && isFin(tn(ref)?.clearanceGroundMm) ? tn(v5).clearanceGroundMm - tn(ref).clearanceGroundMm : null, -1, { groundMm: tn(v5)?.clearanceGroundMm ?? null, refGroundMm: tn(ref)?.clearanceGroundMm ?? null });
  // #6
  value('CL-1', v6, 'hover yaw authority +11 % (rate-limited yaw acceleration +41 %: not computed by the campaign)', relPct(auth(v6, 'yaw'), auth(ref, 'yaw')), 1, { yawPct: r4(relPct(auth(v6, 'yaw'), auth(ref, 'yaw'))), note: 'D1 item 3: with the F7 clip the yaw fraction is limited by the back-tilt range' });
  rule('CL-2', v6, 'hover power small worse (if the interval excludes 0); mission a tie', [pr(v6, 'hover', ['small worse']), pr(v6, 'mission', ['tie'])]);
  rule('CL-3', v6, 'G12 hover motor-out survival ≥ the reference (better or tie)', [pr(v6, 'g12h', ['better', 'tie'])]);
  value('CL-4', v6, 'two mirrored wedges; ground clearance 266 mm', isFin(tn(v6)?.clearanceGroundMm) && isFin(tn(ref)?.clearanceGroundMm) ? tn(v6).clearanceGroundMm - tn(ref).clearanceGroundMm : null, -1, { groundMm: tn(v6)?.clearanceGroundMm ?? null });
  // #7
  {
    const fr = pf(v7)?.strikeFreeRange, rr = pf(ref)?.strikeFreeRange;
    value('LB-1', v7, 'strike-free range −28…95°, 13° more back-tilt than the clipped reference', Array.isArray(fr) && Array.isArray(rr) ? rr[0] - fr[0] : null, 1, { strikeFreeRange: fr ?? null, refStrikeFreeRange: rr ?? null, moreBackTiltDeg: Array.isArray(fr) && Array.isArray(rr) ? rr[0] - fr[0] : null, expectedDeg: 13 });
  }
  rule('LB-2', v7, 'hover, cruise and mission energy small worse (+1.7 % each)', [pr(v7, 'hover', ['small worse']), pr(v7, 'whkm', ['small worse']), pr(v7, 'mission', ['small worse'])]);
  value('LB-3', v7, 'cruise-pose prop-to-boom clearance 18 mm (> 15 mm)', isFin(tn(v7)?.clearanceStructMm) ? tn(v7).clearanceStructMm - 15 : null, 1, { clearanceStructMm: tn(v7)?.clearanceStructMm ?? null });
  outside('LB-4', v7, 'taller posts: whirl screen / 1P flag; transport 3 layers 330 mm; ground clearance 260 mm', `structures + P0 (transport ${pf(v7)?.transportSummary ?? 'n/a'})`);
  {
    const items = [sr(v7, 'G8', '0 m/s back time', ['tie', 'better']), sr(v7, 'G8', '0 m/s back alt loss', ['tie', 'better']), sr(v7, 'G8', '6.5 m/s back time', ['tie', 'better']), sr(v7, 'G8', '6.5 m/s back alt loss', ['tie', 'better']), pr(v7, 'g8', ['tie', 'better'])];
    const pClaim = items.some((x) => x.verdict === 'better') ? 'confirmed' : items.every((x) => DECIDED.has(x.verdict)) ? 'not confirmed' : 'undecided';
    rule('LB-5', v7, 'back-transition time and altitude loss tie or small better vs the clipped reference; G8 envelope a tie (P claim confirmed only if LB-5 or the G8 envelope calls a difference)', items, { pClaim });
  }
  outside('LB-6', v7, 'rubric criterion 9 better (+0.8), total a tie', 'rubric');
  // #8
  rule('SW-1', v8, 'cruise power, mission energy small better and endurance small better; the interval includes the pusher-wake input', [pr(v8, 'whkm', ['small better']), pr(v8, 'mission', ['small better']), pr(v8, 'endurance', ['small better'])]);
  rule('SW-2', v8, 'hover power small better (−2.1 %)', [pr(v8, 'hover', ['small better'])]);
  value('SW-3', v8, 'hover yaw authority +23 %, pitch +20 %', relPct(auth(v8, 'yaw'), auth(ref, 'yaw')), 1, { yawPct: r4(relPct(auth(v8, 'yaw'), auth(ref, 'yaw'))), pitchPct: r4(relPct(auth(v8, 'pitch'), auth(ref, 'pitch'))) });
  value('SW-4', v8, 'static margin +3.7 pt', isFin(tn(v8)?.staticMarginPct) && isFin(tn(ref)?.staticMarginPct) ? tn(v8).staticMarginPct - tn(ref).staticMarginPct : null, 1, { smPt: isFin(tn(v8)?.staticMarginPct) && isFin(tn(ref)?.staticMarginPct) ? r4(tn(v8).staticMarginPct - tn(ref).staticMarginPct) : null });
  rule('SW-5', v8, 'G8 envelope and back-transition altitude loss two-sided (reported)', [pr(v8, 'g8', ['better', 'tie', 'worse']), sr(v8, 'G8', '6.5 m/s back alt loss', ['better', 'tie', 'worse'])], { note: 'no direction predicted: any decided class is consistent' });
  outside('SW-6', v8, 'ground clearance 170 mm, front-stub resonance flag, transport 11 pieces / 344 mm', `structures + P0 (ground ${tn(v8)?.clearanceGroundMm ?? 'n/a'} mm, transport ${pf(v8)?.transportSummary ?? 'n/a'})`);
  outside('SW-7', v8, 'rubric better by ≥ 5 points (M claim)', 'rubric');
  // #9
  rule('TB-1', v9, 'energy a tie (hover −0.5 %)', [pr(v9, 'mission', ['tie']), pr(v9, 'hover', ['tie'])]);
  value('TB-2', v9, 'static margin a tie (15.4 %)', isFin(tn(v9)?.staticMarginPct) && isFin(tn(ref)?.staticMarginPct) ? tn(v9).staticMarginPct - tn(ref).staticMarginPct : null, 0, { smPt: isFin(tn(v9)?.staticMarginPct) && isFin(tn(ref)?.staticMarginPct) ? r4(tn(v9).staticMarginPct - tn(ref).staticMarginPct) : null });
  outside('TB-3', v9, 'rubric better by ≥ 5 points', 'rubric');
  outside('TB-4', v9, 'rear-stub resonance flag', 'structures');
  value('TB-5', v9, 'hover yaw authority +10 %', relPct(auth(v9, 'yaw'), auth(ref, 'yaw')), 1, { yawPct: r4(relPct(auth(v9, 'yaw'), auth(ref, 'yaw'))) });
  // #10
  value('CS-1', v10, 'tilt actuators 2 → 1', isFin(pf(v10)?.nTiltServos) && isFin(pf(ref)?.nTiltServos) ? pf(v10).nTiltServos - pf(ref).nTiltServos : null, -1, { nTiltServos: pf(v10)?.nTiltServos ?? null, ref: pf(ref)?.nTiltServos ?? null });
  rule('CS-2', v10, 'hover power worse (> 3 %), mission energy worse', [pr(v10, 'hover', ['worse']), pr(v10, 'mission', ['worse'])]);
  value('CS-3', v10, 'hover roll authority −21 %, yaw −4 %', relPct(auth(v10, 'roll'), auth(ref, 'roll')), -1, { rollPct: r4(relPct(auth(v10, 'roll'), auth(ref, 'roll'))), yawPct: r4(relPct(auth(v10, 'yaw'), auth(ref, 'yaw'))) });
  rule('CS-4', v10, 'G14 tilt-servo jams: transition-phase survival per jam ≥ the reference (better or tie); rate-weighted exposure reported', [xr(v10, 'g14TransitionJam', ['better', 'tie'], 'G14 tilt jam, front / back phases')], { valueOnly: { exposure: R.variants[v10]?.primary.find((x) => x.id === 'g14')?.exposure ?? null } });
  outside('CS-6', v10, 'rubric better by ≥ 5 points (the selection claim)', 'rubric');
  rule('CS-5', v10, 'G9 hold a tie or worse', [pr(v10, 'g9', ['tie', 'worse'])]);
  return H;
}

/** Extra rows the hypotheses need (trim T/W energy-rule rows, G12 front-motor cruise subset, G14 transition-phase jams). */
function extraRows(V, ref, v, unc) {
  const out = {};
  const tR = V.trimOf(ref, 'trim-nominal'), tV = V.trimOf(v, 'trim-nominal');
  for (const [k, uk] of [['tw', 'tw'], ['twBalanced', 'twBalanced'], ['twBalancedWorst', 'twBalancedWorst']]) {
    const a = tR?.[k], b = tV?.[k];
    const deltaPct = isFin(a) && isFin(b) && a ? 100 * (b / a - 1) : null;
    const u = unc(v, uk);
    out[k] = { id: k, rule: 'energy', ref: a ?? null, var: b ?? null, deltaPct, intervalPct: u?.intervalPct ?? null, nominalPct: u?.nominalPct ?? null, ...decideEnergyClass({ deltaPct, intervalPct: u?.intervalPct ?? null, nominalPct: u?.nominalPct ?? null, better: 'high' }) };
  }
  const tiltRole = (x) => x.tags.role === 'tilt' || /tilt/i.test(String(x.tags.name || ''));
  const g12 = (d) => V.by((x) => x.design === d && x.group === 'G12' && x.tags.cond === 'fail cruise' && tiltRole(x)).filter(fired);
  out.g12cFront = rateRow({ id: 'g12cFront' }, 'G12 fail cruise, tilt (cruise-running) rotors only', g12(ref), g12(v), CRIT.safe);
  const jam = (d) => V.by((x) => x.design === d && x.group === 'G14' && x.tags.part === 'tilt-jam' && /^(front|back)/.test(String(x.tags.at))).filter(fired);
  out.g14TransitionJam = rateRow({ id: 'g14TransitionJam' }, 'G14 tilt jam in the front / back transition', jam(ref), jam(v), CRIT.safe);
  return out;
}

// ================================================================================================ sensitivities (reported)
function sensitivities(V, ref, unc) {
  const W = 'tilt-2p2@';
  const out = { notes: [] };
  const tn = (d, group = null) => V.by((x) => x.design === d && x.method === 'trim' && x.trim?.kind === 'design' && !x.modelForm && (group ? x.group === group : true) && (x.tags.part === 'trim-nominal'))[0]?.metrics ?? null;
  const dl = (a, b) => (isFin(a) && isFin(b) && a ? r4(100 * (b / a - 1)) : null);
  // ref-asbuilt (F7 link)
  {
    const ab = `${W}ref-asbuilt`, sv = (base) => V.by((x) => x.group === 'S' && x.design === ab && x.tags.base === base);
    const winds8 = V.windsOf('G8'), winds9 = V.windsOf('G9');
    const noStrike = (crit) => (m) => { const sc = scoreRunFn ? scoreRunFn(m) : null; if (!sc || sc.invalid) return false; const lim = (m.reasons || []).filter((r) => r.category === 'operational-limit' || (r.category === 'mission' && r.name === 'load')).map((r) => r.name); return lim.every((n) => n === 'prop-strike') && !!crit(m); };
    const env = (vs, crit, winds) => envelopeOf(uniq(vs).map((x) => ({ w: x.tags.w, dir: x.tags.dir, ok: x.metrics ? success(x.metrics, crit).primary : null })), winds);
    const envRaw = (vs, okf, winds) => envelopeOf(uniq(vs).map((x) => ({ w: x.tags.w, dir: x.tags.dir, ok: x.metrics ? okf(x.metrics) : null })), winds);
    const g8R = V.by((x) => x.group === 'G8' && x.design === ref), g8A = sv('G8');
    const g9R = V.by((x) => x.group === 'G9' && x.design === ref && x.tags.A === PLAN.g9Gust), g9A = sv('G9').filter((x) => x.tags.A === PLAN.g9Gust);
    const c12 = (vs, cond) => counts(uniq(vs.filter((x) => x.tags.cond === cond).filter(fired)), CRIT.safe);
    const g6 = (vs) => completedWh(vs.find((x) => x.tags.part === 'verify' && /^reference/.test(String(x.tags.plan)))?.metrics);
    out.refAsbuilt = {
      g8Envelope: { ref: env(g8R, CRIT.mission, winds8).env, asbuilt: env(g8A, CRIT.mission, winds8).env, asbuiltComplete: env(g8A, CRIT.mission, winds8).complete },
      g8EnvelopeNoStrikeLimit: { ref: envRaw(g8R, noStrike(CRIT.mission), winds8).env, asbuilt: envRaw(g8A, noStrike(CRIT.mission), winds8).env },
      g9Envelope: { ref: env(g9R, CRIT.hold, winds9).env, asbuilt: env(g9A, CRIT.hold, winds9).env },
      g12: Object.fromEntries(['fail hover', 'degrade 50% hover'].map((c) => [c, { ref: c12(V.by((x) => x.group === 'G12' && x.design === ref), c), asbuilt: c12(sv('G12'), c) }])),
      g6ReferenceWh: { ref: g6(V.by((x) => x.group === 'G6' && x.design === ref)), asbuilt: g6(sv('G6')) },
      strike: { ref: strikeOf(V, ref), asbuilt: strikeOf(V, ab, ['S']) },
    };
  }
  // E10 swirl: on for the reference and every tractor design together
  {
    const sw = (d, part, pred = () => true) => V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'swirl' && x.tags.swirl === 'on' && x.tags.part === part && pred(x.tags));
    const offTrim = (d) => tn(d, 'P0') ?? V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'swirl' && x.tags.swirl === 'off')[0]?.metrics ?? null;
    const offG5 = (d, Vs) => V.by((x) => x.group === 'G5' && x.design === d && x.tags.part === 'flown' && x.tags.V === Vs && x.seed === 0)[0]?.metrics ?? null;
    const designs = [...new Set(V.by((x) => x.group === 'S' && x.tags.sens === 'swirl').map((x) => x.design))];
    const speeds = [...new Set(V.by((x) => x.group === 'S' && x.tags.sens === 'swirl' && x.tags.part === 'G5').map((x) => x.tags.V))].sort((a, b) => a - b);
    const rows = designs.map((d) => {
      const onT = sw(d, 'trim')[0]?.metrics ?? null, offT = offTrim(d);
      const refOn = sw(ref, 'trim')[0]?.metrics ?? null, refOff = offTrim(ref);
      const cw = (m) => (completedWh(m) != null && isFin(m?.cruiseW) ? m.cruiseW : null);
      return {
        design: d, ownSwirlEffectPct: dl(offT?.cruiseW, onT?.cruiseW), trimDeltaOffPct: dl(refOff?.cruiseW, offT?.cruiseW), trimDeltaOnPct: dl(refOn?.cruiseW, onT?.cruiseW),
        flownG5: Object.fromEntries(speeds.map((Vs) => [Vs, { offPct: dl(cw(offG5(ref, Vs)), cw(offG5(d, Vs))), onPct: dl(cw(sw(ref, 'G5', (t) => t.V === Vs)[0]?.metrics), cw(sw(d, 'G5', (t) => t.V === Vs)[0]?.metrics)) }])),
        g6ReferenceOnWh: completedWh(sw(d, 'G6 reference')[0]?.metrics),
      };
    });
    out.swirl = { rows, note: 'E10 swirl on for the reference and every tractor design together (F10); Δ to ref with swirl off vs on. WT-1 aero claim: the cruise Δ of wingtip-tilt shrinks by ≥ 1.5 pt (conditional on the swirl model; never a primary verdict).' };
    const wt = rows.find((r) => r.design === `${W}wingtip-tilt`);
    if (wt) out.swirl.wt1AeroClaim = { trimShrinkPt: isFin(wt.trimDeltaOffPct) && isFin(wt.trimDeltaOnPct) ? r4(wt.trimDeltaOffPct - wt.trimDeltaOnPct) : null, flownShrinkPt: Object.fromEntries(Object.entries(wt.flownG5).map(([Vs, x]) => [Vs, isFin(x.offPct) && isFin(x.onPct) ? r4(x.offPct - x.onPct) : null])), threshold: 1.5 };
  }
  // pusher wake on swap-pusher
  {
    const d = `${W}swap-pusher`;
    const trims = V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'pusher-wake' && x.tags.part === 'trim').map((x) => ({ L: x.tags.L, m: x.metrics }));
    const t0 = trims.find((x) => x.L === 0)?.m;
    const fl = V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'pusher-wake' && x.tags.part === 'G5');
    const base = (Vs, seed) => V.by((x) => x.group === 'G5' && x.design === d && x.tags.part === 'flown' && x.tags.V === Vs && x.seed === seed)[0]?.metrics;
    const pairs = uniq(fl).map((x) => [base(x.tags.V, x.seed), x.metrics]).filter(([a, b]) => completedWh(a) != null && completedWh(b) != null && isFin(a.cruiseW) && isFin(b.cruiseW));
    const refBase = (seed) => V.by((x) => x.group === 'G5' && x.design === ref && x.tags.part === 'flown' && x.tags.V === PLAN.designSpeed && x.seed === seed)[0]?.metrics;
    const vsRef = uniq(fl.filter((x) => x.tags.V === PLAN.designSpeed)).map((x) => [refBase(x.seed), x.metrics]).filter(([a, b]) => completedWh(a) != null && completedWh(b) != null && isFin(a.cruiseW) && isFin(b.cruiseW));
    const g6w = completedWh(V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'pusher-wake' && x.tags.part === 'G6 reference')[0]?.metrics);
    const g6ref = completedWh(V.by((x) => x.group === 'G6' && x.design === ref && x.tags.part === 'verify' && /^reference/.test(String(x.tags.plan)))[0]?.metrics);
    out.pusherWake = {
      trims: trims.map(({ L, m }) => ({ L, cruisePowerW: m?.cruisePowerW ?? null, missionEnergyWh: m?.missionEnergyWh ?? null, enduranceMin: m?.enduranceMin ?? null, cruiseVsNoLossPct: dl(t0?.cruisePowerW, m?.cruisePowerW) })),
      flownG5VsNoLossPct: pairs.length ? r4(100 * mean(pairs.map(([a, b]) => b.cruiseW - a.cruiseW)) / mean(pairs.map(([a]) => a.cruiseW))) : null, flownPairs: pairs.length,
      flownWhkmVsRefPct: vsRef.length ? r4(100 * mean(vsRef.map(([a, b]) => b.cruiseW - a.cruiseW)) / mean(vsRef.map(([a]) => a.cruiseW))) : null, flownVsRefPairs: vsRef.length,
      g6ReferenceWithLossVsRefPct: dl(g6ref, g6w),
    };
  }
  // swap-pusher 0° clip vs −10° (paired)
  {
    const d = `${W}swap-pusher`;
    const cl = (e, c) => uniq(V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'clip0' && x.tags.env === e && x.tags.clip === c));
    const envs = [...new Set(V.by((x) => x.tags.sens === 'clip0').map((x) => x.tags.env))];
    out.clip0 = envs.map((e) => {
      const a = cl(e, 'primary'), b = cl(e, '0');
      const bySeed = new Map(a.map((x) => [x.seed, x.metrics]));
      const pd = (f) => { const ps = b.map((x) => [bySeed.get(x.seed), x.metrics]).filter(([p, q]) => p && q && isFin(f(p)) && isFin(f(q))); return ps.length ? { meanDiff: r4(mean(ps.map(([p, q]) => f(q) - f(p)))), n: ps.length } : null; };
      const pass = (xs) => xs.filter((x) => x.metrics && success(x.metrics, CRIT.mission).primary).length;
      return { env: e, passPrimary: `${pass(a)}/${a.filter((x) => x.metrics).length}`, passClip0: `${pass(b)}/${b.filter((x) => x.metrics).length}`, backAltLossM: pd((m) => m.backAltLoss), backDurS: pd((m) => m.backDur), backWh: pd((m) => m.backWh), tdWorstSpeed: pd((m) => m.tdWorstSpeed) };
    });
  }
  // trim-only sensitivities vs their primary design and vs ref
  {
    const sTrim = (d, part) => V.by((x) => x.group === 'S' && x.design === d && x.tags.sens === 'trim' && x.tags.part === part)[0]?.metrics ?? null;
    const pTrim = (d, part) => V.by((x) => x.group === 'P0' && x.design === d && x.tags.part === part)[0]?.metrics ?? null;
    const OF = { 'outer-wing-tilt': 'wingtip-tilt', 'wide-booms-cs110': 'wide-booms', 'short-pods-16x10': 'short-pods', 'prop-18x11-x070': 'short-pods', 'canted-lift-5': 'canted-lift', 'canted-lift-8': 'canted-lift', 'canted-lift-12': 'canted-lift', 'swap-pusher-b': 'swap-pusher' };
    const rows = [];
    for (const [id, of] of Object.entries(OF)) {
      const d = `${W}${id}`, o = `${W}${of}`;
      const b = sTrim(d, 'trim-nominal'), a = pTrim(o, 'trim-nominal'), r = pTrim(ref, 'trim-nominal'), bm = sTrim(d, 'margins'), f = sTrim(d, 'placement');
      rows.push({ design: d, of: o, mtow: b?.mtow ?? null, hoverW: b?.hoverW ?? null, cruiseW: b?.cruiseW ?? null, missionEnergyWh: b?.missionEnergyWh ?? null, vsPrimaryPct: { hover: dl(a?.hoverW, b?.hoverW), cruise: dl(a?.cruiseW, b?.cruiseW), mission: dl(a?.missionEnergyWh, b?.missionEnergyWh) }, vsRefPct: { hover: dl(r?.hoverW, b?.hoverW), cruise: dl(r?.cruiseW, b?.cruiseW), mission: dl(r?.missionEnergyWh, b?.missionEnergyWh) }, twBalanced: b?.twBalanced ?? null, hoverYaw: bm?.hoverNominal?.yaw ?? null, strikeFreeRange: f?.strikeFreeRange ?? null, transportOk: f?.transportOk ?? null });
    }
    out.trims = rows;
    // F1 decomposition of short-pods (prop vs placement)
    const sp = pTrim(`${W}short-pods`, 'trim-nominal'), p18 = sTrim(`${W}prop-18x11-x070`, 'trim-nominal'), s16 = sTrim(`${W}short-pods-16x10`, 'trim-nominal'), r = pTrim(ref, 'trim-nominal');
    out.shortPodsDecomposition = {
      propEffectPct: { hover: dl(r?.hoverW, p18?.hoverW), cruise: dl(r?.cruiseW, p18?.cruiseW), mission: dl(r?.missionEnergyWh, p18?.missionEnergyWh) },
      placementEffectPct: { hover: dl(p18?.hoverW, sp?.hoverW), cruise: dl(p18?.cruiseW, sp?.cruiseW), mission: dl(p18?.missionEnergyWh, sp?.missionEnergyWh) },
      geometryOnly16x10Pct: { hover: dl(r?.hoverW, s16?.hoverW), cruise: dl(r?.cruiseW, s16?.cruiseW), mission: dl(r?.missionEnergyWh, s16?.missionEnergyWh) },
      note: 'F1: prop-18x11-x070 vs ref = prop effect; short-pods vs prop-18x11-x070 = placement effect; short-pods-16x10 vs ref = the x-shift with the reference prop (trim only).',
    };
  }
  out.notes.push('wingtip-tilt-fin (WT-5 fix, trim only) has no registry entry and was not run (PLAN D2 10.4): WT-5 is reported without it.');
  out.notes.push('Sensitivities are reported, never scored (PLAN §4.2).');
  return out;
}

// ================================================================================================ main computation
/**
 * All verdicts. views: buildViews().views or viewsFromLines(); study: uncertainty.json (raw draws) or null.
 * o: { ref, variants, nTilt, grids ({ G8: { winds }, G9: { winds } }: the campaign grids; default: the winds in the views) }.
 */
export function computeVerdicts(views, study, o = {}) {
  const V = indexViews(views, o.grids ?? null);
  const ref = o.ref ?? 'tilt-2p2@ref';
  const variants = o.variants ?? [...new Set(views.filter((x) => x.group !== 'S' && x.design !== ref).map((x) => x.design))];
  // tilt-servo count per design: the campaign's servo roles (buildViews) where given, else the P0 placement facts
  // (nTiltServos) — review fix: the --no-expand fallback named only ref and collective-shaft
  const nTilt = {};
  for (const d of [ref, ...variants]) { const a = o.nTilt?.[d], b = V.trimOf(d, 'placement')?.nTiltServos; nTilt[d] = isFin(a) ? a : isFin(b) ? b : null; }
  const uncCache = new Map();
  const unc = (v, k) => {
    if (!study || !k) return null;
    const key = `${v}|${k}`;
    if (!uncCache.has(key)) {
      const re = Array.isArray(study.draws) && study.draws.length ? pairInterval(study, v, ref, k) : null;
      const st = storedPair(study, v, k);
      const x = re ?? (st ? { intervalPct: st.intervalPct, interval95Pct: st.interval95Pct, nominalPct: st.nominalPct, n: st.n } : null);
      if (x && st) x.storedCheck = { intervalPct: st.intervalPct, nominalPct: st.nominalPct, maxAbsDiffPt: re?.intervalPct && st.intervalPct ? Math.max(Math.abs(re.intervalPct[0] - st.intervalPct[0]), Math.abs(re.intervalPct[1] - st.intervalPct[1]), isFin(re.nominalPct) && isFin(st.nominalPct) ? Math.abs(re.nominalPct - st.nominalPct) : 0) : null };
      uncCache.set(key, x);
    }
    return uncCache.get(key);
  };
  const R = { variants: {}, ref, nTilt };
  for (const v of variants) {
    const primary = primaryRows(V, ref, v, study, nTilt, unc);
    const secondary = secondaryRows(V, ref, v);
    const extra = extraRows(V, ref, v, unc);
    const req = requirementFlags(V.trimOf(ref, 'trim-nominal')?.reqFail, V.trimOf(v, 'trim-nominal')?.reqFail);
    const scorecard = {}, scorecardLiteral = {};
    for (const p of primary) { scorecard[p.verdict] = (scorecard[p.verdict] || 0) + 1; const lit = p.literal ?? p.verdict; scorecardLiteral[lit] = (scorecardLiteral[lit] || 0) + 1; }
    const strike = strikeOf(V, v);
    const flags = [];
    if (req.disqualifying) flags.push(`requirement(s) move to fail: ${req.newFails.join(', ')} — disqualifying unless fixed`);
    if (strike.exposureRuns) flags.push(`strike exposure in ${strike.exposureRuns} primary run(s) — F7 clip bug (re-fly, Deviations)`);
    if (strike.contactRuns) flags.push(`prop contact in ${strike.contactRuns} primary run(s)`);
    R.variants[v] = { primary, secondary, extra, requirements: { ...req, varWarn: V.trimOf(v, 'trim-nominal')?.reqWarn ?? null }, strike, scorecard, scorecardLiteral, flags };
  }
  R.refStrike = strikeOf(V, ref);
  R.hypotheses = hypotheses(R, V, ref);
  R.sensitivities = sensitivities(V, ref, unc);
  const uc = [...uncCache.values()].filter((x) => x?.storedCheck?.maxAbsDiffPt != null);
  R.uncertaintyCrossCheck = { pairsMetrics: uc.length, maxAbsDiffPt: uc.length ? Math.max(...uc.map((x) => x.storedCheck.maxAbsDiffPt)) : null, infeasibleDraws: [...uncCache.values()].reduce((a, x) => a + (x?.infeasibleVariant || 0) + (x?.infeasibleRef || 0) + (x?.bothInfeasible || 0), 0), missingDraws: [...uncCache.values()].reduce((a, x) => a + (x?.missingDraws || 0), 0) };
  return R;
}

// ================================================================================================ scorecard document (figures)
/** Schema of the scorecard document scripts/placement-figures.js reads (its normalizeVerdicts / figScorecard / figEnergyDeltas). */
export const VERDICTS_DOC_SCHEMA = 'placement-verdicts/1';
/** Scorecard columns: the §4.3 primary metrics in display order (ids = this tool's primary row ids = placement-figures DEFAULT_COLUMNS). */
export const SCORECARD_COLUMNS = Object.freeze([
  { id: 'mission', label: 'mission|Wh', unit: 'Wh', group: 'energy' }, { id: 'endurance', label: 'endurance|min', unit: 'min', group: 'energy' },
  { id: 'whkm', label: 'cruise|Wh/km', unit: 'Wh/km', group: 'energy' }, { id: 'hover', label: 'hover|W', unit: 'W', group: 'energy' },
  { id: 'g8', label: 'G8 env|m/s', unit: 'm/s', group: 'envelope' }, { id: 'g9', label: 'G9 hold|m/s', unit: 'm/s', group: 'envelope' },
  { id: 'g12h', label: 'G12|hover', unit: 'safe', group: 'rate' }, { id: 'g12c', label: 'G12|cruise', unit: 'safe', group: 'rate' }, { id: 'g14', label: 'G14|servo', unit: 'safe', group: 'rate' },
]);
/** The document's verdict vocabulary (placement-figures VERDICT_ORDER) and the map from this tool's verdict words. */
export const DOC_VERDICTS = Object.freeze(['better', 'small better', 'tie', 'small worse', 'worse', 'inconclusive', 'pending', 'not established', 'n/a']);
const DOC_VERDICT = Object.freeze({ 'no interval': 'pending', 'pending (data missing)': 'pending', 'not established (model domain)': 'not established' });
export const docVerdict = (v) => (DOC_VERDICTS.includes(v) ? v : DOC_VERDICT[v] ?? 'n/a');
const sPct = (x) => (isFin(x) ? `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(Math.abs(x) < 0.05 ? 2 : 1)} %` : null);
/** Cell label: the number behind the verdict (Δ to ref; envelope var / ref; safe counts var · ref). */
function docLabel(p) {
  if (p.rule === 'energy') return sPct(p.deltaPct) ?? docVerdict(p.verdict);
  if (p.rule === 'envelope') return p.complete === false ? 'incomplete' : `${p.var ?? '<'} / ${p.ref ?? '<'}`;
  if (p.counts) return p.counts.var.n || p.counts.ref.n ? `${p.counts.var.k}/${p.counts.var.n} · ${p.counts.ref.k}/${p.counts.ref.n}` : 'no runs';
  return docVerdict(p.verdict);
}
function docText(p) {
  const parts = [];
  if (p.verdict !== docVerdict(p.verdict)) parts.push(p.verdict);
  if (p.rule === 'energy') {
    parts.push(`Δ ${fp(p.deltaPct)} (${p.source ?? '—'}); nominal Δ ${fp(p.nominalPct)}; paired 90 % interval ${ivS(p.intervalPct)}`);
    if (p.literal && p.literal !== p.verdict) parts.push(`literal §4.4 reading (without D4 items 2 / 3): ${p.literal}`);
    if (p.flags?.floorExemptionApplies) parts.push('floor exemption (D4 item 2)');
    if (p.flags?.intervalOppositeSide) parts.push('interval excludes 0 on the other side of Δ (D4 item 3)');
    if (p.flownRunFlags) parts.push(runFlagsTxt(p.flownRunFlags));
  }
  if (p.exposure) parts.push(`tilt exposure: ${p.exposure.verdict}`);
  parts.push(...(p.reasons || []));
  return parts.join('; ');
}
/** Short row flags for the scorecard (the long forms are in variants[v].flags). */
function docFlags(x) {
  const f = [];
  if (x.requirements?.disqualifying) f.push(`${x.requirements.newFails.join(', ')} fail: disqualifying unless fixed`);
  if (x.strike?.exposureRuns) f.push(`strike exposure in ${x.strike.exposureRuns} run(s) (F7)`);
  if (x.strike?.contactRuns) f.push(`prop contact in ${x.strike.contactRuns} run(s)`);
  return f;
}
/**
 * The placement-verdicts/1 scorecard document (scripts/placement-figures.js): one row per variant, one cell per primary metric.
 * R: computeVerdicts output. o: { partial, label, criterion: { <short id>: 'P' | 'M' | 'P+M' } }.
 */
export function verdictsDocument(R, o = {}) {
  const rows = Object.entries(R.variants).map(([v, x]) => {
    const cells = {};
    for (const c of SCORECARD_COLUMNS) {
      const p = x.primary.find((r) => r.id === c.id);
      if (!p) continue;
      cells[c.id] = { verdict: docVerdict(p.verdict), label: docLabel(p), deltaPct: p.rule === 'energy' && isFin(p.deltaPct) ? r4(p.deltaPct) : null, intervalPct: p.rule === 'energy' && Array.isArray(p.intervalPct) ? p.intervalPct.map(r4) : null, text: docText(p) };
      if (p.rule === 'energy' && p.literal && p.literal !== p.verdict) cells[c.id].literal = docVerdict(p.literal);
    }
    const sid = short(v), crit = o.criterion?.[sid];
    return { id: v, label: sid, ...(crit && crit !== '—' ? { criterion: crit } : {}), cells, flags: docFlags(x) };
  });
  const nLit = rows.reduce((a, r) => a + Object.values(r.cells).filter((c) => c.literal).length, 0);
  const notes = [
    'Independent re-derivation of PLAN §4.4 with the D4 rule clarifications (scripts/placement-verdicts.js). pending = no paired interval; not established = D-G1 domain flags change the call; n/a (incomplete) = an envelope grid with missing runs (D4 item 5).',
    'G8 / G9 / G12 / G14 cells use each group\'s own run list joined to results.jsonl by run key (the shared calm and 6.5 m/s cells of G8 included).',
  ];
  if (nLit) notes.push(`${nLit} energy cell(s) read differently under the literal §4.4 text without the D4 clarifications (items 2 / 3); listed in verdicts.md.`);
  notes.push('Sensitivities (ref-asbuilt, swirl, pusher wake, clip, trim-only, gear CdA) are reported separately and never scored.');
  return {
    schema: VERDICTS_DOC_SCHEMA, ref: R.ref, partial: !!o.partial,
    title: `Placement scorecard: every variant against the reference${o.partial ? ' (PARTIAL data)' : ''}`,
    subtitle: `${rows.length} variants × ${SCORECARD_COLUMNS.length} primary metrics; colour = verdict (PLAN §4.4, independent re-derivation), no aggregate winner${o.label ? `; ${o.label}` : ''}`,
    columns: SCORECARD_COLUMNS.map((c) => ({ ...c })), rows, notes,
  };
}

// ================================================================================================ diff against summary.json
const NORM = { pending: 'no interval', 'not established': 'not established (model domain)' };
const normV = (v) => NORM[v] ?? v;
/** Why two verdicts of one row differ (best guess from the flags; 'data' when the numbers themselves differ). */
function diffReason(mine, theirs) {
  const f = mine.flags || {};
  if (mine.rule === 'energy') {
    if (isFin(mine.deltaPct) && isFin(theirs.deltaPct) && Math.abs(mine.deltaPct - theirs.deltaPct) > 1e-6) return `data: Δ ${fp(mine.deltaPct, 4)} (tool) vs ${fp(theirs.deltaPct, 4)} (summary)`;
    if (f.floorExemptionApplies && mine.verdict !== theirs.verdict) return `floor exemption (D4 item 2): tool ${mine.verdict}, summary ${theirs.verdict}`;
    if (f.intervalOppositeSide && mine.verdict !== theirs.verdict) return `interval on the other side of Δ (D4 item 3): tool ${mine.verdict}, summary ${theirs.verdict}`;
    if (isFin(mine.nominalPct) && isFin(theirs.uncertainty?.nominalPct) && Math.abs(mine.nominalPct - theirs.uncertainty.nominalPct) > 1e-6) return `data: nominal Δ ${fp(mine.nominalPct, 4)} (tool) vs ${fp(theirs.uncertainty.nominalPct, 4)} (summary)`;
    if (Array.isArray(mine.intervalPct) && Array.isArray(theirs.uncertainty?.intervalPct) && mine.intervalPct.some((x, i) => Math.abs(x - theirs.uncertainty.intervalPct[i]) > 1e-6)) return 'data: interval differs (tool re-derived from the raw draws vs the stored summary)';
    if (normV(theirs.verdict) === 'no interval' || mine.verdict === 'no interval') return 'interval availability';
  }
  if (mine.id === 'g14' && theirs.verdict !== mine.verdict) return `G14 two-row condition (D4 item 4: a "better" only): tool ${mine.verdict}${mine.downgraded ? ' (downgraded)' : ''}, summary ${theirs.verdict}${theirs.g14Downgraded ? ' (downgraded)' : ''}; exposure ${mine.exposure?.verdict ?? '—'} vs ${theirs.exposure?.verdict ?? '—'}`;
  if (mine.id === 'g8' && theirs.complete === undefined && theirs.ref == null && theirs.var == null && (mine.ref != null || mine.var != null)) return 'generator data selection (summary written before the D4 item 1 fix): placementPrimary filtered the key-deduplicated spec list, so its G8 envelope had no calm cells; re-aggregate';
  if (mine.rule === 'envelope' && (mine.complete === false) !== (theirs.complete === false)) return `envelope completeness (D4 item 5): tool ${mine.complete === false ? 'incomplete' : 'complete'}, summary ${theirs.complete === false ? 'incomplete' : 'complete'}`;
  if (mine.rule === 'envelope' && (mine.var !== (theirs.var ?? null) || mine.ref !== (theirs.ref ?? null))) return `data: envelope ${mine.var} vs ${mine.ref} (tool) and ${theirs.var} vs ${theirs.ref} (summary)`;
  if (mine.rule === 'rate' && theirs.text && mine.counts) return `check counts: tool ${mine.counts.var.k}/${mine.counts.var.n} vs ${mine.counts.ref.k}/${mine.counts.ref.n}; summary "${String(theirs.text).slice(0, 120)}"`;
  return 'unexplained: inspect both rows';
}
export function diffAgainstSummary(R, summary) {
  const out = { compared: 0, agree: 0, disagree: [], onlyTool: [], onlySummary: [], numeric: [], toolOnlyRows: [] };
  if (!summary?.pairs) return { ...out, note: 'no summary' };
  for (const [v, mine] of Object.entries(R.variants)) {
    const th = summary.pairs[v];
    if (!th) { out.onlyTool.push({ variant: v, row: 'all' }); continue; }
    for (const p of mine.primary) {
      const t = (th.primary || []).find((x) => x.id === p.id);
      if (!t) { out.onlyTool.push({ variant: v, row: `primary ${p.id}` }); continue; }
      out.compared++;
      if (normV(t.verdict) === normV(p.verdict)) out.agree++;
      else out.disagree.push({ variant: v, row: `primary ${p.id}`, tool: p.verdict, summary: t.verdict, toolDeltaPct: p.deltaPct ?? null, summaryDeltaPct: t.deltaPct ?? null, toolInterval: p.intervalPct ?? null, summaryInterval: t.uncertainty?.intervalPct ?? null, reason: diffReason(p, t) });
      if (isFin(p.deltaPct) && isFin(t.deltaPct) && Math.abs(p.deltaPct - t.deltaPct) > 1e-6) out.numeric.push({ variant: v, row: `primary ${p.id}`, tool: p.deltaPct, summary: t.deltaPct });
      if (p.rule === 'envelope' && p.complete !== false && (p.var !== (t.var ?? null) || p.ref !== (t.ref ?? null))) out.numeric.push({ variant: v, row: `primary ${p.id}`, tool: `${p.var} vs ${p.ref}`, summary: `${t.var} vs ${t.ref}`, reason: diffReason(p, t) });
      if (p.counts && t.counts) { const a = t.counts.var ?? t.counts[v], b = t.counts.ref ?? t.counts[R.ref]; if (a && b && (a.k !== p.counts.var.k || a.n !== p.counts.var.n || b.k !== p.counts.ref.k || b.n !== p.counts.ref.n)) out.numeric.push({ variant: v, row: `primary ${p.id}`, tool: `${p.counts.var.k}/${p.counts.var.n} vs ${p.counts.ref.k}/${p.counts.ref.n}`, summary: JSON.stringify(t.counts).slice(0, 160) }); }
    }
    for (const r of mine.secondary) {
      const t = (th.secondary || []).find((x) => x.group === r.group && x.scenario === r.scenario);
      if (!t) { if (r.extra) out.toolOnlyRows.push(`${r.group} ${r.scenario}`); else out.onlyTool.push({ variant: v, row: `${r.group} ${r.scenario}` }); continue; }
      out.compared++;
      const kn = (x) => { const m = /^(\d+)\/(\d+)/.exec(String(x ?? '')); return m ? `${m[1]}/${m[2]}` : null; };
      if (r.counts && kn(t.var) && kn(t.ref) && (kn(t.var) !== `${r.counts.var.k}/${r.counts.var.n}` || kn(t.ref) !== `${r.counts.ref.k}/${r.counts.ref.n}`)) out.numeric.push({ variant: v, row: `${r.group} ${r.scenario}`, tool: `${r.counts.var.k}/${r.counts.var.n} vs ${r.counts.ref.k}/${r.counts.ref.n}`, summary: `${t.var} vs ${t.ref}` });
      if (r.rule === 'envelope' && r.complete !== false) { const ev = (x) => (x == null ? null : String(x).startsWith('<') ? null : Number(String(x).split(' ')[0])); if (ev(t.var) !== r.var || ev(t.ref) !== r.ref) out.numeric.push({ variant: v, row: `${r.group} ${r.scenario}`, tool: `${r.var} vs ${r.ref}`, summary: `${t.var} vs ${t.ref}` }); }
      if (normV(t.verdict) === normV(r.verdict)) out.agree++;
      else out.disagree.push({ variant: v, row: `${r.group} ${r.scenario}`, tool: r.verdict, summary: t.verdict, toolDisplay: r.counts ? `${r.counts.var.k}/${r.counts.var.n} vs ${r.counts.ref.k}/${r.counts.ref.n}` : r.rule === 'envelope' ? `${r.var} vs ${r.ref}` : null, summaryDisplay: `${t.var} vs ${t.ref}`, reason: diffReason(r, t) });
    }
    for (const t of th.secondary || []) {
      if (t.rule === 'energy') continue;   // energy-class secondary rows (trim tables) are not re-derived here
      if (!mine.secondary.some((r) => r.group === t.group && r.scenario === t.scenario)) out.onlySummary.push({ variant: v, row: `${t.group} ${t.scenario}` });
    }
    const nf = (th.newFails || []).slice().sort().join(','), mf = (mine.requirements.newFails || []).slice().sort().join(',');
    out.compared++;
    if (nf === mf) out.agree++; else out.disagree.push({ variant: v, row: 'requirements (new fails)', tool: mf || '—', summary: nf || '—', reason: 'requirement statuses differ' });
  }
  out.toolOnlyRows = [...new Set(out.toolOnlyRows)];
  out.energySecondaryNotRederived = 'energy-class secondary rows (G1 / G2 / G5 / G6 / G7 trim tables, G8 6.5 m/s flown energy) are not re-derived: the uncertainty study gives intervals only at the design point, so they cannot be completed under §4.4 beyond the 1 % floor';
  return out;
}

// ================================================================================================ markdown
const fmtV = (x, d = 1) => (isFin(x) ? x.toFixed(d) : '—');
const ivS = (iv) => (Array.isArray(iv) && iv.every((x) => typeof x === 'number') ? `[${fp(iv[0])}, ${fp(iv[1])}]` : '—');
const short = (d) => String(d).replace(/^tilt-2p2@/, '');
function table(head, rows) { return [`| ${head.join(' | ')} |`, `|${head.map(() => '---').join('|')}|`, ...rows.map((r) => `| ${r.map((c) => String(c ?? '—').replace(/\|/g, '\\|').replace(/\n/g, ' ')).join(' | ')} |`)].join('\n'); }
export function renderMd(rep) {
  const L = [];
  L.push(`# Placement verdicts — independent re-derivation of PLAN.md §4.4${rep.meta.label ? ` (${rep.meta.label})` : ''}`, '');
  L.push(`Generated ${rep.meta.generated} by \`node scripts/placement-verdicts.js\` from \`${rep.meta.resultsFile}\` (${rep.meta.lines} lines; ${rep.meta.expandedKeys ?? '—'} expected run keys, ${rep.meta.missingKeys ?? '—'} without a result) and \`${rep.meta.uncertaintyFile ?? '—'}\`. Summary diffed: \`${rep.meta.summaryFile ?? '—'}\`.`, '');
  if (rep.meta.partial) L.push('**PARTIAL DATA — tooling check only. No conclusion may be drawn from these numbers.**', '');
  L.push('Written from the PLAN text (§4.4, with the lead\'s rule clarifications PLAN D4 items 1–8, recorded before any final verdict was read), independent of the summary generator\'s decision functions (rule map in verdicts.json `ruleMap`). Energy rows show the flown (or trim) Δ and the paired 90 % interval of the uncertainty study side by side.', '');
  L.push(`Run membership: ${rep.meta.note ? `**${rep.meta.note}** (--no-expand).` : 'every group\'s own run list (`P_GROUPS[g].expand`) is joined to results.jsonl by run key, so a run shared between groups counts in each of them. results.jsonl lists a shared run once, under the first group that expanded it: G8\'s calm cells appear under G2 (growth +0 % flown) and its 6.5 m/s 90° nominal cells under G1, so a filter on the line\'s own group would lose them. The generator does the same since the D4 item 1 fix (expandPlacementByGroup).'}`, '');
  L.push(`verdicts.json carries the \`${VERDICTS_DOC_SCHEMA}\` scorecard document at the top level (schema, ref, partial, title, subtitle, columns, rows, notes) for scripts/placement-figures.js, and the full detail under meta, plan, ruleMap, variants, refStrike, hypotheses, sensitivities, uncertaintyCrossCheck and diff.`, '');
  L.push('## Scorecard (primary metrics, each variant vs ref)', '');
  const cls = ['better', 'small better', 'tie', 'small worse', 'worse', 'inconclusive', 'not established (model domain)', 'no interval', 'n/a'];
  L.push(table(['variant', ...cls, 'flags'], Object.entries(rep.variants).map(([v, x]) => [short(v), ...cls.map((k) => `${x.scorecard[k] || 0}${(x.scorecardLiteral?.[k] || 0) !== (x.scorecard[k] || 0) ? ` (${x.scorecardLiteral?.[k] || 0} literal)` : ''}`), x.flags.join('; ') || '—'])), '');
  L.push('## Primary metrics: verdict, Δ and the paired 90 % interval', '');
  L.push('"verdict" applies §4.4 with PLAN D4 (inconclusive before the 1 % floor, except when both |Δ| and |nominal Δ| are below 1 %, a tie: item 2; an interval that excludes 0 on the other side of Δ is inconclusive: item 3). "literal" is the §4.4 text read without those two clarifications; the rows where it differs are listed below the table. Envelope "n/a (incomplete)": a grid wind, direction or result is missing (item 5).', '');
  const envCell = (p, k) => (p.complete === false ? 'incomplete' : p[k] ?? '<');
  const basisTxt = (p) => [p.source ?? p.rule, p.flownRunFlags ? runFlagsTxt(p.flownRunFlags) : null, p.exposure ? `tilt exposure ${fmtV(p.exposure.var?.exposure, 2)} vs ${fmtV(p.exposure.ref?.exposure, 2)} (N_tilt ${p.exposure.var?.nTilt ?? '—'} vs ${p.exposure.ref?.nTilt ?? '—'}): ${p.exposure.verdict}` : null, ...(p.reasons || [])].filter(Boolean).join('; ');
  L.push(table(['variant', 'metric', 'ref', 'variant', 'Δ', '90 % interval', 'nominal Δ', 'verdict', 'literal', 'basis'], Object.entries(rep.variants).flatMap(([v, x]) => x.primary.map((p) => [short(v), p.id, p.rule === 'energy' ? fmtV(p.ref, p.unit === 'Wh/km' ? 3 : 1) : p.rule === 'envelope' ? envCell(p, 'ref') : p.counts ? `${p.counts.ref.k}/${p.counts.ref.n}` : '—', p.rule === 'energy' ? fmtV(p.var, p.unit === 'Wh/km' ? 3 : 1) : p.rule === 'envelope' ? envCell(p, 'var') : p.counts ? `${p.counts.var.k}/${p.counts.var.n}` : '—', p.rule === 'energy' ? fp(p.deltaPct) : '—', p.rule === 'energy' ? ivS(p.intervalPct) : '—', p.rule === 'energy' ? fp(p.nominalPct) : '—', p.verdict === 'n/a' && p.complete === false ? 'n/a (incomplete)' : p.verdict, p.rule === 'energy' ? (p.literal ?? p.verdict) : '—', basisTxt(p)]))), '');
  const lit = Object.entries(rep.variants).flatMap(([v, x]) => [...x.primary, ...Object.values(x.extra || {})].filter((p) => p.rule === 'energy' && (p.flags?.floorExemptionApplies || p.flags?.intervalOppositeSide || (p.literal && p.literal !== p.verdict))).map((p) => [short(v), p.id, fp(p.deltaPct, 4), fp(p.nominalPct, 4), ivS(p.intervalPct), p.flags?.floorExemptionApplies ? 'item 2: floor exemption' : p.flags?.intervalOppositeSide ? 'item 3: interval on the other side of Δ' : '—', p.verdict, p.literal ?? p.verdict]));
  L.push('**Rows where a D4 energy clarification applies (item 2 floor exemption, item 3 opposite-side interval), with the literal §4.4 reading.**', '');
  L.push(lit.length ? table(['variant', 'row', 'Δ', 'nominal Δ', '90 % interval', 'D4 item', 'verdict (D4)', 'literal §4.4'], lit) : 'None: no primary or T/W energy row meets either condition, so the literal §4.4 reading equals the verdict everywhere.', '');
  L.push('## Requirements and strike exposure', '');
  L.push(table(['variant', 'requirement status', 'new fails', 'warns', 'flown primary runs', 'strike-exposure runs', 'contact runs', 'lowest flown tilt °'], Object.entries(rep.variants).map(([v, x]) => [short(v), x.requirements.status, x.requirements.newFails.join(', ') || '—', (x.requirements.varWarn || []).join(', ') || '—', x.strike.runs, x.strike.exposureRuns, x.strike.contactRuns, fmtV(x.strike.minTiltDeg, 1)])), '');
  L.push(`Reference: ${rep.refStrike.runs} flown primary runs, ${rep.refStrike.exposureRuns} strike-exposure runs, ${rep.refStrike.contactRuns} contact runs (must be 0, F7).`, '');
  L.push('## Secondary rows (pass rates, envelopes, continuous)', '');
  for (const [v, x] of Object.entries(rep.variants)) {
    L.push(`### ${short(v)}`, '');
    L.push(table(['group', 'row', 'rule', 'variant', 'ref', 'verdict', 'detail'], x.secondary.map((r) => [r.group, r.scenario + (r.extra ? ' (tool row)' : ''), r.rule, r.counts ? `${r.counts.var.k}/${r.counts.var.n}` : r.rule === 'envelope' ? (r.complete === false ? 'incomplete' : r.var ?? '<') : r.var ? fmtV(r.var.mean, 3) : '—', r.counts ? `${r.counts.ref.k}/${r.counts.ref.n}` : r.rule === 'envelope' ? (r.complete === false ? 'incomplete' : r.ref ?? '<') : r.ref ? fmtV(r.ref.mean, 3) : '—', r.verdict === 'n/a' && r.complete === false ? 'n/a (incomplete)' : r.verdict, (r.reasons || []).join('; ')])), '');
  }
  L.push('## Hypotheses (§3.4)', '');
  L.push(table(['id', 'variant', 'hypothesis', 'deciding rows (verdict; accepted)', 'outcome'], rep.hypotheses.map((h) => [h.id, short(h.variant), h.text, h.kind === 'rule' ? h.rows.map((r) => `${r.row}: ${r.verdict}${isFin(r.deltaPct) ? ` (${fp(r.deltaPct)})` : ''}; {${r.want.join(', ')}}${r.maxAbsDeltaPct != null ? `; size |Δ| < ${r.maxAbsDeltaPct} % ${r.sizeMet ? 'met' : 'NOT met'}` : ''}`).join(' · ') + (h.pClaim ? ` · P claim: ${h.pClaim}` : '') + (h.valueOnly ? ` · value-only: ${JSON.stringify(h.valueOnly)}` : '') : h.kind === 'value-only' ? `value-only: ${JSON.stringify(h.measured)}` : h.decidedBy, h.outcome + (h.valueOnlyOutcome ? `; ${h.valueOnlyOutcome}` : '')])), '');
  const S = rep.sensitivities;
  L.push('## Sensitivities (reported, not scored)', '');
  if (S.refAsbuilt) L.push(`**ref-asbuilt (tilt.min −20°) vs ref (−15°).** G8 envelope ${S.refAsbuilt.g8Envelope.ref ?? '<'} vs ${S.refAsbuilt.g8Envelope.asbuilt ?? '<'} m/s (prop-strike limit not counted: ${S.refAsbuilt.g8EnvelopeNoStrikeLimit.ref ?? '<'} vs ${S.refAsbuilt.g8EnvelopeNoStrikeLimit.asbuilt ?? '<'}); G9 hold envelope ${S.refAsbuilt.g9Envelope.ref ?? '<'} vs ${S.refAsbuilt.g9Envelope.asbuilt ?? '<'} m/s; G12 fail hover safe ${S.refAsbuilt.g12['fail hover'].ref.k}/${S.refAsbuilt.g12['fail hover'].ref.n} vs ${S.refAsbuilt.g12['fail hover'].asbuilt.k}/${S.refAsbuilt.g12['fail hover'].asbuilt.n}; G6 reference plan ${fmtV(S.refAsbuilt.g6ReferenceWh.ref)} vs ${fmtV(S.refAsbuilt.g6ReferenceWh.asbuilt)} Wh; as-built strike-exposure runs ${S.refAsbuilt.strike.asbuilt.exposureRuns}/${S.refAsbuilt.strike.asbuilt.runs}, contact runs ${S.refAsbuilt.strike.asbuilt.contactRuns}.`, '');
  if (S.swirl) L.push('**E10 swirl (on for ref and every tractor design together).**', '', table(['design', 'own swirl effect on trim cruise W', 'trim Δ to ref, off', 'trim Δ to ref, on', 'flown G5 Δ to ref by speed (off → on)'], S.swirl.rows.map((r) => [short(r.design), fp(r.ownSwirlEffectPct), fp(r.trimDeltaOffPct), fp(r.trimDeltaOnPct), Object.entries(r.flownG5).map(([Vs, x]) => `${Vs}: ${fp(x.offPct)} → ${fp(x.onPct)}`).join('; ')])), '', S.swirl.wt1AeroClaim ? `WT-1 aero claim (shrink ≥ 1.5 pt): trim ${fmtV(S.swirl.wt1AeroClaim.trimShrinkPt, 2)} pt; flown ${Object.entries(S.swirl.wt1AeroClaim.flownShrinkPt).map(([Vs, x]) => `${Vs} m/s ${fmtV(x, 2)} pt`).join(', ')} (conditional on the swirl model, never a primary verdict).` : '', '');
  if (S.pusherWake) L.push(`**Pusher-wake loss on swap-pusher.** Trim: ${S.pusherWake.trims.map((t) => `L ${100 * t.L} %: cruise ${fmtV(t.cruisePowerW)} W (${fp(t.cruiseVsNoLossPct)})`).join('; ')}. Flown G5 with the 6 % loss vs without: ${fp(S.pusherWake.flownG5VsNoLossPct)} (${S.pusherWake.flownPairs} pairs); Wh/km at 17 m/s vs ref with the loss: ${fp(S.pusherWake.flownWhkmVsRefPct)} (${S.pusherWake.flownVsRefPairs} pairs); G6 reference plan with the loss vs ref: ${fp(S.pusherWake.g6ReferenceWithLossVsRefPct)}.`, '');
  if (S.clip0?.length) L.push('**swap-pusher back-tilt: 0° clip vs the primary −10° (paired Δ = 0° − primary).**', '', table(['env', 'pass −10°', 'pass 0°', 'back alt loss m', 'back time s', 'back Wh', 'touchdown m/s'], S.clip0.map((c) => [c.env, c.passPrimary, c.passClip0, c.backAltLossM ? `${c.backAltLossM.meanDiff} (${c.backAltLossM.n})` : '—', c.backDurS ? `${c.backDurS.meanDiff} (${c.backDurS.n})` : '—', c.backWh ? `${c.backWh.meanDiff} (${c.backWh.n})` : '—', c.tdWorstSpeed ? `${c.tdWorstSpeed.meanDiff} (${c.tdWorstSpeed.n})` : '—'])), '');
  if (S.trims) L.push('**Trim-only sensitivities.**', '', table(['design', 'of', 'MTOW kg', 'hover Δ vs primary / ref', 'cruise Δ vs primary / ref', 'mission Δ vs primary / ref', 'balanced T/W', 'hover yaw', 'strike-free range', 'transport'], S.trims.map((r) => [short(r.design), short(r.of), fmtV(r.mtow, 3), `${fp(r.vsPrimaryPct.hover)} / ${fp(r.vsRefPct.hover)}`, `${fp(r.vsPrimaryPct.cruise)} / ${fp(r.vsRefPct.cruise)}`, `${fp(r.vsPrimaryPct.mission)} / ${fp(r.vsRefPct.mission)}`, fmtV(r.twBalanced, 3), fmtV(r.hoverYaw, 2), Array.isArray(r.strikeFreeRange) ? r.strikeFreeRange.join('…') : '—', r.transportOk == null ? '—' : r.transportOk ? 'ok' : 'fail'])), '');
  if (S.shortPodsDecomposition) { const x = S.shortPodsDecomposition; L.push(`**short-pods decomposition (F1).** Prop effect (18x11 at x 0.70 vs ref): hover ${fp(x.propEffectPct.hover)}, cruise ${fp(x.propEffectPct.cruise)}, mission ${fp(x.propEffectPct.mission)}. Placement effect (short-pods vs 18x11 at x 0.70): hover ${fp(x.placementEffectPct.hover)}, cruise ${fp(x.placementEffectPct.cruise)}, mission ${fp(x.placementEffectPct.mission)}. x 0.59 with the 16x10 vs ref: hover ${fp(x.geometryOnly16x10Pct.hover)}, cruise ${fp(x.geometryOnly16x10Pct.cruise)}, mission ${fp(x.geometryOnly16x10Pct.mission)}.`, ''); }
  L.push(...S.notes.map((n) => `- ${n}`), '');
  if (rep.diff) {
    const D = rep.diff;
    L.push('## Diff against the generator\'s summary.json', '');
    L.push(`${D.compared} rows compared, ${D.agree} agree, ${D.disagree.length} disagree; ${D.onlyTool.length} tool rows without a summary row, ${D.onlySummary.length} summary rows (non-energy) without a tool row; ${D.numeric.length} primary Δ values differ numerically.`, '');
    if (D.disagree.length) L.push(table(['variant', 'row', 'tool', 'summary', 'reason'], D.disagree.map((x) => [short(x.variant), x.row, x.tool, x.summary, x.reason])), '');
    if (D.energySecondaryNotRederived) L.push(`- ${D.energySecondaryNotRederived}`, '');
  }
  L.push('## Uncertainty cross-check', '', `Intervals re-derived from the raw draws for ${rep.uncertaintyCrossCheck.pairsMetrics} (pair, metric) cells; largest difference to the stored summary ${fmtV(rep.uncertaintyCrossCheck.maxAbsDiffPt, 6)} pt; infeasible draw-designs ${rep.uncertaintyCrossCheck.infeasibleDraws}; draws without a result for the pair ${rep.uncertaintyCrossCheck.missingDraws ?? 0}.`, '');
  return L.join('\n');
}

// ================================================================================================ uncertainty audit
/**
 * Audit of the paired placement uncertainty study (PLAN §4.5, D3 item 1). study: uncertainty.json. o: { recheck: N draws
 * to re-evaluate through src/analysis/uncertainty.js (CPU), drawsFor: [128, 256, 512] }.
 */
export async function auditUncertainty(study, o = {}) {
  const U = await import('../src/analysis/uncertainty.js');
  const { getPreset } = await import('../src/vehicle/presets.js');
  const ids = study.meta.designs, ref = ids.find((x) => /@ref$/.test(x));
  const plan = U.makePlan(ids.map((d) => getPreset(d)), {}, { scope: 'placement' });
  const N = study.meta.draws, Dn = plan.dims.length;
  const LHS = U.latinHypercube(N, Dn, study.meta.seed);
  const out = { meta: { generated: new Date().toISOString(), source: o.source ?? null, draws: N, dims: Dn, seed: study.meta.seed, storedDims: study.meta.dims, storedDimsByScope: study.meta.dimsByScope }, findings: [] };
  const finding = (sev, text) => out.findings.push({ severity: sev, text });
  // (1) LHS stratification
  const strat = [];
  for (let d = 0; d < Dn; d++) {
    const seen = new Uint8Array(N); let dup = 0, out01 = 0;
    for (let i = 0; i < N; i++) { const u = LHS[i][d]; if (!(u > 0 && u < 1)) out01++; const k = Math.floor(u * N); if (seen[k]) dup++; seen[k] = 1; }
    strat.push({ dim: d, duplicateStrata: dup, outside01: out01, emptyStrata: seen.reduce((a, x) => a + (x ? 0 : 1), 0) });
  }
  // pairwise column correlation (LHS random pairing): largest |Spearman| between dims
  let maxRho = 0, maxPair = null;
  const cols = Array.from({ length: Dn }, (_, d) => LHS.map((r) => r[d]));
  for (let a = 0; a < Dn; a++) for (let b = a + 1; b < Dn; b++) { const r = Math.abs(spearman(cols[a], cols[b]) ?? 0); if (r > maxRho) { maxRho = r; maxPair = [a, b]; } }
  out.lhs = { perfectlyStratified: strat.every((s) => s.duplicateStrata === 0 && s.emptyStrata === 0 && s.outside01 === 0), dimsChecked: Dn, maxColumnSpearman: r4(maxRho), maxColumnPair: maxPair, expectedNoiseRho: r4(1 / Math.sqrt(N - 1)) };
  if (Dn !== study.meta.dims) finding('high', `plan rebuilt with ${Dn} dims, study stored ${study.meta.dims}: the draw ↔ dimension mapping would not match`);
  // (2) pairing scopes
  const dimInfo = plan.dims.map((dm, i) => { const e = plan.registry.find((x) => x.id === dm.entry); return { i, entry: dm.entry, scope: e.scope, key: dm.key, designs: dm.designs ?? null }; });
  // probe: move u of one dimension alone; a design "uses" it when its drawn value of that entry / key changes. The value it
  // draws at the probe point must then be the same number for every design using it (one draw shared = paired).
  const valOf = (m, di) => { const x = m.get(di.entry); return x instanceof Map ? x.get(di.key) : x; };
  const probe = (di) => {
    const out = [];
    for (const d of ids) {
      const ctx = plan.designs.find((x) => x.id === d);
      const u = new Array(Dn).fill(0.5); u[di.i] = 0.123; const a = valOf(U.drawValues(plan, ctx, u), di);
      u[di.i] = 0.877; const b = valOf(U.drawValues(plan, ctx, u), di);
      if (a !== undefined && b !== undefined && a !== b) out.push({ d, v: b });
    }
    return out;
  };
  for (const di of dimInfo) { const pr = probe(di); di.usedBy = pr.map((x) => short(x.d)); di.distinctValues = new Set(pr.map((x) => x.v.toPrecision(12))).size; const vs = pr.map((x) => x.v); di.relSpread = vs.length > 1 ? (Math.max(...vs) - Math.min(...vs)) / Math.abs(mean(vs)) : 0; }
  const byScope = {};
  for (const di of dimInfo) byScope[di.scope] = (byScope[di.scope] || 0) + 1;
  out.pairing = { dimsByScope: byScope, dims: dimInfo.map((d) => ({ i: d.i, entry: d.entry, scope: d.scope, key: d.key, usedBy: d.usedBy, distinctValues: d.distinctValues, relSpread: r4(d.relSpread) })) };
  const notShared = dimInfo.filter((d) => d.usedBy.length > 1 && d.distinctValues > 1);
  if (notShared.length) finding(notShared.some((d) => d.relSpread > 1e-3) ? 'medium' : 'low', `one LHS dimension maps to different values on different designs — the same quantile of a per-design distribution (comonotone pairing, still paired): ${notShared.map((d) => `${d.entry} [${d.key}] (${d.distinctValues} values over ${d.usedBy.length} designs, relative spread ${d.relSpread.toExponential(1)} at u = 0.877)`).join('; ')}`);
  const allShort = ids.map(short);
  const badShared = dimInfo.filter((d) => (d.scope === 'shared' || d.scope === 'design') && d.usedBy.length && d.usedBy.length !== allShort.length && !(d.entry === 'drag.boomDownload'));
  const placementOnRef = dimInfo.filter((d) => d.scope === 'placement' && d.usedBy.includes('ref'));
  const placementMulti = dimInfo.filter((d) => d.scope === 'placement' && d.usedBy.length > 1);
  out.pairing.checks = {
    sharedOrDesignNotOnAll: badShared.map((d) => `${d.entry} (${d.key}): ${d.usedBy.join(', ')}`),
    placementDimsOnRef: placementOnRef.map((d) => d.entry), placementDimsOnSeveralDesigns: placementMulti.map((d) => `${d.entry}: ${d.usedBy.join(', ')}`),
    componentDims: dimInfo.filter((d) => d.scope === 'component').map((d) => `${d.entry} [${d.key}]: ${d.usedBy.length === allShort.length ? 'all 11' : d.usedBy.join(', ')}`),
    sameValueOnEveryUser: dimInfo.filter((d) => d.usedBy.length > 1).every((d) => d.distinctValues === 1),
    dimsActingOnNoDesign: dimInfo.filter((d) => !d.usedBy.length).map((d) => `${d.entry} [${d.key}]`),
    e1: dimInfo.filter((d) => d.entry === 'drag.boomDownload').map((d) => ({ scope: d.scope, usedBy: d.usedBy })),
    shortPodsPropDims: dimInfo.filter((d) => /^prop\./.test(d.entry) && d.usedBy.includes('short-pods')).map((d) => `${d.entry} [${d.key}] ${d.scope}: ${d.usedBy.length === allShort.length ? 'all' : d.usedBy.join(', ')}`),
  };
  if (badShared.length) finding('medium', `shared/design dims not used by every design: ${out.pairing.checks.sharedOrDesignNotOnAll.join('; ')}`);
  if (placementOnRef.length) finding('high', `placement-scope dims act on the reference: ${placementOnRef.map((d) => d.entry).join(', ')}`);
  if (placementMulti.length) finding('high', `placement-scope dims shared by several designs: ${out.pairing.checks.placementDimsOnSeveralDesigns.join('; ')}`);
  // (3) interval re-derivation + stored cross-check + quantile-definition sensitivity
  const metrics = ['missionEnergyWh', 'enduranceMin', 'cruisePowerW', 'hoverPowerW', 'tw', 'twBalanced', 'twBalancedWorst', 'vStall', 'mtow', 'enduranceColdMin'];
  const variants = ids.filter((d) => d !== ref);
  const iv = [];
  let maxDiff = 0, infeas = 0;
  for (const v of variants) for (const k of metrics) {
    const re = pairInterval(study, v, ref, k);
    const st = storedPair(study, v, k);
    const p = pairedPctDiffs(study.draws, v, ref, k);
    const s = p.xs.filter((x) => x != null).sort((a, b) => a - b);
    const nr = (q) => s[Math.min(s.length - 1, Math.max(0, Math.ceil(q * s.length) - 1))];
    const conv = Object.fromEntries((o.drawsFor ?? [128, 256, 384, 512]).filter((n) => n <= N).map((n) => [n, pairInterval(study, v, ref, k, PLAN.level, n).intervalPct?.map(r4)]));
    // bootstrap SE of the 90 % endpoints (fixed seed)
    let seed = 12345; const rnd = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
    const fin = s.filter(isFin), B = 200, los = [], his = [];
    for (let b = 0; b < B && fin.length > 10; b++) { const bs = Array.from({ length: fin.length }, () => fin[Math.floor(rnd() * fin.length)]).sort((x, y) => x - y); los.push(quantile7(bs, 0.05)); his.push(quantile7(bs, 0.95)); }
    const sd = (xs) => { const m = mean(xs); return xs.length > 1 ? Math.sqrt(xs.reduce((a, x) => a + (x - m) ** 2, 0) / (xs.length - 1)) : null; };
    const d = st?.intervalPct && re.intervalPct ? Math.max(Math.abs(st.intervalPct[0] - re.intervalPct[0]), Math.abs(st.intervalPct[1] - re.intervalPct[1])) : null;
    if (isFin(d)) maxDiff = Math.max(maxDiff, d);
    infeas += re.infeasibleVariant + re.infeasibleRef + re.bothInfeasible;
    // bimodality / tail check: share of draws on the far side of zero from the nominal
    const opp = isFin(re.nominalPct) && re.nominalPct !== 0 ? fin.filter((x) => sgn(x) === -sgn(re.nominalPct)).length / Math.max(1, fin.length) : null;
    iv.push({ variant: short(v), metric: k, n: re.n, nominalPct: r4(re.nominalPct), medianPct: r4(re.medianPct), interval90: re.intervalPct?.map(r4), interval95: re.interval95Pct?.map(r4), stored90: st?.intervalPct?.map(r4) ?? null, maxAbsDiffToStoredPt: r4(d), nearestRank90: s.length ? [r4(nr(0.05)), r4(nr(0.95))] : null, convergence: conv, bootstrapSE90: [r4(sd(los)), r4(sd(his))], nominalInsideInterval90: re.intervalPct && isFin(re.nominalPct) ? re.nominalPct >= re.intervalPct[0] && re.nominalPct <= re.intervalPct[1] : null, shareOppositeSignToNominal: r4(opp), infeasible: re.infeasibleVariant + re.infeasibleRef + re.bothInfeasible });
  }
  out.intervals = iv;
  // what the final intervals already fix under §4.4: an interval that includes 0 allows only tie / inconclusive
  out.reachable = iv.filter((r) => ['missionEnergyWh', 'enduranceMin', 'cruisePowerW', 'hoverPowerW', 'tw', 'twBalanced', 'twBalancedWorst'].includes(r.metric) && Array.isArray(r.interval90)).map((r) => {
    const [lo, hi] = r.interval90, inc = lo <= 0 && hi >= 0;
    const worseSide = (UNC_BETTER[r.metric] ?? 'low') === 'low' ? (lo > 0 ? 'worse' : 'better') : (lo > 0 ? 'better' : 'worse');
    return { variant: r.variant, metric: r.metric, interval90: r.interval90, nominalPct: r.nominalPct, includesZero: inc, reachable: inc ? 'tie or inconclusive only (the interval includes 0)' : `tie (|Δ| < 1 %), small ${worseSide} (1–3 %), ${worseSide} (> 3 %), or inconclusive; a Δ of the other sign is inconclusive (nominal) or flagged` };
  });
  out.intervalCheck = { maxAbsDiffToStoredPt: r4(maxDiff), infeasibleDrawDesigns: infeas };
  if (maxDiff > 1e-9) finding(maxDiff > 0.01 ? 'high' : 'low', `re-derived 90 % intervals differ from the stored summary by up to ${maxDiff.toExponential(2)} pt`);
  // (4) drivers: Spearman of each pair Δ with every LHS column (top 5 per pair × metric for the energy metrics)
  const drivers = [];
  for (const v of variants) for (const k of ['missionEnergyWh', 'cruisePowerW', 'hoverPowerW', 'enduranceMin', 'twBalanced']) {
    const p = pairedPctDiffs(study.draws, v, ref, k);
    const idx = p.xs.map((x, i) => (isFin(x) ? i : -1)).filter((i) => i >= 0);
    if (idx.length < 20 || new Set(idx.map((i) => p.xs[i].toPrecision(9))).size < 3) { drivers.push({ variant: short(v), metric: k, top: [], note: 'constant Δ (no spread)' }); continue; }
    const y = idx.map((i) => p.xs[i]);
    const rs = dimInfo.map((di) => ({ entry: di.entry, key: di.key, scope: di.scope, rho: spearman(idx.map((i) => LHS[i][di.i]), y) })).filter((x) => isFin(x.rho)).sort((a, b) => Math.abs(b.rho) - Math.abs(a.rho));
    drivers.push({ variant: short(v), metric: k, top: rs.slice(0, 5).map((x) => ({ entry: x.entry, key: x.key, scope: x.scope, rho: r4(x.rho) })) });
  }
  out.drivers = drivers;
  // pairing strength: correlation of ref and variant values across draws
  out.pairingStrength = variants.map((v) => ({ variant: short(v), ...Object.fromEntries(['missionEnergyWh', 'hoverPowerW', 'cruisePowerW'].map((k) => { const a = [], b = []; for (const d of study.draws) { const x = d.results?.[v]?.metrics?.[k], y = d.results?.[ref]?.metrics?.[k]; if (isFin(x) && isFin(y)) { a.push(x); b.push(y); } } return [k, r4(pearson(a, b))]; })) }));
  // placement dims must not move the reference (sampling noise only)
  const refNoise = [];
  for (const di of dimInfo.filter((d) => d.scope === 'placement')) for (const k of ['missionEnergyWh', 'hoverPowerW']) {
    const y = study.draws.map((d) => d.results?.[ref]?.metrics?.[k]);
    const idx = y.map((x, i) => (isFin(x) ? i : -1)).filter((i) => i >= 0);
    refNoise.push({ entry: di.entry, key: short(di.key), metric: k, rho: r4(spearman(idx.map((i) => LHS[i][di.i]), idx.map((i) => y[i]))) });
  }
  const maxRef = refNoise.reduce((a, x) => Math.max(a, Math.abs(x.rho ?? 0)), 0);
  out.referenceVsPlacementDims = { maxAbsRho: r4(maxRef), expectedNoise95: r4(1.96 / Math.sqrt(N - 1)), rows: refNoise };
  if (maxRef > 3.5 / Math.sqrt(N - 1)) finding('high', `a placement dim correlates with the reference's own metric (|ρ| ${maxRef.toFixed(3)}): the reference is not independent of placement scope`);
  // (5) re-evaluate a subsample of draws (pairing and mapping are real)
  if (o.recheck > 0) {
    const pick = Array.from({ length: o.recheck }, (_, j) => Math.floor(((j + 0.5) / o.recheck) * N));
    const rows = [];
    for (const i of pick) for (const d of ids) {
      const r = U.evaluateDraw(plan, d, LHS[i], study.meta.quick ? { vMax: 20 } : {});
      const st = study.draws[i]?.results?.[d];
      const ks = ['missionEnergyWh', 'hoverPowerW', 'cruisePowerW', 'tw', 'mtow'];
      const rel = ks.map((k) => (isFin(r.metrics?.[k]) && isFin(st?.metrics?.[k]) ? Math.abs(r.metrics[k] / st.metrics[k] - 1) : null)).filter(isFin);
      rows.push({ draw: i, design: short(d), maxRelDiff: rel.length ? Math.max(...rel) : null, feasibleMatch: !!r.feasible === !!st?.feasible });
    }
    const worst = rows.reduce((a, x) => Math.max(a, x.maxRelDiff ?? 0), 0);
    out.recheck = { draws: pick, designs: ids.length, evaluations: rows.length, maxRelDiff: worst, allFeasibilityMatch: rows.every((x) => x.feasibleMatch), rows };
    if (worst > 1e-6) finding('high', `re-evaluated draws differ from the stored results by up to ${(100 * worst).toFixed(4)} %: draw ↔ LHS row mapping or code changed`);
  }
  return { out, plan, LHS };
}

function renderAuditMd(A) {
  const L = [];
  L.push('# Placement uncertainty study — audit', '');
  L.push(`Audited file: \`${A.meta.source}\` (${A.meta.draws} draws × ${A.meta.dims} dims, seed ${A.meta.seed}). Generated ${A.meta.generated} by \`node scripts/placement-verdicts.js --uncertainty-audit\`. PLAN §4.5, D3 item 1.`, '');
  L.push('## Findings', '', ...(A.findings.length ? A.findings.map((f) => `- **${f.severity}**: ${f.text}`) : ['- none of severity high / medium (details below)']), '');
  L.push('## 1. Latin-hypercube stratification', '', `Regenerated with \`latinHypercube(${A.meta.draws}, ${A.meta.dims}, ${A.meta.seed})\`: every dimension ${A.lhs.perfectlyStratified ? 'has exactly one draw per stratum (no empty or duplicate strata, all u in (0, 1))' : 'is NOT perfectly stratified'}. Largest |Spearman| between two columns ${A.lhs.maxColumnSpearman} (dims ${A.lhs.maxColumnPair?.join(' / ')}; random-pairing noise ≈ ${A.lhs.expectedNoiseRho} per pair, the maximum over ${A.meta.dims * (A.meta.dims - 1) / 2} pairs is expected near 4×).`, '');
  L.push('## 2. Pairing scopes', '', `Dimensions by scope: ${Object.entries(A.pairing.dimsByScope).map(([k, v]) => `${v} ${k}`).join(', ')} (stored: ${Object.entries(A.meta.storedDimsByScope || {}).map(([k, v]) => `${v} ${k}`).join(', ')}). Each dimension was probed by moving its u alone and recording which designs' drawn values change.`, '');
  L.push(`- shared / design dims not acting on all 11 designs: ${A.pairing.checks.sharedOrDesignNotOnAll.length ? A.pairing.checks.sharedOrDesignNotOnAll.join('; ') : 'none'}`);
  L.push(`- E1 download coefficient: ${A.pairing.checks.e1.map((x) => `${x.scope}, acts on ${x.usedBy.length} designs`).join('; ')}`);
  L.push(`- placement dims acting on the reference: ${A.pairing.checks.placementDimsOnRef.length ? A.pairing.checks.placementDimsOnRef.join(', ') : 'none'}; placement dims shared by several designs: ${A.pairing.checks.placementDimsOnSeveralDesigns.length ? A.pairing.checks.placementDimsOnSeveralDesigns.join('; ') : 'none'}`);
  L.push(`- short-pods propeller dims (D3 item 1): ${A.pairing.checks.shortPodsPropDims.join('; ')}`);
  L.push(`- component dims: ${A.pairing.checks.componentDims.join('; ')}`);
  L.push(`- every dimension used by several designs draws the same value for all of them: ${A.pairing.checks.sameValueOnEveryUser ? 'yes' : 'NO'}; dimensions acting on no design: ${A.pairing.checks.dimsActingOnNoDesign.length ? A.pairing.checks.dimsActingOnNoDesign.join(', ') : 'none'}`, '');
  L.push(table(['dim', 'entry', 'scope', 'key', 'acts on'], A.pairing.dims.map((d) => [d.i, d.entry, d.scope, short(d.key), d.usedBy.length === 11 ? 'all 11' : d.usedBy.join(', ') || 'none'])), '');
  L.push('Pairing strength (Pearson correlation of the reference and the variant across draws):', '', table(['variant', 'mission energy', 'hover power', 'cruise power'], A.pairingStrength.map((r) => [r.variant, r.missionEnergyWh, r.hoverPowerW, r.cruisePowerW])), '');
  L.push(`Placement dims against the reference's own metrics: max |ρ| ${A.referenceVsPlacementDims.maxAbsRho} (95 % noise band ±${A.referenceVsPlacementDims.expectedNoise95}).`, '');
  if (A.recheck) L.push(`Re-evaluation of ${A.recheck.draws.length} draws (${A.recheck.draws.join(', ')}) × ${A.recheck.designs} designs through \`evaluateDraw\` with the regenerated LHS rows: largest relative difference to the stored results ${A.recheck.maxRelDiff.toExponential(2)}; feasibility ${A.recheck.allFeasibilityMatch ? 'identical' : 'DIFFERS'}.`, '');
  L.push('## 3. Interval computation and convergence', '', `Re-derived from the raw draws (type-7 quantiles, infeasible draws counted on the worse side): largest difference to the stored 90 % intervals ${A.intervalCheck.maxAbsDiffToStoredPt} pt; infeasible draw-designs ${A.intervalCheck.infeasibleDrawDesigns}.`, '');
  L.push(table(['variant', 'metric', 'nominal Δ %', 'median %', '90 % (type 7)', '90 % (nearest rank)', '95 %', 'n = 128', 'n = 256', 'n = 384', 'bootstrap SE lo / hi', 'nominal in 90 %', 'share opposite sign'], A.intervals.filter((r) => ['missionEnergyWh', 'enduranceMin', 'cruisePowerW', 'hoverPowerW', 'tw', 'twBalanced', 'twBalancedWorst'].includes(r.metric)).map((r) => [r.variant, r.metric, r.nominalPct, r.medianPct, JSON.stringify(r.interval90), JSON.stringify(r.nearestRank90), JSON.stringify(r.interval95), JSON.stringify(r.convergence[128]), JSON.stringify(r.convergence[256]), JSON.stringify(r.convergence[384]), r.bootstrapSE90.join(' / '), r.nominalInsideInterval90 == null ? '—' : r.nominalInsideInterval90 ? 'yes' : 'NO', r.shareOppositeSignToNominal])), '');
  L.push('## 4. Largest drivers per variant (Spearman ρ of the paired Δ with each input dimension)', '', table(['variant', 'metric', 'top drivers (entry [key] ρ)'], A.drivers.map((d) => [d.variant, d.metric, d.top.length ? d.top.map((x) => `${x.entry} [${short(x.key)}] ${x.rho}`).join('; ') : d.note])), '');
  if (A.notes?.length) L.push('## 5. Notes and plausibility', '', ...A.notes.map((n) => `- ${n}`), '');
  if (A.reachable?.length) L.push('## 6. What the final intervals already fix under §4.4', '', 'The energy rule calls "tie" whenever the paired 90 % interval includes zero, so for these rows no flown Δ can give a non-tie class other than "inconclusive" (energy-class primaries and the T/W rows the hypotheses use; T/W, hover power and endurance take the trim Δ).', '', table(['variant', 'metric', 'nominal Δ %', '90 % interval', 'classes reachable'], A.reachable.map((r) => [r.variant, r.metric, r.nominalPct, JSON.stringify(r.interval90), r.reachable])), '');
  return L.join('\n');
}

// ================================================================================================ CLI
export function parseArgs(argv) {
  const o = { results: 'docs/placement-study/campaign/results.jsonl', uncertainty: 'docs/placement-study/campaign/uncertainty.json', summary: 'docs/placement-study/campaign/summary.json', useSummary: true, out: 'docs/placement-study/results', write: true, versionTag: null, label: null, expand: true, audit: false, recheck: 0 };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = () => { const v = argv[++i]; if (v == null) throw new Error(`${a} needs a value`); return v; };
    if (a === '--results') o.results = next();
    else if (a === '--uncertainty') o.uncertainty = next();
    else if (a === '--summary') o.summary = next();
    else if (a === '--no-summary') o.useSummary = false;
    else if (a === '--out') o.out = next();
    else if (a === '--no-write') o.write = false;
    else if (a === '--version-tag') o.versionTag = next();
    else if (a === '--label') o.label = next();
    else if (a === '--no-expand') o.expand = false;
    else if (a === '--uncertainty-audit') o.audit = true;
    else if (a === '--recheck') o.recheck = Math.max(0, parseInt(next(), 10) || 0);
    else if (a === '--help' || a === '-h') o.help = true;
    else throw new Error(`unknown argument ${a}`);
  }
  return o;
}
const readJson = (f) => { try { return JSON.parse(fs.readFileSync(path.resolve(ROOT, f), 'utf8')); } catch { return null; } };
const writeOut = (dir, name, obj, md) => { fs.mkdirSync(dir, { recursive: true }); fs.writeFileSync(path.join(dir, `${name}.json`), JSON.stringify(obj, (k, v) => (typeof v === 'number' && !Number.isFinite(v) ? (Number.isNaN(v) ? null : v > 0 ? 'Infinity' : '-Infinity') : v), 1) + '\n'); fs.writeFileSync(path.join(dir, `${name}.md`), md + '\n'); };

export async function main(argv = process.argv.slice(2)) {
  const o = parseArgs(argv);
  if (o.help) { console.log(fs.readFileSync(SELF, 'utf8').split('\n').slice(1, 57).map((l) => l.replace(/^\/\/ ?/, '')).join('\n')); return 0; }
  const study = readJson(o.uncertainty);
  if (o.audit) {
    if (!study) throw new Error(`cannot read ${o.uncertainty}`);
    const { out } = await auditUncertainty(study, { recheck: o.recheck, source: o.uncertainty });
    out.notes = auditNotes(out);
    const md = renderAuditMd(out);
    if (o.write) { writeOut(path.resolve(ROOT, o.out), 'uncertainty-audit', out, md); process.stderr.write(`wrote ${o.out}/uncertainty-audit.json, .md\n`); } else process.stdout.write(md + '\n');
    return 0;
  }
  await loadScoreRun();
  const resultsPath = path.resolve(ROOT, o.results);
  const lines = readLines(resultsPath);
  let views, grids = null, meta = {};
  if (o.expand) {
    const summaryTag = o.useSummary ? readJson(o.summary)?.version : null;
    const b = await buildViews(lines, { versionTag: o.versionTag ?? summaryTag ?? null });
    views = b.views; grids = b.grids;
    meta = { versionTag: b.versionTag, expandedKeys: b.expandedKeys, matchedKeys: b.matched, unmatchedLines: b.unmatchedLines, missingKeys: b.missingKeys, nTilt: b.nTilt };
    if (b.unmatchedLines > 0.01 * lines.length) process.stderr.write(`warning: ${b.unmatchedLines} of ${lines.length} result lines match no expanded run key (version tag ${b.versionTag}?)\n`);
    meta.ref = b.ref; meta.variants = b.designs.filter((d) => d !== b.ref);
  } else { views = viewsFromLines(lines); grids = await campaignGrids(); meta = { note: 'no expansion: shared runs appear only under their first group' }; }
  const R = computeVerdicts(views, study, { ref: meta.ref, variants: meta.variants, nTilt: meta.nTilt ?? null, grids });
  const summary = o.useSummary ? readJson(o.summary) : null;
  const filledInScratch = lines.filter((l) => l.filledInScratch).length;
  const partial = (meta.missingKeys ?? 0) > 0 || filledInScratch > 0 || !o.expand;
  let criterion = {};
  try { const { PLACEMENTS } = await import('../src/vehicle/placements.js'); criterion = Object.fromEntries(Object.entries(PLACEMENTS).map(([k, p]) => [k, p.criterion])); } catch { /* criterion is decoration only */ }
  const rep = {
    // placement-verdicts/1 scorecard document at the top level (scripts/placement-figures.js reads these keys); detail below
    ...verdictsDocument(R, { partial, label: o.label, criterion }),
    meta: { generated: new Date().toISOString(), label: o.label, resultsFile: o.results, lines: lines.length, uncertaintyFile: study ? o.uncertainty : null, summaryFile: summary ? o.summary : null, partial, filledInScratch, ...meta },
    plan: PLAN, ruleMap: RULE_MAP, ...R, diff: summary ? diffAgainstSummary(R, summary) : null,
  };
  const md = renderMd(rep);
  if (o.write) { writeOut(path.resolve(ROOT, o.out), 'verdicts', rep, md); process.stderr.write(`wrote ${o.out}/verdicts.json, verdicts.md${rep.meta.partial ? ' (PARTIAL data)' : ''}\n`); } else process.stdout.write(md + '\n');
  return 0;
}
/** Plausibility notes of the audit (derived from its numbers). */
function auditNotes(A) {
  const n = [];
  const odd = A.intervals.filter((r) => r.nominalInsideInterval90 === false);
  if (odd.length) n.push(`nominal Δ outside its own 90 % interval: ${odd.map((r) => `${r.variant} ${r.metric} (nominal ${r.nominalPct}, 90 % ${JSON.stringify(r.interval90)})`).join('; ')} — the 'inconclusive' test compares the flown Δ with this nominal Δ, so a skewed input distribution (median ≠ nominal) matters there.`);
  const DEC = ['missionEnergyWh', 'cruisePowerW', 'hoverPowerW', 'enduranceMin', 'tw', 'twBalanced', 'twBalancedWorst'];
  const near0 = (iv) => (Math.abs(iv[0]) < Math.abs(iv[1]) ? 0 : 1);
  const unstable = A.intervals.filter((r) => DEC.includes(r.metric) && r.convergence?.[256] && r.interval90 && (() => { const k = near0(r.interval90); const a = r.convergence[256][k], b = r.interval90[k]; return Math.sign(a) !== Math.sign(b) || Math.abs(a - b) > 0.25; })());
  if (unstable.length) n.push(`decision-relevant 90 % endpoint (the one nearer zero) crossing zero or moving by > 0.25 pt between 256 and 512 draws: ${unstable.map((r) => `${r.variant} ${r.metric} (${JSON.stringify(r.convergence[256])} → ${JSON.stringify(r.interval90)})`).join('; ')}`);
  const marginal = A.intervals.filter((r) => DEC.includes(r.metric) && r.interval90 && r.bootstrapSE90?.every(isFin) && (() => { const k = near0(r.interval90); return Math.abs(r.interval90[k]) < 2 * r.bootstrapSE90[k] && Math.abs(r.nominalPct ?? 0) >= 1; })());
  if (marginal.length) n.push(`interval end within 2 bootstrap SE of zero for a quantity with |nominal Δ| ≥ 1 % (whether "the interval excludes zero" is marginal there): ${marginal.map((r) => `${r.variant} ${r.metric} (${JSON.stringify(r.interval90)}, SE ${r.bootstrapSE90.join(' / ')})`).join('; ')}`);
  const users = new Map((A.pairing?.dims || []).map((d) => [`${d.entry}|${d.key}`, d.usedBy]));
  const comp = A.drivers.filter((d) => d.top[0] && d.top[0].scope === 'component' && !(users.get(`${d.top[0].entry}|${d.top[0].key}`) || []).includes('ref'));
  if (comp.length) n.push(`paired Δ dominated by a component draw the reference does not share (D3 item 1: the variant's own component has its own draw): ${comp.map((d) => `${d.variant} ${d.metric} (${d.top[0].entry} [${short(d.top[0].key)}] ρ ${d.top[0].rho})`).join('; ')}`);
  const spur = A.drivers.flatMap((d) => d.top.filter((x) => { const u = users.get(`${x.entry}|${x.key}`) || []; return !u.includes(d.variant) && !u.includes('ref'); }).map((x) => ({ ...x, variant: d.variant, metric: d.metric })));
  if (spur.length) n.push(`top-5 "drivers" that act on neither the variant nor the reference (spurious: random LHS column correlation, no correlation control in latinHypercube; largest |ρ| ${Math.max(...spur.map((x) => Math.abs(x.rho))).toFixed(3)}): ${spur.length} entries, e.g. ${spur.slice(0, 4).map((x) => `${x.variant} ${x.metric}: ${x.entry} [${short(x.key)}] ${x.rho}`).join('; ')}. Drivers with |ρ| below ≈ 0.17 are not interpretable.`);
  n.push('The nominal Δ is the unperturbed model (evaluateDraw with u = null → applyValues(null)), i.e. every placement input at its model value — pusher-wake loss 0 of U(0, 6 %), nacelle / stand-in drag ×1.0 of U(×0.5, ×2.0), structure mass ×1.0 of U(×0.8, ×1.3) — not at its median. For one-sided inputs the nominal therefore sits in a tail of the paired distribution (swap-pusher: at the no-loss end; wingtip-tilt, collective-shaft, low-boom: below the median). The flown campaign uses the same model values, so the inconclusive test (flown vs nominal) compares like with like; the interval carries the input ranges.');
  n.push('summarizePlacement (src/analysis/uncertainty.js) drops non-finite draw values before taking quantiles, which differs from "infeasible draws are counted, never dropped" (§4.5); it has no effect here because no draw of any design is infeasible or missing (n = 512 everywhere; this audit re-derives every interval with infeasible draws counted on the worse side and gets identical numbers).');
  const bim = A.intervals.filter((r) => isFin(r.shareOppositeSignToNominal) && r.shareOppositeSignToNominal > 0.05 && Math.abs(r.nominalPct) > 1);
  if (bim.length) n.push(`more than 5 % of the draws on the other side of zero from a nominal |Δ| > 1 %: ${bim.map((r) => `${r.variant} ${r.metric} (${(100 * r.shareOppositeSignToNominal).toFixed(1)} %)`).join('; ')}`);
  const zero = A.intervals.filter((r) => Array.isArray(r.interval90) && r.interval90[0] === 0 && r.interval90[1] === 0);
  if (zero.length) n.push(`identically zero Δ (the placement cannot move the quantity in this model): ${zero.map((r) => `${r.variant} ${r.metric}`).join(', ')}`);
  return n;
}

if (process.argv[1] && path.resolve(process.argv[1]) === SELF) {
  main().then((c) => { process.exitCode = c; }).catch((e) => { console.error(e && e.stack ? e.stack : e); process.exit(2); });
}
