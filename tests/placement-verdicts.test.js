// Unit tests of scripts/placement-verdicts.js (the independent PLAN §4.4 implementation) on hand-made inputs: every
// branch of every rule, the paired-interval derivation, hypothesis bookkeeping and the diff against a summary.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  PLAN, wilson, disjoint, quantile7, spearman, decideEnergyClass, decidePassRate, decideContinuousPair, envelopeOf,
  decideEnvelopePair, robustVerdict, tiltExposure, decideExposure, combineG14, requirementFlags, pairedPctDiffs,
  pairInterval, ruleOutcome, valueOutcome, success, setScoreRun, CRIT, completedWh, computeVerdicts, diffAgainstSummary,
  parseArgs, renderMd, RULE_MAP, verdictsDocument, docVerdict, DOC_VERDICTS, SCORECARD_COLUMNS, VERDICTS_DOC_SCHEMA, buildViews,
} from '../scripts/placement-verdicts.js';
import { wilson as campaignWilson } from '../src/analysis/campaign.js';

const stubScore = (m) => ({ invalid: !!m.invalid, limitViolation: !!m.limitViolation, modelDomain: !!m.modelDomain });
setScoreRun(stubScore);

// ------------------------------------------------------------------------------------------------ statistics
test('wilson: matches the closed form and the campaign helper (verified before reuse in nothing: own code)', () => {
  for (const [k, n] of [[0, 10], [3, 10], [10, 10], [7, 48], [45, 45], [1, 1]]) {
    const a = wilson(k, n), b = campaignWilson(k, n);
    assert.ok(Math.abs(a.lo - b.lo) < 1e-12 && Math.abs(a.hi - b.hi) < 1e-12, `${k}/${n}`);
  }
  const w = wilson(5, 10);
  assert.equal(w.p, 0.5);
  assert.ok(Math.abs(w.lo - 0.2366) < 1e-4 && Math.abs(w.hi - 0.7634) < 1e-4);
  assert.deepEqual(wilson(0, 0), { k: 0, n: 0, p: null, lo: null, hi: null });
  assert.equal(PLAN.wilsonZ, 1.96);
});
test('disjoint, quantile7 (incl. ±Infinity), spearman', () => {
  assert.equal(disjoint({ lo: 0, hi: 0.4 }, { lo: 0.5, hi: 1 }), true);
  assert.equal(disjoint({ lo: 0, hi: 0.5 }, { lo: 0.5, hi: 1 }), false);   // touching is not disjoint
  assert.equal(quantile7([1, 2, 3, 4, 5], 0.5), 3);
  assert.equal(quantile7([1, 2, 3, 4], 0.5), 2.5);
  assert.equal(quantile7([0, 10], 0.05), 0.5);
  assert.equal(quantile7([1, 2, Infinity], 0.95), Infinity);
  assert.equal(quantile7([-Infinity, 1, 2], 0.05), -Infinity);
  assert.equal(quantile7([], 0.5), null);
  assert.ok(Math.abs(spearman([1, 2, 3, 4], [10, 20, 30, 40]) - 1) < 1e-12);
  assert.ok(Math.abs(spearman([1, 2, 3, 4], [4, 3, 2, 1]) + 1) < 1e-12);
});

// ------------------------------------------------------------------------------------------------ energy rule
test('energy: n/a without Δ', () => {
  assert.equal(decideEnergyClass({ deltaPct: null }).verdict, 'n/a');
  assert.equal(decideEnergyClass({ deltaPct: NaN }).verdict, 'n/a');
});
test('energy: inconclusive on sign disagreement or a gap > 1 pt (checked first)', () => {
  let r = decideEnergyClass({ deltaPct: 2.0, intervalPct: [1, 3], nominalPct: -0.5 });
  assert.equal(r.verdict, 'inconclusive');
  assert.match(r.reasons[0], /disagree in sign/);
  r = decideEnergyClass({ deltaPct: 5.0, intervalPct: [2, 8], nominalPct: 3.5 });
  assert.equal(r.verdict, 'inconclusive');
  assert.match(r.reasons[0], /differ by 1.50 pt/);
  // exactly 1 pt is not "more than 1 percentage point"
  assert.equal(decideEnergyClass({ deltaPct: 4.0, intervalPct: [2, 8], nominalPct: 3.0 }).verdict, 'worse');
  // a zero nominal has no sign
  assert.equal(decideEnergyClass({ deltaPct: 0.5, intervalPct: [-1, 1], nominalPct: 0 }).verdict, 'tie');
  // PLAN D4 item 2: both |Δ| and |nominal Δ| below the 1 % floor → tie (flagged; the literal §4.4 reading is inconclusive)
  r = decideEnergyClass({ deltaPct: -0.002, intervalPct: [0.001, 0.003], nominalPct: 0.002 });
  assert.equal(r.verdict, 'tie');
  assert.equal(r.flags.floorExemptionApplies, true);
  assert.equal(r.literal, 'inconclusive');
  assert.match(r.reasons[0], /floor exemption \(D4 item 2\)/);
  assert.match(r.literalReasons[0], /disagree in sign/);
  // a gap inside the floor without sign change is not inconclusive
  assert.equal(decideEnergyClass({ deltaPct: 0.3, intervalPct: [0.1, 0.5], nominalPct: 0.6 }).verdict, 'tie');
});
test('energy: floor tie, no interval, interval including zero', () => {
  let r = decideEnergyClass({ deltaPct: 0.99, intervalPct: [0.5, 1.5], nominalPct: 0.9 });
  assert.equal(r.verdict, 'tie');
  assert.match(r.reasons[0], /floor/);
  r = decideEnergyClass({ deltaPct: 2.5, intervalPct: null, nominalPct: null });
  assert.equal(r.verdict, 'no interval');
  assert.equal(r.tierIfExcludesZero, 'small worse');
  assert.equal(decideEnergyClass({ deltaPct: -4, intervalPct: null }).tierIfExcludesZero, 'better');
  assert.equal(decideEnergyClass({ deltaPct: 0.4, intervalPct: null }).verdict, 'tie');
  r = decideEnergyClass({ deltaPct: 5, intervalPct: [-0.5, 9], nominalPct: 5.2 });
  assert.equal(r.verdict, 'tie');
  assert.equal(r.flags.intervalIncludesZero, true);
  assert.equal(decideEnergyClass({ deltaPct: 5, intervalPct: [0, 9], nominalPct: 5.2 }).verdict, 'tie');   // zero endpoint included
});
test('energy: small / better / worse tiers, both directions and both senses', () => {
  const t = (deltaPct, better = 'low', iv = null) => decideEnergyClass({ deltaPct, intervalPct: iv ?? (deltaPct > 0 ? [0.2, 2 * deltaPct] : [2 * deltaPct, -0.2]), nominalPct: deltaPct, better }).verdict;
  assert.equal(t(1.0), 'small worse');          // 1 % ≤ |Δ|
  assert.equal(t(3.0), 'small worse');          // |Δ| ≤ 3 %
  assert.equal(t(3.0001), 'worse');
  assert.equal(t(-1.5), 'small better');
  assert.equal(t(-7), 'better');
  assert.equal(t(2, 'high'), 'small better');   // endurance / T/W: higher is better
  assert.equal(t(-2, 'high'), 'small worse');
  assert.equal(t(6, 'high'), 'better');
  assert.equal(t(-6, 'high'), 'worse');
});
test('energy: interval excluding zero on the other side of Δ is inconclusive (PLAN D4 item 3), flagged; literal keeps the tier', () => {
  const r = decideEnergyClass({ deltaPct: -1.5, intervalPct: [0.2, 3.0], nominalPct: -1.2 });
  assert.equal(r.verdict, 'inconclusive');
  assert.match(r.reasons[0], /other side of Δ.*D4 item 3/);
  assert.equal(r.literal, 'small better');
  assert.equal(r.flags.intervalOppositeSide, true);
  assert.equal(decideEnergyClass({ deltaPct: 4, intervalPct: [-6, -0.5], nominalPct: 3.5, better: 'high' }).verdict, 'inconclusive');
  const ok = decideEnergyClass({ deltaPct: 1.5, intervalPct: [0.2, 3.0], nominalPct: 1.2 });
  assert.equal(ok.flags.intervalOppositeSide, false);
  assert.equal(ok.verdict, 'small worse');
  assert.equal(ok.literal, 'small worse');
  assert.equal(ok.literalReasons, undefined, 'literal reasons only where the readings differ');
});

// ------------------------------------------------------------------------------------------------ pass rates
test('pass rate: disjoint Wilson intervals decide, overlap ties, empty is n/a', () => {
  assert.equal(decidePassRate({ k: 2, n: 30 }, { k: 28, n: 30 }).verdict, 'better');
  assert.equal(decidePassRate({ k: 28, n: 30 }, { k: 2, n: 30 }).verdict, 'worse');
  assert.equal(decidePassRate({ k: 10, n: 16 }, { k: 13, n: 16 }).verdict, 'tie');
  assert.equal(decidePassRate({ k: 0, n: 0 }, { k: 3, n: 4 }).verdict, 'n/a');
  assert.equal(decidePassRate(null, { k: 3, n: 4 }).verdict, 'n/a');
});

// ------------------------------------------------------------------------------------------------ continuous
test('continuous: > 25 % AND disjoint spreads; both senses', () => {
  assert.equal(decideContinuousPair([1.0, 1.1, 1.2], [0.5, 0.6, 0.7]).verdict, 'better');
  assert.equal(decideContinuousPair([0.5, 0.6, 0.7], [1.0, 1.1, 1.2]).verdict, 'worse');
  const ov = decideContinuousPair([1.0, 0.4, 1.2], [0.5, 0.6, 0.7]);   // ≈ 31 % lower, spreads overlap
  assert.equal(ov.verdict, 'tie');
  assert.equal(ov.disjoint, false);
  const small = decideContinuousPair([1.0, 1.05], [0.85, 0.9]);         // disjoint, ≈ 15 %
  assert.equal(small.verdict, 'tie');
  assert.equal(small.disjoint, true);
  assert.ok(small.rel < 0.25);
  assert.equal(decideContinuousPair([1, 1.1], [1.6, 1.8], 'high').verdict, 'better');
  assert.equal(decideContinuousPair([1.6, 1.8], [1, 1.1], 'high').verdict, 'worse');
  assert.equal(decideContinuousPair([], [1]).verdict, 'n/a');
  assert.equal(decideContinuousPair([1, 1], [1, 1]).verdict, 'tie');
  // rel uses (worse − better)/worse: 1.0 vs 0.75 is exactly 25 % → not > 25 %
  assert.equal(decideContinuousPair([1.0, 1.0], [0.75, 0.75]).verdict, 'tie');
  assert.equal(decideContinuousPair([1.0, 1.0], [0.74, 0.74]).verdict, 'better');
});

// ------------------------------------------------------------------------------------------------ envelopes
const W = [0, 3, 5, 6.5, 8];
function grid(passUpTo, { dirs = [0, 90, 180], seeds = 3, failDir = null, partialAt = null, missingAt = null } = {}) {
  const c = [];
  for (const w of W) for (const dir of w === 0 ? [0] : dirs) for (let s = 0; s < seeds; s++) {
    let ok = w <= passUpTo;
    if (failDir != null && dir === failDir && w > 0) ok = false;
    if (partialAt != null && w === partialAt && s === 0) ok = false;   // one seed of three fails in every direction
    c.push({ w, dir, ok: missingAt === w && s === 0 && dir === (w === 0 ? 0 : dirs[0]) ? null : ok });
  }
  return c;
}
test('envelopeOf: largest wind with every direction ≥ 2/3 up to it; null; incomplete', () => {
  assert.equal(envelopeOf(grid(5), W).env, 5);
  assert.equal(envelopeOf(grid(8), W).env, 8);
  assert.equal(envelopeOf(grid(-1), W).env, null);
  assert.equal(envelopeOf(grid(-1), W).idx, -1);
  assert.equal(envelopeOf(grid(8, { failDir: 90 }), W).env, 0);          // one direction fails from the first wind
  assert.equal(envelopeOf(grid(8, { partialAt: 6.5 }), W).env, 8);       // 2/3 of seeds still passes
  const e = envelopeOf(grid(8, { missingAt: 5 }), W);
  assert.equal(e.complete, false);
  assert.deepEqual(e.pooled[3], { k: 9, n: 9 });
  // a failure above a gap does not count: the envelope is the first break
  const c = grid(8).map((x) => (x.w === 3 ? { ...x, ok: false } : x));
  assert.equal(envelopeOf(c, W).env, 0);
});
test('envelope pair: ≥ 2 steps, 1 step with / without disjoint Wilson at the first failing wind, ties, n/a', () => {
  const env = (passUpTo, o) => envelopeOf(grid(passUpTo, o), W);
  assert.equal(decideEnvelopePair(env(5), env(5), W).verdict, 'tie');
  assert.equal(decideEnvelopePair(env(3), env(6.5), W).verdict, 'better');   // 2 steps
  assert.equal(decideEnvelopePair(env(6.5), env(3), W).verdict, 'worse');
  // 1 step: ref fails 5 m/s entirely (0/9), variant passes it (9/9) → disjoint → called
  let r = decideEnvelopePair(env(3), env(5), W);
  assert.equal(r.verdict, 'better');
  assert.equal(r.wFail, 5);
  // 1 step: the lower design fails 5 m/s only in one direction (6/9 pooled) vs 9/9 → overlap → tie
  const lower = envelopeOf(grid(8).map((x) => (x.w >= 5 && x.dir === 90 ? { ...x, ok: false } : x)), W);
  assert.equal(lower.env, 3);
  r = decideEnvelopePair(env(8), lower, W);
  assert.equal(r.steps, -3);
  assert.equal(r.verdict, 'worse');
  const lower1 = envelopeOf(grid(8).map((x) => (x.w === 8 && x.dir === 90 ? { ...x, ok: false } : x)), W);
  assert.equal(lower1.env, 6.5);
  r = decideEnvelopePair(env(8), lower1, W);
  assert.equal(r.steps, -1);
  assert.equal(r.verdict, 'tie');
  assert.match(r.reasons[0], /overlap/);
  // null envelope (fails at the first wind) is one step below the first grid wind
  r = decideEnvelopePair(env(-1), env(0), W);
  assert.equal(r.steps, 1);
  assert.equal(r.wFail, 0);
  assert.equal(r.verdict, 'tie');      // 3/3 vs 0/3 at 0 m/s: Wilson [44 %, 100 %] vs [0 %, 56 %] overlap
  assert.equal(decideEnvelopePair(null, env(5), W).verdict, 'n/a');
  assert.equal(decideEnvelopePair(env(5, { missingAt: 3 }), env(5), W).verdict, 'n/a');
  // 1 step with no pooled counts at the failing wind → tie
  assert.equal(decideEnvelopePair({ env: 3, idx: 1, pooled: {}, complete: true }, { env: 5, idx: 2, pooled: {}, complete: true }, W).verdict, 'tie');
});
test('envelope pair at the first wind: Wilson of 3/3 vs 0/3 overlap → tie; 15/15 vs 0/15 → called', () => {
  const small = decideEnvelopePair({ env: null, idx: -1, pooled: { 0: { k: 0, n: 3 } }, complete: true }, { env: 0, idx: 0, pooled: { 0: { k: 3, n: 3 } }, complete: true }, W);
  // Wilson(0,3) = [0, 0.56], Wilson(3,3) = [0.44, 1]: overlap → a single grid step without disjoint intervals is a tie
  assert.equal(small.verdict, 'tie');
  const big = decideEnvelopePair({ env: null, idx: -1, pooled: { 0: { k: 0, n: 15 } }, complete: true }, { env: 0, idx: 0, pooled: { 0: { k: 15, n: 15 } }, complete: true }, W);
  assert.equal(big.verdict, 'better');
});

// ------------------------------------------------------------------------------------------------ D-G1, G14, requirements
test('success (D-G1): criterion AND no limit AND not invalid; strict drops DOMAIN-only', () => {
  assert.deepEqual(success(null, CRIT.mission), { primary: null, strict: null });
  assert.equal(success({ missionPass: true }, CRIT.mission).primary, true);
  assert.equal(success({ missionPass: true, limitViolation: true }, CRIT.mission).primary, false);
  assert.equal(success({ missionPass: true, invalid: true }, CRIT.mission).primary, false);
  const d = success({ missionPass: true, modelDomain: true }, CRIT.mission);
  assert.equal(d.primary, true);
  assert.equal(d.strict, false);
  assert.equal(success({ pass: true }, CRIT.mission).primary, true);
  assert.equal(CRIT.hold({ crashed: false, finished: true, gustCtrlMaxM: 1.99 }), true);
  assert.equal(CRIT.hold({ crashed: false, finished: true, gustCtrlMaxM: 2.0 }), false);
  assert.equal(CRIT.hold({ crashed: true, finished: true, gustCtrlMaxM: 0.5 }), false);
  assert.equal(CRIT.safe({ outcome: 'safe landing' }), true);
  assert.equal(completedWh({ finished: true, totalWh: 10 }), 10);
  assert.equal(completedWh({ finished: true, totalWh: 10, quadChutes: 1 }), null);
  assert.equal(completedWh({ finished: true, totalWh: 10, aborts: ['x'] }), null);
  assert.equal(completedWh({ finished: true, crashed: true, totalWh: 10 }), null);
});
test('robustVerdict: a decision that changes with DOMAIN-only runs as failures is not established', () => {
  assert.equal(robustVerdict({ verdict: 'better', reasons: [] }, { verdict: 'better' }).verdict, 'better');
  const r = robustVerdict({ verdict: 'better', reasons: [] }, { verdict: 'tie' });
  assert.equal(r.verdict, 'not established (model domain)');
  assert.equal(r.primaryVerdict, 'better');
  assert.equal(robustVerdict({ verdict: 'tie' }, null).verdict, 'tie');
});
test('G14: exposure, and a "better" needs both rows when N_tilt differs (worse is not downgraded)', () => {
  const e1 = tiltExposure(1, 10, 12), e2 = tiltExposure(2, 2, 12);
  assert.ok(Math.abs(e1.exposure - 1 / 6) < 1e-12);
  assert.ok(e1.lo < e1.exposure && e1.exposure < e1.hi);
  assert.equal(decideExposure(e2, e1).verdict, 'better');
  assert.equal(decideExposure(e1, e2).verdict, 'worse');
  assert.equal(decideExposure(tiltExposure(2, 6, 12), tiltExposure(1, 3, 12)).verdict, 'tie');
  assert.equal(decideExposure(tiltExposure(2, 0, 0), e1).verdict, 'n/a');
  assert.equal(tiltExposure(0, 1, 2).exposure, null);
  assert.equal(combineG14({ verdict: 'better', reasons: [] }, 'tie', 2, 1).verdict, 'tie');
  assert.equal(combineG14({ verdict: 'better', reasons: [] }, 'tie', 2, 1).downgraded, true);
  assert.equal(combineG14({ verdict: 'better', reasons: [] }, 'better', 2, 1).verdict, 'better');
  assert.equal(combineG14({ verdict: 'better', reasons: [] }, 'tie', 2, 2).verdict, 'better');
  assert.equal(combineG14({ verdict: 'worse', reasons: [] }, 'tie', 2, 1).verdict, 'worse');
});
test('requirements: a SKY3 id that moves to fail is "disqualifying unless fixed"', () => {
  assert.equal(requirementFlags(['SKY3-008'], ['SKY3-008']).disqualifying, false);
  const r = requirementFlags(['SKY3-008'], ['SKY3-008', 'SKY3-001']);
  assert.equal(r.status, 'disqualifying unless fixed');
  assert.deepEqual(r.newFails, ['SKY3-001']);
  assert.equal(requirementFlags([], []).status, 'no requirement moves to fail');
  assert.equal(requirementFlags(null, []).status, 'n/a');
});

// ------------------------------------------------------------------------------------------------ paired uncertainty
const study = {
  nominal: { A: { feasible: true, metrics: { missionEnergyWh: 103 } }, R: { feasible: true, metrics: { missionEnergyWh: 100 } } },
  draws: [
    ...Array.from({ length: 18 }, (_, i) => ({ i, results: { A: { feasible: true, metrics: { missionEnergyWh: 100 + 1 + i * 0.25 } }, R: { feasible: true, metrics: { missionEnergyWh: 100 } } } })),
    { i: 18, results: { A: { feasible: false, metrics: { missionEnergyWh: null } }, R: { feasible: true, metrics: { missionEnergyWh: 100 } } } },
    { i: 19, results: { A: { feasible: false, metrics: {} }, R: { feasible: false, metrics: {} } } },
  ],
  summary: { placement: { pairs: [{ a: 'A', b: 'R', metrics: { missionEnergyWh: { intervalPct: [1, 5], nominalPct: 3 } } }] } },
};
test('paired differences: infeasible counted on the worse side, both infeasible counted, nothing dropped silently', () => {
  const p = pairedPctDiffs(study.draws, 'A', 'R', 'missionEnergyWh');
  assert.equal(p.infeasibleA, 1);
  assert.equal(p.bothInfeasible, 1);
  assert.equal(p.n, 19);
  assert.equal(p.xs[18], Infinity);
  assert.equal(p.xs[19], null);
  const q = pairedPctDiffs([{ results: { A: { feasible: true, metrics: { enduranceMin: 50 } }, R: { feasible: false, metrics: {} } } }], 'A', 'R', 'enduranceMin');
  assert.equal(q.xs[0], Infinity);   // ref infeasible on a higher-is-better metric: the variant is ahead
  const r = pairedPctDiffs([{ results: { A: { feasible: false, metrics: {} }, R: { feasible: true, metrics: { enduranceMin: 50 } } } }], 'A', 'R', 'enduranceMin');
  assert.equal(r.xs[0], -Infinity);
});
test('pair interval: type-7 quantiles, nominal Δ, subsample', () => {
  const x = pairInterval(study, 'A', 'R', 'missionEnergyWh');
  assert.ok(Math.abs(x.nominalPct - 3) < 1e-12);
  assert.equal(x.n, 19);
  assert.equal(x.intervalPct[1], Infinity);   // the infeasible draw sits in the top 5 %
  assert.ok(x.intervalPct[0] > 1 && x.intervalPct[0] < 1.3);
  const y = pairInterval(study, 'A', 'R', 'missionEnergyWh', 0.9, 10);
  assert.equal(y.draws, 10);
  assert.ok(y.intervalPct[1] < 4);
});

// ------------------------------------------------------------------------------------------------ hypotheses
test('hypothesis outcome: confirmed / refuted / inconclusive / pending', () => {
  assert.equal(ruleOutcome([{ verdict: 'worse', want: ['worse'] }]), 'confirmed');
  assert.equal(ruleOutcome([{ verdict: 'tie', want: ['better', 'tie'] }, { verdict: 'tie', want: ['tie'] }]), 'confirmed');
  assert.equal(ruleOutcome([{ verdict: 'small worse', want: ['worse'] }]), 'refuted');
  assert.equal(ruleOutcome([{ verdict: 'inconclusive', want: ['tie'] }, { verdict: 'tie', want: ['tie'] }]), 'inconclusive');
  assert.equal(ruleOutcome([{ verdict: 'not established (model domain)', want: ['tie'] }]), 'inconclusive');
  assert.equal(ruleOutcome([{ verdict: 'inconclusive', want: ['tie'] }, { verdict: 'worse', want: ['tie'] }]), 'refuted');
  assert.equal(ruleOutcome([{ verdict: 'n/a', want: ['tie'] }]), 'pending (data missing)');
  assert.equal(ruleOutcome([]), 'pending');
  assert.equal(valueOutcome(2, 1), 'value-only: direction consistent');
  assert.equal(valueOutcome(-2, 1), 'value-only: direction NOT consistent');
  assert.equal(valueOutcome(0.1, 0), 'reported');
  assert.equal(valueOutcome(null, 1), 'pending (data missing)');
});

// ------------------------------------------------------------------------------------------------ end to end (synthetic views)
const REF = 'tilt-2p2@ref', VAR = 'tilt-2p2@collective-shaft';
function synthViews({ varWh = 190, refWh = 180, varHold = 1.0, g14 = { [VAR]: (i) => i < 40, [REF]: (i) => i < 20 }, flownMission = true } = {}) {
  const v = [];
  const trim = (d, part, metrics) => v.push({ key: `${d}|P0|${part}`, group: 'P0', design: d, method: 'trim', trim: { kind: part === 'trim-nominal' ? 'design' : part }, tags: { part }, metrics });
  for (const [d, k] of [[REF, 1], [VAR, 1.05]]) {
    trim(d, 'trim-nominal', { hoverW: 1150 * k, cruiseW: 222 * (d === VAR ? 1.02 : 1), enduranceMin: 65 / k, missionEnergyWh: 188 * k, tw: 1.8, twBalanced: 1.7, twBalancedWorst: 1.38, reqFail: d === VAR ? ['SKY3-001'] : [], reqWarn: [], staticMarginPct: 15, clearanceGroundMm: 300 });
    trim(d, 'margins', { hoverNominal: { roll: 4, pitch: 3, yaw: 1.2, collectiveG: 0.9 } });
    trim(d, 'placement', { nTiltServos: d === VAR ? 1 : 2, strikeFreeRange: [-15, 95] });
    if (flownMission) v.push({ key: `${d}|G6`, group: 'G6', design: d, method: 'flown', tags: { part: 'verify', plan: 'reference' }, metrics: { finished: true, totalWh: d === VAR ? varWh : refWh } });
    for (const s of [0, 5, 9]) v.push({ key: `${d}|G5|${s}`, group: 'G5', design: d, method: 'flown', seed: s, tags: { part: 'flown', V: 17 }, metrics: { finished: true, totalWh: 30, cruiseW: d === VAR ? 226 : 220 } });
    for (const w of [0, 3, 5]) for (const dir of w === 0 ? [0] : [0, 90]) for (const s of [0, 5, 9]) v.push({ key: `${d}|G8|${w}|${dir}|${s}`, group: 'G8', design: d, method: 'flown', seed: s, tags: { w, dir }, metrics: { missionPass: w <= (d === VAR ? 5 : 3), altLossMax: 0.3, tdWorstSpeed: 1, backAltLoss: 0.2, backDur: 7 } });
    for (const w of [0, 4, 6.5]) for (const dir of [0, 90]) for (const s of [0, 5]) v.push({ key: `${d}|G9|${w}|${dir}|${s}`, group: 'G9', design: d, method: 'flown', seed: s, tags: { w, A: 3.5, dir }, metrics: { finished: true, crashed: false, gustCtrlMaxM: d === VAR ? varHold : 1.0 } });
    for (const cond of ['fail hover', 'fail cruise']) for (const r of [0, 1, 2, 3]) for (const s of [0, 5]) v.push({ key: `${d}|G12|${cond}|${r}|${s}`, group: 'G12', design: d, method: 'flown', seed: s, tags: { cond, role: r < 2 ? 'tilt' : 'lift' }, metrics: { outcome: r === 0 ? 'safe landing' : 'loss', faults: [{ fired: true }] } });
    for (let i = 0; i < 45; i++) {
      const part = i < 27 ? 'surface' : i < 39 ? 'tilt-jam' : 'tilt-slow';
      const safe = g14[d](i, part);
      v.push({ key: `${d}|G14|${i}`, group: 'G14', design: d, method: 'flown', seed: i % 3, tags: { part, at: part === 'tilt-jam' ? ['hover +2 s', 'front +0.5 s', 'cruise +10 s', 'back +0.5 s'][i % 4] : 'cruise +10 s', cond: `${part} ${i}` }, metrics: { outcome: safe ? 'safe landing' : 'loss', faults: [{ fired: true }] } });
    }
  }
  return v;
}
const synthStudy = {
  nominal: { [REF]: { metrics: { missionEnergyWh: 188, hoverPowerW: 1150, cruisePowerW: 222, enduranceMin: 65, tw: 1.8, twBalanced: 1.7, twBalancedWorst: 1.38 } }, [VAR]: { metrics: { missionEnergyWh: 188 * 1.05, hoverPowerW: 1150 * 1.05, cruisePowerW: 222 * 1.02, enduranceMin: 65 / 1.05, tw: 1.8, twBalanced: 1.7, twBalancedWorst: 1.38 } } },
  draws: Array.from({ length: 40 }, (_, i) => ({ i, results: { [REF]: { feasible: true, metrics: { missionEnergyWh: 188, hoverPowerW: 1150, cruisePowerW: 222, enduranceMin: 65, tw: 1.8, twBalanced: 1.7, twBalancedWorst: 1.38 } }, [VAR]: { feasible: true, metrics: { missionEnergyWh: 188 * (1.04 + i * 0.0005), hoverPowerW: 1150 * (1.045 + i * 0.0005), cruisePowerW: 222 * (1.015 + i * 0.0003), enduranceMin: 65 / (1.04 + i * 0.0005), tw: 1.8, twBalanced: 1.7, twBalancedWorst: 1.38 } } } })),
};
test('computeVerdicts: primary rows from flown / trim data, G14 exposure rule, requirement flag, hypotheses', () => {
  const R = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const P = Object.fromEntries(R.variants[VAR].primary.map((x) => [x.id, x]));
  assert.ok(Math.abs(P.mission.deltaPct - (100 * (190 / 180 - 1))) < 1e-9);
  assert.match(P.mission.source, /flown/);
  assert.equal(P.mission.verdict, 'worse');                       // +5.56 %, nominal +5 % (gap 0.56), interval > 0
  assert.ok(Math.abs(P.whkm.deltaPct - (100 * (226 / 220 - 1))) < 1e-9);
  assert.equal(P.whkm.flownPairs, 3);
  assert.equal(P.whkm.verdict, 'small worse');                    // +2.73 % flown vs +2.0 % nominal (gap 0.73 pt), interval > 0
  assert.ok(Math.abs(P.hover.deltaPct - 5) < 1e-9);
  assert.equal(P.hover.verdict, 'worse');
  assert.equal(P.endurance.better, 'high');
  assert.equal(P.g8.var, 5);
  assert.equal(P.g8.ref, 3);
  assert.equal(P.g9.verdict, 'tie');
  assert.equal(P.g12h.counts.var.n, 8);
  // G14: variant 40/45 vs ref 20/45 → rate better; tilt-jam survival var 12/12 (exposure 0) vs ref 0/12 (exposure 2) → better
  assert.equal(P.g14.verdict, 'better');
  assert.equal(P.g14.exposure.verdict, 'better');
  assert.deepEqual(R.variants[VAR].requirements.newFails, ['SKY3-001']);
  assert.match(R.variants[VAR].flags.join(' '), /disqualifying unless fixed/);
  const cs2 = R.hypotheses.find((h) => h.id === 'CS-2');
  assert.equal(cs2.outcome, 'confirmed');
  const cs1 = R.hypotheses.find((h) => h.id === 'CS-1');
  assert.equal(cs1.outcome, 'value-only: direction consistent');
  const md = renderMd({ meta: { generated: 'x', resultsFile: 'r', lines: 1, partial: true }, ...R, diff: null });
  assert.match(md, /PARTIAL DATA/);
});
test('computeVerdicts: trim fallback when the flown reference plan did not complete; G14 better downgraded without exposure agreement', () => {
  // variant: every surface / slow case safe, every tilt jam lost (33/45; exposure 1 × 1, interval [0.76, 1]); reference: only
  // half its tilt jams safe (6/45; exposure 2 × 0.5, interval [0.51, 1.49]) → rate better, exposure tie → "better" downgraded
  const v = synthViews({ flownMission: false, g14: { [VAR]: (i, part) => part !== 'tilt-jam', [REF]: (i, part) => part === 'tilt-jam' && i < 33 } });
  const R = computeVerdicts(v, synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const P = Object.fromEntries(R.variants[VAR].primary.map((x) => [x.id, x]));
  assert.match(P.mission.source, /trim/);
  assert.ok(Math.abs(P.mission.deltaPct - 5) < 1e-9);
  assert.equal(P.g14.exposure.verdict, 'tie');
  assert.equal(P.g14.verdict, 'tie');
  assert.equal(P.g14.downgraded, true);
});
test('diffAgainstSummary: agreements, rule-text reasons, generator data selection, pending ≡ no interval', () => {
  const R = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const P = Object.fromEntries(R.variants[VAR].primary.map((x) => [x.id, x]));
  const summary = { pairs: { [VAR]: { newFails: ['SKY3-001'], primary: [
    { id: 'mission', verdict: P.mission.verdict, deltaPct: P.mission.deltaPct },
    { id: 'whkm', verdict: 'tie', deltaPct: P.whkm.deltaPct },
    { id: 'g8', verdict: 'tie', ref: null, var: null },
    { id: 'hover', verdict: P.hover.verdict, deltaPct: 4 },
  ], secondary: [{ group: 'G8', scenario: 'envelope', verdict: R.variants[VAR].secondary.find((x) => x.group === 'G8' && x.scenario === 'envelope').verdict, var: '5', ref: '3' }] } } };
  const D = diffAgainstSummary(R, summary);
  assert.ok(D.agree >= 3);
  const g8 = D.numeric.find((x) => x.row === 'primary g8');
  assert.match(g8.reason, /key-deduplicated spec list/);
  assert.ok(D.numeric.some((x) => x.row === 'primary hover'));
  assert.ok(D.disagree.some((x) => x.row === 'primary hover' && /^data/.test(x.reason)) || D.disagree.every((x) => x.row !== 'primary hover'));
  assert.equal(diffAgainstSummary(R, null).note, 'no summary');
  assert.ok(D.onlyTool.length > 0);   // rows the hand-made summary does not have
});
test('parseArgs and the rule map', () => {
  const o = parseArgs(['--results', 'x.jsonl', '--no-summary', '--no-write', '--uncertainty-audit', '--recheck', '4']);
  assert.equal(o.results, 'x.jsonl');
  assert.equal(o.useSummary, false);
  assert.equal(o.write, false);
  assert.equal(o.audit, true);
  assert.equal(o.recheck, 4);
  assert.throws(() => parseArgs(['--bogus']));
  for (const r of RULE_MAP) { assert.ok(r.plan.length > 10); assert.ok(r.tool.length > 5); }
});
test('gear sensitivity helpers: leg scaling keeps a design increment; class re-decided after a shift', async () => {
  const G = await import('../scripts/placement-gear-sensitivity.js');
  assert.deepEqual(G.gearCdA(undefined, 1), [0.0025, 0.002, 0.001]);
  const b = G.gearCdA(undefined, 2);
  assert.ok(Math.abs(b[0] - 0.005) < 1e-12 && Math.abs(b[2] - 0.002) < 1e-12);
  const lb = G.gearCdA([0.0031, 0.002, 0.001], 2);   // low-boom: saddle increment +0.0006 kept on the axial term
  assert.ok(Math.abs(lb[0] - 0.0056) < 1e-12 && Math.abs(lb[1] - 0.004) < 1e-12);
  const s = G.gearCdA(0.003, 1);                     // scalar → [c, 0.8c, 0.4c]
  assert.ok(Math.abs(s[1] - 0.0024) < 1e-12);
  const base = { deltaPct: 2.9, intervalPct: [0.05, 9.5], nominalPct: 2.9 };
  assert.equal(G.classAt(base, 0, 'low').verdict, 'small worse');
  assert.equal(G.classAt(base, -0.1, 'low').verdict, 'tie');                    // the interval now includes 0
  assert.equal(G.classAt({ deltaPct: 3.4, intervalPct: [0.7, 9.5], nominalPct: 3.4 }, -0.5, 'low').verdict, 'small worse');
  assert.equal(G.classAt({ deltaPct: 3.4, intervalPct: [0.7, 9.5], nominalPct: 3.4 }, 0, 'low').verdict, 'worse');
  const rows = [{ variant: 'v', metric: 'whkm', better: 'low', intervalPct: [0.05, 9.5], levels: { A: { shiftPt: 0 }, B: { shiftPt: -0.1 } }, classes: { A: { verdict: 'small worse', deltaPct: 2.9, nominalPct: 2.9 }, B: G.classAt(base, -0.1, 'low') }, classChangedAt: ['B'], classChangedAtLiteral: ['B'], basis: 'trim' }];
  G.applyTailChecks(rows, [{ variant: 'v', level: 'B', metrics: { cruisePowerW: { which: 'lower (5 %)', endL: 0.01 } } }]);
  assert.equal(rows[0].classes.B.tailCheck.verdict, 'small worse');
});


// ------------------------------------------------------------------------------------------------ scorecard document (figures)
test('verdictsDocument: placement-verdicts/1 accepted by placement-figures (normalizeVerdicts, figScorecard, figEnergyDeltas ids)', async () => {
  const F = await import('../scripts/placement-figures.js');
  assert.equal(VERDICTS_DOC_SCHEMA, F.VERDICTS_SCHEMA);
  assert.deepEqual(DOC_VERDICTS, [...F.VERDICT_ORDER]);
  assert.deepEqual(SCORECARD_COLUMNS.map((c) => c.id), F.DEFAULT_COLUMNS.map((c) => c.id));
  // every word this tool can emit maps into the figure vocabulary
  for (const w of ['better', 'small better', 'tie', 'small worse', 'worse', 'inconclusive', 'no interval', 'pending (data missing)', 'not established (model domain)', 'n/a', 'something else']) assert.ok(F.VERDICT_ORDER.includes(docVerdict(w)), w);
  assert.equal(docVerdict('no interval'), 'pending');
  assert.equal(docVerdict('not established (model domain)'), 'not established');
  const R = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const doc = verdictsDocument(R, { partial: true, label: 'synthetic', criterion: { 'collective-shaft': 'M' } });
  const n = F.normalizeVerdicts(JSON.parse(JSON.stringify(doc)));   // throws on a bad shape
  assert.equal(n.ref, REF);
  assert.equal(n.rows.length, 1);
  const row = n.rows[0];
  assert.equal(row.id, VAR);
  assert.equal(row.criterion, 'M');
  assert.deepEqual(Object.keys(row.cells), SCORECARD_COLUMNS.map((c) => c.id));
  const P = Object.fromEntries(R.variants[VAR].primary.map((x) => [x.id, x]));
  assert.equal(row.cells.mission.verdict, P.mission.verdict);
  assert.equal(row.cells.mission.label, `+${P.mission.deltaPct.toFixed(1)} %`);
  assert.deepEqual(row.cells.mission.intervalPct, P.mission.intervalPct.map((x) => Math.round(x * 1e4) / 1e4));
  assert.equal(row.cells.g8.label, '5 / 3');
  assert.equal(row.cells.g14.label, `${P.g14.counts.var.k}/${P.g14.counts.var.n} · ${P.g14.counts.ref.k}/${P.g14.counts.ref.n}`);
  assert.match(row.cells.g14.text, /tilt exposure: better/);
  assert.ok(row.flags.some((f) => /SKY3-001 fail: disqualifying unless fixed/.test(f)));
  assert.equal(n.partial, true);
  const svg = F.figScorecard(n);
  assert.match(svg, /^<svg|<svg/);
  assert.match(svg, /PARTIAL/);
  assert.match(svg, /collective-shaft \(M\)/);
  // a literal-§4.4 divergence (D4 item 2 floor exemption) is carried as a cell field and a note
  const R2 = JSON.parse(JSON.stringify(R));
  Object.assign(R2.variants[VAR].primary.find((x) => x.id === 'whkm'), { verdict: 'tie', literal: 'inconclusive', deltaPct: 0.4, flags: { floorExemptionApplies: true } });
  const d2 = verdictsDocument(R2, {});
  assert.equal(d2.rows[0].cells.whkm.verdict, 'tie');
  assert.equal(d2.rows[0].cells.whkm.literal, 'inconclusive');
  assert.match(d2.rows[0].cells.whkm.text, /floor exemption \(D4 item 2\)/);
  assert.ok(d2.notes.some((x) => /1 energy cell\(s\) read differently under the literal §4.4 text/.test(x)));
  F.normalizeVerdicts(d2);
});
test('run membership: every G8 cell is taken from the group\'s own list, incl. keys the de-duplicated expansion files under G1 / G2', async () => {
  const b = await buildViews([], {});
  const C = await import('../src/analysis/campaign.js');
  const { loadRoles } = await import('../scripts/campaign.js');
  const { roles, servoRoles } = await loadRoles([...new Set([...C.PLACEMENT_DESIGNS, ...C.PLACEMENT_SENSITIVITY_DESIGNS])]);
  const ctx = C.makePlacementContext({ designs: [...C.PLACEMENT_DESIGNS], seeds: null, quick: false, versionTag: b.versionTag, roles, servoRoles, cuts: [] });
  const firstGroup = new Map(C.expandPlacement(ctx).map((s) => [s.key, s.group]));
  const g8 = b.views.filter((v) => v.group === 'G8');
  const elsewhere = g8.filter((v) => firstGroup.get(v.key) !== 'G8');
  assert.ok(elsewhere.length > 0, 'the de-duplicated expansion files some G8 cells under another group');
  assert.ok(elsewhere.every((v) => ['G1', 'G2'].includes(firstGroup.get(v.key))));
  for (const d of C.PLACEMENT_DESIGNS) assert.ok(g8.filter((v) => v.design === d && v.tags.w === 0).length >= 3, `calm G8 cells of ${d}`);
  // a line under its first group only (e.g. G2) still reaches G8 through the key join
  const calm = g8.find((v) => v.tags.w === 0 && firstGroup.get(v.key) === 'G2');
  assert.ok(calm);
  const b2 = await buildViews([{ key: calm.key, group: 'G2', metrics: { missionPass: true } }], { versionTag: b.versionTag });
  assert.ok(b2.views.some((v) => v.group === 'G8' && v.key === calm.key && v.metrics?.missionPass === true));
});

// ------------------------------------------------------------------------------------------------ adversarial review cases
import { decidePlacementEnergy, decidePlacementRate, decidePlacementContinuous, decidePlacementEnvelope } from '../src/analysis/campaign.js';
import { viewsFromLines, runFlagCounts } from '../scripts/placement-verdicts.js';

test('review: energy tier boundaries (representable values), both senses', () => {
  const d = (deltaPct, better = 'low', iv = null, nominalPct = deltaPct) => decideEnergyClass({ deltaPct, intervalPct: iv ?? (deltaPct > 0 ? [0.1, 9] : [-9, -0.1]), nominalPct, better }).verdict;
  assert.equal(d(-1), 'small better');                 // |Δ| = 1 % is not < 1 %
  assert.equal(d(-0.9999999), 'tie');
  assert.equal(d(-3), 'small better');                 // |Δ| = 3 % is ≤ 3 %
  assert.equal(d(-3.0000001), 'better');
  assert.equal(d(1, 'high'), 'small better');          // endurance / T/W: +1 % is better
  assert.equal(d(-3.5, 'high'), 'worse');
  assert.equal(d(3.5, 'low'), 'worse');                // energy / power / Wh/km: +3.5 % is worse
});
test('review: inconclusive test boundaries — gap exactly 1 pt, sign of 0, flip inside the floor', () => {
  assert.equal(decideEnergyClass({ deltaPct: 2.5, intervalPct: [0.5, 4], nominalPct: 1.5 }).verdict, 'small worse');   // gap = 1 pt exactly: not "more than 1"
  assert.equal(decideEnergyClass({ deltaPct: 2.5, intervalPct: [0.5, 4], nominalPct: 1.4999 }).verdict, 'inconclusive');
  // Δ = 0 has no sign: only the gap can make it inconclusive
  assert.equal(decideEnergyClass({ deltaPct: 0, intervalPct: [-1, 3], nominalPct: 0.9 }).verdict, 'tie');
  assert.equal(decideEnergyClass({ deltaPct: 0, intervalPct: [0.5, 3], nominalPct: 1.5 }).verdict, 'inconclusive');
  // a sign flip with both inside the 1 % floor: D4 item 2 → tie (flagged); the literal §4.4 text → inconclusive
  const r = decideEnergyClass({ deltaPct: 0.5, intervalPct: [-1, 1], nominalPct: -0.3 });
  assert.equal(r.verdict, 'tie');
  assert.equal(r.literal, 'inconclusive');
  assert.equal(r.flags.floorExemptionApplies, true);
  // |Δ| < 1 % but |nominal| ≥ 1 %: no exemption (D4: inconclusive takes precedence over the floor)
  const s = decideEnergyClass({ deltaPct: 0.5, intervalPct: [0.2, 3], nominalPct: 1.8 });
  assert.equal(s.verdict, 'inconclusive');
  assert.equal(s.flags.floorExemptionApplies, false);
  assert.equal(s.literal, 'inconclusive');
  // |nominal| exactly 1 % is not below the floor: no exemption
  assert.equal(decideEnergyClass({ deltaPct: -0.5, intervalPct: [0.2, 3], nominalPct: 1 }).verdict, 'inconclusive');
});
test('review: energy rule with NaN / missing / degenerate inputs', () => {
  assert.equal(decideEnergyClass({ deltaPct: Infinity, intervalPct: [1, 2] }).verdict, 'n/a');
  assert.equal(decideEnergyClass({}).verdict, 'n/a');
  assert.equal(decideEnergyClass({ deltaPct: 2, intervalPct: [NaN, 3], nominalPct: 2 }).verdict, 'no interval');
  assert.equal(decideEnergyClass({ deltaPct: 2, intervalPct: [1], nominalPct: 2 }).verdict, 'no interval');
  assert.equal(decideEnergyClass({ deltaPct: 2, intervalPct: [1, 3], nominalPct: NaN }).verdict, 'small worse');   // no nominal: the test cannot run (as the generator)
  assert.equal(decideEnergyClass({ deltaPct: 0, intervalPct: [0, 0], nominalPct: 0 }).verdict, 'tie');               // identically zero Δ (canted-lift T/W)
  assert.equal(decideEnergyClass({ deltaPct: 1.5, intervalPct: [0, 0], nominalPct: 1.5 }).verdict, 'tie');           // [0, 0] includes 0
  // an infeasible draw makes an end infinite: the tool still decides (the generator reads it as "pending"; documented, 0 such draws)
  assert.equal(decideEnergyClass({ deltaPct: 1.5, intervalPct: [0.4, Infinity], nominalPct: 1.5 }).verdict, 'small worse');
  assert.equal(decidePlacementEnergy({ deltaPct: 1.5, intervalPct: [0.4, Infinity], nominalPct: 1.5 }).verdict, 'pending');
});
test('review: energy rule (D4) agrees with the generator everywhere but the documented infinite-end branch; the literal reading differs only on the flagged rows', () => {
  let seed = 7; const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);
  const pick = (xs) => xs[Math.floor(rnd() * xs.length)];
  let n = 0, explained = 0;
  for (let i = 0; i < 4000; i++) {
    const deltaPct = pick([0, 0.3, -0.3, 0.99, 1, -1, 1.7, -1.7, 3, -3, 3.4, -3.4, 6, -6]) + (rnd() < 0.3 ? (rnd() - 0.5) * 0.2 : 0);
    const nominalPct = rnd() < 0.1 ? null : deltaPct + pick([0, 0.4, -0.4, 0.99, -0.99, 1.2, -1.2, 2.5, -2.5]) * (rnd() < 0.2 ? -1 : 1);
    const c = pick([-4, -1, -0.2, 0, 0.2, 1, 4]), w = pick([0.1, 0.5, 2, 5]);
    const intervalPct = rnd() < 0.08 ? null : [c - w, c + w];
    for (const better of ['low', 'high']) {
      const a = decideEnergyClass({ deltaPct, intervalPct, nominalPct, better }), b = decidePlacementEnergy({ deltaPct, intervalPct, nominalPct, better });
      const bv = b.verdict === 'pending' ? 'no interval' : b.verdict;
      n++;
      assert.equal(a.verdict, bv, `tool vs generator: ${JSON.stringify({ deltaPct, intervalPct, nominalPct, better, tool: a.verdict, gen: b.verdict })}`);
      assert.equal(!!b.floorExemption, !!a.flags.floorExemptionApplies && a.verdict === 'tie', 'both tools flag the same exemption rows');
      if (a.literal === a.verdict) continue;
      // the literal §4.4 reading differs only where a D4 clarification applies
      const why = a.flags.floorExemptionApplies && a.literal === 'inconclusive' && a.verdict === 'tie' ? 'bothTiny'
        : a.flags.intervalOppositeSide && a.verdict === 'inconclusive' ? 'oppositeSide' : null;
      assert.ok(why, `unexplained literal reading: ${JSON.stringify({ deltaPct, intervalPct, nominalPct, better, tool: a.verdict, literal: a.literal })}`);
      explained++;
    }
  }
  assert.ok(n === 8000 && explained > 0);
});
test('review: continuous rule — "high" is relative to the worse design (README / generator); agrees with the generator', () => {
  // (better − worse)/|worse| = 0.30 > 0.25 → called (the old (better − worse)/better gave 0.23 → tie)
  assert.equal(decideContinuousPair([1, 1], [1.3, 1.3], 'high').verdict, 'better');
  assert.equal(decideContinuousPair([1.3, 1.3], [1, 1], 'high').verdict, 'worse');
  assert.equal(decideContinuousPair([1, 1], [1.25, 1.25], 'high').verdict, 'tie');     // exactly 25 %: not > 25 %
  const cases = [[[1.0, 1.1, 1.2], [0.5, 0.6, 0.7]], [[1.0, 0.4, 1.2], [0.5, 0.6, 0.7]], [[1, 1.05], [0.85, 0.9]], [[1, 1.1], [1.6, 1.8]], [[2, 2.1], [1.2, 1.4]], [[0.3], [0.2]], [[5, 6, 7], [5, 6, 7]], [[-1, -0.9], [-2, -1.8]]];
  for (const [a, b] of cases) for (const better of ['low', 'high']) assert.equal(decideContinuousPair(a, b, better).verdict, decidePlacementContinuous(a, b, better).verdict, JSON.stringify({ a, b, better }));
});
test('review: pass rates — all-fail / all-pass rows, n = 1, agreement with the generator', () => {
  assert.equal(decidePassRate({ k: 0, n: 16 }, { k: 0, n: 16 }).verdict, 'tie');
  assert.equal(decidePassRate({ k: 16, n: 16 }, { k: 16, n: 16 }).verdict, 'tie');
  assert.equal(decidePassRate({ k: 16, n: 16 }, { k: 0, n: 16 }).verdict, 'worse');
  assert.equal(decidePassRate({ k: 0, n: 16 }, { k: 16, n: 16 }).verdict, 'better');
  assert.equal(decidePassRate({ k: 1, n: 1 }, { k: 0, n: 1 }).verdict, 'tie');          // Wilson [0.21, 1] vs [0, 0.79] overlap
  for (const [a, b] of [[[0, 16], [16, 16]], [[2, 16], [9, 16]], [[1, 16], [8, 16]], [[20, 45], [40, 45]], [[7, 12], [12, 12]], [[0, 3], [3, 3]], [[5, 5], [0, 5]]]) {
    const r = { k: a[0], n: a[1] }, v = { k: b[0], n: b[1] };
    assert.equal(decidePassRate(r, v).verdict, decidePlacementRate(r, v).verdict, JSON.stringify({ a, b }));
    assert.equal(decidePassRate(v, r).verdict, decidePlacementRate(v, r).verdict, JSON.stringify({ b, a }));
  }
});
test('review: envelopes — absent grid wind is incomplete (n/a), 1-step Wilson boundary, agreement with the generator', () => {
  const W5 = [0, 3, 5, 6.5, 8];
  // a design with no cell at all at 0 m/s (e.g. G8 calm cells filed under G2 and read with --no-expand): incomplete, not "< 0"
  const noCalm = grid(8).filter((c) => c.w !== 0);
  const e = envelopeOf(noCalm, W5);
  assert.equal(e.complete, false);
  assert.equal(decideEnvelopePair(e, envelopeOf(grid(8), W5), W5).verdict, 'n/a');
  // both fail at the first wind: tie (0 steps); both pass everything: tie
  assert.equal(decideEnvelopePair(envelopeOf(grid(-1), W5), envelopeOf(grid(-1), W5), W5).verdict, 'tie');
  assert.equal(decideEnvelopePair(envelopeOf(grid(8), W5), envelopeOf(grid(8), W5), W5).verdict, 'tie');
  // one step: pooled 15/15 vs 9/15 at the first failing wind → Wilson [0.80, 1] vs [0.36, 0.80] overlap → tie; 15/15 vs 8/15 → called
  const one = (kLow) => decideEnvelopePair({ env: 3, idx: 1, pooled: { 5: { k: kLow, n: 15 } }, complete: true }, { env: 5, idx: 2, pooled: { 5: { k: 15, n: 15 } }, complete: true }, W5);
  assert.equal(one(9).verdict, 'tie');
  assert.equal(one(8).verdict, 'better');
  for (const kLow of [7, 8, 9, 10, 12]) assert.equal(one(kLow).verdict, decidePlacementEnvelope(3, 5, W5, { 5: { k: kLow, n: 15 } }, { 5: { k: 15, n: 15 } }).verdict, `k ${kLow}`);
  // ≥ 2 steps from the first wind: null vs 3 → better regardless of counts
  assert.equal(decideEnvelopePair(envelopeOf(grid(-1), W5), envelopeOf(grid(3), W5), W5).verdict, 'better');
});
test('review: G14 — an unknown tilt-servo count never downgrades; P0 placement facts supply the count', () => {
  const r = combineG14({ verdict: 'better', reasons: [] }, 'tie', 2, undefined);
  assert.equal(r.verdict, 'better');
  assert.equal(r.nTiltUnknown, true);
  assert.equal(combineG14({ verdict: 'better', reasons: [] }, 'n/a', null, null).verdict, 'better');
  // no nTilt option: computeVerdicts reads nTiltServos from the P0 placement trims (collective-shaft 1, ref 2)
  const v = synthViews({ g14: { [VAR]: (i, part) => part !== 'tilt-jam', [REF]: (i, part) => part === 'tilt-jam' && i < 33 } });
  const R = computeVerdicts(v, synthStudy, { ref: REF, variants: [VAR] });
  assert.deepEqual(R.nTilt, { [REF]: 2, [VAR]: 1 });
  const g14 = R.variants[VAR].primary.find((x) => x.id === 'g14');
  assert.equal(g14.exposure.var.nTilt, 1);
  assert.equal(g14.verdict, 'tie');
  assert.equal(g14.downgraded, true);
});
test('review: mission Δ uses the "reference" plan even when another reference-like plan is listed first', () => {
  const v = synthViews();
  for (const d of [REF, VAR]) v.unshift({ key: `${d}|G6short`, group: 'G6', design: d, method: 'flown', tags: { part: 'verify', plan: 'reference-short' }, metrics: { finished: true, totalWh: d === VAR ? 500 : 100 } });
  const R = computeVerdicts(v, synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const m = R.variants[VAR].primary.find((x) => x.id === 'mission');
  assert.ok(Math.abs(m.deltaPct - 100 * (190 / 180 - 1)) < 1e-9);
  assert.deepEqual(m.flownRunFlags, { runs: 2, invalid: 0, limitViolation: 0, modelDomain: 0 });
});
test('review: flown energy rows report D-G1 flags of the flights they average (reported, not dropped)', () => {
  const v = synthViews().map((x) => (x.group === 'G5' && x.design === VAR && x.seed === 5 ? { ...x, metrics: { ...x.metrics, invalid: true } } : x));
  const R = computeVerdicts(v, synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const w = R.variants[VAR].primary.find((x) => x.id === 'whkm');
  assert.equal(w.flownPairs, 3);
  assert.equal(w.flownRunFlags.invalid, 1);
  assert.deepEqual(runFlagCounts([{ metrics: { modelDomain: true } }, { metrics: null }, null]), { runs: 1, invalid: 0, limitViolation: 0, modelDomain: 1 });
});
test('review: --no-expand views lose G8 calm cells filed under G2 → the G8 primary is n/a (incomplete), not a decided tie', () => {
  const lines = synthViews().map((x) => (x.group === 'G8' && x.tags.w === 0 ? { ...x, group: 'G2', tags: { part: 'flown', gr: 0 } } : x));
  const grids = { G8: { winds: [0, 3, 5] }, G9: { winds: [0, 4, 6.5] } };   // the campaign's grid (main passes P_GROUPS[g].grid)
  const R = computeVerdicts(viewsFromLines(lines), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 }, grids });
  const g8 = R.variants[VAR].primary.find((x) => x.id === 'g8');
  assert.equal(g8.complete, false);
  assert.equal(g8.verdict, 'n/a');
  // without the campaign grid the calm wind would vanish from the data-derived grid and the envelope would start at 3 m/s
  const R0 = computeVerdicts(viewsFromLines(lines), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  assert.deepEqual(R0.variants[VAR].primary.find((x) => x.id === 'g8').winds, [3, 5]);
  // a non-calm wind that lacks a direction the other winds have (6.5 m/s 90° filed under G1) is incomplete too
  const noDir = grid(8).filter((c) => !(c.w === 6.5 && c.dir === 90));
  assert.equal(envelopeOf(noDir, [0, 3, 5, 6.5, 8]).complete, false);
  assert.equal(envelopeOf(grid(8), [0, 3, 5, 6.5, 8]).complete, true);
  // with the calm cells in G8's own list (the key join) the same data decide
  const R2 = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  assert.equal(R2.variants[VAR].primary.find((x) => x.id === 'g8').complete, true);
});
test('review: paired differences count a draw without a result (never dropped silently)', () => {
  const p = pairedPctDiffs([{ results: { A: { feasible: true, metrics: { missionEnergyWh: 101 } } } }, { results: { A: { feasible: true, metrics: { missionEnergyWh: 101 } }, R: { feasible: true, metrics: { missionEnergyWh: 100 } } } }], 'A', 'R', 'missionEnergyWh');
  assert.equal(p.missing, 1);
  assert.equal(p.n, 1);
  assert.equal(pairInterval({ draws: [{ results: {} }], nominal: {} }, 'A', 'R', 'missionEnergyWh').missingDraws, 1);
});
test('review: hypothesis size — a tie with |Δ| ≥ the stated size refutes; sensitivities never enter the scorecard', () => {
  assert.equal(ruleOutcome([{ verdict: 'tie', want: ['tie'], deltaPct: 0.4, maxAbsDeltaPct: 1 }]), 'confirmed');
  assert.equal(ruleOutcome([{ verdict: 'tie', want: ['tie'], deltaPct: 1.4, maxAbsDeltaPct: 1 }]), 'refuted');
  assert.equal(ruleOutcome([{ verdict: 'tie', want: ['tie'], deltaPct: -1, maxAbsDeltaPct: 1 }]), 'refuted');
  assert.equal(ruleOutcome([{ verdict: 'inconclusive', want: ['tie'], deltaPct: 1.4, maxAbsDeltaPct: 1 }]), 'inconclusive');
  const R = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const sc = R.variants[VAR].scorecard;
  assert.equal(Object.values(sc).reduce((a, b) => a + b, 0), R.variants[VAR].primary.length);
  assert.equal(R.variants[VAR].primary.length, 9);
  const wb3 = R.hypotheses.find((h) => h.id === 'WB-3');
  assert.ok(wb3.rows.every((r) => r.maxAbsDeltaPct === 1));
  const la4 = R.hypotheses.find((h) => h.id === 'LA-4');
  assert.equal(la4.valueOnlyOutcome, 'pending (data missing)');
  assert.ok('xShiftPartHoverPct' in R.hypotheses.find((h) => h.id === 'SP-1').valueOnly);
});
test('review: requirements — improvements are not flagged, duplicates and order do not matter', () => {
  assert.equal(requirementFlags(['SKY3-008', 'SKY3-001'], ['SKY3-008']).disqualifying, false);
  assert.deepEqual(requirementFlags(['SKY3-008'], ['SKY3-017', 'SKY3-008']).newFails, ['SKY3-017']);
  assert.equal(requirementFlags(['SKY3-008'], undefined).status, 'n/a');
});

// ------------------------------------------------------------------------------------------------ PLAN D4 alignment
test('D4: Wh/km without a paired G5 flight falls back to the G5 trim sweep at 17 m/s, then the P0 cruise power (the generator\'s order)', () => {
  const noG5 = synthViews().filter((x) => !(x.group === 'G5' && x.tags.part === 'flown'));
  const sweep = (d, whkm) => ({ key: `${d}|G5|trim`, group: 'G5', design: d, method: 'trim', tags: { part: 'trim' }, metrics: { rows: [{ V: 15, whPerKm: 1 }, { V: 17, whPerKm: whkm }] } });
  let R = computeVerdicts([...noG5, sweep(REF, 3.6), sweep(VAR, 3.7)], synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  let p = R.variants[VAR].primary.find((x) => x.id === 'whkm');
  assert.match(p.source, /G5 sweep at 17 m\/s/);
  assert.ok(Math.abs(p.deltaPct - 100 * (3.7 / 3.6 - 1)) < 1e-9);
  R = computeVerdicts(noG5, synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  p = R.variants[VAR].primary.find((x) => x.id === 'whkm');
  assert.match(p.source, /P0 design-point cruise power/);
  assert.ok(Math.abs(p.deltaPct - 2) < 1e-9);
});
test('D4: verdicts.md lists the rows a D4 energy clarification applies to (with the literal reading), the flight flags next to the flown energy rows and incomplete envelopes', () => {
  const R = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const P = Object.fromEntries(R.variants[VAR].primary.map((x) => [x.id, x]));
  assert.deepEqual(P.whkm.flownRunFlags, { runs: 6, invalid: 0, limitViolation: 0, modelDomain: 0 });
  assert.deepEqual(P.mission.flownRunFlags, { runs: 2, invalid: 0, limitViolation: 0, modelDomain: 0 });
  const meta = { generated: 'x', resultsFile: 'r', lines: 1, partial: false };
  let md = renderMd({ meta, ...R, diff: null });
  assert.match(md, /6 flights: 0 invalid, 0 limit-violation, 0 model-domain \(all in the mean, D4 item 7\)/);
  assert.match(md, /None: no primary or T\/W energy row meets either condition/);
  // a floor-exemption row and an incomplete G8 envelope
  const R2 = JSON.parse(JSON.stringify(R));
  Object.assign(R2.variants[VAR].primary.find((x) => x.id === 'hover'), { deltaPct: 0.4, nominalPct: -0.3, verdict: 'tie', literal: 'inconclusive', flags: { floorExemptionApplies: true } });
  Object.assign(R2.variants[VAR].primary.find((x) => x.id === 'g8'), { verdict: 'n/a', complete: false, ref: null, var: null, reasons: ['incomplete (runs missing)'] });
  md = renderMd({ meta, ...R2, diff: null });
  assert.match(md, /\| collective-shaft \| hover \| \+0\.4000 % \| -0\.3000 % \|/);
  assert.match(md, /item 2: floor exemption \| tie \| inconclusive/);
  assert.match(md, /\| collective-shaft \| g8 \| incomplete \| incomplete \| — \| — \| — \| n\/a \(incomplete\) \|/);
});
test('D4: an incomplete G8 grid reads n/a in the tool (any missing result), like the generator', () => {
  const v = synthViews().filter((x) => !(x.group === 'G8' && x.design === VAR && x.tags.w === 3 && x.tags.dir === 90 && x.seed === 5));
  const vs = [...v, { key: 'missing', group: 'G8', design: VAR, method: 'flown', seed: 5, tags: { w: 3, dir: 90 }, metrics: null }];
  const R = computeVerdicts(vs, synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const g8 = R.variants[VAR].primary.find((x) => x.id === 'g8');
  assert.equal(g8.verdict, 'n/a');
  assert.equal(g8.complete, false);
  const R2 = computeVerdicts(v.filter((x) => !(x.group === 'G8' && x.design === VAR && x.tags.w === 3 && x.tags.dir === 90)), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  assert.equal(R2.variants[VAR].primary.find((x) => x.id === 'g8').complete, false, 'a direction missing at one wind');
});
test('D4: diff reasons name the D4 items (item 4 G14, item 5 completeness)', () => {
  const R = computeVerdicts(synthViews(), synthStudy, { ref: REF, variants: [VAR], nTilt: { [REF]: 2, [VAR]: 1 } });
  const P = Object.fromEntries(R.variants[VAR].primary.map((x) => [x.id, x]));
  const prim = R.variants[VAR].primary.map((p) => ({ id: p.id, verdict: p.verdict, deltaPct: p.deltaPct ?? null, ref: p.ref ?? null, var: p.var ?? null, complete: p.complete, uncertainty: p.rule === 'energy' ? { intervalPct: p.intervalPct, nominalPct: p.nominalPct } : undefined }));
  prim.find((x) => x.id === 'g14').verdict = 'tie';
  Object.assign(prim.find((x) => x.id === 'g8'), { verdict: 'n/a', complete: false, ref: null, var: null });
  const D = diffAgainstSummary(R, { pairs: { [VAR]: { newFails: ['SKY3-001'], primary: prim, secondary: [] } } });
  const why = (row) => D.disagree.find((x) => x.row === row)?.reason;
  assert.equal(P.g14.verdict, 'better');
  assert.match(why('primary g14'), /D4 item 4/);
  assert.match(why('primary g8'), /envelope completeness \(D4 item 5\): tool complete, summary incomplete/);
  assert.equal(D.disagree.filter((x) => /^primary/.test(x.row)).length, 2, 'every other primary row agrees');
});
