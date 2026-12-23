// Tests for src/analysis/uncertainty.js — decision-level uncertainty study (audit F26): distributions, Latin
// hypercube, paired (correlated) draws, statistics, infeasible-draw accounting, and the zero-perturbation identity
// with tradestudy.evaluatePreset's quick path.
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  D, normInv, normCdf, latinHypercube, quantileSorted, quantiles, ranks, spearman, wilson, rankRegression,
  summarize, makePlan, drawValues, applyValues, evaluateDraw, REGISTRY, registryTable, commitRotorFactors,
  cruiseDragBudget, evaluateModel,
} from '../src/analysis/uncertainty.js';
import { evaluatePreset } from '../src/analysis/tradestudy.js';
import { getPreset } from '../src/vehicle/presets.js';
import { buildVehicle } from '../src/vehicle/builder.js';
import { buildRotorTable } from '../src/physics/rotor.js';
import { makeTrimContext, fwTrim } from '../src/analysis/trim.js';
import { createRng } from '../src/core/rng.js';

const near = (a, b, tol, msg = '') => assert.ok(Math.abs(a - b) <= tol, `${msg} expected ${b}, got ${a} (tol ${tol})`);

// ------------------------------------------------------------------ distributions and sampling

test('normal quantile and CDF are inverse to 1e-6 and match tabulated values', () => {
  near(normInv(0.975), 1.959964, 1e-5, 'z(0.975)');
  near(normInv(0.05), -1.644854, 1e-5, 'z(0.05)');
  for (const p of [0.001, 0.02, 0.3, 0.5, 0.77, 0.999]) near(normCdf(normInv(p)), p, 2e-6, `p ${p}`);
});

test('distribution inverse CDFs: bounds, medians and truncation', () => {
  const u = D.uniform(2, 4), t = D.triangular(0, 1, 4), lu = D.loguniform(0.5, 2), n = D.normal(1, 0.1, 2), ln = D.lognormal(1, 0.3, 2);
  near(u.inv(0.5), 3, 1e-12); near(u.inv(0), 2, 1e-12);
  near(t.inv(0.25), 1, 1e-12, 'triangular CDF at the mode = (m − lo)/(hi − lo)');
  near(t.inv(0), 0, 1e-12); near(t.inv(1), 4, 1e-12);
  near(lu.inv(0.5), 1, 1e-12, 'log-uniform median = geometric mean');
  near(n.inv(0.5), 1, 1e-9); assert.ok(n.inv(1e-9) >= 0.8 - 1e-6 && n.inv(1 - 1e-9) <= 1.2 + 1e-6, 'normal truncated at ±2σ');
  near(ln.inv(0.5), 1, 1e-9); assert.ok(ln.inv(1 - 1e-9) <= Math.exp(0.6) + 1e-6, 'lognormal truncated at +2σ');
  // monotone
  for (const d of [u, t, lu, n, ln]) { let prev = -Infinity; for (let k = 1; k < 100; k++) { const v = d.inv(k / 100); assert.ok(v >= prev); prev = v; } }
});

test('Latin hypercube: one draw per stratum in every dimension, reproducible by seed', () => {
  const N = 37, Dn = 5;
  const U = latinHypercube(N, Dn, 11);
  for (let d = 0; d < Dn; d++) {
    const strata = U.map((r) => Math.floor(r[d] * N)).sort((a, b) => a - b);
    assert.deepEqual(strata, Array.from({ length: N }, (_, i) => i), `dimension ${d}`);
  }
  const V = latinHypercube(N, Dn, 11), W = latinHypercube(N, Dn, 12);
  assert.deepEqual(Array.from(U[5]), Array.from(V[5]), 'same seed, same matrix');
  assert.notDeepEqual(Array.from(U[5]), Array.from(W[5]), 'different seed');
});

// ------------------------------------------------------------------ statistics

test('quantiles (type 7), average ranks with ties, Spearman, Wilson interval', () => {
  const s = [1, 2, 3, 4, 5];
  near(quantileSorted(s, 0.5), 3, 1e-12); near(quantileSorted(s, 0.1), 1.4, 1e-12); near(quantileSorted(s, 0.95), 4.8, 1e-12);
  const q = quantiles([5, 1, Infinity, 3, 2]);
  assert.equal(q.p95, Infinity, 'an infeasible (∞) draw stays in the upper tail');
  assert.deepEqual(ranks([10, 20, 20, 5]), [2, 3.5, 3.5, 1]);
  near(spearman([1, 2, 3, 4], [1, 8, 27, 64]), 1, 1e-12, 'monotone ⇒ ρ = 1');
  near(spearman([1, 2, 3, 4], [4, 3, 2, 1]), -1, 1e-12);
  const [lo, hi] = wilson(50, 100);
  assert.ok(lo < 0.5 && hi > 0.5 && hi - lo < 0.2);
  const [z0, z1] = wilson(0, 40);
  assert.equal(z0, 0); assert.ok(z1 > 0 && z1 < 0.1);
});

test('rank regression recovers the dominant inputs of an additive model', () => {
  const rng = createRng(3);
  const n = 400, X = [[], [], []], y = [];
  for (let i = 0; i < n; i++) {
    const a = rng.next(), b = rng.next(), c = rng.next();
    X[0].push(a); X[1].push(b); X[2].push(c);
    y.push(3 * a + 1 * b + 0 * c);
  }
  const r = rankRegression(X, y);
  assert.ok(r.r2 > 0.95, `R² ${r.r2}`);
  assert.ok(r.coef[0] > r.coef[1] && r.coef[1] > Math.abs(r.coef[2]) && Math.abs(r.coef[2]) < 0.05, JSON.stringify(r.coef));
  assert.equal(rankRegression(X, y.slice(0, 5).concat()), null, 'too few samples');
});

// toy study: two "designs" whose energy = base + shared systematic error (+ an independent error); the shared error
// dominates the marginals but cancels in the paired difference
function toyStudy({ sharedSd, indepSd, N = 400, infeasibleEvery = 0 }) {
  const U = latinHypercube(N, 3, 5);
  const plan = { ids: ['A', 'B'], dims: [{ id: 's|shared', entry: 's', key: 'shared', designs: ['A', 'B'] }, { id: 'e|A', entry: 'e', key: 'A', designs: ['A'] }, { id: 'e|B', entry: 'e', key: 'B', designs: ['B'] }] };
  const draws = U.map((u, i) => {
    const s = sharedSd * normInv(u[0]);
    const mk = (base, ui) => ({ feasible: true, metrics: { missionEnergyWh: base + s + indepSd * normInv(ui), enduranceMin: 60 - (s + indepSd * normInv(ui)) / 3, tw: 1.9, twBalancedWorst: 1.4, cruisePowerW: 220, hoverPowerW: 1000, vStall: 11, mtow: 8, enduranceColdMin: 55 } });
    const A = mk(100, u[1]), B = mk(104, u[2]);
    if (infeasibleEvery && i % infeasibleEvery === 0) { B.feasible = false; B.reason = 'no cruise trim'; }
    return { i, u, results: { A, B } };
  });
  return summarize(plan, draws, {}, { pairs: [['B', 'A']], pairMetrics: ['missionEnergyWh', 'enduranceMin'] });
}

test('paired draws: a large shared error cancels in the difference (decisive), independent errors do not (inconclusive)', () => {
  const corr = toyStudy({ sharedSd: 20, indepSd: 0.5 });
  const dA = corr.perDesign.A.stats.missionEnergyWh;
  assert.ok(dA.p95 - dA.p5 > 50, 'marginal spread is wide');
  const m = corr.pairs[0].metrics.missionEnergyWh;
  assert.ok(m.interval[0] > 2 && m.interval[1] < 6, `paired interval ${m.interval}`);
  assert.equal(m.verdict, 'A better', 'B uses more energy in every draw');
  near(m.pPositive, 1, 1e-12);
  assert.ok(corr.rank1.missionEnergyWh.A.p === 1);
  // attribution: the shared error does not explain the difference; the design-specific ones do
  const top = m.attribution.map((a) => a.dim);
  assert.notEqual(top[0], 's|shared');
  const indep = toyStudy({ sharedSd: 0, indepSd: 5 });
  const mi = indep.pairs[0].metrics.missionEnergyWh;
  assert.equal(mi.verdict, 'inconclusive', `independent errors: interval ${mi.interval}`);
  assert.ok(mi.pPositive > 0.6 && mi.pPositive < 0.85, `P(diff > 0) ${mi.pPositive}`);
  const rr = indep.rank1.missionEnergyWh;
  assert.ok(rr.A.p > 0.6 && rr.B.p > 0.15, 'rank reversals happen');
});

test('infeasible draws are counted, not dropped: energy = ∞ (never rank 1), endurance = 0', () => {
  const s = toyStudy({ sharedSd: 1, indepSd: 0.5, N: 100, infeasibleEvery: 4 });
  assert.equal(s.perDesign.B.infeasible, 25);
  assert.equal(s.perDesign.B.infeasibleReasons['no cruise trim'], 25);
  assert.equal(s.perDesign.B.stats.missionEnergyWh.p95, Infinity);
  const m = s.pairs[0].metrics.missionEnergyWh;
  assert.equal(m.n, 100, 'all draws in the difference');
  assert.ok(m.pPositive === 1);
  const e = s.pairs[0].metrics.enduranceMin;
  assert.ok(e.interval[0] < -50, 'an infeasible draw has 0 endurance');
  assert.ok(s.rank1.missionEnergyWh.B.p === 0);
  assert.ok(s.perDesign.B.requirements['SKY3-001 endurance ≥ 45 min (15 °C)'].p <= 0.75 + 1e-12);
});

// ------------------------------------------------------------------ registry, plan and application (real presets)

const IDS = ['tilt-2p2', 'quadplane', 'tailsitter-quad'];
let PLAN = null;
const plan = () => (PLAN ||= makePlan(IDS.map((id) => getPreset(id))));

test('registry entries are complete and every entry documents its provenance', () => {
  const ids = new Set();
  for (const e of REGISTRY) {
    assert.ok(!ids.has(e.id), `duplicate ${e.id}`); ids.add(e.id);
    for (const k of ['label', 'category', 'scope', 'stage', 'justification', 'provenance', 'correlation', 'nominal']) assert.ok(e[k], `${e.id}.${k}`);
    assert.ok(['shared', 'design', 'component'].includes(e.scope), e.id);
    assert.ok(['params', 'model', 'eval'].includes(e.stage), e.id);
    if (e.scope === 'component') assert.equal(typeof e.keys, 'function', e.id);
  }
  for (const must of ['drag.podExcrescence', 'rotor.stoppedIndexing', 'rotor.foldedCdA', 'prop.bemtCruise', 'hover.installation', 'motor.Rm', 'esc.eff', 'wing.clmax', 'wing.e', 'mass.structureShared', 'cg.x', 'battery.cellAh', 'battery.cellR0', 'battery.coldCapacity', 'avionics.power']) assert.ok(ids.has(must), must);
  const rows = registryTable(plan());
  assert.equal(rows.length, REGISTRY.length);
  assert.ok(rows.every((r) => r.distributions.length > 0));
});

test('plan dimensions follow the correlation scopes (shared, per design, per component)', () => {
  const P = plan();
  const dim = (id) => P.dims.find((d) => d.id === id);
  assert.deepEqual(dim('esc.eff|shared').designs.sort(), IDS.slice().sort(), 'shared ESC efficiency');
  for (const id of IDS) assert.deepEqual(dim(`drag.interferenceQ|${id}`).designs, [id]);
  assert.deepEqual(dim('drag.nacelles|shared').designs.sort(), IDS.slice().sort(), 'nacelle estimating method is shared');
  assert.deepEqual(dim('drag.gear|default skids').designs.sort(), ['quadplane', 'tilt-2p2'], 'skid gear shared by the two designs that use it');
  const wingDims = P.dims.filter((d) => d.entry === 'wing.e');
  assert.equal(wingDims.length, 1, 'Oswald-factor method error: one shared model-form dimension');
  assert.deepEqual(wingDims[0].designs.slice().sort(), IDS.slice().sort());
  assert.deepEqual(P.dims.filter((d) => d.entry === 'wing.eInstall').map((d) => d.key).sort(), IDS.slice().sort(), 'junction loss per design');
  assert.equal(P.dims.filter((d) => d.entry === 'wing.clmax').length, 2, 'C_Lmax per wing planform (main wing shared by tilt-2p2 + quadplane)');
  assert.deepEqual(P.dims.filter((d) => d.entry === 'rotor.stoppedIndexing').map((d) => d.key).sort(), ['quadplane', 'tilt-2p2']);
  assert.deepEqual(P.dims.filter((d) => d.entry === 'rotor.foldedCdA').map((d) => d.key), ['tailsitter-quad']);
  assert.deepEqual(P.dims.filter((d) => d.entry === 'mass.tiltHardware').map((d) => d.key), ['tilt-2p2']);
  // drawn values: shared identical across designs within a draw, design-specific independent
  const U = latinHypercube(8, P.dims.length, 4);
  const v = IDS.map((id) => drawValues(P, P.designs.find((d) => d.id === id), U[3]));
  assert.equal(v[0].get('esc.eff'), v[1].get('esc.eff')); assert.equal(v[0].get('esc.eff'), v[2].get('esc.eff'));
  assert.notEqual(v[0].get('drag.interferenceQ'), v[1].get('drag.interferenceQ'));
  assert.equal(v[0].get('drag.nacelles'), v[2].get('drag.nacelles'));
  // the shared model-form entry draws ONE quantile u for every design; the distribution's parameters come from each
  // design's own wing and cruise trim: same main wing ⇒ (almost) the same e, the tailsitter wing ⇒ a different value at
  // the same quantile of its own bracket
  near(v[0].get('wing.e'), v[1].get('wing.e'), 2e-3, 'shared main wing');
  assert.notEqual(v[0].get('wing.e'), v[2].get('wing.e'), 'tailsitter wing has its own bracket');
  const q = (ctxId, val) => { const dd = P.designs.find((d) => d.id === ctxId).wingCal.dist; let lo = 0, hi = 1; for (let it = 0; it < 60; it++) { const m = (lo + hi) / 2; if (dd.inv(m) < val) lo = m; else hi = m; } return (lo + hi) / 2; };
  near(q('tilt-2p2', v[0].get('wing.e')), q('tailsitter-quad', v[2].get('wing.e')), 1e-6, 'same quantile in both brackets');
  const ck = [...v[0].get('wing.clmax').keys()][0];
  near(v[0].get('wing.clmax').get(ck), v[1].get('wing.clmax').get(ck), 1e-12, 'shared main-wing component (C_Lmax)');
  // the lifting-line calibration brackets the model's e
  for (const d of P.designs) assert.ok(d.wingCal.dist.lo <= d.wingCal.eModel + 1e-12 && d.wingCal.dist.hi > d.wingCal.dist.lo);
});

test('model-stage perturbations never mutate the shared BEMT tables, and move cruise power the right way', () => {
  const P = plan();
  const ctx = P.designs.find((d) => d.id === 'quadplane');
  const m0 = buildVehicle(ctx.params);
  const ref = buildRotorTable(m0.rotors[4]);
  const cq = Float64Array.from(ref.CQ), kip = ref.stopped.kIp;
  const vals = (drag, kc, stop) => new Map([['drag.buildup', drag], ['prop.bemtCruise', kc], ['rotor.stoppedModel', stop]]);
  const Pbus = (v) => { const { model } = applyValues(P, ctx, v); const t = fwTrim(makeTrimContext(model, {}), 17); return t.Pbus; };
  const p0 = Pbus(vals(1, 1, 1));
  const pDrag = Pbus(vals(1.2, 1, 1)), pProp = Pbus(vals(1, 1.1, 1)), pStop = Pbus(vals(1, 1, 2));
  assert.ok(pDrag > p0 + 3, `body drag +20 % ⇒ more power (${p0} → ${pDrag})`);
  assert.ok(pProp > p0 + 5, `cruise torque +10 % ⇒ more power (${p0} → ${pProp})`);
  assert.ok(pStop > p0 + 2, `stopped-rotor drag ×2 ⇒ more power (${p0} → ${pStop})`);
  assert.deepEqual(Array.from(buildRotorTable(m0.rotors[4]).CQ), Array.from(cq), 'cached table unchanged');
  assert.equal(buildRotorTable(m0.rotors[0]).stopped.kIp, buildRotorTable(buildVehicle(ctx.params).rotors[0]).stopped.kIp);
  assert.equal(ref.stopped.kIp, kip);
  // identity factors leave the model's tables untouched
  const m1 = buildVehicle(ctx.params);
  const n = m1.rotors.length;
  commitRotorFactors(m1, { kH: new Float64Array(n).fill(1), kC: new Float64Array(n).fill(1), stopped: new Float64Array(n).fill(1), folded: new Float64Array(n).fill(1) });
  assert.ok(m1.rotors.every((r) => !r.table || r.table === buildRotorTable(r)));
});

test('zero perturbation reproduces tradestudy.evaluatePreset (quick) exactly', () => {
  const p = getPreset('tilt-2p2');
  const P1 = makePlan([p]);
  const a = evaluateDraw(P1, 'tilt-2p2', null);
  const b = evaluatePreset(p, {}, { quick: true, cache: false }).metrics;
  assert.ok(a.feasible, a.reason);
  for (const [k, kb] of [['missionEnergyWh'], ['enduranceMin'], ['enduranceColdMin'], ['enduranceIsoColdMin', 'endurance_-10C_Min'], ['tw'], ['twBalanced'], ['twBalancedWorst'], ['hoverPowerW'], ['cruisePowerW'], ['vStall'], ['mtow'], ['transitionEnergyWh', 'transitionEnergyEstWh']]) {
    const x = a.metrics[k], y = b[kb || k];
    assert.ok(Number.isFinite(x) && Math.abs(x - y) <= 1e-9 * Math.max(1, Math.abs(y)), `${k}: ${x} vs ${y}`);
  }
});

// ------------------------------------------------------------------ drag budget (F17) and the operations entry

test('cruise drag budget closes on P_bus; removing any drag component lowers the re-trimmed power', () => {
  const p = getPreset('quadplane');
  const b = cruiseDragBudget(p);
  assert.ok(b.feasible);
  near(b.closureW, 0, 0.01, 'Σ component drag power = Σ running-rotor F·v');
  near(b.closurePbusW, 0, 0.01, 'drag power + running-prop loss + motor/ESC loss + avionics = P_bus');
  const busSum = b.rows.reduce((a, r) => a + (r.busW ?? 0), 0);
  near(busSum, b.PbusW, 0.01, 'bus-equivalent column sums to P_bus');
  const bodies = b.rows.filter((r) => r.group === 'body'), stopped = b.rows.filter((r) => r.group === 'rotor');
  assert.equal(bodies.length, buildVehicle(p).bodies.length, 'one row per drag body');
  assert.equal(stopped.length, 4, 'quadplane: 4 stopped lift rotors');
  for (const r of [...bodies, ...stopped]) {
    assert.ok(r.CdAeq > 0 && r.dragPowerW > 0, `${r.name}: positive drag`);
    assert.ok(r.removalW < 0 && r.removalW > -2 * r.busW, `${r.name}: removal ΔP ${r.removalW} vs allocated ${r.busW}`);
    assert.ok(r.range && r.range.p5 < r.range.p95 && r.registry.length > 0, `${r.name}: registry range`);
  }
  assert.ok(b.marginalWPerCm2 > 0.2 && b.marginalWPerCm2 < 1.0, `marginal cost ${b.marginalWPerCm2} W/cm²`);
  // the drag rows carry a physically sensible share: parasite + wing + tails = P_bus − avionics
  near(b.totals.busFromDragW + b.avionicsW, b.PbusW, 0.01);
});

test('cruise drag budget of a tilt-rotor uses the plant pose of attached nacelles (F05) and still closes', () => {
  // tilt nacelle CdA is defined in the hover (δ = 0) pose; booking it in body axes at cruise tilt over-counted
  // tilt-2p2 drag power by ≈ 12 W (closure error) before the budget used aero.bodyPose like the plant
  const b = cruiseDragBudget(getPreset('tilt-2p2'), {}, { removal: false });
  assert.ok(b.feasible);
  near(b.closureW, 0, 0.01, 'Σ component drag power = Σ running-rotor F·v');
  near(b.closurePbusW, 0, 0.01, 'P_bus closure');
  const nac = b.rows.filter((r) => r.group === 'body' && /^nacelle tilt/.test(r.name));
  assert.equal(nac.length, 2, 'two tilt nacelles');
  for (const r of nac) assert.ok(r.CdAeq < 0.6 * r.CdA[0], `${r.name}: streamwise CdAeq ${r.CdAeq} well below the hover-pose cross-flow CdA ${r.CdA[0]}`);
});

test('operations entry: extra hover time adds P_hover·t to mission energy and shortens endurance', () => {
  const m = buildVehicle(getPreset('tilt-2p2'));
  const a = evaluateModel(m, {}).metrics, b = evaluateModel(m, {}, { extraHoverS: 36 }).metrics;
  near(b.missionEnergyWh - a.missionEnergyWh, (a.hoverPowerW * 36) / 3600, 1e-6, 'ΔE = P_hover · 36 s');
  assert.ok(b.enduranceMin < a.enduranceMin - 0.2, `endurance ${a.enduranceMin} → ${b.enduranceMin}`);
  assert.ok(b.enduranceColdMin < a.enduranceColdMin, 'cold endurance also shorter');
});

test('interval interpretation: paired-difference interval and P(diff > 0) match the analytic distribution', () => {
  // difference = 2 + 1·z (z standard normal, from one design-specific dimension): 90 % interval 2 ± 1.645, P(> 0) = Φ(2)
  const N = 2000, U = latinHypercube(N, 2, 9);
  const plan = { ids: ['A', 'B'], dims: [{ id: 'e|A', entry: 'e', key: 'A', designs: ['A'] }, { id: 'e|B', entry: 'e', key: 'B', designs: ['B'] }] };
  const mk = (E) => ({ feasible: true, metrics: { missionEnergyWh: E, enduranceMin: 60, enduranceColdMin: 50, cruisePowerW: 200, hoverPowerW: 1000, tw: 1.9, twBalancedWorst: 1.4, vStall: 11, mtow: 8 } });
  const draws = U.map((u, i) => ({ i, u, results: { A: mk(100), B: mk(102 + normInv(u[1])) } }));
  const m = summarize(plan, draws, {}, { pairs: [['B', 'A']], pairMetrics: ['missionEnergyWh'] }).pairs[0].metrics.missionEnergyWh;
  near(m.interval[0], 2 - 1.6449, 0.03, 'lower 5 %'); near(m.interval[1], 2 + 1.6449, 0.03, 'upper 95 %');
  near(m.interval95[0], 2 - 1.96, 0.04, 'lower 2.5 %');
  near(m.pPositive, normCdf(2), 0.006, 'P(diff > 0) = Φ(2)');
  assert.equal(m.verdict, 'A better', 'the 90 % interval [0.36, 3.64] excludes zero: B uses more energy');
  // a mean gap of 1 σ is NOT decisive at 90 %: interval [−0.64, 2.64] contains zero
  const d1 = U.map((u, i) => ({ i, u, results: { A: mk(100), B: mk(101 + normInv(u[1])) } }));
  assert.equal(summarize(plan, d1, {}, { pairs: [['B', 'A']], pairMetrics: ['missionEnergyWh'] }).pairs[0].metrics.missionEnergyWh.verdict, 'inconclusive');
});

test('quantile estimates converge with the number of Latin-hypercube draws', () => {
  // y = exp(0.3 z1) + 0.5 z2 (nonlinear, two inputs): the error of the 5 % / 95 % quantiles shrinks with N
  const truth = (() => { const U = latinHypercube(160000, 2, 1); const y = U.map((u) => Math.exp(0.3 * normInv(u[0])) + 0.5 * normInv(u[1])).sort((a, b) => a - b); return [quantileSorted(y, 0.05), quantileSorted(y, 0.95)]; })();
  const err = (N) => {
    let e = 0;
    for (const seed of [2, 3, 4, 5, 6, 7]) {
      const y = latinHypercube(N, 2, seed).map((u) => Math.exp(0.3 * normInv(u[0])) + 0.5 * normInv(u[1])).sort((a, b) => a - b);
      e += Math.abs(quantileSorted(y, 0.05) - truth[0]) + Math.abs(quantileSorted(y, 0.95) - truth[1]);
    }
    return e / 6;
  };
  // measured: ≈ N^−½ (0.24 at N 32, 0.075 at 512, 0.036 at 2048: tail quantiles gain little from stratification)
  const e32 = err(32), e2048 = err(2048);
  assert.ok(e2048 < 0.3 * e32, `quantile error N 32: ${e32.toFixed(4)}, N 2048: ${e2048.toFixed(4)}`);
  assert.ok(e2048 < 0.06, `N 2048 error ${e2048}`);
});
